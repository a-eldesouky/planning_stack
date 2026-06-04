"""Camera recording for validation runs.

Cameras are CARLA RGB sensors, one frame per simulation tick, saved as JPEG by writer
threads so the tick loop is not slowed by image encoding. After the scenario, `encode`
turns each view into an H.264 MP4 at 20 fps (simulated time) with a HUD drawn from the
runner's per-tick log: speed, the behavior planner's binding reason and the light state.
The chase view gets the top-down view as an inset.
"""
import math
import os
import queue
import threading

import carla
import numpy as np
from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT = 1280, 720
INSET_W, INSET_H = 400, 400
FPS = 20

# name -> (transform relative to the ego, attachment, image size)
ATTACHED_VIEWS = {
    "chase": (carla.Transform(carla.Location(x=-6.0, z=2.6), carla.Rotation(pitch=-10.0)),
              carla.AttachmentType.SpringArmGhost, (WIDTH, HEIGHT)),
    "drone": (carla.Transform(carla.Location(x=-14.0, z=11.0), carla.Rotation(pitch=-35.0)),
              carla.AttachmentType.SpringArmGhost, (WIDTH, HEIGHT)),
    "top": (carla.Transform(carla.Location(z=32.0), carla.Rotation(pitch=-90.0)),
            carla.AttachmentType.Rigid, (INSET_W, INSET_H)),
}


def look_at(eye, target):
    """Rotation that points a camera at `eye` toward `target` (CARLA frame)."""
    d = target - eye
    yaw = math.degrees(math.atan2(d.y, d.x))
    pitch = math.degrees(math.atan2(d.z, math.hypot(d.x, d.y)))
    return carla.Rotation(pitch=pitch, yaw=yaw)


def _font(size):
    for path in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                 "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


class CameraRig:
    def __init__(self, world, ego, out_dir, views, fixed=None, workers=3):
        """
        views: names from ATTACHED_VIEWS to attach to the ego.
        fixed: optional carla.Transform for a static "cinematic" camera.
        """
        self.out_dir = out_dir
        self.sensors = {}
        self.jobs = queue.Queue(maxsize=600)
        self.threads = [threading.Thread(target=self._writer, daemon=True)
                        for _ in range(workers)]
        for t in self.threads:
            t.start()
        bp_lib = world.get_blueprint_library()

        def make(name, transform, size, attach_to=None, attachment=carla.AttachmentType.Rigid):
            bp = bp_lib.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(size[0]))
            bp.set_attribute("image_size_y", str(size[1]))
            bp.set_attribute("fov", "90" if name != "cinematic" else "70")
            bp.set_attribute("motion_blur_intensity", "0.0")
            os.makedirs(os.path.join(out_dir, name), exist_ok=True)
            cam = world.spawn_actor(bp, transform, attach_to=attach_to, attachment_type=attachment)
            cam.listen(lambda img, n=name: self._on_image(n, img))
            self.sensors[name] = cam

        for name in views:
            transform, attachment, size = ATTACHED_VIEWS[name]
            make(name, transform, size, attach_to=ego, attachment=attachment)
        if fixed is not None:
            make("cinematic", fixed, (WIDTH, HEIGHT))

    def _on_image(self, name, image):
        try:
            self.jobs.put_nowait((name, image.frame, bytes(image.raw_data),
                                  image.width, image.height))
        except queue.Full:
            pass  # drop a frame rather than stall the simulation

    def _writer(self):
        while True:
            name, frame, raw, w, h = self.jobs.get()
            bgra = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4)
            Image.fromarray(bgra[:, :, 2::-1]).save(
                os.path.join(self.out_dir, name, f"{frame:08d}.jpg"), quality=92)
            self.jobs.task_done()

    def destroy(self):
        for cam in self.sensors.values():
            cam.stop()
            cam.destroy()
        self.jobs.join()


def _frames(out_dir, name):
    d = os.path.join(out_dir, name)
    if not os.path.isdir(d):
        return {}
    return {int(f[:-4]): os.path.join(d, f) for f in sorted(os.listdir(d)) if f.endswith(".jpg")}


def _hud(img, title, row, cmd):
    draw = ImageDraw.Draw(img, "RGBA")
    big, small = _font(30), _font(22)
    draw.rectangle([0, 0, img.width, 54], fill=(0, 0, 0, 150))
    draw.text((20, 11), title, font=big, fill=(255, 255, 255))
    lines = [f"{row['v'] * 3.6:5.1f} km/h"]
    if cmd:
        lines.append(f"behavior: {cmd}")
    if row.get("light"):
        lines.append(f"light: {row['light']}")
    y = img.height - 30 * len(lines) - 24
    draw.rectangle([0, y - 10, 470, img.height], fill=(0, 0, 0, 150))
    for line in lines:
        draw.text((20, y), line, font=small, fill=(255, 255, 255))
        y += 30


def encode(out_dir, title, rows, cmd_by_frame, ffmpeg_writer, views, crf=23):
    """Write <out_dir>/<view>.mp4 for every recorded view (chase gets a top-down inset)."""
    by_frame = {r["frame"]: r for r in rows}
    top = _frames(out_dir, "top")
    written = []
    for name in views:
        if name == "top":
            continue
        frames = _frames(out_dir, name)
        keys = [k for k in sorted(frames) if k in by_frame]
        if not keys:
            continue
        path = os.path.join(out_dir, f"{name}.mp4")
        gen = ffmpeg_writer(path, (WIDTH, HEIGHT), fps=FPS, codec="libx264", quality=None,
                            pix_fmt_out="yuv420p", output_params=["-crf", str(crf),
                                                                  "-preset", "slow"])
        gen.send(None)
        for k in keys:
            img = Image.open(frames[k]).convert("RGB")
            if name == "chase" and k in top:
                inset = Image.open(top[k]).convert("RGB")
                img.paste(inset, (WIDTH - INSET_W - 16, 70))
                ImageDraw.Draw(img).rectangle(
                    [WIDTH - INSET_W - 16, 70, WIDTH - 16, 70 + INSET_H], outline=(255, 255, 255),
                    width=2)
            _hud(img, title, by_frame[k], cmd_by_frame.get(k))
            gen.send(np.asarray(img).tobytes())
        gen.close()
        written.append(path)
    return written
