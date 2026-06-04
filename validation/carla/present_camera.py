#!/usr/bin/env python3
"""Chase-camera window on the ego for presentation recordings (see present.sh).

Attaches an RGB camera behind the ego vehicle and shows it in an OpenCV window with the
ego's speed. It only listens to camera frames, so it works while the validation runner
owns the simulation clock.

Usage: present_camera.py [WIDTH HEIGHT]
"""
import math
import queue
import sys
import time

import carla
import cv2
import numpy as np

W = int(sys.argv[1]) if len(sys.argv) > 1 else 960
H = int(sys.argv[2]) if len(sys.argv) > 2 else 540
WINDOW = "CARLA chase camera"


def find_ego(world):
    for _ in range(120):
        for a in world.get_actors().filter("vehicle.*"):
            if a.attributes.get("role_name") == "ego_vehicle":
                return a
        time.sleep(0.5)
    raise RuntimeError("no ego_vehicle actor")


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    ego = find_ego(world)

    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(W))
    bp.set_attribute("image_size_y", str(H))
    bp.set_attribute("fov", "90")
    # High and far back: the ego sits low in the frame and the road ahead (lead cars,
    # parked cars, lights) stays visible above it.
    mount = carla.Transform(carla.Location(x=-9.0, z=6.0), carla.Rotation(pitch=-18.0))
    cam = world.spawn_actor(bp, mount, attach_to=ego, attachment_type=carla.AttachmentType.Rigid)
    frames = queue.Queue(maxsize=2)

    def on_image(img):
        a = np.frombuffer(img.raw_data, dtype=np.uint8).reshape((img.height, img.width, 4))
        if frames.full():
            frames.get_nowait()
        frames.put(a[:, :, :3].copy())

    cam.listen(on_image)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
    cv2.resizeWindow(WINDOW, W, H)
    try:
        while True:
            try:
                img = frames.get(timeout=0.5)
            except queue.Empty:
                if cv2.waitKey(1) == 27:
                    break
                continue
            v = ego.get_velocity()
            kmh = 3.6 * math.hypot(v.x, v.y)
            cv2.rectangle(img, (0, 0), (W, 34), (30, 30, 30), -1)
            cv2.putText(img, "CARLA 0.9.16  |  Town01  |  ego: Toyota Prius", (12, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(img, f"{kmh:5.1f} km/h", (W - 150, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (120, 255, 120), 2, cv2.LINE_AA)
            cv2.imshow(WINDOW, img)
            if cv2.waitKey(1) == 27:
                break
    finally:
        cam.stop()
        cam.destroy()


if __name__ == "__main__":
    main()
