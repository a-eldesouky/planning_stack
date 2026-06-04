#!/usr/bin/env python3
"""Cut a ~30 s vertical (4:5, 1080x1350) social video from the validation recordings.

Each scene stacks the CARLA chase camera over the planner's view in RViz, with a big
caption band on top; one scene swaps the camera for the live behavior tree. Opens on an
action hook, ends on the results card, with a progress bar along the bottom.

Usage: validation/carla/make_linkedin.py <repo_root> <work_dir> <out.mp4>
(needs ffmpeg with libfreetype and the Noto Sans fonts)
"""
import os
import subprocess
import sys

ROOT, WORK, OUT = sys.argv[1:4]
VID = os.path.join(ROOT, "media/validation")
BOLD = "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf"
REG = "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf"
ACCENT = "0x4A90E2"
BG = "0x111317"
W, H, FPS = 1080, 1350, 30
BAND = 140                 # caption band height
TOP_Y, TOP_H = BAND, 608   # camera (or tree) slot
BOT_Y = TOP_Y + TOP_H      # RViz slot
BOT_H = H - BOT_Y
XF = 0.3
os.makedirs(WORK, exist_ok=True)
ENC = ["-c:v", "libx264", "-preset", "slow", "-crf", "20", "-pix_fmt", "yuv420p", "-r", str(FPS),
       "-an"]
_n = [0]


def txt(s):
    _n[0] += 1
    p = os.path.join(WORK, f"t{_n[0]}.txt")
    with open(p, "w") as f:
        f.write(s)
    return p


def dt(s, font, size, x, y, color="white", alpha="1", extra=""):
    return (f"drawtext=fontfile={font}:textfile={txt(s)}:fontsize={size}:fontcolor={color}"
            f":x={x}:y={y}:alpha='{alpha}'{extra}")


def fade_in(t0, d=0.25):
    return f"min(1,max(0,(t-{t0})/{d}))"


def run(args):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error"] + args, check=True)


# Source regions in the 1920x1080 recordings.
CAM = "crop=960:540:960:0"
TREE = "crop=826:465:1042:590"
RVIZ_W = 930
RVIZ_H = round(RVIZ_W * BOT_H / W)
RVIZ = f"crop={RVIZ_W}:{RVIZ_H}:14:{937 - RVIZ_H}"


def pill(s, x, y):
    return dt(s, BOLD, 22, x, y, "white", "0.92", ":box=1:boxcolor=black@0.6:boxborderw=8")


def scene(name, start, speed, dur, head, sub, top="cam", head_color="white", sub_color=None,
          sub_at=0.15):
    src = os.path.join(VID, name + ".mp4")
    out = os.path.join(WORK, f"scene{_n[0]}.mp4")
    top_crop = CAM if top == "cam" else TREE
    over = [
        f"drawbox=x=0:y={BOT_Y - 2}:w={W}:h=4:color={ACCENT}:t=fill",
        pill("PLANNER'S VIEW  ·  MAP  ·  ROUTE  ·  PATH", 20, BOT_Y + 16),
        *([] if top == "cam" else [pill("BEHAVIOR TREE  ·  LIVE", 20, TOP_Y + 16)]),
        dt(head, BOLD, 54, 32, 16, head_color, fade_in(0)),
        dt(sub, REG, 34, 32, 84, sub_color or "0xBFD7F5", fade_in(sub_at)),
    ]
    if speed != 1:
        over.append(dt(f"{speed:g}×", BOLD, 26, W - 84, 24, "0x9AA4B2"))
    fc = (f"[0:v]setpts=PTS/{speed},fps={FPS},split=2[a][b];"
          f"[a]{top_crop},scale={W}:{TOP_H}[top];"
          f"[b]{RVIZ},scale={W}:{BOT_H}[bot];"
          f"color=c={BG}:s={W}x{H}:d={dur}:r={FPS}[bg];"
          f"[bg][top]overlay=0:{TOP_Y}[l1];[l1][bot]overlay=0:{BOT_Y}:shortest=1,"
          + ",".join(over) + "[v]")
    run(["-ss", str(start), "-t", str(dur * speed + 0.5), "-i", src, "-filter_complex", fc,
         "-map", "[v]", "-t", str(dur)] + ENC + [out])
    return out, dur


def card(src_name, start, dur, layers):
    out = os.path.join(WORK, f"card{_n[0]}.mp4")
    vf = [CAM, f"scale=-2:{H}", f"crop={W}:{H}", "boxblur=22:2", "eq=brightness=-0.38",
          f"drawbox=x=0:y=0:w={W}:h={H}:color=black@0.3:t=fill"] + layers
    run(["-ss", str(start), "-t", str(dur), "-i", os.path.join(VID, src_name + ".mp4"),
         "-vf", ",".join(vf)] + ENC + [out])
    return out, dur


parts = []

# 1. Hook: straight into the pass around the parked car.
parts.append(scene("avoid_parked_car", 10.0, 1.5, 3.2, "Nobody is driving this car.",
                   "My planning stack is.", sub_color="0x6FB2FF", sub_at=1.1))

# 2. Title: what it is, the six stages popping in.
stages = ["HD map", "Mission", "Behavior", "Local path", "Velocity", "Control"]
layers = [
    dt("I built a self-driving", BOLD, 72, "(w-text_w)/2", 390, "white", fade_in(0, 0.3)),
    dt("planning stack", BOLD, 72, "(w-text_w)/2", 478, "0x6FB2FF", fade_in(0.15, 0.3)),
    dt("ROS 2  ·  C++17  ·  CARLA", REG, 40, "(w-text_w)/2", 600, "0xDDDDDD", fade_in(0.4, 0.3)),
]
for k, s in enumerate(stages):
    row, col = divmod(k, 3)
    layers.append(dt(f"{k + 1}  {s}", BOLD, 34, 90 + col * 320, 720 + row * 90, "white",
                     fade_in(0.7 + 0.15 * k, 0.2),
                     f":box=1:boxcolor={ACCENT}@0.35:boxborderw=14"))
parts.append(card("turns_course", 30.0, 3.0, layers))

# 3. Scenes.
parts.append(scene("red_light", 8.0, 2.5, 4.6, "Red light? It stops.",
                   "About 1 m before the line. Green: it goes."))
parts.append(scene("queue_at_red", 8.0, 2.5, 4.4, "Queue at the light?",
                   "Stops behind the car, not at the line."))
parts.append(scene("follow_then_hard_brake", 30.0, 2.0, 5.0, "Lead car slams the brakes.",
                   "Stops with 3.3 m to spare."))
parts.append(scene("avoid_parked_car", 7.0, 2.0, 4.2, "Every decision, live.",
                   "A behavior tree picks: keep lane or pass.", top="tree"))
parts.append(scene("turns_course", 44.0, 2.0, 4.0, "Junctions. Turns.",
                   "520 m course, under 1 m off the route."))

# 4. Results card.
layers = [
    dt("15 / 15", BOLD, 150, "(w-text_w)/2", 330, "white", fade_in(0, 0.3)),
    dt("CARLA validation runs passed", BOLD, 46, "(w-text_w)/2", 520, "white", fade_in(0.1, 0.3)),
    dt("0 collisions  ·  110 unit tests", REG, 40, "(w-text_w)/2", 600, "0xDDDDDD",
       fade_in(0.3, 0.3)),
    f"drawbox=x=390:y=700:w=300:h=5:color={ACCENT}:t=fill:enable='gte(t,0.5)'",
    dt("Code, numbers and full videos", REG, 38, "(w-text_w)/2", 760, "0xDDDDDD",
       fade_in(0.6, 0.3)),
    dt("github.com/a-eldesouky/planning_stack", BOLD, 44, "(w-text_w)/2", 820, "0x6FB2FF",
       fade_in(0.7, 0.3)),
]
parts.append(card("avoid_parked_car", 2.0, 3.6, layers))

# Join with quick slides, then a progress bar along the bottom.
args = []
for p, _ in parts:
    args += ["-i", p]
chain, last, t = [], "0:v", parts[0][1]
transitions = ["fade", "slideleft", "slideleft", "slideleft", "slideleft", "slideleft", "fade"]
for k in range(1, len(parts)):
    lab = f"x{k}"
    chain.append(f"[{last}][{k}:v]xfade=transition={transitions[k - 1]}:duration={XF}"
                 f":offset={t - XF:.3f}[{lab}]")
    last, t = lab, t - XF + parts[k][1]
total = t
chain.append(f"[{last}]drawbox=x=0:y={H - 8}:w='{W}*t/{total:.3f}':h=8:color={ACCENT}:t=fill[v]")
run(args + ["-filter_complex", ";".join(chain), "-map", "[v]"] + ENC
    + ["-movflags", "+faststart", OUT])
print(f"wrote {OUT} ({total:.1f} s)")
