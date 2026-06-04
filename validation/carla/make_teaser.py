#!/usr/bin/env python3
"""Cut a ~45 s teaser from the validation recordings (media/validation/*.mp4).

Usage: validation/carla/make_teaser.py <repo_root> <work_dir> <out.mp4>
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
FPS = 30
SCENE = 8.0      # output seconds per scene
XF = 0.6         # crossfade
os.makedirs(WORK, exist_ok=True)


def txt(name, s):
    p = os.path.join(WORK, name + ".txt")
    with open(p, "w") as f:
        f.write(s)
    return p


def dt(textfile, font, size, x, y, color="white", alpha="1", extra=""):
    return (f"drawtext=fontfile={font}:textfile={textfile}:fontsize={size}:fontcolor={color}"
            f":x={x}:y={y}:alpha='{alpha}'{extra}")


def run(args):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error"] + args, check=True)


ENC = ["-c:v", "libx264", "-preset", "slow", "-crf", "18", "-pix_fmt", "yuv420p", "-r", str(FPS),
       "-an"]

# Clean the recording: hide RViz's toolbar and status bar, Groot2's side-panel sliver, the
# mouse pointer; label the three panes.
LABELS = [("RViz  ·  HD map, global route, local path", 24, 24),
          ("Behavior tree  ·  live in Groot2", 1024, 592)]
clean = [
    "delogo=x=720:y=212:w=34:h=40",
    "drawbox=x=0:y=0:w=960:h=64:color=0x1c1c1c:t=fill",
    "drawbox=x=0:y=1046:w=960:h=34:color=0x1c1c1c:t=fill",
    "drawbox=x=944:y=60:w=16:h=990:color=0x1c1c1c:t=fill",
    "drawbox=x=960:y=540:w=48:h=540:color=0x1c1c1c:t=fill",
    "drawbox=x=0:y=0:w=14:h=1080:color=0x1c1c1c:t=fill",
]
for i, (label, x, y) in enumerate(LABELS):
    f = txt(f"label{i}", label)
    clean.append(dt(f, REG, 22, x, y, "white", "0.9",
                    ":box=1:boxcolor=black@0.55:boxborderw=8"))

SCENES = [
    ("turns_course", 44.0, 1.5, "Junction turns",
     "520 m course, 6 turns  ·  under 1 m off the route"),
    ("red_light", 6.0, 2.0, "Red light",
     "Stops about 1 m before the line, goes on green"),
    ("queue_at_red", 6.0, 2.0, "Queue at a red light",
     "Stops behind the waiting car, follows it through"),
    ("follow_then_hard_brake", 26.0, 1.75, "Lead car brakes hard",
     "Follows at 4 m/s, stops at least 3.3 m behind it"),
    ("avoid_parked_car", 6.0, 1.5, "Parked car in the lane",
     "Hybrid A* pass through the other lane, then back"),
]

parts = []

# Title card over blurred footage.
t1 = txt("t1", "Autonomous Driving Planning Stack")
t2 = txt("t2", "ROS 2  ·  C++17  ·  CARLA 0.9.16")
t3 = txt("t3", "HD map   ›   Mission   ›   Behavior   ›   Local path   ›   Velocity   ›   Control")
title = os.path.join(WORK, "p0.mp4")
run(["-ss", "20", "-t", "5", "-i", os.path.join(VID, "turns_course.mp4"), "-vf",
     ",".join(["crop=960:540:960:0", "scale=1920:1080", "boxblur=18:2", "eq=brightness=-0.32",
               "drawbox=x=0:y=0:w=1920:h=1080:color=black@0.25:t=fill",
               dt(t1, BOLD, 84, "(w-text_w)/2", 380, "white", "min(1,t/0.8)"),
               f"drawbox=x=760:y=500:w=400:h=4:color={ACCENT}:t=fill:enable='gte(t,0.5)'",
               dt(t2, REG, 40, "(w-text_w)/2", 540, "white", "min(1,max(0,(t-0.6)/0.8))"),
               dt(t3, REG, 34, "(w-text_w)/2", 640, "0xCFE3FF",
                  "min(1,max(0,(t-1.4)/0.8))"),
               "fade=in:st=0:d=0.6"])] + ENC + [title])
parts.append((title, 5.0))

for i, (name, start, speed, head, sub) in enumerate(SCENES, 1):
    src_len = SCENE * speed
    hf = txt(f"h{i}", head)
    sf = txt(f"s{i}", sub)
    sp = txt(f"sp{i}", f"{speed:g}× speed")
    vf = clean + [
        f"setpts=PTS/{speed}",
        f"fps={FPS}",
        # slow push-in
        # lower third over the RViz pane
        "drawbox=x=24:y=84:w=900:h=140:color=black@0.62:t=fill",
        f"drawbox=x=24:y=84:w=8:h=140:color={ACCENT}:t=fill",
        dt(hf, BOLD, 52, 56, 96, "white", "min(1,max(0,(t-0.3)/0.5))"),
        dt(sf, REG, 30, 56, 170, "0xDDDDDD", "min(1,max(0,(t-0.6)/0.5))"),
        dt(sp, REG, 22, 820, 24, "white", "0.85", ":box=1:boxcolor=black@0.55:boxborderw=6"),
    ]
    out = os.path.join(WORK, f"p{i}.mp4")
    run(["-ss", str(start), "-t", str(src_len), "-i", os.path.join(VID, name + ".mp4"),
         "-vf", ",".join(vf)] + ENC + [out])
    parts.append((out, SCENE))

# End card.
e1 = txt("e1", "15 / 15 CARLA validation runs passed  ·  0 collisions")
e2 = txt("e2", "110 unit tests  ·  6 planning stages in C++")
e3 = txt("e3", "github.com/a-eldesouky/planning_stack")
end = os.path.join(WORK, "p6.mp4")
run(["-ss", "2", "-t", "5", "-i", os.path.join(VID, "avoid_parked_car.mp4"), "-vf",
     ",".join(["crop=960:540:960:0", "scale=1920:1080", "boxblur=18:2", "eq=brightness=-0.32",
               "drawbox=x=0:y=0:w=1920:h=1080:color=black@0.25:t=fill",
               dt(e1, BOLD, 56, "(w-text_w)/2", 400, "white", "min(1,t/0.7)"),
               dt(e2, REG, 38, "(w-text_w)/2", 500, "0xDDDDDD", "min(1,max(0,(t-0.5)/0.7))"),
               f"drawbox=x=760:y=600:w=400:h=4:color={ACCENT}:t=fill:enable='gte(t,1.0)'",
               dt(e3, BOLD, 44, "(w-text_w)/2", 640, "0xCFE3FF", "min(1,max(0,(t-1.0)/0.7))"),
               "fade=out:st=4.2:d=0.8"])] + ENC + [end])
parts.append((end, 5.0))

# Crossfade everything together.
args = []
for p, _ in parts:
    args += ["-i", p]
chain, last, t = [], "0:v", parts[0][1]
for k in range(1, len(parts)):
    lab = f"x{k}"
    chain.append(f"[{last}][{k}:v]xfade=transition=fade:duration={XF}:offset={t - XF:.3f}[{lab}]")
    last, t = lab, t - XF + parts[k][1]
run(args + ["-filter_complex", ";".join(chain), "-map", f"[{last}]"] + ENC
    + ["-movflags", "+faststart", OUT])
print(f"wrote {OUT} ({t:.1f} s)")
