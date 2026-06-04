#!/bin/bash
# Presentation recordings: each validation scenario as one video showing the CARLA chase
# camera, RViz (lanes, global route, local path, speed profile) and the live behavior tree
# in Groot2, side by side.
#
# Everything runs on a nested X display (Xephyr, 1920x1080) so only that display is
# recorded, never the rest of the desktop:
#
#   +----------------------+----------------------+
#   |  RViz (follows the   |  CARLA chase camera  |
#   |  ego, looking ahead) |                      |
#   |                      +----------------------+
#   |                      |  Groot2 behavior     |
#   |                      |  tree (live)         |
#   +----------------------+----------------------+
#
# Groot2's side panel (connect button, tree list) sits under RViz so the tree gets the
# whole pane. Groot2 is made full height and raised only for the clicks at each scenario
# start, before recording begins (the runner waits 14 s for this).
#
# Prerequisites: as run.sh (CARLA running, workspace built and sourced, carla importable),
# plus Xephyr, Groot2 (GROOT2=/path/to/Groot2.AppImage), python-xlib, OpenCV and
# imageio-ffmpeg importable.
#
# Usage: validation/carla/present.sh <out_dir> [scenario,scenario]
set -e
D=$(dirname "$(readlink -f "$0")")
OUT=${1:?usage: present.sh <out_dir> [scenarios]}
ONLY=${2:-turns_course,red_light,queue_at_red,follow_then_hard_brake,avoid_parked_car}
GROOT2=${GROOT2:-$HOME/Applications/Groot2-v1.10.0-x86_64.AppImage}
XD=:${PRESENT_DISPLAY:-2}
mkdir -p "$OUT"
BRINGUP=$(ros2 pkg prefix planning_stack_bringup)/share/planning_stack_bringup
FFMPEG=$(python3 -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())")
X() { DISPLAY=$XD python3 "$D/xctl.py" "$@"; }

# For clicks Groot2 sits at (634, 0), 1286 x 1080 (its 326 px side panel lies under RViz);
# positions below are relative to that window. For recording it shrinks to the lower half.
GX=634; GY=0
groot_click() { X click $((GX + $1)) $((GY + $2)); }
groot_full() { X place "Groot 2" $GX $GY 1286 1080; sleep 0.5; X raise "Groot 2"; sleep 0.5; }
groot_pane() { X place "Groot 2" $GX 540 1286 540; X raise "RViz"; X raise "CARLA chase camera"; }

# Bridge and ego, as in run.sh.
if ! pgrep -f "[c]arla_ros_bridge.launch" >/dev/null; then
  python3 "$D/reset_world.py"
  setsid ros2 launch carla_ros_bridge carla_ros_bridge.launch.py passive:=True timeout:=20 \
    register_all_sensors:=False > "$OUT/bridge.log" 2>&1 &
  sleep 8
  setsid ros2 launch carla_spawn_objects carla_spawn_objects.launch.py \
    objects_definition_file:="$BRINGUP/config/carla_objects.json" > "$OUT/spawn.log" 2>&1 &
  timeout 90 bash -c "until ros2 topic list | grep -q /carla/ego_vehicle/odometry; do sleep 2; done"
  sleep 3
fi

PIDS=()
cleanup() { kill "${PIDS[@]}" 2>/dev/null || true; }
trap cleanup EXIT

if ! DISPLAY=$XD xwininfo -root >/dev/null 2>&1; then
  Xephyr "$XD" -screen 1920x1080 -ac -br -noreset -title "planning_stack presentation" \
    > "$OUT/xephyr.log" 2>&1 &
  PIDS+=($!)
  sleep 2
fi

ros2 launch hd_map hd_map_visualizer.launch.py > "$OUT/hd_map.log" 2>&1 &
PIDS+=($!)
DISPLAY=$XD rviz2 -d "$BRINGUP/rviz/presentation.rviz" > "$OUT/rviz.log" 2>&1 &
PIDS+=($!)
DISPLAY=$XD "$GROOT2" --nosplash > "$OUT/groot2.log" 2>&1 &
PIDS+=($!)
DISPLAY=$XD python3 "$D/present_camera.py" 960 540 > "$OUT/camera.log" 2>&1 &
PIDS+=($!)
python3 "$D/present_objects.py" > "$OUT/objects.log" 2>&1 &
PIDS+=($!)
sleep 12

X place "RViz" 0 0 960 1080
X place "CARLA chase camera" 960 0 960 540
groot_full
groot_click 24 76          # monitor tab
sleep 1
X select $((GX + 140)) $((GY + 120))   # host field
X type localhost
X select $((GX + 322)) $((GY + 120))   # port field
X type 1667
groot_pane

for sc in ${ONLY//,/ }; do
  echo "=== $sc"
  python3 "$D/runner.py" --out "$OUT/runs" --only "$sc" --groot > "$OUT/$sc.runner.log" 2>&1 &
  RUN=$!
  # The runner restarts the planning nodes per scenario; connect Groot2 once they are up.
  timeout 60 bash -c "until grep -q STACK_STARTED '$OUT/$sc.runner.log'; do sleep 0.5; done"
  sleep 3
  groot_full
  groot_click 105 22        # Connect
  sleep 2
  X dclick $((GX + 100)) $((GY + 222))   # open the tree in the Trees list
  sleep 1
  groot_pane
  sleep 0.5
  "$FFMPEG" -y -loglevel error -f x11grab -framerate 20 -video_size 1920x1080 -i "$XD" \
    -c:v libx264 -preset veryfast -pix_fmt yuv420p -crf 23 "$OUT/$sc.mp4" < /dev/null &
  FF=$!
  wait "$RUN" || true
  sleep 2
  kill -INT "$FF"; wait "$FF" || true
  grep -E "^(PASS|FAIL) " "$OUT/$sc.runner.log" || echo "no result for $sc"
done
