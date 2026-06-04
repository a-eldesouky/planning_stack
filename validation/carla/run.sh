#!/bin/bash
# Closed-loop CARLA validation of the planning stack.
#
# Prerequisites: CARLA 0.9.16 running (./CarlaUE4.sh -RenderOffScreen), the workspace
# built and sourced, and the carla Python package importable.
#
# Usage: validation/carla/run.sh <out_dir> [scenario,scenario]
set -e
D=$(dirname "$(readlink -f "$0")")
OUT=${1:?usage: run.sh <out_dir> [scenarios]}
ONLY=${2:-}
mkdir -p "$OUT"
BRINGUP=$(ros2 pkg prefix planning_stack_bringup)/share/planning_stack_bringup

if ! pgrep -f "[c]arla_ros_bridge.launch" >/dev/null; then
  python3 "$D/reset_world.py"
  # Passive bridge: the runner ticks the world at wall-clock pace. The ego must be
  # spawned while the world is still asynchronous.
  setsid ros2 launch carla_ros_bridge carla_ros_bridge.launch.py passive:=True timeout:=20 \
    register_all_sensors:=False > "$OUT/bridge.log" 2>&1 &
  sleep 8
  setsid ros2 launch carla_spawn_objects carla_spawn_objects.launch.py \
    objects_definition_file:="$BRINGUP/config/carla_objects.json" > "$OUT/spawn.log" 2>&1 &
  timeout 90 bash -c "until ros2 topic list | grep -q /carla/ego_vehicle/odometry; do sleep 2; done"
  sleep 3
fi
python3 "$D/runner.py" --out "$OUT" ${ONLY:+--only "$ONLY"} 2>&1 | tee "$OUT/runner.log"
