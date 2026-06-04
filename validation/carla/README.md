# CARLA closed-loop validation

Scenario runner for the full planning stack in CARLA 0.9.16 (Town01). Results and the issues these runs found are summarized in the [top-level README](../../README.md#carla-validation).

## How it works

- `runner.py` connects to CARLA, switches it to synchronous mode with 0.05 s steps and ticks it at wall-clock pace (the planning nodes use wall-clock timers). The ROS bridge runs in passive mode next to it.
- For each scenario it teleports the ego, places other actors, sets the traffic lights, starts the planning nodes fresh (`stack.launch.py`, with `planning_stack_bringup/config/prius.yaml`), sends the goal and records every tick.
- Metrics come from CARLA itself: ego pose and speed, bounding-box distances to other actors, CARLA collision and lane-invasion sensors, the route the mission planner published, and the light's stop waypoint. The stack's own topics (behavior command, trajectories, objects) are recorded too, for debugging.
- `scenarios.py` defines the scenarios and their pass criteria. Locations are searched on the CARLA map at run time (a light with a straight approach and exit, long straights), so nothing depends on hand-copied coordinates; the turns course uses two spawn points picked with CARLA's `GlobalRoutePlanner`.

## Running

CARLA running, workspace built and sourced, `carla` Python package importable:

```bash
validation/carla/run.sh /tmp/carla_val                    # all scenarios
validation/carla/run.sh /tmp/carla_val red_light,queue_at_red
python3 validation/carla/summarize.py /tmp/carla_val [/tmp/carla_val2 ...]
python3 validation/carla/turn_stats.py /tmp/carla_val/turns_course/trace.json
```

`run.sh` loads Town01, removes leftover actors, starts the passive bridge and spawns the ego while the world is still asynchronous (spawning through the bridge in synchronous mode times out), then starts the runner. Each scenario writes `trace.json` and the node logs under `<out_dir>/<scenario>/`.

## Other tools

- `steer_id.py`: measures the steering angle CARLA produces per unit of normalized steer, which `vehicle.max_front_steer` must match. For the Prius it is about 62° per unit (1.08 rad).
- `longitudinal_map.py`: measures the throttle and brake response per speed (fresh spawn per trial, full-throttle run-up, one command for 0.6 s) and writes Autoware-style `accel_map.csv` / `brake_map.csv`; the controller inverts them (`vehicle.accel_map_path`, `vehicle.brake_map_path`).
- `reset_world.py`: loads Town01 asynchronously and removes all vehicles, sensors and walkers.
