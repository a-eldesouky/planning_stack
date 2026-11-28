# Autonomous driving planning stack (ROS 2 + CARLA)

A six-stage autonomous driving planning pipeline, written in C++17 on ROS 2 Humble, running inside the CARLA 0.9.16 simulator on Town01. I built it in 10 days as a personal project to cover the full classical planning hierarchy end to end: HD map generation, mission (global route) planning, behavior arbitration, local trajectory planning, velocity profiling, and closed-loop vehicle control.

**[Watch the 45 s teaser](media/teaser.mp4)**: the five validation scenarios with RViz, the CARLA camera and the live behavior tree. The full recordings are under [Demo videos](#demo-videos).

## Architecture

![Architecture: point cloud map to Lanelet2 map, then mission planner, behavior planner, local planner, velocity profiler and controller, driving the car in CARLA](media/architecture.svg)

Topics: `/mission_planner/route`, `/behavior_planner/behavior_command`, `/local_planner/trajectory`, `/velocity_profiler/trajectory`, `/carla/ego_vehicle/vehicle_control_cmd`.

| Stage | Package | Approach |
| --- | --- | --- |
| HD map | [`map_builder`](src/map_builder/README.md), [`hd_map`](src/hd_map/readme.md) | Lanelet2 map built from Town01's point cloud alone (road from curbs, lanes from road width, junction movements from geometry), scored against CARLA's lanes; `hd_map` loads it for the planners |
| Mission planning | [`mission_planner`](src/mission_planner/readme.md) | A* over the lanelet graph, dynamic start pose, goal from RViz |
| Behavior planning | [`behavior_planner`](src/behavior_planner/readme.md) | BehaviorTree.CPP v4: one exclusive lateral maneuver, plus speed and stop constraints that all apply at once |
| Local planning | [`local_planner`](src/local_planner/readme.md) | Hybrid A* with a Dubins-path heuristic, cubic-spline smoothing |
| Velocity profiling | [`velocity_profiler`](src/velocity_profiler/readme.md) | Forward acceleration pass, backward braking pass, curve speed cap over a ±2 m curvature window |
| Control | [`controller`](src/controller/readme.md) | Pure Pursuit with speed-scaled dynamic lookahead; speed from a short preview of the profile with acceleration feedforward plus PID |

Each package has its own README with full design notes, ROS interfaces, and parameters. Custom message types live in [`planning_msgs`](src/planning_msgs); the top-level launch file is in [`planning_stack_bringup`](src/planning_stack_bringup).

## What it handles

- Driving end to end from an RViz2 `2D Goal Pose`, with no hard-coded routes.
- Lane following with constant time-gap following behind a moving vehicle (3 m standstill gap plus 1.5 s headway).
- Avoiding a parked vehicle (one that has stayed stopped for 3 s) by passing through the lane to the left, never the verge, then returning to the global route; if no safe maneuver exists, it stops behind the obstacle instead. It never starts an avoidance within 30 m of a traffic light's stop line, so it queues behind a car waiting at a red rather than overtaking it, and it cancels the pass if the car pulls away first.
- Stopping at red lights with the front bumper 1 m before the stop line, and at yellow lights when it can stop comfortably before the line (otherwise it proceeds). The stop line comes from each CARLA light's trigger volume and the distance is measured along the route, using live state from the CARLA ROS bridge (`/carla/traffic_lights/status`, `/carla/traffic_lights/info`).
- Slowing down for the goal and stopping on it.
- Red light and car ahead at the same time: both stops are kept and the nearer one wins, so a car stopped before the line is never driven into.
- A collision check on the final trajectory in every mode, as a safety net independent of the behavior decision.
- A velocity profile that holds the acceleration and braking limits at every point, and Pure Pursuit tracking through all of the above.

## Demo videos

Each validation scenario from [CARLA validation](#carla-validation), recorded on the final code with the Prius. Every video shows three views side by side: RViz following the car (lanes, global route, local path with the speed profile, the ego in blue, other cars in orange), the CARLA chase camera, and the behavior tree live in Groot2.

| Scenario | Video | Measured (worst case over 3 runs) |
| --- | --- | --- |
| 520 m course, 6 junction turns | [turns_course.mp4](media/validation/turns_course.mp4) | offset from route in turns ≤ 0.96 m |
| Stop at a red light, go on green | [red_light.mp4](media/validation/red_light.mp4) | front bumper 1.03–1.15 m before the line |
| Queue behind a car waiting at red | [queue_at_red.mp4](media/validation/queue_at_red.mp4) | gap to the queued car 3.32–3.58 m |
| Follow a car, which then brakes hard | [follow_then_hard_brake.mp4](media/validation/follow_then_hard_brake.mp4) | gap after the hard brake ≥ 3.29 m |
| Pass a parked car and return | [avoid_parked_car.mp4](media/validation/avoid_parked_car.mp4) | closest distance while passing ≥ 0.48 m |

To record them again: [`validation/carla/present.sh`](validation/carla/present.sh) (needs Xephyr and Groot2; see the script header).

### Earlier development recordings

These were recorded with an earlier version of the stack (the priority-based behavior tree, before the constraint-based redesign and the fixes from the CARLA validation), so their numbers do not match the current code. They are kept because they cover cases the validation set does not: yellow lights, waiting behind an obstacle that cannot be passed, and a goal set by hand in RViz.

- [Route planning](media/Route%20planning.mp4): end-to-end route planning from an RViz2 goal pose to the vehicle following the global route.
- [Follow leading vehicle](media/Behavior%20Follow%20leading%20vechile.mp4): switches to follow mode behind a moving leading vehicle.
- [Avoid obstacle](media/Behavior%20Avoid%20Obstacle.mp4): avoidance maneuver around a static obstacle.
- [Wait behind](media/Behavior%20Wait%20Behinde.mp4): holds behind a static obstacle when avoidance isn't possible.
- [Red then green](media/Behavior%20Red%20Traffic%20then%20Green.mp4): stops at red, proceeds on green.
- [Yellow then red](media/Behavior%20Yollow%20Traffic%20then%20Red.mp4): decelerates at yellow, stops at red.
- [Intersection, green to red](media/Intersection%20handling%20from%20green%20to%20red.mp4): intersection crossing interrupted by a red light.
- [Intersection, red to green](media/Intersection%20handling%20from%20red%20to%20green.mp4): held at red, releases and drives through on green.
- [Obstacle avoidance](media/Obstacle%20Avoidance.mp4): Hybrid A* avoidance around a parked vehicle, returning to route.
- [Smooth trajectory tracking](media/Smooth%20trajectory%20tracking.mp4): cubic-spline-smoothed trajectory tracked by the controller.

## Repository layout

```
planning_stack/
├── README.md
├── media/                        ← demo videos (validation/ = current code)
├── validation/carla/             ← closed-loop CARLA scenarios and metrics
└── src/
    ├── planning_msgs/             ← custom ROS 2 message definitions
    ├── planning_stack_bringup/    ← top-level launch file + RViz2 config
    ├── map_builder/               ← point cloud → Lanelet2 map (Python), scorer
    ├── hd_map/                    ← map loader and queries for the planners (C++)
    ├── mission_planner/
    ├── behavior_planner/
    ├── local_planner/
    ├── velocity_profiler/
    └── controller/
```

`src/ros-bridge` (the CARLA ROS 2 bridge) is not vendored in this repo. See [Build](#build) for cloning it alongside.

## System requirements

| Component    | Version          |
| ------------ | ---------------- |
| OS           | Ubuntu 22.04 LTS |
| ROS 2        | Humble Hawksbill |
| CARLA        | 0.9.16           |
| Python       | 3.10+            |
| C++ standard | C++17            |
| Build tool   | colcon           |

The [CARLA validation](#carla-validation) results were produced on Ubuntu 24.04 with ROS 2 Jazzy, Python 3.12 and CARLA 0.9.16 (carla wheel from PyPI).

## Build

### 1. Get the CARLA ROS bridge

This stack depends on `carla_msgs`, `carla_ros_bridge`, and `derived_object_msgs` from the official CARLA ROS 2 bridge, which isn't vendored here:

```bash
git clone --recurse-submodules https://github.com/carla-simulator/ros-bridge.git src/ros-bridge
cd src/ros-bridge
./install_dependencies.sh
```

### 2. Install ROS 2 dependencies

```bash
sudo apt install -y \
  ros-humble-derived-object-msgs \
  ros-humble-behaviortree-cpp \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-visualization-msgs \
  ros-humble-ament-cmake \
  ros-humble-ament-cmake-gtest \
  ros-humble-lanelet2 \
  python3-colcon-common-extensions \
  python3-rosdep
pip3 install numpy scipy opencv-python pytest   # map_builder
```

### 3. Get CARLA 0.9.16

Download and extract the CARLA 0.9.16 package for Linux from the [official CARLA releases page](https://github.com/carla-simulator/carla/releases), then install the matching Python API wheel:

```bash
cd <CARLA_ROOT>/PythonAPI/carla/dist
pip3 install carla-0.9.16-cp310-cp310-linux_x86_64.whl
export PYTHONPATH=$PYTHONPATH:<CARLA_ROOT>/PythonAPI/carla
```

### 4. The Town01 map

The planners load [`src/hd_map/maps/Town01_lanelet2.osm`](src/hd_map/maps/Town01_lanelet2.osm), built by [`map_builder`](src/map_builder/README.md) from Town01's point cloud map (`Town01.pcd` from the `maps` folder of CARLA's [autoware-contents](https://bitbucket.org/carla-simulator/autoware-contents) repository). To rebuild it:

```bash
cd src/map_builder
python3 -m map_builder.build_map /path/to/Town01.pcd /tmp/town01_map
cp /tmp/town01_map/lanelet2_map.osm ../hd_map/maps/Town01_lanelet2.osm
```

### 5. Build the workspace

```bash
colcon build --cmake-args -DCMAKE_POLICY_VERSION_MINIMUM=3.5
source install/setup.bash
```

## Run

### One-command launch

```bash
ros2 launch planning_stack_bringup planning_stack.launch.py carla_root:=<CARLA_ROOT>
```

This starts, in order: CARLA (headless), Town01, the CARLA ROS bridge in passive mode with the ego vehicle, a real-time ticker, then the six planning nodes and RViz2 (about 40 s in total). Add `start_carla:=false` if CARLA is already running.

Two details matter in CARLA and are handled by the launch file:

- Vehicle: the ego is `vehicle.toyota.prius` (4.51 × 2.01 m, wheelbase 2.819 m) with a lean sensor set ([`config/carla_objects.json`](src/planning_stack_bringup/config/carla_objects.json)), and every node also loads [`config/prius.yaml`](src/planning_stack_bringup/config/prius.yaml). Two things are measured per vehicle in CARLA: the steering angle that steer = 1.0 produces, which `vehicle.max_front_steer` must be (about 62° for the Prius, [`validation/carla/steer_id.py`](validation/carla/steer_id.py)), and the throttle/brake response, stored as Autoware-style `accel_map.csv` / `brake_map.csv` ([`validation/carla/longitudinal_map.py`](validation/carla/longitudinal_map.py)) that the controller inverts. CARLA's pedals are far from linear (Prius at 8 m/s: brake 0.2 gives -2.1 m/s², 0.5 gives -8.3), so a linear acceleration-to-pedal scaling asks for the wrong deceleration. For another blueprint, run both scripts and pass your own file with `vehicle_params:=...`.
- Clock: the planning nodes run on wall-clock timers. In synchronous mode the bridge ticks CARLA as fast as it can, which with a light sensor set is several times faster than real time. [`carla_world.py`](src/planning_stack_bringup/scripts/carla_world.py) ticks the world once per 0.05 s of wall time instead, and the bridge runs passive.

### RViz2 workflow

1. Confirm the fixed frame is set to `map`.
2. Confirm the HD map markers are visible (lane centerlines, junction spheres).
3. In the RViz2 toolbar, select the **2D Goal Pose** tool.
4. Click and drag on the map to set a goal position and heading.
5. Watch the route appear as a white path, and the vehicle begin driving toward it.

| Display                  | Topic                                | Type        |
| ------------------------ | ------------------------------------- | ----------- |
| Lane centerlines         | `/hd_map/centerlines`                 | MarkerArray |
| Lane boundaries          | `/hd_map/boundaries`                  | MarkerArray |
| Junctions                | `/hd_map/junctions`                   | MarkerArray |
| Global route             | `/mission_planner/route_display`      | Path        |
| Local trajectory         | `/local_planner/debug/trajectory`     | Path        |
| Velocity profile markers | `/velocity_profiler/debug/markers`    | MarkerArray |
| Ego vehicle odometry     | `/carla/ego_vehicle/odometry`         | Odometry    |

## Topic architecture

```
CARLA bridge
  ├──▶ /carla/ego_vehicle/odometry         (nav_msgs/Odometry)
  ├──▶ /carla/ego_vehicle/objects          (derived_object_msgs/ObjectArray)
  ├──▶ /carla/traffic_lights/status        (carla_msgs/CarlaTrafficLightStatusList)
  └──▶ /carla/traffic_lights/info          (carla_msgs/CarlaTrafficLightInfoList)

RViz2
  └──▶ /goal_pose                          (geometry_msgs/PoseStamped)

mission_planner
  ├── sub: /carla/ego_vehicle/odometry
  ├── sub: /goal_pose
  ├── pub: /mission_planner/route          (planning_msgs/Route)  [transient_local]
  └── pub: /mission_planner/route_display  (nav_msgs/Path)        [transient_local]

behavior_planner
  ├── sub: /mission_planner/route          [transient_local]
  ├── sub: /carla/ego_vehicle/odometry
  ├── sub: /carla/ego_vehicle/objects
  ├── sub: /carla/traffic_lights/status
  ├── sub: /carla/traffic_lights/info      [transient_local]
  └── pub: /behavior_planner/behavior_command  (planning_msgs/BehaviorCommand)

local_planner
  ├── sub: /mission_planner/route          [transient_local]
  ├── sub: /carla/ego_vehicle/odometry
  ├── sub: /carla/ego_vehicle/objects
  ├── sub: /behavior_planner/behavior_command
  ├── pub: /local_planner/trajectory       (planning_msgs/Trajectory)
  └── pub: /local_planner/debug/trajectory (nav_msgs/Path)

velocity_profiler
  ├── sub: /local_planner/trajectory
  ├── sub: /carla/ego_vehicle/odometry
  ├── pub: /velocity_profiler/trajectory          (planning_msgs/Trajectory)
  ├── pub: /velocity_profiler/debug/speed_profile (std_msgs/Float32MultiArray)
  └── pub: /velocity_profiler/debug/markers       (visualization_msgs/MarkerArray)

controller
  ├── sub: /velocity_profiler/trajectory
  ├── sub: /carla/ego_vehicle/odometry
  └── pub: /carla/ego_vehicle/vehicle_control_cmd (carla_msgs/CarlaEgoVehicleControl)
```

## Custom messages (`planning_msgs`)

| Message                       | Used by                              | Description                                                                             |
| ------------------------------ | ------------------------------------- | ----------------------------------------------------------------------------------------- |
| `planning_msgs/Route`          | mission_planner → behavior_planner, local_planner | Ordered route waypoints with heading, curvature, and road-width metadata                |
| `planning_msgs/RouteWaypoint`  | Route                                 | Single waypoint with position, heading, curvature, road/lane half-widths, junction flag |
| `planning_msgs/BehaviorCommand`| behavior_planner → local_planner      | Lateral maneuver (lane follow or avoid), speed limit (minimum of all active limits), list of stops, binding reason |
| `planning_msgs/StopConstraint` | BehaviorCommand                       | One stop: distance ahead along the path and a `REASON_*` constant (traffic light, lead vehicle) |
| `planning_msgs/Trajectory`     | local_planner → velocity_profiler → controller | Ordered trajectory points with geometry, speed cap, and stop metadata                   |
| `planning_msgs/TrajectoryPoint`| Trajectory                            | Single point: pose, max velocity, profiled velocity, acceleration, timing, stop flag    |

## HD map summary (Town01)

| Item             | Value |
| ---------------- | ----: |
| Lanelets         |   108 (36 road lanes, 72 junction movements) |
| Junctions        |    12 (T junctions, 6 movements each) |
| Road recall against CARLA's lanes, within 0.5 m | 98.7 % |
| Centreline error, mean / p95 | 0.17 / 0.28 m |
| Lanelet2 routing graph errors | 0 |

## Key parameters

| Package | Parameter | Default | Description |
| --- | --- | --- | --- |
| behavior_planner | `normal_speed` | 8.0 m/s | Lane following speed |
| behavior_planner | `traffic_light_detection_distance` / `stop_line_margin` | 45.0 m / 1.0 m | Look for stop lines this far along the route; stop the front bumper this far before the line |
| behavior_planner | `leading_vehicle_detection_distance` | 40.0 m | Lead vehicle range (center to center) |
| behavior_planner | `minimum_avoidance_distance` | 3.0 m | Minimum runway for avoidance |
| behavior_planner | `standstill_gap` / `time_gap` | 3.0 m / 1.5 s | Following: bumper gap at standstill, time headway while moving |
| behavior_planner | `yellow_stop_decel` | 3.0 m/s² | Stop on yellow only if this deceleration is enough |
| behavior_planner | `avoidance_junction_clearance` | 30.0 m | No new avoidance this close to a traffic light |
| behavior_planner | `avoidance_trigger_distance` / `static_obstacle_confirm_ticks` | 25.0 m / 30 ticks | Request a pass only this close, and only for a car stopped for 3 s |
| local_planner | `collision_guard.margin` | 0.3 m | Clearance added to real obstacle size in the final collision check |
| local_planner | `hybrid_astar.max_iterations` | 15000 | A* search depth |
| local_planner | `hybrid_astar.heading_bins` | 72 | Heading discretization |
| local_planner | `obstacle_detection.lookahead` / `.inflation` | 30.0 m / 1.2 m | Obstacle detection range; clearance kept around obstacle circles |
| velocity_profiler | `cruise_speed` | 8.33 m/s | Nominal cruise speed |
| velocity_profiler | `a_max` | 2.0 m/s² | Maximum acceleration |
| velocity_profiler | `a_dec` | 3.0 m/s² | Maximum deceleration |
| velocity_profiler | `a_lat_max` / `curvature_window` | 2.5 m/s² / 2.0 m | Curve speed limit, using the largest curvature within ±2 m |
| controller | `controller.lookahead_distance` | 4.0 m | Pure Pursuit base lookahead (plus 0.3 s × speed, at least 3.0 m) |
| controller | `controller.speed_preview_time` / `speed_preview_min_distance` | 0.5 s / 0.5 m | Where on the profile the speed target is read |

## Design notes

### HD map

The map is built from Town01's point cloud and nothing else; CARLA's own lane data is used only to score it ([`map_builder`](src/map_builder/README.md)). The cloud has x, y, z only: no intensity, so no lane paint. The road is the flat surface that lies below its curbs; lanes come from the road's width, directions from right-hand traffic, and junction movements from geometry (every road arriving at a junction connects to every other road leaving it, no U-turns). It is written as a standard Lanelet2 map in Autoware's layout. `hd_map` loads it through Lanelet2's own C++ libraries: successors, predecessors and lane-change neighbours come from Lanelet2's routing graph, junctions from the lanelets tagged `turn_direction`. Traffic lights are not stored in the map; the behavior planner reads their position and state from the CARLA ROS bridge at runtime.

### Mission planner

Lanelet snapping looks within 2 m, then 5 m, for a lane whose heading is within 90 degrees of the pose. If none is found the pose is rejected rather than snapped by position alone, which could pick the opposite-direction lane and send A* on a loop around the town. The A* step cost is the driven distance into the next lanelet (connection gap plus lanelet length), and the heuristic is the straight-line distance from the end of the current lanelet to the end of the goal lanelet. That heuristic never overestimates the remaining cost, so A* returns optimal lanelet sequences; a test checks this against Dijkstra. Route waypoints carry curvature, road half-width, and lane half-width metadata for downstream use.

### Behavior planner

The tree separates two kinds of decision. The lateral maneuver (keep lane or avoid a parked car) is an exclusive choice, made by a Fallback. Longitudinal constraints are not exclusive: a red light and a car ahead are both active at once, so every constraint node runs every tick and adds to the command. Speed limits combine by taking the minimum and every stop is listed; the local planner obeys the nearest stop. An earlier version used one priority Fallback for everything, which picked a single behavior per tick: a red light hid a car stopped before the stop line, and a car queued at a red could be treated as a parked car to overtake. Traffic lights are matched by their stop line, not their pole: each CARLA light's trigger volume sits on the lane it controls, centered on the line, and the planner keeps the light whose line lies on the route ahead of the front bumper, measuring the distance along the route. Condition nodes access the context through a read-only `ConditionView` (plus avoidance-latch mutators), and action nodes through a write-only `ActionView`, so cross-writes between behavior tree nodes are not possible. The BT tick loop releases the context mutex before calling `tickOnce()`; this is safe under the single-threaded `rclcpp::spin` executor the node requires, but would need re-checking under a multi-threaded executor.

### Local planner

The local planner node is split into independently testable helper classes (`ObstacleProcessor`, `AvoidanceLatch`, `StopLatch`), with the node itself as a thin ROS wrapper. The Hybrid A* grid key packs x, y, and heading each into 16 bits, supporting up to 65535 heading bins (72 by default). Obstacle avoidance uses Hybrid A* with a Dubins-path heuristic, constrained to a corridor made of the ego lane and the lane to its left (never the verge), with the avoidance goal set past the obstacle so the path returns to the route automatically. The end of the route is treated as a stop once it is inside the planning horizon, so the car slows for the goal.

### Velocity profiler

The profiler runs a forward pass (acceleration limit), zeroes speed at and after every stop point, then runs a backward braking pass over the whole profile so that any drop in the speed cap (a curve, a speed-limited zone, a stop) gets a feasible ramp. Both limit sweeps run once more at the end, so the output satisfies `a_max` and `a_dec` between every pair of points. The curve cap uses the largest curvature within ±2 m of each point, because the car lags the path and would otherwise accelerate while still turning out of a corner. On top of that, a QP jerk filter (OSQP, in the spirit of Autoware's jerk-filtered smoother) bounds jerk to ±1.5 m/s³ with soft limits, never exceeds the forward/backward speeds, and starts from the acceleration of the previous plan so consecutive plans join smoothly. It replaced an earlier jerk heuristic that set the speed next to the car to 0 m/s on short windows, a phantom stop that left the car stuck behind a queued vehicle in CARLA. Stop points come from the `is_stop_point` flag set by the local planner.

### Controller

Pure Pursuit uses a speed-scaled dynamic lookahead, `Ld = max(min_Ld, base_Ld + gain × speed)`: a longer lookahead keeps tracking stable at speed, and a short one keeps it tight at low speed. The speed target is read from the profile 0.5 s (at least 0.5 m) ahead of the car rather than at the 3-4 m steering lookahead, and the profile's planned acceleration is fed forward; reading speed at the lookahead made the car crawl to stop lines, and PID alone followed the planned braking and acceleration much too gently. CARLA uses a left-positive steering convention opposite to the ROS mathematical convention, so the controller inverts sign before publishing (`command.steer = -filtered_steer`). Stale trajectory/odometry detection uses wall-clock reception time rather than message timestamps, so the controller stays safe during rosbag replay with non-monotonic simulation timestamps.

## CARLA validation

[`validation/carla`](validation/carla) drives the full stack closed loop in CARLA 0.9.16 (Town01) and judges each run from CARLA's own ground truth, not from the stack's topics: bounding-box distances between the ego and other actors, CARLA collision and lane-invasion sensors, the ego pose against the route, and the traffic light's stop waypoint. The runner owns the simulation clock (synchronous mode, 0.05 s steps at wall-clock pace), restarts the planning nodes for every scenario, places the actors, sets the lights (for a red light, the cross street is green) and sends the goal. The ego is `vehicle.toyota.prius`; it replaced the earlier `vehicle.micro.microlino` because its throttle and brake respond progressively (of the stock cars tried, the Lincoln MKZ locks up at brake 0.05 and the Microlino barely brakes harder at 0.5 than when coasting).

| Scenario | What it checks |
| --- | --- |
| `turns_course` | 520 m route with 3 left and 3 right junction turns, all lights green: reaches the goal, offset from the route in turns, lateral acceleration, no solid-line crossing |
| `red_light` | Approach a red light at speed: stop before the line, never cross it while red, go on green |
| `queue_at_red` | A car is already waiting at the red: stop behind it, not at the line, and follow it through on green |
| `follow_then_hard_brake` | Follow a car at 4 m/s, then the car brakes to a stop at full brake: gap, speed, and stopping behind it |
| `avoid_parked_car` | A car parked in the ego lane on a straight: pass it through the oncoming lane and return |

Three full runs of all five scenarios on the final code with the Prius, with the planners on the Lanelet2 map built from Town01's point cloud (15/15 passed, no collisions, no solid-line crossings, the runner never fell behind real time):

| Scenario | Passed | Collisions | Measured (worst case over runs) |
| --- | ---: | ---: | --- |
| `turns_course` | 3/3 | 0 | max offset from route in turns ≤ 0.96 m; peak lateral acceleration ≤ 2.98 m/s² |
| `red_light` | 3/3 | 0 | front bumper before the stop line 1.03–1.15 m; start after green ≤ 2.00 s |
| `queue_at_red` | 3/3 | 0 | gap to the queued car 3.32–3.58 m; start after green ≤ 1.00 s |
| `follow_then_hard_brake` | 3/3 | 0 | following gap at 4 m/s 10.73–11.33 m; following speed 4.02–4.03 m/s; gap after the lead brakes hard ≥ 3.29 m |
| `avoid_parked_car` | 3/3 | 0 | closest body-to-body distance while passing ≥ 0.48 m |

With the earlier Microlino (2.2 m long, 1.5 m wheelbase) the same runs gave turn offset ≤ 0.61 m, peak lateral acceleration ≤ 3.49 m/s², stop line 1.41–1.47 m, queue gap 3.41–3.63 m and passing distance ≥ 0.57 m. Moving to the Prius took three changes found by these runs: a road-wheel steering rate of 0.6 rad/s instead of the small design vehicle's 0.17 (with it the car steered too late and ran wide into the curb), the avoidance return goal two car lengths past the obstacle instead of one (with one, the longer car cut back while its rear was still beside the parked car: 0.08 m clearance), and following a moving leader by speed instead of a stop point (below).

Peak lateral acceleration in the turns is 2.67-2.98 m/s², against the 2.5 m/s² the profile plans (see [Known limits](#known-limits)). The stop line margin is 1.03-1.15 m against the 1.0 m target. `max_decel` in every run is 17-23 m/s² for a fraction of a second at the final stop: below about 1.5 m/s any brake value locks the Prius in CARLA (measured open loop), so each stop ends with a short lock. The following gap is discussed in Known limits as well.

Run it with CARLA up and the workspace sourced:

```bash
./CarlaUE4.sh -RenderOffScreen -quality-level=Low &
validation/carla/run.sh /tmp/carla_validation
python3 validation/carla/summarize.py /tmp/carla_validation
```

### What the CARLA runs found

The unit tests and the kinematic simulation passed before any of these were found. Each one was fixed and re-run in CARLA; most also got a unit test.

- Blind to traffic lights. The bridge publishes light status latched and only on change; the behavior planner subscribed volatile and saw no state until a light changed. It now subscribes transient-local.
- Stopped inside the junction, then ran the red. The planner stopped at the light pole, which in Town01 stands about 7 m past the stop line, and selected lights by a heading cone around the pole. Waiting next to the pole, the light left the cone, the stop released and the car drove through the red. Lights are now matched by the stop line from their trigger volume, measured along the route.
- Overshot the goal by 6 m. The route end was not a stop, so the car arrived at 7 m/s and braked at about 11 m/s² once within 1.5 m. The local planner now treats the route end as a stop inside its horizon.
- Crawled the last metres to a stop. The controller read its speed target at the 3-4 m steering lookahead, which reads 0 m/s long before the line (12 s at 0.2-0.3 m/s). Reading it 0.5 s ahead fixed that but exposed two more effects: at standstill a zero-length preview reads 0 m/s (the car never pulled away), and because the profile restarts from the measured speed, PID alone followed it far too gently (2.8 m/s peak on a 45 m approach). Hence the 0.5 m minimum preview and the acceleration feedforward.
- Stuck 1.7 m behind a queued car. The velocity profiler's jerk-smoothing pass set the point next to the car to 0 m/s on short accelerate-then-brake windows, a phantom stop. The pass was removed, and later replaced by the QP jerk filter, which keeps about 0.9 m/s there.
- Speed oscillating between 2.4 and 6.5 m/s while following. The lead vehicle was searched only 20 m ahead, about where the 15 m time gap at 8 m/s ends, so the leader dropped in and out of range. The range is now 40 m.
- Planned an overtake onto the verge. The avoidance corridor was centered on the ego lane with a 5.2 m half-width, so it included the verge, and Hybrid A* took the pass to the right into the vegetation. The corridor is now the ego lane plus the lane to its left.
- Overtook a car that had just braked. A stopped leader counted as parked after 0.5 s. It now needs 3 s, and a pass is cancelled if the car pulls away before the ego leaves its lane.
- 0.25 m clearance when passing. Pure Pursuit cuts about 0.4 m off the S-shaped pass; obstacle inflation went from 0.8 to 1.2 m. Two Hybrid A* parameters that looked like they controlled this (`obstacle_inflation`, `obstacle_lookahead`) were never read, and were removed.
- Peak lateral acceleration at turn exit. The car lags the path, so the profile let it accelerate while it was still turning out of the corner. The curve cap now looks ±2 m around each point.

## Tests

110 gtest cases, run with `colcon test` (no simulator needed), plus the map builder's Python tests (`python3 -m pytest src/map_builder/tests`):

| Package | Tests | What they check |
| --- | ---: | --- |
| `hd_map` | 12 | Loading the Lanelet2 map built from Town01's point cloud: 12 T junctions with 6 movements each, no dead ends, symmetric connectivity, successors starting where lanes end, left boundaries on the left, lookups and unknown ids |
| `mission_planner` | 19 | Heading-aware lane snapping, route content and trimming through a T junction, a route between every pair of the 36 road lanes (1260 routes), and A* optimality: on 56 start/goal pairs the route cost matches an independent Dijkstra search, a pose with no matching lane rejected instead of snapped by position; route enrichment (lane widths, curvature continuity) |
| `behavior_planner` | 20 | Constraint rules: limits combine by minimum in any order, the nearest stop binds, the yellow dilemma zone, time-gap following (a moving leader followed by speed, a stop only below the RSS safe gap), and a car queued before a red light stopping the ego behind the car. Traffic lights: the stop line from a real Town01 light's trigger volume matches CARLA's stop waypoint, the line on the route wins over a red for the cross street, the light stays selected while waiting at the line, passed lines are ignored |
| `local_planner` | 16 | Hybrid A* finds paths in open space and around an obstacle inside the road corridor, every step respects the minimum turning radius, and blocked or invalid goals fail cleanly; cubic spline keeps endpoints, spacing, straight lines and circle curvature; stops are placed exactly; the collision guard stops before a car in the lane but not beside one parked near the lane edge; the node itself over ROS (stops when far off the route outside avoidance, keeps the goal stop at the goal) |
| `velocity_profiler` | 20 | Acceleration and braking limits hold between every pair of points (including curve entry and speed-limited zones), the curve limit applies at the ego's own position and still holds 1 m after a curve, no phantom stop before a nearby stop, stops and caps are respected, and invalid parameters are rejected; the jerk-filter QP bounds jerk from rest and into a stop, never exceeds the forward/backward speeds, and joins the previous plan's acceleration in a receding-horizon loop |
| `controller` | 23 | Pure Pursuit steering sign and geometry (a circle of radius R gives `atan(L / R)`), saturation, speed-command clamping, the speed target read near the car rather than at the steering lookahead, pulling away from standstill, vehicle-model limits, and three closed-loop runs on the kinematic model; the stop-zone brake, and the measured throttle/brake map (inverse, coasting, monotonic repair, CSV loading) |

The closed-loop controller tests drive the kinematic bicycle model with the tuned YAML gains, a 20 Hz loop and the steering-rate limit:

| Scenario | Max cross-track error |
| --- | ---: |
| Straight line at 5 m/s, starting 1.5 m off the path (after 15 s) | < 0.001 m |
| Circle, R = 20 m, at 5 m/s (after 10 s) | 0.19 m |
| 90° junction turn, R = 6 m, at its 3.9 m/s curve limit, 100 ms steering delay | 0.72 m |
| 90° junction turn, R = 8 m, at its 4.5 m/s curve limit, 100 ms steering delay | 0.53 m |

The remaining error in turns is the usual Pure Pursuit corner-cutting. The lookahead (4 m base) is a trade-off: the earlier 6 m base cut the R = 6 m turn by 1.18 m, and bases of 3 m or less become unstable on that turn once 200 ms of steering delay is added. The turn test fails if the lookahead is lengthened back. These numbers come from the kinematic model; the CARLA runs are in [CARLA validation](#carla-validation). `behavior_planner/tests/` also holds two helper scripts that publish fake obstacles for manual testing.

## Known limits

- The map has no lane paint to measure (the point cloud has none): lane count and directions are inferred from the road's width and right-hand traffic. That is exact for Town01's two-lane streets; on streets with parking strips (Town03, Town05) the lane layout is wrong, and roads without curbs are not found (see [`map_builder`](src/map_builder/README.md#limits)).
- The planners have been run on Town01 only.
- The controller implements Pure Pursuit only; Stanley and optimization-based controllers (MPC/MPPI) are not implemented.
- The controller steers the front wheels only. The vehicle model has a counter-phase rear-steering mode, but CARLA's control message has a single steering field, so the node refuses to start with it enabled.
- The CARLA scenarios use one vehicle (the Prius), one town and one instance of each situation; they show the behaviors work, not how often they fail across many variations.
- A pass uses the oncoming lane with no check for oncoming traffic; the scenarios have none.
- Lead-vehicle distances are straight-line forward distances (traffic lights are measured along the route), so behind a car in a curve the stop comes slightly early.
- Following settles at 10.7-11.3 m at 4 m/s rather than the 9 m that 3 m + 1.5 s × 4 m/s gives. It is steady (±0.1 m in a run), not oscillating. An earlier cause is fixed: a stop point behind the moving leader capped the speed at what still allowed stopping there (13.4 m with the Prius); a moving leader is now followed by speed (`v_lead + 0.3 · (gap - desired)`) with a stop only below the RSS safe gap. The remaining ~2 m offset is not explained yet.
- Every stop ends with a short lock (17-23 m/s² for a fraction of a second): in CARLA any brake below about 1.5 m/s locks the Prius. The controller brakes from the measured map and coasts when drag is enough, but it cannot avoid the last lock.
- In the turns lateral acceleration peaks at up to 2.98 m/s² against the planned 2.5 m/s². The car enters these turns at full speed and lags the path; the ±2 m curvature window fixed the turn exits but not all of it.
- The closed-loop controller numbers in [Tests](#tests) come from a kinematic model; the CARLA numbers are in [CARLA validation](#carla-validation).
- The behavior planner's BT tick loop assumes a single-threaded executor (see [Design notes](#design-notes)).
