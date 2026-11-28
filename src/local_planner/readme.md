# Local Planner

## Overview

This package implements the local planning layer for the autonomous driving planning stack.

It converts the mission planner global route into a short-horizon local trajectory that can be consumed by the velocity profile generator and controller.

The local planner uses:

- Mission planner route waypoints
- CARLA ego vehicle odometry
- CARLA detected objects
- Behavior planner commands
- Hybrid A* for static obstacle avoidance
- Cubic spline smoothing for local trajectory quality

Published outputs:

- `/local_planner/trajectory`
- `/local_planner/debug/trajectory`

## Purpose

The local planner turns the global route into a local trajectory the car can drive without hitting obstacles.

The local planner is responsible for:

- following the route from the mission planner
- respecting behavior decisions from the behavior planner
- generating short-horizon trajectory points
- applying per-point speed constraints
- marking stop points for downstream velocity planning
- planning around static obstacles when avoidance is requested
- keeping avoidance maneuvers inside the route road corridor

It does not handle:

- global route search
- behavior decision making
- velocity time-parameterization
- throttle, brake, or steering control

## System Design

The package is divided into five parts:

1. Pure C++ Hybrid A* planner (`hybrid_astar`)
2. Pure C++ cubic spline smoother (`cubic_spline`)
3. Obstacle processor helper (`obstacle_processor`)
4. Avoidance latch state machine (`avoidance_latch`)
5. Stop latch state machine (`stop_latch`)
6. ROS 2 local planner node (`local_planner_node`)

The three helper classes own all business logic and are independently testable without ROS. The node is a thin ROS wrapper that delegates to them.

Pipeline:

```text
Mission Planner Route + Ego Odometry + Objects + Behavior Command
        ↓
LocalPlannerNode
        ↓
ObstacleProcessor → filtered obstacle circles
        ↓
Route Progress Tracking + Behavior Constraint Mapping
        ↓
Route Interpolation + Cubic Spline Smoothing, or Hybrid A* (via AvoidanceLatch)
        ↓
Nearest stop applied (clip + creep zone), traffic-light stop latch (via StopLatch)
        ↓
Collision guard on the final path
        ↓
planning_msgs/Trajectory + nav_msgs/Path Debug Output
```

## Helper Classes

### ObstacleProcessor

Converts raw CARLA object messages into inflated obstacle circles. Handles ego-vehicle filtering, 3-circle decomposition of long objects, longitudinal/lateral gating, and `obstacleAhead()` queries.

### AvoidanceLatch

Manages the committed Hybrid A* path state machine. Once a valid avoidance path is found, it is latched and followed until the obstacle is confirmed passed. Includes failure counting and auto-release after `kMaxFailures = 20` consecutive A* failures.

### StopLatch

Manages the committed stop-point state machine for traffic lights. When a traffic-light stop brings the ego within `stop_commit_distance`, the location is latched so a one-cycle dropout of the light state cannot re-accelerate the vehicle. Lead-vehicle stops are not latched, because they move with the leader. While the latch holds, any nearer stop (a car in front) is still applied on top of it. The latched trajectory has a point every 0.5 m to the stop (with only a few points the speed profile ramped linearly to zero and the car crawled), and the latch releases after the light has been clear for 10 ticks (1 s).

## Behavior command handling

The behavior planner sends a lateral `maneuver`, a `speed_limit` and a list of `stops` (see `planning_msgs/BehaviorCommand`). The local planner:

- builds the path from the maneuver: route following for lane follow, Hybrid A* for avoidance
- caps every point at `speed_limit`
- ends the path at the nearest stop (`clipAtDistance`), on whichever path is active, and caps speed at `stop_creep_speed` over the last `stop_creep_distance`
- treats the end of the route as a stop once it is inside the planning horizon, so the car slows down for the goal (without it, it arrived at 7 m/s, braked at about 11 m/s² and stopped 6 m past the goal in CARLA)
- runs a collision guard on the final path in every mode (`clipBeforeCollision`)

The helpers live in `include/local_planner/trajectory_constraints.hpp` and are unit-tested.

## Collision guard

The last step before publishing checks the final path against the current obstacles and stops before the first point whose footprint hits one, whatever the behavior planner decided. It uses the obstacle circles with the planning inflation removed plus `collision_guard.margin` (0.3 m). The full inflation is right for choosing an avoidance path but would stop the vehicle next to cars parked near the lane edge.

## Hybrid A* Planner

Hybrid A* is used for kinematically feasible local obstacle avoidance.

The planner uses:

- continuous vehicle pose
- discretized 3D grid (x, y, heading)
- bicycle model arc integration
- steering angle samples
- obstacle collision checking with vehicle footprint
- route corridor boundary checking
- Dubins-path heuristic (all 6 variants: LSL, RSR, LSR, RSL, RLR, LRL)

Grid key packing uses 16 bits per field (x, y, heading), supporting up to 65535 heading bins without aliasing.

## Collision Checking

Obstacle collision checking uses inflated circular obstacles.

Objects are decomposed into up to 3 circles aligned with the ego heading. The ego heading is used rather than the obstacle's own yaw because CARLA often reports obstacle yaw as identity (0°) regardless of actual orientation.

Hybrid A* checks the vehicle footprint using multiple samples along the vehicle body.

## Route corridor constraint

For avoidance the corridor is the ego lane plus the lane to its left: the route runs on the ego lane center, so the band from the right edge of the ego lane to the left edge of the next lane is centered one `lane_half_width` to the left, with a half-width of two lane half-widths minus `road_boundary_margin`. The pass can use the oncoming lane but never the verge on the right. (An earlier corridor was centered on the ego lane with a 5.2 m half-width, and in CARLA Hybrid A* planned a pass onto the right verge into the vegetation.)

## Cubic spline smoothing

The planner can smooth generated paths using a natural cubic spline. The smoothed result is safety-checked before use; if it fails validation the raw path is used instead. Smoothing is disabled for avoidance paths, since the spline may cut through inflated obstacle circles.

## ROS 2 Interfaces

### Subscribed Topics

| Topic                                  | Type                                    | Description                   |
| -------------------------------------- | --------------------------------------- | ----------------------------- |
| `/mission_planner/route`             | `planning_msgs/msg/Route`             | Global route from the mission planner      |
| `/carla/ego_vehicle/odometry`        | `nav_msgs/msg/Odometry`               | Current ego vehicle pose      |
| `/carla/ego_vehicle/objects`         | `derived_object_msgs/msg/ObjectArray` | Detected objects from CARLA   |
| `/behavior_planner/behavior_command` | `planning_msgs/msg/BehaviorCommand`   | Maneuver, speed limit and stops |

### Published Topics

| Topic                               | Type                             | Description                                |
| ----------------------------------- | -------------------------------- | ------------------------------------------ |
| `/local_planner/trajectory`       | `planning_msgs/msg/Trajectory` | Local trajectory for the velocity profiler |
| `/local_planner/debug/trajectory` | `nav_msgs/msg/Path`            | Debug path visualization for RViz2         |

## Parameters

The main parameter file is:

```text
config/local_planner_params.yaml
```

### Vehicle Model

```yaml
vehicle:
  lf: 0.7725
  lr: 0.7725
  wheelbase: 1.545
  width: 1.45
  length: 2.3
  max_steering_angle: 0.2792
  max_steering_rate: 0.17
  min_turning_radius: 5.39
```

### Input Topics

```yaml
input:
  route_topic: "/mission_planner/route"
  odometry_topic: "/carla/ego_vehicle/odometry"
  objects_topic: "/carla/ego_vehicle/objects"
  behavior_command_topic: "/behavior_planner/behavior_command"
```

### Output Topics

```yaml
output:
  trajectory_topic: "/local_planner/trajectory"
  debug_trajectory_topic: "/local_planner/debug/trajectory"
  publish_rate: 10.0
  frame_id: "map"
```

### Path Following

```yaml
path_following:
  enable_smoothing: true
  lookahead_distance: 30.0
  min_waypoint_spacing: 0.5
  output_points: 100
```

### Route Trimming

```yaml
path_trim:
  search_window_size: 100
  look_behind_points: 2
  max_cross_track_error: 3.0
  goal_reached_threshold: 1.5
```

Outside an avoidance maneuver, `max_cross_track_error` is a hard limit: once the ego is farther than this from the nearest route waypoint, the node stops building a trajectory from the route and publishes a fallback stop instead (`cross_track_error_exceeded`). Avoidance is exempt, since it intentionally runs the ego this far from the global route by design; the check only applies once lane-following resumes.

### Obstacle Detection

```yaml
obstacle_detection:
  lookahead: 30.0
  inflation: 1.2               # clearance around obstacle circles; 0.8 left 0.25 m in CARLA
  corridor_width_multiplier: 1.5
  ego_filter_multiplier: 0.5
  road_boundary_margin: 0.1
  avoidance_corridor_multiplier: 3.0
  min_avoidance_corridor_half_width: 5.2
  avoidance_release_distance: 8.0
```

### Hybrid A*

```yaml
hybrid_astar:
  grid_resolution: 0.5
  heading_bins: 72
  steering_samples: 11
  step_size: 0.8
  max_iterations: 15000
  heuristic_weight: 1.2
  goal_position_tolerance: 1.5
  goal_heading_tolerance: 0.35
```

### Behavior Constraints

```yaml
behavior:
  stop_creep_speed: 1.0       # speed cap over the last stop_creep_distance before a stop
  stop_creep_distance: 1.0
  stop_commit_distance: 4.0   # latch a traffic-light stop once this close to it

collision_guard:
  enabled: true
  margin: 0.3                 # [m]
```

## Package Structure

```text
local_planner/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── local_planner_params.yaml
├── include/local_planner/
│   ├── avoidance_latch.hpp
│   ├── cubic_spline.hpp
│   ├── hybrid_astar.hpp
│   ├── local_planner_node.hpp
│   ├── obstacle_processor.hpp
│   ├── planning_types.hpp
│   ├── stop_latch.hpp
│   └── trajectory_constraints.hpp
├── launch/
│   └── local_planner.launch.py
├── src/
│   ├── avoidance_latch.cpp
│   ├── cubic_spline.cpp
│   ├── hybrid_astar.cpp
│   ├── local_planner_node.cpp
│   ├── local_planner_node_main.cpp
│   ├── obstacle_processor.cpp
│   ├── stop_latch.cpp
│   └── trajectory_constraints.cpp
└── tests/
    ├── test_local_planner.cpp         (HybridAStar, CubicSpline, TrajectoryConstraints)
    └── test_local_planner_node.cpp    (LocalPlannerNode end-to-end via real ROS pub/sub)
```

`local_planner_node.cpp` and `local_planner_node_main.cpp` are split so the node class builds into `local_planner_node_lib`, a static library tests can link against without pulling in a second `main()`.

## Dependencies

- Ubuntu 22.04
- ROS 2 Humble
- CARLA 0.9.16
- C++17

ROS dependencies:

- `rclcpp`
- `nav_msgs`
- `geometry_msgs`
- `derived_object_msgs`
- `tf2`
- `tf2_geometry_msgs`
- `planning_msgs`
- `ament_cmake`

## Build

```bash
colcon build --packages-up-to local_planner
source install/setup.bash
```

## Run

Start CARLA first:

```bash
cd ~/CARLA_0.9.16
./CarlaUE4.sh
```

Start the CARLA ROS bridge:

```bash
ros2 launch carla_ros_bridge carla_ros_bridge_with_example_ego_vehicle.launch.py
```

Launch the upstream planning modules:

```bash
ros2 launch mission_planner mission_planner.launch.py
ros2 launch behavior_planner behavior_planner.launch.py
```

Launch the local planner:

```bash
ros2 launch local_planner local_planner.launch.py
```

## RViz2 Workflow

Set the fixed frame to `map`. Useful topics to visualize:

- `/mission_planner/route_display`
- `/local_planner/debug/trajectory`

## Expected Behavior

| Behavior command                     | Local planner output                                        |
| ------------------------------------ | ----------------------------------------------------------- |
| Lane follow, no stops                | Route-following trajectory capped at `speed_limit`, ending at the goal once it is in range |
| Lane follow with stops               | Route-following trajectory ending at the nearest stop       |
| Avoid                                | Hybrid A* trajectory around the obstacle, clipped at a stop if any |
| Any, with an obstacle on the path    | Trajectory ends before the obstacle (collision guard)       |
