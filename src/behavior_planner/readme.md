# Behavior Planner

## Overview

This package implements the behavior planning layer for the autonomous driving planning stack.

It decides the lateral maneuver (keep lane or avoid a parked car) and the speed and stop constraints that the downstream local planner and velocity profiler must respect.

The behavior planner uses:

- Global route from the mission planner
- CARLA ego vehicle odometry
- CARLA object detections
- CARLA traffic light status and information
- BehaviorTree.CPP for behavior arbitration
- Optional Groot2 live monitoring

Published output:

- `/behavior_planner/behavior_command`

## Purpose

The behavior planner turns the current situation into two kinds of output:

- a lateral maneuver, which is an exclusive choice: keep the lane, or avoid a static obstacle
- longitudinal constraints, which combine: a speed limit and a list of stops

Constraints combine because several can be active at once. A red light and a car stopped before the stop line are both real; the planner reports both and the nearer stop wins. Speed limits combine by taking the minimum, so whichever behavior is most restrictive binds.

It does not generate the final geometric trajectory, search the global route, run Hybrid A*, generate the velocity profile or track the trajectory. Those are handled by the mission planner, local planner, velocity profiler and controller.

## System Design

The package is divided into four main parts:

- ROS 2 behavior planner node
- shared behavior context
- BehaviorTree.CPP condition nodes
- BehaviorTree.CPP action nodes

Pipeline:

```text
Mission Route + Odometry + Objects + Traffic Lights
        ↓
BehaviorPlannerNode
        ↓
BehaviorContext
        ↓
BehaviorTree.CPP Main Tree
        ↓
BehaviorCommand (maneuver + speed limit + stops)
        ↓
Local Planner / Velocity Profiler
```

## Behavior planner node

The ROS 2 node owns the subscriptions, publisher, behavior tree factory, and tick timer.

Main files:

- `include/behavior_planner/behavior_planner_node.hpp`
- `src/behavior_planner_node.cpp`

Responsibilities:

- load planner parameters
- subscribe to route, odometry, objects, and traffic light topics
- fuse traffic light status with traffic light position
- update derived behavior state
- register custom BehaviorTree.CPP nodes
- load the behavior tree XML file
- tick the behavior tree at a fixed rate
- publish `planning_msgs/msg/BehaviorCommand`
- optionally expose the tree to Groot2

## Behavior Context

The behavior context acts as the shared blackboard between ROS callbacks and behavior tree nodes.

Main files:

- `include/behavior_planner/behavior_context.hpp`: declarations, enums, structs, ConditionView, ActionView
- `src/behavior_context.cpp`: all method implementations

It stores:

- latest ego odometry
- latest global route
- filtered objects
- fused traffic light entries
- selected leading vehicle
- relevant traffic light state
- goal reached flag
- hysteresis counters
- current behavior command
- planner parameters

The context also provides helper logic for:

- ego yaw extraction
- ego speed calculation
- distance-to-point calculation
- forward projection distance
- lateral distance to route
- leading vehicle selection
- relevant traffic light selection
- goal reached detection
- hysteresis updates

### Narrow access interfaces

Condition and action nodes access the context through two narrow view classes rather than the raw shared pointer:

- **`ConditionView`**: read-only access to all context fields, plus named mutators for avoidance latch state only. Prevents conditions from accidentally writing fields they don't own.
- **`ActionView`**: write access to `current_command` only, plus read access to the small set of fields actions need to populate it. Prevents actions from writing any other context field.

## Behavior tree

The tree is defined in `behavior_trees/main_tree.xml`:

```text
BehaviorRoot (Sequence)
├── LateralManeuver (Fallback: exactly one applies)
│   ├── AvoidStaticObstacle (Sequence)
│   │   ├── IsLeadingVehicleDetected
│   │   ├── IsLeadingVehicleStatic
│   │   ├── IsClearOfJunction
│   │   ├── IsAvoidancePossible
│   │   └── RequestAvoidance
│   └── KeepLane
└── LongitudinalConstraints (Sequence: every node always runs)
    ├── ApplyTrafficLightConstraint
    └── ApplyLeadVehicleConstraint
```

Before each tick the node resets the command to "keep lane at `normal_speed`, no stops". Nodes only tighten it: they lower the speed limit or add stops. After the tick the node sets `reason` to the binding constraint (the nearest stop, otherwise the speed limit) and publishes.

An earlier version used one priority Fallback for everything (traffic light, avoid, wait, follow, lane), which picked a single behavior per tick. That hid constraints from lower branches: a red light hid a car stopped before the stop line, and a car queued at a red light could be treated as a parked car to overtake.

## Condition nodes

Condition nodes read the context through `ConditionView` and return `SUCCESS` or `FAILURE` (`include/behavior_planner/conditions.hpp`, `src/conditions.cpp`).

| Condition                  | Purpose                                                                                      |
| -------------------------- | -------------------------------------------------------------------------------------------- |
| `IsLeadingVehicleDetected` | A stable leading object exists ahead on the route                                            |
| `IsLeadingVehicleStatic`   | The leading object is confirmed static                                                       |
| `IsClearOfJunction`        | No relevant traffic light within `avoidance_junction_clearance` (a latched avoidance is kept) |
| `IsAvoidancePossible`      | Obstacle within `avoidance_trigger_distance` with enough runway; owns the avoidance latch, stall detection and release, and cancels the pass if the obstacle starts moving before the ego has left its lane |

## Action nodes

Action nodes write the command through `ActionView` (`include/behavior_planner/actions.hpp`, `src/actions.cpp`). The combination rules are plain functions in `include/behavior_planner/constraints.hpp`, unit-tested in `tests/test_constraints.cpp`.

| Action                        | Effect on the command                                                                 |
| ----------------------------- | ------------------------------------------------------------------------------------- |
| `RequestAvoidance`            | maneuver = avoid; speed limit lowered to `avoidance_speed`                             |
| `KeepLane`                    | maneuver = lane follow                                                                 |
| `ApplyTrafficLightConstraint` | stop the front bumper `stop_line_margin` before the stop line when red, or yellow and stoppable at `yellow_stop_decel` |
| `ApplyLeadVehicleConstraint`  | stopped leader: stop `standstill_gap` behind it; moving leader: speed limit `v_lead + gain × (gap − desired)`, stop only below the RSS safe gap |

## Behavior command

`planning_msgs/msg/BehaviorCommand`:

| Field         | Meaning                                                                        |
| ------------- | ------------------------------------------------------------------------------ |
| `maneuver`    | `MANEUVER_LANE_FOLLOW` or `MANEUVER_AVOID_OBSTACLE`                            |
| `speed_limit` | Upper bound on speed everywhere on the path [m/s]; minimum of all active limits |
| `stops`       | All active stops (`planning_msgs/StopConstraint`: distance ahead + reason)     |
| `reason`      | The binding constraint, for logs                                               |

Stop reasons are the `REASON_*` constants of `StopConstraint`, shared by both planners.

## Leading vehicle and following

Objects from CARLA are filtered by ego radius, forward distance, detection range and lateral distance to the route; the closest valid object ahead is the leading vehicle.

Following uses a constant time gap, `desired = standstill_gap + time_gap × ego speed`. A stopped leader (below `static_speed_threshold`) gets a stop point `standstill_gap` between bumpers behind it. A moving leader is followed by speed: `limit = v_lead + follow_gap_gain × (bumper_gap − desired)`, so the gap converges to the time gap. A stop behind a moving leader is added only when the gap falls below the RSS safe distance, `standstill_gap + v_e·ρ + v_e² / (2 a_ego) − v_l² / (2 a_lead)` (`follow_reaction_time`, `follow_ego_brake_decel`, `follow_leader_brake_decel`). Keeping a stop behind a moving leader at all times made the speed profile cap the speed at what still allowed stopping there, and the gap settled at 13.4 m instead of 9 m at 4 m/s in CARLA.

While the avoidance maneuver is active, the leading object is the obstacle being passed, so no lead-vehicle stop is added for it.

## Static obstacle handling

A leading object slower than `static_speed_threshold` is treated as static once it has stayed that way for `static_obstacle_confirm_ticks` (3 s). A car that has only just braked is traffic, not a parked obstacle: with the earlier 0.5 s confirmation the ego started overtaking a lead car that had braked hard in front of it in CARLA. If avoidance is enabled, the obstacle is within `avoidance_trigger_distance` (inside the local planner's 30 m obstacle horizon) with enough runway, and no traffic light stop line is within `avoidance_junction_clearance`, the planner requests avoidance. Otherwise the lane is kept and the lead-vehicle stop holds the ego behind the obstacle. If the obstacle pulls away before the ego has left its lane, the pass is cancelled and the ego follows it.

## Traffic light handling

The node fuses traffic light status and info by ID. Each CARLA light has a trigger volume placed on the lane it controls, centered on the stop line; the bridge reports its center in the light's frame, and the node turns it into a map-frame stop line (`route_geometry.hpp`). The pole itself usually stands several metres past the line (7.3 m for light 31 in Town01), which is why stopping at the pole put the car inside the junction.

The relevant light is the one whose stop line lies on the route (within 1.5 m of it), ahead of the front bumper and within `traffic_light_detection_distance`, measured along the route. Lights for other approaches of the same junction are a lane or more away from the route and never match, and the light stays selected while the ego waits at the line. (The earlier selection used the pole position inside a heading cone; once the car stopped next to the pole the light dropped out of the cone, the stop released and the car ran the red in CARLA.) Two lines within 1 m of each other count as one, and the most restrictive state wins.

- Red: stop with the front bumper `stop_line_margin` before the line.
- Yellow: stop only if `v² / (2 · yellow_stop_decel)` fits before that point; otherwise proceed (dilemma zone).
- Green or unknown: no stop.

The status topic is latched and only published when a light changes, so the node subscribes to it with transient-local durability; a volatile subscription saw no state at all until the next change.

## Hysteresis

The behavior planner uses hysteresis counters to avoid flickering behavior decisions.

Stable flags are generated for:

- leading vehicle detection
- static obstacle classification
- traffic light stop condition

Relevant parameters:

- `leading_vehicle_confirm_ticks`
- `static_obstacle_confirm_ticks`
- `traffic_light_confirm_ticks`
- `exit_hysteresis_ticks`

This prevents one-frame perception noise from immediately changing the selected behavior.

## Groot2 Monitoring

The behavior planner can expose the running BehaviorTree.CPP tree to Groot2.

This is controlled by:

```yaml
enable_groot_monitoring: true
```

When enabled, the node creates a Groot2 publisher after loading the behavior tree.

Use Groot2 to visualize which branch of the tree is active while the vehicle is running.

## ROS 2 Interfaces

### Subscribed Topics

| Topic                            | Type                                           | Description               |
| -------------------------------- | ---------------------------------------------- | ------------------------- |
| `/mission_planner/route`       | `planning_msgs/msg/Route`                    | Global route from the mission planner  |
| `/carla/ego_vehicle/odometry`  | `nav_msgs/msg/Odometry`                      | Current ego vehicle state |
| `/carla/ego_vehicle/objects`   | `derived_object_msgs/msg/ObjectArray`        | CARLA detected objects    |
| `/carla/traffic_lights/status` | `carla_msgs/msg/CarlaTrafficLightStatusList` | Traffic light states      |
| `/carla/traffic_lights/info`   | `carla_msgs/msg/CarlaTrafficLightInfoList`   | Traffic light positions   |

### Published Topics

| Topic                                  | Type                                  | Description                               |
| -------------------------------------- | ------------------------------------- | ----------------------------------------- |
| `/behavior_planner/behavior_command` | `planning_msgs/msg/BehaviorCommand` | Maneuver, speed limit and stops for downstream planners |

## Parameters

Main parameters are stored in:

- `config/behavior_planner_params.yaml`

Important parameters:

| Parameter                              |  Default | Description                                   |
| -------------------------------------- | -------: | --------------------------------------------- |
| `tick_rate_hz`                       | `10.0` | Behavior tree tick rate                       |
| `normal_speed`                       |  `8.0` | Speed limit when nothing else applies         |
| `avoidance_speed`                    |  `3.0` | Speed limit during avoidance                  |
| `leading_vehicle_detection_distance` | `40.0` | Maximum forward detection distance (center to center) [m] |
| `ego_length`                         |  `2.3` | Ego bumper-to-bumper length [m]               |
| `standstill_gap`                     |  `3.0` | Bumper gap kept behind a stopped leader [m]   |
| `time_gap`                           |  `1.5` | Following time headway [s]                    |
| `follow_gap_gain`                    |  `0.3` | Speed per metre of gap error [1/s]            |
| `follow_reaction_time`               |  `0.5` | RSS response time [s]                         |
| `follow_ego_brake_decel`             |  `3.0` | Ego braking RSS assumes [m/s²]                |
| `follow_leader_brake_decel`          |  `8.0` | Hardest leader braking RSS assumes [m/s²]     |
| `yellow_stop_decel`                  |  `3.0` | Stop on yellow only if this is enough [m/s²]  |
| `avoidance_junction_clearance`       | `30.0` | No new avoidance this close to a light [m]    |
| `route_lateral_threshold`            |  `3.5` | Maximum lateral distance from route           |
| `static_speed_threshold`             |  `0.5` | Speed below which an object is static         |
| `ego_filter_radius`                  |  `2.5` | Radius used to ignore ego self-detections     |
| `traffic_light_detection_distance`   | `45.0` | Look for stop lines this far along the route [m] |
| `stop_line_margin`                   |  `1.0` | Front bumper stops this far before the line [m] |
| `enable_avoidance`                   | `true` | Enables static obstacle avoidance requests    |
| `minimum_avoidance_distance`         |  `3.0` | Minimum runway distance for avoidance         |
| `avoidance_trigger_distance`         | `25.0` | Request a pass only this close to the obstacle [m] |
| `static_obstacle_confirm_ticks`      |   `30` | Ticks a leader must stay stopped before it counts as parked |
| `road_boundary_margin`               |  `0.5` | Safety margin from road edge                  |
| `goal_reached_threshold`             |  `3.0` | Distance to route end considered goal reached |

## Package Structure

```text
behavior_planner/
├── CMakeLists.txt
├── package.xml
├── README.md
├── behavior_trees/
│   └── main_tree.xml
├── config/
│   └── behavior_planner_params.yaml
├── include/behavior_planner/
│   ├── actions.hpp
│   ├── behavior_context.hpp
│   ├── behavior_planner_node.hpp
│   ├── conditions.hpp
│   ├── constraints.hpp
│   └── route_geometry.hpp
├── launch/
│   └── behavior_planner.launch.py
├── src/
│   ├── actions.cpp
│   ├── behavior_context.cpp
│   ├── behavior_planner_node.cpp
│   ├── conditions.cpp
│   ├── constraints.cpp
│   └── route_geometry.cpp
└── tests/
    ├── test_constraints.cpp
    ├── test_traffic_light.cpp
    ├── fake_moving_vehicle.py
    └── fake_static_obstacle.py
```

## Dependencies

Tested environment:

- Ubuntu 22.04
- ROS 2 Humble
- CARLA 0.9.16
- C++17
- BehaviorTree.CPP v4

ROS dependencies:

- `rclcpp`
- `nav_msgs`
- `geometry_msgs`
- `std_msgs`
- `ament_index_cpp`
- `planning_msgs`
- `behaviortree_cpp`
- `carla_msgs`
- `derived_object_msgs`
- `ament_cmake`

## Build

From the workspace root:

```bash
colcon build --packages-up-to behavior_planner
source install/setup.bash
```

## Run

Start CARLA first:

```bash
cd ~/CARLA_0.9.16
./CarlaUE4.sh
```

Start the CARLA ROS bridge with the ego vehicle:

```bash
ros2 launch carla_ros_bridge carla_ros_bridge_with_example_ego_vehicle.launch.py
```

Launch the mission planner and publish a route from RViz2.

Then launch the behavior planner:

```bash
ros2 launch behavior_planner behavior_planner.launch.py
```

## RViz2 Workflow

1. Start CARLA and the CARLA ROS bridge.
2. Launch the mission planner.
3. Open RViz2.
4. Set the fixed frame to `map`.
5. Use the `2D Goal Pose` tool to publish a goal.
6. Confirm that `/mission_planner/route` is published.
7. Launch the behavior planner.
8. Echo `/behavior_planner/behavior_command` to inspect the maneuver, speed limit and stops.

Useful command:

```bash
ros2 topic echo /behavior_planner/behavior_command
```

## Debugging Commands

Check object input:

```bash
ros2 topic info /carla/ego_vehicle/objects -v
ros2 topic echo /carla/ego_vehicle/objects --once
```

Check traffic light inputs:

```bash
ros2 topic echo /carla/traffic_lights/status --once
ros2 topic echo /carla/traffic_lights/info --once
```

Check the behavior command:

```bash
ros2 topic echo /behavior_planner/behavior_command
```

## Expected behavior

| Situation                                            | Maneuver    | Speed limit       | Stops (nearest binds)            |
| ---------------------------------------------------- | ----------- | ----------------- | -------------------------------- |
| Nothing ahead, no red/yellow light                   | lane follow | `normal_speed`    | none                             |
| Moving leader inside the time gap                    | lane follow | below leader speed | none unless below the RSS gap   |
| Parked car, no light within the clearance            | avoid       | `avoidance_speed` | none for that car                |
| Parked car, avoidance impossible or near a light     | lane follow | `normal_speed`    | behind the car                   |
| Red light                                            | lane follow | `normal_speed`    | 1 m before the stop line         |
| Red light with a car stopped before the line         | lane follow | `normal_speed`    | at the line and behind the car   |
| Yellow light too close to stop comfortably           | lane follow | `normal_speed`    | none (proceed)                   |
