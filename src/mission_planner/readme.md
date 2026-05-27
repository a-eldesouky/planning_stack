# Mission Planner

## Overview

This package implements the mission planning layer for the autonomous driving planning stack.

It generates a global route from the current ego vehicle position to a goal pose selected in RViz2.

The mission planner uses:

* CARLA ego vehicle odometry
* RViz2 goal pose
* Town01's Lanelet2 map (built by `map_builder` from the town's point cloud, loaded through `hd_map`)
* A* search over the lanelet graph

The output route is published for downstream planning modules and also visualized in RViz2.

Published outputs:

```text
/mission_planner/route
/mission_planner/route_display
```

## Purpose

The goal of this task is to provide a global route that can be used by:

* Behavior Planner
* Local Planner
* Velocity Profile Generator
* Controller

The mission planner is responsible for high-level routing only.

It does not handle:

* obstacle avoidance
* lane-change decision making
* velocity optimization
* trajectory tracking

Those responsibilities are handled by later planning stack modules.

## System Design

The package is divided into two main parts:

1. Pure C++ mission planner library
2. ROS 2 mission planner node

Pipeline:

```text
CARLA Odometry + RViz Goal
        ↓
MissionPlannerNode
        ↓
MissionPlanner Library
        ↓
HD Map Lanelet Graph
        ↓
A* Route Search
        ↓
planning_msgs/Route + nav_msgs/Path
```

## Mission planner library

The core planner is implemented as a pure C++ class.

Main files:

```text
include/mission_planner/mission_planner.hpp
src/mission_planner.cpp
```

Responsibilities:

* load the HD map
* find the nearest lanelet to the ego pose
* find the nearest lanelet to the goal pose
* consider vehicle heading during lanelet snapping
* run A* over lanelet successors
* build a route from the selected lanelet sequence
* trim the start and goal lanelets based on the actual poses

This keeps the planning logic independent from ROS 2 communication.

## Mission planner node

The ROS 2 node wraps the planner library.

Main files:

```text
include/mission_planner/mission_planner_node.hpp
src/mission_planner_node.cpp
```

Responsibilities:

* subscribe to ego odometry
* subscribe to goal pose
* call the mission planner
* convert the route to `planning_msgs/Route`
* publish a display path as `nav_msgs/Path`

Subscribed topics:

```text
/carla/ego_vehicle/odometry
/goal_pose
```

Published topics:

```text
/mission_planner/route
/mission_planner/route_display
```

## Planning Approach

The mission planner treats the HD map as a directed graph.

```text
Node      = lanelet
Edge      = successor relationship
Cost      = connection gap + length of the lanelet entered
Heuristic = straight line from the end of the lanelet to the end of the goal lanelet
```

A* is used to search from the start lanelet to the goal lanelet. The heuristic never overestimates the remaining driven distance, so the search returns an optimal lanelet sequence. `tests/test_mission_planner.cpp` checks this against Dijkstra on 56 start/goal pairs.

Planning flow:

```text
Ego pose
   ↓
Find nearest valid start lanelet
   ↓
Goal pose
   ↓
Find nearest valid goal lanelet
   ↓
Run A* on lanelet graph
   ↓
Build route waypoints
   ↓
Publish route
```

## Heading-Aware Lanelet Snapping

The planner does not use position-only snapping.

It also checks the heading difference between the vehicle pose and lanelet heading.

This is important because opposite-direction lanes may be close to each other.

Example:

```text
Same road area
    ↓
north heading → north lane
south heading → south lane
```

This prevents the planner from selecting the wrong lane direction.

The search looks within 2 m, then within 5 m, for a centerline point whose heading is within 90° of the pose. If neither finds one, the pose is rejected and planning fails (the node keeps its current route and logs it). An earlier position-only fallback picked the opposite-direction lane in that case, and A* then returned a loop around the town: 1.5 km for a 60 m trip in CARLA, and a re-plan loop after the car had left the road.

## A* Search

The A* search operates on lanelet IDs.

Each lanelet expands to its successor lanelets from the HD map.

The planner stores:

* `g_cost`: accumulated route cost
* `came_from`: parent relation for path reconstruction
* `closed`: visited lanelets
* priority queue: open set ordered by total estimated cost

The result is an ordered list of lanelet IDs.

Example:

```text
lanelet_<road 25, southbound>
      ↓
lanelet_<right turn through the T junction>
      ↓
lanelet_<road 9, westbound>
```

## Route Trimming

A* returns full lanelets, but the vehicle may start or stop in the middle of a lanelet.

Therefore, the route builder trims:

* the first lanelet from the closest point to the ego pose
* the last lanelet up to the closest point to the goal pose
* middle lanelets are used fully

This avoids generating a route that starts behind the vehicle or continues beyond the goal.

## Route Message

The package publishes a custom route message:

```text
planning_msgs/msg/Route
```

The route contains:

* header
* route waypoints
* total route length
* start lanelet ID
* goal lanelet ID

Each route waypoint includes useful metadata for later modules:

* position
* heading
* road half width
* lane half width
* junction flag
* curvature estimate

This makes the route useful for planning, not only visualization.

## Curvature Estimation

The node estimates curvature for route waypoints using a three-point geometric method.

```text
previous waypoint
current waypoint
next waypoint
```

This provides a simple curvature estimate that can be used later by the velocity profile generator.

Sharp curves can be assigned lower speeds in later tasks.

The three-point window runs across the whole route, not reset at each lanelet boundary: a lanelet's first and last waypoint get a real estimate from their true neighbours (including across junction entries), instead of copying the previous lanelet's last value.

## Route Deviation / Re-planning

The node re-plans to the same goal if the ego vehicle drifts more than `kReplanDeviationThresholdM` (5 m) from the nearest waypoint on the active route. This is checked on every odometry message and throttled to at most once every `kMinReplanIntervalS` (1 s) so a repeated planning failure is not retried on every tick.

If the nearest route point is inside a junction lanelet, the re-plan is held off instead: swapping the route mid-turn could pull the vehicle onto a different turn partway through it. The check re-runs on the next odometry tick without waiting out the throttle, so re-planning resumes as soon as the ego clears the junction.

This does not handle rejoining a route after a missed turn in a way that avoids backtracking: it simply re-plans from the current pose to the original goal.

## Lane width metadata

For each waypoint, the node estimates lane and road width from its own lanelet's boundaries:

* `lane_half_width`: distance to the nearer of the lanelet's two boundaries.
* `road_half_width`: sum of the distances to both of the lanelet's own boundaries.

Every road in the current map is one lane per direction (see hd_map's `RoadLanesHaveNoLaneChangeNeighbours` test): a lanelet's own boundaries are the road's real curb on one side and the shared virtual median on the other, so the two directions' lanes are equal width and together span the whole road. Summing the distances to this lane's own two boundaries therefore gives this lane's own width, which is half the total road width. This under-counts a road built with more than one lane per direction (none exist in the current map).

These fields are useful for:

* normal lane following
* local planning constraints
* future obstacle avoidance logic

If boundaries are not available, default values are used instead of failing the route. The width math lives in `route_enrichment.{hpp,cpp}` and is unit-tested in `tests/test_route_enrichment.cpp` independently of ROS.

## ROS 2 Interfaces

### Subscribed Topics

| Topic                           | Type                              | Description              |
| ------------------------------- | --------------------------------- | ------------------------ |
| `/carla/ego_vehicle/odometry` | `nav_msgs/msg/Odometry`         | Current ego vehicle pose |
| `/goal_pose`                  | `geometry_msgs/msg/PoseStamped` | Goal pose from RViz2     |

### Published Topics

| Topic                              | Type                        | Description                           |
| ---------------------------------- | --------------------------- | ------------------------------------- |
| `/mission_planner/route`         | `planning_msgs/msg/Route` | Route for downstream planning modules |
| `/mission_planner/route_display` | `nav_msgs/msg/Path`       | Route visualization in RViz2          |

## Package Structure

```text
mission_planner/
├── CMakeLists.txt
├── package.xml
├── include/mission_planner/
│   ├── mission_planner.hpp
│   ├── mission_planner_node.hpp
│   └── route_enrichment.hpp
├── src/
│   ├── mission_planner.cpp
│   ├── mission_planner_node.cpp
│   └── route_enrichment.cpp
├── launch/
│   └── mission_planner.launch.py
└── tests/
    ├── test_mission_planner.cpp     (uses share/hd_map/maps/Town01_lanelet2.osm)
    └── test_route_enrichment.cpp    (widths/curvature, same map)
```

## Dependencies

Tested environment:

```text
Ubuntu 22.04
ROS 2 Humble
CARLA 0.9.16
C++17
```

ROS dependencies:

```text
rclcpp
nav_msgs
geometry_msgs
planning_msgs
hd_map
ament_cmake
ament_cmake_gtest
```

## Build

From the workspace root:

```bash
colcon build --packages-up-to mission_planner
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

Launch the mission planner:

```bash
ros2 launch mission_planner mission_planner.launch.py
```

Or pass another Lanelet2 map:

```bash
ros2 launch mission_planner mission_planner.launch.py \
  hd_map_path:=/absolute/path/to/lanelet2_map.osm
```

## RViz2 Workflow

1. Open RViz2.
2. Set the fixed frame to:

```text
map
```

3. Use the `2D Goal Pose` tool.
4. Click and drag to set the target position and heading.
5. The mission planner publishes the route.

Useful topics to visualize:

```text
/mission_planner/route_display
```

## Tests

Run tests:

```bash
colcon test --packages-select mission_planner
colcon test-result --verbose
```

The tests run on Town01's Lanelet2 map and validate:

* map loading and invalid map path handling
* heading-aware lane snapping (opposite lanes picked by heading)
* the route through a T junction: three lanelets, the junction one in the middle, length within 3 m of CARLA's 53.85 m, start and goal trimmed to within 3 m, lanelets joined end to start
* waypoints present with headings in [-pi, pi]
* same-lane, long-road and multi-hop routes
* a route between every pair of the 36 road lanes (1260 routes)
* A* optimality: the route cost equals an independent Dijkstra search on 56 start/goal pairs
* `test_route_enrichment.cpp`: curvature estimate (straight/corner/near-coincident), road/lane half-width (default fallback and the real-road-width check above), curvature continuity across lanelet boundaries, and that the enriched route carries the right start/goal IDs and length
