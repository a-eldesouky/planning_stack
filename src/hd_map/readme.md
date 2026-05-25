# HD Map

## Overview

This package is the planners' map: a C++ library that loads the HD map and answers lanelet, junction and topology queries, plus an RViz visualizer.

The map itself is built elsewhere: [`map_builder`](../map_builder/README.md) builds `maps/Town01_lanelet2.osm` from Town01's point cloud alone (road from curbs, lanes from road width, junction movements from geometry) and scores it against CARLA's lanes. This package reads it.

| Town01 Lanelet2 map | Value |
| ------------------- | ----: |
| Lanelets            | 108 (36 road lanes, 72 junction movements) |
| Junctions           | 12 (T junctions, 6 movements each) |

## Loading

`HDMap::load()` reads a Lanelet2 `.osm` in Autoware's layout (map-frame metres in `local_x` / `local_y` / `ele`) through Lanelet2's own C++ libraries (`src/lanelet2_loader.cpp`):

- each lanelet keeps its Lanelet2 id (`lanelet_<id>`), centerline (with headings), left and right boundaries and length;
- successors and predecessors come from Lanelet2's routing graph (German traffic rules, vehicles), lane-change neighbours from the same graph;
- junction lanelets are the ones tagged `turn_direction` (map_builder writes it on every junction connector). Lanelet2 has no junction object, so junctions are formed here: junction lanelets that leave or enter the same lanelet belong to the same junction. Each junction records its internal lanelets, the lanelets entering it and its centre.

After loading, lookups by lanelet id and junction id are O(1).

All positions are in the ROS `map` frame published by the CARLA ROS bridge (right-handed: CARLA's y axis negated). Headings are in radians, in [-pi, pi]. Traffic lights are not in the map; the behavior planner reads their position and state from the CARLA ROS bridge at runtime.

## C++ API

```cpp
#include "hd_map/hd_map.hpp"

hd_map::HDMap map;
if (!map.load("/path/to/Town01_lanelet2.osm")) {
  return;
}
const hd_map::Lanelet * lane = map.getNearestLanelet(x, y);
for (const hd_map::Lanelet * next : map.getSuccessors(lane->id)) { /* ... */ }
bool inside = map.isInJunction(lane->id);
const hd_map::Junction * j = map.getJunctionById(lane->junction_id);
```

| Method | Returns |
| --- | --- |
| `load(path)` | true when the `.osm` was read |
| `getAllLanelets()`, `getAllJunctions()` | everything in the map |
| `getLaneletById(id)`, `getJunctionById(id)` | one item, or nullptr |
| `getNearestLanelet(x, y)` | lanelet with the closest centerline point (no heading check; the mission planner adds one) |
| `getSuccessors(id)`, `getPredecessors(id)` | connected lanelets |
| `isInJunction(id)` | whether the lanelet is a junction movement |

The mission planner uses `successors` as the edges of its A* search.

## Visualizer

```bash
ros2 launch hd_map hd_map_visualizer.launch.py                       # Town01 map
ros2 launch hd_map hd_map_visualizer.launch.py map_path:=/path/to/lanelet2_map.osm
```

With `Fixed Frame: map` in RViz, it publishes `/hd_map/centerlines`, `/hd_map/boundaries`, `/hd_map/junctions`, `/hd_map/lane_ids` and `/hd_map/directions` as marker arrays, with transient-local QoS so RViz can start after the node.

## Package structure

```text
hd_map/
├── include/hd_map/
│   ├── hd_map.hpp                  map structures and query API
│   └── hd_map_visualizer_node.hpp
├── src/
│   ├── hd_map.cpp                  lookups and queries
│   ├── lanelet2_loader.cpp         Lanelet2 .osm -> map structures
│   └── hd_map_visualizer_node.cpp
├── launch/hd_map_visualizer.launch.py
├── maps/Town01_lanelet2.osm        built by map_builder from Town01's point cloud
└── tests/test_lanelet2_map.cpp
```

Depends on `rclcpp`, `visualization_msgs`, `geometry_msgs`, `std_msgs` and Lanelet2 (`lanelet2_core`, `lanelet2_io`, `lanelet2_projection`, `lanelet2_routing`, `lanelet2_traffic_rules`).

## Tests

```bash
colcon build --packages-select hd_map
colcon test --packages-select hd_map
colcon test-result --verbose
```

12 gtest cases on the Town01 map: 12 T junctions with 6 movements each and 3 approaching lanes; no dead ends; connectivity symmetric (every successor lists the lane as its predecessor); every successor starts within 0.1 m of where its lane ends; left boundaries to the left of the direction of travel; no lane-change neighbours on Town01's one-lane-each-way roads; lookups by id agree with the lists; unknown ids give nothing; the lane at the validation spawn point is found; a missing file fails to load.
