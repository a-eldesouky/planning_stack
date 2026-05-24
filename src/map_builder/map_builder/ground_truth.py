#!/usr/bin/env python3
"""Dump CARLA's own lane geometry for scoring. Nothing in the builder reads this file.

Output <out>/ground_truth.npz (ROS map frame, y = -y_carla, yaw = -yaw_carla):
  lanes:     x, y, z, yaw, width, road_id, section_id, lane_id, is_junction
             one row per lane waypoint, 0.5 m apart
  stops:     x, y of each traffic light's stop waypoints (only with a running CARLA)

With --xodr the lanes come from the town's OpenDRIVE file alone (CARLA ships one per town in
CarlaUE4/Content/Carla/Maps/OpenDrive/), so no server is needed and towns that are not
installed can be scored too.
"""
import argparse
import math
import os

import carla
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--town", default="Town01")
    ap.add_argument("--spacing", type=float, default=0.5)
    ap.add_argument("--xodr", help="read the lanes from this OpenDRIVE file, no server")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    world = None
    if args.xodr:
        with open(args.xodr) as f:
            carla_map = carla.Map(args.town, f.read())
    else:
        client = carla.Client("localhost", 2000)
        client.set_timeout(60.0)
        world = client.get_world()
        if not world.get_map().name.endswith(args.town):
            raise SystemExit(f"CARLA has {world.get_map().name} loaded, expected {args.town}")
        carla_map = world.get_map()

    rows = []
    for wp in carla_map.generate_waypoints(args.spacing):
        if wp.lane_type != carla.LaneType.Driving:
            continue
        loc = wp.transform.location
        rows.append((loc.x, -loc.y, loc.z, -math.radians(wp.transform.rotation.yaw),
                     wp.lane_width, wp.road_id, wp.section_id, wp.lane_id, wp.is_junction))
    stops = []
    for light in world.get_actors().filter("traffic.traffic_light") if world else []:
        for wp in light.get_stop_waypoints():
            stops.append((wp.transform.location.x, -wp.transform.location.y))

    np.savez_compressed(os.path.join(args.out, "ground_truth.npz"),
                        lanes=np.array(rows), stops=np.array(stops))
    print(f"{len(rows)} lane waypoints, {len(stops)} stop waypoints")


if __name__ == "__main__":
    main()
