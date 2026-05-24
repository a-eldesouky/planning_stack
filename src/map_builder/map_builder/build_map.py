#!/usr/bin/env python3
"""Point cloud map (.pcd, x y z) -> Lanelet2 map.

Usage: python3 -m map_builder.build_map <town.pcd> <out_dir> [--carla-frame]
The road is found from the cloud's shape (pcd_ground), split into height levels (raster),
thinned to a road graph (skeleton), cut into segments with lanes from the road's width and
directions from right-hand traffic (lanes), joined at junctions by movements from geometry
and across bridge gaps by stitches (topology), and written in Autoware's layout (export).
Writes lanelet2_map.osm, map_projector_info.yaml, build_report.json and bev_sheet<k>.png.
"""
import argparse
import json
import os

import cv2
import numpy as np

from . import export, lanes, pcd_ground, raster, skeleton, topology
from .pcd import read_pcd


def debug_image(grid, sheet, geoms, connectors, path):
    img = np.zeros(grid.shape + (3,), np.uint8)
    img[sheet.mask > 0] = (60, 60, 60)

    def poly(xy, colour, thickness=1):
        pts = grid.to_cell(xy)[:, ::-1].astype(np.int32)
        cv2.polylines(img, [pts], False, colour, thickness)

    for g in geoms.values():
        if g.sheet != sheet.index:
            continue
        poly(g.centre, (80, 160, 255), 2)
        tip = grid.to_cell(g.centre[-1:])[0]
        cv2.circle(img, (int(tip[1]), int(tip[0])), 3, (80, 160, 255), -1)
    for c in connectors:
        if geoms[c.src].sheet != sheet.index and geoms[c.dst].sheet != sheet.index:
            continue
        n = min(len(c.left), len(c.right))
        colour = (255, 120, 255) if c.kind == "junction" else (255, 255, 0)
        poly(0.5 * (c.left[:n] + c.right[:n]), colour, 1)
    cv2.imwrite(path, img[::-1])


def build(cloud):
    """Lanelet2 map and its parts from an (N, 3) point cloud in the map frame."""
    xyz, hits = pcd_ground.road_cloud(cloud)
    grid = raster.make_grid(xyz)
    sheets = raster.make_sheets(grid, xyz, hits)
    segments, nodes, graph_edges = [], 0, []
    for sheet in sheets:
        graph = skeleton.build_graph(skeleton.skeletonize(sheet.mask))
        base = sheet.index * 1_000_000       # node ids unique across sheets
        graph_edges += [(base + e.a, base + e.b) for e in graph.edges]
        nodes += len(graph.node_rc)
        segments += lanes.make_segments(graph, grid, sheet, first_id=len(segments),
                                        node_base=base)
    lanes.assign_directions(segments)
    geoms = topology.lane_geometry(segments)
    movements = topology.geometric_connections(
        geoms, segments, topology.junction_ids(graph_edges, segments))
    connectors = topology.build_connectors(geoms, movements)
    connectors += topology.stitch(geoms, connectors)
    lmap = export.to_lanelet2(segments, connectors)
    report = {
        "sheets": {s.index: round(float(s.mask.sum() * raster.CELL ** 2)) for s in sheets},
        "road_area_m2": round(float(len(xyz) * raster.CELL ** 2)),
        "skeleton_nodes": nodes,
        "segments": len(segments),
        "lanes": sum(len(s.lanes) for s in segments),
        "junction_connectors": sum(c.kind == "junction" for c in connectors),
        "stitches": sum(c.kind == "stitch" for c in connectors),
        "lanelets_in_map": len(lmap.laneletLayer),
        "height_range_m": [float(np.min([s.z.min() for s in segments])),
                           float(np.max([s.z.max() for s in segments]))],
    }
    return lmap, grid, sheets, segments, geoms, connectors, report


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pcd", help="point cloud map of the town (x, y, z)")
    ap.add_argument("out")
    ap.add_argument("--carla-frame", action="store_true",
                    help="the .pcd is in CARLA's left-handed frame (CARLA's HDMaps folder)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    lmap, grid, sheets, segments, geoms, connectors, report = \
        build(read_pcd(args.pcd, args.carla_frame))
    osm = export.write(lmap, args.out)
    for sheet in sheets:
        debug_image(grid, sheet, geoms, connectors,
                    os.path.join(args.out, f"bev_sheet{sheet.index}.png"))
    with open(os.path.join(args.out, "build_report.json"), "w") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2))
    print(f"wrote {osm}")


if __name__ == "__main__":
    main()
