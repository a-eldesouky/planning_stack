#!/usr/bin/env python3
"""Score a built Lanelet2 map against CARLA's own lanes (ground_truth.py output).

Usage: python3 -m map_builder.score <map_dir> <ground_truth_dir> <town.pcd>
           [--carla-frame] [--quiet]

Matching is 3D: a built point and a CARLA lane point only match when they head the same way
(within 45 degrees) and their heights differ by less than MATCH_DZ, so a lane on a bridge is
never credited to the street under it.

Only lanes the point cloud covers can be built, so every number is for the covered part of
the town (CARLA lane points with cloud points within 0.5 m at the same height), with the
coverage reported next to it.

  centreline: each CARLA lane point outside junctions vs the nearest built lane centre.
              Recall at 0.5 / 1.0 m; mean and 95th percentile of errors up to 1.0 m.
  height:     built minus CARLA surface height at matched points (mean, mean |.|, 95th |.|).
  precision:  share of built centre points within 1.0 m of a CARLA lane centre.
  width:      built lane width minus CARLA lane width at matched points.
  road found: CARLA lane points outside junctions with a built lane centre (any direction,
              any lane) within ROAD_FOUND m and at the same height, overall and by height
              band: whether the road itself was found where it is, at every level,
              independent of how its lanes were laid out.
  junctions:  CARLA junction lane points vs all built centres, plus movements: a CARLA
              junction lane counts as built when most of its points have a built junction
              connector within 2 m.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

import lanelet2
from lanelet2.io import Origin
from lanelet2.projection import LocalCartesianProjector

from .pcd import read_pcd

ROAD_FOUND = 2.0
HEIGHT_BANDS = ((-5.0, 2.0), (2.0, 6.0), (6.0, 50.0))   # [m] ground, ramps, decks
MATCH_DZ = 1.5
SAME_HEADING = np.cos(np.radians(45.0))


def resample(pts, step=0.5):
    """pts (N, 3) -> xyz (M, 3) and unit planar direction (M, 2)."""
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1))])
    if s[-1] < step:
        return pts[:1], np.array([[1.0, 0.0]])
    t = np.arange(0.0, s[-1], step)
    xyz = np.stack([np.interp(t, s, pts[:, k]) for k in range(3)], axis=1)
    d = np.gradient(xyz[:, :2], axis=0) if len(xyz) > 1 else np.array([[1.0, 0.0]])
    return xyz, d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)


def _points(linestring):
    return np.array([[p.x, p.y, p.z] for p in linestring])


def load_built(path):
    lmap = lanelet2.io.load(path, LocalCartesianProjector(Origin(0.0, 0.0)))
    out = {"lane": [], "connector": []}
    for ll in lmap.laneletLayer:
        xyz, d = resample(_points(ll.centerline))
        lt = cKDTree(resample(_points(ll.leftBound), 0.1)[0][:, :2])
        rt = cKDTree(resample(_points(ll.rightBound), 0.1)[0][:, :2])
        width = lt.query(xyz[:, :2])[0] + rt.query(xyz[:, :2])[0]
        kind = "connector" if "turn_direction" in ll.attributes else "lane"
        out[kind].append((xyz, d, width))
    return lmap, out


def stack(items):
    if not items:
        return np.zeros((0, 3)), np.zeros((0, 2)), np.zeros(0)
    return tuple(np.concatenate([i[k] for i in items]) for k in range(3))


def match(q_xyz, q_dir, r_xyz, r_dir, radius=3.0):
    """Planar distance from each query point to the nearest ref point heading the same way at
    a similar height, and that ref point's index (-1 if none)."""
    dist = np.full(len(q_xyz), np.inf)
    idx = np.full(len(q_xyz), -1)
    if len(r_xyz) == 0 or len(q_xyz) == 0:
        return dist, idx
    tree = cKDTree(r_xyz[:, :2])
    for n, cand in enumerate(tree.query_ball_point(q_xyz[:, :2], radius)):
        if not cand:
            continue
        cand = np.array(cand)
        ok = cand[((r_dir[cand] @ q_dir[n]) > SAME_HEADING) &
                  (np.abs(r_xyz[cand, 2] - q_xyz[n, 2]) < MATCH_DZ)]
        if len(ok) == 0:
            continue
        d = np.linalg.norm(r_xyz[ok, :2] - q_xyz[n, :2], axis=1)
        dist[n], idx[n] = d.min(), ok[d.argmin()]
    return dist, idx


def summary(dist):
    m = dist[np.isfinite(dist) & (dist <= 1.0)]
    return {
        "points": int(len(dist)),
        "recall_0.5m": float(np.mean(dist <= 0.5)) if len(dist) else None,
        "recall_1.0m": float(np.mean(dist <= 1.0)) if len(dist) else None,
        "error_mean_m": float(m.mean()) if len(m) else None,
        "error_p95_m": float(np.percentile(m, 95)) if len(m) else None,
    }


def score(map_dir, gt_dir, pcd_path, carla_frame=False):
    gt = np.load(os.path.join(gt_dir, "ground_truth.npz"))["lanes"]
    gt_xyz, gt_yaw, gt_w, gt_junction = gt[:, :3], gt[:, 3], gt[:, 4], gt[:, 8] > 0.5
    gt_dir = np.stack([np.cos(gt_yaw), np.sin(gt_yaw)], axis=1)

    cloud = read_pcd(pcd_path, carla_frame)
    tree = cKDTree(cloud[:, :2])
    covered = np.zeros(len(gt), bool)
    for n, cand in enumerate(tree.query_ball_point(gt_xyz[:, :2], 0.5)):
        covered[n] = bool(cand) and bool(np.any(np.abs(cloud[cand, 2] - gt_xyz[n, 2]) < 0.5))

    lmap, built = load_built(os.path.join(map_dir, "lanelet2_map.osm"))
    lane_xyz, lane_dir, lane_w = stack(built["lane"])
    conn_xyz, conn_dir, _ = stack(built["connector"])
    all_xyz = np.concatenate([lane_xyz, conn_xyz])
    all_dir = np.concatenate([lane_dir, conn_dir])

    road = ~gt_junction & covered
    d_road, idx = match(gt_xyz[road], gt_dir[road], lane_xyz, lane_dir)
    hit = d_road <= 1.0
    width_err = lane_w[idx[hit]] - gt_w[road][hit]
    dz = lane_xyz[idx[hit], 2] - gt_xyz[road][hit, 2]
    d_prec, _ = match(all_xyz, all_dir, gt_xyz, gt_dir)
    found = np.zeros(road.sum(), bool)
    lane_tree = cKDTree(lane_xyz[:, :2]) if len(lane_xyz) else None
    if lane_tree is not None:
        for n, cand in enumerate(lane_tree.query_ball_point(gt_xyz[road, :2], ROAD_FOUND)):
            found[n] = bool(cand) and bool(np.any(np.abs(lane_xyz[cand, 2] - gt_xyz[road][n, 2])
                                                  < MATCH_DZ))
    road_z = gt_xyz[road, 2]
    bands = {f"{lo:g}..{hi:g}m": (float(np.mean(found[(road_z >= lo) & (road_z < hi)]))
                                  if np.any((road_z >= lo) & (road_z < hi)) else None)
             for lo, hi in HEIGHT_BANDS}
    junc = gt_junction & covered
    d_junc, _ = match(gt_xyz[junc], gt_dir[junc], all_xyz, all_dir)
    movements = {}
    jkey = gt[:, [5, 7]].astype(int)
    for key in sorted(set(map(tuple, jkey[junc]))):
        m = junc & (jkey[:, 0] == key[0]) & (jkey[:, 1] == key[1])
        d, _ = match(gt_xyz[m], gt_dir[m], conn_xyz, conn_dir, radius=4.0)
        movements[key] = bool(np.mean(d <= 2.0) >= 0.5)

    graph = lanelet2.routing.RoutingGraph(
        lmap, lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                            lanelet2.traffic_rules.Participants.Vehicle))
    return {
        "coverage": {
            "road_lane_points": float(np.mean(covered[~gt_junction])),
            "junction_lane_points": float(np.mean(covered[gt_junction])),
        },
        "carla_height_range_m": [float(gt_xyz[:, 2].min()), float(gt_xyz[:, 2].max())],
        "centreline": summary(d_road),
        "road_found": {"all": float(found.mean()) if len(found) else None, **bands},
        "height_error_m": {
            "mean": float(dz.mean()) if len(dz) else None,
            "mean_abs": float(np.abs(dz).mean()) if len(dz) else None,
            "p95_abs": float(np.percentile(np.abs(dz), 95)) if len(dz) else None,
        },
        "precision_1.0m": float(np.mean(d_prec <= 1.0)) if len(d_prec) else None,
        "width_error_m": {"mean": float(width_err.mean()) if len(width_err) else None,
                          "mean_abs": float(np.abs(width_err).mean()) if len(width_err)
                          else None},
        "junctions": summary(d_junc),
        "junction_movements": {"carla": len(movements),
                               "built": int(sum(movements.values())),
                               "connectors_in_map": len(built["connector"])},
        "routing_graph_errors": len(graph.checkValidity()),
        "lanelets": len(lmap.laneletLayer),
    }


def one_line(name, r):
    c, j, h = r["centreline"], r["junctions"], r["height_error_m"]

    def f(v, p=3):
        return "-" if v is None else f"{v:.{p}f}"

    return (f"{name}: coverage {f(r['coverage']['road_lane_points'], 2)} | road "
            f"R@0.5 {f(c['recall_0.5m'])} R@1 {f(c['recall_1.0m'])} err {f(c['error_mean_m'])}"
            f"/{f(c['error_p95_m'])} | road found {f(r['road_found']['all'])} | z |err| "
            f"{f(h['mean_abs'])}/{f(h['p95_abs'])} | width "
            f"{f(r['width_error_m']['mean_abs'])} | prec {f(r['precision_1.0m'])} | junc "
            f"R@1 {f(j['recall_1.0m'])} err {f(j['error_mean_m'])}/{f(j['error_p95_m'])} | "
            f"moves {r['junction_movements']['built']}/{r['junction_movements']['carla']} | "
            f"routing errors {r['routing_graph_errors']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map_dir")
    ap.add_argument("ground_truth")
    ap.add_argument("pcd", help="the point cloud the map was built from")
    ap.add_argument("--quiet", action="store_true", help="one summary line only")
    ap.add_argument("--carla-frame", action="store_true", help="the .pcd is in CARLA's frame")
    args = ap.parse_args()
    result = score(args.map_dir, args.ground_truth, args.pcd, args.carla_frame)
    with open(os.path.join(args.map_dir, "score.json"), "w") as f:
        json.dump(result, f, indent=2)
    if args.quiet:
        print(one_line(os.path.basename(os.path.normpath(args.map_dir)), result))
    else:
        json.dump(result, sys.stdout, indent=2)
        print()


if __name__ == "__main__":
    main()
