#!/usr/bin/env python3
"""Synthetic two-level town as a point cloud (x, y, z only): road A runs along x at z = 0;
road B runs along y, climbs at 10 % to a 6 m deck over road A and comes down again. Both
have 15 cm curbs up to sidewalks. Pillars under the deck hide a thin strip of road A.
Checks that the builder keeps the levels apart, stitches road B across the crossing, puts
lanes at the right height, and that Lanelet2 can route over the bridge.

Run: python3 -m pytest tests/  (or python3 tests/test_multilevel.py), with ros-jazzy-lanelet2.
"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from map_builder import export  # noqa: E402
from map_builder.build_map import build  # noqa: E402

HALF = 4.0          # road half width
WALK = 2.0          # sidewalk width
DECK = 6.0          # deck height over road A
FLAT = 20.0         # deck is flat for |y| < FLAT
RAMP = 60.0         # then descends to 0 over this length (10 %)


def bridge_z(y):
    return DECK * np.clip(1.0 - (np.abs(y) - FLAT) / RAMP, 0.0, 1.0)


def grid_points(x0, x1, y0, y1, step=0.1):
    x, y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return x.ravel(), y.ravel()


def synthetic_cloud():
    pts = []
    # road A (z = 0) with sidewalks
    x, y = grid_points(-150, 150, -HALF, HALF)
    pts.append(np.stack([x, y, np.zeros_like(x)], axis=1))
    for lo, hi in ((HALF, HALF + WALK), (-HALF - WALK, -HALF)):
        x, y = grid_points(-150, 150, lo, hi)
        pts.append(np.stack([x, y, np.full_like(x, 0.15)], axis=1))
    # road B over it
    x, y = grid_points(-HALF, HALF, -150, 150)
    pts.append(np.stack([x, y, bridge_z(y)], axis=1))
    for lo, hi in ((HALF, HALF + WALK), (-HALF - WALK, -HALF)):
        x, y = grid_points(lo, hi, -150, 150)
        pts.append(np.stack([x, y, bridge_z(y) + 0.15], axis=1))
    xyz = np.concatenate(pts)
    # a row of pillars in road A's middle under the deck hides a 0.8 m x 12 m strip: a thin
    # hole the builder must fill rather than route around
    pillars = (np.abs(xyz[:, 1]) < 0.4) & (np.abs(xyz[:, 0]) < 6.0) & (xyz[:, 2] < 1.0)
    return xyz[~pillars]


def test_bridge_over_street():
    import lanelet2
    from lanelet2.io import Origin
    from lanelet2.projection import LocalCartesianProjector

    lmap, grid, sheets, segments, geoms, connectors, _ = build(synthetic_cloud())

    along_x = [s for s in segments if abs(s.tangent[len(s.xy) // 2][0]) > 0.9]
    along_y = [s for s in segments if abs(s.tangent[len(s.xy) // 2][1]) > 0.9]
    # road A is one uninterrupted segment: the deck above it does not cut it
    assert len(along_x) == 1, [len(s.xy) for s in along_x]
    assert np.ptp(along_x[0].xy[:, 0]) > 180.0
    assert np.abs(along_x[0].z).max() < 0.1
    # road B is cut at the crossing (two pieces) and stitched back, both directions
    assert len(along_y) == 2
    stitches = [c for c in connectors if c.kind == "stitch"]
    assert len(stitches) == 2, len(stitches)
    # no junction between the levels
    assert not [c for c in connectors if c.kind == "junction"]
    # road B's lanes follow the ramp: height error against the true surface
    for s in along_y:
        assert np.abs(s.z - bridge_z(s.xy[:, 1])).max() < 0.15
        assert s.z.max() > DECK - 0.5
    # two lanes per piece (8 m), right-hand traffic: the right lane runs in station order
    for s in segments:
        assert [la.forward for la in sorted(s.lanes, key=lambda la: la.index)] == [True, False]

    with tempfile.TemporaryDirectory() as tmp:
        path = export.write(lmap, tmp)
        loaded = lanelet2.io.load(path, LocalCartesianProjector(Origin(0.0, 0.0)))
    rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                          lanelet2.traffic_rules.Participants.Vehicle)
    graph = lanelet2.routing.RoutingGraph(loaded, rules)
    assert not graph.checkValidity()

    def lanelet_at(x, y, heading):
        best = None
        for ll in loaded.laneletLayer:
            c = np.array([[p.x, p.y] for p in ll.centerline])
            d = c[-1] - c[0]
            if np.linalg.norm(d) < 1e-6 or np.dot(d / np.linalg.norm(d), heading) < 0.9:
                continue
            dist = np.min(np.linalg.norm(c - [x, y], axis=1))
            if best is None or dist < best[0]:
                best = (dist, ll)
        return best[1]

    south = lanelet_at(2.0, -120.0, [0.0, 1.0])
    north = lanelet_at(2.0, 120.0, [0.0, 1.0])
    route = graph.getRoute(south, north)
    assert route is not None, "no route over the bridge"
    heights = [p.z for ll in route.shortestPath() for p in ll.centerline]
    assert max(heights) > DECK - 0.5


if __name__ == "__main__":
    test_bridge_over_street()
    print("ok")
