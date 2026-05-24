#!/usr/bin/env python3
"""Curb openings: a 7 m wide, 200 m long street with four openings in its right curb (4 m
wide, 5 m deep: driveway mouths, a lay-by). The skeleton's short spurs into them are
pruned, so the street is one segment; its curbs bridge the openings and stay within 0.3 m
of the street's edges (taken as they are, the right curb would jump 5 m out at each one).

Run: python3 -m pytest tests/  (or python3 tests/test_curb_openings.py).
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from map_builder import lanes, raster, skeleton  # noqa: E402
from map_builder.raster import CELL  # noqa: E402

LENGTH, HALF = 200.0, 3.5
OPENINGS = (40.0, 75.0, 120.0, 160.0)   # [m] along the street


def street_segments():
    grid = raster.Grid(-10.0, -30.0, (int(60.0 / CELL), int((LENGTH + 20.0) / CELL)))
    x = grid.x0 + (np.arange(grid.shape[1]) + 0.5) * CELL
    y = grid.y0 + (np.arange(grid.shape[0]) + 0.5) * CELL
    X, Y = np.meshgrid(x, y)
    mask = (X >= 0) & (X <= LENGTH) & (np.abs(Y) <= HALF)
    for d in OPENINGS:
        mask |= (np.abs(X - d) <= 2.0) & (Y < -HALF) & (Y >= -HALF - 5.0)
    mask = mask.astype(np.uint8)
    sheet = raster.Sheet(0, mask, np.zeros(grid.shape, np.float32))
    graph = skeleton.build_graph(skeleton.skeletonize(mask))
    return lanes.make_segments(graph, grid, sheet)


def test_curbs_bridge_openings():
    segs = street_segments()
    assert len(segs) == 1, len(segs)
    seg = segs[0]
    assert seg.xy[-1, 0] - seg.xy[0, 0] > LENGTH - 20.0    # dead ends are trimmed
    right = seg.right_edge + seg.xy[:, 1]           # the street runs along +x
    left = seg.left_edge + seg.xy[:, 1]
    assert np.abs(right + HALF).max() < 0.3, np.abs(right + HALF).max()
    assert np.abs(left - HALF).max() < 0.3, np.abs(left - HALF).max()


if __name__ == "__main__":
    test_curbs_bridge_openings()
    print("ok")
