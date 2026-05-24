#!/usr/bin/env python3
"""Synthetic 40 m wide highway (4+4 lanes with shoulders) with a ragged edge: 1 m bumps
every 6 m along one side (guard rail posts, a kerb that is not straight), a 10 m wide side
road joining it, and a lane added on the other side towards one end (the curb moves out by
a lane width over 40 m).

Each bump grows a skeleton spur from the centre line out to the edge, 20 m long. Checks
that the spurs are pruned, so the highway stays one segment each side of the side road,
that the side road, which reaches well past the highway's edge, is kept, and that the
segment runs on through the added lane rather than being cut where the road widens.

Run: python3 -m pytest tests/  (or python3 tests/test_wide_road.py).
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from map_builder import lanes, raster, skeleton  # noqa: E402
from map_builder.raster import CELL  # noqa: E402

WIDTH = 40.0        # highway, curb to curb
LENGTH = 300.0
SIDE_WIDTH = 10.0
SIDE_LENGTH = 40.0  # beyond the highway's edge
ADDED = 3.5         # lane added on the near side ...
TAPER = (200.0, 240.0)  # ... over this stretch, and kept to the end


def highway_mask():
    margin = 10.0
    rows = int((WIDTH + SIDE_LENGTH + 2 * margin) / CELL)
    cols = int((LENGTH + 2 * margin) / CELL)
    mask = np.zeros((rows, cols), np.uint8)
    r0, c0 = int(margin / CELL), int(margin / CELL)
    r1, c1 = r0 + int(WIDTH / CELL), c0 + int(LENGTH / CELL)
    mask[r0:r1, c0:c1] = 1
    # bumps along one edge, kept away from the ends and from the side road
    for x in np.arange(30.0, LENGTH - 30.0, 6.0):
        if abs(x - LENGTH / 2) < SIDE_WIDTH:
            continue
        c = c0 + int(x / CELL)
        mask[r1:r1 + int(1.0 / CELL), c:c + int(1.0 / CELL)] = 1
    # side road off the same edge, in the middle
    cs = c0 + int((LENGTH - SIDE_WIDTH) / 2 / CELL)
    mask[r1:r1 + int(SIDE_LENGTH / CELL), cs:cs + int(SIDE_WIDTH / CELL)] = 1
    # added lane: the near curb moves out linearly over the taper
    for x in np.arange(TAPER[0], LENGTH, CELL):
        out = ADDED * min((x - TAPER[0]) / (TAPER[1] - TAPER[0]), 1.0)
        c = c0 + int(round(x / CELL))
        mask[r0 - int(round(out / CELL)):r0, c] = 1
    return mask, raster.Grid(0.0, 0.0, mask.shape)


def test_wide_road_spurs():
    mask, grid = highway_mask()
    graph = skeleton.build_graph(skeleton.skeletonize(mask))
    lengths = sorted(len(e.pixels) * CELL for e in graph.edges)
    # one T junction: two highway halves and the side road, no spurs
    assert len(graph.edges) == 3, lengths
    sheet = raster.Sheet(0, mask, np.zeros(mask.shape, np.float32))
    segments = lanes.make_segments(graph, grid, sheet)
    along = [s for s in segments if abs(s.tangent[len(s.xy) // 2][0]) > 0.9]
    across = [s for s in segments if abs(s.tangent[len(s.xy) // 2][1]) > 0.9]
    assert len(along) == 2 and len(across) == 1, [len(s.xy) for s in segments]
    # the skeleton stops short of each dead end and the side road's mouth is cut out;
    # most of the highway is covered
    assert sum(np.ptp(s.xy[:, 0]) for s in along) > 2.0 / 3.0 * LENGTH
    for s in along:
        assert abs(np.median(s.left_edge - s.right_edge) - WIDTH) < 1.0
    # the east piece runs through the taper to where the full width is reached and beyond
    east = max(along, key=lambda s: s.xy[:, 0].max())
    assert east.xy[:, 0].max() - 10.0 > TAPER[1] + 20.0, east.xy[:, 0].max()
    assert np.max(east.left_edge - east.right_edge) > WIDTH + ADDED - 0.5
    assert np.ptp(across[0].xy[:, 1]) > 0.5 * SIDE_LENGTH


if __name__ == "__main__":
    test_wide_road_spurs()
    print("ok")
