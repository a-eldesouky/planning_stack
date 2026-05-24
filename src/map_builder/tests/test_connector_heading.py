#!/usr/bin/env python3
"""Connector end headings.

A highway lane cut at a ramp merge: the lane runs straight, but its last 5 m bend 0.3 m
sideways because the centre between the curbs follows a curb that starts to spread. The
lane continues straight 90 m ahead. Checks that the connector across the merge zone stays
within 0.45 m of the straight line (a heading taken from the bent last metres puts it about
1 m off), and that the heading at the end of a lane on a 40 m radius curve is still the
curve's own tangent.

Run: python3 -m pytest tests/  (or python3 tests/test_connector_heading.py).
"""
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from map_builder import topology  # noqa: E402

WIDTH = 3.5
GAP = 90.0


def lane(lane_id, centre, segment):
    tan = np.gradient(centre, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    normal = np.stack([-tan[:, 1], tan[:, 0]], axis=1)
    return topology.LaneGeometry(SimpleNamespace(id=lane_id, segment=segment), 0,
                                 centre + 0.5 * WIDTH * normal, centre - 0.5 * WIDTH * normal,
                                 np.zeros(len(centre)), "junction", "junction")


def test_merge_zone_connector():
    x = np.arange(0.0, 101.0)
    y = np.where(x > 95.0, 0.3 * (x - 95.0) / 5.0, 0.0)     # the bent last 5 m
    a = lane(0, np.stack([x, y], axis=1), 0)
    x2 = np.arange(100.0 + GAP, 300.0 + GAP)
    b = lane(1, np.stack([x2, np.zeros_like(x2)], axis=1), 1)
    con = topology.build_connectors({0: a, 1: b}, {(0, 1): 5})
    assert len(con) == 1
    # each boundary stays near its own straight line (the bent end is 0.3 m off it)
    for bound, y in ((con[0].left, 0.5 * WIDTH), (con[0].right, -0.5 * WIDTH)):
        off = np.abs(bound[:, 1] - y)
        assert off.max() < 0.45, off.max()


def test_curve_end_heading():
    radius = 40.0
    ang = np.linspace(-np.pi / 2, 0.0, 64)           # a quarter circle, ends heading +y
    c = lane(0, radius * np.stack([np.cos(ang), np.sin(ang)], axis=1), 0)
    for at_end, expect in ((True, (0.0, 1.0)), (False, (1.0, 0.0))):
        h = c.heading(at_end)
        err = np.degrees(np.arccos(np.clip(h @ np.array(expect), -1.0, 1.0)))
        assert err < 2.0, (at_end, err)


if __name__ == "__main__":
    test_merge_zone_connector()
    test_curve_end_heading()
    print("ok")
