#!/usr/bin/env python3
"""Building from an unlabelled point cloud (x, y, z only).

  - read_pcd decodes ascii, binary and binary_compressed (LZF) files to the same points;
  - pcd_ground finds the road of a synthetic crossroads: two 8 m streets at z = 0 with
    10 cm curbs up to sidewalks, yards behind them and a small patch below the yards: the
    street cells and nothing else are road (each other surface fails exactly one rule);
  - geometric_connections gives a two-lane crossroads every movement except U-turns:
    4 approaches x (straight, left, right) = 12.

Run: python3 -m pytest tests/  (or python3 tests/test_pcd.py).
"""
import os
import struct
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from map_builder import lanes, pcd_ground, raster, skeleton, topology  # noqa: E402
from map_builder.pcd import read_pcd  # noqa: E402
from map_builder.raster import CELL  # noqa: E402

HALF = 4.0       # street half width
ARM = 80.0       # street arm length from the crossing


def _header(n, kind):
    return (f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA {kind}\n").encode()


def _lzf_literals(raw):
    """LZF stream of literal runs only (valid, if uncompressed)."""
    out = bytearray()
    for i in range(0, len(raw), 32):
        chunk = raw[i:i + 32]
        out.append(len(chunk) - 1)
        out += chunk
    return bytes(out)


def test_read_pcd_formats():
    pts = np.random.default_rng(0).normal(size=(500, 3)).astype(np.float32)
    raw = b"".join(np.ascontiguousarray(pts[:, k]).tobytes() for k in range(3))
    packed = _lzf_literals(raw)
    with tempfile.TemporaryDirectory() as d:
        files = {
            "ascii": _header(len(pts), "ascii") +
            "\n".join(" ".join(f"{v:.9g}" for v in p) for p in pts).encode() + b"\n",
            "binary": _header(len(pts), "binary") + pts.tobytes(),
            "binary_compressed": _header(len(pts), "binary_compressed") +
            struct.pack("<II", len(packed), len(raw)) + packed,
        }
        for kind, data in files.items():
            path = os.path.join(d, f"{kind}.pcd")
            with open(path, "wb") as f:
                f.write(data)
            got = read_pcd(path)
            assert np.allclose(got, pts, atol=1e-6), kind
        flipped = read_pcd(os.path.join(d, "binary.pcd"), carla_frame=True)
        assert np.allclose(flipped[:, 1], -pts[:, 1])


def test_lzf_back_reference():
    from map_builder.pcd import _lzf_decompress
    # literal "abcd", then a back reference of length 8 at distance 4 (overlapping)
    stream = bytes([3]) + b"abcd" + bytes([(6 << 5) | 0, 3])
    assert _lzf_decompress(stream, 12) == b"abcdabcdabcd"


def crossroads_cloud():
    """Surface points every 0.1 m: streets at 0; 15 m sidewalks at +0.10 (large, with long
    curbs, but their steps go down to the street as often as up to the yards); yards at
    +0.25; a 20 x 20 m patch at +0.05 inside a yard (its steps all go up, but it is small)."""
    g = np.arange(-ARM, ARM, 0.1)
    X, Y = np.meshgrid(g, g)
    X, Y = X.ravel(), Y.ravel()
    street = (np.abs(X) <= HALF) | (np.abs(Y) <= HALF)
    walk = ~street & ((np.abs(X) <= HALF + 15.0) | (np.abs(Y) <= HALF + 15.0))
    patch = (X > 40) & (X < 60) & (Y > 40) & (Y < 60)
    z = np.where(street, 0.0, np.where(walk, 0.10, np.where(patch, 0.05, 0.25)))
    return np.stack([X, Y, z], axis=1)


def test_road_is_the_street_only():
    xyz, hits = pcd_ground.road_cloud(crossroads_cloud())
    assert len(xyz) > 0 and (hits > 0).all()
    on_street = (np.abs(xyz[:, 0]) <= HALF + CELL) | (np.abs(xyz[:, 1]) <= HALF + CELL)
    assert on_street.mean() > 0.999, on_street.mean()
    area = len(xyz) * CELL * CELL
    street_area = 2 * (2 * ARM) * (2 * HALF) - (2 * HALF) ** 2
    assert abs(area - street_area) / street_area < 0.03, (area, street_area)
    assert np.abs(xyz[:, 2]).max() < 0.01


def test_crossroads_movements():
    xyz, hits = pcd_ground.road_cloud(crossroads_cloud())
    grid = raster.make_grid(xyz)
    sheets = raster.make_sheets(grid, xyz, hits)
    assert len(sheets) == 1
    graph = skeleton.build_graph(skeleton.skeletonize(sheets[0].mask))
    segs = lanes.make_segments(graph, grid, sheets[0])
    assert len(segs) == 4, len(segs)
    lanes.assign_directions(segs)
    assert all(len(s.lanes) == 2 for s in segs)
    geoms = topology.lane_geometry(segs)
    edges = [(e.a, e.b) for e in graph.edges]
    counts = topology.geometric_connections(geoms, segs, topology.junction_ids(edges, segs))
    assert len(counts) == 12, len(counts)
    con = topology.build_connectors(geoms, counts)
    turns = sorted(c.turn for c in con)
    assert turns.count("straight") == 4 and turns.count("left") == 4 and \
        turns.count("right") == 4, turns


if __name__ == "__main__":
    test_read_pcd_formats()
    test_lzf_back_reference()
    test_road_is_the_street_only()
    test_crossroads_movements()
    print("ok")
