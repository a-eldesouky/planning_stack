"""Write the extracted lanes as a Lanelet2 map in Autoware's layout.

Autoware's "Local" projector reads node coordinates from local_x / local_y / ele tags, so
every node gets those (map frame metres) next to the lat/lon Lanelet2 writes.
  <out>/lanelet2_map.osm
  <out>/map_projector_info.yaml
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

import lanelet2
from lanelet2.core import AttributeMap, Lanelet, LaneletMap, LineString3d, Point3d
from lanelet2.io import Origin
from lanelet2.projection import LocalCartesianProjector

from .lanes import boundaries

BOUNDARY_TAGS = {
    "curb": {"type": "road_border"},
    "virtual": {"type": "virtual"},
}


class _Ids:
    def __init__(self):
        self.n = 0

    def __call__(self):
        self.n += 1
        return self.n


SNAP_TOL = 0.06  # [m] curbs of adjacent segments (e.g. either side of a median) are traced
                 # independently and can land a few cm apart; below a station (1 m) or a
                 # lane (3.5 m) apart, so merging within this radius only removes duplicates


def to_lanelet2(segments, connectors):
    ids = _Ids()
    lmap = LaneletMap()
    grid = {}  # (cell_x, cell_y) -> [Point3d, ...], for snapping near-duplicate points

    def cell(x, y):
        return (int(x // SNAP_TOL), int(y // SNAP_TOL))

    def snap(x, y, avoid):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for p in grid.get((cell(x, y)[0] + dx, cell(x, y)[1] + dy), ()):
                    if p not in avoid and (p.x - x) ** 2 + (p.y - y) ** 2 <= SNAP_TOL ** 2:
                        return p
        return None

    def point(x, y, h, avoid):
        p = snap(x, y, avoid)
        if p is None:
            p = Point3d(ids(), float(x), float(y), float(h))
        grid.setdefault(cell(p.x, p.y), []).append(p)
        return p

    def linestring(xy, z, tags, first=None, last=None):
        # first/last, if given, are an adjacent lanelet's own boundary points (shared at a
        # connector). Drop a sample that lands within SNAP_TOL of one of them: keeping it
        # would just be a few-cm near-duplicate of the point it is next to.
        samples = list(zip(xy, z))
        for end, keep_slice in ((first, slice(2, None)), (last, slice(None, -2))):
            if end is not None and len(samples) > 2:
                (x, y), _ = samples[1] if end is first else samples[-2]
                if (x - end.x) ** 2 + (y - end.y) ** 2 <= SNAP_TOL ** 2:
                    samples = ([samples[0]] + samples[keep_slice]) if end is first \
                        else (samples[keep_slice] + [samples[-1]])
        if first is not None:
            grid.setdefault(cell(first.x, first.y), []).append(first)
        if last is not None:
            grid.setdefault(cell(last.x, last.y), []).append(last)
        n = len(samples)
        pts, prev = [], first
        for i, ((x, y), h) in enumerate(samples):
            if i == 0 and first is not None:
                p = first
            elif i == n - 1 and last is not None:
                p = last
            else:
                avoid = {prev} if last is None or i != n - 2 else {prev, last}
                p = point(x, y, h, avoid)
            pts.append(p)
            prev = p
        return LineString3d(ids(), pts, AttributeMap(tags))

    lanelets = {}
    for seg in segments:
        lines = []
        for offs, kind in boundaries(seg):
            tags = dict(BOUNDARY_TAGS[kind])
            xy = seg.xy + offs[:, None] * seg.normal
            # one height per station: curb points can sit over a lower road's cells
            lines.append(linestring(xy, seg.z, tags))
        for lane in seg.lanes:
            lo, hi = lines[lane.index], lines[lane.index + 1]
            left, right = (hi, lo) if lane.forward else (lo.invert(), hi.invert())
            ll = Lanelet(ids(), left, right, AttributeMap({
                "type": "lanelet", "subtype": "road",
                "location": "urban", "one_way": "yes", "participant:vehicle": "yes"}))
            lmap.add(ll)
            lanelets[lane.id] = ll
    shared = {}  # frozenset of a boundary's two anchor points -> its LineString3d
    for c in connectors:
        a, b = lanelets[c.src], lanelets[c.dst]
        bounds = []
        for xy, first, last in ((c.left, a.leftBound[-1], b.leftBound[0]),
                                (c.right, a.rightBound[-1], b.rightBound[0])):
            # the opposite-direction connector through the same two lanes (or, in a
            # multi-lane movement, a laterally adjacent connector) reaches this same pair
            # of segment-shared anchor points for its own matching boundary; reuse that
            # linestring (inverted if its direction runs the other way) rather than
            # re-tracing an independent, near-duplicate curve between the same two points.
            key = frozenset((first.id, last.id))
            ls = shared.get(key)
            if ls is not None:
                bounds.append(ls if ls[0].id == first.id else ls.invert())
                continue
            z = np.linspace(first.z, last.z, len(xy))
            ls = linestring(xy, z, {"type": "virtual"}, first, last)
            shared[key] = ls
            bounds.append(ls)
        tags = {"type": "lanelet", "subtype": "road", "location": "urban", "one_way": "yes",
                "participant:vehicle": "yes"}
        if c.kind == "junction":
            tags["turn_direction"] = c.turn
        lmap.add(Lanelet(ids(), bounds[0], bounds[1], AttributeMap(tags)))
    return lmap


def write(lmap, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "lanelet2_map.osm")
    lanelet2.io.write(path, lmap, LocalCartesianProjector(Origin(0.0, 0.0)))
    tree = ET.parse(path)
    for node in tree.getroot().iter("node"):
        p = lmap.pointLayer[int(node.get("id"))]
        for key, value in (("local_x", p.x), ("local_y", p.y), ("ele", p.z)):
            for tag in node.findall("tag"):
                if tag.get("k") == key:
                    node.remove(tag)
            ET.SubElement(node, "tag", k=key, v=f"{value:.3f}")
    tree.write(path, encoding="UTF-8", xml_declaration=True)
    with open(os.path.join(out_dir, "map_projector_info.yaml"), "w") as f:
        f.write("projector_type: Local\n")
    return path
