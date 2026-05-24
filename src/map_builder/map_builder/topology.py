"""Lane geometry in travel direction, junction connections and stitches.

Junctions: there is no paint or curb to follow inside one, and a point cloud map has no
record of which way traffic went through it. So movements come from geometry and the
rules of right-hand traffic (geometric_connections): every road arriving at a junction
connects to every other road leaving it, lane for lane when going straight on, from the
rightmost lane when turning right and from the leftmost when turning left. A turning
connector's centre is a fillet (straight run-in, circular arc, straight run-out) between
the lane ends; straight-through connectors and turns whose lane directions do not meet
ahead are cubic Beziers per boundary. Either way the connector starts and ends exactly on
the boundaries it joins.

Stitches: a road can be cut where it is not a junction, where it passes over or under
another road (sheet split). A lane that dead-ends and a lane that starts ahead of it,
heading the same way, at the same lateral position and at a height reachable on a road
slope, are taken to be the same lane and joined.
"""
from dataclasses import dataclass

import numpy as np

from .lanes import boundaries

STITCH_GAP = 120.0      # [m] longest gap a stitch may close (highway under a deck + trims)
STITCH_LATERAL = 1.0    # [m]
STITCH_ANGLE = np.radians(15.0)
STITCH_SLOPE = 0.12     # max road grade across a stitched gap
HEADING_FIT = 25.0      # [m] lane end a connector's end heading is fitted over ...
HEADING_FIT_CURVED = 15.0  # [m] ... or this much of it when the lane curves into its end
STRAIGHT_CURVATURE = 1.0 / 400.0  # [1/m] below this a lane end counts as straight


@dataclass
class LaneGeometry:
    lane: object
    sheet: int
    left: np.ndarray      # (S, 2) in travel direction
    right: np.ndarray
    z: np.ndarray         # (S,) surface height along the lane
    end_kind: str         # "junction" | "end" at the lane's downstream end
    start_kind: str

    @property
    def centre(self):
        return 0.5 * (self.left + self.right)

    def heading(self, at_end):
        """Travel direction at the lane's downstream (at_end) or upstream end.

        The last metres of a lane are its least reliable part: the lane is cut where the
        curbs start to spread at a junction mouth or a ramp taper, and the centre between
        the curbs bends there by a few degrees. A connector carries an end heading 3 degrees
        off 1.5 m sideways over a 90 m merge zone. So the heading comes from a fit over the
        lane's last HEADING_FIT metres: a straight line when that stretch is straight, a
        quadratic over the last HEADING_FIT_CURVED metres when the lane curves into its end."""
        quad = self._end_fit(at_end, HEADING_FIT, 2)
        if quad is None:
            c = self.centre
            d = c[-1] - c[0]
            return d / np.linalg.norm(d)
        v, a = quad[1], 2.0 * quad[2]
        curvature = abs(v[0] * a[1] - v[1] * a[0]) / np.linalg.norm(v) ** 3
        if curvature < STRAIGHT_CURVATURE:
            fit = self._end_fit(at_end, HEADING_FIT, 1)
        else:
            fit = self._end_fit(at_end, HEADING_FIT_CURVED, 2)
        d = (quad if fit is None else fit)[1]
        return d / np.linalg.norm(d)

    def _end_fit(self, at_end, length, degree):
        """Polynomial fit of the centre against distance s from the given end into the lane,
        over s <= length; row k is the s^k coefficient. Row 1 is turned to point the way of
        travel (the curvature computed from rows 1 and 2 does not depend on its sign)."""
        c = self.centre[::-1] if at_end else self.centre
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))])
        near = s <= length
        if near.sum() < degree + 3:
            return None
        coef = np.linalg.lstsq(np.stack([s[near] ** k for k in range(degree + 1)], axis=1),
                               c[near], rcond=None)[0]
        if at_end:
            coef[1] = -coef[1]
        return coef


@dataclass
class Connector:
    src: int              # lane id
    dst: int
    count: int            # 1 for a junction movement, 0 for a stitch
    left: np.ndarray
    right: np.ndarray
    turn: str             # straight | left | right
    kind: str             # junction | stitch


def lane_geometry(segments):
    out = {}
    for seg in segments:
        b = boundaries(seg)
        for lane in seg.lanes:
            lo = seg.xy + b[lane.index][0][:, None] * seg.normal
            hi = seg.xy + b[lane.index + 1][0][:, None] * seg.normal
            if lane.forward:
                out[lane.id] = LaneGeometry(lane, seg.sheet, hi, lo, seg.z, seg.end_kind,
                                            seg.start_kind)
            else:
                out[lane.id] = LaneGeometry(lane, seg.sheet, lo[::-1], hi[::-1], seg.z[::-1],
                                            seg.start_kind, seg.end_kind)
    return out


def bezier(p0, t0, p1, t1, step=0.5):
    chord = np.linalg.norm(p1 - p0)
    k = 0.4 * chord
    c0, c1 = p0 + k * t0, p1 - k * t1
    n = max(int(np.ceil(1.3 * chord / step)), 2)
    u = np.linspace(0.0, 1.0, n + 1)[:, None]
    return ((1 - u) ** 3) * p0 + 3 * ((1 - u) ** 2) * u * c0 + 3 * (1 - u) * u ** 2 * c1 \
        + u ** 3 * p1


def _turn(t0, t1):
    ang = np.degrees(np.arctan2(t0[0] * t1[1] - t0[1] * t1[0], t0 @ t1))
    if ang > 30.0:
        return "left"
    if ang < -30.0:
        return "right"
    return "straight"


def junction_ids(graph_edges, segments):
    """Junction id of every skeleton node. A wide junction thins into several branch nodes
    joined by short edges that are too short to keep as segments (a 10 m road between a
    junction and the next one too): nodes joined by an edge with no segment on it are one
    junction. graph_edges: (node_a, node_b) of every skeleton edge, node ids as in the
    segments."""
    kept = {(s.start_node, s.end_node) for s in segments}
    parent = {}

    def find(n):
        parent.setdefault(n, n)
        while parent[n] != n:
            parent[n] = parent[parent[n]]
            n = parent[n]
        return n

    for a, b in graph_edges:
        find(a), find(b)
        if (a, b) not in kept and (b, a) not in kept:
            parent[find(a)] = find(b)
    return {n: find(n) for n in parent}


def geometric_connections(geoms, segments, junction_of, max_turn=np.radians(150.0),
                          straight=np.radians(35.0)):
    """Junction movements from geometry alone (nothing records where traffic went): at every
    junction, each road arriving connects to each other road leaving (no U-turns, turns
    sharper than max_turn). Lanes follow right-hand traffic: straight on lane for lane
    counted from the right, a right turn from the rightmost lane into the rightmost, a left
    turn from the leftmost into the leftmost. Returns {(lane a, lane b): 1}."""
    seg = {s.id: s for s in segments}
    arriving, leaving = {}, {}
    for lane_id, g in geoms.items():
        s = seg[g.lane.segment]
        end, start = (s.end_node, s.start_node) if g.lane.forward else (s.start_node, s.end_node)
        if g.end_kind == "junction":
            j = junction_of.get(end, end)
            arriving.setdefault(j, {}).setdefault(s.id, []).append(lane_id)
        if g.start_kind == "junction":
            j = junction_of.get(start, start)
            leaving.setdefault(j, {}).setdefault(s.id, []).append(lane_id)

    def right_to_left(ids):
        return sorted(ids, key=lambda k: geoms[k].lane.index * (1 if geoms[k].lane.forward else -1))

    counts = {}
    for j, ins in arriving.items():
        for sa, la in ins.items():
            la = right_to_left(la)
            for sb, lb in leaving.get(j, {}).items():
                if sb == sa:
                    continue
                lb = right_to_left(lb)
                t0, t1 = geoms[la[0]].heading(True), geoms[lb[0]].heading(False)
                angle = np.arctan2(t0[0] * t1[1] - t0[1] * t1[0], t0 @ t1)
                if abs(angle) > max_turn:
                    continue
                if abs(angle) < straight:
                    pairs = list(zip(la, lb))
                elif angle > 0:
                    pairs = [(la[-1], lb[-1])]
                else:
                    pairs = [(la[0], lb[0])]
                for a, b in pairs:
                    counts[(a, b)] = 1
    return counts


def fillet(p0, t0, p1, t1, step=0.5):
    """Line - circular arc - line from p0 (heading t0) to p1 (heading t1): the largest arc
    tangent to both headings, the way road design (and OpenDRIVE junctions) shape turns.
    None when the two rays do not meet ahead of both points."""
    cross = t0[0] * t1[1] - t0[1] * t1[0]
    theta = np.arctan2(cross, t0 @ t1)
    if abs(theta) < np.radians(20.0):
        return None
    a, b = np.linalg.solve(np.stack([t0, t1], axis=1), p1 - p0)
    if a <= 0.0 or b <= 0.0:
        return None
    tangent_len = min(a, b)
    r = tangent_len / np.tan(abs(theta) / 2.0)
    q0 = p0 + (a - tangent_len) * t0
    q1 = p1 - (b - tangent_len) * t1
    side = 1.0 if theta > 0 else -1.0
    centre = q0 + side * r * np.array([-t0[1], t0[0]])
    start = np.arctan2(*(q0 - centre)[::-1])
    arc_n = max(int(np.ceil(r * abs(theta) / step)), 2)
    ang = start + side * np.linspace(0.0, abs(theta), arc_n + 1)
    arc = centre + r * np.stack([np.cos(ang), np.sin(ang)], axis=1)
    pieces = []
    for p, q in ((p0, q0), (q1, p1)):
        n = int(np.linalg.norm(q - p) / step)
        pieces.append(p + np.linspace(0.0, 1.0, n + 2)[:, None] * (q - p) if n > 0
                      else np.stack([p, q]))
    path = np.concatenate([pieces[0][:-1], arc, pieces[1][1:]])
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-3]
    return path[keep]


def _offset_path(centre, w0, w1):
    """Left and right boundaries at +/- half width (width varies linearly along the path)."""
    d = np.gradient(centre, axis=0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    n = np.stack([-d[:, 1], d[:, 0]], axis=1)
    half = 0.5 * np.linspace(w0, w1, len(centre))[:, None]
    return centre + half * n, centre - half * n


def build_connectors(geoms, movements):
    """Junction connectors for the movements {(lane a, lane b): 1}."""
    out = []
    for (a, b), count in sorted(movements.items()):
        ga, gb = geoms[a], geoms[b]
        t0, t1 = ga.heading(True), gb.heading(False)
        centre = fillet(ga.centre[-1], t0, gb.centre[0], t1)
        if centre is None:
            left = bezier(ga.left[-1], t0, gb.left[0], t1)
            right = bezier(ga.right[-1], t0, gb.right[0], t1)
        else:
            w0 = np.linalg.norm(ga.left[-1] - ga.right[-1])
            w1 = np.linalg.norm(gb.left[0] - gb.right[0])
            left, right = _offset_path(centre, w0, w1)
            left[0], left[-1] = ga.left[-1], gb.left[0]
            right[0], right[-1] = ga.right[-1], gb.right[0]
        out.append(Connector(a, b, count, left, right, _turn(t0, t1), "junction"))
    return out


def stitch(geoms, connectors=()):
    """Join each dead-end lane to the lane that continues it straight ahead across a gap
    (see the module docstring)."""
    joined_src = {c.src for c in connectors}
    joined_dst = {c.dst for c in connectors}
    ends = [g for g in geoms.values() if g.end_kind == "end" and g.lane.id not in joined_src]
    starts = [g for g in geoms.values()
              if g.start_kind == "end" and g.lane.id not in joined_dst]
    out, used = [], set()
    for a in ends:
        p, t = a.centre[-1], a.heading(True)
        best = None
        for b in starts:
            if b.lane.segment == a.lane.segment or b.lane.id in used:
                continue
            if np.arccos(np.clip(t @ b.heading(False), -1, 1)) > STITCH_ANGLE:
                continue
            d = b.centre[0] - p
            mean_t = t + b.heading(False)
            mean_t /= np.linalg.norm(mean_t)
            along = d @ mean_t
            lateral = abs(mean_t[0] * d[1] - mean_t[1] * d[0])
            if not (0.0 < along < STITCH_GAP) or lateral > STITCH_LATERAL:
                continue
            if abs(b.z[0] - a.z[-1]) > STITCH_SLOPE * along + 0.3:
                continue
            if best is None or lateral < best[0]:
                best = (lateral, b)
        if best is None:
            continue
        b = best[1]
        used.add(b.lane.id)
        left = bezier(a.left[-1], t, b.left[0], b.heading(False))
        right = bezier(a.right[-1], t, b.right[0], b.heading(False))
        out.append(Connector(a.lane.id, b.lane.id, 0, left, right, "straight", "stitch"))
    return out
