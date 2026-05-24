"""Road segments between junctions, and the lanes on each one.

A segment starts as a skeleton edge of one sheet. Stations every STEP metres carry a
tangent, a left normal and a surface height. At each station the curbs are where a ray along
the normal leaves the drivable mask. Near a junction the road opens on one side (a T) or
widens (corner radii), so the segment is cut back to where the curb-to-curb width and the
centre stay at the segment's normal values; the stations are then moved to the middle
between the curbs, so the geometry follows curbs rather than the skeleton.

A point cloud map has no lane paint, so the lanes come from the road's width: a road wider
than SPLIT_LANES is split into round(width / LANE_WIDTH) lanes of equal width. Directions
follow right-hand traffic: the right half of the lanes runs in station order, the left half
against it (with an odd lane count the left half has the extra lane). A road
narrower than SPLIT_LANES is one lane, in station order. One-way roads and parking strips
cannot be told apart from this alone (see the README's limits).
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter

STEP = 1.0              # [m] station spacing
MAX_HALF_WIDTH = 25.0   # [m] give up looking for a curb beyond this (4+4 lane highway: ~19 m)
SPLIT_LANES = 5.5       # [m] a road wider than this is split into lanes ...
LANE_WIDTH = 3.5        # [m] ... of about this width
WIDTH_TOL = 0.6         # [m] width / centre deviation that marks a junction mouth
OPENING = 25            # [stations] curb openings shorter than about half this are bridged
CURB_SLOPE = 0.35       # a curb moving sideways faster than this per metre turns away (junction)
MIN_UPPER_LENGTH = 30.0  # [m] shorter pieces of an upper level are not built as roads


@dataclass
class Segment:
    id: int
    sheet: int
    xy: np.ndarray                  # (S, 2) stations
    z: np.ndarray                   # (S,) surface height
    tangent: np.ndarray             # (S, 2)
    normal: np.ndarray              # (S, 2) left normal
    start_kind: str                 # "junction" | "end"
    end_kind: str
    right_edge: np.ndarray = None   # (S,) offset of the right curb (negative)
    left_edge: np.ndarray = None    # (S,) offset of the left curb (positive)
    lanes: list = field(default_factory=list)
    start_node: int = -1            # skeleton node at each end (unique across sheets)
    end_node: int = -1


@dataclass
class Lane:
    id: int
    segment: int
    index: int                      # 0 = rightmost in station order
    forward: bool                   # travels in station order


def _arc(xy):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


def _resample(xy, step):
    s = _arc(xy)
    if s[-1] < step:
        return None
    t = np.linspace(0.0, s[-1], int(round(s[-1] / step)) + 1)
    return np.stack([np.interp(t, s, xy[:, 0]), np.interp(t, s, xy[:, 1])], axis=1)


def _frame(xy, sigma=3.0):
    xy = np.stack([gaussian_filter1d(xy[:, 0], sigma, mode="nearest"),
                   gaussian_filter1d(xy[:, 1], sigma, mode="nearest")], axis=1)
    tan = np.gradient(xy, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    return xy, tan, np.stack([-tan[:, 1], tan[:, 0]], axis=1)


def curb_offsets(xy, normal, grid, mask, smooth=True):
    """Offsets of the right (negative) and left (positive) curb at every station."""
    d = np.arange(0.0, MAX_HALF_WIDTH, 0.1)
    out = []
    for sign in (-1.0, 1.0):
        p = xy[:, None, :] + sign * d[None, :, None] * normal[:, None, :]
        rc = grid.to_cell(p.reshape(-1, 2)).reshape(len(xy), len(d), 2)
        r = np.clip(rc[..., 0], 0, mask.shape[0] - 1)
        c = np.clip(rc[..., 1], 0, mask.shape[1] - 1)
        inside = mask[r, c] > 0
        first_out = np.argmax(~inside, axis=1)
        first_out[inside.all(axis=1)] = len(d) - 1
        off = d[first_out]
        if smooth:
            # a driveway or parking entry opens the curb outward for a few metres; bridge
            # it from the curb on either side (a lane added in a taper widens slowly and is
            # followed by the long median)
            base = median_filter(off, size=OPENING, mode="nearest")
            gap = off > base + WIDTH_TOL
            if gap.any() and not gap.all():
                i = np.arange(len(off))
                off[gap] = np.interp(i[gap], i[~gap], off[~gap])
            off = gaussian_filter1d(median_filter(off, size=5, mode="nearest"), 2.0,
                                    mode="nearest")
        out.append(sign * off)
    return out


def _steady(ok, run=3):
    """ok[i] and the next run-1 stations are ok."""
    if len(ok) < run:
        return np.zeros_like(ok)
    w = np.convolve(ok.astype(int), np.ones(run, int), mode="valid") == run
    return np.r_[w, np.zeros(run - 1, bool)]


def _grow_steady(right, left, lo, hi):
    """Grow [lo, hi] outward while both curbs run on smoothly: each found, and moving less
    than CURB_SLOPE sideways per metre. A lane added on one side (a merge taper moves its
    curb out by a lane width over 30 to 60 m, about 0.1 m per metre) or a road slowly
    widening onto a bridge is kept to its end; at a junction mouth a curb turns away (a
    corner) or the ray runs out through the crossing road, and growth stops there."""
    lost = (right <= -MAX_HALF_WIDTH + 0.2) | (left >= MAX_HALF_WIDTH - 0.2)  # no curb found
    rs = median_filter(right, size=5, mode="nearest")
    ls = median_filter(left, size=5, mode="nearest")

    def smooth(j, k):
        return not lost[j] and abs(rs[j] - rs[k]) < CURB_SLOPE * STEP and \
            abs(ls[j] - ls[k]) < CURB_SLOPE * STEP

    while lo > 0 and smooth(lo - 1, lo):
        lo -= 1
    while hi < len(rs) - 1 and smooth(hi + 1, hi):
        hi += 1
    return lo, hi


def make_segments(graph, grid, sheet, first_id=0, dead_end_trim=2.0, node_base=0):
    """Cut skeleton edges back from junction mouths and centre them between the curbs."""
    mask = sheet.mask
    segments = []
    for e in graph.edges:
        pts = _resample(grid.to_xy(e.pixels), STEP)
        if pts is None or len(pts) < 8:
            continue
        xy, tan, normal = _frame(pts)
        right, left = curb_offsets(xy, normal, grid, mask, smooth=False)
        width, centre = left - right, 0.5 * (left + right)
        typical = np.median(width)
        ok = (np.abs(width - typical) < WIDTH_TOL) & (np.abs(centre) < WIDTH_TOL)
        kinds = ["junction" if graph.node_kind[n] == "branch" else "end" for n in (e.a, e.b)]
        fwd, back = _steady(ok), _steady(ok[::-1])[::-1]
        if not fwd.any():
            continue
        lo, hi = _grow_steady(right, left, int(np.argmax(fwd)),
                              len(ok) - 1 - int(np.argmax(back[::-1])))
        lo += 1 if kinds[0] == "junction" else int(dead_end_trim / STEP)
        hi -= 1 if kinds[1] == "junction" else int(dead_end_trim / STEP)
        if hi - lo < 4:
            continue
        if sheet.index > 0 and (hi - lo) * STEP < MIN_UPPER_LENGTH:
            continue    # a deck patch over a crossing street; stitching bridges it
        xy, normal = xy[lo:hi + 1], normal[lo:hi + 1]
        centre = 0.5 * np.add(*curb_offsets(xy, normal, grid, mask))
        moved = _resample(xy + centre[:, None] * normal, STEP)
        if moved is None or len(moved) < 5:
            continue
        xy, tan, normal = _frame(moved, sigma=2.0)
        seg = Segment(first_id + len(segments), sheet.index, xy, sheet.height(grid, xy), tan,
                      normal, kinds[0], kinds[1])
        seg.right_edge, seg.left_edge = curb_offsets(xy, normal, grid, mask)
        seg.start_node, seg.end_node = node_base + e.a, node_base + e.b
        segments.append(seg)
    return segments


def boundaries(seg):
    """[(offsets (S,), kind)] from right to left; kind: curb | virtual (a lane line the
    builder placed, there being no paint to measure it from)."""
    b = [(seg.right_edge, "curb"), (seg.left_edge, "curb")]
    width = np.median(seg.left_edge - seg.right_edge)
    n = max(2, int(round(width / LANE_WIDTH))) if width > SPLIT_LANES else 1
    for k in range(1, n):
        b.insert(k, (seg.right_edge + (seg.left_edge - seg.right_edge) * k / n, "virtual"))
    return b


def assign_directions(segments):
    """Lanes of every segment, right-hand traffic (see the module docstring)."""
    lane_id = 0
    for seg in segments:
        n_lanes = len(boundaries(seg)) - 1
        forward_lanes = n_lanes // 2 if n_lanes > 1 else 1
        seg.lanes = []
        for n in range(n_lanes):
            seg.lanes.append(Lane(lane_id, seg.id, n, n < forward_lanes))
            lane_id += 1
