"""Road surface from an unlabelled point cloud (x, y, z only).

A town's point cloud map has no classes, no intensity and no colour; the road has to be
found from shape alone. Three observations do it:

  - the road, sidewalks, yards, plazas and roofs are flat surfaces; walls, trees and poles
    are not;
  - a surface is continuous across a slope or a ramp, but a curb breaks it: the sidewalk is
    10 to 30 cm above the road, a step no road surface has between two 0.2 m cells;
  - the road is the surface that lies below its curbs. Across a curb a sidewalk steps up
    from the road; seen from the sidewalk, the road steps down.

So: per 0.2 m cell, the points are split into height levels (gaps over LEVEL_GAP); a level
spread over less than FLAT is a surface patch. Neighbouring patches with heights within
SMOOTH join into regions. A region whose curb steps (5 to 40 cm) go up on at least
ROAD_UP_SHARE of its border, along at least MIN_CURB metres of curb, and that covers at
least MIN_ROAD_AREA, is road. Everything below is in the cloud's own frame.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .raster import CELL

LEVEL_GAP = 0.25        # [m] points further apart vertically in one cell are two levels
FLAT = 0.06             # [m] a level thinner than this is a surface patch
SMOOTH = 0.04           # [m] neighbouring patches closer in height are one surface
CURB_MIN, CURB_MAX = 0.05, 0.40   # [m] a step in this range between surfaces is a curb
ROAD_UP_SHARE = 0.7     # road: at least this share of its curb steps go up
MIN_CURB = 40.0         # [m] ... along at least this much curb
MIN_ROAD_AREA = 2000.0  # [m2] ... and at least this large


def surfaces(xyz):
    """Flat surface patches: (cell, z, points, x0, y0, width) with cell = row * width + col,
    sorted by cell then z."""
    x0, y0 = xyz[:, 0].min(), xyz[:, 1].min()
    width = int((xyz[:, 0].max() - x0) / CELL) + 1
    col = ((xyz[:, 0] - x0) / CELL).astype(np.int64)
    row = ((xyz[:, 1] - y0) / CELL).astype(np.int64)
    cell = row * width + col
    order = np.lexsort((xyz[:, 2], cell))
    cell, z = cell[order], xyz[order, 2]
    new = np.r_[True, (np.diff(cell) != 0) | (np.diff(z) > LEVEL_GAP)]
    lev = np.cumsum(new) - 1
    lo = z[new]
    hi = np.full(lev[-1] + 1, -np.inf)
    np.maximum.at(hi, lev, z)
    count = np.bincount(lev)
    flat = (hi - lo) < FLAT
    return cell[new][flat], (0.5 * (lo + hi))[flat], count[flat], x0, y0, width


def _neighbours(cell, z, width, offsets, max_levels=3):
    """Pairs (i, j) of patches in neighbouring cells (by the given cell offsets)."""
    for d in offsets:
        target = cell + d
        lo = np.searchsorted(cell, target, "left")
        hi = np.searchsorted(cell, target, "right")
        for k in range(max_levels):
            j = lo + k
            ok = j < hi
            if abs(d) == 1:     # no wrap-around from the end of one row to the next
                ok &= (cell % width) != (width - 1 if d == 1 else 0)
            i = np.nonzero(ok)[0]
            yield i, j[ok]


def regions(cell, z, width):
    """Label of the smooth surface region of every patch."""
    pairs = [np.stack([i, j], 1) for i, j in _neighbours(cell, z, width, (1, width))]
    e = np.concatenate(pairs)
    e = e[np.abs(z[e[:, 0]] - z[e[:, 1]]) < SMOOTH]
    g = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(cell), len(cell)))
    return connected_components(g, directed=False)[1]


def road_regions(cell, z, label, width):
    """Labels of the regions that are road (see the module docstring)."""
    n = label.max() + 1
    up, down = np.zeros(n), np.zeros(n)
    for i, j in _neighbours(cell, z, width, (1, -1, width, -width)):
        other = label[i] != label[j]
        dz = z[j] - z[i]
        u = other & (dz > CURB_MIN) & (dz < CURB_MAX)
        d = other & (dz < -CURB_MIN) & (dz > -CURB_MAX)
        np.add.at(up, label[i][u], 1)
        np.add.at(down, label[i][d], 1)
    area = np.bincount(label, minlength=n) * CELL * CELL
    share = up / np.maximum(up + down, 1)
    return np.nonzero((share >= ROAD_UP_SHARE) & (up * CELL >= MIN_CURB) &
                      (area >= MIN_ROAD_AREA))[0]


def road_cloud(xyz):
    """The road surface for raster.make_sheets: one point per road patch (cell centre,
    patch height), and the number of cloud points in each patch."""
    cell, z, count, x0, y0, width = surfaces(xyz)
    label = regions(cell, z, width)
    road = np.isin(label, road_regions(cell, z, label, width))
    row, col = np.divmod(cell[road], width)
    pts = np.stack([x0 + (col + 0.5) * CELL, y0 + (row + 0.5) * CELL, z[road]], axis=1)
    return pts, count[road].astype(np.uint32)
