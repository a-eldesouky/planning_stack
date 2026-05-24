"""Bird's-eye rasters of the road surface, one per height level ("sheet").

A town is not a single surface: a bridge passes over a road, a ramp climbs over a street.
Road returns are grouped per 0.2 m cell into height levels (returns further apart than
LEVEL_GAP vertically are different surfaces). Sheet k holds the k-th level from the bottom
of every cell, so sheet 0 is the lowest drivable surface everywhere and higher sheets hold
whatever passes over it. Inside a sheet, neighbouring cells whose heights differ by more
than CLIFF are cut apart, so a bridge road and the street under it never touch in 2D.
Each sheet is then processed like a flat town, and road pieces split by a crossing are
joined again later by stitching lane ends that line up in 3D.
"""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy import ndimage
from scipy.ndimage import distance_transform_edt

CELL = 0.2          # [m]
LEVEL_GAP = 2.5     # [m] vertical gap that separates two surfaces in one cell
TOP_BAND = 0.5      # [m] a level's height is taken from its top band (deck top, not underside)
CLIFF = 0.4         # [m] height step between neighbouring cells that splits a sheet
THIN_HOLE = 1.0     # [m] enclosed holes narrower than twice this are filled


@dataclass
class Grid:
    x0: float
    y0: float
    shape: tuple

    def to_cell(self, xy):
        """(N, 2) map xy to (N, 2) integer (row, col)."""
        col = np.floor((xy[:, 0] - self.x0) / CELL).astype(int)
        row = np.floor((xy[:, 1] - self.y0) / CELL).astype(int)
        return np.stack([row, col], axis=1)

    def to_xy(self, rc):
        """(N, 2) (row, col), possibly fractional, to cell-centre map xy."""
        rc = np.asarray(rc, dtype=float)
        return np.stack([self.x0 + (rc[:, 1] + 0.5) * CELL,
                         self.y0 + (rc[:, 0] + 0.5) * CELL], axis=1)

    def inside(self, rc):
        return (rc[:, 0] >= 0) & (rc[:, 0] < self.shape[0]) & (rc[:, 1] >= 0) & \
            (rc[:, 1] < self.shape[1])


@dataclass
class Sheet:
    index: int
    mask: np.ndarray      # uint8, 1 = drivable surface of this sheet
    z: np.ndarray         # float32 surface height, filled everywhere (nearest known cell)

    def height(self, grid, xy):
        rc = grid.to_cell(xy)
        r = np.clip(rc[:, 0], 0, self.z.shape[0] - 1)
        c = np.clip(rc[:, 1], 0, self.z.shape[1] - 1)
        return self.z[r, c]


def make_grid(xyz, margin=5.0):
    lo = xyz[:, :2].min(axis=0) - margin
    hi = xyz[:, :2].max(axis=0) + margin
    shape = tuple((np.ceil((hi - lo) / CELL).astype(int))[::-1])  # rows = y, cols = x
    return Grid(float(lo[0]), float(lo[1]), shape)


def road_levels(grid, xyz, hits):
    """Height levels of road points per cell: (cell, z, hits, rank from the bottom)."""
    rc = grid.to_cell(xyz[:, :2])
    cell = rc[:, 0].astype(np.int64) * grid.shape[1] + rc[:, 1]
    z, w = xyz[:, 2], hits.astype(np.float64)
    order = np.lexsort((z, cell))
    cell, z, w = cell[order], z[order], w[order]
    new = np.r_[True, (np.diff(cell) != 0) | (np.diff(z) > LEVEL_GAP)]
    lev = np.cumsum(new) - 1
    n = lev[-1] + 1
    top = np.full(n, -np.inf)
    np.maximum.at(top, lev, z)
    band = z >= top[lev] - TOP_BAND
    level_z = np.bincount(lev[band], (w * z)[band], minlength=n) / \
        np.bincount(lev[band], w[band], minlength=n)
    level_hits = np.bincount(lev, w, minlength=n)
    level_cell = cell[new]
    first = np.r_[True, np.diff(level_cell) != 0]
    start = np.maximum.accumulate(np.where(first, np.arange(n), 0))
    rank = np.arange(n) - start
    return level_cell, level_z, level_hits, rank


def make_sheets(grid, xyz, hits, min_area_m2=200.0):
    """Sheets of the road points xyz (pcd_ground.road_cloud), hits = points behind each."""
    level_cell, level_z, level_hits, rank = road_levels(grid, xyz, hits)

    sheets = []
    for k in range(int(rank.max()) + 1):
        sel = rank == k
        cells, zs, hs = level_cell[sel], level_z[sel], level_hits[sel]
        road = np.zeros(grid.shape, np.float32)
        zr = np.full(grid.shape, np.nan, np.float32)
        r, c = np.divmod(cells, grid.shape[1])
        road[r, c] = hs
        zr[r, c] = zs
        mask = (road > 0).astype(np.uint8)
        kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kern)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kern)
        # heights everywhere: nearest observed cell of this sheet
        known = np.isfinite(zr)
        if not known.any():
            continue
        _, (ir, ic) = distance_transform_edt(~known, return_indices=True)
        zf = zr[ir, ic]
        # split the sheet where neighbouring heights jump (bridge edge over a street)
        cliff = np.zeros(grid.shape, bool)
        dzr = np.abs(np.diff(zf, axis=0)) > CLIFF
        dzc = np.abs(np.diff(zf, axis=1)) > CLIFF
        cliff[:-1] |= dzr
        cliff[1:] |= dzr
        cliff[:, :-1] |= dzc
        cliff[:, 1:] |= dzc
        mask[cliff] = 0
        mask = _drop_small(mask, min_area_m2)
        seen = mask > 0
        mask = _fill_holes(mask, 12.0)
        filled = (mask > 0) & ~seen
        if filled.any():
            # a filled hole was not seen on this level (pillars hid it, or only the deck
            # above it was): take the height of the surrounding road, not of the deck
            _, (ir, ic) = distance_transform_edt(~seen, return_indices=True)
            zf[filled] = zf[ir[filled], ic[filled]]
        if mask.sum() * CELL * CELL < min_area_m2:
            continue
        sheets.append(Sheet(k, mask, zf.astype(np.float32)))
    return sheets


def _drop_small(mask, min_area_m2):
    n, cc, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    keep = np.zeros(n, dtype=bool)
    keep[1:] = stats[1:, cv2.CC_STAT_AREA] * CELL * CELL >= min_area_m2
    return keep[cc].astype(np.uint8)


def _fill_holes(mask, max_area_m2, max_half_width=THIN_HOLE):
    """Fill enclosed holes: small ones (an object standing on the road) and thin
    ones of any length (a row of bridge pillars hiding the road behind them). Left open,
    the skeleton would split the road around them into false junctions."""
    holes = (1 - mask).astype(np.uint8)
    n, cc, stats, _ = cv2.connectedComponentsWithStats(holes, connectivity=4)
    half = cv2.distanceTransform(holes, cv2.DIST_L2, 5) * CELL
    widest = ndimage.maximum(half, cc, np.arange(n))
    fill = np.zeros(n, dtype=bool)
    fill[1:] = (stats[1:, cv2.CC_STAT_AREA] * CELL * CELL < max_area_m2) | \
        (widest[1:] < max_half_width)
    out = mask.copy()
    out[fill[cc]] = 1
    return out
