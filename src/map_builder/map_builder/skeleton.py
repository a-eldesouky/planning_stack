"""Road skeleton: centre lines of the drivable surface as a graph of junctions and segments."""
from dataclasses import dataclass, field

import cv2
import numpy as np

from .raster import CELL

N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


@dataclass
class Edge:
    pixels: np.ndarray            # (N, 2) row, col, ordered from node a to node b
    a: int
    b: int


@dataclass
class SkeletonGraph:
    node_rc: dict = field(default_factory=dict)      # node id -> (row, col)
    node_kind: dict = field(default_factory=dict)    # node id -> "end" | "branch"
    edges: list = field(default_factory=list)


def _degree(sk):
    p = np.pad(sk, 1)
    deg = np.zeros_like(sk, dtype=np.int32)
    for dr, dc in N8:
        deg += p[1 + dr:1 + dr + sk.shape[0], 1 + dc:1 + dc + sk.shape[1]]
    return deg * sk


def build_graph(sk):
    """Trace an 8-connected one-pixel skeleton (uint8 0/1) into nodes and edges.
    Adjacent branch pixels are merged into one node."""
    deg = _degree(sk)
    node_px = (sk > 0) & (deg != 2)
    n_lab, lab = cv2.connectedComponents(node_px.astype(np.uint8), connectivity=8)
    g = SkeletonGraph()
    for i in range(1, n_lab):
        rc = np.argwhere(lab == i)
        g.node_rc[i] = rc.mean(axis=0)
        g.node_kind[i] = "end" if len(rc) == 1 and deg[tuple(rc[0])] == 1 else "branch"

    rows, cols = sk.shape
    visited = np.zeros_like(sk, dtype=bool)

    def neighbours(r, c):
        for dr, dc in N8:
            rr, cc = r + dr, c + dc
            if 0 <= rr < rows and 0 <= cc < cols and sk[rr, cc]:
                yield rr, cc

    for i in range(1, n_lab):
        for r, c in np.argwhere(lab == i):
            for nr, nc in neighbours(r, c):
                j = lab[nr, nc]
                if j == i:
                    continue
                if j:  # two nodes touching: a one-step edge, added once
                    if i < j:
                        g.edges.append(Edge(np.array([(r, c), (nr, nc)]), i, int(j)))
                    continue
                if visited[nr, nc]:
                    continue
                path = [(r, c), (nr, nc)]
                visited[nr, nc] = True
                pr, pc, cr, cc = r, c, nr, nc
                end = 0
                while True:
                    cand = [p for p in neighbours(cr, cc) if p != (pr, pc)]
                    at_node = [p for p in cand if lab[p] and not (lab[p] == i and len(path) <= 2)]
                    if at_node:
                        path.append(at_node[0])
                        end = int(lab[at_node[0]])
                        break
                    free = [p for p in cand if not lab[p] and not visited[p]]
                    if not free:
                        break
                    pr, pc = cr, cc
                    cr, cc = free[0]
                    visited[cr, cc] = True
                    path.append((cr, cc))
                if end:
                    g.edges.append(Edge(np.array(path), i, end))
    _merge_pass_through(g)
    return g


def _merge_pass_through(g):
    """Thinning leaves staircase pixels with three neighbours along smooth curves. A node
    with exactly two edges is such a pixel, not a junction: join its two edges."""
    while True:
        incident = {}
        for k, e in enumerate(g.edges):
            if e.a == e.b:
                continue
            incident.setdefault(e.a, []).append(k)
            incident.setdefault(e.b, []).append(k)
        node = next((n for n, ks in incident.items() if len(ks) == 2), None)
        if node is None:
            break
        k1, k2 = incident[node]
        e1, e2 = g.edges[k1], g.edges[k2]
        p1 = e1.pixels if e1.b == node else e1.pixels[::-1]
        p2 = e2.pixels if e2.a == node else e2.pixels[::-1]
        a = e1.a if e1.b == node else e1.b
        b = e2.b if e2.a == node else e2.a
        g.edges = [e for k, e in enumerate(g.edges) if k not in (k1, k2)]
        g.edges.append(Edge(np.concatenate([p1, p2[1:]]), a, b))
        del g.node_rc[node], g.node_kind[node]
    for n in list(g.node_rc):
        count = sum((e.a == n) + (e.b == n) for e in g.edges)
        if count == 0:
            del g.node_rc[n], g.node_kind[n]
        else:
            g.node_kind[n] = "end" if count == 1 else "branch"


def skeletonize(mask, spur_m=8.0, rounds=6):
    """Thin the road mask and remove dead-end spurs left by ragged edges.

    A notch in the road edge gives the skeleton a branch running from the centre line out
    to the edge, so a spur is as long as the road is half wide: 4 m on a street, 20 m on a
    4+4 lane highway. A spur is pruned when it ends less than spur_m beyond the road's half
    width at the point where it branches off; a side road reaches further than that."""
    sk = (cv2.ximgproc.thinning(mask * 255) > 0).astype(np.uint8)
    half = cv2.distanceTransform(mask, cv2.DIST_L2, 5) * CELL
    for _ in range(rounds):
        g = build_graph(sk)
        removed = False
        for e in g.edges:
            spur = (g.node_kind[e.a] == "end") != (g.node_kind[e.b] == "end")
            root = e.pixels[-1] if g.node_kind[e.a] == "end" else e.pixels[0]
            if spur and len(e.pixels) * CELL < half[root[0], root[1]] + spur_m:
                inner = e.pixels[:-1] if g.node_kind[e.a] == "end" else e.pixels[1:]
                sk[inner[:, 0], inner[:, 1]] = 0
                removed = True
        if not removed:
            break
        sk = (cv2.ximgproc.thinning(sk * 255) > 0).astype(np.uint8)
    return sk
