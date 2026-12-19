"""Occupancy grid, footprint inflation, shortest paths and line of sight for the fast simulator.

Static geometry comes from a layout (sim2d.World2D segments and circles: walls, furniture). Ground units plan on
the grid inflated by their footprint radius; air units ignore floor obstacles (arena bounds only).
"""
import math
from functools import lru_cache

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

CELL = 0.1


class Grid:
    def __init__(self, arena, segments, circles, cell=CELL):
        self.sx, self.sy = arena
        self.cell = cell
        self.nx, self.ny = int(math.ceil(self.sx / cell)), int(math.ceil(self.sy / cell))
        xs = (np.arange(self.nx) + .5) * cell - self.sx / 2
        ys = (np.arange(self.ny) + .5) * cell - self.sy / 2
        self.X, self.Y = np.meshgrid(xs, ys, indexing='ij')
        occ = np.zeros((self.nx, self.ny), bool)
        for x1, y1, x2, y2 in segments:          # cells within half a cell of a segment
            occ |= _seg_dist(self.X, self.Y, x1, y1, x2, y2) <= cell * .75
        for x, y, r in circles:
            occ |= np.hypot(self.X - x, self.Y - y) <= r + cell * .5
        occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True      # the walls
        self.static = self.occ = occ
        self._graphs = {}

    def mask(self, segments):
        """Cells within half a cell of these segments (x1, y1, x2, y2)."""
        m = np.zeros((self.nx, self.ny), bool)
        for x1, y1, x2, y2 in segments:
            m |= _seg_dist(self.X, self.Y, x1, y1, x2, y2) <= self.cell * .75
        return m

    def set_dynamic(self, mask):
        """Obstacles that come and go (boxes on the floor): occupancy = static | mask; path graphs rebuilt."""
        self.occ = self.static | mask
        self._graphs = {}

    def cell_of(self, x, y):
        i = int((x + self.sx / 2) / self.cell);j = int((y + self.sy / 2) / self.cell)      # (plain ints: hot path)
        return min(max(i, 0), self.nx - 1), min(max(j, 0), self.ny - 1)

    def xy(self, i, j):
        return float(self.X[i, j]), float(self.Y[i, j])

    def free(self, radius):
        """Free cells for a footprint of this radius (ground)."""
        k = int(math.ceil(radius / self.cell))
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        disk = (xx * xx + yy * yy) * self.cell ** 2 <= radius ** 2
        return ~binary_dilation(self.occ, structure=disk)

    def graph(self, radius):
        key = round(radius, 3)
        if key not in self._graphs:
            free = self.free(radius) if radius > 0 else ~self.occ
            idx = -np.ones((self.nx, self.ny), int)
            idx[free] = np.arange(free.sum())
            rows, cols, w = [], [], []
            for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
                a = free[max(0, -di):self.nx - max(0, di), max(0, -dj):self.ny - max(0, dj)]
                b = free[max(0, di):, max(0, dj):][:a.shape[0], :a.shape[1]] if dj >= 0 else free[max(0, di):, :self.ny + dj][:a.shape[0], :a.shape[1]]
                ia = idx[max(0, -di):self.nx - max(0, di), max(0, -dj):self.ny - max(0, dj)]
                ib = (idx[max(0, di):, max(0, dj):] if dj >= 0 else idx[max(0, di):, :self.ny + dj])[:a.shape[0], :a.shape[1]]
                m = a & b
                rows.append(ia[m]); cols.append(ib[m]); w.append(np.full(m.sum(), math.hypot(di, dj) * self.cell))
            r, c, ww = np.concatenate(rows), np.concatenate(cols), np.concatenate(w)
            n = int(free.sum())
            G = csr_matrix((np.concatenate([ww, ww]), (np.concatenate([r, c]), np.concatenate([c, r]))), shape=(n, n))
            cells = np.argwhere(free)
            self._graphs[key] = dict(free=free, idx=idx, G=G, cells=cells, cache={},
                                     xy=np.stack([self.X[cells[:, 0], cells[:, 1]], self.Y[cells[:, 0], cells[:, 1]]], 1))
        return self._graphs[key]

    def nearest_free(self, g, x, y):
        i, j = self.cell_of(x, y)
        if g['idx'][i, j] >= 0:
            return i, j
        c = g['cells'];d = (c[:, 0] - i) ** 2 + (c[:, 1] - j) ** 2
        k = int(np.argmin(d));return int(c[k, 0]), int(c[k, 1])

    def field(self, radius, x, y):
        """Distances (m) and predecessors from (x, y) over the radius' free cells (cached per source cell)."""
        g = self.graph(radius)
        i, j = self.nearest_free(g, x, y)
        src = int(g['idx'][i, j])
        if src not in g['cache']:
            if len(g['cache']) > 256:
                g['cache'].clear()
            d, pred = dijkstra(g['G'], directed=False, indices=src, return_predecessors=True)
            g['cache'][src] = (d, pred)
        return g, src

    def reach(self, radius, a, b, within):
        """Path distance from a to the nearest-by-path free cell within `within` m of b (inf if none is reachable):
        the target itself may be occupied (a box) or have only an unreachable pocket next to it."""
        g, src = self.field(radius, *a)
        near = np.hypot(g['xy'][:, 0] - b[0], g['xy'][:, 1] - b[1]) <= within
        return float(g['cache'][src][0][near].min()) if near.any() else math.inf

    def distance(self, radius, a, b):
        g, src = self.field(radius, *a)
        i, j = self.nearest_free(g, *b)
        return float(g['cache'][src][0][g['idx'][i, j]])

    def path(self, radius, a, b):
        """Waypoints (world xy) from a to b along the radius' free cells, simplified to line-of-sight legs; None if unreachable."""
        g, src = self.field(radius, *a)
        i, j = self.nearest_free(g, *b)
        dst = int(g['idx'][i, j])
        d, pred = g['cache'][src]
        if not np.isfinite(d[dst]):                  # the cell nearest b is cut off: the reachable cell nearest b
            fin = np.flatnonzero(np.isfinite(d))
            if not len(fin):
                return None
            dst = int(fin[np.argmin(np.hypot(g['xy'][fin, 0] - b[0], g['xy'][fin, 1] - b[1]))])
        seq = [dst]
        while seq[-1] != src:
            seq.append(int(pred[seq[-1]]))
        cells = g['cells'][seq[::-1]]
        pts = [self.xy(*c) for c in cells]
        pts[0] = tuple(a[:2]); pts[-1] = tuple(b[:2]) if g['free'][self.cell_of(*b)] and seq[0] == int(g['idx'][i, j]) else pts[-1]
        return _simplify(pts, lambda p, q: self.clear_line(g['free'], p, q))

    def clear_line(self, free, p, q):
        n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / (self.cell * .5)) + 1)
        for t in np.linspace(0., 1., n):
            i, j = self.cell_of(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
            if not free[i, j]:
                return False
        return True

    def visible(self, p, q, skip_end=.15):
        """Line of sight between two points over static obstacles (sensing). The last skip_end m are not tested:
        the target may be an obstacle cell itself (a table leg) or stand next to one."""
        d = math.dist(p, q)
        if d <= skip_end:
            return True
        f = (d - skip_end) / d
        return self.clear_line(~self.occ, p, (p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f))


def _seg_dist(X, Y, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = np.clip(((X - x1) * dx + (Y - y1) * dy) / L2, 0., 1.) if L2 > 0 else 0.
    return np.hypot(X - (x1 + t * dx), Y - (y1 + t * dy))


def _simplify(pts, clear):
    out, k = [pts[0]], 0
    while k < len(pts) - 1:
        j = len(pts) - 1
        while j > k + 1 and not clear(pts[k], pts[j]):
            j -= 1
        out.append(pts[j]); k = j
    return out


if __name__ == '__main__':
    # Self-check: a wall across the middle with a gap; the path must go through the gap and be longer than straight.
    g = Grid((4., 3.), [(0., -1.5, 0., .6)], [])
    p = g.path(.15, (-1., -1.), (1., -1.))
    L = sum(math.dist(a, b) for a, b in zip(p, p[1:]))
    assert p is not None and L > 2.0 and max(y for _, y in p) > .6, (p, L)
    assert g.distance(.15, (-1., -1.), (1., -1.)) >= L - .2
    assert g.visible((-1., 1.), (1., 1.)) and not g.visible((-1., -1.), (1., -1.))
    assert g.visible((-1., -1.), (0., -1.)) and not g.visible((-1., -1.), (.4, -1.))   # the wall cell itself is seen, beyond it not
    # a dynamic obstacle (a box) on the straight line forces a detour; removing it restores the straight path
    g2 = Grid((4., 3.), [], []);d0 = g2.distance(.15, (-1., 0.), (1., 0.))
    g2.set_dynamic(g2.mask([(0., -.02, 0., .02)]));d1 = g2.distance(.15, (-1., 0.), (1., 0.))
    g2.set_dynamic(g2.mask([]));assert d1 > d0 + .05 and abs(g2.distance(.15, (-1., 0.), (1., 0.)) - d0) < 1e-9, (d0, d1)
    # a target in a pocket cut off by walls: reach() finds the free cells near it that can be reached, path() ends there
    g3 = Grid((4., 3.), [(.6, -1.5, .6, 1.5)], []);d3 = g3.reach(.15, (-1., 0.), (1.2, 0.), 1.)
    p3 = g3.path(.15, (-1., 0.), (1.2, 0.))
    assert math.isinf(g3.distance(.15, (-1., 0.), (1.2, 0.))) and math.isfinite(d3) and p3 is not None and p3[-1][0] < .6, (d3, p3)
    print('grid ok: path legs', len(p) - 1, 'length %.2f m' % L)
