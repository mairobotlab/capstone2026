"""An occupancy grid in the mission frame ('map'): log odds per cell from lidar rays, which cells any lidar has seen,
and the likelihood field that scan matching scores against (a Gaussian of the distance to the nearest occupied cell)."""
import math

import numpy as np
from scipy import ndimage

FREE, HIT, LO_MIN, LO_MAX, OCC = -0.4, 0.9, -2.0, 3.5, 0.5
VIEW = 0.25          # m between the places two returns in a cell were seen from, to count twice (ever_hit)
RING = 1.6           # m: a return this far may be the floor, where a scan field tilted down meets it: C1 flatness
                     # 0-1.5 deg and the module's own tilt on its wheels and skids, towards its tail up to 1.6 deg in
                     # MuJoCo (seed 118 traced: 6764 of 161225 returns under 3 m fell on open floor, from 2.03 m; a
                     # 3 m RING let them map hundreds of things that closed the tower): 0.105 m / tan 3.75 deg. It
                     # clears the way to it, it never counts toward a thing. ponytail: the worst case for every unit;
                     # each unit's cone and tilt measured at bring-up would let a flat one count further
NEAR = RING          # m: a return nearer than this is a thing at once (things): every return that counts


class Grid:
    def __init__(self, half=4.0, res=0.025):
        """A square grid centred on the map origin (the train's start): the largest arena is 6 x 6 m."""
        self.res = res
        self.n = int(round(2 * half / res))
        self.origin = np.array([-half, -half])
        self.lo = np.zeros((self.n, self.n), np.float32)          # [ix, iy]
        self.seen = np.zeros((self.n, self.n), bool)
        self.hits = np.zeros((self.n, self.n), np.uint16)         # returns in the cell from places VIEW apart
        self.first = np.full((self.n, self.n, 2), np.nan, np.float32)   # where the first of them was seen from
        self.near = np.zeros((self.n, self.n), bool)              # a return in the cell from nearer than NEAR
        self._fields = {}

    def index(self, xy):
        return np.floor((np.asarray(xy, float) - self.origin) / self.res).astype(int)

    def inside(self, ij):
        """Where integer cell indices (index) fall on the grid (as unsigned, a negative one is far past n)."""
        return (ij[..., 0].astype(np.uint64) < self.n) & (ij[..., 1].astype(np.uint64) < self.n)

    def empty(self):
        return not (self.lo > OCC).any()

    def update(self, origins, hits):
        """One scan: rays from origins (k, 2) to their returns hits (k, 2), map frame. The cells a ray crosses are
        free (once per scan), the cell it ends in is occupied."""
        o, h = np.asarray(origins, float), np.asarray(hits, float)
        v = h - o
        L = np.linalg.norm(v, axis=1)
        step = self.res / 2
        k = np.maximum(0, np.floor((L - self.res) / step).astype(int))       # stop a cell short of the return
        if k.sum():
            t = (np.arange(k.sum()) - np.repeat(np.cumsum(k) - k, k)) * step
            r = k > 0                    # each sampled ray's direction once (a return on its lidar, L 0, samples none)
            free = self._flat(np.repeat(o[r], k[r], 0) + np.repeat(v[r] / L[r, None], k[r], 0) * t[:, None])
            self.lo.flat[free] += FREE
            self.seen.flat[free] = True
        occ, at = self._flat(h, return_index=True)
        self.lo.flat[occ] += HIT - FREE * np.isin(occ, free if k.sum() else [])     # a return cell is never free this scan
        self.seen.flat[occ] = True
        # a return counts again only seen from somewhere else (a thin leg is grazed from elsewhere: ever_hit), and never
        # from RING on: the ring where a scan field tilted down meets the floor moves with the lidar, but two rings seen
        # from places apart cross, and their crossings counted twice (seed 118 in 2D: 3835 cells, a box's way closed)
        first = self.first.reshape(-1, 2)
        counts = L[at] < RING
        new = counts & (self.hits.flat[occ] == 0)
        first[occ[new]] = o[at[new]]
        apart = counts & (self.hits.flat[occ] > 0) & (np.linalg.norm(first[occ] - o[at], axis=1) >= VIEW)
        self.hits.flat[occ[new | apart]] = np.minimum(self.hits.flat[occ[new | apart]] + 1, 60000)
        if (L < NEAR).any():
            self.near.flat[self._flat(h[L < NEAR])] = True
        np.clip(self.lo, LO_MIN, LO_MAX, out=self.lo)
        self._fields.clear()

    def disc(self, xy, r):
        """Cells whose centre is within r of xy."""
        return self._d2(xy) <= r * r

    def _d2(self, xy):
        cx, cy = (self.origin[k] + (np.arange(self.n) + 0.5) * self.res for k in (0, 1))
        return (cx[:, None] - xy[0]) ** 2 + (cy[None, :] - xy[1]) ** 2

    def blob(self, xy, r, reach=0.20):
        """The mapped thing at xy: the cells within r of it, and every cell with returns (occupied or ever hit) joined
        to them, as long as that blob lies within `reach` of xy (a standing box's returns spread with the lidar's noise
        and the pose's error; a blob reaching further is something else, a wall the box stands by)."""
        near = self.disc(xy, r)
        mapped = self.things()
        lab, _ = ndimage.label(mapped, structure=np.ones((3, 3), bool))
        far = self._d2(xy) > reach * reach
        out = near.copy()
        for i in np.unique(lab[near & mapped]):
            if i and not (far & (lab == i)).any():
                out |= lab == i
        return out

    def reach(self, xy, r=0.05, cap=0.5):
        """How far (m, up to cap) the mapped thing at xy reaches from it: every cell with returns joined to those
        within r of xy (0: nothing mapped there). A box or a leg reaches a few cm, a wall or a table top metres."""
        near = self.disc(xy, r)
        mapped = self.things()
        if not (near & mapped).any():
            return 0.0
        lab, _ = ndimage.label(mapped, structure=np.ones((3, 3), bool))
        ids = np.unique(lab[near & mapped])
        d2 = self._d2(xy)[np.isin(lab, ids[ids > 0])]
        return float(min(cap, math.sqrt(d2.max())))

    def erase(self, xy, r):
        """Forget what was mapped at xy (a box that was loaded is no longer there): its blob; still counts as seen."""
        b = self.blob(xy, r)
        self.lo[b] = np.minimum(self.lo[b], 0.0)
        self.hits[b] = 0
        self.first[b] = np.nan
        self.near[b] = False
        self._fields.clear()

    def _flat(self, xy, return_index=False):
        ij = self.index(xy)
        inside = self.inside(ij)
        flat = (ij[:, 0] * self.n + ij[:, 1])[inside]
        if not return_index:             # np.unique's sorted cells, by a mask: no sort of a scan's 1e5 ray samples
            m = np.zeros(self.n * self.n, bool)
            m[flat] = True
            return np.flatnonzero(m)
        flat, at = np.unique(flat, return_index=True)
        return flat, np.flatnonzero(inside)[at]

    def occupied(self):
        return self.lo > OCC

    def things(self):
        """What is known to stand there, for planning: occupied cells seen from near (NEAR), and every cell ever hit
        from two places VIEW apart (ever_hit). A far return (RING on) is never one: where a scan field tilted down
        meets the floor moves with the lidar (hit again and again by a unit turning on the spot, it read occupied,
        and closed a box's way in); a real thing far off is seen again nearer within a leg or two, before the train
        gets there."""
        return (self.occupied() & (self.near | (self.hits >= 2))) | self.ever_hit()

    def ever_hit(self, scans=2):
        """Cells with a return seen from `scans` places VIEW apart, whatever the free rays since: a 24 mm chair leg's
        cell is grazed by rays from elsewhere until its log odds say free (a planner that trusted that drove into one).
        Returns from RING on are not counted (the floor ring of a scan field tilted down)."""
        return self.hits >= scans

    def field(self, sigma):
        """exp(-d^2 / 2 sigma^2), d the distance (m) from each cell centre to the nearest occupied cell."""
        if sigma not in self._fields:
            if 'd' not in self._fields:          # one distance map for every sigma (a map change clears them all)
                occ = self.occupied()
                self._fields['d'] = ndimage.distance_transform_edt(~occ) * self.res if occ.any() else \
                    np.full(occ.shape, np.inf)
            self._fields[sigma] = np.exp(-0.5 * (self._fields['d'] / sigma) ** 2)
        return self._fields[sigma]
