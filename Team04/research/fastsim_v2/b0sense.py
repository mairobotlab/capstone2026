"""The fast simulator's sensing as B0's stack senses (11-01, gate E1: the plain simulator names boxes when B0 does not --
time to name everything fast / 2D mean 1.22, rank correlation over 34 worlds 0.31, the first box 11x later; root causes
from the code: diag/explore_fidelity.py, research log 8.38). An Env subclass, sim.Env untouched (the comparison
methods' reference stays as it is); turned on with FASTSIM_SENSE=b0 (head_train.make_env) or by building this Env.

  - every stand looks: each run (<= max_run_m) and turn of a travel ends in a stand, and B0 perceives there (lidar and
    camera, mission.perceive); the plain simulator looks only at the end of an option. Also at the start (B0's first
    perceive).
  - the camera's footprint is occluded: rays over the field of view, each stopped at the first occupied cell (B0's
    covered(): 49 rays to 1.0 m, stopped at the first mapped thing).
  - the lidar registers only at stands, a thing after two stands that saw it (B0's tracks: two scans), and a standing
    tier-1 box only where some member's scan plane passes under its top: the plane is 0.1048 m up and a tier-1 box
    0.110 m tall, and each module's lidar is tilted by its own angle in [-1.5, 1.5] deg (sim2d: lidar_cone_deg); tilted
    up by a, the plane clears the box beyond 0.0052 / tan(a) m (0.2 m at 1.5 deg). Nothing a lidar registers interrupts
    the travel (B0 goes on to its goal and names things on the way).
The rest (motion, look phases, durations) is the plain simulator's; systems/mascot_b0sense.json disables the periodic
lidar and gives WAIT B0's decision cost."""
import json
import math

import numpy as np

import sim

PLANE_M, TIER1_M, TILT_DEG = 0.1048, 0.110, 1.5
B0SPEC = json.loads((sim.HERE / 'systems/mascot_b0sense.json').read_text())


class Env(sim.Env):
    def __init__(self, system, layout, seed=0, **kw):
        super().__init__(system, layout, seed=seed, **kw)
        g = np.random.default_rng([int(seed), 4242])      # (its own stream: the plain simulator's draws unchanged)
        self.tilt = {m: math.radians(float(g.uniform(-TILT_DEG, TILT_DEG))) for m in sorted(layout['robots'])}
        self.hits = {};self.stand_seen = {}
        self.tick_hook = self._stands
        for u in list(self.units.values()):
            self._stand(u, (u.x, u.y, u.th))

    # ---- the camera's footprint, occluded
    def view(self, x, y, th):
        """25 rays over the field of view in half-cell steps, each to the first occupied cell beyond the first cell (not
        marked). Vectorised; cos/sin by math as the loop it replaced (view_loop), so the cells are the same bit for bit."""
        sen = self.sys.s['sensing'];R = sen['camera_range_m'];half = math.radians(sen['camera_fov_deg']) / 2
        g = self.grid;i0, j0 = g.cell_of(x - R, y - R);i1, j1 = g.cell_of(x + R, y + R)
        m = np.zeros((i1 - i0 + 1, j1 - j0 + 1), bool)
        A = np.linspace(th - half, th + half, 25);D = np.arange(0., R + 1e-9, g.cell / 2)
        cs = np.array([[math.cos(a), math.sin(a)] for a in A])
        I = np.clip(((x + D[None] * cs[:, :1] + g.sx / 2) / g.cell).astype(int), 0, g.nx - 1)
        J = np.clip(((y + D[None] * cs[:, 1:] + g.sy / 2) / g.cell).astype(int), 0, g.ny - 1)
        blocked = g.occ[I, J] & (D > g.cell)[None]
        keep = np.arange(len(D))[None] < np.where(blocked.any(1), blocked.argmax(1), len(D))[:, None]
        m[I[keep] - i0, J[keep] - j0] = True
        return (slice(i0, i1 + 1), slice(j0, j1 + 1)), m

    def view_loop(self, x, y, th):
        """The loop view replaced (kept for its check: _check_view)."""
        sen = self.sys.s['sensing'];R = sen['camera_range_m'];half = math.radians(sen['camera_fov_deg']) / 2
        g = self.grid;i0, j0 = g.cell_of(x - R, y - R);i1, j1 = g.cell_of(x + R, y + R)
        m = np.zeros((i1 - i0 + 1, j1 - j0 + 1), bool);occ = g.occ;nx, ny = occ.shape
        for a in np.linspace(th - half, th + half, 25):
            c, s = math.cos(a), math.sin(a)
            for d in np.arange(0., R + 1e-9, g.cell / 2):
                i, j = g.cell_of(x + d * c, y + d * s)
                if not (0 <= i < nx and 0 <= j < ny) or (d > g.cell and occ[i, j]):
                    break
                if i0 <= i <= i1 and j0 <= j <= j1:
                    m[i - i0, j - j0] = True
        return (slice(i0, i1 + 1), slice(j0, j1 + 1)), m

    # ---- every stand perceives
    def _stands(self, env):
        for u in list(self.units.values()):
            k = self.stand_seen.get(u.uid)
            if k is None or k[0] is not u.motion:
                k = self.stand_seen[u.uid] = [u.motion, 0]
            while k[1] < len(u.motion) and u.motion[k[1]][1] <= self.t:
                self._stand(u, u.motion[k[1]][3]);k[1] += 1

    def _stand(self, u, pose):
        x, y, th = pose;keep = (u.x, u.y, u.th)
        u.x, u.y = x, y
        self._look(u, (x + math.cos(th), y + math.sin(th)))
        u.x, u.y, u.th = keep
        self._stand_lidar(u, x, y);self.scan_occ(u, x, y)

    def _sees_low(self, u, d):
        """A standing tier-1 box at d m: some member's scan plane passes under its top."""
        for m in u.members:
            a = self.tilt.get(m, 0.)
            if a <= 0. or d * math.tan(a) < TIER1_M - PLANE_M:
                return True
        return False

    def _hit(self, u, key):
        n = self.hits[(u.uid, key)] = self.hits.get((u.uid, key), 0) + 1
        return n >= 2

    def _stand_lidar(self, u, x, y):
        R = self.sys.s['sensing'].get('lidar_range_m', 0.)
        for o, ob in enumerate(self.objects):
            if ob['state'] != 'floor' or o in u.know.objs:
                continue
            d = math.dist((x, y), ob['xy'])
            if d > R or not self.grid.visible((x, y), ob['xy']):
                continue
            b = self.L['boxes'][o]
            if b.get('upright', True) and ob['cls'] == 1 and not self._sees_low(u, d):
                continue
            if self._hit(u, o):
                u.know.objs[o] = dict(xy=ob['xy'], t=self.t, cls=None, err=.03, state='floor', tries=0)
        for k, p in enumerate(self.suspects):
            key = 's%d' % k
            if key not in u.know.objs and math.dist((x, y), p) <= R and self.grid.visible((x, y), p) and self._hit(u, key):
                u.know.objs[key] = dict(xy=p, t=self.t, cls=None, err=.03, state='floor', tries=0)
        if u.know.goal is None and u.know.goal_unknown is None and math.dist((x, y), self.goal_xy) <= R \
                and self.grid.visible((x, y), self.goal_xy) and self._hit(u, 'goal'):
            u.know.goal_unknown = dict(xy=self.goal_xy, t=self.t, err=.03, tries=0)


def b0sweep(env, uid, cands, need=.25):
    """B0's sweep as an explorer plug-in (planned.Planned(explorer=b0sweep)): mission.sweep_step takes the cheapest
    view of enough unlooked floor (need m2 in the wedge), in the unit's own part first (its cells nearer it than any
    other exploring unit of its set: mine()); here, among the offered blocks: those in the unit's own part whose
    neighbourhood (1.5 m) still holds `need` m2 unlooked, the nearest by path; else the nearest offered."""
    import explore_head
    u = env.units[uid];fam = uid.split(':')[0]
    peers = [(v.x, v.y) for v in env.units.values() if v.uid != uid and v.uid.split(':')[0] == fam]
    mine = [c for c in cands if all(math.dist(c['target'], (u.x, u.y)) <= math.dist(c['target'], p) for p in peers)] or list(cands)
    cell2 = env.grid.cell ** 2
    enough = [c for c in mine if explore_head.region(env, uid, c)[0] * math.pi * explore_head.REGION_M ** 2 >= need - 1e-9
              and c['cells'] * cell2 > 0.]
    return min(enough or mine, key=lambda c: c['dist'])


def _check_view(n=4000):
    """view == view_loop at random poses (inside and outside the arena, near walls) on a few layouts of each size."""
    import random
    from sim import System, load_layouts
    rnd = random.Random(0);k = 0
    for f in ('layouts/dev_w1set_6to9.json', 'layouts/dev_w2set_9to12.json', 'layouts/dev_b15r15_7.5to9.json'):
        for lay in load_layouts(sim.HERE / f)[:3]:
            env = Env(System(B0SPEC), lay, seed=1)
            g = env.grid
            for _ in range(n // 9):
                x, y = rnd.uniform(-g.sx / 2 - .3, g.sx / 2 + .3), rnd.uniform(-g.sy / 2 - .3, g.sy / 2 + .3);th = rnd.uniform(-4, 4)
                (a, b), m = env.view(x, y, th);(c, d), m2 = env.view_loop(x, y, th)
                assert (a, b) == (c, d) and (m == m2).all(), (f, x, y, th);k += 1
    print(f'b0sense view check: {k} poses identical')


if __name__ == '__main__':
    _check_view()
