"""The s-bot (Swarm-bots project) as an environment model of the fast simulator, at decision level.

sim.py is imported unchanged (it is frozen with the MASCOT final test); this subclass overrides only what an s-bot does
differently from a MASCOT module. Every physical value is in systems/sbot.json with its source.

  sensing     an omnidirectional camera that sees while the robot moves (no stop to look, no forward cone): every tick
              each unit looks all around, behind no wall or furniture; a thing is seen as far as its colour allows
              (class_range_m), and floor counts as looked at to the shortest of these (camera_range_m). Short-range infrared
              (lidar_range_m 0.15 m) is the only obstacle sensor: the unit's own map grows where it passes.
  grasping    a robot grips an object from any side: approaches() offers the headings whose straight run-in from
              standoff_m is free (sim.Env offers ACQUIRE only for MASCOT's drive-over loading). A decision judges this
              on what the deciding unit knows; the skill itself on the true world.
  transport   a group pulls ONE object at a time (capacity 'slot' 1) and drives slower while pulling: the travel time of
              a unit with an object is divided by transport.frac[class][robots] (sim.Env's speed ignores the load).
  robots      v2 P7 (11-23, V2_LOG_KO.md 10): three identical robots per set, named M{k}:R1, R2, R3 in chain order (the
              layout's M{k}:H, C, A; Env(perm=...) numbers them otherwise, for the symmetry test); a unit type is 'R' times
              its size (System.utype). Nothing of the model reads a robot's number: a set started split is cut by sizes
              in chain order, its meeting point is where its chain's front started, a set-mate's unit as last heard is
              the robots last met together (believed_set), units decide in the order they came about (decision_units).
  splitting   a chain of three splits at its end (the end robot opens its gripper), a pair into two: sim.Env cuts the
              member list, kept in chain order, by position.
  exploring   the stop before a block is short enough to see the whole block with the shorter camera range.
  new units   a unit made by a coupling or an opening stands where sim.Env puts it (a coupled chain at the leader's
              pose, untested for the chain's larger planning disk). Where the path planner would start it in a pocket
              cut off from the arena, it first moves to the nearest open place (the real chain is a line 12 cm wide;
              the disk is the planner's bound for turning): _settle.

What stays as in sim.Env (and is therefore NOT an s-bot fact): each unit knows where it is, keeps a map of what it has
looked at, and exchanges knowledge by radio within a range. The s-bot of the literature had no map, no localisation and
used no radio between robots; this mission layer is the problem's premise, added here as it would have to be on any robot.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.sparse.csgraph import connected_components

HERE = Path(__file__).resolve().parent
FAST = HERE.parent / 'fastsim_v2'
if str(FAST) not in sys.path:
    sys.path.insert(0, str(FAST))
import grid  # noqa: E402
import sim  # noqa: E402

SPEC = json.loads((HERE / 'systems/sbot.json').read_text())
RAYS = 72            # camera rays (every 5 deg: 0.06 m apart at 0.7 m, under one 0.1 m cell)
HORIZON = 4800.      # v2 P8 (11-23, V2_LOG_KO.md 15): s-bot's time limit by design 7.3 -- the smallest multiple of 600 s by
#                      which the base policy (planned.hold from the docked start) ends >= 99 % of the dev missions in every
#                      condition (checks/time_limit.py --sbot: largest 99th percentile 4518 s, 2 sets radio 1 m; 0 failures)


class System(sim.System):
    """v2 P7: identical robots -- a unit's type is its size, 'R' times the robots connected (sim.System: the members'
    letters)."""
    def utype(self, members):
        return 'R' * len(members)


def name_robots(layout, perm=None):
    """v2 P7: the layout with each set's robots named M{k}:R1, R2, R3 in chain order (its 'units' lists, front first: the
    layout's H, C, A). perm (a tuple, or a dict set -> tuple): the robot at chain place i is named R{perm[i] + 1} instead
    (the same places, other numbers: the symmetry test). 'units' keeps the chain order."""
    units, robots = [], {}
    for train in layout['units']:
        fam = train[0].split(':')[0];p = perm.get(fam) if isinstance(perm, dict) else perm
        names = [f'{fam}:R{(i if p is None else p[i]) + 1}' for i in range(len(train))]
        units.append(names);robots.update({n: layout['robots'][m] for n, m in zip(names, train)})
    return dict(layout, units=units, robots=robots)


class _VCache(dict):
    """Footprints by position: not copied with the env (branch rollouts start empty, as sim's _KCache)."""
    def __deepcopy__(self, memo):
        return _VCache()


class Env(sim.Env):
    def __init__(self, system, layout, seed=0, perm=None, **kw):
        # v2 P7 (11-23, V2_LOG_KO.md 10): robots R1-R3 in chain order (perm: other numbers), unit types by size
        system = system if isinstance(system, System) else System(system.s if isinstance(system, sim.System) else system)
        layout = name_robots(layout, perm)
        self._front = {t[0].split(':')[0]: tuple(layout['robots'][t[0]][:2]) for t in layout['units']}
        super().__init__(system, layout, seed=seed, **kw)
        for w in self.units.values():             # (v2 P7: a set started split -- each unit knows where its set-mates'
            fam = w.uid.split(':')[0]             #  units stand, every robot of a unit at the unit's place, as a contact
            for v in self.units.values():         #  records them: believed_set reads robots met together from that)
                if v.uid.split(':')[0] == fam:
                    for m in v.members:
                        w.know.last[m] = (v.x, v.y, 0.)
        self.suspects = []                        # (the layouts' lidar look-alikes: a colour camera does not mistake them)
        self.tick_hook = self._sense_all
        self._sense_all(self)                     # the first look, before the first decision

    # ---- v2 P7: identical robots, nothing by number
    def _start_groups(self, train, st):
        """A set started split: the composition's unit types (systems/sbot.json 'compositions', e.g. '2+1' -> RR, R) cut
        the chain in order -- 2+1 is the front pair and the end robot, as a split of the three leaves them."""
        out, i = [], 0
        for ty in self.sys.s['compositions'][st]:
            out.append(train[i:i + len(ty)]);i += len(ty)
        return out

    def rally_point(self, uid):
        """Where the set's chain front started (sim.Env: its H's start, the same place)."""
        return self._front[uid.split(':')[0]]

    def believed_set(self, uid):
        """sim.Env.believed_set for identical robots: a set-mate's unit as last heard is the robots last met together --
        the same last record, place and time, and the same composition record (a contact records every robot of a unit
        so; an opening or a start the place and time) -- at most as many as that record's type has robots when it is as
        recent as the place (two robots of one set can stand at one spot: no collisions are modelled; their records then
        say 'R' each); its type is their number (sim.Env: the letters of the type they were in; a robot heard of later is
        taken out either way). Most recent first; equal times in the order the robots are known (chain order), never by
        number."""
        u = self.units[uid];k = u.know;fam = uid.split(':')[0]
        out = [dict(ut=u.ut, x=u.x, y=u.y, cargo=len(u.cargo), members=list(u.members), me=True)];done = set(u.members)
        ms = sorted((m for m in k.last if m.split(':')[0] == fam and m not in done), key=lambda m: -k.last[m][2])
        def rec(x):              # (the composition record only when from the same contact as the place: an opening
            ty = k.types.get(x)  #  records the place alone, and a robot's type record may be older)
            return k.last[x], (ty if ty is not None and ty[1] == k.last[x][2] else None)
        for m in ms:
            if m in done:
                continue
            key = rec(m)
            mem = [x for x in ms if x not in done and rec(x) == key]
            if key[1] is not None:
                mem = mem[:len(key[1][0])]
            done |= set(mem);x, y, t = k.last[m];pl = k.plan.get(m)
            if pl is not None and pl[3] >= t:
                x, y = pl[0], pl[1]
            out.append(dict(ut=self.sys.utype(mem), x=x, y=y, cargo=k.cargo.get(m, (0, 0.))[0], members=mem, me=False))
        return out

    def decision_units(self):
        """sim.Env.decision_units, answers to coupling requests first, then in the order the units came about (sim.Env:
        by uid, i.e. by robot number; the units' order is the chain order of their making, the same under renumbering)."""
        out = super().decision_units();at = {v: i for i, v in enumerate(self.units)}
        return sorted(out, key=lambda x: (x not in self.requests, at[x]))

    def _look(self, u, dir_to):
        """sim.Env._look; a named record (and the goal) also keeps 't0', when it was first named: what a unit can tell
        a set-mate that the set-mate may not know yet (the relay rule). sim.Env._look renews a record at every sighting,
        and this camera sees at every tick. The goal's record keeps its time: what news is, is its first sighting."""
        k = u.know;t0 = {o: r.get('t0', r['t']) for o, r in k.objs.items() if r['cls'] is not None}
        g0 = k.goal.get('t0', k.goal['t']) if k.goal else None;gt = k.goal['t'] if k.goal else None
        found = super()._look(u, dir_to)
        if gt is not None and k.goal is not None:   # (the goal's time stays when it is seen again: sim.Env's merge counts a
            k.goal['t'] = gt                        #  newer goal record as news and cancels a contact partner's exploring;
        #                                             with this camera every unit within 4 m renewed it every second: review 11-19)
        for o, r in k.objs.items():
            if r['cls'] is not None and 't0' not in r:
                r['t0'] = t0.get(o, r['t'])
        if k.goal is not None and 't0' not in k.goal:
            k.goal['t0'] = k.goal['t'] if g0 is None else g0
        return found

    # ---- sensing: all around, while moving
    def view(self, x, y, th):
        """The camera's footprint from (x, y): rays all around in half-cell steps, each to the first wall or furniture
        cell (obstacles block the view, robots do not: Nouyan et al. 2008 p. 5). Kept per position: the walls and the
        furniture never change, and a robot standing still looks from the same place every second."""
        vc = self.__dict__.setdefault('_vc', _VCache())
        if (x, y) in vc:
            return vc[(x, y)]
        if len(vc) > 4096:
            vc.clear()
        vc[(x, y)] = out = self._view(x, y)
        return out

    def _view(self, x, y):
        R = self.sys.s['sensing']['camera_range_m'];g = self.grid
        i0, j0 = g.cell_of(x - R, y - R);i1, j1 = g.cell_of(x + R, y + R)
        m = np.zeros((i1 - i0 + 1, j1 - j0 + 1), bool)
        A = np.linspace(0., 2 * math.pi, RAYS, endpoint=False);D = np.append(np.arange(0., R, g.cell / 4), R)
        I = np.clip(((x + D[None] * np.cos(A)[:, None] + g.sx / 2) / g.cell).astype(int), 0, g.nx - 1)
        J = np.clip(((y + D[None] * np.sin(A)[:, None] + g.sy / 2) / g.cell).astype(int), 0, g.ny - 1)
        blocked = g.static[I, J] & (D > g.cell)[None]
        keep = np.arange(len(D))[None] < np.where(blocked.any(1), blocked.argmax(1), len(D))[:, None]
        m[np.clip(I[keep] - i0, 0, m.shape[0] - 1), np.clip(J[keep] - j0, 0, m.shape[1] - 1)] = True
        m &= np.hypot(g.X[i0:i1 + 1, j0:j1 + 1] - x, g.Y[i0:i1 + 1, j0:j1 + 1] - y) <= R    # (a looked cell's centre is
        return (slice(i0, i1 + 1), slice(j0, j1 + 1)), m                                     #  within R: all of it within R + 0.071)

    def _sees(self, x, y, th, p, shade, R, half, key=('see',)):
        """In range all around and behind no wall or furniture (other robots and objects do not block: the camera's mirror
        is above them). The last 0.15 m are not tested, as grid.visible (the thing's own place); 0.25 m for the goal,
        whose 20 cm footprint is part of the static map."""
        d = math.dist((x, y), p);cr = self.sys.s['sensing'].get('class_range_m')
        if cr and len(key) > 2:                   # (the colour of the thing sets how far it is seen: key = ('see', unit, object))
            R = cr['goal'] if key[2] == 'goal' else cr[str(self.objects[key[2]]['cls'])]
        if d > R:
            return False
        if self._rand(*key) >= self.sys.s['sensing']['p_detect']:
            return False
        skip = .25 if len(key) > 2 and key[2] == 'goal' else .15
        if d <= skip:
            return True
        f = (d - skip) / d;g = self.grid
        return g.clear_line(~g.static, (x, y), (x + (p[0] - x) * f, y + (p[1] - y) * f))

    def _sense_all(self, env):
        for u in list(env.units.values()):           # (env, not self: a hook wrapped by head_train.tick_acc and copied
            env._look(u, (u.x + math.cos(u.th), u.y + math.sin(u.th)))   #  with the env is called with the copy)

    # ---- exploring: a block with explore_min_cells unlooked cells is offered (sim.Env: 6)
    def candidates(self, uid):
        m = self.sys.s['sensing'].get('explore_min_cells', 6)
        if m != 6:
            self.BLOCK = 10 ** 6      # (sim.Env's own EXPLORE part over one block, cheap: its candidates are replaced below)
        try:
            out = super().candidates(uid)
        finally:
            self.__dict__.pop('BLOCK', None)
        u = self.units.get(uid)
        for c in out:            # a claim made by a robot now in this unit is its own (sim.Env: by uid; a single robot that
            if c['kind'] == 'ACQUIRE' and c['claimed'] and u.know.claims[c['obj']][0] in u.members:   # claimed a box and then
                c['claimed'] = False                                      # docked left it claimed by an id gone for good)
        if m == 6 or out[0]['kind'] in ('ACCEPT', 'REJECT'):
            return out
        rest = [c for c in out if c['kind'] != 'EXPLORE']
        return rest[:1] + self._explore_cands(uid, m) + rest[1:]      # (WAIT first, then the blocks, as sim.Env)

    def _explore_cands(self, uid, m):
        """sim.Env.candidates' EXPLORE part with the threshold m: the best four blocks by unlooked cells not known
        blocked / (1 + path distance on the unit's own map), then the best block of each sector not offered yet."""
        u = self.units[uid];kg = self.kgrid(u);g, src = kg.field(self.sys.unit(u.ut)['radius_m'], u.x, u.y);dist = g['cache'][src][0]
        B = self.BLOCK;un = ~u.know.occ & ~u.know.looked & ~u.know.dead;nx, ny = un.shape;blocks = [];out = []
        px, py = -nx % B, -ny % B           # (the block sums at once; test_sbot_env checks them against sim.Env's loop)
        S = np.pad(un, ((0, px), (0, py))).reshape((nx + px) // B, B, (ny + py) // B, B).sum((1, 3))
        A, J = np.nonzero(S >= m);BI, BJ = A * B, J * B
        CI, CJ = np.minimum(BI + B // 2, nx - 1), np.minimum(BJ + B // 2, ny - 1)       # (block centres: grid.xy)
        X, Y, K = self.grid.X[CI, CJ], self.grid.Y[CI, CJ], g['idx'][CI, CJ]
        for n in range(len(A)):
            c, cx, cy, k = int(S[A[n], J[n]]), float(X[n]), float(Y[n]), int(K[n])
            if k < 0:                                                       # (a centre not free: kg.nearest_free)
                i, j = kg.nearest_free(g, cx, cy);k = int(g['idx'][i, j])
            d = float(dist[k])
            if math.isfinite(d):
                blocks.append((c / (1. + d), c, d, (cx, cy), (int(BI[n]), int(BJ[n]))))
        blocks.sort(reverse=True)
        for k, (score, c, d, xy, blk) in enumerate(blocks[:4]):
            out.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=k, block=blk, sector=self.sector(xy)))
        best = {}
        for score, c, d, xy, blk in blocks[4:]:             # (the first block of each sector in this order, as setdefault)
            best.setdefault(self.sector(xy), (score, c, d, xy, blk))
            if len(best) == self.SECTORS:
                break
        for k, (score, c, d, xy, blk) in sorted(best.items()):
            if all(o.get('block') != blk for o in out):
                out.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=4 + k, block=blk, sector=k))
        return out

    # ---- grasping from any side
    def approaches(self, o, ut, known=None):
        """Headings whose straight run-in from standoff_m is free. known None (the skill itself): the true walls, floor
        and object. known (a unit's decision): only what that unit knows, the object where it believes it, the walls of its
        own map and the objects it believes on the floor where it believes them. (sim.Env reads the true walls, object and
        floor for a decision too; with lidar the walls near a box are known, with a 0.15 m wall sensor often not: 4 of 312
        decisions differed in the leak test with fresh caches, research log 8.81.)"""
        aq = self.sys.s['acquire']
        if aq.get('geometry') != 'radial':
            return super().approaches(o, ut, known)
        g = self.grid;sd = aq['standoff_m'];segs = ()
        if known is None:
            key = (o, ut)
            if key in self._appr:
                return self._appr[key]
            occ = g.static | self._floor_mask(but=o);bx, by = self.objects[o]['xy']
        else:                                       # (cached on what it knows within reach of the run-in lines)
            (bx, by), R = known.objs[o]['xy'], sd + .2
            near = tuple(sorted((b, tuple(r['xy'])) for b, r in known.objs.items() if isinstance(b, int) and b != o and r['state'] == 'floor'
                                and math.dist(r['xy'], (bx, by)) <= R))
            (i0, j0), (i1, j1) = g.cell_of(bx - R, by - R), g.cell_of(bx + R, by + R)
            key = (o, ut, bx, by, near, known.occ[i0:i1 + 1, j0:j1 + 1].tobytes())
            if key in self._appr:
                return self._appr[key]
            occ = known.occ;segs = [self._footprint(b, xy) for b, xy in near]
        out = []
        for k in range(aq['faces']):
            th = k * 2 * math.pi / aq['faces'];c, s_ = math.cos(th), math.sin(th);ok = True
            for along in np.arange(-sd, -.15 + 1e-9, g.cell * .5):          # from the start to just short of the object
                x, y = bx + along * c, by + along * s_
                if abs(x) > g.sx / 2 - .02 or abs(y) > g.sy / 2 - .02:
                    ok = False;break
                i, j = g.cell_of(x, y)                                      # (a cell is an object's as sim.Env's masks)
                if occ[i, j] or any(grid._seg_dist(g.X[i, j], g.Y[i, j], *sg) <= g.cell * .75 for sg in segs):
                    ok = False;break
            if ok:
                out.append(th)
        self._appr[key] = out
        return out

    def _footprint(self, b, xy):
        """Object b's footprint segment (as sim.Env's masks) placed at xy: its class, lying or standing and yaw are seen."""
        fp = self.sys.s.get('footprints', {});lb = self.L['boxes'][b]
        n = fp.get('upright_m', .05) if lb.get('upright', True) else self.sys.s['object_classes'][str(self.objects[b]['cls'])].get('length_m', .2)
        return sim._seg(xy, lb.get('yaw', 0.), n)

    # ---- pulling: slower with an object
    def pull_frac(self, u):
        """Share of the free speed at which unit u moves now (1 without an object)."""
        if not u.cargo:
            return 1.
        cls = max(self.objects[o]['cls'] for o in u.cargo)
        return float(self.sys.s['transport']['frac'][str(cls)][str(u.n)])

    def _plan_travel(self, u, dest, stop, face=None):
        super()._plan_travel(u, dest, stop, face)
        f = self.pull_frac(u)
        if f < 1. and u.motion:
            t = u.motion[0][0];out = []
            for t0, t1, p0, p1 in u.motion:
                dt = (t1 - t0) / f if p0[:2] != p1[:2] else t1 - t0        # (runs slow down; turning on the spot does not)
                out.append((t, t + dt, p0, p1));t += dt
            u.motion = out

    # ---- exploring: near enough to see the whole block
    def _start(self, u, c):
        super()._start(u, c)
        if c['kind'] == 'EXPLORE' and u.option and u.option.get('kind') == 'EXPLORE' and u.phases and u.phases[0]['kind'] == 'travel':
            d = c['target'];stop = max(0., self.sys.s['sensing']['camera_range_m'] - .29)  # (from a 0.5 m block's centre its
            if stop < .5:                                                                   #  corner cells are 0.283 m off)
                self._plan_travel(u, d, stop)       # (no final turn: an all-round camera; review 11-19: atan2(0, 0) turned to 0)
                u.phases[0]['end'] = u.motion[-1][1] if u.motion else self.t

    # ---- a new unit cut off where it formed pulls out first (v2 P7: the split itself as sim.Env's, by position; v1 put
    #      the members of the letters named first, H-C-A -> H-A + C)
    def _phase_done(self, u, ph):
        if ph['kind'] not in ('couple', 'decouple'):
            return super()._phase_done(u, ph)
        old = {id(w) for w in self.units.values()}
        out = super()._phase_done(u, ph)
        for w in [w for w in self.units.values() if id(w) not in old]:
            self._settle(w)
        return out

    def _settle(self, u):
        """S2's nine failures (research log 8.80): sim.Env couples the chain at the leader's pose without testing the
        chain's larger planning disk there (the frozen leader pull tests the leader's disk only); where that pose's
        nearest free cell (the path planner's start, grid.field) lies in a pocket of 1-4 cells cut off from the arena
        (between table legs, or 0.25 m along a wall), every travel stays put, every ACQUIRE ends NOT_FOUND and the box is
        recorded gone. Such a unit first moves straight to the nearest place (within 1 m) of the arena's free region for
        its disk, along a line a single robot's body passes, at its driving speed. Where no such line exists (S2 rerun:
        a chain formed between table legs, research log 8.81) it takes a single robot's shortest route there instead,
        also within 1 m. Everywhere else nothing changes."""
        g = self.grid;G = g.graph(self.sys.unit(u.ut)['radius_m'])
        if 'region' not in G:                     # (the largest connected free region; kept with this map's graph)
            lab = connected_components(G['G'], directed=False)[1];G['region'] = lab == np.bincount(lab).argmax()
        if G['region'][G['idx'][g.nearest_free(G, u.x, u.y)]]:
            return
        thin = g.graph(self.sys.unit(u.ut[0])['radius_m'])['free']
        xy = G['xy'][G['region']];d = np.hypot(xy[:, 0] - u.x, xy[:, 1] - u.y);legs = None
        for k in np.argsort(d):
            if d[k] > 1.:
                break
            f = min(1., .1 / max(d[k], 1e-9))      # (the line from 0.1 m on: the unit's own cell may touch a leg)
            if g.clear_line(thin, (u.x + f * (xy[k, 0] - u.x), u.y + f * (xy[k, 1] - u.y)), tuple(xy[k])):
                legs = [((u.x, u.y), (float(xy[k, 0]), float(xy[k, 1])), float(d[k]))];break
        if legs is None:                          # (no straight line: a single robot's shortest route, within 1 m)
            r1 = self.sys.unit(u.ut[0])['radius_m'];gt, src = g.field(r1, u.x, u.y);far = gt['cache'][src][0]
            c = G['cells'][G['region']];ti = gt['idx'][c[:, 0], c[:, 1]];far = np.where(ti >= 0, far[ti], np.inf);k = int(np.argmin(far))
            if far[k] <= 1.:
                p = g.path(r1, (u.x, u.y), tuple(xy[k]));legs = [(a, b, math.dist(a, b)) for a, b in zip(p, p[1:])]
        if not legs:
            self.stats['trapped'] = self.stats.get('trapped', 0) + 1;return
        t = self.t;u.motion = []
        for i, (a, b, ln) in enumerate(legs):     # (each leg a run; the last ends in a stand)
            dt = self.sys.run_s(u.n, ln) + (self.sys.s['motion'].get('stand_s', 0.) if i == len(legs) - 1 else 0.)
            u.motion.append((t, t + dt, (a[0], a[1], u.th), (b[0], b[1], u.th)));t += dt
        u.option = dict(kind='WAIT');u.phases = [dict(kind='travel', end=t)];self.pending.discard(u.uid)
        self.stats['settles'] = self.stats.get('settles', 0) + 1


def make_env(lay, seed, radio, p3=None, tiers='nominal', horizon=HORIZON, perm=None):
    """As head_train.make_env (same signature and class draws), with the s-bot model. horizon: v2 P8, s-bot's own time
    limit (HORIZON; v1: MASCOT's 3600 s times the ratio of the driving speeds 0.5 / 0.155 = 11600 s).
    perm: the robots' numbers (Env; v2 P7, the symmetry test)."""
    from ppo import TIERS
    over = TIERS[tiers] if p3 is None else (lambda i, b, r: 3 if r.random() < p3 else (1 if r.random() < .5 else 2))
    return Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=over, share_plans=True, reconfig='primitive',
               perm=perm)
