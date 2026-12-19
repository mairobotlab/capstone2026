"""v2 P9 bridge (research/v2_20261123/V2_LOG_KO.md 22): the decisions learned in the v2 fast simulator, run by the robot
software (2D: mission2d.Arena2D through m2.run_m2_2d; MuJoCo: the mission node) where the fast simulator's
planned.Planned asks them. The v1 bridge (staged_bridge.py, frozen with the v1 results) is the pattern; it no longer
imports under v2 (rules.all_found, kb.n). What changed for v2, each where the fast simulator has it:
  mirror     one set's knowledge as a fast-simulator Env, as v1 (OwnMirror), plus: the count prior from the mission's
             number of SETS (the layout's trains: sim.Env.prior_n, = mission.COUNT_PRIOR), Knowledge.swept (where the
             set's lidar would have registered a box: seen_share, unfound), the things a look resolved as no box (the
             estimate's "resolved empty"), no box count anywhere, and the search's end the robots' own (Mission.searched).
  composition  m2.run_planned's choose at the snapshot's options (phase A: all three at an event, staying left out at
             the forced re-asks), at the fast simulator's events (m2.events, v2 P9 B2: a box aboard is an event, as
             planned.events; every arm is asked there).
  exploration  Mission.sweep_step, as v1.
  skill use  the empty carrier's trip plan (allocator), as v1; v2 D1: whether a carrier looks on for one more box is the
             allocator's at every planned.CHECK_S of carrying (Mission.carry_on, hooked), the robots' CARRY_S rule its
             option 0 (planned.Planned._carry), also on a held trip and past HOLD_S (planned.Planned._carry_late).
Every decision is logged with its features and the numpy q (save(): the parity check np_v2.py check replays them with
torch). Run from research/fastsim_v2 in the mascot conda env with the ROS workspace sourced:
  python -B p9/bridge_v2.py run2d NPZ OUT.json LI [LI ...]   1-set dev worlds LI in the 2D world, the learned arm
  python -B p9/bridge_v2.py smoke2 NPZ                        the two-set mirror on a 2-set dev world (no 2D runner)"""
import copy
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

P9 = Path(__file__).resolve().parent
FAST = P9.parent
sys.path[:0] = [str(FAST), str(P9)]
SETTINGS = dict(FASTSIM_SENSE='b0', FASTSIM_RING_FIX='1', FASTSIM_COMMIT='0', FASTSIM_V2_REGROUP='known')   # (as trained:
for _k, _v in SETTINGS.items():                                                                          #  read at import)
    if os.environ.setdefault(_k, _v) != _v:
        raise RuntimeError(f'{_k}={os.environ[_k]}: the learned arm runs with {SETTINGS}')
import staged_mj  # noqa: E402  (first: its torch stand-in where there is no torch)
import b0sense  # noqa: E402
import explore_head as X  # noqa: E402
import head_train  # noqa: E402
import planned  # noqa: E402
import ring  # noqa: E402
import rules  # noqa: E402
import sim  # noqa: E402
from grid import Grid  # noqa: E402
from sim2sim import _tf  # noqa: E402
from worlds_v2 import NAMES, world_v2  # noqa: E402  (v3 MJ: NAMES with a third set)

OWN = ('arena', 'robots', 'units', 'delivery_radius')   # what a mirror reads of a layout: the mission's inputs
NOBODY = 'X:none'          # the claim on a box B0 cannot load now or another set goes for (as v1)
HORIZON = head_train.HORIZON   # (the v2 time limit, 4200 s)


def _to_map(T, xy):
    c, s = math.cos(T[2]), math.sin(T[2]);dx, dy = xy[0] - T[0], xy[1] - T[1]
    return (c * dx + s * dy, -s * dx + c * dy)


def _letters(ms):
    return sorted(ms, key=lambda r: 'HCA'.index(r[-1]))


def _compose(a, b):
    from mascot_mission.localize import compose
    return compose(a, b)


class OwnMirror:
    """One set's knowledge as a fast-simulator Env (sim.Env, B0's sensing spec; nothing sensed in it). layout: only its
    OWN keys are read; its 'units' are the sets' trains (their number: the count prior). T: the set's map frame in the
    world (its HEAD's start under ROS; identity in the 2D world). head: the set's HEAD (ROS name). radio: the radio
    range (m). radius: the delivery radius (default the layout's)."""

    def __init__(self, layout, T=(0., 0., 0.), head='head', radio=math.inf, radius=None):
        self.L = {k: copy.deepcopy(layout[k]) for k in OWN if k in layout}
        if radius is not None:
            self.L['delivery_radius'] = float(radius)
        self.T, self.head, self.radio = tuple(T), NAMES[head], float(radio)
        self.fam = self.head.split(':')[0]
        self.sets = len(self.L['units'])
        self.sys = sim.System(b0sense.B0SPEC)
        self.t0, self.seen, self.dead_blocks, self._ij, self._ring = None, {}, set(), None, (None, None)

    def to_map(self, xy):
        return _to_map(self.T, xy)

    def _sample(self, g, shape):
        """Each fast cell's 4 x 4 points (the mission's 2.5 cm cells) as indices into the mission's grid g."""
        if self._ij is None:
            fg = Grid(self.L['arena'], [], []);off = (np.arange(4) + .5) * fg.cell / 4 - fg.cell / 2
            X_ = fg.X[:, :, None, None] + off[:, None];Y_ = fg.Y[:, :, None, None] + off[None, :]
            c, s = math.cos(self.T[2]), math.sin(self.T[2]);dx, dy = X_ - self.T[0], Y_ - self.T[1]
            I = np.floor((c * dx + s * dy - g.origin[0]) / g.res).astype(int)
            J = np.floor((-s * dx + c * dy - g.origin[1]) / g.res).astype(int)
            ok = (I >= 0) & (I < g.n) & (J >= 0) & (J < g.n)
            self._ij = (np.where(ok, I, 0), np.where(ok, J, 0), ok)
            assert X_.shape[:2] == shape
        return self._ij

    def _pool(self, a, half):
        I, J, ok = self._ij;v = a[I, J] & ok
        return v.mean((2, 3)) >= .5 if half else v.any((2, 3))

    def _own_ring(self, m, tower):
        """As v1 (staged_bridge.OwnMirror._own_ring): the bearings round the tower a 2- and a 3-module carrier could
        deliver along on the set's own map (B0's delivery_bearings at UNLOAD_GAP); world bearings."""
        from mascot_mission.plan import UNLOAD_GAP, Body, Planner, delivery_bearings
        g = m.loc.grid;key = (tuple(np.round(tower['xy'], 2)), int(g.things().sum()), int(g.seen.sum()))
        if self._ring[0] != key:
            out, n = {}, ring.N
            k = np.round((np.arange(n) * 2 * math.pi / n - self.T[2]) / (2 * math.pi / n)).astype(int) % n
            for b in (2, 3):
                P = Planner(g, Body(b))
                P.search(m.nav.pivot(), lambda p, X_, Y_, A_: np.zeros(X_.shape, bool), [(*tower['xy'], 0.06)])
                out[str(b)] = [bool(v) for v in np.asarray(delivery_bearings(P, tower['xy'], UNLOAD_GAP, n=n))[k]]
            self._ring = (key, out)
        return self._ring[1]

    def _lines(self, team, kb, tower):
        """As v1: the lines laid at the tower as the set knows them (its own unloads; boxes heard laid, within 10 deg of
        one another one line)."""
        from mascot_mission.plan import UNLOAD_GAP
        if tower is None:
            return []
        gx, gy = _tf(self.T, tower['xy']);byid = {o['id']: o for o in kb.objects if o['kind'] == 'box' and o.get('state') == 'laid'}
        bear = lambda xys: math.atan2(np.mean([p[1] for p in xys]) - gy, np.mean([p[0] for p in xys]) - gx)
        out, mine = [], set()
        for e in team.world.log:
            if e['what'] == 'unload' and e.get('code') == 'OK':
                obs = [byid[i] for i in e['boxes'] if i in byid];mine |= set(e['boxes'])
                if obs:
                    out.append((bear([_tf(self.T, o['xy']) for o in obs]), tuple(o['tier'] for o in obs), len(e['unit']),
                                'far' if e.get('gap', 0.) > UNLOAD_GAP + .005 else 'near'))
        heard = sorted((o for i, o in byid.items() if i not in mine), key=lambda o: math.dist(o['xy'], tower['xy']))
        met = getattr(getattr(team, 'link', None), 'contact', {})
        lay = 3 if any(len(v['members']) == 3 for d in met.values() for v in d['units']) else 2
        groups = []
        for o in heard:
            b = bear([_tf(self.T, o['xy'])])
            grp = next((x for x in groups if abs((x[0] - b + math.pi) % (2 * math.pi) - math.pi) < math.radians(10.)), None)
            if grp is None:
                groups.append([b, [o]])
            else:
                grp[1].append(o)
        # v3 MJ: a heard group is cut into lines of at most 3 boxes, from the tower out. A train carries at most 3 (the
        # passage) and ring's table has no longer line; boxes of two deliveries within 10 deg made one line of 4 in the
        # MuJoCo 2-set smoke 720006: ring.halfangle KeyError, set 1's mission ended at 1074 s (v3/mj/mascot/NOTES_KO.md 9.2)
        for b, obs in groups:
            for i in range(0, len(obs), 3):
                part = obs[i:i + 3];tiers = tuple(o['tier'] for o in part)
                out.append((bear([_tf(self.T, o['xy']) for o in part]), tiers, 3 if 3 in tiers else lay, 'far'))
        return out

    def _lidar(self, m0):
        """Where the set's lidar would have registered a box (sim.Knowledge.swept, LIDAR_HITS scans), as the robots
        reckon it (Mission.seen_share): the floor the bodies covered, and -- told the arena (v2 P9 B2: Mission.stands)
        -- the mapped floor within LIDAR_RANGE of LIDAR_HITS travel stands; untold (phase A), once the set has made
        LIDAR_HITS scans the floor some lidar mapped within LIDAR_REG of the bodies' track."""
        from scipy import ndimage
        from mascot_mission.mission import LIDAR_HITS, LIDAR_REG
        g = m0.loc.grid;lid = m0.swept.copy()
        if getattr(m0, 'stands', None) is not None:
            lid |= m0.stands >= LIDAR_HITS
        elif sum(u['scan_no'] for u in m0.kb.units.values()) >= LIDAR_HITS:
            lid |= ndimage.distance_transform_edt(~m0.swept) * g.res <= LIDAR_REG
        return lid & (g.seen | m0.swept)

    def build(self, team, at=None):
        """(env, idx): the Env, and its box numbers -> the set's box records. at: the unit whose pivot the ring's
        planner starts from (default the first unit)."""
        from mascot_mission.mission import COUNT_PRIOR, GIVE_UP, fallen_unseen
        m0 = team.first;kb, g = m0.kb, m0.loc.grid;live = list(team.live)
        now = max(u.train.now() for u in live)
        if self.t0 is None:
            self.t0 = now                             # (the fast simulator's t = 0: the set's first decision)
        t = now - self.t0;T = self.T;W = lambda xy: _tf(T, xy)
        for o in kb.objects:                          # when the camera last saw each record: its sightings or place changed
            key = (o.get('looks', 0), tuple(np.round(o['xy'], 3)), o['kind'], o.get('state'))
            if self.seen.get(o['id'], (None,))[0] != key:
                self.seen[o['id']] = (key, t)
        rt = lambda o: self.seen[o['id']][1]
        boxes = [o for o in kb.objects if o['kind'] == 'box']
        things = [o for o in kb.objects if o['kind'] == 'unknown' and not o.get('state')]
        empty = [o for o in kb.objects if o['kind'] in ('obstacle', 'unnamed') and o.get('source') == 'lidar']   # (resolved:
        tower = kb.tower()                                                                                     #  no box)
        fg = Grid(self.L['arena'], [], []);self._sample(g, fg.X.shape)
        mapped = g.things().copy()                    # its map: the lidar's things less the boxes found on the floor
        for o in boxes:
            if not o.get('state'):
                mapped &= ~g.blob(o['xy'], .05)
        occ = self._pool(mapped, False);occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True   # (the arena's walls known)
        looked = self._pool(m0.looked, True)
        dead = self._pool((m0.tried >= 2) & ~m0.looked, True) & ~looked     # (aimed at twice and unseen: B0 gives it up)
        B = sim.Env.BLOCK
        for bi, bj in self.dead_blocks:               # blocks it went to look at: what is still unseen there is out of sight
            dead[bi:bi + B, bj:bj + B] |= ~looked[bi:bi + B, bj:bj + B]
        swept = np.where(self._pool(self._lidar(m0), True), sim.LIDAR_HITS, 0).astype(np.uint8)
        idx, objs, claims, lay_boxes = {}, {}, {}, []
        for i, o in enumerate(boxes):
            idx[i] = o;st = o.get('state');xy = W(o['xy'])
            a = o.get('face', 0.) if o.get('standing', True) else o.get('yaw', float('nan'))
            lay_boxes.append(dict(x=xy[0], y=xy[1], tier=o['tier'], upright=bool(o.get('standing', True)),
                                  yaw=(0. if a is None or math.isnan(a) else float(a)) + T[2]))
            if st == 'at_tower':                      # (seen by the tower, laid already: not a find of this set's, as
                continue                              #  Mission.unfound; the fast simulator never records such a box)
            objs[i] = dict(xy=xy, t=rt(o), cls=o['tier'], err=.03, state='gone' if st else 'floor', tries=o.get('tries', 0))
            if not st and (o.get('claimed') or o.get('skip') or o.get('fails', 0) + o.get('refused', 0) >= GIVE_UP or fallen_unseen(o)):
                claims[i] = (NOBODY, t)
        for j, o in enumerate(things):                # things the lidar found, not named yet (a box, the tower, a leg)
            objs[f'u{j}'] = dict(xy=W(o['xy']), t=rt(o), cls=None, err=.03, state='floor', tries=o.get('tries', 0))
        for j, o in enumerate(empty):                 # things a look resolved as no box (the simulator's suspects seen
            objs[f's{j}'] = dict(xy=W(o['xy']), t=rt(o), cls=None, err=.03, state='gone', tries=o.get('tries', 0))   # empty)
        robots, groups, mine = {}, {}, {}
        for mu in live:                               # (a unit stands where its first module in H, C, A order stands)
            ms = [NAMES[r] for r in mu.members]
            for i, r in enumerate(ms):
                p = mu.loc.pose if i == 0 else _compose(mu.loc.pose, mu.loc.rel[i])
                robots[r] = (*W(p[:2]), p[2] + T[2])
            ms = _letters(ms);groups.setdefault(self.fam, []).append(ms);mine[ms[0]] = (mu, ms)
        met = getattr(getattr(team, 'link', None), 'contact', {})
        heard = {}
        for d in met.values():                        # the other sets where last met (their message then, world frame)
            for v in d['units']:
                ms = [NAMES[r] for r in v['members']]
                for r, xy in zip(ms, v['robots']):
                    robots[r] = (*xy, 0.);heard[r] = (xy, max(0., d['t'] - self.t0), self.sys.utype(_letters(ms)))
                groups.setdefault(ms[0].split(':')[0], []).append(_letters(ms))
        trains, start = [], {}
        for tr in self.L['units']:                    # (one train per set, as the fast simulator's layout: the count
            f = tr[0].split(':')[0]                   #  prior is the number of sets'; the units now are its start split)
            gs = groups.get(f) or [list(tr)]          # (never met: docked where it started)
            gs = gs + [[r] for r in tr if not any(r in x for x in gs)]   # (a module no message placed: where it started)
            for r in tr:
                robots.setdefault(r, tuple(self.L['robots'][r]))
            trains.append(list(tr))
            start[f] = None if len(gs) == 1 else '+'.join(''.join(r.split(':')[1] for r in x) for x in gs)
        lay = dict(self.L, robots=robots, units=trains, boxes=lay_boxes, segments=[], circles=[],
                   tower=W(tower['xy']) if tower is not None else (1e3, 1e3),            # (unknown: off the map)
                   ring=self._own_ring(at or live[0], tower) if tower is not None else {'2': [True] * ring.N, '3': [True] * ring.N})
        env = sim.Env(self.sys, lay, seed=0, horizon=HORIZON, comm_range=self.radio, share_plans=True, reconfig='primitive', start=start)
        assert abs(env.prior_n - COUNT_PRIOR[self.sets]) < 1e-9, (env.prior_n, self.sets)   # (the robots' prior is the simulator's)
        env.t = t
        env.grid.static = env.grid.static | occ       # (the arena's walls and the tower as the fast simulator has them, its map)
        k = sim.Knowledge(occ.shape)
        k.occ, k.looked, k.dead, k.swept, k.objs, k.claims = occ, looked, dead, swept, objs, claims
        k.goal = dict(xy=W(tower['xy']), t=rt(tower), err=.03) if tower is not None else None
        k.laid = self._lines(team, kb, tower)
        for lead, (mu, ms) in mine.items():           # its own units: known as they are (one map, one set of records)
            for r in ms:
                k.last[r], k.types[r], k.cargo[r] = (*robots[lead][:2], t), (self.sys.utype(ms), t), (len(mu.carried), t)
        for r, (xy, tm, ut) in heard.items():
            k.last[r], k.types[r] = (*xy, tm), (ut, tm)
        carried = {id(c): lead for lead, (mu, _) in mine.items() for c in mu.carried}
        for i, o in idx.items():
            if o.get('state') in ('laid', 'at_tower'):
                env.objects[i].update(state='delivered')
            elif o.get('state') == 'aboard':
                env.objects[i].update(state='aboard', holder=carried.get(id(o)))
        env._update_map();env.free_cells = ~env.grid.occ
        env.laid = list(k.laid)
        rally = {f: tuple(self.L['robots'][f'{f}:H'][:2]) for f in {r.split(':')[0] for r in self.L['robots']}}
        env.rally_point = lambda uid: rally[uid.split(':')[0]]       # (the sets' starts: their agreed meeting points)
        for lead, (mu, _) in mine.items():
            u = env.units[lead];u.know = k.copy()
            u.cargo = [i for i, o in idx.items() if carried.get(id(o)) == lead]
            u.t_load = mu.t_load - self.t0 if mu.carried and mu.t_load is not None else None   # (CHECK_S, carry_row)
        done = m0.searched()                          # the search's end is the robots' own (Mission.searched: explore_step
        env.searched = lambda uid, cs=None: done      # found nothing left to look at, with its own tries and patch sizes),
        return env, idx                               # not the mirror's coarser candidates (sim.Env.searched: no EXPLORE,
        #                                               no INSPECT within SEARCH_TRIES): the robots look on, or not, by theirs


class _Rec:
    """A numpy head that keeps its last inputs and output (the decision log)."""
    def __init__(self, h):
        self.h, self.cd, self.last = h, h.cd, None

    def __call__(self, S, C, *b):            # (b: the composition head's anchor, planned.HeadChooser; V2_LOG_KO.md 24)
        q = self.h(S, C, *b);self.last = (S, C, q, b[0] if b else 0)
        return q


def plugins(npz):
    """The learned arm as joint_rpi.base builds it (test_v2.one), numpy heads (staged_mj.plugins), each recorded."""
    comp, ex, al, meta = staged_mj.load(npz)
    comp, ex, al = _Rec(comp), _Rec(ex), _Rec(al)
    allocator = staged_mj.NpAllocator(al, 0.)
    if meta.get('carry_bound') is not None:          # v3 MJ (V3_DESIGN_KO.md 1.7): the v3 arm's carry answers within its
        sys.path.insert(0, str(FAST.parent / 'v2_20261123/v3'))   # records' range (v3/mj/mascot/export_v3.py puts the
        import support                                # bound in the npz), as test_v3.guarded_base: support.CarrySupport
        allocator = support.CarrySupport(allocator, float(meta['carry_bound']))
    return dict(chooser=planned.HeadChooser(comp, mode='greedy'),
                explorer=staged_mj.NpExplorer(ex, 'greedy', tie_s=0., feats={X.TD: X.task_feats, X.TD2: X.task_feats2}.get(ex.cd, X.feats)),
                allocator=allocator, heads=dict(comp=comp, explore=ex, alloc=al), meta=meta)


class Staged:
    """The learned arm on one set's mission (install: its hooks on every unit, now and as m2 makes them). choose: the
    composition chooser for m2.run_planned (asked at m2.events: the fast simulator's decision points). log: every decision
    (features, numpy q)."""

    def __init__(self, team, npz, layout, head='head', radio=math.inf, radius=None, T=(0., 0., 0.)):
        b = plugins(npz)
        self.chooser, self.explorer, self.allocator, self.heads = b['chooser'], b['explorer'], b['allocator'], b['heads']
        self.team, self.npz, self.mirror = team, str(npz), OwnMirror(layout, T, head, radio, radius)
        assert self.mirror.sets == team.sets, (self.mirror.sets, team.sets)   # (the robots' prior and the mirror's)
        self.plans, self.carry_dec, self.mode, self.log, self._sweep = {}, {}, {}, [], {}
        self.lock = threading.RLock()                 # (the units of a split set decide in their own threads: one decision
        #                                               at a time, never held while a unit moves)
        for m in list(team.live):
            self._hook(m)
        prev = team.on_add

        def on_add(m):
            if prev is not None:
                prev(m)
            self._hook(m)
        team.on_add = on_add

    def _hook(self, m):
        sweep, decide = m.sweep_step, m.decide        # (B0's own, bound)
        m.sweep_step = lambda mine=True, small=True: self.sweep_step(m, sweep, mine, small)
        m.decide = lambda: self.decide(m, decide)
        m.carry_on = lambda: self.carry_on(m)

    @staticmethod
    def uid(m):
        return _letters([NAMES[r] for r in m.members])[0]

    @staticmethod
    def ut(m):
        return ''.join(r[-1] for r in _letters([NAMES[r] for r in m.members]))

    def _ask(self, head, call):
        """call() with the head's record cleared: (its answer, (S, C, q) or None if the head was not asked)."""
        head.last = None
        out = call()
        return out, head.last

    def _note(self, kind, unit, names, j, rec, t0, **kw):
        S, C, q, b = rec if rec is not None else (None, None, None, 0)
        self.log.append(dict(kind=kind, t=round(max(u.train.now() for u in self.team.live) - self.mirror.t0, 1), unit=unit,
                             names=names, j=j, S=S, C=C, q=q, b=int(b), ms=round((time.perf_counter() - t0) * 1e3, 1), **kw))
        if getattr(self, 'path', None):               # saved as they are taken: a trial stops the node at once
            self.save(self.path)

    # ---- composition (m2.run_planned's choose)
    def choose(self, snap):
        with self.lock:
            t0 = time.perf_counter()
            env, _ = self.mirror.build(self.team)
            uid = next(u for u, w in env.units.items() if self.mirror.head in w.members)
            now = snap.team if snap.team in planned.FORMS else 'HA+C'
            opts = list(getattr(snap, 'options', planned.NEXT[now]))   # (phase A's Snap: all three, or staying left out)
            want, rec = self._ask(self.heads['comp'], lambda: self.chooser(env, uid, now, opts))
            names = [now] + [f for f in opts if f != now]
            self._note('comp', uid, names, names.index(want), rec, t0, stay=now in opts)
            return want

    # ---- exploration (Mission.sweep_step)
    def sweep_step(self, m, sweep, mine=True, small=True):
        key = (m.train.now(), len(m.log))             # (B0 asks twice at one moment, its part then all: one decision)
        if self._sweep.get(id(m), (None,))[0] != key:
            with self.lock:
                t0 = time.perf_counter();c = None
                env, _ = self.mirror.build(self.team, at=m);uid = self.uid(m)
                cands = [] if env.searched(uid) else [x for x in env.candidates(uid) if x['kind'] == 'EXPLORE']   # (the
                #                                       fast simulator explores only while its search is not over)
                if cands:
                    c, rec = self._ask(self.heads['explore'], lambda: self.explorer(env, uid, cands))
                    j = next(i for i, x in enumerate(cands) if x is c)
                    self._note('explore', uid, [list(x['block']) for x in cands], j, rec, t0)
                    c = None if j == 0 else dict(c, entry=self.log[-1])
            self._sweep[id(m)] = (key, c)
        c = self._sweep[id(m)][1]
        if c is None:
            return sweep(mine=mine, small=small)      # (the first offered: B0's own sweep)
        del self._sweep[id(m)]
        return self._look(m, c, lambda: sweep(mine=mine, small=small))

    def _look(self, m, c, sweep=None):
        """As v1 (staged_bridge.Staged._look): go where HEAD's camera sees the block's middle and look; no way there:
        B0's own sweep."""
        from mascot_mission.plan import facing_align, leaving, viewing
        xy = self.mirror.to_map(c['target'])
        res = m.nav.go(None, None, m.objects, update=lambda: (leaving(viewing(xy, apart_deg=0.)), facing_align(xy, m.body)))
        if res['ok']:
            if res['legs'] == 0:
                m.stand()
            m.aimed()
            m.progress()
        self.mirror.dead_blocks.add(tuple(c['block']))
        m.note('staged look', block=list(c['block']), ok=res['ok'], why=res['why'])
        if 'entry' in c:
            c['entry'].update(reached=bool(res['ok']), why=res['why'])
        return res['ok'] or (sweep is not None and sweep())

    # ---- skill use (Mission.decide of an empty carrier; the look-on decision while carrying)
    def decide(self, m, decide):
        p = self.plans.get(id(m))
        if m.survey or self.ut(m) not in ('HCA', 'HA') or (p is None and m.carried):
            return decide()
        with self.lock:
            act = self._decide(m, p)
        if act == 'held':                             # (B0's decision with the cargo; the look-on rule a held trip's)
            self.mode[id(m)] = act
            try:
                return decide()
            finally:
                self.mode.pop(id(m), None)
        return decide() if act is None else act

    def _decide(self, m, p):
        """The carrier's next act on its trip plan; None: B0's decide; 'held': B0's with the cargo, its look-on decision a
        held trip's -- within HOLD_S, or past it while the allocator says to look on (planned.Planned._plan, _carry_late;
        else the plan ends: deliver)."""
        t0 = time.perf_counter()
        env, idx = self.mirror.build(self.team, at=m);uid = self.uid(m);u = env.units[uid]
        acq = {c['obj']: c for c in env.candidates(uid) if c['kind'] == 'ACQUIRE' and not c['claimed']
               and not (u.cargo and env.ring and not ring.bundle_ok(env, u, c['obj']))}
        if p is None:
            if not acq:
                return None
            opts = planned.alloc_cands(env, u, list(acq.values()))
            c, rec = self._ask(self.heads['alloc'], lambda: self.allocator(env, uid, opts))
            j = 0 if c is None else next(i for i, x in enumerate(opts) if x is c)
            self._note('alloc', uid, [None] + [[idx[o]['id'] for o in x['boxes']] + (['hold'] if x['hold'] else []) for x in opts[1:]],
                       j, rec, t0)
            if c is None:
                return None
            p = self.plans[id(m)] = dict(boxes=[idx[o] for o in c['boxes']], hold=c['hold'])
        inv = {id(o): i for i, o in idx.items()};b = p['boxes']
        while b and inv.get(id(b[0])) not in acq:     # (loaded, or no longer offered: off the plan)
            b.pop(0)
        if b:
            box = b[0]
            return lambda: m.load(box)
        if p['hold'] and m.carried and (m.train.now() - p.setdefault('t0', m.train.now()) < planned.HOLD_S
                                        or self._carry(m, env, uid, False, 'late')):   # (past HOLD_S: on only if asked to)
            return 'held'
        del self.plans[id(m)]
        tower = m.kb.tower()
        if m.carried and tower is not None and not tower.get('skip'):
            return lambda: m.deliver(tower)
        return None

    def carry_on(self, m):
        """v2 D1 (planned.Planned._carry): Mission.decide's question -- carrying, nothing known fits -- whether to look on
        for a box still to be found. The rule's answer (option None): the robots' own (Mission.carry_on: alone, within
        CARRY_S); on a held trip the same less 'alone' (rules._greedy(carry_on=True)). Asked as _carry."""
        from mascot_mission.mission import Mission
        mode = self.mode.get(id(m))
        if mode == 'held':
            keep, m.others = m.others, None           # (the robots' rule less 'alone': a held trip's)
            try:
                rule = Mission.carry_on(m)
            finally:
                m.others = keep
        else:
            rule = Mission.carry_on(m)
        with self.lock:
            env, _ = self.mirror.build(self.team, at=m)
            return self._carry(m, env, self.uid(m), rule, mode or 'own')

    def _carry(self, m, env, uid, rule, mode):
        """Where the fast simulator asks (EXPLORE and DELIVER offered, rules._carry_on without its limit) the allocator
        answers [the rule's answer, the other], once per CHECK_S of carrying and load (the key: planned.Planned._carry),
        its answer holding until the next; elsewhere the rule's answer. mode: 'own', 'held' or 'late' (the log)."""
        t0 = time.perf_counter();u = env.units[uid];cs = env.candidates(uid)
        kinds = {c['kind'] for c in cs}
        if not ('EXPLORE' in kinds and 'DELIVER' in kinds and rules._carry_on(env, u, cs, limit=False)):
            return rule
        key = (int((m.train.now() - m.t_load) // planned.CHECK_S) if m.t_load is not None else 0, tuple(o['id'] for o in m.carried))
        r = self.carry_dec.get(id(m))
        if r is not None and r[0] == key:
            return r[1]
        n0 = getattr(self.allocator, 'beyond', 0)
        o, rec = self._ask(self.heads['alloc'], lambda: self.allocator(env, uid, [None, dict(kind='CARRY', go=not rule, key=key, cs=cs)]))
        go = rule if o is None else o['go']
        self.carry_dec[id(m)] = (key, go)
        self._note('alloc', uid, ['rule', 'other'], int(o is not None), rec, t0, carry=dict(rule=rule, go=go, mode=mode,
                   **({'beyond': getattr(self.allocator, 'beyond') > n0} if hasattr(self.allocator, 'beyond') else {})))   # (v3 MJ)
        return go

    def save(self, path):
        """The decisions (features, numpy q and choices: np_v2.py check replays them with torch)."""
        def arr(key):
            out = np.empty(len(self.log), object)
            for i, x in enumerate(self.log):
                out[i] = np.zeros(0, np.float32) if x[key] is None else np.asarray(x[key])
            return out
        meta = [{k: v for k, v in x.items() if k not in ('S', 'C', 'q')} for x in self.log]
        part = f'{path}.part.npz'                      # (whole, then in place: the node may be stopped at any moment)
        np.savez(part, S=arr('S'), C=arr('C'), q=arr('q'),
                 meta=np.array(json.dumps(dict(npz=self.npz, numpy=np.__version__, decisions=meta), default=str)))
        os.replace(part, path)


def run_2d(lay, npz, limit=HORIZON, save=None, log=False):
    """One 1-set mission of a v2 layout in the 2D world as m2.run_m2_2d runs the planned arms (bundles allowed, as the
    MuJoCo node), the learned arm deciding (its mirror on the layout's mission inputs only), at m2.events. Returns
    run_m2_2d's dict without its live objects (log: with its notes), + the decisions (kind, choice, latency)."""
    w = world_v2(lay)
    from mascot_mission import m2
    keep, st = m2.run_planned, []

    def run_planned(team, m, choose, estimate=None, **kw):
        s = Staged(team, npz, lay, 'head', radius=lay['delivery_radius']);st.append(s)
        return keep(team, m, s.choose, estimate)
    m2.run_planned = run_planned
    try:
        out = m2.run_m2_2d(w, lay['seed'], planned=True, limit=limit, radius=lay['delivery_radius'], one_per_trip=False,
                           told_arena=True)   # (v2 P9 B2: the missions told the arena, as the trials do: the v2 seen share)
    finally:
        m2.run_planned = keep
        if st and save:
            st[0].save(save)
    for k in ('team', 'arena', 'docks') + (() if log else ('log',)):
        out.pop(k, None)
    out['decisions'] = [dict(kind=x['kind'], t=x['t'], unit=x['unit'], n=len(x['names']), j=x['j'], ms=x['ms'],
                             **({'carry': x['carry']} if 'carry' in x else {})) for x in st[0].log] if st else []
    return out


def _run2d_job(a):
    li, npz, out = a
    lay = sim.load_layouts(str(FAST / 'layouts/v2_dev_1set.json'))[li];t0 = time.time()
    try:
        r = run_2d(lay, npz, save=f'{out}_w{li}.npz')
    except Exception as e:                            # (a crash is a result: reported, not hidden)
        import traceback
        return dict(li=li, seed=lay['seed'], ok=False, why='CRASH ' + repr(e), tb=traceback.format_exc()[-3000:], t=None, wall_s=round(time.time() - t0, 1))
    kinds = {}
    for d in r['decisions']:
        k = d['kind'] + ('/carry' if 'carry' in d else '')
        kinds.setdefault(k, [0, 0])[0] += 1;kinds[k][1] += d['j'] != 0
    ms = [d['ms'] for d in r['decisions']]
    return dict(li=li, seed=lay['seed'], n_boxes=len(lay['boxes']), tiers=[b['tier'] for b in lay['boxes']], arena=lay['arena'],
                stratum=lay['v2']['stratum'], wall_s=round(time.time() - t0, 1),
                decisions=kinds, ms_p50=float(np.percentile(ms, 50)) if ms else None, ms_p95=float(np.percentile(ms, 95)) if ms else None,
                **{k: r.get(k) for k in ('ok', 'why', 't', 'delivered', 'n', 'danger', 'split')})


def run2d(npz, out, lis, procs=3):
    """The learned arm on 1-set dev worlds lis in the 2D world (one process each, at most procs): -> out (json lines) and
    each mission's decisions out_w<li>.npz."""
    from contextlib import nullcontext
    from multiprocessing import get_context
    os.environ['CUDA_VISIBLE_DEVICES'] = ''
    jobs = [(li, npz, out.rsplit('.', 1)[0]) for li in lis]
    with (get_context('fork').Pool(procs, maxtasksperchild=1) if procs > 1 else nullcontext()) as p, open(out, 'w') as f:   # (1: here)
        for r in (p.imap_unordered(_run2d_job, jobs) if p else map(_run2d_job, jobs)):
            f.write(json.dumps(r, default=str) + '\n');f.flush()
            print(json.dumps({k: r.get(k) for k in ('li', 'seed', 'ok', 'why', 't', 'delivered', 'n', 'danger', 'split', 'decisions',
                                                    'ms_p95', 'wall_s')}, default=str), flush=True)
            if 'tb' in r:
                print(r['tb'], flush=True)


def smoke2(npz, li=0):
    """The two-set mirror (no 2D runner for two sets): set 1's team on a 2-set dev world in the 2D world after its first
    stand, its three nearest boxes, a tier 1 and the tower named (as run_m2_2d known=True), every bearing round the tower free (its
    own map has not seen the tower's room yet: no delivery would be offered); set 2 never met, then heard docked, H-A + C
    and apart; set 1 docked, then split as m2 makes it (if there is room). At each: the composition at all three, an
    exploration, an empty carrier's plan and a carrier's look-on decision, with the prior asserted (11.5). Exceptions
    fail it; every kind must be asked."""
    from types import SimpleNamespace
    from mascot_mission import m2
    from mascot_mission.mission2d import Arena2D
    lay = sim.load_layouts(str(FAST / 'layouts/v2_dev_2set.json'))[li];w = world_v2(lay)
    arena = Arena2D(w, np.random.default_rng(0), 0.08, 1.0, [])
    r = w['robots']['head'];head0 = (r['x'], r['y'], math.radians(r['heading_deg']))
    team = m2.Team(arena, dict(radius=lay['delivery_radius'], adaptive_gap=True, reach=1.0, limit=HORIZON, spread=2.0, floor_rule=True,
                               one_per_trip=False), sets=2)
    m = team.add(arena.unit(m2.MEMBERS, head0), head0);s = m.scans();m.loc.correct(s);m.perceive(s)
    kb = m.kb
    near = sorted(w['boxes'], key=lambda b: math.dist((b['x'], b['y']), head0[:2]))
    for b in near[:3] + [next(b for b in near[3:] if b['tier'] == 1)]:          # (and a tier 1: a train with it aboard has
        kb.objects.append(dict(id=kb.next_id, xy=(b['x'], b['y']), kind='box', tier=b['tier'], standing=bool(b.get('upright', True)),
                               looks=1, source='camera'));kb.next_id += 1
    kb.objects.append(dict(id=kb.next_id, xy=(w['tower']['x'], w['tower']['y']), kind='tower', tier=0, standing=True, looks=1,
                           source='camera'));kb.next_id += 1
    st = Staged(team, npz, lay, 'head', radio=2., radius=lay['delivery_radius'])
    st.mirror._own_ring = lambda m_, tower: {'2': [True] * ring.N, '3': [True] * ring.N}
    q = lambda name: [list(w['robots'][x][k] for k in ('x', 'y')) for x in name]
    heard = dict(never={}, docked=dict(units=[dict(members=['head2', 'chest2', 'abdomen2'], robots=q(['head2', 'chest2', 'abdomen2']))]),
                 split=dict(units=[dict(members=['head2', 'abdomen2'], robots=q(['head2', 'abdomen2'])), dict(members=['chest2'], robots=q(['chest2']))]),
                 apart=dict(units=[dict(members=[x], robots=q([x])) for x in ('head2', 'chest2', 'abdomen2')]))
    snap = lambda form: m2.Snap(team=form, units={}, tower=None, boxes=[], unfound=0, things=0, unseen_m2=0., aboard=False,
                                room_hca=True, options=m2.TEAMS)
    out = []

    def every(name, u):
        n = len(st.log)
        for form in ('HCA', 'HA+C', 'H+C+A'):
            st.choose(snap(form))
        st._sweep.clear();st.sweep_step(u, lambda mine=True, small=True: False)
        if st.ut(u) in ('HCA', 'HA'):
            st._decide(u, None);st.plans.clear()
            o = next(x for x in kb.objects if x['kind'] == 'box' and x['tier'] == 1)
            o['state'], u.carried, u.t_load = 'aboard', [o], u.train.now()
            try:
                st.carry_on(u)
            finally:
                o.pop('state');u.carried, u.t_load = [], None;st.carry_dec.clear()
        env, _ = st.mirror.build(team)
        out.append((name, st.ut(u), sorted(env.units), env.prior_n, [x['kind'] + ('/carry' if 'carry' in x else '') for x in st.log[n:]]))
    for name, d in heard.items():
        team.link = SimpleNamespace(contact={'/m2': dict(d, t=m.train.now(), set='/m2')} if d else {}, radio=2.)
        every(name, m)
    got = m2.split(team, m)                           # set 1 split as m2 makes it: the units' start groups
    for u in got or ():
        every('own split', u)
    for x in out:
        print('smoke2', x, flush=True)
    kinds = {k for x in out for k in x[4]}
    assert all(abs(x[3] - 11.5) < 1e-9 for x in out) and kinds >= {'comp', 'explore', 'alloc', 'alloc/carry'}, kinds
    print(f'smoke2: PASS ({len(st.log)} decisions {sorted(kinds)}, own split {"made" if got is not None else "no room"})')


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'run2d':
        run2d(sys.argv[2], sys.argv[3], [int(x) for x in sys.argv[4:]], int(os.environ.get('P9_PROCS', '3')))
    elif cmd == 'smoke2':
        smoke2(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 0)
    else:
        sys.exit(__doc__)
