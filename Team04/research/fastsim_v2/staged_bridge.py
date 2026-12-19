"""The staged model in B0's mission code (research log 8.68): the final test's learned arm (staged_mj.plugins, numpy:
the composition, exploration and skill-use heads) deciding where the fast simulator's planned.Planned asks them --
  composition  m2.run_planned's choose (the start, a box named or laid, the tower found): the set's HEAD unit picks
               among the compositions run_planned can go to (planned.NEXT), as planned.HeadChooser;
  exploration  Mission.sweep_step (B0 goes to look at floor not looked at yet): the head picks one of the unit's
               EXPLORE blocks (sim.Env.candidates); the first offered (B0's own in the fast simulator) -> MuJoCo's own
               sweep, another -> go where HEAD's camera sees that block's middle and look (as sim2sim.Learned did);
  skill use    Mission.decide of an empty carrier (H-C-A, H-A) with boxes it may load (planned.Planned._plan): B0's way
               (option 0) or a trip plan (planned.alloc_cands), followed box by box (one no longer offered dropped),
               then delivered; a held plan (the train) carries on with its cargo as a lone train would, <= HOLD_S.
Each decision reads only what the set knows, mirrored into a fast-simulator state (OwnMirror): its lidar map, the floor
its cameras looked at and gave up on, the boxes and things it found, where its units are, what it heard from the other
sets when last within radio range (mission_node.TeamLink), the lines laid at the tower (its own unloads; the boxes it
heard laid) and the tower's room on its own map (B0's delivery_bearings); from the world only the fast simulator's
mission inputs (OWN). The old mirror (sim2sim.Mirror, option C) read the world's walls, furniture, tower room and load
approaches (the truth) and is not used.
  python -B staged_bridge.py g2 N [procs]   G2: dev 1-set worlds 0..N-1 in the 2D world, the staged model and B0
  python -B staged_bridge.py g1c [li]       G1c: the layout's truth scrambled -> the same decisions, bit for bit"""
import copy
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import staged_mj  # noqa: E402  (first: its torch stand-in where there is no torch)
import alloc_rpi as A  # noqa: E402
import b0sense  # noqa: E402
import planned  # noqa: E402
import ring  # noqa: E402
import sim  # noqa: E402
from grid import Grid  # noqa: E402
from rules import all_found  # noqa: E402
from sim2sim import NAMES, _tf  # noqa: E402

OWN = ('arena', 'robots', 'units', 'delivery_radius')   # what a mirror reads of a layout: the mission's inputs
OUT = HERE / 'runs/staged'
NOBODY = 'X:none'          # the claim on a box B0 cannot load now (set aside, given up, maybe pushed over unseen) or
#                            another set goes for: not offered to the carrier, still known (as a claim in the fast simulator)
ROS = {v: k for k, v in NAMES.items()}


def _to_map(T, xy):
    c, s = math.cos(T[2]), math.sin(T[2]);dx, dy = xy[0] - T[0], xy[1] - T[1]
    return (c * dx + s * dy, -s * dx + c * dy)


def _letters(ms):
    return sorted(ms, key=lambda r: 'HCA'.index(r[-1]))


class OwnMirror:
    """One set's knowledge as a fast-simulator Env (sim.Env, B0's sensing spec; nothing sensed in it). layout: only its
    OWN keys are read. T: the set's map frame in the world (its HEAD's start under ROS; identity in the 2D world).
    head: the set's HEAD (ROS name). radio: the radio range (m). radius: the delivery radius (default the layout's)."""

    def __init__(self, layout, T=(0., 0., 0.), head='head', radio=math.inf, radius=None):
        self.L = {k: copy.deepcopy(layout[k]) for k in OWN if k in layout}
        if radius is not None:
            self.L['delivery_radius'] = float(radius)
        self.T, self.head, self.radio = tuple(T), NAMES[head], float(radio)
        self.fam = self.head.split(':')[0]
        self.sys = sim.System(b0sense.B0SPEC)
        self.t0, self.seen, self.dead_blocks, self._ij, self._ring = None, {}, set(), None, (None, None)

    def to_map(self, xy):
        return _to_map(self.T, xy)

    def _sample(self, g, shape):
        """Each fast cell's 4 x 4 points (the mission's 2.5 cm cells) as indices into the mission's grid g."""
        if self._ij is None:
            fg = Grid(self.L['arena'], [], []);off = (np.arange(4) + .5) * fg.cell / 4 - fg.cell / 2
            X = fg.X[:, :, None, None] + off[:, None];Y = fg.Y[:, :, None, None] + off[None, :]
            c, s = math.cos(self.T[2]), math.sin(self.T[2]);dx, dy = X - self.T[0], Y - self.T[1]
            I = np.floor((c * dx + s * dy - g.origin[0]) / g.res).astype(int)
            J = np.floor((-s * dx + c * dy - g.origin[1]) / g.res).astype(int)
            ok = (I >= 0) & (I < g.n) & (J >= 0) & (J < g.n)
            self._ij = (np.where(ok, I, 0), np.where(ok, J, 0), ok)
            assert X.shape[:2] == shape
        return self._ij

    def _pool(self, a, half):
        I, J, ok = self._ij;v = a[I, J] & ok
        return v.mean((2, 3)) >= .5 if half else v.any((2, 3))

    def _own_ring(self, m, tower):
        """The bearings round the tower a 2- and a 3-module carrier could deliver along on the set's own map (B0's
        delivery_bearings on its planner's maps: walls and furniture it mapped, unseen floor not free), boxes laid and
        other units aside (the laid lines block by ring.halfangle, as in the fast simulator); world bearings."""
        from mascot_mission.plan import UNLOAD_GAP, Body, Planner, delivery_bearings
        g = m.loc.grid;key = (tuple(np.round(tower['xy'], 2)), int(g.things().sum()), int(g.seen.sum()))
        if self._ring[0] != key:
            out, n = {}, ring.N
            k = np.round((np.arange(n) * 2 * math.pi / n - self.T[2]) / (2 * math.pi / n)).astype(int) % n
            for b in (2, 3):
                P = Planner(g, Body(b))
                P.search(m.nav.pivot(), lambda p, X, Y, A_: np.zeros(X.shape, bool), [(*tower['xy'], 0.06)])   # (its maps)
                out[str(b)] = [bool(v) for v in np.asarray(delivery_bearings(P, tower['xy'], UNLOAD_GAP, n=n))[k]]
            self._ring = (key, out)
        return self._ring[1]

    def _lines(self, team, kb, tower):
        """The lines laid at the tower as the set knows them (sim.Env.laid: bearing, tiers in loading order, the train's
        modules, 'far' | 'near'): its own unloads from its notes; boxes heard laid (the other sets'), within 10 deg of
        one another one line, loaded nearest the tower first, laid by the train they last were in when met."""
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
        for b, obs in groups:
            tiers = tuple(o['tier'] for o in obs)
            out.append((bear([_tf(self.T, o['xy']) for o in obs]), tiers, 3 if 3 in tiers else lay, 'far'))
        return out

    def build(self, team, at=None):
        """(env, idx): the Env, and its box numbers -> the set's box records. at: the unit whose pivot the ring's
        planner starts from (default the first unit)."""
        from mascot_mission.mission import GIVE_UP, fallen_unseen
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
        tower = kb.tower()
        fg = Grid(self.L['arena'], [], []);self._sample(g, fg.X.shape)
        mapped = g.things().copy()                    # its map: the lidar's things less the boxes found on the floor (their
        for o in boxes:                               # own records, as the fast simulator's boxes are not in the static map)
            if not o.get('state'):
                mapped &= ~g.blob(o['xy'], .05)
        occ = self._pool(mapped, False);occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True   # (the arena's walls known)
        looked = self._pool(m0.looked, True)
        dead = self._pool((m0.tried >= 2) & ~m0.looked, True) & ~looked     # (aimed at twice and unseen: B0 gives it up)
        B = sim.Env.BLOCK
        for bi, bj in self.dead_blocks:               # blocks it went to look at: what is still unseen there is out of sight
            dead[bi:bi + B, bj:bj + B] |= ~looked[bi:bi + B, bj:bj + B]   # from where it can stand (the fast simulator's dead)
        idx, objs, claims, lay_boxes = {}, {}, {}, []
        for i, o in enumerate(boxes):
            idx[i] = o;st = o.get('state');xy = W(o['xy'])
            a = o.get('face', 0.) if o.get('standing', True) else o.get('yaw', float('nan'))
            lay_boxes.append(dict(x=xy[0], y=xy[1], tier=o['tier'], upright=bool(o.get('standing', True)),
                                  yaw=(0. if a is None or math.isnan(a) else float(a)) + T[2]))
            objs[i] = dict(xy=xy, t=rt(o), cls=o['tier'], err=.03, state='gone' if st else 'floor', tries=o.get('tries', 0))
            if not st and (o.get('claimed') or o.get('skip') or o.get('fails', 0) + o.get('refused', 0) >= GIVE_UP or fallen_unseen(o)):
                claims[i] = (NOBODY, t)
        for j, o in enumerate(things):                # things the lidar found, not named yet (a box, the tower, a leg)
            objs[f'u{j}'] = dict(xy=W(o['xy']), t=rt(o), cls=None, err=.03, state='floor', tries=o.get('tries', 0))
        robots, units, mine = {}, [], {}
        for mu in live:                               # (a unit stands where its first module in H, C, A order stands)
            ms = [NAMES[r] for r in mu.members]
            for i, r in enumerate(ms):
                p = mu.loc.pose if i == 0 else _compose(mu.loc.pose, mu.loc.rel[i])
                robots[r] = (*W(p[:2]), p[2] + T[2])
            units.append(_letters(ms));mine[units[-1][0]] = (mu, units[-1])
        met = getattr(getattr(team, 'link', None), 'contact', {})
        heard = {}
        for d in met.values():                        # the other sets where last met (their message then, world frame)
            for v in d['units']:
                ms = [NAMES[r] for r in v['members']]
                for r, xy in zip(ms, v['robots']):
                    robots[r] = (*xy, 0.);heard[r] = (xy, max(0., d['t'] - self.t0), self.sys.utype(_letters(ms)))
                units.append(_letters(ms))
        for tr in self.L['units']:                    # never met: where they started
            if tr[0].split(':')[0] != self.fam and not any(r in robots for r in tr):
                units.append(list(tr));robots.update({r: tuple(self.L['robots'][r]) for r in tr})
        lay = dict(self.L, robots=robots, units=units, boxes=lay_boxes, segments=[], circles=[],
                   tower=W(tower['xy']) if tower is not None else (1e3, 1e3),            # (unknown: off the map)
                   ring=self._own_ring(at or live[0], tower) if tower is not None else {'2': [True] * ring.N, '3': [True] * ring.N})
        env = sim.Env(self.sys, lay, seed=0, horizon=7200., comm_range=self.radio, share_plans=True, reconfig='primitive')
        env.t, env.n_objects = t, kb.n
        env.grid.static = env.grid.static | occ       # (the arena's walls and the tower as the fast simulator has them, its map)
        k = sim.Knowledge(occ.shape)
        k.occ, k.looked, k.dead, k.objs, k.claims = occ, looked, dead, objs, claims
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
        start = {f: tuple(self.L['robots'][f'{f}:H'][:2]) for f in {r.split(':')[0] for r in self.L['robots']}}
        env.rally_point = lambda uid: start[uid.split(':')[0]]       # (the sets' starts: their agreed meeting points)
        for lead in mine:
            u = env.units[lead];u.know = k.copy()
            u.cargo = [i for i, o in idx.items() if carried.get(id(o)) == lead]
        return env, idx


def _compose(a, b):
    from mascot_mission.localize import compose
    return compose(a, b)


class Staged:
    """The staged model on one set's mission (install: its hooks on every unit, now and as m2 makes them). choose: the
    composition chooser for m2.run_planned. log: every decision (its features, for the torch replay of G3)."""

    def __init__(self, team, npz, layout, head='head', radio=math.inf, radius=None, T=(0., 0., 0.)):
        b = staged_mj.plugins(npz)
        self.chooser, self.explorer, self.allocator = b['chooser'], b['explorer'], b['allocator']
        self.team, self.npz, self.mirror = team, str(npz), OwnMirror(layout, T, head, radio, radius)
        self.plans, self.log, self._sweep = {}, [], {}
        self.lock = threading.Lock()                  # (the units of a split set decide in their own threads: one decision at
        #                                               a time, never held while a unit moves)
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

    @staticmethod
    def uid(m):
        return _letters([NAMES[r] for r in m.members])[0]

    @staticmethod
    def ut(m):
        return ''.join(r[-1] for r in _letters([NAMES[r] for r in m.members]))

    def _note(self, kind, unit, names, j, S, C, t0, **kw):
        self.log.append(dict(kind=kind, t=round(max(u.train.now() for u in self.team.live) - self.mirror.t0, 1), unit=unit,
                             names=names, j=j, S=S, C=C, ms=round((time.perf_counter() - t0) * 1e3, 1), **kw))
        if getattr(self, 'path', None):               # saved as they are taken (11-14): a trial stops the mission node
            self.save(self.path)                      # the moment its judge is content, before the node's own save

    # ---- composition (m2.run_planned's choose)
    def choose(self, snap):
        with self.lock:
            return self._choose(snap)

    def _choose(self, snap):
        t0 = time.perf_counter()
        env, _ = self.mirror.build(self.team)
        uid = next(u for u, w in env.units.items() if self.mirror.head in w.members)
        now = snap.team if snap.team in planned.FORMS else 'HA+C'
        opts = list(planned.NEXT[now])                # (what run_planned can change to from now)
        if now == 'H+C+A' and all_found(env, env.units[uid]):
            opts = ['HCA', 'HA+C']                    # (the search apart over: the three again or H-A + C)
        rec = {}
        self.chooser.rec = lambda env_, uid_, now_, names, S, C: rec.update(names=names, S=S, C=C)
        want = self.chooser(env, uid, now, opts)
        self._note('comp', uid, rec['names'], rec['names'].index(want), rec['S'], rec['C'], t0, stay=now in opts)
        return want

    # ---- exploration (Mission.sweep_step)
    def sweep_step(self, m, sweep, mine=True, small=True):
        key = (m.train.now(), len(m.log))             # (B0 asks twice at one moment, its part then all: one decision)
        if self._sweep.get(id(m), (None,))[0] != key:
            with self.lock:
                t0 = time.perf_counter();c = None
                env, _ = self.mirror.build(self.team, at=m);uid = self.uid(m)
                cands = [x for x in env.candidates(uid) if x['kind'] == 'EXPLORE']
                if cands:
                    rec = {}
                    self.explorer.rec = lambda env_, uid_, cs, S, C: rec.update(S=S, C=C)
                    c = self.explorer(env, uid, cands);j = next(i for i, x in enumerate(cands) if x is c)
                    self._note('explore', uid, [list(x['block']) for x in cands], j, rec.get('S'), rec.get('C'), t0)
                    c = None if j == 0 else dict(c, entry=self.log[-1])   # (its log entry: _look notes if it got there)
            self._sweep[id(m)] = (key, c)
        c = self._sweep[id(m)][1]
        if c is None:
            return sweep(mine=mine, small=small)      # (the first offered: B0's own sweep)
        del self._sweep[id(m)]
        return self._look(m, c, lambda: sweep(mine=mine, small=small))

    def _look(self, m, c, sweep=None):
        """Go where HEAD's camera sees the block's middle and look (B0's sweep goes and looks so: its stand, its tries).
        No way to such a place (11-14, MuJoCo two sets: a block 4.6 m off, the floor round it mostly unseen yet, no state
        the three-module body stands free in): B0's own sweep, as for the first offered -- False would tell B0 that no
        floor is left to look at, and the set's mission ended 6 s after its start ('stuck: boxes not found')."""
        from mascot_mission.plan import facing_align, leaving, viewing
        xy = self.mirror.to_map(c['target'])
        res = m.nav.go(None, None, m.objects, update=lambda: (leaving(viewing(xy, apart_deg=0.)), facing_align(xy, m.body)))
        if res['ok']:
            if res['legs'] == 0:
                m.stand()
            m.aimed()
            m.progress()
        self.mirror.dead_blocks.add(tuple(c['block']))   # (what is still unseen there: out of sight from where it can stand)
        m.note('staged look', block=list(c['block']), ok=res['ok'], why=res['why'])
        if 'entry' in c:                              # (recorded with the decision: how many learned looks were reached)
            c['entry'].update(reached=bool(res['ok']), why=res['why'])
        return res['ok'] or (sweep is not None and sweep())

    # ---- skill use (Mission.decide of an empty carrier)
    def decide(self, m, decide):
        p = self.plans.get(id(m))
        if m.survey or self.ut(m) not in ('HCA', 'HA') or (p is None and m.carried):
            return decide()
        with self.lock:
            act = self._decide(m, p)
        if act == 'held':
            return self._held(m, decide)
        return decide() if act is None else act

    def _decide(self, m, p):
        """The carrier's next act on its trip plan; None: B0's decide; 'held': B0's with the cargo, looking on (_held)."""
        t0 = time.perf_counter()
        env, idx = self.mirror.build(self.team, at=m);uid = self.uid(m);u = env.units[uid]
        acq = {c['obj']: c for c in env.candidates(uid) if c['kind'] == 'ACQUIRE' and not c['claimed']
               and not (u.cargo and env.ring and not ring.bundle_ok(env, u, c['obj']))}
        if p is None:
            if not acq:
                return None
            opts = planned.alloc_cands(env, u, list(acq.values()))
            c = self.allocator(env, uid, opts);j = 0 if c is None else next(i for i, x in enumerate(opts) if x is c)
            S, C = A.feats(env, uid, opts)
            self._note('alloc', uid, [None] + [[idx[o]['id'] for o in x['boxes']] + (['hold'] if x['hold'] else []) for x in opts[1:]],
                       j, S, C, t0)
            if c is None:
                return None
            p = self.plans[id(m)] = dict(boxes=[idx[o] for o in c['boxes']], hold=c['hold'])
        inv = {id(o): i for i, o in idx.items()};b = p['boxes']
        while b and inv.get(id(b[0])) not in acq:     # (loaded, or no longer offered: off the plan)
            b.pop(0)
        if b:
            box = b[0]
            return lambda: m.load(box)
        if p['hold'] and m.carried and m.train.now() - p.setdefault('t0', m.train.now()) < planned.HOLD_S:
            return 'held'
        del self.plans[id(m)]
        tower = m.kb.tower()
        if m.carried and tower is not None and not tower.get('skip'):
            return lambda: m.deliver(tower)
        return None

    @staticmethod
    def _held(m, decide):
        """A held trip: B0's decision with the cargo, looking on for a box to ride along as a lone train does
        (Mission.carry_on without 'no other unit', the fast simulator's _greedy(carry_on=True)): only for this call."""
        from mascot_mission.sim2d import BOX_LEN

        def carry_on(found):
            if m.one_per_trip or found >= m.kb.n:
                return False
            if m.body.passage - sum(BOX_LEN[o['tier']] for o in m.carried) < BOX_LEN[2] - 1e-9:
                return False
            tower = m.kb.tower()
            return tower is not None and m.bundle_ok(tower)
        m.carry_on = carry_on
        try:
            return decide()
        finally:
            del m.carry_on

    def save(self, path):
        """The decisions (features and choices: G3's replay with torch) and the plug-ins' counts."""
        def arr(key):
            out = np.empty(len(self.log), object)
            for i, x in enumerate(self.log):
                out[i] = np.zeros(0, np.float32) if x[key] is None else np.asarray(x[key])
            return out
        meta = [{k: v for k, v in x.items() if k not in ('S', 'C')} for x in self.log]
        part = f'{path}.part.npz'                      # (whole, then in place: the node may be stopped at any moment)
        np.savez(part, S=arr('S'), C=arr('C'), meta=np.array(json.dumps(dict(npz=self.npz, decisions=meta), default=str)))
        os.replace(part, path)


def run_2d(w, seed, npz=None, radius=.5, limit=3600., save=None, log=False):
    """One mission in the 2D world as m2.run_m2_2d runs B0 (planned; bundles allowed, as the MuJoCo node): with npz,
    the staged model deciding (its mirror on the world's mission inputs only); else B0. Returns run_m2_2d's dict
    without its live objects (log: with its notes), + the decisions (kind, choice, latency) and their counts."""
    import worlds
    worlds._setup()
    from mascot_mission import m2
    keep, st = m2.run_planned, []

    def run_planned(team, m, choose, estimate=None):
        s = Staged(team, npz, worlds.from_world(w), 'head', radius=radius);st.append(s)
        return keep(team, m, s.choose, estimate)
    if npz is not None:
        m2.run_planned = run_planned
    try:
        out = m2.run_m2_2d(w, seed, planned=True, limit=limit, radius=radius, one_per_trip=False)
    finally:
        m2.run_planned = keep
    for k in ('team', 'arena', 'docks') + (() if log else ('log',)):
        out.pop(k, None)
    if st:
        s = st[0]
        if save:
            s.save(save)
        out['decisions'] = [dict(kind=x['kind'], t=x['t'], unit=x['unit'], n=len(x['names']), j=x['j'], ms=x['ms']) for x in s.log]
    return out


def world_of(path, li):
    """The world of a fast-simulator layout, regenerated as its generator made it (mission_node trials.sets_world, no
    ROS) and checked to be that layout; robots named for the mission code (M1:H -> head)."""
    import worlds
    worlds._setup()
    import world_adapter
    d = json.loads(Path(path).read_text());lay = d['layouts'][li]
    w, _ = world_adapter.generate(lay['world_seed'], len(lay['boxes']), ('HCA',) * len(lay['units']), curriculum=True,
                                  loadable=True, size=tuple(d['size']))
    if len(w['boxes']) != len(lay['boxes']) or any(math.dist((b['x'], b['y']), (c['x'], c['y'])) > 1e-6 for b, c in zip(w['boxes'], lay['boxes'])):
        raise RuntimeError(f'layout {li}: its world regenerated differs')
    w['robots'] = {ROS[u]: r for u, r in w['robots'].items()}
    w['seed'], w['delivery_radius'] = lay['seed'], float(lay.get('delivery_radius', .5))
    return w


DEV1 = HERE / 'layouts/dev_w1set_6to9.json'


def _g2(a):
    li, who = a
    w = world_of(DEV1, li);t0 = time.time()
    npz = OUT / f'staged_r{li % 3}.npz' if who == 'staged' else None
    try:
        r = run_2d(w, w['seed'], npz, radius=w['delivery_radius'], save=OUT / f'g2_w{li}.npz' if npz else None)
    except Exception as e:                            # (a crash is a result: reported, not hidden)
        import traceback
        return dict(li=li, who=who, ok=False, why='CRASH ' + repr(e), tb=traceback.format_exc()[-2500:], t=None, danger=[], cpu=time.time() - t0)
    return dict(li=li, who=who, cpu=round(time.time() - t0, 1), **{k: r.get(k) for k in ('ok', 'why', 't', 'delivered', 'n', 'danger', 'split', 'decisions')})


def g2(n, procs=3):
    """G2 (research log 8.68): dev 1-set worlds 0..n-1 in the 2D world, the staged model (replicate = world mod 3) and
    B0 (planned, compose.choose): dangers 0, success >= B0, paired mean time <= B0 + 5 %, every plug-in chooses other
    than B0 at least once, decision latency p95 <= 0.5 s."""
    from multiprocessing import Pool
    with Pool(procs) as p:
        R = p.map(_g2, [(li, who) for li in range(n) for who in ('staged', 'B0')], chunksize=1)
    json.dump(R, open(OUT / f'g2_{n}.json', 'w'), default=str)
    for li in range(n):
        s, b = [next(r for r in R if r['li'] == li and r['who'] == w_) for w_ in ('staged', 'B0')]
        kinds = {}
        for d in s.get('decisions') or ():
            kinds.setdefault(d['kind'], [0, 0])[0] += 1;kinds[d['kind']][1] += d['j'] != 0
        print(f"world {li}: staged ok {s['ok']} t {s['t']} ({s.get('delivered')}/{s.get('n')}, {str(s['why'])[:50]}, danger {s['danger']}, "
              f"split {s.get('split')}, decisions (n, other than B0) {kinds}, cpu {s['cpu']} s) | B0 ok {b['ok']} t {b['t']} "
              f"({b.get('delivered')}/{b.get('n')}, {str(b['why'])[:40]}, danger {b['danger']}, cpu {b['cpu']} s)")
        if 'tb' in s:
            print(s['tb'])
    ok = [r for r in R if r['who'] == 'staged'];bo = [r for r in R if r['who'] == 'B0']
    both = [li for li in range(n) if all(r['ok'] for r in R if r['li'] == li)]
    ms = [d['ms'] for r in ok for d in r.get('decisions') or ()]
    dev = {k: sum(d['j'] != 0 for r in ok for d in r.get('decisions') or () if d['kind'] == k) for k in ('comp', 'explore', 'alloc')}
    ts, tb = [next(r['t'] for r in ok if r['li'] == li) for li in both], [next(r['t'] for r in bo if r['li'] == li) for li in both]
    print(f"G2: dangers staged {sum(bool(r['danger']) for r in ok)}, B0 {sum(bool(r['danger']) for r in bo)}; success staged "
          f"{sum(bool(r['ok']) for r in ok)}/{n}, B0 {sum(bool(r['ok']) for r in bo)}/{n}; both ok {len(both)}: mean "
          f"{np.mean(ts) if ts else float('nan'):.1f} vs {np.mean(tb) if tb else float('nan'):.1f} s "
          f"({(np.mean(ts) / np.mean(tb) - 1) * 100 if ts else float('nan'):+.1f} %); choices other than B0 {dev}; latency "
          f"p50 {np.percentile(ms, 50) if ms else float('nan'):.0f} p95 {np.percentile(ms, 95) if ms else float('nan'):.0f} ms over {len(ms)}")


def g1c(li=0):
    """G1c: a mirror reads only its layout's mission inputs. One 2D mission of the staged model; at each decision a
    second mirror, built on the layout with its truth scrambled (boxes, tower, walls, furniture, the tower's room,
    load approaches, suspects moved or emptied), must give the same features and choice."""
    import worlds
    w = world_of(DEV1, li);worlds._setup()
    from mascot_mission import m2
    keep, bad, n = m2.run_planned, [], [0]

    def scrambled(lay):
        rng = np.random.default_rng(1);L = copy.deepcopy(lay)
        L['boxes'] = [dict(b, x=-b['x'], y=float(rng.uniform(-1, 1)), tier=3) for b in L['boxes']];L['tower'] = (9., 9.)
        L['segments'], L['circles'], L['suspects'] = [[0., 0., 1., 1.]], [[.5, .5, .3]], [(0., 0.)]
        L['ring'] = {'2': [False] * 72, '3': [False] * 72};L['approach'] = {'2': [[0.]] * 99, '3': [[0.]] * 99}
        return L

    def run_planned(team, m, choose, estimate=None):
        lay = worlds.from_world(w);s = Staged(team, OUT / 'staged_r0.npz', lay, 'head', radius=w['delivery_radius'])
        twin = OwnMirror(scrambled(lay), radius=w['delivery_radius'])
        build = s.mirror.build

        def checked(team_, at=None):
            env, idx = build(team_, at)
            twin.t0, twin.seen, twin.dead_blocks = s.mirror.t0, dict(s.mirror.seen), set(s.mirror.dead_blocks)
            e2, _ = twin.build(team_, at);n[0] += 1
            for uid in [u for u in env.units if u.startswith('M1:')]:
                a, b = env.candidates(uid), e2.candidates(uid)
                if [x['kind'] for x in a] != [x['kind'] for x in b]:
                    bad.append((env.t, uid, 'candidates'));continue
                ex = [x for x in a if x['kind'] == 'EXPLORE'];ex2 = [x for x in b if x['kind'] == 'EXPLORE']
                if ex and not all(np.array_equal(p, q) for p, q in zip(staged_mj.X.task_feats2(env, uid, ex), staged_mj.X.task_feats2(e2, uid, ex2))):
                    bad.append((env.t, uid, 'explore features'))
            return env, idx
        s.mirror.build = checked
        return keep(team, m, s.choose, estimate)
    m2.run_planned = run_planned
    try:
        out = m2.run_m2_2d(w, w['seed'], planned=True, limit=3600., radius=w['delivery_radius'], one_per_trip=False)
    finally:
        m2.run_planned = keep
    print(f"G1c world {li}: {n[0]} mirrors twinned, {len(bad)} differ {bad[:5]}; mission ok {out['ok']} t {out['t']}  "
          f"{'PASS' if n[0] and not bad else 'FAIL'}")


def replay(paths):
    """G3's check: every decision a run saved (Staged.save), its features through the torch heads as the final test
    loaded them (joint_rpi.load_comp, explore_rpi.load: staged_mj.CK), picked as the plug-ins pick: the same choice."""
    import re
    import torch
    import explore_rpi as E
    import joint_rpi as J
    ok = True
    for p in paths:
        z = np.load(p, allow_pickle=True);meta = json.loads(str(z['meta']));r = int(re.search(r'staged_r(\d)', meta['npz']).group(1))
        heads = dict(comp=J.load_comp(staged_mj.CK[0].format(r=r)),
                     **{k: E.load(','.join(c.format(r=r, f=f) for f in range(3))) for k, c in (('explore', staged_mj.CK[1]), ('alloc', staged_mj.CK[2]))})
        n, same, one = {}, {}, 0
        for S, C, d in zip(z['S'], z['C'], meta['decisions']):
            if not len(S):
                one += 1;continue                     # (one candidate: nothing to choose)
            k = d['kind'];h = heads[k]
            with torch.no_grad():
                q = h(torch.from_numpy(np.asarray(S, np.float32))[None], torch.from_numpy(np.asarray(C, np.float32)[:, :h.cd])[None])[0].numpy()
            if k == 'comp' and not d['stay']:
                q = q.astype(float);q[0] = -np.inf    # (staying not an option: HeadChooser masks it)
            n[k] = n.get(k, 0) + 1;same[k] = same.get(k, 0) + int(staged_mj.PICK[k](q) == d['j'])
        good = same == n;ok &= good
        print(f"replay {p}: replicate {r}; same choice " + ', '.join(f'{k} {same[k]}/{n[k]}' for k in n) + f"; {one} with one candidate  {'PASS' if good else 'FAIL'}")
    return ok


if __name__ == '__main__':
    os.environ.update(staged_mj.SETTINGS)
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'g2':
        g2(int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 3)
    elif cmd == 'g1c':
        g1c(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
    elif cmd == 'replay':
        sys.exit(0 if replay(sys.argv[2:]) else 1)
    else:
        sys.exit(__doc__)
