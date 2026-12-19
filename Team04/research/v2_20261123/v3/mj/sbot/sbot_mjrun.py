"""v3: the homogeneous s-bot (v2 P7: identical robots R1-R3, units R, RR, RRR) run in MuJoCo, MuJoCo being the world.
v1's S7 (research/sbot_v2/sbot_mjenv.py = sbot_20261119's, research log 8.87) moved onto the v2 environment model
(sbot_v2/sbot_env.Env) and the v3 decision code. The frozen files are imported unchanged; this file is S7's MjEnv with
what identical robots and v2 needed changed (everything else -- sensing by MuJoCo rays, skill timing and outcomes from
the bodies, approach speeds, S7b's four executor fixes, sbot_mj.Phys bodies and drive -- is S7's, line for line):
  chain order   S7 kept a physical chain order apart from the member list (H-A-C, so that v1's split H-A + C opened its
                tail) and cut a split by letters. v2 keeps the members in chain order and cuts by position (sim.Env: the
                front len(a) robots stay, the rest is the back part; a coupling gives the leader's members, then the
                follower's): here the physical chain IS the member list, and a split is cut by position, never by name.
                mj['chain_order_mismatch'] counts any unit whose chain differs from its member list (expected 0).
  team idle     sim.Env.advance (v2) ends a mission whose team can do nothing more ('team idle (objects left)'); S7's
                copy of advance predates it and gets it here.
  lidar sweep   v2's seen share counts floor swept by the infrared (Knowledge.swept, review fix C1): MuJoCo's rays sweep
                it here, each ray up to its first hit within range, once per scan (S7 entered only the hit cells).
  state log     replaces S7's recorder: physics time and qpos every 0.1 s, and when they change the units, the objects'
                states and the welds; the mission layer's events and the composition decisions (STATE_LOG.md). The
                renderer (v3/mj/mj_video.py) draws from it.
  decisions     as checks/test_v2.one: a rule from dev_map.chooser('sbot', arm, par), a learned arm from joint_rpi.base
                (composition head; exploration and allocation fits if given), in sbot_planned.SPlanned; the composition
                chooser wrapped in test_v2.Rec (records each call, answers unchanged). Time limit sbot_env.HORIZON 4800 s.
  v3 (11-29)    --v3 R: the v3 learned policy of replicate R exactly as the v3 test builds L<R> (v3/test_v3.py: v3_spec's
                composition head, exploration and allocation fits; guarded_base's CarrySupport with the bound from that
                replicate's allocation records, v3/support.py); rows carry carry_beyond. --arm named: the v3 per-condition
                selected rule (results/v3/sbot_named.json, K2's and H1apart's setting from sbot_{k2,apart}_selected.json,
                as test_v2.run reads them under test_v3).
  found (11-29)  the state log's events also hold, per unit, [t, uid, 'found', o] when its own camera first names object o
                (or 'goal') and [t, uid, 'heard', o] when a contact's merge first gives it a named record of o. Logging only:
                kept apart from the mission layer's log (env.log is not touched) and merged into the JSON's events at write.

Run from research/fastsim_v2 with /home/leesg17/mascot_work/venv-learn/bin/python -B and FASTSIM_SENSE=sbot
FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1:
  python -B ../v2_20261123/v3/mj/sbot/sbot_mjrun.py --sets N --li I --radio inf|1|2|3 --arm NAME [--par JSON]
      [--comp HEAD.pt [--explore F0,F1,F2] [--alloc F0,F1,F2] | --v3 R] [--seed 0] [--horizon 4800] [--world LAYOUTS.json]
      [--out DIR] [--fast]
  --world  a layouts file (default layouts/v2_dev_<N>set.json; MuJoCo analysis worlds p9/worlds/v2mj_<n>set.json)
  --arm    a rule (dev_map's s-bot arms: H1none, H1split, H1apart [theta], K2 [par], P0, S1, ...; --par its parameters
           as a JSON list; 'named': the v3 selected rule of the condition) or, with --comp, the name of a learned arm
  --v3 R   the v3 learned policy, replicate R (--arm defaults to L<R>)
  --fast   the same mission in the fast simulator (its prediction; no state log)
  Writes DIR/rows.jsonl (one row per mission) and the state log DIR/<stem>.json + DIR/<stem>.npz.
"""
import argparse
import collections
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE.parents[3]                                    # research/
FAST, SBOT = RES / 'fastsim_v2', RES / 'sbot_v2'
for _p in (RES / 'v2_20261123/checks', FAST / 'diag', FAST, SBOT, RES / 'v2_20261123/v3'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
import sbot_env  # noqa: E402
import sim  # noqa: E402
import sbot_mj as M  # noqa: E402
from sbot_mj import CHUNK, TOL, P, Phys, _wrap  # noqa: E402

CODE = hashlib.sha1(Path(__file__).read_bytes()).hexdigest()[:8]
CAM_Z = .10                          # sight-line height: walls, obstacles (0.3 m) and legs block it
STATIC = np.array([0, 1, 0, 0, 0, 0], np.uint8)          # geom group of what blocks sight (set in MjEnv.__init__)
PHYS_KINDS = ('travel', 'acquire', 'couple')
ACQ_TIMEOUT, CPL_TIMEOUT, STUCK_S = 90., 60., 600.
V_FAR, V_NEAR, NEAR = .065, .0325, .20                   # B5 approach speeds and where the slower one starts
RAYS = 72                                                # as sbot_env (every 5 degrees)


class MjEnv(sbot_env.Env):
    def __init__(self, system, layout, seed=0, log=False, **kw):
        self.ph = None;self.found_log = []
        super().__init__(system, layout, seed=seed, **kw)
        self.tick_hook = None            # (B's camera hook: here the camera runs inside advance, after the physics)
        self.phys = {u.uid: list(u.members) for u in self.units.values()}   # (v3: the chain order is the member list)
        self.names = sorted(m for u in self.units.values() for m in u.members);self.k = {m: i for i, m in enumerate(self.names)}
        rob = [None] * len(self.names)
        for uid, order in self.phys.items():
            u = self.units[uid];c, s = math.cos(u.th), math.sin(u.th)
            for j, m in enumerate(order):
                rob[self.k[m]] = (u.x - j * P['pitch'] * c, u.y - j * P['pitch'] * s, u.th, int(m.split(':')[0][1:]) - 1)
        L = layout
        self.scene = (L['arena'], L['segments'], L['circles'], self.goal_xy, [(o['xy'][0], o['xy'][1], o['cls']) for o in self.objects], rob)
        self.ph = Phys(*self.scene)
        for g in self.ph.static:
            self.ph.m.geom_group[g] = 1
        for order in self.phys.values():
            for a, b in zip(order, order[1:]):
                self.ph.weld(self.k[a], self.k[b])
        self.grid.visible = self._visible
        self.held = {};self.sk = {};self.tr = {};self.hold = {};self._force = {};self.seen_log = len(self.log)
        self.ostate = [o['state'] for o in self.objects];self.fail = None;self.deliv = {}
        self.mj = collections.Counter();self.still = np.zeros(len(self.names));self.ov = set()
        self._sync_poses();self._sense_all(self)                       # the first look
        self.slog = StateLog(self) if log else None
        if self.slog:
            self.slog.frame();self.slog.tick()

    # ------------------------------------------------------------------ sensing in MuJoCo
    def _rays(self, x, y, ang, R):
        ang = np.atleast_1d(np.asarray(ang, float));n = len(ang);vec = np.zeros((n, 3));vec[:, 0] = np.cos(ang);vec[:, 1] = np.sin(ang)
        gid = np.zeros(n, np.int32);dist = np.zeros(n)
        mujoco.mj_multiRay(self.ph.m, self.ph.d, np.array([x, y, CAM_Z]), vec.ravel(), STATIC, 1, -1, gid, dist, None, n, float(R))
        return np.where(dist < 0, np.inf, dist)

    def _visible(self, a, b):
        d = math.dist(a, b)
        return d < .05 or self._rays(a[0], a[1], math.atan2(b[1] - a[1], b[0] - a[0]), d)[0] >= d - .05

    def view(self, x, y, th):
        """sbot_env.Env.view: rays all around, each to the first wall, obstacle or leg (a MuJoCo sight line)."""
        if self.ph is None:
            return super().view(x, y, th)
        R = self.sys.s['sensing']['camera_range_m'];g = self.grid
        A = np.linspace(0., 2 * math.pi, RAYS, endpoint=False);hit = self._rays(x, y, A, R + g.cell)
        D = np.append(np.arange(0., R, g.cell / 4), R)
        i0, j0 = g.cell_of(x - R, y - R);i1, j1 = g.cell_of(x + R, y + R);m = np.zeros((i1 - i0 + 1, j1 - j0 + 1), bool)
        I = np.clip(((x + D[None] * np.cos(A)[:, None] + g.sx / 2) / g.cell).astype(int), 0, g.nx - 1)
        J = np.clip(((y + D[None] * np.sin(A)[:, None] + g.sy / 2) / g.cell).astype(int), 0, g.ny - 1)
        keep = D[None] < hit[:, None]
        m[np.clip(I[keep] - i0, 0, m.shape[0] - 1), np.clip(J[keep] - j0, 0, m.shape[1] - 1)] = True
        m &= np.hypot(g.X[i0:i1 + 1, j0:j1 + 1] - x, g.Y[i0:i1 + 1, j0:j1 + 1] - y) <= R
        return (slice(i0, i1 + 1), slice(j0, j1 + 1)), m

    def _sees(self, x, y, th, p, shade, R, half, key=('see',)):
        """sbot_env.Env._sees with the sight line cast in MuJoCo (the last 0.15 m, 0.25 m for the goal, not tested)."""
        if self.ph is None:
            return super()._sees(x, y, th, p, shade, R, half, key)
        d = math.dist((x, y), p);cr = self.sys.s['sensing'].get('class_range_m')
        if cr and len(key) > 2:
            R = cr['goal'] if key[2] == 'goal' else cr[str(self.objects[key[2]]['cls'])]
        if d > R or self._rand(*key) >= self.sys.s['sensing']['p_detect']:
            return False
        skip = .25 if len(key) > 2 and key[2] == 'goal' else .15
        if d <= skip:
            return True
        a = math.atan2(p[1] - y, p[0] - x);n = np.array([-math.sin(a), math.cos(a)]) * .08   # (seen if any of its centre and two
        for q in (np.asarray(p, float), p + n, p - n):                                       #  rim points is: a thin leg hides a
            dq = math.dist((x, y), q)                                                         #  sliver of a 20 cm object, S7 dev)
            if self._rays(x, y, math.atan2(q[1] - y, q[0] - x), dq)[0] >= dq - skip:
                return True
        return False

    def scan_occ(self, u, x, y):
        """Infrared: on each ray the first wall, obstacle or leg within range (a MuJoCo ray) enters the unit's map at the
        cells of the arena's 0.1 m map near the hit (as in the fast simulator, the unit's map holds the cells the path
        planner holds: a leg between cell centres, which that map leaves out, is left to the reflex; entering it made a
        unit's own map wall it in, S7 dev)."""
        R = self.sys.s['sensing'].get('lidar_range_m', 0.)
        if R <= 0. or self.ph is None:
            return super().scan_occ(u, x, y)
        A = np.linspace(0., 2 * math.pi, RAYS, endpoint=False);hit = self._rays(x, y, A, R);ok = np.isfinite(hit)
        g = self.grid;D = np.arange(0., R, g.cell / 4)       # (v3: the floor each ray sweeps before its hit, once per scan:
        I = np.clip(((x + D[None] * np.cos(A)[:, None] + g.sx / 2) / g.cell).astype(int), 0, g.nx - 1)   # sim.Env.scan_occ's
        J = np.clip(((y + D[None] * np.sin(A)[:, None] + g.sy / 2) / g.cell).astype(int), 0, g.ny - 1)   # Knowledge.swept, C1)
        keep = D[None] < hit[:, None];sw = u.know.swept;sw[I[keep], J[keep]] = np.minimum(sw[I[keep], J[keep]] + 1, sim.LIDAR_HITS)
        if ok.any():
            k = u.know;new = False;g = self.grid
            for a_, h in zip(A[ok], hit[ok]):
                for dd in (0., g.cell / 2, g.cell):          # (the hit cell or the next ones along the ray)
                    i, j = g.cell_of(x + (h + dd) * math.cos(a_), y + (h + dd) * math.sin(a_))
                    if g.static[i, j]:
                        if not k.occ[i, j]:
                            k.occ[i, j] = True;new = True
                        break
            k.occ_ver += new

    def _sense_all(self, env):
        if self.ph is not None:
            super()._sense_all(env)

    # ------------------------------------------------------------------ the state log's found / heard events (reads only)
    @staticmethod
    def _named(u):
        k = u.know
        return {o for o, r in k.objs.items() if isinstance(o, int) and r['cls'] is not None} | ({'goal'} if k.goal is not None else set())

    def _log_new(self, before, what):
        for uid, u in self.units.items():
            for o in sorted(self._named(u) - before.get(uid, set()), key=str):
                self.found_log.append([round(self.t, 1), uid, what, o])

    def _look(self, u, dir_to):
        before = {u.uid: self._named(u)};found = super()._look(u, dir_to)
        if self.ph is not None:
            for o in sorted(self._named(u) - before[u.uid], key=str):
                self.found_log.append([round(self.t, 1), u.uid, 'found', o])
        return found

    def _contacts(self):
        before = {uid: self._named(u) for uid, u in self.units.items()};super()._contacts();self._log_new(before, 'heard')

    def _contact(self, u, v, r=None):
        """Radio (or the meeting range): any two members within r, at their MuJoCo positions."""
        if self.ph is None:
            return super()._contact(u, v, r)
        r = self.r_comm if r is None else r
        if math.isinf(r):
            return True
        xy = self.ph.xy()
        return min(math.dist(xy[self.k[a]], xy[self.k[b]]) for a in u.members for b in v.members) <= r

    def _rand(self, *key):
        return self._force.pop(key) if key in self._force else super()._rand(*key)

    def _settle(self, u):
        self._sync_unit(u);super()._settle(u)          # (from where the new unit really is)

    # ------------------------------------------------------------------ MuJoCo -> the mission layer
    def _sync_unit(self, u):
        xy = self.ph.xy();q = self.ph.d.qpos;o = self.phys.get(u.uid)
        if o is None:
            return
        f = self.k[o[0]];u.x, u.y = float(xy[f, 0]), float(xy[f, 1])
        if len(o) > 1:
            v = xy[f] - xy[self.k[o[1]]];u.th = math.atan2(v[1], v[0])
        else:
            u.th = float(_wrap(q[self.ph.qa[f] + 2] + q[self.ph.qa[f] + 3]))     # (its gripper's heading)

    def _sync_poses(self):
        for u in self.units.values():
            self._sync_unit(u)
        moved = False
        fp = self.sys.s.get('footprints', {})
        for o, ob in enumerate(self.objects):
            if ob['state'] == 'floor':
                p = tuple(float(v) for v in self.ph.oxy(o))
                if math.dist(p, ob['xy']) > .02:
                    ob['xy'] = p;moved = True
                    self._masks[o] = self.grid.mask([sim._seg(p, self.L['boxes'][o].get('yaw', 0.), fp.get('upright_m', .05))])
        if moved:
            self._update_map()

    def _sync_events(self):
        """The mission layer's couplings and splits into the physical chain order; delivered objects to the nest."""
        uid_of = {frozenset(u.members): u.uid for u in self.units.values()}
        for t, uid, what, arg in self.log[self.seen_log:]:
            if what == 'DECOUPLED':
                whole = self.phys.pop(uid);front, back = whole[:len(arg[0])], whole[len(arg[0]):]   # (v3: by position, as sim.Env)
                if self.ph.welded(self.k[front[-1]], self.k[back[0]]):
                    self.ph.unweld(self.k[front[-1]], self.k[back[0]])
                for part in (front, back):
                    self.phys[uid_of.get(frozenset(part), part[0])] = part
        self.seen_log = len(self.log)
        for uid, v in {u.uid: set(u.members) for u in self.units.values()}.items():
            if uid not in self.phys or set(self.phys[uid]) != v:
                lead = self.phys.pop(uid);fol = [self.phys.pop(j) for j in list(self.phys) if set(self.phys[j]) <= v and j != uid]
                assert len(fol) == 1, (uid, v, lead, fol)
                a, b = self.k[lead[-1]], self.k[fol[0][0]]
                if not self.ph.welded(a, b):
                    self.mj['couple_unwelded'] += 1;self.ph.weld(a, b)
                self.phys[uid] = lead + fol[0]
        self.mj['chain_order_mismatch'] += sum(self.phys[u.uid] != list(u.members) for u in self.units.values())
        for o, ob in enumerate(self.objects):
            if ob['state'] != self.ostate[o]:
                if ob['state'] == 'delivered' and o in self.held:
                    self.ph.unweld(self.held.pop(o), o, True)
                    self.deliv[o] = float(np.hypot(*(self.ph.oxy(o) - np.array(self.goal_xy))));self.ph.collect(o)
                if ob['state'] == 'aboard' and o not in self.held:
                    self.mj['aboard_unheld'] += 1
                self.ostate[o] = ob['state']

    # ------------------------------------------------------------------ the bodies execute the phases
    def _members(self, u):
        return [self.k[m] for m in self.phys[u.uid]]

    def _cap(self, u, cls=None):
        cs = [self.objects[o]['cls'] for o in u.cargo] + ([cls] if cls else [])
        return P['v_free'] * self.sys.s['transport']['frac'][str(max(cs))][str(u.n)] if cs else P['v_track']

    def _shape(self, u, lead_xy):
        xy = self.ph.xy();ks = self._members(u);f = xy[ks[0]]
        return {i: np.asarray(lead_xy) + xy[i] - f for i in ks}

    def _targets(self, dt):
        ph = self.ph;xy = ph.xy();A, B = xy.copy(), xy.copy();ph.aim[:] = np.nan
        busy = set()
        for u in self.units.values():
            ks = self._members(u);ph.F[ks] = P['force'][min(u.n, 3)];ph.vcap[ks] = self._cap(u);ph.head[ks] = u.th
            p0 = u.phases[0] if u.phases else None;kind = p0['kind'] if p0 else None
            if kind == 'travel' and u.motion:
                tr = self.tr.get(u.uid)
                if tr is None or tr['ph'] is not p0:
                    tr = self.tr[u.uid] = dict(ph=p0, tau=u.motion[0][0], end=u.motion[-1][1], t0=self.t, last=self.t)
                ref = np.array(u.pose_at(tr['tau'])[:2])
                if math.dist(xy[ks[0]], ref) < .10:          # (the reference waits for the body: a carrot on the path)
                    if tr['tau'] < tr['end']:
                        tr['last'] = self.t
                    tr['tau'] = min(tr['tau'] + dt, tr['end'])
                a, b = self._shape(u, ref), self._shape(u, u.pose_at(min(tr['tau'] + dt, tr['end']))[:2])
                for i in ks:
                    A[i], B[i] = a[i], b[i]
                busy.add(u.uid)
            elif kind == 'acquire':
                self._acquire(u, p0, A, B);busy.add(u.uid)
            elif kind == 'couple' and u.option and u.option.get('fol') == u.uid:
                self._couple(u, p0, A, B);busy.add(u.uid)
            elif kind == 'decouple':
                sk = self.sk.get(u.uid)
                if sk is None or sk['ph'] is not p0:
                    whole = self.phys[u.uid];na = len(u.option['into'][0]);front, back = whole[:na], whole[na:]   # (v3: by position)
                    fa, ba = self.k[front[-1]], self.k[back[0]];self.ph.unweld(fa, ba);v = xy[ba] - xy[fa];v = v / max(np.hypot(*v), 1e-9)
                    sk = self.sk[u.uid] = dict(kind='dec', ph=p0, hold={i: xy[i] + (.7 * P['pitch'] * v if self.names[i] in back else 0.) for i in ks})
                for i in ks:
                    A[i] = B[i] = sk['hold'][i]
                busy.add(u.uid)
            if u.uid not in busy:                            # standing (deciding, waiting, looking, releasing): holds still
                h = self.hold.get(u.uid)
                if h is None or h['ph'] is not p0 or set(h['xy']) != set(ks):
                    h = self.hold[u.uid] = dict(ph=p0, xy={i: xy[i].copy() for i in ks})
                for i in ks:
                    A[i] = B[i] = h['xy'][i]
            else:
                self.hold.pop(u.uid, None)
        ph.obst[:] = [ob['state'] == 'floor' and o not in self.held and not any(sk.get('obj') == o and sk['stage'] in ('approach', 'close')
                                                                              for sk in self.sk.values()) for o, ob in enumerate(self.objects)]
        ph.A, ph.B = ph.free(A), ph.free(B);ph.t0, ph.T = ph.d.time, dt

    def _approach(self, u, sk, g, face, A, B):
        """The front robot to the grip point g at the s-bot's approach speeds, its gripper facing `face`; a group turns as one
        about its front robot until that gripper faces it."""
        ph = self.ph;xy = ph.xy();ks = self._members(u);f = ks[0]
        if len(ks) == 1:
            A[f] = B[f] = g;ph.aim[f] = face
        else:
            D = _wrap(face - ph.d.qpos[ph.qa[f] + 2] - ph.d.qpos[ph.qa[f] + 3]);c, s = math.cos(D), math.sin(D)
            for i in ks:
                r = xy[i] - xy[f];A[i] = B[i] = g + np.array([c * r[0] - s * r[1], s * r[0] + c * r[1]])
        ph.vcap[ks] = V_FAR if math.dist(xy[f], g) > NEAR else V_NEAR

    def _barrier(self, f, o):
        """The gripper's optical barrier: the object's ring between the jaws (the tip at its rim, the object ahead)."""
        ph = self.ph;xy = ph.xy();q = ph.d.qpos;gam = q[ph.qa[f] + 2] + q[ph.qa[f] + 3];c = ph.oxy(o)
        tip = xy[f] + P['grip'] * np.array([math.cos(gam), math.sin(gam)]);ahead = abs(_wrap(math.atan2(*(c - xy[f])[::-1]) - gam))
        return abs(math.dist(tip, c) - P['r_obj']) <= .015 and ahead <= math.radians(20)

    def _acquire(self, u, p0, A, B):
        ph = self.ph;o = u.option['obj'];f = self._members(u)[0];sk = self.sk.get(u.uid)
        if sk is None or sk['ph'] is not p0:
            gone = self.objects[o]['state'] != 'floor' or o in self.held or math.dist((u.x, u.y), self.objects[o]['xy']) > \
                self.sys.s['acquire']['standoff_m'] + .45
            sk = self.sk[u.uid] = dict(kind='acq', ph=p0, obj=o, t0=self.t, stage='failed' if gone else 'approach', why='not there' if gone else None,
                                       push=0., tc=None)
            r = u.know.objs.get(o);c = np.array(r['xy'] if r else self.objects[o]['xy']);v = c - ph.xy()[f];sk['dir'] = v / max(np.hypot(*v), 1e-9)
            sk['sum'], sk['n'], sk['seen_t'] = c.copy(), 1, (r['t'] if r else self.t)
        if sk['stage'] in ('approach', 'close'):
            r = u.know.objs.get(o)                           # where it is seen: the mean of the sightings since the approach began
            if r is not None and r['state'] == 'floor' and r['t'] > sk['seen_t']:
                sk['seen_t'] = r['t'];sk['sum'] = sk['sum'] + np.array(r['xy']);sk['n'] += 1
            c = sk['sum'] / sk['n'];g = c - (P['r_obj'] + P['grip'] + sk['push']) * sk['dir']
            self._approach(u, sk, g, math.atan2(sk['dir'][1], sk['dir'][0]), A, B);sk['g'] = g
            if self.t - sk['t0'] > ACQ_TIMEOUT:
                sk['stage'], sk['why'] = 'failed', 'not held in time'
        elif sk['stage'] == 'held':
            for i in self._members(u):
                A[i] = B[i] = ph.xy()[i]

    def _couple(self, u, p0, A, B):
        ph = self.ph;xy = ph.xy();lead = self.units.get(u.option['lead']);f = self._members(u)[0];sk = self.sk.get(u.uid)
        if lead is None:
            return
        lo = self.phys[lead.uid];rear = self.k[lo[-1]];rxy = xy[rear]
        if sk is None or sk['ph'] is not p0:
            a0 = math.atan2(*(xy[f] - rxy)[::-1]);others = [i for i in range(len(xy)) if i not in (f, rear)];ang = a0
            for da in [0.] + [s * math.radians(15 * j) for j in range(1, 13) for s in (1, -1)]:   # any free side of its ring
                g = rxy + P['pitch'] * np.array([math.cos(a0 + da), math.sin(a0 + da)])
                if all(math.dist(g, xy[i]) >= .13 for i in others) and min(d.min() for _, d in ph._obstacles(g[None]) if d.size) >= .01:
                    ang = a0 + da;break
            sk = self.sk[u.uid] = dict(kind='cpl', ph=p0, lead=lead.uid, ang=ang, t0=self.t, stage='approach', tc=None)
        if sk['stage'] in ('approach', 'close'):
            g = rxy + P['pitch'] * np.array([math.cos(sk['ang']), math.sin(sk['ang'])]);sk['g'] = g;sk['rear'] = rear
            self._approach(u, sk, g, math.atan2(rxy[1] - g[1], rxy[0] - g[0]), A, B)
            if len(lo) == 1:
                ph.aim[rear] = sk['ang'] + math.pi           # (a single leader turns its gripper away from the follower)
            if self.t - sk['t0'] > CPL_TIMEOUT:
                sk['stage'] = 'failed'
        else:
            for i in self._members(u):
                A[i] = B[i] = xy[i]

    def _skills_step(self):
        ph = self.ph;xy = ph.xy();now = ph.d.time
        for uid, sk in list(self.sk.items()):
            u = self.units.get(uid)
            if u is None or sk['kind'] == 'dec' or sk['stage'] not in ('approach', 'close') or 'g' not in sk:
                continue
            f = self._members(u)[0]
            if sk['stage'] == 'approach' and math.dist(xy[f], sk['g']) < .01:
                if sk['kind'] == 'cpl' or self._barrier(f, sk['obj']):
                    sk['stage'], sk['tc'] = 'close', now
                elif sk['push'] > -.05:                       # (nothing between the jaws: creep 1 cm closer, up to 5 cm)
                    sk['push'] = round(sk['push'] - .01, 3)
            if sk['stage'] == 'close' and now - sk['tc'] >= P['close_s'] - 1e-9:
                if sk['kind'] == 'acq' and (sk['obj'] in self.held or any(ph.d.eq_active[e] for (kd, a, b), e in ph.eq.items() if kd == 'o' and b == sk['obj'])):
                    sk['stage'], sk['why'] = 'failed', 'taken'   # (another robot holds it already: S7 test, 2 sets w1)
                elif sk['kind'] == 'acq':
                    if self._barrier(f, sk['obj']):
                        ph.weld(f, sk['obj'], True);self.held[sk['obj']] = f;sk['stage'] = 'held';sk['robot'] = f
                    else:
                        sk['stage'] = 'approach'
                else:
                    ph.weld(f, sk['rear']);sk['stage'] = 'done';sk['pair'] = (f, sk['rear'])

    def _let_go(self, uid, sk):
        """A grip whose object is not aboard this unit is opened (S7 test: the check was 'aboard' by anyone)."""
        if sk.get('kind') == 'acq' and sk.get('robot') is not None and self.objects[sk['obj']]['holder'] != uid:
            self.ph.unweld(sk['robot'], sk['obj'], True)
            if self.held.get(sk['obj']) == sk['robot']:
                self.held.pop(sk['obj'])
        if sk.get('kind') == 'cpl' and sk.get('pair') and uid in self.units:          # (the follower still its own unit:
            self.ph.unweld(*sk['pair'])                                               #  no coupling was made)

    def _reap(self):
        """Skills whose phase ended without being finished (an option cancelled, a FORM): their grips are opened."""
        for uid, sk in list(self.sk.items()):
            u = self.units.get(uid)
            if u is None or not u.phases or u.phases[0] is not sk['ph']:
                if u is None and sk.get('kind') == 'cpl':
                    pass                                     # (the follower merged into its leader: the grip is the coupling)
                else:
                    self._let_go(uid, sk);self.mj['skill_dropped'] += 1
                del self.sk[uid]

    def _phys_done(self, u, p0):
        """A travel, grip or coupling phase is over when the bodies are done (or failed)."""
        if p0['kind'] == 'travel':
            tr = self.tr.get(u.uid)
            if not u.motion:
                return True
            if tr is None or tr['ph'] is not p0:
                return False
            dist = math.dist((u.x, u.y), self.ph.free(np.array([u.motion[-1][3][:2]]))[0])
            if tr['tau'] >= tr['end'] and dist <= TOL:
                return True                                  # (at its end, or at the edge of an obstacle the grid did not hold)
            if tr['tau'] >= tr['end']:                       # (as near as it gets: a group whose tail is against an obstacle,
                if dist < tr.get('best', math.inf) - .005:   #  S7 test 2 sets w1, stopped 7 cm short)
                    tr['best'], tr['t_best'] = dist, self.t
                if dist <= .15 and self.t - tr.get('t_best', self.t) >= 10.:
                    self.mj['arrive_near'] += 1;return True
            if self.t - tr['last'] > STUCK_S:
                self.fail = self.fail or f'{u.uid} ({u.ut}, {u.option["kind"] if u.option else "-"}) travel stuck {STUCK_S:.0f} s'
            return False
        if p0['kind'] == 'acquire':                          # (not sooner than the s-bot's measured time, C1: 34.9 s from 50 cm)
            sk = self.sk.get(u.uid)
            return sk is not None and sk['ph'] is p0 and (sk['stage'] == 'failed' or sk['stage'] == 'held' and
                                                           self.t - sk['t0'] >= self.sys.s['acquire']['duration_s'])
        o = u.option or {}                                   # (C3: 20.7 s to connect to a teammate from 50 cm)
        sk = self.sk.get(o.get('fol'))
        return sk is not None and sk['kind'] == 'cpl' and (sk['stage'] == 'failed' or sk['stage'] == 'done' and
                                                           self.t - sk['t0'] >= self.sys.s['couple']['join_s'])

    def _finish(self, u, p0):
        if p0['kind'] == 'acquire':
            sk = self.sk.get(u.uid);ok = sk['stage'] == 'held'
            self._force[('acq', u.uid, sk['obj'])] = 0. if ok else 1.;self.mj['grip_ok' if ok else 'grip_failed'] += 1
            if not ok and sk.get('why'):
                self.mj['grip_' + sk['why'].replace(' ', '_')] += 1
            self._phase_done(u, p0);self._force.pop(('acq', u.uid, sk['obj']), None)
            self._let_go(u.uid, sk)                                              # (not aboard this unit: the gripper lets go)
            self.sk.pop(u.uid, None)
        elif p0['kind'] == 'couple':
            o = u.option;sk = self.sk.get(o['fol']);ok = sk['stage'] == 'done'
            self._force[('cpl', o['lead'])] = 0. if ok else 1.;self.mj['couple_ok' if ok else 'couple_failed'] += 1
            self._phase_done(u, p0);self._force.pop(('cpl', o['lead']), None)
            if not ok and sk.get('pair'):
                self.ph.unweld(*sk['pair'])
            self.sk.pop(o['fol'], None)
        else:
            if p0['kind'] == 'decouple':
                self.sk.pop(u.uid, None)
            self._phase_done(u, p0)
        self._sync_events()
        for w in self.units.values():
            self._sync_unit(w)

    def advance(self):
        """sim.Env.advance with MuJoCo for the world: each second the bodies run, then the poses, the camera, infrared and
        radio, then the phases that are over (by time, or by the bodies for travels, grips and couplings)."""
        reward = 0.
        if not self.done and not self.stuck and self._team_idle():      # (v3: sim.Env.advance of v2)
            self.stuck = 'team idle (objects left)'
        if self.stuck and not self.done:
            self.done = True;return -1.
        dt = CHUNK
        while not self.pending and not self.done:
            for u in self.units.values():
                self.use[(u.ut, u.option['kind'] if u.option else 'IDLE', u.phases[0]['kind'] if u.phases else '-')] += self.dt
            if self.tick_hook:
                self.tick_hook(self)
            self._reap()
            for _ in range(int(round(self.dt / dt))):
                self._targets(dt);self._run(dt);self._skills_step();self._observe(dt)
                if self.slog:
                    self.slog.frame()
            self.t += self.dt;reward -= self.dt / self.H
            self._sync_poses();self._sense_all(self)
            if self.t >= self._next_lidar:
                self._lidar();self._next_lidar = self.t + self.sys.s['sensing'].get('lidar_period_s', 2.)
            self._contacts()
            for u in list(self.units.values()):
                while u.uid in self.units and u.phases and u.uid not in self.requests and \
                        (self._phys_done(u, u.phases[0]) if u.phases[0]['kind'] in PHYS_KINDS else u.phases[0]['end'] <= self.t):
                    self._finish(u, u.phases[0])
            self._sync_events()
            if self.forming:
                self._drive_forms()
            if self.slog:
                self.slog.tick()
            if all(o['state'] == 'delivered' for o in self.objects):
                self.done = self.success = True
            elif self.t >= self.H or self.fail:
                self.done = True;reward -= 1.
        return reward

    def _run(self, dt):
        """Phys.run (S7 smoke: 0.05 s chunks were 12 steps of 4 ms, the physics then ran 4 % slower than the mission
        clock; 0.1 s chunks are 25)."""
        ph = self.ph
        for _ in range(int(round(dt / M.STEP))):
            ph.control();mujoco.mj_step(ph.m, ph.d)

    # ------------------------------------------------------------------ what happened physically
    def _observe(self, dt):
        ph = self.ph;rs, os_, ro = ph.contacts()
        self.mj['robot_static_s'] += dt * bool(rs);self.mj['held_static_s'] += dt * bool({o for o in os_ if o in self.held})
        self.mj['robot_floor_object_s'] += dt * bool({o for _, o in ro if o not in self.held})
        xy = ph.xy();ov = {(i, j) for i in range(len(xy)) for j in range(i + 1, len(xy)) if math.dist(xy[i], xy[j]) < 2 * P['r_body']}
        self.mj['overlaps'] += len(ov - self.ov);self.mj['overlap_s'] += dt * bool(ov);self.ov = ov

    def record(self):
        return dict(ok=bool(self.success), fail=self.fail, t=float(self.t), mj={k: round(v, 1) for k, v in self.mj.items()},
                    deliver_dist_max=max(self.deliv.values(), default=None), deliver_far=sorted(o for o, d in self.deliv.items() if d > .6),
                    env_fails=dict(self.stats['failures']), couples=self.stats['couples'], decouples=self.stats['decouples'])


class StateLog:
    """The renderer's input (STATE_LOG.md): physics time and qpos after every CHUNK (0.1 s) of physics; at each mission
    second, when any of them changed, the units, the objects' states and holders and the active welds."""

    def __init__(self, env):
        self.e, self.T, self.Q, self.tl, self.last = env, [], [], [], None

    def frame(self):
        d = self.e.ph.d;self.T.append(float(d.time));self.Q.append(d.qpos.astype(np.float32))

    def tick(self):
        e = self.e;ph = e.ph;units = []
        for u in e.units.values():
            o = u.option or {};o = o.get('then', o) if o.get('kind') == 'PLAN' else o      # (PLAN: the decision's time)
            units.append(dict(uid=u.uid, members=list(u.members), ut=u.ut, option=o.get('kind'), obj=o.get('obj'),
                              phase=u.phases[0]['kind'] if u.phases else None, cargo=list(u.cargo)))
        s = dict(units=units, objects=[[ob['state'], ob.get('holder')] for ob in e.objects],
                 welds=sorted([kd, int(a), int(b)] for (kd, a, b), q in ph.eq.items() if ph.d.eq_active[q]))
        if s != self.last:
            self.tl.append(dict(t=round(float(e.t), 3), **s));self.last = s

    def header(self):
        e = self.e;ph = e.ph;m = ph.m;L = e.L
        return dict(
            arena=list(L['arena']), walls=[list(sg) + [tag] for sg, tag in zip(L['segments'], L.get('seg_tags', ['wall'] * len(L['segments'])))],
            legs=[list(c) for c in L['circles']], goal=dict(xy=list(e.goal_xy), radius=.1, delivery_radius=L.get('delivery_radius')),
            robots=[dict(k=k, name=nm, set=int(nm.split(':')[0][1:]), xy0=[float(v) for v in m.body_pos[ph.rb[k], :2]], qadr=int(ph.qa[k]),
                         radius=P['r_body'], grip=P['grip']) for k, nm in enumerate(e.names)],
            objects=[dict(id=o, cls=int(ob['cls']), robots_needed=int(e.sys.s['object_classes'][str(ob['cls'])]['requires']['passage_m']),
                          qadr=int(m.jnt_qposadr[m.body_jntadr[ph.ob[o]]]), radius=P['r_obj'], height=P['h_obj'], mass=P['m_obj'][ob['cls']],
                          xy0=[float(v) for v in e.scene[4][o][:2]]) for o, ob in enumerate(e.objects)],
            nq=int(m.nq), frame_dt=CHUNK, mjcf=M.scene_xml(*e.scene))

    def write(self, stem, meta):
        np.savez_compressed(f'{stem}.npz', t=np.array(self.T), qpos=np.stack(self.Q))
        ev = sorted([list(x) for x in self.e.log] + self.e.found_log, key=lambda x: x[0])   # (stable: each list's own order kept)
        out = dict(format='sbot_mj_state_log/1', **meta, **self.header(), timeline=self.tl, events=ev)
        Path(f'{stem}.json').write_text(json.dumps(out, default=lambda v: v.item() if hasattr(v, 'item') else list(v) if isinstance(v, (tuple, set)) else str(v)))


def check_log(stem):
    """The log reproduces the world: (largest error in m of xy0 + qpos against the MJCF's kinematics at the last qpos --
    float32 rounding only; against where the run's MuJoCo last had each robot -- also one 4 ms step, Phys.xy reads xpos
    of the step before)."""
    h = json.loads(Path(f'{stem}.json').read_text());q = np.load(f'{stem}.npz')['qpos'][-1]
    m = mujoco.MjModel.from_xml_string(h['mjcf']);d = mujoco.MjData(m);d.qpos[:] = q;mujoco.mj_kinematics(m, d);e1 = e2 = 0.
    for r in h['robots']:
        xy = np.array(r['xy0']) + q[r['qadr']:r['qadr'] + 2]
        e1 = max(e1, float(np.abs(d.xpos[m.body(f"r{r['k']}").id, :2] - xy).max()));e2 = max(e2, float(np.abs(np.array(h['final_robot_xy'][r['k']]) - xy).max()))
    return [round(e1, 6), round(e2, 6)]


def make_env(lay, seed, radio, horizon=sbot_env.HORIZON, log=False):
    """sbot_env.make_env (the same class draws and settings: nominal tiers, no p3) with MjEnv."""
    from ppo import TIERS
    return MjEnv(sbot_env.System(sbot_env.SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=TIERS['nominal'],
                 share_plans=True, reconfig='primitive', log=log)


def named(sets, radio):
    """The v3 selected rule of a condition and its parameter (test_v2.run under test_v3: results/v3/sbot_named.json;
    K2's and H1apart's per-condition setting from sbot_k2_selected.json, sbot_apart_selected.json)."""
    V3 = FAST / 'results/v3';c = f'{sets},{radio:g}';arm = json.loads((V3 / 'sbot_named.json').read_text())[c]
    f = {'K2': 'sbot_k2_selected.json', 'H1apart': 'sbot_apart_selected.json'}.get(arm)
    return arm, (list(json.loads((V3 / f).read_text())[c]) if f else None)


def mission(a):
    """One mission as checks/test_v2.one, with MuJoCo for the world (a.fast: the fast simulator). Returns the row."""
    import dev_map as D
    import head_train
    import joint_rpi as J
    import sbot_planned
    import test_v2
    from sim import load_layouts
    world = a.world or str(FAST / f'layouts/v2_dev_{a.sets}set.json');lay = load_layouts(world)[a.li];sets = len(lay['units'])
    assert a.sets in (None, sets), f'{world} {a.li} has {sets} sets, not {a.sets}'
    rule, par, sup = a.arm, a.par, None
    if a.v3 is not None:                             # (v3: test_v3's L<R> -- its spec and guarded_base, CarrySupport)
        import test_v3
        a.comp, a.explore, a.alloc = test_v3.v3_spec('sbot', f'L{a.v3}');rule = None
        b = test_v3.guarded_base(a.comp, a.explore, a.alloc, sets);sup = b['allocator'];rec = test_v2.Rec(b['chooser'])
        pol = sbot_planned.SPlanned(rec, b['explorer'], None, b['allocator'])
    elif a.comp:
        b = J.base(a.comp, a.explore, a.alloc, sets);rec = test_v2.Rec(b['chooser']);rule = None
        pol = sbot_planned.SPlanned(rec, b['explorer'], None, b['allocator'])
    else:
        if a.arm == 'named':
            rule, par = named(sets, a.radio)
        rec = test_v2.Rec(D.chooser('sbot', rule, par));pol = sbot_planned.SPlanned(rec)
    seed = head_train.env_seed(lay, a.seed)
    env = sbot_env.make_env(lay, seed, a.radio, horizon=a.horizon) if a.fast else make_env(lay, seed, a.radio, a.horizon, log=True)
    w0 = time.time();t = head_train.play(env, pol);wall = round(time.time() - w0, 1)
    why = None if env.success else (env.stuck or getattr(env, 'fail', None) or ('horizon' if env.t >= env.H else 'other'))
    stem = f'{Path(world).stem}_w{a.li}_{a.arm}_r{a.radio:g}_s{a.seed}' + ('_fast' if a.fast else '')
    row = dict(system='sbot', sim='fast' if a.fast else 'mujoco', world=world, li=a.li, sets=sets, r=a.radio, s=a.seed, env_seed=seed,
               arm=a.arm, rule=rule, par=par, v3=a.v3, comp_head=a.comp, explore=a.explore, alloc=a.alloc, horizon=a.horizon, ok=bool(env.success), t=t,
               end=env.t, why=why, decisions=rec.log, n_decisions=len(rec.log), wall_s=wall, code=CODE, mj_code=M.CODE, log=None if a.fast else stem,
               stratum=lay.get('v2', {}).get('stratum'), carry_beyond=None if sup is None else sup.beyond)
    if not a.fast:
        row.update({k: v for k, v in env.record().items() if k not in ('ok', 't')})
        out = Path(a.out);out.mkdir(parents=True, exist_ok=True)
        env.slog.write(out / stem, dict(row=row, layout_seed=lay.get('seed'), final_robot_xy=env.ph.xy().tolist()))
        row['log_check_m'] = check_log(out / stem)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sets', type=int);ap.add_argument('--li', type=int, default=0);ap.add_argument('--world')
    ap.add_argument('--radio', type=float, default=float('inf'));ap.add_argument('--arm');ap.add_argument('--v3', type=int)
    ap.add_argument('--par', type=json.loads);ap.add_argument('--comp', default='');ap.add_argument('--explore', default='')
    ap.add_argument('--alloc', default='');ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--horizon', type=float, default=sbot_env.HORIZON);ap.add_argument('--out', default=str(HERE / 'runs'))
    ap.add_argument('--fast', action='store_true')
    a = ap.parse_args()
    if a.arm is None and a.v3 is None:
        ap.error('--arm (or --v3 R) is required')
    a.arm = a.arm or f'L{a.v3}'
    row = mission(a);out = Path(a.out);out.mkdir(parents=True, exist_ok=True)
    with open(out / 'rows.jsonl', 'a') as f:
        f.write(json.dumps(row) + '\n')
    print(json.dumps({k: v for k, v in row.items() if k != 'decisions'}), flush=True)


if __name__ == '__main__':
    main()
