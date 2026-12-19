"""S7 of system B (research log 8.87): the s-bot mission run in MuJoCo, with no fast simulator in the loop.

MuJoCo is the world: where every robot and object is, what is connected, what each robot can see, when a motion or a
grip is done and whether it worked. B's environment model (sbot_env.Env, unchanged) is kept only as the mission layer's
bookkeeping and the decisions' interface (units, options, knowledge, radio merges, claims); here it moves nothing and
draws no outcome:
  sensing    B's camera rules (sbot_env.Env._look: an object is seen within its colour's range, floor counts as looked at
             within camera_range_m, the goal within 4 m; robots and objects do not block the view) with the sight lines
             cast in MuJoCo against walls, obstacles, furniture legs and the goal, at the MuJoCo positions, as the s-bot
             family's standard simulator ARGoS models an omnidirectional colour-blob camera; infrared (lidar_range_m) rays
             in MuJoCo enter the unit's map. Records carry B's error (record_sigma_m).
  time       a travel ends when the front robot is at its end; a grip when the gripper has closed on the object, a coupling
             when the follower holds the leader's rear robot, each not sooner than the s-bot's measured time (34.9 s, 20.7 s
             from 50 cm: the real robot's visual alignment and retries, which these bodies do not need, take that long).
             Decision, wait, split and release times stay B's (computation, gripper opening).
  outcomes   from the bodies: an acquire succeeds when the gripper closes on the object (its optical barrier sees the
             object between the jaws), fails when the object is not there or not held within ACQ_TIMEOUT; a coupling
             likewise (CPL_TIMEOUT). B's random draws for these are set from the bodies.
  premises   as B and the fast simulator: each robot knows where it is; paths are planned on the arena's walls,
             obstacles and furniture (unknown objects are left to the infrared reflex); a delivered object leaves the
             arena (the nest takes it).
Approach speeds are the s-bot's (B5): 6.5 cm/s, half of it within 20 cm of the grip point. The decisions (the learned
policy, a rule) are the frozen code and read only what each unit knows (leak test, research log 8.81). Bodies, drive,
grips and the reflex: sbot_mj.Phys (S6's physical layer, imported unchanged).

Run from research/fastsim_20261021 (FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES=""
MUJOCO_GL=egl):
  python -B ../sbot_20261119/sbot_mjenv.py sense FILE LI          sensing check against B's grid sensing
  python -B ../sbot_20261119/sbot_mjenv.py one FILE LI RADIO ARM [VIDEO]
"""
import collections
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sbot_env  # noqa: E402  (adds the fast simulator to sys.path)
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
    def __init__(self, system, layout, seed=0, video=None, **kw):
        self.ph = None
        super().__init__(system, layout, seed=seed, **kw)
        self.tick_hook = None            # (B's camera hook: here the camera runs inside advance, after the physics)
        self.phys = {u.uid: sorted(u.members, key=lambda m: 'HAC'.index(m[-1])) for u in self.units.values()}   # H-A-C (8.86)
        self.names = sorted(m for u in self.units.values() for m in u.members);self.k = {m: i for i, m in enumerate(self.names)}
        rob = [None] * len(self.names)
        for uid, order in self.phys.items():
            u = self.units[uid];c, s = math.cos(u.th), math.sin(u.th)
            for j, m in enumerate(order):
                rob[self.k[m]] = (u.x - j * P['pitch'] * c, u.y - j * P['pitch'] * s, u.th, int(m.split(':')[0][1:]) - 1)
        L = layout
        self.ph = Phys(L['arena'], L['segments'], L['circles'], self.goal_xy, [(o['xy'][0], o['xy'][1], o['cls']) for o in self.objects], rob)
        for g in self.ph.static:
            self.ph.m.geom_group[g] = 1
        for order in self.phys.values():
            for a, b in zip(order, order[1:]):
                self.ph.weld(self.k[a], self.k[b])
        self.grid.visible = self._visible
        self.held = {};self.sk = {};self.tr = {};self.hold = {};self._force = {};self.seen_log = len(self.log)
        self.ostate = [o['state'] for o in self.objects];self.fail = None;self.deliv = {}
        self.mj = collections.Counter();self.still = np.zeros(len(self.names));self.ov = set()
        self.video = Recorder(self, video) if video else None
        self._sync_poses();self._sense_all(self)                       # the first look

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
                whole = self.phys.pop(uid);a, b = arg
                front, back = [m for m in whole if m[-1] in a], [m for m in whole if m[-1] in b]
                if whole[-len(back):] != back:
                    self.mj['split_not_tail'] += 1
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
                    whole = self.phys[u.uid];a_, b_ = u.option['into'];front = [m for m in whole if m[-1] in a_];back = [m for m in whole if m[-1] in b_]
                    if whole[-len(back):] != back:
                        self.mj['split_not_tail'] += 1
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
            if all(o['state'] == 'delivered' for o in self.objects):
                self.done = self.success = True
            elif self.t >= self.H or self.fail:
                self.done = True;reward -= 1.
        return reward

    def _run(self, dt):
        """Phys.run, with a video frame at each 1/20 s of physics time (S7 smoke: 0.05 s chunks were 12 steps of 4 ms,
        the physics then ran 4 % slower than the mission clock)."""
        ph = self.ph
        for _ in range(int(round(dt / M.STEP))):
            ph.control();mujoco.mj_step(ph.m, ph.d)
            if self.video:
                self.video.frame()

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


class Recorder:
    """The MASCOT MuJoCo video (sim_bridge._record, top): the whole arena from straight above, each robot lettered,
    green moving, red standing still (under 1 cm/s and 0.02 rad/s between frames), and a panel beside it with the time
    and each robot's still time; 720 x 540 + 300 px, 20 frames per second of mission time (real time), then a 4x copy."""

    def __init__(self, env, path, fps=20.):
        import cv2
        self.cv2, self.env, self.path, self.dt = cv2, env, Path(path), 1. / fps;self.vw, self.vh, self.panel = 720, 540, 300
        m = env.ph.m;W, H = env.L['arena'];self.cam = mujoco.MjvCamera();self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.fovy = m.vis.global_.fovy
        self.cam.distance = 1.06 * max(H / 2, W / 2 * self.vh / self.vw) / math.tan(math.radians(self.fovy) / 2)
        self.cam.elevation, self.cam.azimuth, self.cam.lookat[:] = -89.9, 90.0, (0.0, 0.0, 0.0)
        self.r = mujoco.Renderer(m, self.vh, self.vw);self.next = 0.;self.last = {};self.still = collections.Counter();self.since = collections.Counter()
        self.ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{self.vw + self.panel}x{self.vh}',
                                    '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-threads', '2', '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p', str(self.path)],
                                   stdin=subprocess.PIPE)

    def frame(self):
        e = self.env;t = e.ph.d.time
        if t + 1e-9 < self.next:
            return
        self.next += self.dt;cv2 = self.cv2
        self.r.update_scene(e.ph.d, camera=self.cam);bgr = cv2.cvtColor(self.r.render(), cv2.COLOR_RGB2BGR)

        def text(img, s, at, col=(255, 255, 255), size=0.9, edge=5):
            cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), edge, cv2.LINE_AA)
            cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, col, 2 if edge > 3 else 1, cv2.LINE_AA)
        h, w = bgr.shape[:2];px = (h / 2) / (self.cam.distance * math.tan(math.radians(self.fovy) / 2))
        side = np.full((h, self.panel, 3), 40, np.uint8);text(side, f't = {t:6.1f} s', (16, 42))
        text(side, 'green: moving', (16, h - 48), (70, 210, 70), 0.6, 3);text(side, 'red: standing still', (16, h - 20), (70, 70, 235), 0.6, 3)
        xy = e.ph.xy();q = e.ph.d.qpos;gap = min(80, (h - 170) // max(1, len(e.names)))
        for i, nm in enumerate(e.names):
            yaw = float(q[e.ph.qa[i] + 2]);p = (float(xy[i, 0]), float(xy[i, 1]), yaw);pq = self.last.get(nm);self.last[nm] = p
            still = pq is not None and math.hypot(p[0] - pq[0], p[1] - pq[1]) < .01 * self.dt and abs(_wrap(p[2] - pq[2])) < .02 * self.dt
            self.still[nm] += self.dt * still;self.since[nm] = self.since[nm] + self.dt if still else 0.
            col, n = ((70, 70, 235) if still else (70, 210, 70)), nm.split(':')[0][1:] + nm[-1]
            text(bgr, n, (int(w / 2 + p[0] * px) + 8, int(h / 2 - p[1] * px) - 8), col, 0.55, 3)
            text(side, f'{n}  ' + (f'still {self.since[nm]:.0f} s' if still else 'moving'), (16, 100 + gap * i), col, 0.8)
            text(side, f'total still {self.still[nm]:.0f} s', (48, 100 + gap * i + 28), (225, 225, 225), 0.6, 3)
        self.ff.stdin.write(np.hstack([bgr, side]).tobytes())

    def close(self):
        self.ff.stdin.close();self.ff.wait();self.r.close()
        fast = self.path.with_name(self.path.stem + '_4x.mp4')         # (as the MASCOT trials: a 4x copy)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(self.path), '-vf', 'setpts=PTS/4', '-r', '30', '-threads', '2', str(fast)], check=True)


def make_env(lay, seed, radio, p3=None, tiers='nominal', horizon=11600., video=None):
    """sbot_env.make_env with MjEnv (same class draws, horizon and settings)."""
    from ppo import TIERS
    over = TIERS[tiers] if p3 is None else (lambda i, b, r: 3 if r.random() < p3 else (1 if r.random() < .5 else 2))
    return MjEnv(sim.System(sbot_env.SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=over, share_plans=True,
                 reconfig='primitive', video=video)


def mission(f, li, radio, arm, video=None, seed=0, mix='nominal'):
    sys.path.insert(0, str(HERE / 'diag/d83'))
    import learned_dev as D  # noqa: E402  (B's rule model and the learned arms, as in S4)
    import head_train
    import joint_rpi as J
    import planned
    from sim import load_layouts
    lay = load_layouts(f)[li];sets = len({m.split(':')[0] for m in lay['robots']});A = D.arms()
    b = J.base(*A[arm], sets) if arm in A else J.base(arm, '', '', sets)
    env = make_env(lay, head_train.env_seed(lay, seed), radio, None, mix, video=video);w0 = time.time()
    t = head_train.play(env, planned.Planned(b['chooser'], b['explorer'], None, b['allocator']))
    if env.video:
        env.video.close()
    return dict(file=f, sets=sets, li=li, s=seed, r=radio, mix=mix, arm=arm, play_t=t, wall_s=round(time.time() - w0, 1), code=CODE,
                **env.record())


def _one(a):
    return mission(*a)


def sense_check(f, li, n=300, seed=1):
    """Stage 1: B's grid camera and infrared against the MuJoCo ones at n random free poses of one world: looked cells,
    objects seen, map cells. Differences come from thin legs and the grid's 0.1 m cells."""
    from sim import load_layouts
    lay = load_layouts(f)[li];g = np.random.default_rng(seed)
    e = make_env(lay, 0, float('inf'));fs = sbot_env.Env(sim.System(sbot_env.SPEC), lay, seed=0, comm_range=float('inf'), share_plans=True, reconfig='primitive')
    free = np.argwhere(e.grid.graph(.06)['free']);same_v = tot_v = 0;seen = [0, 0, 0];occ = [0, 0, 0]
    for _ in range(n):
        i, j = free[g.integers(len(free))];x, y = e.grid.xy(i, j)
        (s1, m1), (s2, m2) = e.view(x, y, 0.), sbot_env.Env.view(fs, x, y, 0.)
        a = np.zeros(e.grid.static.shape, bool);b = a.copy();a[s1] |= m1;b[s2] |= m2
        same_v += int((a & b).sum());tot_v += int((a | b).sum())
        for o, ob in enumerate(e.objects):
            k1 = e._sees(x, y, 0., ob['xy'], None, 0., math.pi, ('see', 'chk', o));k2 = sbot_env.Env._sees(fs, x, y, 0., ob['xy'], None, 0., math.pi, ('see', 'chk', o))
            seen[0] += k1 and k2;seen[1] += k1 and not k2;seen[2] += k2 and not k1
        u = next(iter(e.units.values()));o1 = u.know.occ.copy();e.scan_occ(u, x, y);d1 = u.know.occ & ~o1
        v = next(iter(fs.units.values()));o2 = v.know.occ.copy();sim.Env.scan_occ(fs, v, x, y);d2 = v.know.occ & ~o2
        occ[0] += int((d1 & d2).sum());occ[1] += int((d1 & ~d2).sum());occ[2] += int((d2 & ~d1).sum())
    return dict(world=f'{Path(f).stem} {li}', poses=n, looked_cells_agree=round(same_v / max(1, tot_v), 3),
                objects_seen_both=seen[0], only_mujoco=seen[1], only_grid=seen[2], infrared_new_cells_both=occ[0], only_mujoco_ir=occ[1], only_grid_ir=occ[2])


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'sense':
        print(json.dumps(sense_check(sys.argv[2], int(sys.argv[3]))))
    elif cmd == 'one':
        f, li, r, arm = sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
        print(json.dumps(mission(f, li, r, arm, sys.argv[6] if len(sys.argv) > 6 else None)))
    elif cmd in ('dev', 'test'):         # dev: engineering checks, no video; test: the pre-registered run (8.87), with videos
        from multiprocessing import Pool
        procs = int(sys.argv[2]) if len(sys.argv) > 2 else 6;pre = 'dev_' if cmd == 'dev' else 'test2_'
        W = [int(v) for v in sys.argv[3].split(',')] if len(sys.argv) > 3 else [0, 1, 2];tag = sys.argv[4] if len(sys.argv) > 4 else 's7'
        F = [(f'layouts/{pre}w1set_6to9.json', float('inf')), (f'layouts/{pre}w2set_9to12.json', 1.)];V = HERE / f'video/{tag}'
        jobs = [(f, li, r, arm, None if cmd == 'dev' else str(V / f'{"1set" if "w1set" in f else "2set"}_w{li}_{"learned_policy" if arm != "P0" else "no_split_rule"}.mp4'))
                for f, r in F for li in W for arm in (f'learned_{li % 3}', 'P0')]
        out = HERE / ('diag/s7/dev.jsonl' if cmd == 'dev' else f'results/{tag}_missions.json');out.parent.mkdir(parents=True, exist_ok=True);V.mkdir(parents=True, exist_ok=True)
        if cmd == 'test':
            assert not out.exists(), out
        print('s7', cmd, 'code', CODE, len(jobs), 'missions', flush=True);R = []
        with Pool(procs, maxtasksperchild=1) as p:
            for x in p.imap_unordered(_one, jobs):
                R.append(x);print(json.dumps(x), flush=True)
                if cmd == 'dev':
                    with open(out, 'a') as fo:
                        fo.write(json.dumps(x) + '\n')
        if cmd == 'test':
            out.write_text(json.dumps(R, indent=1))
