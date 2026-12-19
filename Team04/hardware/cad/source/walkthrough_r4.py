"""R4 assembly walkthrough: the scene of build_assembly_viewer_r4.py played step by step against itself.

At every step of the README order, for each part or sub-assembly that moves (its drawn path: straight in, or a rig
lowered or turned), the moving solid is swept along the path and intersected (BRep) with every part already there.
Then the assembled state at the end of the step: what arrived against what is there. Then, at the moment each
fastener is tightened, a straight tool from its head (hex 2.5 key / PH1 / PH2: tip, then shaft) and, once more, on
the finished module (re-tightening). Where only the straight shaft is blocked, an L-key's long leg is swung round the
bolt (short leg in the socket) and its longest free arc kept. Before each nut is placed by hand, a finger (Ø9) or thumb (Ø14) to its
face, else tweezers (Ø3). Threads in their nut or standoff ('mates') are not overlaps. Writes viewer/walkthrough-<M>.json.

    conda run -n mascot python hardware/cad/source/build_assembly_viewer_r4.py --walk HEAD
"""
import json
import math
import time

import numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.TopoDS import TopoDS_Compound
from OCP.gp import gp_Trsf

import cadlib as B
import build_assembly_viewer_r4 as V

EPS = 1e-3                                      # mm3, as build_assembly_r4.py
TOOL_EPS = .5                                   # mm3: a tool grazing a counterbore edge is not blocked
TOOLS = {'hex2.5': (1.6, 20.0, 3.0), 'ph1': (1.7, 10.0, 2.6), 'ph2': (2.1, 8.0, 3.1)}   # tip r, tip length, shaft r
SHAFT_TO = 80.0
LKEY = (15.0, 1.5, 56.0)        # ISO 2936 s 2.5 L-key: long-leg axis 15 mm out from the head face, leg r, long leg
FINGER = {'finger': 4.5, 'thumb': 7.0}
TWEEZERS = 1.5


def compound(shapes):
    c = TopoDS_Compound()
    b = BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s)
    return c


def T(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


def Rot(pivot, axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    th = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
    return T(pivot) @ m @ T(-np.asarray(pivot, float))


def moved(shape, m):
    if np.allclose(m, np.eye(4)):
        return shape
    t = gp_Trsf()
    t.SetValues(*[float(m[i, j]) for i in range(3) for j in range(4)])
    return BRepBuilderAPI_Transform(shape, t, False).Shape()


def ease_s(t, t0, t1):
    if t1 <= t0:
        return 1.0 if t >= t0 else 0.0
    return min(1.0, max(0.0, (t - t0) / (t1 - t0)))


class Walk:
    def __init__(self, module):
        self.module = module
        self.parts = V.scene(module)
        self.rigs = V.rigs_of(module)
        self.steps = [s['id'] for s in V.steps_of(module)]
        self.k = {s: i for i, s in enumerate(self.steps)}
        for p in self.parts:
            if p.get('solid') is not None:
                p['shape'] = p['solid']
            if isinstance(p['shape'], list):
                p['shape'] = compound(p['shape'])
            b = B.bounds(p['shape'])
            p['corners'] = np.array([[x, y, z, 1] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])])
            p['ka'] = self.k[p['step']]
            p['ku'] = self.k[p['until']] if p['until'] else None
        blocks = [p for p in self.parts if p['id'].startswith('block')]
        if blocks:                            # the table under the 40 mm blocks: checked, not drawn (it would hide the view from below)
            dx = V.R.MODULES[module]
            t1 = blocks[0]['t'][1]            # the module is on the blocks from when they are in: only then is the table 40 mm below
            table = dict(blocks[0], id='table', label='탁자 면', shape=B.box(dx - 70.0, dx + 190.0, -150.0, 150.0, -42.0, -40.0),
                         frm=(0.0, 0.0, -1e-6), t=(t1, t1 + 1e-4), to=(0.0, 0.0, 0.0), tool=None, finger=None, mates=[], spin=None, solid=None)
            b = B.bounds(table['shape'])
            table['corners'] = np.array([[x, y, z, 1] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])])
            self.parts.append(table)
        self.by = {p['id']: p for p in self.parts}

    # poses ------------------------------------------------------------------------------------------------
    def field(self, rig, f, k, t):
        keys = sorted(((self.k[s], v) for s, v in self.rigs[rig]['keys'].items() if s in self.k and f in v), key=lambda kv: kv[0])
        prev = np.zeros(3) if f == 'off' else 0.0
        for ki, v in keys:
            if ki < k:
                prev = np.asarray(v[f], float) if f == 'off' else float(v[f])
            elif ki == k:
                cur = np.asarray(v[f], float) if f == 'off' else float(v[f])
                return prev + (cur - prev) * ease_s(t, *v.get('t_' + f, v.get('t', [0, 1])))
        return prev

    def rig_moving(self, rig, k, t):
        for f in ('off', 'deg'):
            v = self.rigs[rig]['keys'].get(self.steps[k])
            if v and f in v:
                t0, t1 = v.get('t_' + f, v.get('t', [0, 1]))
                if t1 > t0 and t0 <= t < t1:
                    return True
        return False

    def rig_visible(self, rig, k):
        """A rig hidden at step k is gone for that step (it leaves); one shown at k is there (it arrives)."""
        keys = sorted((self.k[s], v['vis']) for s, v in self.rigs[rig]['keys'].items() if s in self.k and 'vis' in v and self.k[s] <= k)
        return keys[-1][1] if keys else True

    def chain(self, rig):
        out = []
        while rig:
            out.append(rig)
            rig = self.rigs[rig]['parent']
        return out[::-1]

    def rig_matrix(self, rig, k, t, extra=None):
        m = np.eye(4)
        for r in self.chain(rig):
            d = self.rigs[r]
            deg = self.field(r, 'deg', k, t) + (extra or {}).get(r, 0.0)
            m = m @ T(self.field(r, 'off', k, t)) @ Rot(d['pivot'], d['axis'], deg)
        return m

    def part_state(self, p, k, t):
        """(visible, moving, world matrix) of part p at step index k, time t."""
        if k < p['ka'] or (p['ku'] is not None and k > p['ku']):
            return False, False, None
        if not all(self.rig_visible(r, k) for r in self.chain(p['rig'])):
            return False, False, None
        off, moving = np.zeros(3), False
        if k == p['ka']:
            t0, t1 = p['t']
            if t < t0 and any(p['frm']):
                return False, False, None
            s = ease_s(t, t0, t1)
            off = np.asarray(p['frm']) * (1 - s)
            moving = any(p['frm']) and t0 <= t < t1
        if p['ku'] is not None and k == p['ku']:
            t0, t1 = p['tout']
            if t >= t1:
                return False, False, None
            off = np.asarray(p['to']) * ease_s(t, t0, t1)
            moving = t0 <= t < t1
        moving = moving or any(self.rig_moving(r, k, t) for r in self.chain(p['rig']))
        return True, moving, self.rig_matrix(p['rig'], k, t) @ T(off)

    # geometry ---------------------------------------------------------------------------------------------
    @staticmethod
    def box(p, m):
        c = (m @ p['corners'].T).T[:, :3]
        return c.min(0), c.max(0)

    @staticmethod
    def boxes_meet(a, b, pad=.02):
        return bool(np.all(a[0] < b[1] + pad) and np.all(b[0] < a[1] + pad))

    def overlap(self, a, ma, b, mb):
        v = B.common_volume(moved(a['shape'], ma), moved(b['shape'], mb))
        return None if v is None else max(0.0, v)

    def mated(self, a, b):
        return b['id'] in a['mates'] or a['id'] in b['mates']

    # walkthrough ------------------------------------------------------------------------------------------
    def samples(self, k):
        ts = set()
        for p in self.parts:
            if p['ka'] == k and any(p['frm']):
                n = int(min(60, max(4, math.ceil(np.linalg.norm(p['frm']) / 1.0))))
                ts |= {p['t'][0] + (p['t'][1] - p['t'][0]) * i / n for i in range(n)}
            if p['ku'] == k:
                n = int(min(60, max(4, math.ceil(np.linalg.norm(p['to']) / 1.0))))
                ts |= {p['tout'][0] + (p['tout'][1] - p['tout'][0]) * i / n for i in range(n)}
        for r, d in self.rigs.items():
            v = d['keys'].get(self.steps[k])
            if not v or not ({'off', 'deg'} & set(v)):
                continue
            for f in ('off', 'deg'):
                if f not in v:
                    continue
                t0, t1 = v.get('t_' + f, v.get('t', [0, 1]))
                if t1 <= t0:
                    continue
                a, b = self.field(r, f, k, t0), self.field(r, f, k, t1)
                dist = np.linalg.norm(np.asarray(b) - np.asarray(a)) * (1 if f == 'off' else math.pi / 180 * 80)
                n = int(min(90, max(4, math.ceil(dist / 1.0))))
                ts |= {t0 + (t1 - t0) * i / n for i in range(n)}
        return sorted(ts)

    def sweep_step(self, k):
        hits, pairs, booleans = {}, 0, 0
        for t in self.samples(k):
            st = {p['id']: self.part_state(p, k, t) for p in self.parts}
            movers = [p for p in self.parts if st[p['id']][0] and st[p['id']][1]]
            still = [p for p in self.parts if st[p['id']][0] and not st[p['id']][1]]
            for m in movers:
                bm = self.box(m, st[m['id']][2])
                held = self.staged(m, k, t) and not self.rig_moving(self.top(m['rig']), k, t)   # in the hand, not being lowered
                for s in still:
                    if held and self.top(s['rig']) != self.top(m['rig']):
                        continue
                    if self.mated(m, s) or not self.boxes_meet(bm, self.box(s, st[s['id']][2])):
                        continue
                    pairs += 1
                    v = self.overlap(m, st[m['id']][2], s, st[s['id']][2])
                    booleans += 1
                    key = f"{m['id']}|{s['id']}"
                    if v is None:
                        hits.setdefault(key, {'boolean_failed_at_t': []})['boolean_failed_at_t'].append(round(t, 3))
                    elif v > EPS:
                        h = hits.setdefault(key, {'max_mm3': 0.0, 't': []})
                        h['max_mm3'] = max(h.get('max_mm3', 0.0), round(v, 4))
                        h['t'].append(round(t, 3))
        return hits, booleans

    def settled(self, k, everything=False):
        """Static overlaps at the end of step k: what arrived or moved in it against what is there (or all pairs)."""
        st = {p['id']: self.part_state(p, k, 1.0) for p in self.parts}
        vis = [p for p in self.parts if st[p['id']][0]]
        fresh = [p for p in vis if everything or p['ka'] == k or any(self.rig_has_key(r, k) for r in self.chain(p['rig']) if r != 'module')]
        out, seen = {}, set()
        for a in fresh:
            ba = self.box(a, st[a['id']][2])
            for b in vis:
                key = tuple(sorted((a['id'], b['id'])))
                if a is b or key in seen or self.mated(a, b) or not self.boxes_meet(ba, self.box(b, st[b['id']][2])):
                    continue
                seen.add(key)
                v = self.overlap(a, st[a['id']][2], b, st[b['id']][2])
                if v is None or v > EPS:
                    out['|'.join(key)] = 'boolean_failed' if v is None else round(v, 4)
        return out

    def rig_has_key(self, r, k):
        v = self.rigs[r]['keys'].get(self.steps[k])
        return bool(v and ({'off', 'deg'} & set(v)))

    def ray_tool(self, at, d, m, r_tip, l_tip, r_shaft):
        at = (m @ np.append(at, 1))[:3]
        d = m[:3, :3] @ np.asarray(d, float)
        tip = V.place(B.cylz(0, 0, .05, r_tip, l_tip), at, tuple(np.round(d, 9)))
        shaft = V.place(B.cylz(0, 0, l_tip, r_shaft, SHAFT_TO - l_tip), at, tuple(np.round(d, 9)))
        return tip, shaft

    def top(self, rig):
        c = self.chain(rig)
        return c[1] if len(c) > 1 else c[0]

    def access(self, p, k, t, kind, at, d, r_tip, l_tip, r_shaft, own_only=False):
        st = {q['id']: self.part_state(q, k, t) for q in self.parts}
        if own_only:                                  # a sub-assembly held in the hand: only its own parts are there
            st = {q: (s if self.top(self.by[q]['rig']) == self.top(p['rig']) else (False, False, None)) for q, s in st.items()}
        m = st[p['id']][2] if st[p['id']][2] is not None else self.rig_matrix(p['rig'], k, t)
        tip, shaft = self.ray_tool(at, d, m, r_tip, l_tip, r_shaft)
        res = {}
        for name, shape in (('tip', tip), ('shaft', shaft)):
            sb = B.bounds(shape)
            box = (np.array(sb[:3]), np.array(sb[3:]))
            hit = {}
            for q in self.parts:
                if q is p or not st[q['id']][0] or not self.boxes_meet(box, self.box(q, st[q['id']][2])):
                    continue
                v = B.common_volume(shape, moved(q['shape'], st[q['id']][2]))
                if v is None or v > TOOL_EPS:
                    hit[q['id']] = 'boolean_failed' if v is None else round(v, 3)
            res[name] = hit
        return res

    def l_key(self, p, k, t, own_only):
        """Longest free swing (deg, 5 deg steps) of an L-key's long leg round the bolt, the short leg in the socket."""
        st = {q['id']: self.part_state(q, k, t) for q in self.parts}
        if own_only:
            st = {q: (s if self.top(self.by[q]['rig']) == self.top(p['rig']) else (False, False, None)) for q, s in st.items()}
        m = st[p['id']][2] if st[p['id']][2] is not None else self.rig_matrix(p['rig'], k, t)
        at = (m @ np.append(p['tool']['at'], 1))[:3]
        d = m[:3, :3] @ np.asarray(p['tool']['d'], float)
        d /= np.linalg.norm(d)
        u0 = np.cross(d, (0, 0, 1)) if abs(d[2]) < .9 else np.cross(d, (1, 0, 0))
        u0 /= np.linalg.norm(u0)
        v0 = np.cross(d, u0)
        off, r, length = LKEY
        free = []
        for th in range(0, 360, 5):
            u = math.cos(math.radians(th)) * u0 + math.sin(math.radians(th)) * v0
            leg = V.place(B.cylz(0, 0, -r, r, length + r), tuple(at + d * off), tuple(np.round(u, 9)))
            lb = B.bounds(leg)
            box = (np.array(lb[:3]), np.array(lb[3:]))
            ok = True
            for q in self.parts:
                if q is p or not st[q['id']][0] or not self.boxes_meet(box, self.box(q, st[q['id']][2])):
                    continue
                v = B.common_volume(leg, moved(q['shape'], st[q['id']][2]))
                if v is None or v > TOOL_EPS:
                    ok = False
                    break
            free.append(ok)
        best = run = 0
        for i in range(2 * len(free)):
            run = run + 1 if free[i % len(free)] else 0
            best = max(best, min(run, len(free)))
        return best * 5

    def tools(self, last):
        out = {}
        for p in self.parts:
            if not p['tool']:
                continue
            r_tip, l_tip, r_shaft = TOOLS[p['tool']['kind']]
            row = {'kind': p['tool']['kind'], 'step': p['step']}
            held = self.staged(p, p['ka'], p['t'][1] + 1e-6)
            row['held_in_hand'] = held
            row['when_tightened'] = self.access(p, p['ka'], p['t'][1] + 1e-6, p['tool']['kind'], p['tool']['at'], p['tool']['d'], r_tip, l_tip, r_shaft, held)
            row['finished_module'] = self.access(p, last, 1.0, p['tool']['kind'], p['tool']['at'], p['tool']['d'], r_tip, l_tip, r_shaft)
            if p['tool']['kind'] == 'hex2.5' and row['when_tightened']['shaft'] and not row['when_tightened']['tip']:
                row['l_key_free_arc_deg'] = self.l_key(p, p['ka'], p['t'][1] + 1e-6, held)
            out[p['id']] = row
        return out

    def staged(self, p, k, t):
        """True while the part's sub-assembly (its top rig) is off its seat: then it is in the hand, the robot elsewhere."""
        r = self.top(p['rig'])
        return r != 'module' and float(np.linalg.norm(self.field(r, 'off', k, t))) > 1.0

    def fingers(self):
        out = {}
        for p in self.parts:
            f = p['finger']
            if not f:
                continue
            t = max(0.0, p['t'][0] - 1e-6)
            row = {'step': p['step'], 'kind': f['kind']}
            held = self.staged(p, p['ka'], t)
            row['held_in_hand'] = held
            at = tuple(np.add(f['at'], np.multiply(f['d'], .4)))     # a pocket 0.4 mm deep is pressed by a flat fingertip
            for name, r in ((f['kind'], FINGER[f['kind']]), ('tweezers', TWEEZERS)):
                res = self.access(p, p['ka'], t, name, at, f['d'], r, 25.0, r, held)
                row[name] = res['tip']
            out[p['id']] = row
        return out


    def motion(self):
        """The gate (-2..90 deg) and the hook (0..75 deg) on the finished module with all their hardware, against the rest."""
        last, out = len(self.steps) - 1, {}
        groups = {}
        for r, d in self.rigs.items():
            for s, v in d['keys'].items():
                if 'anim' in v and s in self.k:
                    groups.setdefault(s, []).append((r, float(v['anim'])))
        for sid, rigs in groups.items():
            names = {r for r, _ in rigs}
            st = {p['id']: self.part_state(p, last, 1.0) for p in self.parts}
            movers = [p for p in self.parts if st[p['id']][0] and names & set(self.chain(p['rig']))]
            still = [p for p in self.parts if st[p['id']][0] and p not in movers]
            full = rigs[0][1]
            sg = 1 if full > 0 else -1
            angles = ([-2.0] if 'gate' in ' '.join(names).lower() else []) + [float(a) for a in range(0, int(abs(full)) + 1, 3)] + [abs(full)]
            hits = {}
            for a in angles:
                extra = {r: sg * a for r in names}
                for m in movers:
                    mm = self.rig_matrix(m['rig'], last, 1.0, extra)
                    bm = self.box(m, mm)
                    for s in still:
                        if self.mated(m, s) or not self.boxes_meet(bm, self.box(s, st[s['id']][2])):
                            continue
                        v = self.overlap(m, mm, s, st[s['id']][2])
                        if v is None or v > EPS:
                            h = hits.setdefault(f"{m['id']}|{s['id']}", [])
                            h.append([a, 'boolean_failed' if v is None else round(v, 4)])
            out[sid] = {'rigs': sorted(names), 'angles_deg': [angles[0], angles[-1]], 'step_deg': 3, 'overlaps': hits}
            print(self.module, 'motion', sid, sorted(names), hits or 'clear', flush=True)
        return out

    def clearances(self):
        """Running clearance of the drive wheels to everything but their motor (finished module)."""
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        last, out = len(self.steps) - 1, {}
        st = {p['id']: self.part_state(p, last, 1.0) for p in self.parts}
        for w in [p for p in self.parts if p['id'].startswith('wheel')]:
            bw = self.box(w, st[w['id']][2])
            bw = (bw[0] - 4, bw[1] + 4)
            row = {}
            for s in self.parts:
                if s is w or not st[s['id']][0] or self.mated(w, s) or not self.boxes_meet(bw, self.box(s, st[s['id']][2])):
                    continue
                d = BRepExtrema_DistShapeShape(moved(w['shape'], st[w['id']][2]), moved(s['shape'], st[s['id']][2]))
                d.Perform()
                row[s['id']] = round(d.Value(), 3) if d.IsDone() else 'failed'
            out[w['id']] = dict(sorted(row.items(), key=lambda kv: kv[1] if isinstance(kv[1], float) else 1e9))
            print(self.module, 'clearance', w['id'], list(out[w['id']].items())[:4], flush=True)
        return out


def walk(module):
    t_all = time.time()
    w = Walk(module)
    rep = {'module': module, 'steps': [], 'note': 'Drawn paths and straight tools only; threads in their mates are not overlaps.'}
    for k, sid in enumerate(w.steps):
        t0 = time.time()
        hits, n = w.sweep_step(k)
        sett = w.settled(k, everything=(k == len(w.steps) - 1))
        rep['steps'].append({'step': sid, 'path_overlaps': hits, 'settled_overlaps': sett, 'booleans': n, 's': round(time.time() - t0, 1)})
        print(module, sid, 'paths', hits or 'clear', 'settled', sett or 'clear', f'{n} booleans {time.time() - t0:.0f} s', flush=True)
    rep['tools'] = w.tools(len(w.steps) - 1)
    for pid, r in rep['tools'].items():
        bad = {k: v for k, v in r.items() if isinstance(v, dict) and any(v.values())}
        if bad:
            print(module, 'tool', pid, bad, flush=True)
    rep['motion'] = w.motion()
    rep['wheel_clearance_mm'] = w.clearances()
    rep['fingers'] = w.fingers()
    for pid, r in rep['fingers'].items():
        if r[r['kind']]:
            print(module, 'finger', pid, r, flush=True)
    rep['seconds'] = round(time.time() - t_all)
    V.OUT.mkdir(parents=True, exist_ok=True)
    (V.OUT / f'walkthrough-{module}.json').write_text(json.dumps(rep, indent=1, ensure_ascii=False) + '\n')
    print(module, 'walkthrough done', rep['seconds'], 's', flush=True)


TAG = (66.05, 34.0, 74.5, 5.625)        # inset AprilTag face (R36J, unchanged in R4): x, y and z of the centre, half size
GAPS = (0, 10, 20, 40, 60, 80, 100, 150, 200, 250)
PAIRS = (('HEAD', 'CHEST', 0.0), ('HEAD', 'ABDOMEN', -150.0), ('CHEST', 'ABDOMEN', 0.0))   # leader, follower, x shift
POSES = [(0.0, 0.0)] + [(dy, 0.0) for dy in (-8.0, -6.0, -4.0, 4.0, 6.0, 8.0)] + [(0.0, a) for a in (-5.0, -3.0, 3.0, 5.0)]
#        follower misalignment while docking: sideways (mm) and yaw about its axle (deg)


def lens_face(follow):
    """Centre of the lens envelope's front face (the planar face facing along the 17 deg optical axis), follower frame."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.GeomAbs import GeomAbs_Plane
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    lens = V.R.load(V.R.CAD / 'cache' / f'{follow}_B0176_lens_layout.brep')
    ax = np.array([-math.cos(math.radians(17.0)), 0.0, -math.sin(math.radians(17.0))])
    best, e = None, TopExp_Explorer(lens, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Plane:
            d = a.Plane().Axis().Direction()
            n = np.array([d.X(), d.Y(), d.Z()]) * (-1 if f.Orientation() == TopAbs_REVERSED else 1)
            g = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, g)
            c = g.CentreOfMass()
            if best is None or n @ ax > best[0]:
                best = (float(n @ ax), np.array([c.X(), c.Y(), c.Z()]))
        e.Next()
    assert best and best[0] > .99, best
    return best[1]


def tag_rays():
    """Docking view (as audit_r36's camera-docking, stricter): from the follower's lens front face (its centre and 1 mm
    lower, for the datum's uncertainty) to a 7 x 7 grid on the leader's tag face (white margin, black border, data),
    every gap, the leader's hook closed and open, against every part of both finished modules but the follower's
    camera and the tag itself. FOV and focus as R36 (pitch 17, +-27 / +-22 deg, >= 80 mm)."""
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
    walks = {m: Walk(m) for m in V.R.MODULES}
    placed = {}
    for m, w in walks.items():
        last = len(w.steps) - 1
        hook = [r for r, d in w.rigs.items() for s, v in d['keys'].items() if 'anim' in v and s in w.k and 'hook' in r.lower()]
        full = {r: float(w.rigs[r]['keys']['7c']['anim']) for r in hook}
        rows = []
        for p in w.parts:
            vis, _, mx = w.part_state(p, last, 1.0)
            if vis:
                opened = w.rig_matrix(p['rig'], last, 1.0, full) @ np.linalg.inv(w.rig_matrix(p['rig'], last, 1.0)) @ mx \
                    if set(hook) & set(w.chain(p['rig'])) else mx
                rows.append((p, mx, opened))
        placed[m] = rows
    hits = {}

    def blocked(o, tgt, parts):
        out = []
        v = np.subtract(tgt, o)
        dist = float(np.linalg.norm(v))
        lo, hi = np.minimum(o, tgt) - .01, np.maximum(o, tgt) + .01
        for pid, shape, mx in parts:
            b = Walk.box({'corners': shape[1]}, mx)
            if np.any(b[1] < lo) or np.any(b[0] > hi):
                continue
            inv = np.linalg.inv(mx)
            a, c = (inv @ np.append(o, 1))[:3], (inv @ np.append(tgt, 1))[:3]
            if pid not in hits:
                it = IntCurvesFace_ShapeIntersector()
                it.Load(shape[0], 1e-7)
                hits[pid] = it
            it = hits[pid]
            it.Perform(gp_Lin(gp_Pnt(*map(float, a)), gp_Dir(*map(float, (c - a) / dist))), .3, dist - .3)
            if it.NbPnt():
                out.append(f'{pid[0][0]}:{pid[1]}')         # e.g. C:imu
        return out

    rows = []
    for lead, follow, shift in PAIRS:
        cam = lens_face(follow)
        x0 = V.R.MODULES[lead]
        tx, ty, tz, h = TAG
        grid = np.linspace(-h, h, 7)
        targets = [np.array([x0 + tx, ty + dy, tz + dz]) for dy in grid for dz in grid]
        for gap, (dy, yaw) in ((g, q) for g in GAPS for q in POSES):
            move = T((shift + gap, dy, 0)) @ Rot((V.R.MODULES[follow] + 75.0, 0.0, 0.0), (0, 0, 1), yaw)
            origins = [(move @ np.append(cam + (0, 0, dz), 1))[:3] for dz in (0.0, -1.0)]
            for state in ('closed', 'open'):
                parts = [((lead, p['id']), (p['shape'], p['corners']), mo if state == 'open' else mx) for p, mx, mo in placed[lead] if p['id'] != 'tag']
                parts += [((follow, p['id']), (p['shape'], p['corners']), move @ mx) for p, mx, _ in placed[follow] if p['id'] != 'camera']
                pts = []
                for tgt in targets:
                    o = origins[0]
                    v = move[:3, :3].T @ (tgt - o)            # in the follower's (camera's) frame
                    a = math.radians(17.0)
                    d = -v[0] * math.cos(a) - v[2] * math.sin(a)
                    up = -v[0] * math.sin(a) + v[2] * math.cos(a)
                    dist = float(np.linalg.norm(v))
                    inside = d > 0 and abs(v[1]) <= d * math.tan(math.radians(27)) and abs(up) <= d * math.tan(math.radians(22)) and dist >= 80
                    by = sorted({b for oo in origins for b in blocked(oo, tgt, parts)})
                    pts.append({'target': [round(float(c), 3) for c in tgt], 'blocked_by': by, 'in_view': bool(inside), 'visible': bool(inside and not by)})
                rows.append({'lead': lead, 'follow': follow, 'gap': gap, 'dy_mm': dy, 'yaw_deg': yaw, 'hook': state,
                             'visible': sum(q['visible'] for q in pts), 'of': len(pts),
                             'blocked': {str(i): q['blocked_by'] for i, q in enumerate(pts) if q['blocked_by']},      # point index: parts
                             'out_of_view': [i for i, q in enumerate(pts) if not q['in_view']]})
                if rows[-1]['visible'] < len(pts) or (dy, yaw) == (0.0, 0.0):
                    print('tags', lead, follow, gap, dy, yaw, state, rows[-1]['visible'], sorted({b for q in pts for b in q['blocked_by']}) or '', flush=True)
    rep = {'note': 'Geometry only: lens front-face centre, R36 FOV/focus limits; pixels, exposure and detection are not modelled.',
           'targets_tag_offsets_mm': [[round(float(dy), 3), round(float(dz), 3)] for dy in np.linspace(-TAG[3], TAG[3], 7) for dz in np.linspace(-TAG[3], TAG[3], 7)],
           'origins_module_frame': [[round(float(c), 3) for c in cam - (V.R.MODULES[follow], 0, -dz)] for dz in (0.0, -1.0)],
           'all_visible': all(r['visible'] == r['of'] for r in rows if (r['dy_mm'], r['yaw_deg']) == (0.0, 0.0)),
           'lateral_ok_mm': max([d for d in sorted({abs(r['dy_mm']) for r in rows}) if all(x['visible'] == x['of'] for x in rows if x['yaw_deg'] == 0 and abs(x['dy_mm']) <= d)], default=None),
           'yaw_ok_deg': max([a for a in sorted({abs(r['yaw_deg']) for r in rows}) if all(x['visible'] == x['of'] for x in rows if x['dy_mm'] == 0 and abs(x['yaw_deg']) <= a)], default=None),
           'rows': rows}
    (V.OUT / 'tag-rays.json').write_text(json.dumps(rep, indent=1, ensure_ascii=False) + '\n')
    print('tag rays done, all visible:', rep['all_visible'], 'lateral ok', rep['lateral_ok_mm'], 'yaw ok', rep['yaw_ok_deg'], flush=True)
