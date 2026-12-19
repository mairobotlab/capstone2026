"""Clearances that a 3D print can close: the smallest gap between parts that must not touch.

FDM parts come out a few tenths of a millimetre off (outer faces grow, holes shrink). A gap the CAD
shows as free can close on the printed part and bind a moving joint or stop two parts going together.
This measures the minimum distance (BRepExtrema) for
  - moving parts over their range: each gate 0..90 deg and each hook 0..-75 deg (2 deg steps and the
    end stops) against every fixed part nearby,
  - the docked train: parts of different robots near each other (docking rod in its slot, hook round
    the catch sleeve, ...),
  - the static assembly: every pair of parts of one robot closer than 0.5 mm but not touching.
and lists every pair under 0.3 mm. Parts in contact by design (gap 0) are not listed. Also how far short of
home the follower can stop and still be caught when the hook closes (hook_capture). Writes
verification/clearance.json.

    python cad/source/audit_clearance.py
"""
from pathlib import Path
import hashlib, json, math, sys
from concurrent.futures import ProcessPoolExecutor
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

O = Path(__file__).resolve().parents[1]
M = json.loads((O / 'model-index.json').read_text()); Q = M['parts']
MX = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
TIGHT, NEAR = 0.3, 0.5
_P = {}


def P(n):
    if n not in _P:
        s = TopoDS_Shape(); assert BRepTools.Read_s(s, str(O / 'cache' / (n + '.brep')), BRep_Builder()); _P[n] = s
    return _P[n]


def dist(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    return d.Value() if d.IsDone() else None


def near(b, c, gap):
    return all(min(b[i + 3], c[i + 3]) - max(b[i], c[i]) > -gap for i in range(3))


physical = [n for n, q in Q.items() if q['kind'] != 'RESERVE']


def motion(job):
    mode, m = job
    x = MX[m]
    roles = ['hook', 'servo_wheel', 'horn_fastener'] if mode == 'hook' else ['gate', 'gate_wheel', 'gate_horn_fastener']
    moving = [n for n in physical if Q[n]['module'] == m and Q[n]['role'] in roles]
    fixed = [n for n in physical if n not in moving]
    pivot = (x + 132, 0, 88) if mode == 'hook' else (x + (36.5 if m == 'HEAD' else 135), 0, 60)
    top = 75 if mode == 'hook' else 90
    best = {}
    for a in sorted(set(list(range(0, top + 1, 2)) + [top])):
        angle = -a if mode == 'hook' or m == 'ABDOMEN' else a
        for n in moving:
            sh = B.rot(P(n), pivot, (0, 1, 0), angle); bb = B.bounds(sh)
            for f in fixed:
                if not near(bb, Q[f]['bounds_mm'], NEAR):
                    continue
                d = dist(sh, P(f))                      # smallest gap that is not a contact (a stop touches at 0)
                if d is not None and d > 1e-4 and ((n, f) not in best or d < best[(n, f)][0]):
                    best[(n, f)] = (d, a)
    return [dict(check=f'{mode} {m} 0..{top} deg', a=n, b=f, min_gap_mm=round(d, 3), at_deg=a)
            for (n, f), (d, a) in best.items() if d < TIGHT]


def static(m):
    names = [n for n in physical if Q[n]['module'] == m]
    rows = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not near(Q[a]['bounds_mm'], Q[b]['bounds_mm'], NEAR):
                continue
            d = dist(P(a), P(b))
            if d is not None and 1e-4 < d < TIGHT:
                rows.append(dict(check=f'static {m}', a=a, b=b, min_gap_mm=round(d, 3)))
    return rows


def docked(_):
    rows = []
    for m1, m2 in (('HEAD', 'CHEST'), ('CHEST', 'ABDOMEN')):
        A = [n for n in physical if Q[n]['module'] == m1]; C = [n for n in physical if Q[n]['module'] == m2]
        for a in A:
            for c in C:
                if near(Q[a]['bounds_mm'], Q[c]['bounds_mm'], NEAR):
                    d = dist(P(a), P(c))
                    if d is not None and 1e-4 < d < TIGHT:
                        rows.append(dict(check=f'docked {m1}+{m2}', a=a, b=c, min_gap_mm=round(d, 3)))
    return rows


def hook_capture(m):
    """Follower short of home by dx (catch sleeve dx further back): the hook closes from -75 to 0 deg. 'free' if the claw
    passes the sleeve; 'lead-in' if it first meets the sleeve no more than 45 deg above its centre line, so the contact
    pushes the sleeve forward (-x) at least as hard as down, and the closing hook draws the follower in; else 'stops'
    (the claw lands on top of the sleeve)."""
    x = MX[m]; f = {'HEAD': 'CHEST', 'CHEST': 'ABDOMEN'}[m]
    hook, sleeve, pv = P(f'{m}_direct_hook'), P(f'{f}_catch_sleeve'), (x + 132, 0, 88)
    sb = B.bounds(sleeve)
    rows = []
    for k in range(0, 31):
        dx = k / 10; sl = B.move(sleeve, dx=dx); first = None
        for a in range(75, -1, -1):
            sh = B.rot(hook, pv, (0, 1, 0), -a)
            if (B.common_volume(sh, sl) or 0) > 1e-4:
                c = B.bounds(B.common(sh, sl))
                up = math.degrees(math.atan2((c[2] + c[5]) / 2 - (sb[2] + sb[5]) / 2, (c[0] + c[3]) / 2 - ((sb[0] + sb[3]) / 2 + dx)))
                first = (a, up); break
        rows.append(dict(dx_mm=dx, result='free' if first is None else 'lead-in' if first[1] <= 45 else 'stops',
                         first_contact_deg=None if first is None else first[0],
                         contact_above_sleeve_centre_deg=None if first is None else round(first[1], 1)))
    lead = [r['dx_mm'] for r in rows if r['result'] != 'stops']
    return dict(hook=m, rows=rows, free_to_mm=max([r['dx_mm'] for r in rows if r['result'] == 'free'], default=None),
                lead_in_to_mm=max(d for d in lead if all(r['result'] != 'stops' for r in rows if r['dx_mm'] <= d)))


if __name__ == '__main__':
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == M['source_step_sha256']
    jobs = [('gate', 'HEAD'), ('gate', 'ABDOMEN'), ('hook', 'HEAD'), ('hook', 'CHEST')]
    with ProcessPoolExecutor(6) as ex:
        f1 = [ex.submit(motion, j) for j in jobs]
        f2 = [ex.submit(static, m) for m in MX]
        f3 = ex.submit(docked, None)
        f4 = [ex.submit(hook_capture, m) for m in ('HEAD', 'CHEST')]
        rows = [r for f in f1 + f2 for r in f.result()] + f3.result()
        capture = [f.result() for f in f4]
    rows.sort(key=lambda r: r['min_gap_mm'])
    out = dict(source_step_sha256=M['source_step_sha256'], physical_test=False, tight_mm=TIGHT, pairs_under_tight=len(rows),
               rows=rows, hook_capture=capture, note='Minimum distance between parts that are not in contact by design (gap > 0.0001 mm). '
               'Under 0.3 mm an FDM print can close the gap. Moving parts at 2 deg steps.')
    (O / 'verification/clearance.json').write_text(json.dumps(out, indent=2))
    for r in rows:
        print(r)
    print('pairs under', TIGHT, 'mm:', len(rows))
    for c in capture:
        print(c['hook'], 'claw passes free up to', c['free_to_mm'], 'mm short; lead-in up to', c['lead_in_to_mm'], 'mm')
