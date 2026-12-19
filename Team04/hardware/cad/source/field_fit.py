"""Fixes from the clearance, floor-step and assembly checks: revision R36F = R36E +
  1. ground clearance: the rails, the HEAD funnel and the gate flaps end at z 7 (the passage walls and flaps
     ended at z 2, the funnel at z 6). Resting on two wheels and one skid the robot leans 0.82 deg, and a
     wall 75 mm from the axle came down to 0.9 mm above the floor; a 2 mm floor step stopped it.
  2. skids: each cone post (tip z 0.5) is replaced by a rocker, an R15 arc in x (tip z 0.5 at the same x,
     tip line |y| 66.5..72.5), so the skid rides up a step instead of catching on it. Its inner face rises at
     45 deg to the base plate: it prints without support on the rail's passage wall, and it clears the
     lower bolts' washers at (92/112, +-53).
  3. docking socket slot (CHEST, ABDOMEN front): 8.3 -> 8.8 mm wide for the 8 mm rod (0.4 mm a side).
  4. hook: claw inner face R27.7 -> R28.1 about the pivot (0.6 mm round the catch sleeve, was 0.2) with a
     1.2 mm lead-in at the claw tip, and the bore on the 5 mm sleeve r2.6 -> r2.75.
  5. gate journals: the tube is r3.75 (was r4) from |y| 39.5 through the rail bearings (radial clearance 0.45
     to the cradle and the cross bolt, was 0.2; the 0.55 mm axial play can no longer slide the r4 tube into the
     cradle), and the thrust collars start at |y| 44.95 (was 44.55; 0.55 to the bearing face, 0.45 to the cross
     bolt, was 0.15 / 0.05). On the R side the collar turns in a r6.2 pocket of the rail up to |y| 46: there it
     is r5.6 (was r6, 0.2 radial).
     hook: the hub and claw faces next to the washers are set back 0.2 mm a side (4.2 wide between washer faces
     5.0 apart; was 4.6, 0.2 a side).
  6. ABDOMEN gate cross bolts: turned round, head at the rear (+x) and the nut at the front, so the bolt goes
     in from behind the robot (from the front its head had 18.5 mm, it needs 23). The rails' rear ends get a
     6.1 mm channel, open to the top, for the head (on R it passes through the rear bar of the frame round the bearing), and the
     nut's seat in the passage wall is opened to the top (a 0.25 mm edge of the wall stood in its corners).
Needs cad/cache of R36E (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json and the cache
BREPs of the changed parts. Then run export_prints.py and the audits (see cad/README.md).

    python cad/source/field_fit.py
"""
from pathlib import Path
import gzip, hashlib, json, math
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir, gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from support_free import unify, read, GATE, AXIS_Z

O = Path(__file__).resolve().parents[1]
MX = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
FLOOR_Z = 7.0
SKIDS = [(40.0, 1), (110.0, -1)]          # module-local x, side (+1: lower_L) of the old cone posts at |y| 68
ROCKER_R, TIP_Z = 15.0, 0.5
ROCKER_Y = (66.5, 72.5)                   # tip line |y| (centre 69.5)
PLATE_Z = 10.1                            # base plate underside
SLOT_HW, SLOT_Y, SLOT_Z = 4.4, 58.0, (36.5, 49.5)
PIVOT = (132.0, 88.0)                     # hook axis, module-local x, z
CLAW_R, LEAD, LEAD_DEG = 28.1, 1.2, 10.0  # claw face radius; lead-in depth, starts LEAD_DEG below the pivot level
HOOK_BORE = 2.75
HOOK_FACES = (-30.3, -25.7)               # hub and claw faces (4.6 wide) between washers 5.0 apart
HOOK_RECESS = 0.2
JOURNAL_R, JOURNAL_Y, COLLAR_Y = 3.75, 39.5, 44.95
COLLAR_R, POCKET_Y = 5.6, 46.3            # R side: the collar turns in the rail's r6.2 pocket up to |y| 46


def mirror_x(s, x0):
    t = gp_Trsf(); t.SetMirror(gp_Ax2(gp_Pnt(x0, 0, 0), gp_Dir(1, 0, 0)))
    return BRepBuilderAPI_Transform(s, t, True).Shape()


def rocker(x, sy):
    """R15 arc in x, tip z0.5; tip line |y| 66.5..72.5, inner face at 45 deg up to the plate (|y| 56.6 at z 10.2)."""
    y_out, y_bot = ROCKER_Y[1], ROCKER_Y[0] - 0.1
    top = PLATE_Z + 0.1
    y_top = y_bot - (top - (TIP_Z - 0.1))
    wedge = B.prism([(x - 20, sy * y, z) for y, z in ((y_top, top), (y_out, top), (y_out, TIP_Z - 0.1), (y_bot, TIP_Z - 0.1))], (40, 0, 0))
    arc = B.cyly(x, -80 if sy < 0 else 40, TIP_Z + ROCKER_R, ROCKER_R, 40)
    return B.common(wedge, arc)


def claw_cut(px):
    """Everything inside the claw face: R28.1 below the crossbar, opening to R29.3 at the tip (lead-in)."""
    face = B.common(B.cyly(px, -60, PIVOT[1], CLAW_R, 60), B.box(px + 18, px + 40, -60, 0, 76, 92.4))
    t0 = math.degrees(math.asin((PIVOT[1] - 78.5) / CLAW_R))             # claw tip, deg below the pivot level
    pts = []
    for k in range(0, 15):
        t = LEAD_DEG + k                                                   # to ~5 deg past the tip
        r = CLAW_R + LEAD * (t - LEAD_DEG) / (t0 - LEAD_DEG)
        pts.append((px + r * math.cos(math.radians(t)), PIVOT[1] - r * math.sin(math.radians(t))))
    pts += [(px + 24 * math.cos(math.radians(t)), PIVOT[1] - 24 * math.sin(math.radians(t))) for t in (LEAD_DEG + 14, LEAD_DEG)]
    return B.fuse(face, B.prism([(x, -60, z) for x, z in pts], (0, 60, 0)))


def cut_small(s, tool, vmax, what):
    v = B.common_volume(s, tool) or 0
    assert 1e-3 < v < vmax, (what, v)
    return B.cut(s, tool), v


def build(Q, shapes):
    """changed {name: shape}, log {what: removed mm3}"""
    ch, log = {}, {}
    g = lambda n: ch.get(n, shapes[n])
    for mod, mx in MX.items():
        for side in ('L', 'R'):
            n = f'{mod}_lower_{side}'
            ch[n], log[f'{n} below z{FLOOR_Z:g}'] = cut_small(g(n), B.box(mx - 60, mx + 230, -120, 120, -1, FLOOR_Z), 4000, n)
        for x, sy in SKIDS:
            n = f"{mod}_lower_{'L' if sy > 0 else 'R'}"
            post = B.box(mx + x - 7, mx + x + 7, sy * 61, sy * 75, -1, PLATE_Z)       # the cone post left above z 7
            s, log[f'{n} cone post x{x:g}'] = cut_small(g(n), post, 400, n)
            ch[n] = B.fuse(s, rocker(mx + x, sy))
        if mod != 'HEAD':
            for side, sy in (('L', 1), ('R', -1)):
                n = f'{mod}_lower_{side}'
                slot = B.box(mx - 1, mx + 24.5, sy * SLOT_Y - SLOT_HW, sy * SLOT_Y + SLOT_HW, *SLOT_Z)
                ch[n], log[f'{n} socket slot'] = cut_small(g(n), slot, 250, n)
        if mod != 'ABDOMEN':
            n, px = f'{mod}_direct_hook', mx + PIVOT[0]
            ch[n], log[f'{n} bore'] = cut_small(g(n), B.cyly(px, -60, PIVOT[1], HOOK_BORE, 60), 30, n)
            ch[n], log[f'{n} claw'] = cut_small(g(n), claw_cut(px), 250, n)
            for y0, sy in ((HOOK_FACES[0], 1), (HOOK_FACES[1], -1)):         # faces facing the washers, 0.2 back
                ys = sorted((y0, y0 + sy * HOOK_RECESS))
                faces = B.fuse(B.cyly(px, ys[0], PIVOT[1], 4.0, ys[1] - ys[0]), B.box(px + 18, px + 40, *ys, 76, 100))
                ch[n], log[f'{n} faces {y0:g}'] = cut_small(g(n), faces, 40, n)
    for mod, (ax, _) in GATE.items():
        n = f'{mod}_gate_flap'
        ch[n], log[f'{n} below z{FLOOR_Z:g}'] = cut_small(g(n), B.box(ax - 30, ax + 30, -60, 60, -1, FLOOR_Z), 1500, n)
        n = f'{mod}_gate_hinge'
        for sy in (1, -1):
            y0, y1 = sorted((sy * JOURNAL_Y, sy * COLLAR_Y))
            ring = B.cut(B.cyly(ax, y0, AXIS_Z, 6.6, y1 - y0), B.cyly(ax, y0 - 1, AXIS_Z, JOURNAL_R, y1 - y0 + 2))
            ring = B.cut(ring, B.box(ax - 7, ax + 7, -JOURNAL_Y - 0.4, JOURNAL_Y + 0.4, 0, 80))   # |y| < 39.9: tube skin only
            ring = B.fuse(ring, B.cut(B.cyly(ax, y0, AXIS_Z, 4.1, y1 - y0), B.cyly(ax, y0 - 1, AXIS_Z, JOURNAL_R, y1 - y0 + 2)))
            ch[n], log[f'{n} journal {sy:+d}'] = cut_small(g(n), ring, 80, n)
        pocket = B.cut(B.cyly(ax, -POCKET_Y, AXIS_Z, 6.6, POCKET_Y - COLLAR_Y), B.cyly(ax, -POCKET_Y - 1, AXIS_Z, COLLAR_R, POCKET_Y - COLLAR_Y + 2))
        ch[n], log[f'{n} collar in R pocket'] = cut_small(g(n), pocket, 40, n)
    for bn in sorted(k for k in Q if k.startswith('ABDOMEN_gate_bearing_bolt_M3x20_')):
        nn = bn.replace('bolt_M3x20', 'plain_nut')
        b = Q[bn]['bounds_mm']; mid = (b[0] + b[3]) / 2
        assert b[3] - b[0] == 23 and Q[nn]['bounds_mm'][0] > mid, (bn, b)     # head at -x, nut at +x (R36E)
        ch[bn], ch[nn] = mirror_x(shapes[bn], mid), mirror_x(shapes[nn], mid)
        yc, zc, rh = (b[1] + b[4]) / 2, (b[2] + b[5]) / 2, (b[5] - b[2]) / 2
        rail = f"ABDOMEN_lower_{'L' if yc > 0 else 'R'}"
        path = B.fuse(B.cylx(b[3] - 3, yc, zc, rh + 0.2, 30),                # the head's way in from behind, open to
                      B.box(b[3] - 3, b[3] + 27, yc - rh - 0.2, yc + rh + 0.2, zc, 75))   # the top (no loose edge above it)
        v = B.common_volume(g(rail), path) or 0
        assert v < 150, (bn, v)                                               # a clearance cut, not a redesign
        if v > 1e-6:
            ch[rail] = B.cut(g(rail), path); log[f'{rail} head channel {bn[-3:]}'] = v
        nb = B.bounds(ch[nn]); w = (nb[4] - nb[1]) / 2 + 0.35                  # nut seat, open to the top
        seat = B.box(nb[0] - 0.3, nb[3], yc - w, yc + w, nb[2] - 0.3, 75)
        ch[rail], log[f'{rail} nut seat {bn[-3:]}'] = cut_small(g(rail), seat, 30, rail)
    return {n: unify(s) for n, s in ch.items()}, log


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36E', 'expects R36E'
    parent = M['source_step_sha256']
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
    shapes = {n: read(n) for n in Q}
    changed, log = build(Q, shapes)
    for k, v in log.items():
        print(f'  {k}: {v:.1f} mm3')
    shapes.update(changed)
    # nothing may overlap a changed part in its own robot (reserves included); docked pairs: audit_r36.py
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    ok = {(a, b) for m in GATE for a in (f'{m}_gate_flap', f'{m}_gate_hinge') for b in shapes if '_gate_joint_' in b and b.startswith(m)}
    for n in changed:
        for m, t in shapes.items():
            if m == n or Q[m]['module'] != Q[n]['module'] or (n, m) in ok or (m, n) in ok:
                continue
            b, c = bb[n], bb[m]
            if all(min(b[i + 3], c[i + 3]) - max(b[i], c[i]) > 1e-6 for i in range(3)):
                v = B.common_volume(shapes[n], t)
                assert v is not None and v <= 1e-3, f'{n} overlaps {m} ({v} mm3)'
    parts = dict(Q)
    for n, s in changed.items():
        q = dict(Q[n])
        q.update(bounds_mm=B.bounds(s), volume_mm3=B.volume(s), solids=B.n_solids(s), valid=True, reference_open_shells=0)
        assert q['solids'] == 1, n
        parts[n] = q
    for n, s in changed.items():                     # only once every part has passed
        BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))
    for n in parts:
        if n.startswith('ABDOMEN_gate_bearing_'):
            parts[n] = dict(parts[n], note='Gate bearing cross bolt over the journal: head at the rear (+x), inserted from behind; nut at the front.')
    step = O / 'MASCOT.step'
    B.export_step(step, shapes, 'MASCOT R36F')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    M.update(revision='R36F', parent_step_sha256=parent, source_step_sha256=sha, parts=parts)
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36F written:', sha, f'({len(changed)} changed)')
