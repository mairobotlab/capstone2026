"""Printable without supports (except the funnel and docking-guide slopes): revision R36E = R36D +
  1. each folding gate (HEAD, ABDOMEN) split into a flat FLAP and a HINGE, joined by four M3x8
     countersunk screws and M3 nuts. The hinge carries the tube, journals, horn disc, stop arm and a
     full-width spine on the inner side (z 40..63.8); the spine's top edge, 0.2 mm under the roof, is
     the new inward stop, replacing the rail strips below, and its bottom face is the print base.
  2. lower rails: everything that stood proud of the passage walls (|y| < 40: gate stop strips and
     bearing-housing lips, 0.5-1.5 mm) is cut back, so each rail prints flat on its passage wall.
  3. roof (upper base): the 2 mm lip below the roof at the HEAD/CHEST rear (z < 64) is cut back, so the
     roof prints flat on its underside.
  4. assembly paths through the hinge: the 5.2 mm pivot bore is open from the hinge's far end up to the
     servo's centre screw, for the screw and the long driver (the spine crossed it, and on HEAD the stop
     arm closed its far end), and a 6.1 mm passage along each M3x12 horn bolt lets the bolt head in from
     the journal side past the thrust collar and the spine to its seat.
  5. HEAD right rail: a 3.4 x 2.2 mm slot through its bearing bridge above the gate's stop arm, so the gate
     can be lowered into its bearings (the arm, 15 mm below the axis at the -y end, sat under the bridge
     and trapped the gate). The 90 deg stop is at the arm's tip (x 21.5..27) and is unchanged.
  6. HEAD gate bearing cross bolts (M3x20 above each journal): the rails get a channel for the bolt head
     along its insertion path (a 0.6 mm post corner on the left rail and a 0.1 mm skin on the right one
     stood in the way).
  7. roof: the slot for each of the four captive M2.5 nuts under the motor driver is opened to the nut's
     corner width + 0.2 mm (5.97 mm) from the seat out to +x (it narrowed to 5.3 mm, less than the nut).
     (print/source/build_assembly.py checks these paths.)
Needs cad/cache (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json and the cache
BREPs of the changed parts. Then run export_prints.py and the audits (see cad/README.md).

    python cad/source/support_free.py
"""
from pathlib import Path
import gzip, hashlib, json, math
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

O = Path(__file__).resolve().parents[1]
# gate axis (global x), z 60, and the inner side (+1: passage is at +x of the flap)
GATE = {'HEAD': (36.5, +1), 'ABDOMEN': (435.0, -1)}
AXIS_Z = 60.0
FLAP_T = 1.5                  # half thickness of the flap (3 mm)
TUBE_R = 4.0                  # the hinge tube; the flap's top edge follows it
HALF_W = 39.5                 # flap half width
WINDOW = {'HEAD': (31.0, 55.0)}   # HEAD flap window |y| < 31 up to z 55: its thin top bar above is dropped
SPINE = 5.0                   # spine thickness on the inner side
SPINE_Z = (40.0, 63.8)        # roof underside is at z 64: 0.2 mm gap, closed-side (inward) stop
BOLTS_Z = (44.0, 52.0)        # two per side, at y = +-35.5
BOLT_Y = 35.5
CSK_D, HOLE_D, NUT_AF, NUT_H, POCKET = 6.72, 3.2, 5.5, 2.4, 2.6
BORE_R = 2.6                  # pivot bore of the gate tube (5.2 mm)
HEAD_GAP = 0.2                # radial clearance round a horn bolt head in its passage
ARM_SLOT = {'HEAD_lower_R': (36.5 - 1.7, 36.5 + 1.7, -50.2, -48.0, 63.9, 70.0)}   # over the stop arm (x 35..38, y -50..-46.6)
NOTE_FLAP = ('Gate flap, printed flat. Joined to the hinge by four M3x8 countersunk screws (ISO 10642) from the outer face '
             'and M3 nuts in the hinge tabs.')
NOTE_HINGE = ('Gate hinge: tube with journals, horn disc, stop arm and inner spine (printed on the spine bottom face). '
              'The spine top edge sits 0.2 mm under the roof and is the closed-side (inward) stop.')


def hexprism_x(x0, x1, y, z, af):
    """Hex along x, flats facing +-z."""
    r = af / math.sqrt(3)
    pts = [(y + r * math.cos(math.radians(60 * k)), z + r * math.sin(math.radians(60 * k))) for k in range(6)]
    return B.prism([(x0, py, pz) for py, pz in pts], (x1 - x0, 0, 0))


def cone_x(x0, r0, r1, h, y, z, sign):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x0, y, z), gp_Dir(sign, 0, 0)), r0, r1, h).Shape()


def split_gate(gate, ax, s, window, horn, screw):
    """Returns flap, hinge and the fasteners {name: shape} for one gate. horn: bounds of the M3x12 horn bolts,
    screw: bounds of the servo's centre screw (at +y)."""
    inner, outer = ax + s * FLAP_T, ax - s * FLAP_T
    lo, hi = min(inner, inner + s * SPINE), max(inner, inner + s * SPINE)
    region = B.box(ax - 30, ax + 30, -HALF_W, HALF_W, -1, AXIS_Z)     # the flap's width, below the axis
    tube = B.cyly(ax, -HALF_W - 1, AXIS_Z, TUBE_R, 2 * HALF_W + 2)
    flap = B.cut(B.common(gate, region), tube)
    if window:
        flap = B.cut(flap, B.box(ax - 30, ax + 30, -window[0], window[0], window[1], AXIS_Z))
    hinge = B.fuse(B.cut(gate, region), B.common(gate, B.common(region, tube)), B.box(lo, hi, -HALF_W, HALF_W, *SPINE_Z))
    hinge = B.cut(hinge, B.cyly(ax, -HALF_W - 20, AXIS_Z, BORE_R, screw[1] + HALF_W + 20))
    for b in horn:                                   # head at the -y end (b[1]), shank towards +y
        L = b[4] - b[1]
        hinge = B.cut(hinge, B.cyly((b[0] + b[3]) / 2, b[1] - L - 3, (b[2] + b[5]) / 2, (b[5] - b[2]) / 2 + HEAD_GAP, L + 3))
    parts = {}
    for sy in (1, -1):
        for z in BOLTS_Z:
            y = sy * BOLT_Y
            face = hi if s > 0 else lo                                  # tab inner face
            hole = B.cylx(min(outer, face) - 1, y, z, HOLE_D / 2, abs(face - outer) + 2)
            csk = cone_x(outer - s * 0.01, CSK_D / 2 + 0.01, HOLE_D / 2, (CSK_D - HOLE_D) / 2, y, z, s)
            pocket = hexprism_x(face - s * POCKET, face + s * 0.01, y, z, NUT_AF + 0.2)
            flap = B.cut(flap, hole, csk)
            hinge = B.cut(hinge, hole, pocket)
            screw = B.fuse(cone_x(outer, CSK_D / 2 - 0.05, 1.5, (CSK_D - 3) / 2 - 0.05, y, z, s),   # head just inside the countersink
                           B.cylx(min(outer, outer + s * 8), y, z, 1.5, 8))
            nut = B.cut(hexprism_x(face - s * (POCKET - 0.1), face - s * (POCKET - 0.1 - NUT_H), y, z, NUT_AF), B.cylx(face - 10, y, z, 1.5, 20))
            parts[f'gate_joint_M3x8_csk_{sy * BOLT_Y:g}_{z:g}'] = screw
            parts[f'gate_joint_nut_{sy * BOLT_Y:g}_{z:g}'] = nut
    return flap, hinge, parts


def unify(s):
    """Merge coplanar faces left by the booleans (else the mesher can leave the STL open)."""
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True)
    u.Build()
    return u.Shape()


def read(n):
    s = TopoDS_Shape()
    assert BRepTools.Read_s(s, str(O / 'cache' / (n + '.brep')), BRep_Builder())
    return s


def build(Q, shapes):
    """new {name: (shape, index entry)}, changed {name: shape}, removed [names]"""
    new, changed, removed = {}, {}, []
    for mod, (ax, s) in GATE.items():
        g = f'{mod}_folding_gate'
        horn = [Q[n]['bounds_mm'] for n in sorted(Q) if n.startswith(f'{mod}_gate_horn_bolt_M3x12_')]
        assert len(horn) == 2 and all(b[4] - b[1] > 10 for b in horn), horn
        screw = Q[f'{mod}_gate_OEM_centre_screw']['bounds_mm']
        flap, hinge, fasteners = split_gate(shapes[g], ax, s, WINDOW.get(mod), horn, screw)
        removed.append(g)
        new[f'{mod}_gate_flap'] = (flap, dict(Q[g], note=NOTE_FLAP))
        new[f'{mod}_gate_hinge'] = (hinge, dict(Q[g], note=NOTE_HINGE))
        for n, sh in fasteners.items():
            new[f'{mod}_{n}'] = (sh, dict(kind='HARDWARE_REF', role='gate_horn_fastener', module=mod, source_url=None,
                                          note='Gate flap joint, M3x8 countersunk ISO 10642 / M3 nut AF5.5 H2.4; turns with the gate.'))
    for mod in ('HEAD', 'CHEST', 'ABDOMEN'):
        mx = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}[mod]
        for side, sy in (('L', 1), ('R', -1)):
            n = f'{mod}_lower_{side}'
            cut = B.box(mx - 60, mx + 210, -40, 40, -1, 80)     # passage between the walls
            v = B.common_volume(shapes[n], cut)
            if v and v > 1e-3:
                changed[n] = B.cut(shapes[n], cut)
        n = f'{mod}_upper_base'
        v = B.common_volume(shapes[n], B.box(mx - 60, mx + 210, -110, 110, 50, 64))
        if v and v > 1e-3:
            changed[n] = B.cut(shapes[n], B.box(mx - 60, mx + 210, -110, 110, 50, 64))
    for mod in ('HEAD',):                             # head at -x, inserted along +x (ABDOMEN: see Design-Notes)
        for bn in sorted(n for n in Q if n.startswith(f'{mod}_gate_bearing_bolt_M3x20_')):
            b = Q[bn]['bounds_mm']; L = b[3] - b[0]
            rail = f"{mod}_lower_{'L' if b[1] + b[4] > 0 else 'R'}"
            ch = B.cylx(b[0] - L - 3, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2, (b[5] - b[2]) / 2 + HEAD_GAP, L + 3)
            s = changed.get(rail, shapes[rail]); v = B.common_volume(s, ch) or 0
            assert v < 5, (bn, v)                                           # a clearance cut, not a redesign
            if v > 1e-6:
                changed[rail] = B.cut(s, ch)
    for mod in ('HEAD', 'CHEST', 'ABDOMEN'):          # nut slides in along +x, corners at +-y
        n = f'{mod}_upper_base'
        for nn in sorted(k for k in Q if k.startswith(f'{mod}_driver_nut_')):
            b = Q[nn]['bounds_mm']; yc = (b[1] + b[4]) / 2; w = (b[4] - b[1]) / 2 + 0.1
            bx = B.box((b[0] + b[3]) / 2, b[3] + 6, yc - w, yc + w, b[2], b[5] + 0.05)
            s = changed.get(n, shapes[n]); v = B.common_volume(s, bx) or 0
            assert v < 5, (nn, v)
            if v > 1e-6:
                changed[n] = B.cut(s, bx)
    for n, bx in ARM_SLOT.items():
        s = changed.get(n, shapes[n])
        assert B.common_volume(s, B.box(*bx)) > 1, n                  # the bridge is there to cut
        changed[n] = B.cut(s, B.box(*bx))
    changed = {n: unify(s) for n, s in changed.items()}
    new = {n: (unify(s), q) for n, (s, q) in new.items()}
    return new, changed, removed


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36D', 'expects R36D'
    parent = M['source_step_sha256']
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
    shapes = {n: read(n) for n in Q}
    new, changed, removed = build(Q, shapes)
    for n in removed:
        del shapes[n]
    shapes.update(changed)
    shapes.update({n: s for n, (s, _) in new.items()})
    # nothing may overlap a new or changed part (reserves included); docked pairs: audit_r36.py
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    own = {n: (new[n][1]['module'] if n in new else Q[n]['module']) for n in shapes}
    pairs_ok = {(a, b) for m in GATE for a in (f'{m}_gate_flap', f'{m}_gate_hinge') for b in shapes if '_gate_joint_' in b and b.startswith(m)}
    for n in list(changed) + list(new):
        for m, t in shapes.items():
            if m == n or own[m] != own[n] or (n, m) in pairs_ok or (m, n) in pairs_ok:
                continue
            b, c = bb[n], bb[m]
            if all(min(b[i + 3], c[i + 3]) - max(b[i], c[i]) > 1e-6 for i in range(3)):
                v = B.common_volume(shapes[n], t)
                assert v is not None and v <= 1e-3, f'{n} overlaps {m} ({v} mm3)'
    parts = {n: q for n, q in Q.items() if n not in removed}
    for n, s in list(changed.items()) + [(n, s) for n, (s, _) in new.items()]:
        q = dict(Q[n]) if n in Q else dict(new[n][1])
        q.update(bounds_mm=B.bounds(s), volume_mm3=B.volume(s), solids=B.n_solids(s), valid=True, reference_open_shells=0)
        assert q['solids'] == 1, n
        parts[n] = q
        BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))
    for n in removed:
        (O / 'cache' / (n + '.brep')).unlink()
    step = O / 'MASCOT.step'
    B.export_step(step, shapes, 'MASCOT R36E')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    printed = {m: sum(1 for q in parts.values() if q['kind'] == 'PRINT' and q['module'] == m) for m in ('HEAD', 'CHEST', 'ABDOMEN')}
    M.update(revision='R36E', parent_step_sha256=parent, source_step_sha256=sha, parts=parts,
             printed_count=sum(printed.values()), printed_per_module=printed)
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36E written:', sha, f'({len(changed)} changed, {len(new)} new, {len(removed)} removed; printed {printed})')
