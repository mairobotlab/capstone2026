"""R3 = R2 with the motor cap bolted through the middle of its clamp.

R2 moved the clamp from the open gearbox onto the motor can (y 76-83.5) but kept R36J's bolts and nuts at
y 90.5, 7-14.5 mm ahead of it. Tightening tipped the cap nose-down onto the rail: the can was held on one line,
the cap's rear lifted 0.4 mm off it, and the can got about a third of the bolt force. Here the bolts go through
the middle of the clamp (y 79.75): the nut track gets its stop there, the old holes and the track ahead of the
stop are filled, and the cap is one block over the can. Its ears stop on the rail after squeezing the can by
SQUEEZE, so a fully tightened cap always clamps the same (the trial pack has 0.10 / 0.25 / 0.40 mm caps; the
set takes the one the trial picks). Nothing else changes: the other 10 prints are R2's files.

    conda run -n mascot python hardware/cad/source/build_assembly_r3.py
"""
import hashlib
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

import cadlib as B
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from prototype_motor_can_clamp import export_stl, placement, rigid
from step_io import read_parts

HW = Path(__file__).resolve().parents[2]
CAD = HW / 'cad'
R2 = CAD / 'prototypes/easy-assembly-r2'
OUT = CAD / 'prototypes/easy-assembly-r3'
SUPPLIER = HW / 'parts/research/DCGM-N20-12V-EN-200RPM-3D/DCGM-N20-12V-EN-200RPM/GM12-N20-BBR-298-10D.STEP'
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
SIDES = {1: 'L', -1: 'R'}

# HEAD's +y motor, in assembly mm (the others are placed copies, as in R2). Measured on R2's HEAD_lower_L:
# track void x 55..66.41 / 83.59..95 at z 14.1..16.7 (floor top, overhang underside), stop face y 93.36,
# floor underside z 10.1, pedestal top z 30, window under the track mouth y 60..75.
X_BOLTS = (63.0, 87.0)
Y_BOLT, Y_OLD = 79.75, 90.5          # middle of the can clamp (y 76..83.5); R2's bolt line
TRACK_Z = (14.1, 16.7)
NUT_AF = 5.8                         # R2's stop: a regular M3 nut (AF 5.5) with 0.15 mm a side, corners on +-x
SQUEEZE = 0.25
REGION = (55, 98, 60, 97, 8, 45)     # every change is inside this box (placed per motor)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    shape = TopoDS_Shape()
    assert BRepTools.Read_s(shape, str(path), BRep_Builder()) and BRepCheck_Analyzer(shape).IsValid(), path
    return shape


def hex_x(x, y, af, z0, z1):
    r = af / math.sqrt(3)
    return B.prism_xy([(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))
                       for a in range(0, 360, 60)], z0, z1)


def lower_r3(rail, dx, side):
    put = lambda s: placement(s, dx, side)
    fills, cuts = [], []
    for x in X_BOLTS:
        x0, x1 = (60.0, 66.45) if x < 75 else (83.55, 90.0)
        fills += [B.box(x0, x1, Y_BOLT, 93.4, 14.0, 16.8),          # the track ahead of the new stop
                  B.cylz(x, Y_OLD, 10.1, 1.7, 30.0 - 10.1)]          # R2's bolt hole
        cuts += [hex_x(x, Y_BOLT, NUT_AF, *TRACK_Z),                 # the stop: half a nut pocket
                 B.cylz(x, Y_BOLT, 10.0, 1.65, 20.1)]                # Ø3.3 through floor and pedestal
    rail = B.fuse(rail, *[put(s) for s in fills])
    return B.cut(rail, *[put(s) for s in cuts])


def cap_r3(squeeze, marks):
    """Ears y 74.5..85 stop on the pedestal top after squeezing a nominal Ø12 can by `squeeze`; the bridge's R6
    arc (y 76..83.5, over the rail's cradle) is the only face that touches the can. `marks` grooves on the
    +x ear's front face say which squeeze it is."""
    z0 = 30.0 + squeeze
    cap = B.fuse(B.box(60, 68, 74.5, 85.0, z0, 39.0), B.box(82, 90, 74.5, 85.0, z0, 39.0),
                 B.cut(B.box(68, 82, 76.0, 83.5, 33.5, 39.0), B.cyly(75, 75.9, 30, 6.0, 7.7)))
    cap = B.cut(cap, *[B.cylz(x, Y_BOLT, 29, 1.65, 12) for x in X_BOLTS])
    for k in range(marks):
        cap = B.cut(cap, B.box(83.5 + 2 * k, 84.5 + 2 * k, 84.4, 85.1, z0 - .1, 39.1))
    return cap


def nut(x, y=Y_BOLT):
    """A regular M3 nut (AF 5.5, 2.4 thick) lying on the floor, corners on +-x as the track holds it."""
    return B.cut(hex_x(x, y, 5.5, TRACK_Z[0], TRACK_Z[0] + 2.4), B.cylz(x, y, TRACK_Z[0] - .1, 1.5, 2.6))


def bolt(x, top=39.0):
    """M3x30 socket head: head Ø5.5 x 3 on the cap's top, thread Ø3 below (tightened, the cap and bolt sit
    SQUEEZE lower: top = 39 - SQUEEZE)."""
    return B.fuse(B.cylz(x, Y_BOLT, top - 30, 1.5, 30), B.cylz(x, Y_BOLT, top, 2.75, 3.0))


SUPERSEDED = ('motor_cap', 'N20_12V_EN_REF')   # R36J's caps, their bolts and nuts, and its FIT0484 motor envelope
INDEX = json.loads((CAD / 'model-index.json').read_text())['parts']


def master_near(bounds, pad=1.0):
    """R36J's purchased parts, references and cable reserves whose box comes within pad of bounds (printed parts
    are R2/R3's, checked separately)."""
    out = {}
    for n, p in INDEX.items():
        b = p['bounds_mm']
        if p['kind'] == 'PRINT' or any(s in n for s in SUPERSEDED):
            continue
        if all(b[k] < bounds[k + 3] + pad and b[k + 3] > bounds[k] - pad for k in range(3)):
            out[n] = load(CAD / 'cache' / f'{n}.brep')
    return out


def gap(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    d.Perform()
    assert d.IsDone()
    return d.Value()


def overlap(a, b):
    v = B.common_volume(a, b)
    if v is None:
        raise ValueError('Boolean failed: not a pass')
    return max(0.0, v)


def outside_region(new, old, dx, side):
    """Volume of the change between old and new that lies outside the placed REGION (must be 0)."""
    keep_out = B.cut(B.box(-60, 520, -120, 120, -5, 140), placement(B.box(*REGION), dx, side))
    return overlap(B.cut(new, old), keep_out) + overlap(B.cut(old, new), keep_out)


def main():
    for d in ('brep', 'stl'):
        (OUT / d).mkdir(parents=True, exist_ok=True)
    r2_manifest = json.loads((R2 / 'manifest.json').read_text())
    r2_files = {f['file']: f['sha256'] for f in r2_manifest['files']}
    rotations = {r['name']: np.asarray(r['rotation_matrix'])
                 for p in json.loads((HW / 'print/layout/layout-checks.json').read_text())['modules'] for r in p['rows']}
    names = sorted(p.stem for p in (R2 / 'brep').glob('*.brep'))
    assert len(names) == 22
    shapes = {}
    for n in names:
        assert sha(R2 / 'brep' / f'{n}.brep') == r2_files[f'brep/{n}.brep'], n
        shapes[n] = load(R2 / 'brep' / f'{n}.brep')
    core = B.common(shapes['HEAD_lower_L'], B.box(*REGION))
    motor = read_parts(SUPPLIER)[0]['shape']
    report = {'r2_manifest_sha256': sha(R2 / 'manifest.json'), 'generator_sha256': sha(__file__),
              'squeeze_mm': SQUEEZE, 'bolt_y_mm': Y_BOLT, 'parts': {}, 'manufacturing_release': False}
    new = {}
    for module, dx in MODULES.items():
        for side, letter in SIDES.items():
            name = f'{module}_lower_{letter}'
            old = shapes[name]
            here = B.common(old, placement(B.box(*REGION), dx, side))
            same = overlap(B.cut(here, placement(core, dx, side)), here) + overlap(B.cut(placement(core, dx, side), here), placement(core, dx, side))
            assert same < 1e-3, f'{name}: motor seat differs from HEAD_lower_L, review before patching'
            print('building', name, flush=True)
            new[name] = lower_r3(old, dx, side)
            new[f'{module}_motor_cap_{side}'] = placement(cap_r3(SQUEEZE, 2), dx, side)

    print('verifying', flush=True)
    others = {n: s for n, s in shapes.items() if n not in new}
    from audit_motor_supplier_surfaces import placed_motor
    for module, dx in MODULES.items():
        for side, letter in SIDES.items():
            lname, cname = f'{module}_lower_{letter}', f'{module}_motor_cap_{side}'
            rail, cap = new[lname], new[cname]
            put = lambda s: placement(s, dx, side)
            for n in (lname, cname):
                assert BRepCheck_Analyzer(new[n]).IsValid() and B.n_solids(new[n]) == 1, n
            m = placed_motor(motor, dx, side)
            bolts = [put(bolt(x)) for x in X_BOLTS]
            tight = [put(bolt(x, 39.0 - SQUEEZE)) for x in X_BOLTS]
            nuts = [put(nut(x)) for x in X_BOLTS]
            row = {
                'change_outside_motor_region_mm3': outside_region(rail, shapes[lname], dx, side),
                'cap_to_rail_gap_mm': gap(cap, rail),
                'cap_to_motor_gap_mm': gap(cap, m),
                'rail_to_motor_gap_mm': gap(rail, m),
                'bolt_in_rail_mm3': sum(overlap(b, rail) for b in bolts),
                'bolt_in_cap_mm3': sum(overlap(b, cap) for b in bolts),
                'nut_in_rail_mm3': sum(overlap(n, rail) for n in nuts),
                # the stop holds the nut on the bolt: 0.2 mm further forward it would cut into the rail
                'nut_0p2_forward_in_rail_mm3': sum(overlap(put(nut(x, Y_BOLT + .2)), rail) for x in X_BOLTS),
                # the nut goes in sideways from the open outer edge of the track 2.85 mm behind the stop
                # (or from behind, out of the window), then slides forward into the stop
                'nut_side_entry_in_rail_mm3': sum(overlap(put(B.box(x - 8 if x < 75 else x - 3.3, x + 3.3 if x < 75 else x + 8,
                                                                     Y_BOLT - 5.6, Y_BOLT - .1, TRACK_Z[0] + .05, TRACK_Z[0] + 2.4)), rail)
                                                   for x in X_BOLTS),
                'nut_slide_to_stop_in_rail_mm3': sum(overlap(put(B.fuse(*[nut(x, Y_BOLT - d) for d in np.linspace(0, 2.85, 12)])), rail)
                                                     for x in X_BOLTS),
                'nut_rear_path_in_rail_mm3': sum(overlap(put(B.box(x - 3.2, x + 3.2, 70.0, Y_BOLT, TRACK_Z[0] + .05, TRACK_Z[0] + 2.4)), rail)
                                                  for x in X_BOLTS),
            }
            hard = tight + nuts + [cap]
            row['new_cap_bolts_nuts_vs_master_hardware_mm3'] = {
                n: v for n, s in master_near(B.bounds(B.fuse(*hard))).items() if (v := sum(overlap(h, s) for h in hard)) > 1e-6}
            row['new_cap_bolts_nuts_vs_other_prints_mm3'] = {
                n: v for n, s in {**others, **{k: v for k, v in new.items() if k not in (lname, cname)}}.items()
                if (v := sum(overlap(h, s) for h in hard)) > 1e-6}
            report['parts'][f'{module}_{letter}'] = row
            ok = (row['change_outside_motor_region_mm3'] < 1e-3 and abs(row['cap_to_rail_gap_mm'] - SQUEEZE) < 1e-3
                  and row['cap_to_motor_gap_mm'] < 1e-3 and row['rail_to_motor_gap_mm'] < 1e-3
                  and row['bolt_in_rail_mm3'] < 1e-3 and row['bolt_in_cap_mm3'] < 1e-3 and row['nut_in_rail_mm3'] < 1e-3
                  and row['nut_0p2_forward_in_rail_mm3'] > .05 and row['nut_side_entry_in_rail_mm3'] < 1e-3 and row['nut_slide_to_stop_in_rail_mm3'] < 1e-3
                  and row['nut_rear_path_in_rail_mm3'] < 1e-3 and not row['new_cap_bolts_nuts_vs_other_prints_mm3']
                  and not row['new_cap_bolts_nuts_vs_master_hardware_mm3'])
            row['pass'] = ok
            print(module, letter, 'pass' if ok else 'FAIL', {k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()}, flush=True)

    files = []
    for n in names:
        stl = OUT / 'stl' / f'{n}.stl'
        if n in new:
            assert BRepTools.Write_s(new[n], str(OUT / 'brep' / f'{n}.brep'))
            oriented = rigid(new[n], rotations[n])
            oriented = B.move(oriented, *[-v for v in B.bounds(oriented)[:3]])
            checks = export_stl(oriented, stl)
            files.append({'name': n, 'changed_from_r2': True, 'stl': f'stl/{n}.stl', 'sha256': sha(stl),
                          'brep': f'brep/{n}.brep', 'brep_sha256': sha(OUT / 'brep' / f'{n}.brep'),
                          'print_rotation_matrix': rotations[n].tolist(), 'mesh': checks})
        else:
            shutil.copyfile(R2 / 'stl' / f'{n}.stl', stl)
            assert sha(stl) == r2_files[f'stl/{n}.stl']
            files.append({'name': n, 'changed_from_r2': False, 'stl': f'stl/{n}.stl', 'sha256': sha(stl),
                          'source': f'easy-assembly-r2/stl/{n}.stl'})
    report['files'] = files
    report['all_pass'] = all(r['pass'] for r in report['parts'].values())
    (OUT / 'verification.json').write_text(json.dumps(report, indent=1) + '\n')
    print('all pass' if report['all_pass'] else 'FAILED', flush=True)
    return 0 if report['all_pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
