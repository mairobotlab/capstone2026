"""R4 fit-trial pack: everything the CAD cannot decide, on one 220 x 220 plate, cut from the R4 parts themselves.

01 motor seat (R4 HEAD lower_L crop) + 02-1/2/3 caps (squeeze 0.2/0.4/0.6, 1/2/3 dimples), 03 wheel press gauge,
04 horn washers (hook and gate; part of the set), 05 column seat in the lower plate, 06-08 column nut recesses in the roof (R4 crops),
09 hook servo seats with the axle ears (R4 HEAD roof crop: the hook's two supports, tested together), 10 gate servo seats (R4 HEAD lower_L crop + a test-only bar holding the
two columns), 11 hook (R4, full part), 12 tolerance ladder, 13 axle tubes, 14 nut keepers (13-14 are part of the
set). Writes print/assembly-trials-r4/.

    conda run -n mascot python hardware/print/source/build_trials_r4.py
"""
import hashlib
import json
import shutil
import sys
import zipfile
from pathlib import Path

import numpy as np
import trimesh

HW = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HW / 'cad/source'))
sys.path.insert(0, str(HW / 'print/source'))
import cadlib as B  # noqa: E402
from build_assembly_r4 import OUT as R4, hexz, hex_y, load, motor_cap, sha  # noqa: E402
from build_trials_r3 import LADDER_X, dots, pack  # noqa: E402
from prototype_motor_can_clamp import export_stl, rigid  # noqa: E402

OUT = HW / 'print/assembly-trials-r4'
CODEX = HW / 'print/easy-assembly-trials'
COLUMNS = HW / 'cad/prototypes/easy-column-motor/stl'
CAPS = {1: 0.2, 2: 0.4, 3: 0.6}
ROWS = {  # row: (what, steps, CAD now)
    'A': ('M3 bolt hole, vertical in print (caps, roof)', (3.2, 3.3, 3.4, 3.5), 3.3),
    'B': ('M3 nut pocket AF, vertical (cap top recess, roof column recesses)', (5.6, 5.7, 5.8, 5.9, 6.0), 5.8),
    'C': ('M2.5 bolt hole, vertical (roof: Pi, MDD3A, C1 plate)', (2.6, 2.7, 2.8, 2.9, 3.0), 2.8),
    'D': ('M2.5 nut pocket AF, opening on the bed face like the roof underside, press fit', (5.0, 5.1, 5.2, 5.3, 5.4), 5.2),
    'E': ('peg into the A076 wheel holes, vertical (hook spigots)', (4.6, 4.7, 4.8, 4.9), 4.8),
    'P': ('LEGO peg hole, vertical (roof hook-servo seats), 8.2 deep', (4.8, 4.9, 5.0, 5.1), 4.9),
    'F': ('M3 bolt hole, horizontal (lower plates print on their side)', (3.2, 3.3, 3.4, 3.5), 3.3),
    'Q': ('LEGO peg hole, horizontal (gate-servo seats in the lower plates)', (4.9, 5.0, 5.1, 5.2), 5.0),
    'H': ('M3 nut pocket AF, horizontal, corner up (hook-axle ear, gate hinge)', (5.6, 5.7, 5.8, 5.9, 6.0), 5.8),
    'G': ('N20 can cradle: side play each side of the flats', (0.1, 0.2, 0.3), 0.2),
}


def ladder():
    """Printed as it lies (z up). Rows A-E and P in a 6 mm plate (P 9 mm thick), F/Q/H across a 10 mm thick back
    block (y 70-80, z 0-24, holes entering from its back face y 80), G U-slots in a 12 mm block on the right."""
    cuts, adds = [], []
    rows_v = {'A': 7, 'B': 18, 'C': 29, 'D': 40, 'E': 51, 'P': 62}
    for i, d in enumerate(ROWS['A'][1]):
        cuts += [B.cylz(LADDER_X[i], 7, -.1, d / 2, 9.2), *dots(LADDER_X[i], 11.6, i + 1, 6)]
    for i, af in enumerate(ROWS['B'][1]):
        cuts += [hexz(LADDER_X[i], 18, af, 3.4, 6.1), B.cylz(LADDER_X[i], 18, -.1, 1.65, 6.2), *dots(LADDER_X[i], 22.6, i + 1, 6)]
    for i, d in enumerate(ROWS['C'][1]):
        cuts += [B.cylz(LADDER_X[i], 29, -.1, d / 2, 6.2), *dots(LADDER_X[i], 32.6, i + 1, 6)]
    for i, af in enumerate(ROWS['D'][1]):                      # from the bed face, with the roof's 0.3 mm lead-in
        cuts += [hexz(LADDER_X[i], 40, af, -.1, 2.25), hexz(LADDER_X[i], 40, af + .6, -.1, .3),
                 B.cylz(LADDER_X[i], 40, -.1, 1.4, 6.2), *dots(LADDER_X[i], 44.2, i + 1, 6)]
    for i, d in enumerate(ROWS['E'][1]):
        adds.append(B.cylz(LADDER_X[i], 51, 5.9, d / 2, 3.1))
        cuts += dots(LADDER_X[i], 55.2, i + 1, 6)
    for i, d in enumerate(ROWS['P'][1]):                       # 9 mm thick strip: 8.2 deep + counterbore Ø6.4 x 0.9
        cuts += [B.cylz(LADDER_X[i], 62, 9.0 - 8.2, d / 2, 8.3), B.cylz(LADDER_X[i], 62, 9.0 - .9, 3.2, 1.0),
                 *dots(LADDER_X[i], 66.6, i + 1, 9.0)]
    back = {'F': 19.5, 'Q': 12.0, 'H': 5.0}                     # z of each row in the back block
    for i, d in enumerate(ROWS['F'][1]):
        cuts.append(B.cyly(LADDER_X[i], 69.9, back['F'], d / 2, 10.2))
    for i, d in enumerate(ROWS['Q'][1]):
        cuts += [B.cyly(LADDER_X[i], 80.1 - 8.2, back['Q'], d / 2, 8.3), B.cyly(LADDER_X[i], 80.1 - .9, back['Q'], 3.2, 1.0)]
    for i, af in enumerate(ROWS['H'][1]):
        cuts += [hex_y(LADDER_X[i], back['H'], af, 80.1 - 2.8, 80.2), B.cyly(LADDER_X[i], 69.9, back['H'], 1.65, 10.3)]
    for i in range(5):
        cuts += dots(LADDER_X[i], 75, i + 1, 24)                # rung numbers on the back block's top
    for i, c in enumerate(ROWS['G'][1]):
        yc, w = 10 + 18.5 * i, 5 + c
        band = B.box(70, 84.2, yc - w, yc + w, -.1, 12.2)
        cuts += [B.common(B.fuse(B.box(77, 84.2, yc - w, yc + w, -.1, 12.2), B.cylz(77, yc, -.1, 6.0, 12.4)), band),
                 *dots(66, yc, i + 1, 12)]
    body = B.fuse(B.box(0, 62, 0, 57, 0, 6), B.box(0, 62, 57, 70, 0, 9), B.box(0, 62, 70, 80, 0, 24),
                  B.box(62, 84, 0, 56, 0, 12), *adds)
    return B.cut(body, *cuts)


def press_gauge():
    """2.0 mm fork: slid over the shaft onto the gearbox face, the wheel's hub is pressed onto it (hub 2.0 mm
    off the gearbox face, 1.0 mm off the motor-seat wall)."""
    return B.cut(B.box(0, 24, 0, 12, 0, 2.0), B.box(-.1, 8.0, 3.5, 8.5, -.1, 2.1), B.cylz(8.0, 6.0, -.1, 2.5, 2.2))


def washers(n=10):
    """Ø5.8 / Ø3.4 x 1.0 mm, one under each horn bolt head: the hook's M3x20 (four; R36J's two 0.5 mm washers) and,
    since the walkthrough, the gate's M3x12 (four), whose tips otherwise end 0.25 mm from the servo case (1.25 with
    the washer; the head sits in the hinge's Ø6.0 counterbore, so the washer is Ø5.8); two spare."""
    return [B.cut(B.cylz(4 + 8 * i, 4, 0, 2.9, 1.0), B.cylz(4 + 8 * i, 4, -.1, 1.7, 1.2)) for i in range(n)]


AXLE_OD = (5.0, 5.0, 5.2, 5.2, 5.3, 5.3)


def axle_tubes():
    """OD 5.0 / 5.2 / 5.3 (two each; 1/2/3 grooves) x ID 3.4 x 5.8 mm, printed upright: the hook's bearing on its
    M3x10 axle between the two roof ears (6.0 apart), in place of the steel sleeve and its two washers. Fit the
    largest that turns freely in the hook's Ø5.5 bore."""
    out = []
    for i, od in enumerate(AXLE_OD):
        x, k = 4 + 9 * i, 1 + i // 2
        t = B.cut(B.cylz(x, 4, 0, od / 2, 5.8), B.cylz(x, 4, -.1, 1.7, 6.0))
        out.append(B.cut(t, *[B.box(x - .4, x + .4, 4 - od / 2 - .1, 4 - od / 2 + .35, 5.8 - 1.2 * (j + 1), 5.8 - 1.2 * (j + 1) + .6) for j in range(k)]))
    return out


def keepers(n=5):
    """Ø24 / Ø8.6 x 2.0 mm rings behind each servo wheel holding the horn nuts, so no finger has to: three AF 5.7
    hex holes at r 8 (flats facing the centre) and, in the fourth place, a Ø4.6 x 2.0 pin on the top face that goes
    into the wheel's free hole, so the ring cannot turn while the bolts are started blind (the gate's ring sits hidden
    between the wheel and the servo). Pin toward the wheel; the nuts stand 0.4 mm proud on the other face."""
    out = []
    for i in range(n):
        cx = 13 + 26 * i
        ring = B.cut(B.cylz(cx, 13, 0, 12.0, 2.0), B.cylz(cx, 13, -.1, 4.3, 2.2))
        holes = [hexz(cx + 8 * c, 13 + 8 * s_, 5.7, -.1, 2.1, corners_on_y=(c != 0)) for c, s_ in ((1, 0), (-1, 0), (0, -1))]
        out.append(B.fuse(B.cut(ring, *holes), B.cylz(cx, 13 + 8, 1.99, 2.3, 2.01)))
    return out


def oriented_stl(shape, rotation, path, single=True):
    shape = rigid(shape, rotation)
    shape = B.move(shape, *[-v for v in B.bounds(shape)[:3]])
    if single:
        return export_stl(shape, path)
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.StlAPI import StlAPI_Writer
    BRepMesh_IncrementalMesh(shape, .01, False, .15, True)
    w = StlAPI_Writer()
    w.ASCIIMode = False
    assert w.Write(shape, str(path))
    return {'solids': B.n_solids(shape)}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob('*.stl'):
        old.unlink()
    r4 = json.loads((R4 / 'verification.json').read_text())
    assert r4['all_pass'], 'R4 must pass its own checks first'
    rot = {r['name']: np.asarray(r['rotation_matrix'])
           for p in json.loads((HW / 'print/layout/layout-checks.json').read_text())['modules'] for r in p['rows']}
    part = lambda n: load(R4 / 'brep' / f'{n}.brep')
    rows = []

    def crop(name, box, stem, extra=None):
        shape = B.common(part(name), B.box(*box))
        if extra is not None:
            shape = B.fuse(shape, extra)
        assert B.n_solids(shape) == 1, f'{stem}: crop is not one piece'
        oriented_stl(shape, rot[name], OUT / f'{stem}.stl')
        rows.append({'piece': stem, 'from': f'R4 {name}', 'crop_mm': box, 'print_rotation': rot[name].tolist(),
                     'test_only_material': extra is not None})

    crop('HEAD_lower_L', (55, 98, 40, 96.5, 7.9, 40), '01_motor_seat')
    for k, s in CAPS.items():
        stem = f'02-{k}_motor_cap_squeeze_{s:.1f}'
        oriented_stl(motor_cap(s, k), rot['HEAD_motor_cap_1'], OUT / f'{stem}.stl')
        rows.append({'piece': stem, 'dimples': k, 'squeeze_mm': s, 'layer_aligned_at_0p2': True})
    oriented_stl(press_gauge(), np.eye(3), OUT / '03_wheel_press_gauge.stl')
    rows.append({'piece': '03_wheel_press_gauge', 'thickness_mm': 2.0})
    oriented_stl(B.fuse(*washers()), np.eye(3), OUT / '04_horn_washers_x10.stl', single=False)
    rows.append({'piece': '04_horn_washers_x10', 'od_id_t_mm': [5.8, 3.4, 1.0], 'part_of_the_set': True})
    oriented_stl(B.fuse(*axle_tubes()), np.eye(3), OUT / '13_axle_tubes_x6.stl', single=False)
    rows.append({'piece': '13_axle_tubes_x6', 'od_mm': AXLE_OD, 'id_l_mm': [3.4, 5.8], 'grooves': '1 = OD 5.0, 2 = 5.2, 3 = 5.3'})
    crop('HEAD_lower_L', (82, 102, 43, 63, 9.9, 16), '05_column_plate_seat')
    crop('HEAD_upper_base', (84, 100, 45, 61, 63.9, 71), '06_column_roof_recess')
    crop('HEAD_upper_base', (104, 120, -61, -45, 63.9, 86), '07_column_roof_servo_side')
    crop('HEAD_upper_base', (0, 13, -82, -66, 63.9, 74.1), '08_column_roof_battery')
    oriented_stl(B.fuse(*keepers()), np.eye(3), OUT / '14_nut_keepers_x5.stl', single=False)
    rows.append({'piece': '14_nut_keepers_x5', 'ring_mm': [24.0, 8.6, 2.0], 'hex_af_mm': 5.7, 'pin_mm': [4.6, 2.0], 'part_of_the_set': True})
    crop('HEAD_upper_base', (105.6, 148.0, -65.2, -22.5, 63.9, 93.0), '09_hook_servo_seats_and_ears')   # seats + axle ears: the hook's two supports
    bar = B.box(10.92, 51.32, 73.5, 80.9, 41.0, 44.0)             # test only: keeps the two gate columns 32 mm apart
    crop('HEAD_lower_L', (10.4, 51.9, 72.2, 82.2, 41.0, 51.6), '10_gate_servo_seats', extra=bar)
    oriented_stl(part('HEAD_direct_hook'), rot['HEAD_direct_hook'], OUT / '11_hook_HEAD.stl')
    rows.append({'piece': '11_hook_HEAD', 'from': 'R4 HEAD_direct_hook (full part)'})
    oriented_stl(ladder(), np.eye(3), OUT / '12_tolerance_ladder.stl')
    rows.append({'piece': '12_tolerance_ladder', 'rows': {k: {'what': v[0], 'steps_mm': v[1], 'cad_now_mm': v[2]} for k, v in ROWS.items()}})

    stls = sorted(OUT.glob('[0-9]*.stl'))
    meshes = {p.stem: trimesh.load(p, force='mesh') for p in stls}
    for name, m in meshes.items():
        assert m.is_watertight and m.is_winding_consistent and m.is_volume, name
    offsets = pack(meshes)
    scene = trimesh.Scene()
    for name, m in meshes.items():
        scene.add_geometry(m.copy().apply_translation([*offsets[name], 0]), node_name=name, geom_name=name)
    (OUT / 'MASCOT_R4_TRIALS_220mm.3mf').write_bytes(scene.export(file_type='3mf'))
    with zipfile.ZipFile(OUT / 'MASCOT_R4_TRIALS.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for p in stls:
            z.write(p, p.name)
    manifest = {'generator_sha256': sha(__file__), 'r4_verification_sha256': sha(R4 / 'verification.json'),
                'pieces': rows, 'plate_xy_mm': {k: list(map(float, v)) for k, v in offsets.items()},
                'files': [{'file': p.name, 'sha256': sha(p), 'extents_mm': meshes[p.stem].extents.round(2).tolist()} for p in stls],
                'physical_fit_pass': False}
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    print('\n'.join(f'{p.name}: {np.round(meshes[p.stem].extents, 1).tolist()}' for p in stls))


if __name__ == '__main__':
    main()
