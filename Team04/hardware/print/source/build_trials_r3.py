"""R3 fit-trial pack: the motor seat and caps of R3, Codex's four column trials, and a tolerance ladder.

The ladder measures this printer without calipers: each row holds one kind of feature the robot uses, in steps
around the size the CAD uses now, and the user reports which step fits. The motor caps come in three squeezes
(1, 2, 3 grooves = 0.10, 0.25, 0.40 mm). Writes print/assembly-trials-r3/: STLs, one 220 x 220 3MF, a zip,
pictures and manifest.json.

    conda run -n mascot python hardware/print/source/build_trials_r3.py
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
import cadlib as B  # noqa: E402
from build_assembly_r3 import (OUT as R3, X_BOLTS, Y_BOLT, cap_r3, hex_x, load, overlap, sha)  # noqa: E402
from prototype_motor_can_clamp import export_stl, placement, rigid  # noqa: E402

OUT = HW / 'print/assembly-trials-r3'
CODEX = HW / 'print/easy-assembly-trials'
COLUMNS = HW / 'cad/prototypes/easy-column-motor/stl'
SEAT_CROP = (55, 98, 40, 96.5, 7.9, 40)          # Codex's motor-seat crop: the seat, both tracks and their window
SQUEEZES = {1: 0.10, 2: 0.25, 3: 0.40}
LADDER_X = (7, 19, 31, 43, 55)
ROWS = {  # row: (what, sizes, CAD size now)
    'A': ('M3 bolt hole, vertical (roof, caps)', (3.2, 3.3, 3.4, 3.5), 3.3),
    'B': ('M3 nut pocket AF (regular nut 5.5 x 2.4)', (5.6, 5.7, 5.8, 5.9, 6.0), 5.8),
    'C': ('M2.5 bolt hole, vertical (roof: Pi, MDD3A, C1 plate)', (2.6, 2.7, 2.8, 2.9, 3.0), 2.8),
    'D': ('M2.5 nut pocket AF (nut 5.0 x 2.0)', (5.0, 5.1, 5.2, 5.3, 5.4), 5.2),
    'E': ('Peg into the A076 servo wheel holes (dia.)', (4.6, 4.7, 4.8, 4.9), None),
    'F': ('M3 bolt hole, horizontal (lower plates print on their side)', (3.2, 3.3, 3.4, 3.5), 3.3),
    'G': ('N20 can cradle: side play each side of the flats', (0.1, 0.2, 0.3), 0.2),
}


def dots(x, y, n, z):
    """n dimples Ø1 x 0.5 deep in a row along x, centred on (x, y), in the face at height z."""
    return [B.cylz(x + (i - (n - 1) / 2) * 1.6, y, z - .5, .5, .6) for i in range(n)]


def ladder():
    """Printed as it lies, z up. Rows A-E on a 6 mm plate (holes through, pockets 2.6 / 2.2 deep from the top,
    pegs 3 tall), row F in a 4 mm fin along the back edge, row G U-slots in a 12 mm block on the right, opening
    to the right, the can's axis vertical as in the lower plates' print. Step i has i dimples beside it."""
    cuts, adds = [], []
    for i, d in enumerate(ROWS['A'][1]):
        cuts += [B.cylz(LADDER_X[i], 7, -.1, d / 2, 6.2), *dots(LADDER_X[i], 11.6, i + 1, 6)]
    for i, af in enumerate(ROWS['B'][1]):
        cuts += [hex_x(LADDER_X[i], 18, af, 3.4, 6.1), B.cylz(LADDER_X[i], 18, -.1, 1.65, 6.2), *dots(LADDER_X[i], 22.6, i + 1, 6)]
    for i, d in enumerate(ROWS['C'][1]):
        cuts += [B.cylz(LADDER_X[i], 29, -.1, d / 2, 6.2), *dots(LADDER_X[i], 32.6, i + 1, 6)]
    for i, af in enumerate(ROWS['D'][1]):
        cuts += [hex_x(LADDER_X[i], 40, af, 3.8, 6.1), B.cylz(LADDER_X[i], 40, -.1, 1.4, 6.2), *dots(LADDER_X[i], 44.2, i + 1, 6)]
    for i, d in enumerate(ROWS['E'][1]):
        adds.append(B.cylz(LADDER_X[i], 51, 5.9, d / 2, 3.1))
        cuts += dots(LADDER_X[i], 55.2, i + 1, 6)
    for i, d in enumerate(ROWS['F'][1]):
        cuts += [B.cyly(LADDER_X[i], 56.9, 10.5, d / 2, 4.2), *dots(LADDER_X[i], 59, i + 1, 16)]
    for i, c in enumerate(ROWS['G'][1]):
        yc, w = 10 + 18.5 * i, 5 + c
        band = B.box(70, 84.2, yc - w, yc + w, -.1, 12.2)
        cuts += [B.common(B.fuse(B.box(77, 84.2, yc - w, yc + w, -.1, 12.2), B.cylz(77, yc, -.1, 6.0, 12.4)), band),
                 *dots(66, yc, i + 1, 12)]
    body = B.fuse(B.box(0, 62, 0, 57, 0, 6), B.box(0, 50, 57, 61, 0, 16), B.box(62, 84, 0, 57, 0, 12), *adds)
    return B.cut(body, *cuts)


def oriented_stl(shape, rotation, path):
    shape = rigid(shape, rotation)
    shape = B.move(shape, *[-v for v in B.bounds(shape)[:3]])
    return export_stl(shape, path)


def pack(meshes, size=220.0, gap=8.0, edge=10.0):
    """Shelf packing, largest first; returns the xy offset of each mesh."""
    x = y = edge
    shelf, out = 0.0, {}
    for name, m in sorted(meshes.items(), key=lambda kv: -kv[1].extents[1]):
        w, d = m.extents[:2]
        if x + w > size - edge:
            x, y, shelf = edge, y + shelf + gap, 0.0
        assert y + d <= size - edge, 'pieces do not fit one plate'
        out[name] = (x, y)
        x, shelf = x + w + gap, max(shelf, d)
    return out


def pictures(meshes, offsets, ladder_mesh):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    fig, ax = plt.subplots(figsize=(8, 8))
    for name, m in meshes.items():
        tri = m.triangles[:, :, :2] + np.asarray(offsets[name])
        ax.add_collection(PolyCollection(tri, fc='#8fa6bf', ec='none'))
        ax.text(offsets[name][0], offsets[name][1] + m.extents[1] + 1.5, name.split('_')[0], fontsize=9)
    ax.add_patch(plt.Rectangle((0, 0), 220, 220, fill=False, ec='k'))
    ax.set_xlim(-5, 225); ax.set_ylim(-5, 225); ax.set_aspect('equal'); ax.set_title('220 x 220 plate, 100 %')
    fig.savefig(OUT / 'plate.png', dpi=90, bbox_inches='tight'); plt.close(fig)
    fig, ax = plt.subplots(figsize=(10, 7.5))
    ax.add_collection(PolyCollection(ladder_mesh.triangles[:, :, :2], fc='#b9c6d4', ec='none'))
    for row, y in (('A', 7), ('B', 18), ('C', 29), ('D', 40), ('E', 51), ('F', 59)):
        what, sizes, now = ROWS[row]
        ax.text(-3, y, row, fontsize=14, ha='right', va='center', weight='bold')
        for i, s in enumerate(sizes):
            ax.text(LADDER_X[i], y - 4.3 if row != 'F' else y + 3.2, f'{i + 1}:{s}', fontsize=7, ha='center',
                    color='firebrick' if s == now else 'k')
    for i, c in enumerate(ROWS['G'][1]):
        ax.text(86, 10 + 18.5 * i, f'G{i + 1}: +{c}/side', fontsize=8, va='center', color='firebrick' if c == ROWS['G'][2] else 'k')
    ax.set_xlim(-8, 104); ax.set_ylim(-3, 64); ax.set_aspect('equal')
    ax.set_title('07 tolerance ladder, top view (step number : size in mm; red = the size the CAD uses now)')
    fig.savefig(OUT / 'ladder.png', dpi=110, bbox_inches='tight'); plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    r3 = json.loads((R3 / 'verification.json').read_text())
    assert r3['all_pass'], 'R3 must pass its own checks first'
    r3_sha = {f['name']: f.get('brep_sha256') for f in r3['files']}
    rail = load(R3 / 'brep/HEAD_lower_L.brep')
    assert sha(R3 / 'brep/HEAD_lower_L.brep') == r3_sha['HEAD_lower_L']
    rot = {r['name']: np.asarray(r['rotation_matrix'])
           for p in json.loads((HW / 'print/layout/layout-checks.json').read_text())['modules'] for r in p['rows']}
    rows, files = [], {}

    seat = B.common(rail, B.box(*SEAT_CROP))
    assert B.n_solids(seat) == 1
    # the crop is every motor seat of R3, not just HEAD's: compare its seat region with all six rails
    cmp = (55, 98, 60, 96.5, 8, 40)                   # REGION within the crop
    core = B.common(seat, B.box(*cmp))
    for f in r3['files']:
        if '_lower_' in f['name']:
            dx = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}[f['name'].split('_')[0]]
            side = 1 if f['name'].endswith('_L') else -1
            other = B.common(load(R3 / f['brep']), placement(B.box(*cmp), dx, side))
            mine = placement(core, dx, side)
            assert overlap(B.cut(other, mine), other) + overlap(B.cut(mine, other), mine) < 1e-3, f['name']
    files['01_motor_seat'] = oriented_stl(seat, rot['HEAD_lower_L'], OUT / '01_motor_seat.stl')
    rows.append({'piece': '01_motor_seat', 'from': 'R3 HEAD_lower_L', 'crop_mm': SEAT_CROP,
                 'same_as_all_six_motor_seats': True, 'print_rotation': rot['HEAD_lower_L'].tolist()})

    for marks, s in SQUEEZES.items():
        name = f'02-{marks}_motor_cap_squeeze_{s:.2f}'
        files[name] = oriented_stl(cap_r3(s, marks), rot['HEAD_motor_cap_1'], OUT / f'{name}.stl')
        rows.append({'piece': name, 'grooves': marks, 'squeeze_mm': s, 'bolts_y_mm': Y_BOLT, 'bolts_x_mm': X_BOLTS})

    codex = {f['file']: f['sha256'] for f in json.loads((CODEX / 'manifest.json').read_text())['files']}
    for new, old, src in (('03_column_lower', '04_column_lower.stl', 'EASY_LOWER_JOINT_TRIAL'),
                          ('04_column_upper_socket', '05_column_upper_socket.stl', 'EASY_UPPER_SHALLOW_TRIAL'),
                          ('05_column_upper_servo_side', '06_column_upper_servo_side.stl', 'EASY_UPPER_SERVO_ADJACENT_TRIAL'),
                          ('06_column_upper_countersunk', '07_column_upper_countersunk.stl', 'EASY_UPPER_CSK_BATTERY_TRIAL')):
        assert sha(COLUMNS / f'{src}.stl') == codex[old], f'{src} is not the file Codex shipped as {old}'
        shutil.copyfile(COLUMNS / f'{src}.stl', OUT / f'{new}.stl')
        rows.append({'piece': new, 'same_file_as': f'easy-assembly-trials/{old}'})

    lad = ladder()
    assert B.n_solids(lad) == 1
    files['07_tolerance_ladder'] = oriented_stl(lad, np.eye(3), OUT / '07_tolerance_ladder.stl')
    rows.append({'piece': '07_tolerance_ladder', 'rows': {k: {'what': v[0], 'steps_mm': v[1], 'cad_now_mm': v[2]} for k, v in ROWS.items()}})

    stls = sorted(OUT.glob('[0-9]*.stl'))
    meshes = {p.stem: trimesh.load(p, force='mesh') for p in stls}
    for name, m in meshes.items():
        assert m.is_watertight and m.is_winding_consistent and m.is_volume and len(m.split()) == 1, name
    offsets = pack(meshes)
    scene = trimesh.Scene()
    for name, m in meshes.items():
        scene.add_geometry(m.copy().apply_translation([*offsets[name], 0]), node_name=name, geom_name=name)
    (OUT / 'MASCOT_R3_TRIALS_220mm.3mf').write_bytes(scene.export(file_type='3mf'))
    back = trimesh.load(OUT / 'MASCOT_R3_TRIALS_220mm.3mf')
    assert len(back.geometry) == len(meshes) and abs(sum(g.volume for g in back.geometry.values()) - sum(m.volume for m in meshes.values())) < 1e-3
    with zipfile.ZipFile(OUT / 'MASCOT_R3_TRIALS.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for p in stls:
            z.write(p, p.name)
    pictures(meshes, offsets, meshes['07_tolerance_ladder'])
    manifest = {'generator_sha256': sha(__file__), 'r3_verification_sha256': sha(R3 / 'verification.json'),
                'pieces': rows, 'plate_xy_mm': {k: list(v) for k, v in offsets.items()},
                'files': [{'file': p.name, 'sha256': sha(p), 'extents_mm': meshes[p.stem].extents.round(2).tolist()} for p in stls],
                'physical_fit_pass': False}
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    print('\n'.join(f"{p.name}: {np.round(meshes[p.stem].extents, 1).tolist()}" for p in stls))


if __name__ == '__main__':
    main()
