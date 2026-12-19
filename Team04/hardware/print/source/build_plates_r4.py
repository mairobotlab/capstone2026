"""R4 print plates: the six R36J plates (two per module, 220 x 220), each R4 part at its R36J corner with the same
print rotation (CHEST_1's hook and caps restacked), checked for edge margin and part gaps with the R4 sizes. The
small parts (03 gauge, 04 washers, 13 axle tubes, 14 nut keepers) come from the trial pack. Writes print/r4-plates/.

    conda run -n mascot python hardware/print/source/build_plates_r4.py
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh

HW = Path(__file__).resolve().parents[2]
R4 = HW / 'cad/prototypes/easy-assembly-r4'
OUT = HW / 'print/r4-plates'
LAYOUT = json.loads((HW / 'print/layout/layout-checks.json').read_text())
EDGE, GAP, SIZE = LAYOUT['minimum_edge_margin_mm'], LAYOUT['minimum_part_gap_mm'], LAYOUT['plate_mm'][0]
# R4 caps are 3 mm wider than R36J's: on CHEST_1 R36J's corners leave 5-7 mm, so these go in a column beside the roof
STACK = {'MASCOT_CHEST_1_220mm.3mf': ['CHEST_direct_hook', 'CHEST_motor_cap_1', 'CHEST_motor_cap_-1']}


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    ver = json.loads((R4 / 'verification.json').read_text())
    assert ver['all_pass'], 'R4 must pass its checks first'
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob('*.3mf'):
        old.unlink()
    plates = []
    for p in LAYOUT['modules']:
        scene, boxes, parts = trimesh.Scene(), {}, {}
        y_next = EDGE
        for r in p['rows']:
            n = r['name']
            m = trimesh.load(R4 / 'stl' / f'{n}.stl', force='mesh')
            assert m.is_watertight and m.is_volume, n
            m.apply_translation(-m.bounds[0])                      # R4 STLs are rotated like R36J's, at the origin
            if n in STACK.get(p['file'], ()):
                m.apply_translation([163.0, y_next, 0.0])
                y_next += m.extents[1] + GAP
            else:
                m.apply_translation([*r['bounds_mm'][0][:2], 0.0])     # R36J corner
            boxes[n] = m.bounds
            scene.add_geometry(m, node_name=n, geom_name=n)
            parts[n] = {'corner_mm': [round(v, 3) for v in m.bounds[0][:2]], 'size_mm': np.round(m.extents, 2).tolist(),
                        'r36j_size_mm': np.round(np.subtract(r['bounds_mm'][1], r['bounds_mm'][0]), 2).tolist(),
                        'stl_sha256': sha(R4 / 'stl' / f'{n}.stl')}
        names = list(boxes)
        for n in names:
            lo, hi = boxes[n]
            assert lo[0] >= EDGE - 1e-6 and lo[1] >= EDGE - 1e-6 and hi[0] <= SIZE - EDGE + 1e-6 and hi[1] <= SIZE - EDGE + 1e-6, \
                f"{p['file']}: {n} outside the {EDGE} mm margin: {np.round(boxes[n], 2).tolist()}"
            assert hi[2] <= LAYOUT['maximum_model_height_mm'], n
        gaps = {}
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = np.maximum(boxes[b][0][:2] - boxes[a][1][:2], boxes[a][0][:2] - boxes[b][1][:2])
                gaps[f'{a}|{b}'] = g = float(max(d))                # bounding boxes: conservative
                assert g >= GAP - 1e-6, f"{p['file']}: {a} and {b} only {g:.2f} mm apart"
        path = OUT / p['file'].replace('MASCOT_', 'MASCOT_R4_')
        path.write_bytes(scene.export(file_type='3mf'))
        back = trimesh.load(path)
        assert sorted(back.geometry) == sorted(names), path.name
        plates.append({'plate': path.name, 'sha256': sha(path), 'parts': parts, 'min_gap_mm': round(min(gaps.values()), 2)})
        print(path.name, 'ok, min gap', round(min(gaps.values()), 2), 'mm')
    (OUT / 'manifest.json').write_text(json.dumps({'r4_verification_sha256': sha(R4 / 'verification.json'),
                                                   'edge_mm': EDGE, 'min_gap_mm': GAP, 'plates': plates,
                                                   'manufacturing_release': False}, indent=1) + '\n')


if __name__ == '__main__':
    main()
