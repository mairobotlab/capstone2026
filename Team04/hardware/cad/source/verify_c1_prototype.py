"""Independently inspect exported C1 STL and static cross-module separation.

Run after prototype_c1_screw_mount.py. Does not modify any CAD or mesh.
This complements nominal geometry checks; it never qualifies physical fit.
"""
from pathlib import Path
import hashlib
import json
import struct

import numpy as np
import trimesh
import prototype_c1_screw_mount as G

OUT = Path(__file__).resolve().parents[1] / 'prototypes/c1-screw-mount'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_stl(verification):
    path = OUT / 'C1_mount_plate_PROTOTYPE_flat_bottom_down.stl'
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50 * count
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)),
                      ('attribute', '<u2')])
    triangles = np.frombuffer(data, dtype=dtype, count=count, offset=84)['vertices']
    vertices, ids = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = ids.reshape(-1, 3)
    assert np.isfinite(vertices).all()
    assert all(len(set(face)) == 3 for face in faces)
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False, validate=False)
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]],
                                    faces[:, [2, 0]]]), axis=1)
    uses = np.unique(edges, axis=0, return_counts=True)[1]
    result = {
        'scope': 'Binary STL; identical float32 coordinates merged exactly. No rounding, repair or face removal. Not physical fit qualification.',
        'stl': path.name, 'sha256': sha(path), 'triangles': count,
        'unique_vertices': len(vertices), 'boundary_edges': int((uses == 1).sum()),
        'nonmanifold_edges': int((uses > 2).sum()), 'watertight': bool(mesh.is_watertight),
        'winding_consistent': bool(mesh.is_winding_consistent),
        'connected_components': len(mesh.split(only_watertight=False)),
        'volume_mm3': float(mesh.volume), 'brep_volume_mm3': verification['volume_mm3'],
        'relative_volume_error': abs(mesh.volume - verification['volume_mm3']) / verification['volume_mm3'],
        'bounds_mm': mesh.bounds.tolist(), 'manufacturing_release': False,
    }
    assert result['boundary_edges'] == result['nonmanifold_edges'] == 0
    assert result['watertight'] and result['winding_consistent']
    assert result['connected_components'] == 1 and result['relative_volume_error'] < .002
    return result


def shift(bounds, dx):
    return [bounds[0] + dx, bounds[1], bounds[2],
            bounds[3] + dx, bounds[4], bounds[5]]


def axis_gap(a, b):
    return max(0., *(max(a[i], b[i]) - min(a[i + 3], b[i + 3]) for i in range(3)))


def check_other_modules(verification, index):
    bounds = verification['bounds_in_HEAD_assembly_mm'][:]
    for x, y in G.HOLES:
        shank = G.tilted(G.B.cylz(x, y, 75 - G.SEAT_OFFSET, G.SHANK_D / 2, G.SCREW_LENGTH))
        head = G.tilted(G.B.cylz(x, y, 75 - G.SEAT_OFFSET - G.HEAD_H, G.HEAD_D / 2, G.HEAD_H))
        for shape in (shank, head):
            b = G.B.bounds(shape)
            bounds = ([min(bounds[i], b[i]) for i in range(3)] +
                      [max(bounds[i + 3], b[i + 3]) for i in range(3)])
    rows = []
    original = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
    arrangements = [('H-C-A', original), ('H-A', {'HEAD': 0, 'ABDOMEN': 150})]
    for label, positions in arrangements:
        for module, position in positions.items():
            box, checks = shift(bounds, position), []
            for name, part in index['parts'].items():
                other = part['module']
                if other not in positions or other == module:
                    continue
                other_box = shift(part['bounds_mm'], positions[other] - original[other])
                gap = axis_gap(box, other_box)
                assert gap > 0, (label, module, name)
                checks.append({'part': name, 'axis_separation_lower_bound_mm': gap})
            rows.append({'static_arrangement': label, 'prototype_module': module,
                         'other_parts_checked': len(checks),
                         'min_axis_separation_mm': min(x['axis_separation_lower_bound_mm'] for x in checks),
                         'checks': checks})
    return {
        'scope': 'Static cross-module AABB audit including other-module parts and reserves. Positive axis gaps prove separation only in the two listed poses. Within-module exact checks are separate. Not articulated motion, real cables or physical fit qualification.',
        'source_index_sha256': G.INDEX_SHA, 'source_step_sha256': G.SOURCE_STEP_SHA,
        'prototype_plate_sha256': sha(OUT / 'C1_mount_plate_PROTOTYPE.step'),
        'HEAD_plate_and_candidate_screw_union_bounds_mm': bounds,
        'static_arrangements': rows, 'manufacturing_release': False,
    }


def main():
    script_hash = sha(Path(__file__))
    design = json.loads((OUT / 'design-inputs.json').read_text())
    verification = json.loads((OUT / 'verification.json').read_text())
    assert design['generator_sha256'] == sha(Path(G.__file__))
    index_path = Path(__file__).resolve().parents[1] / 'model-index.json'
    assert sha(index_path) == G.INDEX_SHA
    index = json.loads(index_path.read_text())
    manifest = json.loads((OUT / 'manifest.json').read_text())
    for entry in manifest['files']:
        assert sha(OUT / entry['file']) == entry['sha256'], entry['file']
    reports = {'stl-independent-check.json': check_stl(verification),
               'cross-module-independent-check.json': check_other_modules(verification, index)}
    assert sha(Path(__file__)) == script_hash
    for name, report in reports.items():
        report['verification_script_sha256'] = script_hash
        (OUT / name).write_text(json.dumps(report, indent=2) + '\n')
    print('C1 prototype: exact-coordinate STL topology and both static arrangements passed; physical fit remains unqualified.')


if __name__ == '__main__':
    main()
