"""Place the six already-oriented fit trial STLs on one unsliced generic plate.

Consumes the trial pack manifest; does not rewrite its guide, manifest or ZIP.
Uses the same rigid transform, 3MF export and exact readback checks as the full
arrival layout generator.
"""
from pathlib import Path
import hashlib
import json
import itertools
import numpy as np
import build_arrival_layouts as layout

PRINT = Path(__file__).resolve().parents[1]
TRIALS = PRINT / 'arrival-fit-trials'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    generator_sha = sha(Path(__file__))
    helper_sha = sha(Path(layout.__file__))
    manifest_path = TRIALS / 'manifest.json'
    manifest_sha = sha(manifest_path)
    manifest = json.loads(manifest_path.read_text())
    assert len(manifest['files']) == 6
    sources = {}
    for row in manifest['files']:
        path = (TRIALS / row['file']).resolve()
        assert sha(path) == row['sha256'] and row['already_oriented'] is True
        name = row.get('name', path.stem)
        assert name not in sources
        triangles = layout.read_stl(path)
        check = layout.topology(triangles)
        assert check['watertight'] and check['consistent_winding'] and check['connected_boundary_components'] == 1
        assert check['boundary_edges'] == check['nonmanifold_edges'] == 0 and check['signed_volume_mm3'] > 0
        sources[name] = {'path': path, 'sha256': row['sha256'], 'module': 'FIT_TRIALS',
            'triangles': triangles, 'rotation': np.eye(3), 'orientation': 'Already-oriented fit STL bed face retained; only in-plane packing rotation.',
            'already_oriented': True, 'input_topology': check,
            'mesh_status': {'status': 'single_closed_boundary', 'mesh_defect_preserved': False},
            'mesh_repaired': False, 'geometry_changed': None,
            'size_mm': (triangles.max(axis=(0, 1)) - triangles.min(axis=(0, 1))).tolist(),
            'upstream_source': row.get('source')}
    rectangles = [(n, *q['size_mm'][:2]) for n, q in sources.items()]
    # Six objects are small enough to inspect every ordering. Prefer a compact
    # footprint and centre that footprint, retaining all 8 mm separations.
    candidates = []
    for order in itertools.permutations(rectangles):
        packed = layout.pack_order(order)
        if packed is None:
            continue
        extents = []
        for row in packed:
            size = sources[row['name']]['size_mm'][:2]
            if row['rotate_z_90']:
                size = size[::-1]
            extents.append(np.array(row['xy_mm']) + size)
        low = np.min([q['xy_mm'] for q in packed], axis=0)
        high = np.max(extents, axis=0)
        size = high - low
        candidates.append(((float(size.prod()), float(size.max())), packed, low, high))
    assert candidates, 'Six trials do not fit one unscaled generic plate.'
    _, placement, low, high = min(candidates, key=lambda q: q[0])
    shift = (np.array([220., 220.]) - (high - low)) / 2 - low
    for row in placement:
        row['xy_mm'] = (np.array(row['xy_mm']) + shift).tolist()
    layout.OUT = TRIALS
    plate = layout.write_plate('FIT_TRIALS', 1, 1, placement, sources)
    report = {'source_manifest': str(manifest_path), 'source_manifest_sha256': manifest_sha,
              'generator_sha256': generator_sha, 'layout_helper_sha256': helper_sha,
              'total_parts': 6, 'total_plates': 1, 'plate_mm': [220, 220], 'scale': 1,
              'minimum_part_gap_mm': 8, 'minimum_edge_margin_mm': 5,
              'sliced': False, 'manufacturing_release': False, 'physical_fit_pass': False,
              'print_orientation_qualified': False, 'printer_profile': None,
              'supports_generated': False, 'brim_generated': False,
              'maximum_model_height_mm': max(q['size_mm'][2] for q in sources.values()),
              'centred_xy_footprint_mm': (high - low).tolist(),
              'source_provenance': {n: {'source': q['upstream_source'], 'copied_stl_sha256': q['sha256']} for n, q in sources.items()},
              'plates': [plate]}
    (TRIALS / 'trial-layout-checks.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    (TRIALS / 'Trial-Print-Preview.html').write_text('<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MASCOT fit trials</title><style>body{font:17px sans-serif;max-width:1000px;margin:30px auto;padding:0 20px;color:#20313d}img{width:100%}</style><h1>조립 시험품 6개 — 한 판 배치</h1><p>220×220 mm, 100%, 간격8 mm, 가장자리5 mm. 미슬라이싱 일반3MF이며 프린터·서포트·브림 설정은 없습니다.</p><p><a href="' + plate['file'] + '">시험판 3MF 다운로드</a> · <a href="README.md">시험 조립 안내</a> · <a href="trial-layout-checks.json">검증 기록</a></p><img alt="6개 시험 부품 배치" src="' + plate['preview'] + '"></html>')
    files = [plate['file'], plate['preview'], 'trial-layout-checks.json', 'Trial-Print-Preview.html']
    (TRIALS / 'trial-layout-manifest.json').write_text(json.dumps({'manufacturing_release': False,
        'files': [{'file': n, 'sha256': sha(TRIALS / n)} for n in files]}, indent=2) + '\n')
    assert sha(Path(__file__)) == generator_sha and sha(Path(layout.__file__)) == helper_sha
    assert sha(manifest_path) == manifest_sha
    assert all(sha(q['path']) == q['sha256'] for q in sources.values())
    print(json.dumps({'3mf': str(TRIALS / plate['file']), 'parts': 6, 'plates': 1,
        'readback_exact': True, 'all_closed_single_component': True, 'manufacturing_release': False}))


if __name__ == '__main__':
    main()
