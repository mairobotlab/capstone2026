"""Compose an isolated 22-PRINT easy-assembly review package.

The starting point is the camera-tape 24-print candidate. Nine column-related
solids are replaced and four split-gate prints become two integrated gates.
Hardware references and the removable nut loader are deliberately not included
in this printed-parts STEP. Existing packages and the production master stay
unchanged. No manufacturing or physical-fit release is implied.
"""
from pathlib import Path
import copy
import gzip
import hashlib
import json
import shutil
import sys

import numpy as np
import trimesh
import cadlib as B
from build_arrival_candidate import load_brep
from step_io import read_parts
from OCP.BRepCheck import BRepCheck_Analyzer

CAD = Path(__file__).resolve().parents[1]
ROOT = CAD.parents[1]
PARENT = CAD / 'prototypes/arrival-fit-tape-camera'
CONTEXT = CAD / 'prototypes/arrival-fit-candidate'
COLUMN = CAD / 'prototypes/easy-column-motor'
GATE = CAD / 'prototypes/easy-servo-joints'
OUT = CAD / 'prototypes/easy-assembly-candidate'
PRINT_SOURCE = CAD.parent / 'print/source'
sys.path.insert(0, str(PRINT_SOURCE))
from build_arrival_layouts import read_stl, indexed, topology, qualify_input_mesh

COLUMN_MANIFEST_SHA = '5c65a984b2d34c6eaa3509708f4c60d86e10ce5336c7d0a57f77802e3a58f79d'
COLUMN_REVIEW_SHA = '1a46e12aaaf607cd17cd6b839a41abfb08ab1957cc5ab9b6b0ca58b884ecdf62'
GATE_MANIFEST_SHA = '9f440bee963453741b260b2a9bf1b5464558329227a4025ccdd19981befcbac1'
EPS = .001


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def overlap(a, b):
    return all(min(a[i + 3], b[i + 3]) - max(a[i], b[i]) > 1e-6 for i in range(3))


def main():
    inputs = {}

    def frozen(path, expected=None):
        actual = sha(path)
        if expected is not None:
            assert actual == expected, str(path)
        inputs[str(path.relative_to(ROOT))] = actual
        return path

    def bundle(folder, digest=None, generator=None):
        manifest = json.loads(frozen(folder / 'manifest.json', digest).read_text())
        for row in manifest['files']:
            frozen(folder / row['file'], row['sha256'])
        if generator:
            frozen(CAD / 'source' / generator, manifest['generator_sha256'])
        return manifest

    frozen(Path(__file__))
    for helper in [CAD / 'source/cadlib.py', CAD / 'source/step_io.py',
                   CAD / 'source/build_arrival_candidate.py', PRINT_SOURCE / 'build_arrival_layouts.py']:
        frozen(helper)
    bundle(PARENT)
    bundle(COLUMN, COLUMN_MANIFEST_SHA, 'prototype_easy_column_motor.py')
    bundle(GATE, GATE_MANIFEST_SHA, 'prototype_easy_servo_joints.py')
    frozen(COLUMN / 'independent-review.json', COLUMN_REVIEW_SHA)
    base = json.loads(frozen(PARENT / 'model-index.json').read_text())
    manifest = json.loads(frozen(PARENT / 'print-manifest.json').read_text())
    col_patch = json.loads(frozen(COLUMN / 'replacements.json').read_text())
    gate_patch = json.loads(frozen(GATE / 'replacements.json').read_text())
    col_check = json.loads(frozen(COLUMN / 'verification.json').read_text())
    gate_check = json.loads(frozen(GATE / 'verification.json').read_text())
    proof = json.loads(frozen(CONTEXT / 'baseline-cache-provenance.json').read_text())
    parent_check = json.loads(frozen(CONTEXT / 'combined-verification.json').read_text())
    assert proof['status'] == 'EXACT_MASTER_IMPORT_CACHE_MATCH' and proof['exact_match_count'] == 371
    assert proof['byte_mismatch_count'] == 0 and parent_check['pass_nominal_checks']
    frozen(CAD / 'MASCOT.step', proof['source_step_sha256'])
    frozen(CAD / 'model-index.json', proof['source_index_sha256'])
    assert base['source_step_sha256'] == manifest['candidate_step_sha256']
    assert col_patch['parent_printed_step_sha256'] == base['source_step_sha256']
    assert gate_check['source_print_step_sha256'] == base['source_step_sha256']
    assert col_check['motor_loader_pass'] and gate_check['all_scoped_checks_pass']
    assert len(col_patch['replacements']) == 9 and len(gate_patch['added_parts']) == 2
    assert col_check['inventory']['M3x8_socket_top_bolts_required'] == 15
    assert col_check['inventory']['M3x8_countersunk_top_bolts_required'] == 3
    source_step = frozen(PARENT / 'MASCOT_TAPE_CAMERA_PRINTED_PARTS.step.gz')
    assert hashlib.sha256(gzip.decompress(source_step.read_bytes())).hexdigest() == base['source_step_sha256']
    original_layout = json.loads(frozen(CAD.parent / 'print/layout/layout-checks.json').read_text())
    original_rows = {r['name']: r for p in original_layout['modules'] for r in p['rows']}
    frozen(CAD / 'print-manifest.json')
    OUT.mkdir(parents=True, exist_ok=True)
    for directory in ['stl', 'brep', 'changed-brep']:
        (OUT / directory).mkdir(exist_ok=True)
    source_rows = {r['name']: r for r in manifest['files']}
    assert len(source_rows) == 24
    removed_prints = sorted(set(source_rows) & set(gate_patch['removed_parts']))
    assert len(removed_prints) == 4
    specifications = {}
    for name, row in source_rows.items():
        if name in removed_prints:
            continue
        if name in col_patch['replacements']:
            specifications[name] = {'stl': COLUMN / col_patch['print_files'][name],
                                    'brep': COLUMN / col_patch['replacements'][name],
                                    'meta': {**base['parts'][name], **col_patch['replacement_metadata'][name]},
                                    'already_oriented': True, 'source': 'easy-column-motor', 'changed': True}
        else:
            path = CAD / row['upstream_brep']
            frozen(path, row['upstream_brep_sha256'])
            if path.parent == CAD / 'cache':
                assert row['upstream_brep_sha256'] == proof['cache_sha256_after'][name]
                assert row['upstream_brep_sha256'] == parent_check['baseline_cache_sha256'][name]
            specifications[name] = {'stl': frozen(PARENT / row['file'], row['sha256']),
                                    'brep': path, 'meta': copy.deepcopy(base['parts'][name]),
                                    'already_oriented': row['already_oriented'], 'source': 'arrival-fit-tape-camera',
                                    'changed': row['changed']}
    for name, q in gate_patch['added_parts'].items():
        assert q['kind'] == 'PRINT'
        specifications[name] = {'stl': GATE / gate_patch['print_files'][name], 'brep': GATE / q['file'],
                                'meta': copy.deepcopy(q), 'already_oriented': True,
                                'source': 'easy-servo-joints', 'changed': True}
    assert len(specifications) == 22
    shapes, meta, rows, mesh_checks = {}, {}, [], {}
    for name, spec in specifications.items():
        print('Checking printed solid', name, flush=True)
        src_stl, src_brep = frozen(spec['stl']), frozen(spec['brep'])
        shape = load_brep(src_brep)
        assert BRepCheck_Analyzer(shape).IsValid() and B.n_solids(shape) == 1
        shapes[name] = shape
        meta[name] = {**spec['meta'], 'kind': 'PRINT', 'bounds_mm': B.bounds(shape),
                      'volume_mm3': B.volume(shape), 'solids': 1, 'valid': True,
                      'easy_assembly_source': spec['source'], 'physical_fit_qualified': False}
        dst_brep = OUT / 'brep' / (name + '.brep')
        shutil.copyfile(src_brep, dst_brep)
        if spec['changed']:
            shutil.copyfile(src_brep, OUT / 'changed-brep' / (name + '.brep'))
        dst_stl = OUT / 'stl' / (name + '.stl')
        orient = None
        if spec['already_oriented']:
            shutil.copyfile(src_stl, dst_stl)
        else:
            old = original_rows[name]
            assert old['source_stl_sha256'] == sha(src_stl)
            triangles = read_stl(src_stl)
            rotation = np.array(old['rotation_matrix'], dtype=float)
            assert abs(np.linalg.det(rotation) - 1) < 1e-9
            transformed = triangles @ rotation.T
            translation = -transformed.reshape(-1, 3).min(axis=0)
            transformed += translation
            vertices, faces = indexed(transformed)
            trimesh.Trimesh(vertices=vertices, faces=faces, process=False).export(dst_stl, file_type='stl')
            got = read_stl(dst_stl)
            error = float(np.max(np.abs(got - transformed)))
            assert got.shape == transformed.shape and error < 1e-5
            orient = {'rotation_matrix': rotation.tolist(), 'translation_mm': translation.tolist(),
                      'maximum_float32_coordinate_roundtrip_error_mm': error,
                      'source_layout_sha256': sha(CAD.parent / 'print/layout/layout-checks.json')}
        triangles = read_stl(dst_stl)
        topo = topology(triangles)
        assert topo['watertight'] and topo['consistent_winding']
        assert topo['boundary_edges'] == topo['nonmanifold_edges'] == 0
        volume_error = abs(topo['signed_volume_mm3'] - B.volume(shape)) / B.volume(shape)
        assert volume_error < .002
        bounds = np.array([triangles.reshape(-1, 3).min(axis=0), triangles.reshape(-1, 3).max(axis=0)])
        assert np.min(bounds[0]) > -.011 and abs(bounds[0, 2]) < .011
        # The old CHEST/ABDOMEN cavities are legitimate boundaries of one solid.
        # Pin their source caches before the topology helper compares geometry.
        if topo['connected_boundary_components'] > 1:
            frozen(CAD / 'cache' / (name + '.brep'), proof['cache_sha256_after'][name])
        entry = {'changed': spec['changed'], 'sha256': sha(dst_stl)}
        qualification = qualify_input_mesh(name, triangles, topo, entry, OUT, original_rows.get(name))
        assert not qualification['mesh_defect_preserved']
        supports = True if name.endswith('_gate_integrated_PROTOTYPE') else None
        mesh_checks[name] = {'raw_STL_topology': topo, 'material_boundary_qualification': qualification,
                             'relative_volume_error_from_BREP': volume_error, 'print_bounds_mm': bounds.tolist(),
                             'additional_orientation': orient, 'supports_required': supports}
        rows.append({'name': name, 'module': meta[name]['module'], 'file': str(dst_stl.relative_to(OUT)),
                     'sha256': sha(dst_stl), 'changed': spec['changed'], 'already_oriented': True,
                     'manufacturing_release': False, 'physical_fit_qualified': False,
                     'supports_required': supports, 'slicer_validation_complete': False,
                     'upstream_stl': str(src_stl.relative_to(CAD)), 'upstream_stl_sha256': sha(src_stl),
                     'upstream_brep': str(src_brep.relative_to(CAD)), 'upstream_brep_sha256': sha(src_brep),
                     'orientation_applied_by_composer': orient})
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    static_checks = []
    names = sorted(shapes)
    for i, name in enumerate(names):
        for other in names[i + 1:]:
            if overlap(bb[name], bb[other]):
                value = B.common_volume(shapes[name], shapes[other])
                assert value is not None and abs(value) < EPS, (name, other, value)
                static_checks.append({'parts': [name, other], 'common_volume_mm3': value})
    # Cross-check the new gate-fill motion bounds against all nine changed
    # column solids. The original gate surfaces have separate source audits.
    sweep_checks = []
    for module, q in gate_check['modules'].items():
        for sweep in q['continuous_new_material_sweep_checks']:
            hits = [n for n in col_patch['replacements'] if overlap(sweep['bounds_mm'], bb[n])]
            assert not hits
            sweep_checks.append({'module': module, 'gate_added_material_motion_bounds_mm': sweep['bounds_mm'],
                                 'changed_column_parts_checked': sorted(col_patch['replacements']),
                                 'overlapping_bounds': hits})
    step = OUT / 'MASCOT_EASY_ASSEMBLY_22_PRINTS.step'
    print('Writing and re-reading 22-part STEP', flush=True)
    B.export_step(step, shapes, 'MASCOT_EASY_ASSEMBLY_22_PRINTS_REVIEW')
    readback = read_parts(step)
    assert len(readback) == 22 and {p['name'] for p in readback} == set(shapes)
    roundtrip = []
    for p in readback:
        q = meta[p['name']]
        assert p['valid'] and B.n_solids(p['shape']) == 1
        bounds_error = max(abs(a - b) for a, b in zip(p['bounds'], q['bounds_mm']))
        volume_error = abs(p['volume'] - q['volume_mm3'])
        assert bounds_error < .001 and volume_error < max(.01, q['volume_mm3'] * 1e-6)
        roundtrip.append({'name': p['name'], 'valid_one_solid': True,
                          'maximum_bounds_error_mm': bounds_error, 'volume_error_mm3': volume_error})
    step_sha = sha(step)
    (OUT / (step.name + '.gz')).write_bytes(gzip.compress(step.read_bytes(), mtime=0))
    report = {'manufacturing_release': False, 'physical_fit_pass': False, 'final_qualified': False,
              'scope': '22 printed solids only. Source bundles and baseline cache provenance verified. Raw STL closure/material cavities, STEP roundtrip, printed-only static intersections, and new gate-fill motion bounds against changed column solids checked. Not a new full hardware motion/thermal/strength/adhesive test.',
              'source_files_sha256': inputs, 'source_column_independent_review_sha256': COLUMN_REVIEW_SHA,
              'source_parent_print_step_sha256': base['source_step_sha256'], 'candidate_step_sha256': step_sha,
              'parts_before': 24, 'column_replacements': sorted(col_patch['replacements']),
              'removed_split_gate_prints': removed_prints, 'added_integrated_gates': sorted(gate_patch['added_parts']),
              'parts_after': 22, 'mesh_checks': mesh_checks, 'STEP_roundtrip': roundtrip,
              'printed_only_static_intersections': static_checks,
              'new_gate_fill_motion_vs_modified_columns': sweep_checks,
              'source_hardware_counts': col_check['inventory'],
              'nut_loader_is_not_a_robot_part': True, 'loader_link': '../easy-column-motor/stl/MOTOR_NUT_LOADER_TOOL.stl',
              'support_or_slicer_qualification': False, 'all_scoped_nominal_checks_pass': True}
    index = {'revision': 'EASY-ASSEMBLY-22-PRINTS-20261106', 'scope': '22 PRINT solids only; hardware and removable tools omitted',
             'source_step_sha256': step_sha, 'parent_printed_step_sha256': base['source_step_sha256'],
             'parent_full_assembly_step_sha256': base['parent_full_assembly_step_sha256'],
             'manufacturing_release': False, 'physical_fit_pass': False, 'final_qualified': False, 'parts': meta}
    for name, data in [('model-index.json', index), ('verification.json', report),
                       ('print-manifest.json', {'printed_count': 22, 'candidate_step_sha256': step_sha,
                                                'manufacturing_release': False, 'physical_fit_pass': False,
                                                'final_qualified': False, 'step_scope': index['scope'], 'files': rows})]:
        (OUT / name).write_text(json.dumps(data, indent=2) + '\n')
    (OUT / 'README.md').write_text('''# 조립을 단순화한 22개 출력품 검토 후보

카메라 테이프판을 포함한 기존24개에서 상판3개·하판6개의 기둥 체결을 교체하고, H/A의 분할 게이트4개를 일체형2개로 합쳤습니다. **기존24개 패키지는 유지합니다.** 이 폴더는 시험 전 검토 후보입니다.

- [조립 좌표 STEP](MASCOT_EASY_ASSEMBLY_22_PRINTS.step) / [압축 STEP](MASCOT_EASY_ASSEMBLY_22_PRINTS.step.gz): 출력품22개만 들어 있으며 구매 부품·나사·전자장치의 전체 조립체는 아닙니다.
- `stl/`: 베드 바닥 방향을 적용한22개 STL. 상판/하판과 캡/C1판은 각각의 검토된 원본 출력 자세를 유지했습니다. 남아 있는 후크2개는 기존 배치의 회전행렬로 방향만 적용했습니다. 슬라이서 서포트·재료·프로파일은 포함하지 않습니다.
- [기둥·모터 조립 설명](../easy-column-motor/README.md): 수나사 아래/암나사 위. 상부M3×8은 소켓15개+접시3개입니다. H/C의 서보 근처 두 축은0.5mm 이동했습니다.
- [일체형 게이트 설명](../easy-servo-joints/README.md): 플랩 연결용 접시나사8개·얇은너트8개 제거. **힌지 아래와 HEAD 창 등에 서포트가 필요한 시험안**입니다. 서포트 제거·슬라이서·실물 시험은 완료되지 않았습니다.
- [모터 너트 로더](../easy-column-motor/stl/MOTOR_NUT_LOADER_TOOL.stl)는 선택 출력하는 임시 공구입니다.22개 차체 부품에 포함하지 않았으며 로봇 안에 남겨두지 않습니다.
- [최신 재고 대조](../../../parts/Easy-Assembly-Fasteners-KO.md) · [파일별 출처](print-manifest.json) · [검증 기록](verification.json)

조립은 빈 하판에 모터 캡 너트를 넣고 로더를 제거한 뒤, 기둥 너트와 기둥을 조립하는 순서입니다. 모터·바퀴·게이트를 장착하고 상판의 위쪽 볼트를 체결한 후 전자부품을 설치합니다. 기둥 너트를 이전처럼 상판에 먼저 넣는 구형 순서와 섞지 마세요.

기하 검증은22개 BREP의 단일 유효 솔리드, 원시STL 폐곡면/방향, 기존 내부 공동 보존, STEP 재읽기 좌표·체적, 출력품끼리의 정적 간섭, 새 게이트 구멍복원 재료의 연속 회전범위와 변경된 기둥 부품의 분리까지입니다. 별도 기둥 검토의 원본 근거도 해시로 연결했습니다. 기존 전체 구매부품을 다시 포함해 모든 구동 시험을 새로 수행했다는 뜻은 아닙니다.

실제 너트·나사 머리·나사 물림·출력 오차, 일체형 게이트의 서포트/강도, 접착·배선·전원 및 주행 시험은 미완료입니다. `manufacturing_release=false`, `physical_fit_pass=false`, `final_qualified=false`입니다.
''')
    assert all(sha(ROOT / name) == digest for name, digest in inputs.items()), 'An input changed while building'
    files = [{'file': str(p.relative_to(OUT)), 'sha256': sha(p)}
             for p in sorted(OUT.rglob('*')) if p.is_file() and p.name != 'manifest.json']
    (OUT / 'manifest.json').write_text(json.dumps({'generator_sha256': sha(Path(__file__)),
        'source_column_manifest_sha256': COLUMN_MANIFEST_SHA, 'source_gate_manifest_sha256': GATE_MANIFEST_SHA,
        'manufacturing_release': False, 'physical_fit_pass': False, 'final_qualified': False,
        'printed_count': 22, 'files': files}, indent=2) + '\n')
    print(json.dumps({'printed_parts': 22, 'STEP_sha256': step_sha, 'STL_checks_pass': True,
                      'STEP_roundtrip_pass': True, 'output': str(OUT), 'manufacturing_release': False}), flush=True)


if __name__ == '__main__':
    main()
