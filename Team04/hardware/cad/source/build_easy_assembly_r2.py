"""Isolated22-print R2 composition: two hook-axle socket-seat roofs only.

Requires an explicitly approved SHA of the frozen stock-servo-fasteners patch.
Parent CAD and packages are read-only. No physical or manufacturing release.
"""
from pathlib import Path
import argparse
import copy
import gzip
import hashlib
import json
import shutil
import sys

import cadlib as B
from build_arrival_candidate import load_brep
from step_io import read_parts
from OCP.BRepCheck import BRepCheck_Analyzer

CAD = Path(__file__).resolve().parents[1]
ROOT = CAD.parents[1]
PARENT = CAD / 'prototypes/easy-assembly-candidate'
PATCH = CAD / 'prototypes/stock-servo-fasteners'
OUT = CAD / 'prototypes/easy-assembly-r2'
sys.path.insert(0, str(CAD.parent / 'print/source'))
from build_arrival_layouts import read_stl, topology

PARENT_SHA = '25913c95a2d736dcc7ea7e6f3891308824ff51a93d4e052dcd57984b79a79a4f'
CHANGED = {'HEAD_upper_base', 'CHEST_upper_base'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def overlap(a, b):
    return all(min(a[i + 3], b[i + 3]) - max(a[i], b[i]) > 1e-6 for i in range(3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--patch-manifest-sha', required=True)
    args = parser.parse_args()
    assert len(args.patch_manifest_sha) == 64
    inputs = {}

    def frozen(path, expected=None):
        actual = sha(path)
        assert expected is None or actual == expected, str(path)
        inputs[str(path.relative_to(ROOT))] = actual
        return path

    def read(path, expected=None):
        return json.loads(frozen(path, expected).read_text())

    def bundle(folder, expected):
        data = read(folder / 'manifest.json', expected)
        for row in data['files']:
            frozen(folder / row['file'], row['sha256'])
        return data

    generator_sha = sha(frozen(Path(__file__)))
    for path in [CAD / 'source/cadlib.py', CAD / 'source/step_io.py',
                 CAD / 'source/build_arrival_candidate.py', CAD.parent / 'print/source/build_arrival_layouts.py']:
        frozen(path)
    bundle(PARENT, PARENT_SHA)
    patch_bundle = bundle(PATCH, args.patch_manifest_sha)
    base = read(PARENT / 'model-index.json')
    parent_manifest = read(PARENT / 'print-manifest.json')
    parent_check = read(PARENT / 'verification.json')
    patch = read(PATCH / 'replacements.json')
    patch_check = read(PATCH / 'verification.json')
    assert parent_check['all_scoped_nominal_checks_pass']
    assert patch_check['all_scoped_checks_pass']
    screw = patch_check['selected_hook_axle_screw']
    assert screw['thread'] == 'M3' and screw['head'] == 'socket' and screw['required'] == 2
    assert screw['length_mm'] in (10, 12)
    screw_label = 'M3×' + str(screw['length_mm'])
    assert set(patch['replacements']) == CHANGED
    assert set(patch['print_files']) >= CHANGED
    assert patch['parent_printed_step_sha256'] == base['source_step_sha256']
    assert patch['parent_manifest_sha256'] == PARENT_SHA
    assert patch_check['parent_manifest_sha256'] == PARENT_SHA
    assert len(patch['removed_parts']) == 2 and len(patch['added_parts']) == 2
    assert all(row['kind'] == 'HARDWARE_REF' for row in patch['added_parts'].values())
    # Bind inherited proofs to the exact parent input bytes as well as the
    # frozen parent artifact manifest; no fresh physical claim follows.
    for path, digest in parent_check['source_files_sha256'].items():
        frozen(ROOT / path, digest)
    source_files = patch_check.get('source_files_sha256', patch_check.get('input_sha256', {}))
    for path, digest in source_files.items():
        frozen(ROOT / path, digest)
    if 'generator_sha256' in patch_bundle:
        generator_candidates = [p for p in (CAD / 'source').glob('*stock*servo*.py')
                                if sha(p) == patch_bundle['generator_sha256']]
        assert len(generator_candidates) == 1
        frozen(generator_candidates[0], patch_bundle['generator_sha256'])
    parent_rows = {row['name']: row for row in parent_manifest['files']}
    assert len(parent_rows) == 22 and set(base['parts']) == set(parent_rows)
    assert sha(PARENT / 'MASCOT_EASY_ASSEMBLY_22_PRINTS.step') == base['source_step_sha256']
    OUT.mkdir(parents=True, exist_ok=True)
    for directory in ['stl', 'brep', 'changed-brep']:
        (OUT / directory).mkdir(exist_ok=True)
    shapes, parts, rows, meshes = {}, {}, [], {}
    copied = []
    for name, old in parent_rows.items():
        print('Checking R2 printed solid', name, flush=True)
        changed = name in CHANGED
        source = PATCH if changed else PARENT
        source_stl = source / (patch['print_files'][name] if changed else old['file'])
        source_brep = source / (patch['replacements'][name] if changed else 'brep/' + name + '.brep')
        frozen(source_stl)
        frozen(source_brep)
        shape = load_brep(source_brep)
        assert BRepCheck_Analyzer(shape).IsValid() and B.n_solids(shape) == 1
        shapes[name] = shape
        meta = copy.deepcopy(base['parts'][name])
        if changed:
            meta.update(patch.get('replacement_metadata', {}).get(name, {}))
        meta.update(kind='PRINT', bounds_mm=B.bounds(shape), volume_mm3=B.volume(shape),
                    solids=1, valid=True, physical_fit_qualified=False,
                    changed_from_parent=changed, easy_assembly_source='stock-servo-fasteners' if changed else 'easy-assembly-candidate')
        parts[name] = meta
        destination = OUT / 'stl' / (name + '.stl')
        shutil.copyfile(source_stl, destination)
        shutil.copyfile(source_brep, OUT / 'brep' / (name + '.brep'))
        # `changed` in the shared print schema means changed from production
        # baseline, while changed_from_parent means this R2 delta only.
        # Keep baseline-changed BREP copies for downstream cavity qualification.
        if changed or old.get('changed', False):
            shutil.copyfile(source_brep, OUT / 'changed-brep' / (name + '.brep'))
        if not changed:
            assert sha(destination) == old['sha256']
            copied.append(name)
        triangles = read_stl(destination)
        check = topology(triangles)
        assert check['watertight'] and check['consistent_winding']
        assert check['boundary_edges'] == check['nonmanifold_edges'] == 0
        rel_error = abs(check['signed_volume_mm3'] - B.volume(shape)) / B.volume(shape)
        assert rel_error < .002
        verts = triangles.reshape(-1, 3)
        bounds = [verts.min(axis=0).tolist(), verts.max(axis=0).tolist()]
        assert min(bounds[0]) > -.011 and abs(bounds[0][2]) < .011
        if check['connected_boundary_components'] > 1:
            assert not changed
            assert sha(source_brep) == sha(PARENT / 'brep' / (name + '.brep'))
            inherited = parent_check['mesh_checks'][name]
            assert inherited['raw_STL_topology'] == check
            assert not inherited['material_boundary_qualification']['mesh_defect_preserved']
            cavity = {'inherited_from_parent_byte_identical_STL_and_BREP': True,
                      'parent_qualification': inherited['material_boundary_qualification']}
        else:
            cavity = {'closed_single_boundary': True}
        meshes[name] = {'raw_STL_topology': check, 'relative_volume_error_from_BREP': rel_error,
                        'print_bounds_mm': bounds, 'material_boundary_qualification': cavity}
        row = copy.deepcopy(old)
        row.update(file=str(destination.relative_to(OUT)), sha256=sha(destination),
                   changed_from_parent=changed, already_oriented=True,
                   upstream_stl=str(source_stl.relative_to(CAD)), upstream_stl_sha256=sha(source_stl),
                   upstream_brep=str(source_brep.relative_to(CAD)), upstream_brep_sha256=sha(source_brep),
                   physical_fit_qualified=False, manufacturing_release=False,
                   orientation_applied_by_composer=None)
        if changed:
            source_print, = [r for r in patch_check['prints'] if r['name'] == name]
            row['supports_review_required'] = source_print['supports_review_required']
        rows.append(row)
    assert len(copied) == 20
    static = []
    names = sorted(shapes)
    for i, name in enumerate(names):
        for other in names[i + 1:]:
            if overlap(parts[name]['bounds_mm'], parts[other]['bounds_mm']):
                volume = B.common_volume(shapes[name], shapes[other])
                assert volume is not None and abs(volume) < .001, (name, other, volume)
                static.append({'parts': [name, other], 'common_volume_mm3': volume,
                               'contains_changed_part': name in CHANGED or other in CHANGED})
    step = OUT / 'MASCOT_EASY_ASSEMBLY_R2_22_PRINTS.step'
    print('Writing and re-reading R2 22-part STEP', flush=True)
    B.export_step(step, shapes, 'MASCOT_EASY_ASSEMBLY_R2_22_PRINTS_REVIEW')
    got = read_parts(step)
    assert len(got) == 22 and {p['name'] for p in got} == set(shapes)
    roundtrip = []
    for p in got:
        ref = parts[p['name']]
        bounds_error = max(abs(a - b) for a, b in zip(p['bounds'], ref['bounds_mm']))
        volume_error = abs(p['volume'] - ref['volume_mm3'])
        assert p['valid'] and B.n_solids(p['shape']) == 1
        assert bounds_error < .001 and volume_error < max(.01, ref['volume_mm3'] * 1e-6)
        roundtrip.append({'name': p['name'], 'valid_one_solid': True,
                          'maximum_bounds_error_mm': bounds_error, 'volume_error_mm3': volume_error})
    step_sha = sha(step)
    (OUT / (step.name + '.gz')).write_bytes(gzip.compress(step.read_bytes(), mtime=0))
    flags = dict(manufacturing_release=False, physical_fit_pass=False, final_qualified=False)
    report = {**flags, 'scope': '22 printed parts only; two changed roofs,20 identical STL/BREP pairs. Parent and patch nominal proofs linked, all22 raw STL closures and STEP roundtrip checked; printed-only static pairs checked. No new whole-hardware physical, powered, thermal or load qualification.',
              'source_files_sha256': inputs, 'source_parent_manifest_sha256': PARENT_SHA,
              'source_patch_manifest_sha256': args.patch_manifest_sha,
              'source_parent_step_sha256': base['source_step_sha256'], 'candidate_step_sha256': step_sha,
              'changed_prints': sorted(CHANGED), 'byte_identical_unchanged_prints': sorted(copied),
              'mesh_checks': meshes, 'STEP_roundtrip': roundtrip, 'printed_only_static_intersections': static,
              'inherited_parent_verification_sha256': sha(PARENT / 'verification.json'),
              'patch_verification_sha256': sha(PATCH / 'verification.json'),
              'hardware_reference_overlay_only': {'removed_parts': patch['removed_parts'], 'added_parts': patch['added_parts']},
              'inventory_delta': {'M3x10_countersunk_required': 0,
                                  'selected_hook_axle_screw': screw, 'M3x20_additional_still_needed': 3},
              'all_scoped_nominal_checks_pass': True}
    index = {**flags, 'revision': 'EASY-ASSEMBLY-R2-22-PRINTS-20261106',
             'scope': '22 PRINT only; hardware and removable tools omitted',
             'source_step_sha256': step_sha, 'parent_printed_step_sha256': base['source_step_sha256'],
             'parent_full_assembly_step_sha256': base['parent_full_assembly_step_sha256'], 'parts': parts}
    for name, data in [('model-index.json', index), ('verification.json', report),
                       ('print-manifest.json', {**flags, 'printed_count': 22, 'candidate_step_sha256': step_sha,
                                                'step_scope': index['scope'], 'files': rows})]:
        (OUT / name).write_text(json.dumps(data, indent=2) + '\n')
    (OUT / 'README.md').write_text(f'''# 조립 후보 R2: 보유 소켓볼트용 후크 축

기존22개 후보에서 H/C 상판의 후크 축 좌면2곳만 소켓머리에 맞게 수정했습니다. 나머지20개 STL/BREP는 부모 패키지와 바이트가 같습니다. 기존 후보와 생산 마스터는 보존합니다.

- [조립 좌표 STEP](MASCOT_EASY_ASSEMBLY_R2_22_PRINTS.step) / [압축 STEP](MASCOT_EASY_ASSEMBLY_R2_22_PRINTS.step.gz): **출력품22개만** 포함합니다. 구매품·나사·전자장치 전체 조립체가 아닙니다.
- `stl/`: 출력 방향을 적용한22개 파일. 프린터·재료·서포트 설정이 적용된 슬라이스 파일은 아닙니다.
- [후크 좌면 수정 근거](../stock-servo-fasteners/README.md): 보유{screw_label} 소켓머리를 후크축2곳에 사용합니다. 후크축용 M3×10 접시머리2개 요구는 제거됩니다. 다른 조인트 배정과 남은 수량은 위 검증보고서의 inventory 항목을 참조합니다. 실제 머리/접촉/나사산/축 회전 시험은 미완료입니다.
- 게이트 베어링의 M3×30 대안은 채택하지 않았습니다. 게이트 베어링4+후크 혼4에 M3×20 총8개가 필요하므로 **보유5개 외3개가 여전히 필요**합니다.
- [부모22개 구성과 조립 순서](../easy-assembly-candidate/README.md), [남은 확보 명세](../../../parts/Assembly-Next-Actions-KO.md), [변경과 검증](verification.json), [출처/파일해시](print-manifest.json).
- [모터 너트 로더](../easy-column-motor/stl/MOTOR_NUT_LOADER_TOOL.stl)는 별도 임시공구이며22개 부품에 넣지 않았습니다.

빈 하판에 모터캡 너트와 기둥 너트를 넣고 로더를 제거한 뒤 기둥, 모터/바퀴/게이트, 상판볼트, 전자부품 순서로 조립합니다. 상판기둥 볼트는 소켓15개+접시3개입니다. 일체형 게이트는 서포트가 필요한 후보이고 슬라이서/서포트 제거/실물강도 시험은 미완료입니다.

검증은 부모와 수정안의 고정된 근거 연결, 유효 단일 BREP, 원시STL 폐곡면/방향/체적 및 기존 내부공동 보존, STEP22개 재수입, 출력품끼리의 정적 간섭입니다. 수정안의 후크/하드웨어 범위 검토는 원본 보고서로 연결합니다. 전체 구매품·모든 관절을 다시 실물 구동 검증한 결과가 아닙니다.

실제 클램프 A/B와 휠, 너트/볼트/금속슬리브, 공구, 출력 오차, 전원·배선·접착·주행 확인이 남습니다. `manufacturing_release=false`, `physical_fit_pass=false`, `final_qualified=false`입니다.
''')
    assert sha(Path(__file__)) == generator_sha
    assert all(sha(ROOT / path) == digest for path, digest in inputs.items()), 'Input changed during build'
    files = [{'file': str(p.relative_to(OUT)), 'sha256': sha(p)}
             for p in sorted(OUT.rglob('*')) if p.is_file() and p.name != 'manifest.json']
    (OUT / 'manifest.json').write_text(json.dumps({**flags, 'generator_sha256': generator_sha,
        'source_parent_manifest_sha256': PARENT_SHA, 'source_patch_manifest_sha256': args.patch_manifest_sha,
        'printed_count': 22, 'files': files}, indent=2) + '\n')
    print(json.dumps({'printed_count': 22, 'unchanged_byte_copies': 20, 'STEP_sha256': step_sha,
                      'manifest_sha256': sha(OUT / 'manifest.json'), 'all_scoped_checks_pass': True}), flush=True)


if __name__ == '__main__':
    main()
