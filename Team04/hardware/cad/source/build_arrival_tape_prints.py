"""Compose the 24 printable solids with the user's tape-camera choice.

The STEP deliberately contains printed parts only. The earlier full hardware
assembly remains a pinned context, with camera removal/replacement metadata in
the tape prototype. No previous full-assembly test is relabelled as a new run.
"""
from pathlib import Path
import copy
import gzip
import hashlib
import json
import shutil

import cadlib as B
from build_arrival_candidate import load_brep
from step_io import read_parts

CAD = Path(__file__).resolve().parents[1]
PARENT = CAD / 'prototypes/arrival-fit-candidate'
CAMERA = CAD / 'prototypes/camera-tape-mount'
OUT = CAD / 'prototypes/arrival-fit-tape-camera'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    inputs = {}

    def frozen(path, expected=None):
        value = sha(path)
        if expected is not None:
            assert value == expected, path
        inputs[str(path.relative_to(CAD))] = value
        return path

    frozen(Path(__file__))
    parent_manifest = json.loads(frozen(PARENT / 'manifest.json').read_text())
    for row in parent_manifest['files']:
        frozen(PARENT / row['file'], row['sha256'])
    parent = json.loads(frozen(PARENT / 'model-index.json').read_text())
    report = json.loads(frozen(PARENT / 'combined-verification.json').read_text())
    assert report['pass_nominal_checks'] and report['candidate_step_sha256'] == parent['source_step_sha256']
    proof = json.loads(frozen(PARENT / 'baseline-cache-provenance.json').read_text())
    # Camera source bundle pins the parent roofs and the applied removal-only proof.
    camera_manifest = json.loads(frozen(CAMERA / 'manifest.json').read_text())
    for row in camera_manifest['files']:
        frozen(CAMERA / row['file'], row['sha256'])
    patch = json.loads((CAMERA / 'replacements.json').read_text())
    assert patch['parent_arrival_step_sha256'] == parent['source_step_sha256']
    camera_checks = json.loads((CAMERA / 'verification.json').read_text())
    for row in camera_checks['modules'].values():
        assert row['brep_valid'] and row['solids'] == 1
        assert abs(row['new_hard_material_mm3']) < .001
        assert abs(row['removed_material_equals_nominal_tape_symmetric_difference_mm3']) < .001
    previous = json.loads(frozen(PARENT / 'print-manifest.json').read_text())
    OUT.mkdir(parents=True, exist_ok=True)
    for folder in ['stl', 'changed-brep']:
        (OUT / folder).mkdir(exist_ok=True)
    rows, shapes, meta = [], {}, {}
    for old in previous['files']:
        row = copy.deepcopy(old)
        name = row['name']
        src = frozen(PARENT / row['file'], row['sha256'])
        if name in patch['print_files']:
            src = CAMERA / patch['print_files'][name]
            brep = CAMERA / patch['replacements'][name]
            row.update(already_oriented=True, changed=True, geometry_changed=True,
                       camera_tape_update=True)
        elif row['changed']:
            brep = frozen(PARENT / 'changed-brep' / (name + '.brep'))
        else:
            brep = frozen(CAD / 'cache' / (name + '.brep'), report['baseline_cache_sha256'][name])
        shape = load_brep(brep)
        assert B.n_solids(shape) == 1
        shapes[name] = shape
        meta[name] = copy.deepcopy(parent['parts'][name])
        meta[name].update(patch.get('replacement_metadata', {}).get(name, {}))
        meta[name].update(bounds_mm=B.bounds(shape), volume_mm3=B.volume(shape))
        dest = OUT / 'stl' / (name + '.stl')
        shutil.copyfile(src, dest)
        row.update(file=dest.relative_to(OUT).as_posix(), sha256=sha(dest),
                   upstream_stl=str(src.relative_to(CAD)), upstream_brep=str(brep.relative_to(CAD)),
                   upstream_brep_sha256=sha(brep))
        if row['changed']:
            shutil.copyfile(brep, OUT / 'changed-brep' / (name + '.brep'))
        rows.append(row)
    assert len(shapes) == 24 and len(patch['replacements']) == 3
    step = OUT / 'MASCOT_TAPE_CAMERA_PRINTED_PARTS.step'
    print('Writing 24 printed solids at assembly coordinates', flush=True)
    B.export_step(step, shapes, 'MASCOT_TAPE_CAMERA_PRINTED_PARTS_CANDIDATE')
    readback = read_parts(step)
    assert len(readback) == 24 and {q['name'] for q in readback} == set(shapes)
    for part in readback:
        original = meta[part['name']]
        assert part['valid'] and B.n_solids(part['shape']) == 1
        assert max(abs(a - b) for a, b in zip(part['bounds'], original['bounds_mm'])) < .001
        assert abs(part['volume'] - original['volume_mm3']) < max(.01, part['volume'] * 1e-6)
    step_sha = sha(step)
    with step.open('rb') as src, gzip.open(str(step) + '.gz', 'wb') as dst:
        shutil.copyfileobj(src, dst)
    step.unlink()
    index = {'revision': 'ARRIVAL-TAPE-CAMERA-PRINTS-20261106', 'scope': '24 printed solids only; hardware omitted',
             'source_step_sha256': step_sha, 'parent_full_assembly_step_sha256': parent['source_step_sha256'],
             'manufacturing_release': False, 'physical_fit_pass': False, 'parts': meta}
    (OUT / 'model-index.json').write_text(json.dumps(index, indent=2) + '\n')
    (OUT / 'print-manifest.json').write_text(json.dumps({
        'manufacturing_release': False, 'printed_count': 24, 'candidate_step_sha256': step_sha,
        'step_scope': 'Printed solids only; camera tape selected; no hardware references in this STEP.',
        'parent_full_assembly_step_sha256': parent['source_step_sha256'], 'files': rows}, indent=2) + '\n')
    check = {'manufacturing_release': False, 'physical_fit_pass': False,
             'source_files': inputs, 'step_sha256': step_sha,
             'step_roundtrip': {'parts': 24, 'valid_one_solid_each': True, 'bounds_and_volume_match': True},
             'camera_assembly_change': {'printed_roofs_replaced': sorted(patch['replacements']),
                                        'camera_bolts_and_nuts_omitted': len(patch['removed_parts']),
                                        'nominal_tape_patches': len(patch['added_parts'])},
             'geometry_argument': 'Only camera support material is removed. Nominal EVA patches occupy exactly that former material; camera references keep their former pose. Prior collision bounds therefore remain conservative. This is not a repeat of the parent full-assembly tests or an adhesive/structural qualification.',
             'parent_verification_sha256': sha(PARENT / 'combined-verification.json'),
             'camera_verification_sha256': sha(CAMERA / 'verification.json'),
             'unchanged_print_stls_byte_identical': 21,
             'remaining': ['actual adhesive retention and optical pose after compression',
                           'all prior physical-fit, fastener, power and running checks']}
    (OUT / 'verification.json').write_text(json.dumps(check, indent=2) + '\n')
    (OUT / 'README.md').write_text('''# 카메라 테이프 선택을 반영한 최신 로봇 출력 후보

사용자가 카메라를 테이프로 부착하기로 선택한 버전입니다. 모터·암수 기둥·C1 수정은 유지하고 상판 3개의 카메라 지지면만 명목 EVA 1 mm만큼 후퇴시켰습니다. 로봇 출력 부품은 총24개이며, 다른21개 STL은 이전 조립 후보와 바이트 단위로 같습니다.

- [24개 출력품 STEP](MASCOT_TAPE_CAMERA_PRINTED_PARTS.step.gz): 조립 좌표의 **출력 부품만** 들어 있습니다. 구매 부품까지 들어 있는 전체 조립체 STEP이 아닙니다.
- `stl/`: 최신24개 출력 STL. [최신6판3MF](../../../print/arrival-fit-tape-camera/README.md)를 사용하면 같은 버전을 함께 출력할 수 있습니다.
- [카메라 상세](../camera-tape-mount/README.md): 명목17° 시선 유지, 렌즈·FFC 공간, 테이프 접촉면과 미검증 사항.
- [기존 전체 조립체와 핵심 체결 변경](../arrival-fit-candidate/README.md): 모터·기둥·C1·Pi 배치 근거. 이 전체 STEP의 카메라 나사 참조24개는 이번 테이프 선택에서 사용하지 않습니다. 카메라 나사12개/너트12개를 추가 구매할 필요는 없습니다.
- [먼저 출력할 작은 체결 시험판](../../../print/arrival-fit-trials/README.md): 기존 모터·기둥·C1 시험은 그대로 유효합니다.

**실물 합격 전 후보입니다.** 네 개의 작은 테이프 접촉면(총 약43.2mm²/카메라)은 실제 접착강도를 검증하지 않았습니다. 렌즈·FFC를 가리지 않게 부착하고 리본 케이블의 당김을 분리해야 합니다. 압축 후 카메라 위치·각도와 진동 중 유지 여부를 확인합니다. PCB 뒤면에 부품이 있으면 그 위를 눌러 붙이지 않습니다.

상판 형상은 이전 후보의 부분집합이고, 명목 테이프는 제거한 공간 안에만 존재합니다. 따라서 기존 간섭 검사에 새로운 점유 공간을 추가하지 않습니다. 이 논리는 접착·강도·실제 광학 자세·모터 구동 합격을 뜻하지 않습니다. 24개 STEP을 다시 읽어 솔리드 유효성·좌표·체적을 확인했습니다.

재생성: `conda run -n mascot python hardware/cad/source/build_arrival_tape_prints.py`. 출력 배치는 `hardware/print/source/build_arrival_tape_layouts.py`로 이어서 만듭니다.
''')
    assert all(sha(CAD / p) == expected for p, expected in inputs.items())
    (OUT / 'manifest.json').write_text(json.dumps({'manufacturing_release': False, 'files': [
        {'file': p.relative_to(OUT).as_posix(), 'sha256': sha(p)}
        for p in sorted(OUT.rglob('*')) if p.is_file() and p.name != 'manifest.json']}, indent=2) + '\n')
    print(json.dumps({'printed_parts': 24, 'camera_roofs_updated': 3, 'step_roundtrip_pass': True,
                      'candidate_step_sha256': step_sha, 'manufacturing_release': False}), flush=True)


if __name__ == '__main__':
    main()
