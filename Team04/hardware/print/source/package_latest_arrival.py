"""Create a portable print bundle and bind it to the current verified inputs."""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT = Path(__file__).resolve().parents[3]
PRINT = ROOT / 'hardware/print'
CAD = ROOT / 'hardware/cad/prototypes'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    included = {}
    upstream = {}
    folders = [CAD / 'arrival-fit-tape-camera', PRINT / 'arrival-fit-tape-camera',
               CAD / 'lightweight-scene-props', PRINT / 'lightweight-scene-props']
    for folder in folders:
        manifest = folder / 'manifest.json'
        data = json.loads(manifest.read_text())
        upstream[str(manifest.relative_to(ROOT))] = sha(manifest)
        assert data['manufacturing_release'] is False
        for row in data['files']:
            assert sha(folder / row['file']) == row['sha256'], (folder, row['file'])
        # Include all current report supplements as well as the manifest assets.
        for path in folder.rglob('*'):
            if path.is_file():
                included[str(path.relative_to(ROOT))] = path
    for folder in [CAD / 'camera-tape-mount', PRINT / 'arrival-fit-trials']:
        for path in folder.rglob('*'):
            if path.is_file() and path.suffix not in ['.zip', '.brep']:
                included[str(path.relative_to(ROOT))] = path
    for filename in ['hardware/parts/arrival-measurements.json', 'hardware/parts/Supplier-Fit-Review-KO.md',
                     'hardware/parts/Arrival-Fit-Review-KO.md']:
        included[filename] = ROOT / filename
    robot = json.loads((CAD / 'arrival-fit-tape-camera/print-manifest.json').read_text())
    scenes = json.loads((CAD / 'lightweight-scene-props/manifest.json').read_text())
    scene_check = CAD / 'lightweight-scene-props/contract-verification.json'
    assert scene_check.exists(), 'Scene contract check must complete before packaging'
    assert json.loads(scene_check.read_text())['pass_nominal_prop_and_aligned_static_contract']
    assert (CAD / 'lightweight-scene-props/independent-joint-review.json').exists()
    instructions = '''MASCOT 최신 출력 후보 — 2026-11-06

이 ZIP은 아직 실물 조립/주행 합격 전의 출력 후보입니다.
프린터에 출력 명령을 전송한 파일이나 G-code가 아닙니다.

1. 먼저 출력할 작은 체결 시험품
hardware/print/arrival-fit-trials/Trial-Print-Preview.html
모터 받침+캡, 기둥3종, C1판을 한 판에서 시험합니다.
공급사도면으로 확인되지 않은 실물 공차와 고정력을 이 단계에서 확인합니다.

2. 최신 로봇 전체 출력품: 24개 / 6판
hardware/print/arrival-fit-tape-camera/Print-Preview.html
카메라는 명목1mm EVA 테이프 방식이며 카메라 나사/너트는 쓰지 않습니다.
기존 모터캡, 암수기둥, C1 수정은 유지했습니다.
개별STL: hardware/cad/prototypes/arrival-fit-tape-camera/stl/
같은 폴더 STEP.gz에는 조립좌표의 출력품24개만 들어 있습니다.
이 ZIP에는 모든 구매부품을 포함한 최신 전체 로봇 STEP은 없습니다.

3. 경량 화물·랜드마크: 8개 부품 / 색상별4판
hardware/print/lightweight-scene-props/Print-Preview.html
1단 빨강50×50×110, 2단 노랑50×50×215, 3단 파랑50×50×320mm.
초록 랜드마크50×50×150mm. 각 물체는 동일색 컵2개를 조립합니다.
개별컵STL만 출력하고, 조립STEP을 통째로 출력하지 마세요.
벽1.2mm, 최대출력높이170mm. 내부접합은 명목1mm EVA테이프입니다.
먼저1단을 테이프 없이 가조립한 다음 CAD폴더README의 순서로 접합합니다.

3MF는 모두배율100%,220×220mm기준의 미슬라이싱 배치입니다.
슬라이서에서 실제프린터/재료프로파일과 벽·서포트·브림을 확인합니다.
3MF화면색은 필라멘트색상지정이 아닙니다.

C1센서용 후보나사는 M2.5×6,4개/대이며 주문한M2.5×12를 대신 넣지 않습니다.
UBEC, 구조용나사/너트/와셔/슬리브 등의 부족과 실제배선·구동 검증은 남아 있습니다.
파일 내 합격기록은명시된CAD/메시/간섭범위만뜻하며 실제조립/구동합격이아닙니다.
전체추적보고서와 생성소스는원래저장소를기준으로합니다.
ZIP안의 일부상대링크는이전설계맥락을가리키므로원래저장소에서열어야합니다.
'''
    dest = PRINT / 'MASCOT_arrival_fit_latest.zip'
    hashes = {name: sha(path) for name, path in included.items()}
    index = {'manufacturing_release': False, 'physical_assembly_or_operation_qualified': False,
             'robot_printed_parts': 24, 'robot_plates': 6, 'scene_printed_parts': 8, 'scene_plates': 4,
             'small_trial_parts': 6, 'small_trial_plates': 1,
             'robot_printed_parts_step_sha256': robot['candidate_step_sha256'],
             'camera_attachment': 'tape, nominal EVA1mm; retention unqualified',
             'scene_dimensions_mm': {p['name']: p['outer_dimensions_mm'] for p in scenes['props']},
             'generator_sha256': sha(Path(__file__)), 'input_manifests': upstream,
             'files': hashes}
    with zipfile.ZipFile(dest, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        archive.writestr('START-HERE-KO.txt', instructions)
        archive.writestr('bundle-index.json', json.dumps(index, ensure_ascii=False, indent=2)+'\n')
        for name, path in included.items():
            archive.write(path, name)
    with zipfile.ZipFile(dest) as archive:
        assert archive.testzip() is None
        assert all(hashlib.sha256(archive.read(name)).hexdigest() == digest for name, digest in hashes.items())
    assert all(sha(ROOT / name) == digest for name, digest in hashes.items())
    index.update(zip_file=str(dest.relative_to(ROOT)), zip_sha256=sha(dest), zip_readback_pass=True)
    (ROOT / 'hardware/latest-arrival-fit-package.json').write_text(json.dumps(index, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({'zip': str(dest), 'files': len(included), 'robot_parts': 24,
                      'scene_parts': 8, 'trial_parts': 6, 'zip_readback_pass': True}))


if __name__ == '__main__':
    main()
