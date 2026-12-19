"""Package six small arrival-fit STL trials, without slicing or printer control."""
from pathlib import Path
import hashlib
import json
import shutil
import zipfile

PRINT = Path(__file__).resolve().parents[1]
CAD = PRINT.parent / 'cad/prototypes'
OUT = PRINT / 'arrival-fit-trials'
FILES = {
    '01_motor_mount_trial.stl': CAD / 'motor-can-clamp-p1/stl/P1_MOTOR_FIT_LOCAL_MOUNT.stl',
    '02_motor_cap_trial.stl': CAD / 'motor-can-clamp-p1/stl/HEAD_motor_cap_1.stl',
    '03_column_shallow_trial.stl': CAD / 'mf-column-joint/shallow_joint_trial_CANDIDATE.stl',
    '04_column_deep_trial.stl': CAD / 'mf-column-joint/deep_joint_trial_CANDIDATE.stl',
    '05_column_servo_adjacent_trial.stl': CAD / 'mf-column-joint/servo_adjacent_deep_joint_trial_CANDIDATE.stl',
    '06_C1_mount_plate_trial.stl': CAD / 'c1-screw-mount/C1_mount_plate_PROTOTYPE_flat_bottom_down.stl',
}
GUIDE = '''# 먼저 출력할 조립 시험품 6개

`MASCOT_ARRIVAL_FIT_TRIALS_1_220mm.3mf`가 있으면 6개를 한 판으로 불러올 수 있습니다. `Trial-Print-Preview.html`에 배치를 표시했습니다. 220 mm 일반 배치이며 프린터 설정이나 G-code를 포함하지 않습니다.

단위 mm, 배율 100%. 각 STL의 출력 방향을 이미 적용했습니다. 실제 부품과 같은 재료·설정으로 시험하고, 슬라이서에서 접지와 필요한 서포트를 확인하세요. 이 파일은 G-code가 아닙니다.

1. 01+02: 모터 받침과 새 캡. 흰색 순정 브래킷은 사용하지 않습니다. 모터1개, M3×30 두 개, 슬롯에 맞는 M3 너트 두 개로 시험합니다. 너트 후보는 대변5.5/두께2.4 mm입니다. 금속 몸통이 잡히는지, 볼트가 통과하는지, 기어·축·엔코더·배선이 걸리지 않는지 확인합니다. 캡 귀 밑의 틈을 없애려고 강제로 조이지 마세요.
2. 03+04+05: FIT0064 기둥과 실제 동봉 너트의 적합 시험. 05는 H/C 상판에서 서보 옆의 좁은 입구를 재현합니다. 서보 부품을 설치하기 전에 너트를 넣습니다. 05의 너트는 평면에서 약간 돌리고 옆으로 조금 옮긴 위치에서 원형 통로로 넣은 뒤 육각 자리에 내려야 합니다. 자연스럽게 넣고 뺄 수 없는 경우 합격이 아니며 해당 입구를 다시 설계해야 합니다. 기둥을 아래에서 돌려 체결하고, 실제 나사 길이와 하부 M3×8의 바닥 닿음 여부도 확인합니다.
3. 06: C1 실제4홀 체결. 후보는 M2.5×6 나사4개입니다. 센서에 먼저 판을 체결하고 그다음 상판에 조립합니다. 설계상 센서 진입은3 mm, 제조사 최대는4 mm입니다. 주문한 M2.5×12를 그대로 대신 넣으면 안 됩니다.

모터·기둥의 실측 치수, 체결력·열·진동·구동 시험은 아직 완료되지 않았습니다. 작은 시험품은 전체 하판/상판의 뒤틀림이나 강도를 검증하지 않습니다.

결과는 다음처럼 기록하면 됩니다: 모터 안착/볼트/너트/유격/회전, 기둥03·04·05 각각 삽입/체결, C1 네 홀/볼트 길이/센서 고정. 하나라도 걸리면 억지로 조립하지 말고 어느 위치인지 알려 주세요.

상세 조립 좌표·후보 STEP·제조사 근거는 저장소 hardware/cad/prototypes/{motor-can-clamp-p1,mf-column-joint,c1-screw-mount}/README.md에 있습니다. 모든 산출물의 manufacturing_release는 false입니다.
'''


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for name, src in FILES.items():
        assert src.is_file(), str(src)
        dest = OUT / name
        shutil.copyfile(src, dest)
        assert sha(src) == sha(dest)
        rows.append({'file': name, 'source': str(src), 'sha256': sha(dest), 'already_oriented': True})
    (OUT / 'README.md').write_text(GUIDE)
    (OUT / 'manifest.json').write_text(json.dumps({'manufacturing_release': False, 'sliced': False,
        'units': 'mm', 'scale': 1, 'physical_fit_pass': False, 'files': rows}, indent=2) + '\n')
    zipped = OUT / 'MASCOT_fit_trials_6_parts.zip'
    extras = ['MASCOT_ARRIVAL_FIT_TRIALS_1_220mm.3mf', 'Trial-Print-Preview.html',
              'FIT_TRIALS-1-layout.png', 'trial-layout-checks.json', 'trial-layout-manifest.json']
    payload = [*(OUT / name for name in FILES), OUT / 'README.md', OUT / 'manifest.json',
               *(OUT / name for name in extras if (OUT / name).is_file())]
    with zipfile.ZipFile(zipped, 'w', zipfile.ZIP_DEFLATED) as z:
        for p in payload:
            z.write(p, p.name)
    with zipfile.ZipFile(zipped) as z:
        assert z.testzip() is None and set(z.namelist()) == {p.name for p in payload}
        for p in payload:
            assert hashlib.sha256(z.read(p.name)).hexdigest() == sha(p)
    print(json.dumps({'zip': str(zipped), 'stls': len(FILES), 'all_archived_bytes_verified': True}))


if __name__ == '__main__':
    main()
