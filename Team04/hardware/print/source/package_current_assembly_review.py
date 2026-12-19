"""Archive frozen R2 CAD and identify the current physical-fit handoff."""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT=Path(__file__).resolve().parents[3]
CAD=ROOT/'hardware/cad/prototypes/easy-assembly-r2'
TRIAL=ROOT/'hardware/print/easy-assembly-trials'
PRINT=ROOT/'hardware/print'


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    manifest=json.loads((CAD/'manifest.json').read_text())
    index=json.loads((CAD/'model-index.json').read_text())
    assert manifest['manufacturing_release'] is False and len(index['parts'])==22
    files={r['file']:CAD/r['file'] for r in manifest['files']}
    assert all(sha(files[r['file']])==r['sha256'] for r in manifest['files'])
    files['manifest.json']=CAD/'manifest.json'
    intro='''MASCOT R2 — 22개 출력품 CAD 검토 후보

stl/: 본품22개. 원래 출력 방향을 적용한 개별 파일입니다.
MASCOT_EASY_ASSEMBLY_R2_22_PRINTS.step(.gz): 조립 좌표의 출력품 STEP.
STEP에는 구매 부품 전체를 넣지 않았습니다. 구매품을 함께 출력하지 않습니다.

먼저 별도 MASCOT_EASY_ASSEMBLY_TRIALS_7.zip의 모터·기둥 시험품으로 맞춤을 확인합니다.
R2는 보유 M3x10 소켓머리2개를 쓰도록 H/C 후크축 좌면을 수정했습니다.
새 후크축 좌면은 기본7개 시험에 포함되지 않으며 별도시험/금속부품이 필요합니다.
게이트 일체형은 서포트·적층방향 검토가 필요합니다.
M3x20 추가3개와 미확인 서보/회전부 체결품 문제는 남아 있습니다.
동봉 서보 장착부품을 사용하는 기준이며, 실물 치수와 하중 합격을 의미하지 않습니다.

최종 로봇 출력 승인본이 아닙니다. 제조/실물조립/구동 합격은 false입니다.
README.md와 verification.json의 범위·한계를 함께 읽으세요.
이 ZIP은 현재R2 폴더의 파일을 그대로 담았습니다.
README와 보고서가 가리키는 이전 후보·공급사 자료·생성기 등의 외부 상대 경로는 원래 저장소에서 확인합니다.
'''
    archive=PRINT/'MASCOT_EASY_ASSEMBLY_R2_REVIEW.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('START-HERE-KO.txt',intro)
        for n,p in files.items():z.write(p,n)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None and set(z.namelist())==set(files)|{'START-HERE-KO.txt'}
        assert all(hashlib.sha256(z.read(n)).hexdigest()==sha(p) for n,p in files.items())
    trialmanifest=json.loads((TRIAL/'manifest.json').read_text())
    assert all(sha(TRIAL/r['file'])==r['sha256'] for r in trialmanifest['files'])
    compatibility=json.loads((TRIAL/'r2-compatibility.json').read_text())
    assert compatibility['seven_existing_trial_files_compatible_with_R2_patch'] is True
    paths={'robot_CAD_manifest':CAD/'manifest.json','robot_print_manifest':CAD/'print-manifest.json',
           'robot_review_archive':archive,'motor_column_trial_archive':TRIAL/'MASCOT_EASY_ASSEMBLY_TRIALS_7.zip',
           'motor_column_trial_manifest':TRIAL/'manifest.json','R2_trial_compatibility':TRIAL/'r2-compatibility.json',
           'assembly_next_actions':ROOT/'hardware/parts/assembly-next-actions.json'}
    state={'date':'2026-11-06','phase':'awaiting_physical_fit_results','robot_revision':'EASY-ASSEMBLY-R2',
           'robot_printed_parts':22,'initial_trial_parts':7,'candidate_step_sha256':index['source_step_sha256'],
           'sliced':False,'printer_job_sent':False,'manufacturing_release':False,'physical_fit_pass':False,'final_qualified':False,
           'files':{k:{'path':str(p.relative_to(ROOT)),'sha256':sha(p)} for k,p in paths.items()},
           'confirmed_by_user':['A076-B servos4','Supplied servo mounting accessories available; use those accessories','FIT0064 male/female columns','At least30 ordinary M3 nuts'],
           'not_confirmed':['A/B per-position alignment and actual dimensions','All structural fastener head and thread fit','Physical printed fit and clamp preload','Strength, power system and robot operation'],
           'superseded_for_current_robot':['hardware/print/MASCOT_arrival_fit_latest.zip','hardware/print/arrival-fit-trials/'],
           'generator_sha256':sha(Path(__file__))}
    (ROOT/'hardware/current-assembly-review.json').write_text(json.dumps(state,indent=2)+'\n')
    print(json.dumps({'archive':str(archive),'bytes':archive.stat().st_size,'files':len(files)+1,'sha256':sha(archive),'current_index':'hardware/current-assembly-review.json'}))


if __name__=='__main__':main()
