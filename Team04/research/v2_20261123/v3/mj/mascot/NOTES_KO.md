# v3 MASCOT MuJoCo 준비 (11-29 새벽, 도움 에이전트)

목적: s-bot 빠른 시뮬레이터 시험이 끝나면 (`v3/logs/pipeline.done`) 바로 MASCOT MuJoCo 시행을 시작할 수 있게 한다.
V3_DESIGN_KO.md 5절 (통신 무제한, 팔 = 학습된 정책 r0, 조건별 선택 규칙, C만 분리 H1split, 분리 없음 H1none), V2_LOG 40절.
동결 파일 (`research/fastsim_v2/*.py`, `diag/*.py`, `sbot_v2/*.py`, `compose.py`)은 건드리지 않음. 커밋 없음.
고친 파일의 고치기 전 사본: `snapshots/pre_v3mj/`.

## 1. 만든 파일 (이 폴더)

| 파일 | 하는 일 |
|---|---|
| `export_v3.py` | v3 학습 정책 내보내기 (`export R`: `test_v3.v3_spec`의 경로를 그대로 읽어 `np_v2.export`, npz meta에 운반 경계 `carry_bound`), 관문 (c)용 빠른 시뮬레이터 임무 (`fastsim`: `np_v2._fastsim_job`을 한 프로세스에서 차례로), 검사 (`check`: `np_v2.check` + 경계가 `support.bound`와 같은지) |
| `npz/learned_v3_r{0,1,2}.npz` | 내보낸 numpy 플러그인 (2절) |
| `gate_c_v3.sh` | 관문 (c) (`small` 지금, `full` 나중; 3절) |
| `test_rules_v3.py` | v3 선택 규칙의 로봇 답 = 빠른 시뮬레이터 답 (무제한, 1-3세트; 4절) |
| `gen_worlds3.py` | 3세트 MuJoCo 세계 (v2mj와 같은 생성기, 730000-730006; 5절) |
| `spawn_check.py` | MuJoCo 세계 만들기와 로봇 놓기 (9대) 검사 |
| `make_tags_v3.py` | 세트 3의 도킹 태그 그림 (HEAD3 12, CHEST3 22) |
| `run_trial.sh` | MuJoCo 시행 하나 (7절) |
| `fast_pred_v3.py`, `fast_pred.sh` | 같은 세계에서 빠른 시뮬레이터의 값 (예측, 영상 세계 고르기; 8절) |
| `prep_chain.sh` | 준비 검사들을 py1.sh로 하나씩 |
| `logs/`, `gate_c/`, `fast_pred/` | 로그와 결과. `runs/`는 MuJoCo 시행 (git 무시) |

## 2. 내보내기와 운반 경계 (과제 1, 2)

- 명령 (research/fastsim_v2에서, venv-learn): `python -B ../v2_20261123/v3/mj/mascot/export_v3.py export 0 1 2` (`logs/export.log`).
- 경로는 `test_v3.v3_spec('mascot', 'L<r>')`를 불러 씀 (따로 적지 않음): `runs/v3_comp_s<r>/head_60.pt`, `runs/v3_explore_r<r>_f{0,1,2}/explore.pt`, `runs/v3_alloc_r<r>_f{0,1,2}/alloc.pt`.
- 결과: 세 복제 모두 구성 앙상블 5, 맞춤 3, 입력 폭 (구성 18, 탐색 61, 배정 72), 학습 설정 b0 / ring 1 / commit 0, 코드 3877d594934c.
- 운반 경계 (`support.bound(support.records_of(alloc))`, 그 복제의 `results/v3/train/a_r<r>.npz`): r0 2.3500 (282 s), r1 1.5833 (190 s), r2 3.2750 (393 s). npz meta에 경계, 기록 파일, 그 sha256을 넣음.
- 다리 (`research/fastsim_v2/p9/bridge_v2.py`, `# v3 MJ` 표시):
  - `plugins(npz)`: meta에 `carry_bound`가 있으면 할당기를 `support.CarrySupport(할당기, 경계)`로 감쌈. `test_v3.guarded_base`와 같은 클래스, 같은 경계다. v2 npz에는 이 키가 없어 v2는 그대로.
  - 미러의 `env.t - u.t_load` = 로봇의 "실은 시간" (`Mission.t_load`, 지금 실린 첫 상자를 실은 때부터)이라 빠른 시뮬레이터와 같은 양을 봄.
  - 운반 결정 기록 (`carry`)에 `beyond` (제한이 규칙의 답을 준 결정)를 남김. 임무 노드의 `staged` 사건에 `carry_beyond` (합계; test_v3의 `carry_beyond`와 같은 셈).
  - 제한이 답하면 머리는 불리지 않으므로 그 결정은 관문 (c)에서 "선택지 하나"로 셈 (빠른 시뮬레이터에서도 머리가 불리지 않음).
  - `np_v2._fastsim_job` (관문 (c)의 빠른 시뮬레이터 임무)도 `plugins`를 쓰므로 같은 제한이 걸림.
- `support.py`는 import 할 때 `sys.path`에 '.'를 넣는다 (`test_v3`와 같음). 임무 노드의 cwd는 시행 출력 폴더라 해가 없음.

## 3. 관문 (c) (과제 3)

방법은 `p9/gate_c.sh`와 같다: 다리가 2D에서 기록한 결정 + 빠른 시뮬레이터 개발 임무에서 numpy 플러그인으로 기록한 결정을 torch head에 다시 통과. 선택이 같고 |dq|가 `staged_mj.TOL` 안. 결정 종류 넷 (구성, 탐색, 계획, D1)이 모두 있어야 하고, 선택지 2개 이상 결정이 NEED개 이상.
v2는 구성 |dq| 허용치 1e-5를 float32 반올림으로만 넘었다 (V2_LOG 23.1). 같은 일이 나오면 같은 판단 (`p9/gate_c_fp.py` 방식)으로 본다.

- 작은 판 (지금): `gate_c_v3.sh small 0 "0" "<4 임무>" 50` → (결과는 아래 9절)
- 전체 판 (pipeline.done 뒤, 프로세스 하나씩이라 약 N분): `bash research/v2_20261123/v3/mj/mascot/gate_c_v3.sh full "0 1 2" R FULL`
  (복제마다 2D 1세트 개발 세계 R, R+3 + `gate_c.sh`의 빠른 시뮬레이터 임무 14개). 결과 `gate_c/full/check_r*.log`.

## 4. v3 조건별 선택 규칙, 통신 무제한 (과제 4)

- `mission_node.v2_selected` (`# v3 MJ`): `MASCOT_SELECTED=v3`이면 `research/fastsim_v2/results/v3/{named,apart_selected}.json`을 읽고, 모든 세트 수에서 그 통신 범위의 열쇠를 씀 (v3는 1세트에도 1, 2, 3 m가 있음). 없으면 v2 그대로 (`results/v2`, 1세트는 언제나 '1,inf').
- 무제한에서의 v3 값은 v2와 같다: 1세트 H1apart (θ 0.5), 2·3세트 FIXsplit. `k2_selected.json`은 MuJoCo 팔 (L0, named, H1split, H1none)에 쓰이지 않아 읽지 않음.
- 검사: `test_rules_v3.py` (p9/test_rules_v2.py의 상황 격자를 7 규칙 × (1, 2, 3세트, 무제한)에; 빠른 쪽 θ와 named는 results/v3에서 fast_pred와 같은 방식으로 읽음). 결과 9절.

## 5. 3세트 (과제 5)

로봇 스택에서 바꾼 것 (`# v3 MJ`, 1·2세트 동작 그대로):
- `mascot_base/robot.py`: `ROBOTS` 끝에 head3, chest3, abdomen3 (sim_bridge는 로봇의 잡음 씨앗을 `ROBOTS`의 순번으로 정하므로 끝에 붙여 기존 순번 유지), `TAG_IDS`에 head3 12, chest3 22.
- `simulation/source/mascot_sim.py`: `ROBOT_ORDER`에 세트 3, `TAGS`에 HEAD3 12, CHEST3 22. 태그 그림 `model/assets/tag36h11_{12,22}.png` (`make_tags_v3.py`: OpenCV의 AprilTag 36h11 그림이 있는 넷 (10, 11, 20, 21)과 픽셀까지 같음을 먼저 확인하고 만듦).
- `mascot_mission/trials.py`: `sets_of(robots)` (세트 '', '2', '3', 이름공간 '', /m2, /m3; 지도 틀 map, map2, map3)를 `plan_sets`가 씀. 단위 검사 `test_teamlink.py::test_a_third_set_is_named_as_the_second_was`.
- 연구 쪽: `p9/worlds_v2.py`의 `NAMES`에 M3 (sim2sim.NAMES는 동결이라 사본에 더함), `bridge_v2.py`는 그 `NAMES`를 씀 (다른 세트의 들은 유닛 이름, 거울의 사전 16은 `OwnMirror.sets` = 레이아웃 열차 수 3으로 이미 맞음; `COUNT_PRIOR[3]` = 16을 매번 단언).
- 바꾸지 않아도 되는 것 (읽어서 확인): `TeamLink`은 이름공간을 열쇠로 하는 사전이라 세트 수와 무관, 판정기 (`plan_sets.done`)는 모든 로봇 쌍, `_agents`는 세계의 모든 로봇, `load_server`의 뒤 라이다 이름은 접미사로, `build_world`는 붙임을 물리 (hook)로 하고 weld를 쓰지 않음.
- 세계: `gen_worlds3.py` (worlds_v2.gen을 한 프로세스에서; 730000-730006; 앞 6개 `p9/worlds/v2mj_3set.json`, 7번째 `v2smoke_3set.json`), conda 환경 재생성 검사, `spawn_check.py` (smoke 세계만). 결과 9절.

## 6. 프로세스 수 (과제 6)

- 노드는 `Ctx.launch` (`mascot_sim/trials.py`)와 시행의 `sim_bridge` 시작 (`_run_one`)에서 `ros2 run`으로 뜬다. `ros2 run`은 실행 파일을 찾아 `subprocess.Popen([path] + argv)`하고 기다리는 python이다 (ros2run.api.run_executable). 그래서 노드 하나에 python 둘.
- `MASCOT_DIRECT_RUN=1` (`mascot_sim/trials.py::_run_cmd`, `# v3 MJ`): `ros2run.api.get_executable_path`로 같은 경로를 찾아 같은 인자, 같은 환경으로 바로 띄움. 기본 (없음)은 그대로. 신호: 시행은 프로세스 그룹에 SIGINT를 보내므로 (start_new_session) 받는 쪽이 같다.
- `run_trial.sh`는 이 선택을 기본으로 켜고 (`DIRECT=0`이면 끔), 실행기 `trials`도 `ros2 run` 없이 설치된 실행 파일을 바로 부른다.
- 셈 (코드에서): 노드 = 로봇마다 train_agent 1 + 세트마다 objects 3, load 1, unload 1, dock 2 → 1세트 10, 2세트 20, 3세트 30. 여기에 sim_bridge 1, 임무 노드 세트마다 1 (`python -m`), 실행기 1 (+ `ros2 run`이면 1), 작업자 1, multiprocessing 자원 추적기 1.
  - `ros2 run` (지금): 1세트 2·10 + 2 + 1 + 2 + 2 = 27, 2세트 48, 3세트 69 (세트마다 21, 공통 6).
  - `MASCOT_DIRECT_RUN`: 1세트 10 + 1 + 1 + 1 + 2 = 15, 2세트 26, 3세트 37 (세트마다 11, 공통 4).
  - 실측은 9절 (시행의 cgroup에서 python 해석기 수를 1분마다 `monitor.txt`에 적음).
- 참고: `py1.sh`의 `pgrep -c python`은 프로세스 이름 (comm)을 보므로, 셰뱅 스크립트로 뜬 노드 (이름이 sim_bridge, objects ...)는 세지 않는다. `monitor.txt`는 명령줄의 해석기로 센다.

## 7. MuJoCo 시행 하나: `run_trial.sh SETS SEED ARM [OUT]`

- 세계: `research/fastsim_v2/p9/worlds/v2mj_<n>set.json` (분석, 7n0000-7n0005: `MJ_ANALYSIS=1`이 없으면 거부) 또는 `v2smoke_<n>set.json` (7n0006부터).
- 팔: L0-L2 (`trials:staged_sets_v2`, `npz/learned_v3_r<r>.npz`), named, H1split, H1none, H1apart, FIXsplit, P0, S1 (`trials:plan_sets_v2` + `MASCOT_RULE`, `MASCOT_SELECTED=v3`).
- 통신 무제한 (`MASCOT_RADIO=-1`), 제한 시간 v2와 같음 (`trials.V2_LIMIT` 4200 s, 실행기 4800 s).
- 상태 기록 `MASCOT_STATE_LOG=OUT/state` (영상: `v3/mj/mj_video.py`), 시행 폴더 보존 (`MASCOT_KEEP_TRIALS=1`, 끝나면 `OUT/trial`로 옮김; 임무 사건 기록은 임무 노드의 로그 `trial/node*.log`), 학습 팔의 결정 `OUT/decisions/<trial>/staged_<head>.npz`.
- 범위 `systemd-run --user --scope -p MemoryMax=16G --unit=mascot-mj-<n>s-<seed>-<arm>`, ROS는 `set +u` 안에서.
- `TMPDIR=OUT/tmp` (리드 07:3x: 남긴 시행 폴더를 처음부터 저장소 안에; 시행 중 `OUT/tmp/mascot_trials_*/trial<seed>_*/`, 끝나면 `OUT/trial/`로 옮김, 멈춘 탐침은 `OUT/tmp`에 남음). ROS 도메인 잠금은 TMPDIR와 따로 `MASCOT_DOMAIN_LOCKS=~/mascot_work/sim2sim/tmp/mascot_domains` (모든 실행기 공용; `mascot_sim.trials._take_domain`이 이 변수를 먼저 봄; p9b/mj_arms.sh, mj_eval.sh와 같은 폴더). 처음 지시의 `TMPDIR=~/mascot_work/sim2sim/tmp`는 잠금 폴더 때문이었으므로 이렇게 바꿔도 잠금은 같다.
- 영상 도구에 맞는 이름: 3세트 몸 HEAD3, CHEST3, ABDOMEN3 (로봇 head3, chest3, abdomen3); 임무 노드 로그 줄 머리 `[mission]`, `[m2.mission]`, `[m3.mission]` (이름공간 /m2, /m3의 노드 'mission'), 각 노드 로그는 `trial/node<N>.log`.
- 카메라: 기본 CPU (`MUJOCO_GL=osmesa`, `CUDA_VISIBLE_DEVICES=""`). `GPU=1`: `runs/mj_eval*`와 같은 GPU 경로 (`PYTHONPATH=~/mascot_work/speedfix/pylib` (Warp 1.18), `MUJOCO_GL=egl`, `PYOPENGL_PLATFORM=egl`). sim_bridge의 `camera.gpu` 매개변수는 기본 참이라, Warp와 CUDA가 있으면 GPU 카메라 모델을 쓰고 없으면 경고 ("camera model on the CPU") 뒤 CPU. 시작 전 검사: GPU 사용 2000 MiB 미만이고 계산 프로세스 없음 (`FORCE=1`이면 건너뜀).
- `OUT/monitor.txt`: 1분마다 벽시계, 시뮬레이션 시간 (상태 기록의 마지막 줄), 배율 (최근 1분, 전체), 범위 안 python 수와 전체 프로세스 수, 메모리.

### GPU 경로 (리드 질문 11-29 05:4x)
- 고르는 것: 환경 변수 `PYTHONPATH=/home/leesg17/mascot_work/speedfix/pylib` (Warp), `MUJOCO_GL=egl`, `PYOPENGL_PLATFORM=egl`; `CUDA_VISIBLE_DEVICES`를 비우지 않음. sim_bridge 매개변수 `camera.gpu` (기본 true; false면 렌더링은 EGL, 카메라 모델은 CPU). `scripts/mj_eval.sh`, `p9b/mj_arms.sh` (GPU=1)와 같은 설정.
- GPU 메모리: 2세트 시행 하나가 1.0-1.1 GB (11-14 연기 시험, `fastsim_20261021/prereg_mj_eval_draft.md` 10절: 시작 전 1.1 GB, 넷이면 5.3 GB). 렌더러 하나와 Warp 버퍼 한 벌 (카메라 크기)이 시행마다 하나라 세트 수와 거의 무관할 것으로 봄 (3세트는 재지 않음).
- 같은 영상인가:
  - 카메라 모델 (렌즈, 흐림, 노출, 잡음)은 단위 검사 `mascot_sim/test/test_camera_gpu.py`가 있음: 잡음 없이 픽셀이 최대 1단계 차이 (4e-6의 픽셀, 렌즈 포함 1.7e-4), 잡음의 표준편차 비 0.9994 (memory: speed-fix 10-08).
  - 렌더링 자체 (EGL의 NVIDIA GL 대 osmesa의 Mesa 소프트웨어)를 비교한 검사나 기록은 찾지 못함.
  - 같은 씨앗이어도 시행은 비트 단위로 같지 않다: CPU 경로는 잡음 배열을 다리의 난수 생성기 (`self.rng`)에서 뽑고, GPU 경로는 프레임마다 씨앗 하나만 뽑는다. 같은 생성기가 라이다 잡음, 바퀴 잔물결, IMU 잡음에도 쓰이므로 첫 카메라 프레임부터 난수 열이 갈린다. 분포는 같다.
  - 그래서 측정 시행은 모두 한 경로 (GPU)로 하는 리드의 계획이 맞다. CPU 연기 시험의 시간은 GPU 측정과 직접 비교하지 않는다.

## 8. 빠른 시뮬레이터 예측: `fast_pred.sh [mj|smoke] [PROCS]`

- `fast_pred_v3.py`: `test_v3.v3()` (v3 모형, results/v3 선택, CarrySupport, carry_beyond)를 그대로 쓰고 세계 파일만 MuJoCo 세계로 바꿈 (p9/fs_on_mj.py의 방식). 통신 무제한, env seed 0. 팔 L0, named (`results/v3/named.json`의 '<n>,inf', θ는 apart_selected), H1split, H1none.
- 출력 `fast_pred/<split>.jsonl`, 표와 영상 세계 `fast_pred/<split>_report.txt`. 영상 세계 = L0 시간이 6개 중 낮은 쪽 중앙값 (정렬 3번째)인 세계 (V2_LOG 40).
- 분석 세계 (`mj`)는 pipeline.done 전에는 거부 (FORCE=1 제외). smoke 세계로 스크립트를 먼저 시험함 (9절).
- pipeline.done 뒤 명령: `bash research/v2_20261123/v3/mj/mascot/fast_pred.sh mj 3` (python 4).

## 9. 결과

모든 python은 `v3/mj/py1.sh`로 하나씩 (`prep_chain.sh`, 로그 `logs/<단계>.log`, 시각 `logs/prep_chain.out`).

- 동결 파일 확인: `sha256sum research/fastsim_v2/*.py research/fastsim_v2/diag/*.py research/sbot_v2/*.py | sha256sum` = 444eb10dc285… (작업 전과 같음). `compose.py`는 건드리지 않음.
- 내보내기 (05:55): 2절.
- v3 규칙 같음 (`logs/rules_v3.log`, 05:58, 66 s): 16 632 상황에서 로봇 답 = 빠른 시뮬레이터 답 (0 다름), H1apart의 문턱 사건과 FIXsplit의 고정도 같음. 무제한의 named: 1세트 H1apart, 2·3세트 FIXsplit; θ 0.5 / 0.75 / 0.75. MASCOT_SELECTED 없이는 v2 파일과 v2의 1세트 열쇠 그대로 (단언).
- 단위 검사 (`logs/unit_tests.log`, 06:02, 235 s; p9b/b2/unit_tests.sh와 같은 명령): **81 통과** (B2의 80 + 새 검사 1).
- 3세트 세계 (`logs/gen3.log`, 296 s): 7/7 수락 (다시 뽑음 4). 730000 상자 13 (3단 0), 층 0, 경기장 12.88 × 11.53; 730001 17 (3), 층 1; 730002 12 (4), 층 2; 730003 20 (8), 층 3; 730004 12 (7), 층 4; 730005 19 (10), 층 5; 연기 730006 13 (1), 층 0, 12.98 × 11.89. sha256 앞 16자리: v2mj_3set c176722f71043c08, v2smoke_3set 7cda806a0157afb0. (1·2세트 파일은 그대로: 084b7f04…, 8711b561…, 303a68d0…, c07a7a26…, PREREG_MJ_V2와 같음.)
- conda 재생성 검사 (`logs/verify_conda.log`, 471 s): 여섯 파일 31 세계 모두 PASS (3세트는 로봇 9대 이름 그대로). 1·2세트 분석 세계 12개의 world sha가 P9B의 `p9b/verify_{1,2}set_conda.log`와 같음 → worlds_v2의 NAMES 변경이 기존 세계를 바꾸지 않음.
- 관문 (c) 작은 판 (`gate_c/small/check_r0.log`, 473 s): **PASS**. 결정 316 (선택지 2개 이상; 2D 1세트 개발 세계 0 + 빠른 시뮬레이터 1set:0:inf, 2set:7:inf, 3set:4:inf, 2set:6:2), 네 종류 모두. 구성 150/150 (최대 |dq| 9.5e-6, 허용 1e-5 안), 탐색 115/115 (1.5e-5), 계획 48/48 (4.8e-7), D1 3/3 (1.2e-7). 운반 경계 = support.bound (2.35). 임무 5개 모두 성공 (2D 608.3 s; 빠른 시뮬레이터 916, 1138, 1252, 2038 s). 이 표본에서는 제한 (beyond)이 작동하지 않음.
- 관문 (c) 전체 판, 복제 0 (`gate_c/full/check_r0.log`, 07:19-07:26; 2D 1세트 개발 세계 0, 3 + 빠른 시뮬레이터 14 임무, 16 임무 모두 성공): 결정 1380, 네 종류 모두. 탐색 481/481, 계획 218/218, D1 17/17 같음. **구성 660/664: 정한 허용치 (1e-5)로는 FAIL**. 넘은 4개 (|dq| 1.14e-5 - 1.53e-5) 모두 torch, numpy, 실제 답이 같음.
  - 원인 확인 (`gate_c_fp_v3.py`, p9/gate_c_fp.py와 같은 방법; `gate_c/full/fp_r0.log`): 같은 기록을 torch와 numpy 모두 float64로 하면 최대 차 3.6e-14 → 플러그인은 torch head와 같은 계산. 남는 차는 float32 합 순서의 반올림 (v2와 같은 원인, V2_LOG 23.1). 구성 결정 664개의 가장 작은 선택 여유 2.38e-3 (1e-3 미만 0개) = float32 차 최대의 150배 이상 → 이 기록들에서 답이 바뀔 수 없다.
- 관문 (c) 전체 판, 복제 1, 2 (`gate_c/full/check_r{1,2}.log`, 07:29-07:49; 각 16 임무 모두 성공): 결정 1392 / 1600, 네 종류 모두. 탐색 534/534, 704/704; 계획 208/208, 191/191; D1 4/4, 5/5 같음. 구성 640/646, 687/700 (넘은 것 최대 1.5e-5, 모두 같은 답) → 같은 FAIL과 같은 원인: float64 최대 차 2.1e-14, 2.8e-14, 가장 작은 선택 여유 9.57e-3, 6.87e-3 (`gate_c/full/fp_r12.log`). 세 복제 모두 "선택지 하나로 세지 않은 결정 0" → 이 48 임무에서는 운반 제한 (beyond)이 한 번도 작동하지 않음.
  - 판단은 v2 MuJoCo 사전 등록의 시작 조건 그대로 적는다: "같은 답 100 %, float64 일치 1e-9 이하, float32 차이가 가장 작은 선택 여유보다 작음" → 충족. 허용치를 바꿔 다시 돌리지 않음.
- MuJoCo 세계와 로봇 놓기 (`logs/spawn3.log`, smoke 세계만, CPU): **PASS**. 730006: 로봇 9대 (`ROBOTS` 순서), 이름공간 '', /m2, /m3, 태그 재질 10, 11, 12, 20, 21, 22, 상자 13, 몸 53, 서 있는 2 s 동안 움직임 0.4 mm, 도킹 간격 최대 0.24 mm (세 열차 모두 붙은 채). 720006/720007 (6대), 710006/710007 (3대)도 같은 검사 통과. 분석 세계는 MuJoCo 모형을 만들지 않음.
- fast_pred 스크립트 검사:
  - smoke 세계 (`fast_pred/smoke_report.txt`, 20 임무 49 s, 모두 성공, L0의 carry_beyond 0). 1세트 710006: H1none 1165, H1split 1244, L0 1165, named (H1apart) 1126 s; 710007: 1516, 1474, 1569, 1679 s. 2세트 720006: 1450, 1326, 1182, named (FIXsplit) 1105 s; 720007: 1730, 1622, 1677, 1397 s. 3세트 730006: 1591, 1506, 1189, 1269 s. (연기 시험 세계의 값이고 분석 예측이 아님.)
  - 자기 검사 (`fast_pred_selfcheck.py`, `logs/fast_pred_selfcheck.log`): 같은 실행기를 v2 개발 세계 (dev, li 0-1, s 0, 무제한, H1none, H1split, H1apart, FIXsplit, 1-3세트)에 돌리면 `results/v3/dev_map_mascot.jsonl`의 행과 성공·시간이 **24/24 같음** → 메모리 안의 v3 설정이 시험의 것과 같다.

### 9.1 pipeline.done 뒤 (09:56:44 s-bot 시험 끝; `after_pipeline.sh`가 09:57:05에 시작)

- 빠른 시뮬레이터 예측, 분석 세계 (`fast_pred/mj.jsonl`, `fast_pred/mj_report.txt`; 72 임무, 한 프로세스, 09:57-09:58): 모두 성공, L0의 carry_beyond 모두 0.
  - 영상 세계 (L0의 낮은 쪽 중앙값): 1세트 710001 (L0 1438 s), 2세트 720001 (1305 s), 3세트 730003 (1430 s).
  - 표는 `fast_pred/mj_report.txt` (MuJoCo 사전 등록의 예측 칸).
- MuJoCo 탐침 (GPU 경로, 하나씩, 720 s씩; `runs/probe_<n>set_<seed>_L0/monitor.txt`). 카메라는 GPU 경로였다: sim_bridge가 nvidia-smi의 계산 프로세스 (Warp)이고, sim_bridge 로그에 "camera model on the CPU" 경고 없음.

| 세트 | 세계 | 시뮬레이션 s / 벽 s (720 s 전체; 마지막 몇 분) | python / 범위의 프로세스 | 메모리 | GPU (sim_bridge) |
|---|---|---|---|---|---|
| 1 | 710006 | 0.53 (처음 2분 0.8, 뒤 0.37-0.40) | 15 / 19 | 2.2 GB | 710-740 MiB |
| 2 | 720006 | 0.37 (0.33-0.39) | 26 / 30 | 4.1-4.3 GB | 742 MiB |
| 3 | 730006 | 0.15 (0.14-0.16) | 37 / 41 | 4.8-5.1 GB | 774 MiB |

  - python 수는 6절의 셈 (`MASCOT_DIRECT_RUN`: 15, 26, 37)과 같다. `ros2 run`이었다면 27, 48, 69.
  - 3세트에서 sim_bridge가 CPU 한 코어를 다 씀 (101 %); 임무 노드 셋은 각 14-22 %. 속도는 다리의 한 스레드 (물리, 라이다 9대, 카메라 9대의 렌더링)가 정한다 (10-08 측정과 같은 구조). 같은 시각에 s-bot MuJoCo 두 줄 (리드의 대기열, python 2)이 돌았고 부하 평균 5-13.
- 연기 시행 (`runs/<n>set_<seed>_L0/`; 사전 등록 8절의 통과 규칙: 결과 파일, `error` 없음, 위험 0; 임무 성공은 요구하지 않음):

| 세트 | 세계 | 범위 | 판정 | 임무 | 시간 s (빠른 시뮬레이터 L0) | 벽 s (배율) | 학습된 결정 (option 0 아님) | beyond |
|---|---|---|---|---|---|---|---|---|
| 1 | 710006 | mascot-mj-1s-710006-L0 (10:36-11:20) | 통과 | 성공 5/5, 닿음·세트 사이 0, 탑 여유 0.224 m | 1311.9 (1165) | 2654 (0.49) | 18: 구성 12, 탐색 1, 계획 5 (0); 지연 p95 103 ms | 0 |
| 2 | 720006 | mascot-mj-2s-720006-L0 (11:20-12:36) | **실패, 멈춤** (결함, 9.2) | 세트 1 임무가 1074 s에 KeyError로 끝남; 그 뒤 세트 2 혼자 | 멈출 때 1235 (1182) | 4565 (0.27) | 세트 1 26 (탐색 1), 세트 2 39 (구성 2, 탐색 15); p95 151 / 209 ms | 0 |
| 3 | 730006 | - | 돌지 않음 (9.2) | | (1189) | | | |

  - 1세트: 학습된 정책 r0가 내내 HCA를 답함 (구성 12번 모두 HCA, 탐색·계획도 모두 B0의 답 = option 0). 빠른 시뮬레이터에서도 이 세계의 L0 = H1none (1165 s). 실은 5번, 내림 4번 (한 번은 둘을 함께). 시행이 판정기로 끝나 (모두 전달) 임무 노드의 `staged` 사건이 없으므로, beyond는 결정 기록 (`decisions/*/staged_head.npz`의 carry.beyond)에서 셈.
  - 결정 시작이 학습된 정책답게 나옴: 1세트 r0는 처음에 붙은 채 (HCA; 빠른 시뮬레이터 L0 = H1none 1165 s와 같은 행동), 2세트는 첫 세트 HCA, 둘째 세트 H + C + A, 3세트의 셋째 세트는 H + C + A를 원했으나 "split: no room" (시작 자리에 나눌 공간 없음; m2.split의 공간 검사, P9B 7.5와 같은 한계).

### 9.2 2세트 연기 시행의 결함과 고침 (12:3x)

- 증상: 세트 1 (이름공간 없음)의 임무 노드가 1074 s에 `error: KeyError: '2,far,2,3,2-1-1-1'`로 끝남 (`runs/2set_720006_L0_keyerror_1129/tmp/*/trial*/node20.log`의 traceback). 세트 2는 혼자 계속함.
- 경로: `bridge_v2.Staged._decide` (빈 운반기의 계획) → `alloc_rpi.feats` → `plan_row` → `ring.room` → `ring.free(laid=k.laid)` → `ring.halfangle`이 표 (`ring._table()['halfangle_r']`)에서 줄 '2-1-1-1' (상자 넷)을 찾지 못함.
- 근본 원인: 거울의 탑 둘레 줄 (`OwnMirror._lines`, v1에서 이어 온 근사, P9B 4절 8번)이 다른 세트에게서 들은 놓인 상자를 "방위 10도 안이면 한 줄"로 묶는다. 다른 세트의 내림 두 번이 비슷한 방위에 있으면 상자 넷 이상이 한 줄이 된다. 빠른 시뮬레이터의 줄은 내림 하나의 짐 (열차는 최대 3개: 통로 길이)이라 표에는 상자 1-3개 줄만 있다 (1060 열쇠 모두 길이 1-3). 그래서 다른 세트를 듣는 경우 (2·3세트의 학습된 팔)에만 날 수 있고, 2D (세트 하나)와 관문 (c) (빠른 시뮬레이터 상태)에서는 나올 수 없었다. v2 MuJoCo 연기 시험 (관문 (d))은 돌지 않았으므로 처음 드러남.
- 고침 (`p9/bridge_v2.py` `_lines`, `# v3 MJ`, 12:3x, 원자적 쓰기; 고치기 전 사본 `snapshots/bridge_v2_before_line_fix_1129.py`): 들은 묶음을 탑에서 바깥쪽 순서로 상자 3개씩 잘라 줄 여럿으로 (각 줄의 방위는 그 상자들의 평균, 놓은 열차 길이는 그 줄에 3단이 있으면 3). 3개 이하 묶음은 전과 같다 (v2, 1세트 동작 그대로). 규칙 팔은 거울을 쓰지 않아 영향 없음.
- 확인 (`line_check.py`, `logs/line_check.log`): 고치기 전 코드에서 그 상황 (넷, 2열차)과 일곱 개 묶음이 KeyError, 고친 뒤 모든 줄이 표에 있음 (뒤 열차 2, 3 모두), 3개 이하 묶음은 전과 같은 줄. PASS.
- 연기 시행 처리: 고치기 전 코드의 시행이라 12:36에 범위를 멈추고 (`systemctl --user stop`), 폴더를 `runs/2set_720006_L0_keyerror_1129`로 옮김. 멈출 때 상자 11개 중 약 8개 전달 (내림 OK 10, 그중 3은 세트 1의 "unload: blind" 뒤 다시 실음), 위험은 결과 파일이 없어 판정 안 됨.
- **내 잘못 (기록)**: 범위를 멈추자 `smoke_queue.sh`가 바로 3세트로 넘어가 GPU 검사를 했는데, 멈춘 시행의 sim_bridge가 아직 GPU 계산 프로세스로 남아 있어 (종료 중) "GPU not free: stop"으로 대기열이 끝났다 (12:36:57). 그래서 `after_pipeline.sh`가 "smoke queue ended"를 쓰고, 리드의 `mj_queue_v3.sh`가 12:36:58에 연기 통과를 1세트만으로 판정해 1세트 측정 시행 (영상 710001부터)을 시작했다. 3세트 연기 시행과 2세트 다시 연기는 돌지 않았다. 멈추기 전에 다음 단계의 GPU 검사와의 경합을 생각했어야 했다.
- 관찰 (실행층, 결함 아님): 세트 1의 상자 4가 "unload: blind" 세 번 (Unload가 뒤에 아무것도 보지 못해 상자가 바닥에 남고 다시 실음, F2 처리); 끝 무렵 세트 2의 LoadBox NOT_FOUND 되풀이 (상자 34).

## 10. 남은 것과 명령 (pipeline.done 뒤)

- **남은 연기 시행 (고친 다리로; 리드가 순서를 정할 것)**: GPU에 다른 MASCOT 시행이 없을 때 하나씩
  `GPU=1 bash research/v2_20261123/v3/mj/mascot/run_trial.sh 2 720006 L0` (→ `runs/2set_720006_L0`), 그다음 `GPU=1 bash research/v2_20261123/v3/mj/mascot/run_trial.sh 3 730006 L0` (→ `runs/3set_730006_L0`). 통과하면 `mj_queue_v3.sh`를 다시 띄워 2·3세트를 넣는다 (그 스크립트는 끝난 시행을 건너뜀).
- 연기 시험 (리드 11-29 05:55: GPU 경로, 하나씩): `setsid nohup bash research/v2_20261123/v3/mj/mascot/smoke_queue.sh > research/v2_20261123/v3/mj/mascot/logs/smoke_queue.out 2>&1 < /dev/null &`
  - 세트 수마다 720 s 탐침 (`runs/probe_<n>set_<seed>_L0/monitor.txt`: 속도, python 수, 메모리; 범위 `mascot-mj-probe-<n>s-<seed>`, 끝에 범위를 멈춤), 그다음 연기 시행 셋을 끝까지 하나씩 (`runs/<n>set_<seed>_L0/`, 범위 `mascot-mj-<n>s-<seed>-L0`).
  - 시작마다 GPU 검사 (2000 MiB 미만, 계산 프로세스 없음). 멈춤: `touch runs/STOP` (다음 것 시작 안 함), `systemctl --user stop <범위>.scope`.
- 빠른 시뮬레이터 예측 (분석 세계, 72 임무, 한 프로세스로 약 3분): `bash research/v2_20261123/v3/mj/mascot/fast_pred.sh mj 1` → `fast_pred/mj_report.txt` (영상 세계 포함).
- 관문 (c) 전체: `bash research/v2_20261123/v3/mj/mascot/gate_c_v3.sh full "0 1 2" R FULL` (복제마다 대략 20-30분, 하나씩).
- 분석 시행 (MuJoCo 사전 등록 뒤): `MJ_ANALYSIS=1 GPU=1 bash research/v2_20261123/v3/mj/mascot/run_trial.sh <n> <seed> <arm>`, 팔 L0, named, H1split, H1none; 세계 7n0000-7n0005. 대기열 스크립트는 만들지 않음 (사전 등록에서 순서를 정한 뒤).
