# MASCOT — ANCHOR 캡스톤디자인 4조 최종 구현 코드

**Multi-Agent Search, Coalescence and Object Transport**  
임무 중 스스로 도킹(결합)과 분리를 전환하며 물체를 탐색·운반하는 모듈형 로봇 시스템과 롤아웃 기반 결정 정책 학습 플랫폼

- **팀원**: 이솔규 (20211539), 정예찬 (20223524), 강승원 (20243229)
- **핵심 특징**:
  1. **단일 ROS 2 코드베이스**: 동일한 Python ROS 2 코드가 실물 로봇(Raspberry Pi 4/5)과 MuJoCo 3.14 물리 시뮬레이션에서 수정 없이 동작합니다.
  2. **임무 중 물리적 재구성**: Head(`H`)·Chest(`C`)·Abdomen(`A`) 3개 차동 구동 모듈이 `H+C+A`(3대 분산 탐색) ↔ `H-A+C`(2대 운반 + 1대 탐색) ↔ `H-C-A`(3대 결합 장물 운반) 구성을 전환합니다.
  3. **롤아웃 기반 근사 정책 개선**: 빠른 시뮬레이터(`fastsim_v2`)에서 구성·탐색·운반 3가지 결정을 학습하고, 경량 NumPy(`.npz`)로 추출해 MuJoCo 및 실물 로봇에서 실시간 추론합니다.

<p align="center">
  <img src="assets/fig_scenario.png" width="95%" alt="MASCOT 시나리오: (a) 임무 진행 중, (b) 임무 완료"/>
</p>

<p align="center">
  <img src="assets/photo_set_docked.jpg" width="60%" alt="제작한 실물 MASCOT 1세트 (H-C-A 도킹 상태)"/>
</p>

---

## 목차
1. [시뮬레이션 샘플 영상 (커맨드 하나로 바로 재현)](#1-시뮬레이션-샘플-영상-커맨드-하나로-바로-재현)
2. [환경 세팅 (처음부터 따라하기)](#2-환경-세팅-처음부터-따라하기)
3. [빠른 시뮬레이터: 결정 정책 학습 · 평가 · 영상 렌더링](#3-빠른-시뮬레이터-결정-정책-학습--평가--영상-렌더링)
4. [MuJoCo 물리 시뮬레이션: 실행 · sim2sim 평가 · 렌더링](#4-mujoco-물리-시뮬레이션-실행--sim2sim-평가--렌더링)
5. [결합 주행 제어 · 실물 로봇 브링업 · 웹 운영 UI](#5-결합-주행-제어--실물-로봇-브링업--웹-운영-ui)
6. [저장소 구조 및 하드웨어(CAD · 출력 · 배선)](#6-저장소-구조-및-하드웨어cad--출력--배선)

---

## 1. 시뮬레이션 샘플 영상 (커맨드 하나로 바로 재현)

아래 두 샘플 영상은 본 저장소의 코드와 학습된 체크포인트로 **직접 재현·렌더링한 결과**입니다.

### (A) MuJoCo 3D 물리 시뮬레이션 샘플 (`sample_mujoco.mp4`)
> 1세트(H·C·A)가 Tier 1·2·3 상자 6개를 탐색·도킹·적재·운반·하역하는 전체 임무 (완료 6/6, 충돌·위험 0건)

| 미리보기 (GIF) | 전체 영상 (5.4 MB MP4) |
| :---: | :---: |
| ![MuJoCo 샘플 미리보기](assets/sample_mujoco_preview.gif) | [▶ `assets/sample_mujoco.mp4` 보기/다운로드](assets/sample_mujoco.mp4) |

**이 영상을 직접 실행·녹화하는 명령 (MuJoCo + ROS 2 환경):**
```bash
# 1) 무작위 세계에서 1세트 전체 임무 실행 + 탑뷰 영상 자동 녹화 (runs/plan_1.mp4 생성)
mkdir -p runs
MASCOT_BOXES=6 MASCOT_TOWER_CLEAR=1.0 MASCOT_RECORD=$PWD/runs MASCOT_RECORD_TOP=1 \
  ros2 run mascot_sim trials mascot_mission.trials:plan \
  --seeds 1:2 --workers 1 --camera --stall 7200 --out runs/plan.jsonl

# 2) 실시간 3D MuJoCo 뷰어를 직접 띄워 보기 (디스플레이 환경)
MASCOT_VIEW=1 MASCOT_BOXES=5 \
  ros2 run mascot_sim trials mascot_mission.trials:plan --seeds 1:2 --workers 1 --camera

# 3) (선택) 20 Hz 상태 로그가 runs/video_1215/에 있을 때 고화질 1080p 씬 영상 재렌더링
bash research/video_1215/render.sh 26_mission_t123
```

---

### (B) 빠른 시뮬레이터(Fast Simulator v3) 학습 정책 샘플 (`sample_fastsim.mp4`)
> 2세트(6모듈), 통신 반경 `R = 2 m` 시험 세계에서 학습된 v3 구성 정책(`v3_comp_s1/head_60.pt`)이 임무 중 `HCA ↔ H+C+A ↔ HA+C`로 재구성하며 완료하는 리플레이 (`ok: true`, `1,496 s`)

| 미리보기 (GIF) | 전체 영상 (907 KB MP4) |
| :---: | :---: |
| ![Fast Simulator 샘플 미리보기](assets/sample_fastsim_preview.gif) | [▶ `assets/sample_fastsim.mp4` 보기/다운로드](assets/sample_fastsim.mp4) |

**이 영상을 그대로 생성하는 명령 (PyTorch 환경, 약 1분 소요):**
```bash
cd research/fastsim_v2
FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" \
  python3 record.py planned \
    --comp runs/v3_comp_s1/head_60.pt \
    --layouts layouts/v3_test_2set.json \
    --layout 0 --radio 2 --every 4 --fps 12 \
    --out ../../assets/sample_fastsim.mp4
```

> **실물 로봇 14편(`R01–R14`) + MuJoCo 30편(`S01–S30`) + 데모(`D01`) 전체 목록**은 [VIDEO_README.md](VIDEO_README.md)에 정리되어 있습니다.

<p align="center">
  <img src="assets/fig_skill_results.png" width="95%" alt="실물 로봇 vs MuJoCo 스킬 실행 결과 비교"/>
</p>

---

## 2. 환경 세팅 (처음부터 따라하기)

권장 OS는 **Ubuntu 22.04 (Linux x86_64)**이며, 두 가지 작업 환경(① MuJoCo+ROS 2 시뮬레이션, ② PyTorch 학습/빠른 시뮬레이터)을 지원합니다.

### 2.1 MuJoCo + ROS 2 Humble 시뮬레이션 환경 (Conda)

```bash
# 1) 저장소 이동
cd Team04

# 2) Conda 환경 생성 및 활성화 (Python 3.12 + ROS 2 Humble + MuJoCo 3.14 + OpenCV)
conda env create -f environment.yml
conda activate mascot

# 3) ROS 2 7개 패키지 빌드 (약 1~2분)
cd software/ros2
colcon build --symlink-install
source install/setup.bash
cd ../..
```

> **주의사항**:
> - `mascot` Conda 환경 안에서는 시스템 `/opt/ros/humble/setup.bash`를 `source`하지 마세요(RoboStack ROS 2와 충돌합니다).
> - GPU EGL이 없는 헤드리스 서버/노트북에서 MuJoCo를 렌더링할 때는 CPU OSMesa를 사용하세요:
>   ```bash
>   export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa
>   ```

### 2.2 설치 정상 여부 10초 검증 (단위 테스트)

```bash
conda activate mascot
source software/ros2/install/setup.bash
for t in software/ros2/src/*/test; do python -m pytest -q "$t"; done
```

### 2.3 빠른 시뮬레이터 및 정책 학습 환경 (PyTorch)

`research/fastsim_v2`의 학습·평가·영상 리플레이는 ROS 2 없이 순수 Python + PyTorch(CPU 실행 가능)로 동작합니다.

```bash
# Python 3.10~3.12 환경에 필수 패키지 설치 (별도 venv 권장; 영상 저장용 ffmpeg 필요)
sudo apt-get install -y ffmpeg   # (Ubuntu/Debian, 영상 인코딩용)
python3 -m venv .venv-learn
source .venv-learn/bin/activate
pip install torch numpy scipy matplotlib
```

---

## 3. 빠른 시뮬레이터: 결정 정책 학습 · 평가 · 영상 렌더링

모든 `fastsim_v2` v3 실행 시 아래 환경변수를 함께 지정해야 논문·보고서와 동일한 센서/링 설정이 재현됩니다.
```bash
export FASTSIM_SENSE=b0
export FASTSIM_RING_FIX=1
export FASTSIM_COMMIT=0
export CUDA_VISIBLE_DEVICES=""
```

### 3.1 결정 정책 처음부터 학습하기 (`head_train.py` · `v3_train.sh`)

> **학습과 평가의 역할 분리**: MuJoCo 3D 물리 시뮬레이션은 임무 1회에 약 10분이 걸려 수만 회 롤아웃 학습에 직접 쓰기 어렵습니다. 따라서 **학습은 MuJoCo 물리 로그로 보정한 빠른 시뮬레이터(`research/fastsim_v2`)에서 수행**하고, 학습된 가중치를 NumPy(`.npz`)로 추출해 **빠른 시뮬레이터 대량 평가(3.2절)와 MuJoCo 3D 물리 시뮬레이션 `sim2sim` 평가(4.2절)** 양쪽에서 검증합니다.

#### ① 빠른 동작 확인용 소규모 학습 (처음부터 학습, 약 30~60초)
처음 실행해 볼 때는 아래 명령으로 **1회 업데이트 소규모 학습**이 정상적으로 체크포인트(`head_0.pt`, `head_1.pt`, `log.jsonl`)를 생성하는지 바로 확인할 수 있습니다.

```bash
cd research/fastsim_v2
python3 -B head_train.py \
  --run demo_scratch \
  --train layouts/v2_train_2set.json@1,2,3 \
  --dev layouts/v2_dev_2set.json@2 \
  --updates 1 --episodes 2 --branch 1 --k 2 \
  --eval-every 1 --eval-layouts 2 --procs 2 \
  --arms P0 --ens 5 --base hold --seed 0
# 결과 확인: ls runs/demo_scratch/  (head_0.pt, head_1.pt, log.jsonl)
```

#### ② 전체 v3 3단계 풀 학습 (`v3_train.sh`)
전체 학습은 3단계 롤아웃 기반 근사 정책 개선으로 진행됩니다(3시드 병렬, 수 시간 소요):
1. **구성 결정 (`head_train.py`)**: 5개 앙상블 Q-네트워크(`EnsHead`, Stage 1 60업데이트 → Stage 2 60업데이트) → `runs/v3_comp_s{0,1,2}/head_60.pt`
2. **탐색 결정 (`explore_rpi.py`)**: 구성 헤드 고정 후 롤아웃 수집(`collect`) + 3-fit 학습(`fit`) → `runs/v3_explore_r{0,1,2}_f{0,1,2}/explore.pt`
3. **운반 대상 결정 (`alloc_rpi.py` + `explore_rpi.py fit`)**: 롤아웃 수집 + 3-fit 학습 → `runs/v3_alloc_r{0,1,2}_f{0,1,2}/alloc.pt`

```bash
cd research/fastsim_v2
# 기존 v3 체크포인트를 덮어쓰지 않고 처음부터 다시 학습하려면 runs/v3_*를 비운 뒤 실행
PYTHON=python3 PROCS=4 bash scripts/v3_train.sh
```
- 두 번째 플랫폼(`s-bot`) 전체 학습:
  ```bash
  cd research/sbot_v2
  PYTHON=python3 PROCS=4 bash scripts/v3_sbot_train.sh
  ```

### 3.2 학습된 v3 모델 평가 및 통계 리포트 재현 (`test_v3.py`)

저장소에 동결된 시험 세계(`layouts/v3_test_{1,2,3}set.json`)와 체크포인트(`runs/v3_*`)가 포함되어 있어, **학습을 다시 돌리지 않고도 평가를 즉시 재현**할 수 있습니다.

```bash
cd research/fastsim_v2

# 1) 압축된 전체 시험 결과(test_map_mascot.jsonl.gz) 해제 후 통계 리포트 출력
gunzip -k results/v3/test_map_mascot.jsonl.gz
V3_FINAL_TEST=1 python3 ../v2_20261123/v3/test_v3.py report --system mascot --split test

# 2) 특정 조건만 직접 다시 실행해 보기 (예: 2세트, 세계 0~3, P0 vs FIXsplit vs L1)
V3_FINAL_TEST=1 python3 ../v2_20261123/v3/test_v3.py run \
  --system mascot --split test --sets 2 --worlds 0:4 --arms P0,FIXsplit,L1 --procs 4
```

<p align="center">
  <img src="assets/fig_time_saved.png" width="92%" alt="Base 대비 평균 임무 시간 단축"/>
</p>

<p align="center">
  <img src="assets/fig_phase_timeline.png" width="92%" alt="대표 단일 임무 모듈별 행동 타임라인"/>
</p>

<p align="center">
  <img src="assets/fig_phase_avg.png" width="92%" alt="128개 임무 평균 시간대별 행동 모듈 수"/>
</p>

### 3.3 학습 가중치 추출 (PyTorch `.pt` → MuJoCo / 로봇용 NumPy `.npz`)

로봇(Raspberry Pi)과 MuJoCo에서는 PyTorch 의존성 없이 NumPy만으로 추론합니다.  
저장소에는 이미 v3 학습 모델 3시드의 추출 번들(`research/v2_20261123/v3/mj/mascot/npz/learned_v3_r{0,1,2}.npz`)이 포함되어 있으며, 직접 다시 추출할 수도 있습니다.

```bash
cd research/fastsim_v2
mkdir -p ../../runs

# 전체 3결정 모델 (구성 + 탐색 3-fit + 운반 3-fit → 66 arrays, 1.2 MB .npz) 추출
python3 -B p9/np_v2.py export ../../runs/v3_L1.npz \
  --comp runs/v3_comp_s1/head_60.pt \
  --explore runs/v3_explore_r1_f0/explore.pt,runs/v3_explore_r1_f1/explore.pt,runs/v3_explore_r1_f2/explore.pt \
  --alloc runs/v3_alloc_r1_f0/alloc.pt,runs/v3_alloc_r1_f1/alloc.pt,runs/v3_alloc_r1_f2/alloc.pt
```

---

## 4. MuJoCo 물리 시뮬레이션: 실행 · sim2sim 평가 · 렌더링

먼저 `mascot` Conda 환경과 ROS 2 워크스페이스를 활성화합니다.
```bash
conda activate mascot
source software/ros2/install/setup.bash
```

### 4.1 대화형 시뮬레이터 띄우기 (RViz 포함)
```bash
ros2 launch mascot_sim sim.launch.py rviz:=true
```

### 4.2 단위 스킬 시험 & 전체 임무 평가 (Ground-Truth 판정)

`mascot_sim/trials.py`는 각 시행을 독립 프로세스(`ROS_DOMAIN_ID` 자동 분리)로 실행하고 `judge.py`가 물리 참값(배달 반경 `≤ 0.5 m`, 정지 유지 `≥ 3.0 s`, 전복 `tilt > 25°`, 충돌·이탈)을 자동 판정합니다.

```bash
mkdir -p runs

# 1) 기본 규칙 계획기(B0)로 1세트 무작위 임무 1회 실행
MASCOT_BOXES=5 MASCOT_TOWER_CLEAR=1.0 \
  ros2 run mascot_sim trials mascot_mission.trials:plan \
  --seeds 1:2 --workers 1 --camera --stall 7200 --out runs/plan.jsonl

# 2) 다중 시드 병렬 평가 (10개 세계, 2워커, 도메인 랜덤화 stress=nominal)
MASCOT_BOXES=5 \
  ros2 run mascot_sim trials mascot_mission.trials:plan \
  --seeds 1:11 --workers 2 --camera --stress nominal --out runs/plan_10.jsonl

# 3) 학습된 v3 3결정 정책(.npz)을 MuJoCo 3D 물리 시뮬레이션에서 평가 (sim2sim)
#    방법 A: 원커맨드 실행 스크립트 (1세트 스모크 세계 710006, 학습 정책 L1, CPU OSMesa)
bash research/v2_20261123/v3/mj/mascot/run_trial.sh 1 710006 L1
#    (규칙 전략과 같은 세계에서 비교: L1 대신 P0 / FIXsplit / named 지정, 2세트는 2 720006 L1)

#    방법 B: ros2 run으로 직접 실행 (staged_sets_v2 엔트리포인트)
MASCOT_SIM_DIR=$PWD/software/simulation \
MASCOT_FASTSIM=$PWD/research/fastsim_v2 \
MASCOT_LAYOUTS=$PWD/research/fastsim_v2/p9/worlds/v2smoke_1set.json \
MASCOT_STAGED_V2_FILE=$PWD/research/v2_20261123/v3/mj/mascot/npz/learned_v3_r1.npz \
MASCOT_STAGED_LOG_DIR=$PWD/runs/sim2sim_decisions \
MASCOT_RADIO=-1 MASCOT_SELECTED=v3 FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 \
  ros2 run mascot_sim trials mascot_mission.trials:staged_sets_v2 \
  --seeds 710006 --workers 1 --camera --stall 7200 --out runs/sim2sim_L1.jsonl

# 4) 개별 스킬 시험 (도킹 / 적재 / 열차 결합 주행)
ros2 run mascot_sim trials mascot_skills.trials:dock --seeds 1:6 --workers 2
ros2 run mascot_sim trials mascot_skills.load_trials:load --seeds 1:6 --workers 2
ros2 run mascot_sim trials mascot_skills.train_trials:train --seeds 1:6 --workers 2
```

### 4.3 ROS 없이 순수 MuJoCo 기구 시나리오 검증
```bash
cd software/simulation
python source/run_scenarios.py dock      # 도킹·적재·하역 등 물리 기구 단독 검증
```

### 4.4 MuJoCo 오프라인 1080p 렌더링 (`research/video_1215/`)
```bash
# 특정 씬 렌더링 (예: 01_dock_ha, 07_load_t3, 26_mission_t123, 29_mission_2set)
bash research/video_1215/render.sh 07_load_t3
```

---

## 5. 결합 주행 제어 · 실물 로봇 브링업 · 웹 운영 UI

### 5.1 결합 주행 제어 구조 (`train.py`, `bringup.sh`)
- **상위 노드 배치**: `research/hw_1212/bringup.sh`에서 `MISSION_ON=chest`를 지정해 연산 여유가 큰 Chest(Pi 5)에서 임무 노드와 웹 UI를 실행합니다.
- **하위 분산 바퀴 제어**: 바퀴 제어에는 단일 master가 없으며, `TrainPlan` 1회 수신 후 2단계 시작 합의(2-phase ready)와 **20 Hz `TrainStatus`** 평균 진행량으로 6바퀴를 동기 제어합니다. IMU 없는 실물 Chest(`NO_IMU=chest`)는 회전 평균 계산에서 제외됩니다.

<p align="center">
  <img src="assets/fig_coupled_control.png" width="95%" alt="결합 주행 제어 경로 및 6바퀴 운동학"/>
</p>

### 5.2 실물 3대 일괄 브링업 (`research/hw_1212/bringup.sh`)
```bash
# 1) LAN에서 Head / Chest / Abdomen IP 자동 탐색
research/hw_1212/bringup.sh find
# 2) 전원·클럭·LiDAR·서비스 상태 일괄 점검
research/hw_1212/bringup.sh survey
# 3) robot.env 설정 (MODE=mission, MISSION_ON=chest, NO_IMU=chest, H: LIDAR_PROXY=true)
research/hw_1212/bringup.sh config
# 4) 3대 동시 코드 배포·빌드 및 systemd 재시작
research/hw_1212/bringup.sh deploy
# 5) 전체 preflight 사전 점검
research/hw_1212/bringup.sh check
```

### 5.3 웹 운영 UI (`operator_web`, 포트 8080)
외부 패키지 없이 Python 표준 라이브러리(`ThreadingHTTPServer`)로 동작하며, 같은 Wi-Fi의 노트북·스마트폰 브라우저에서 접속합니다.

```bash
# Chest Pi(또는 시뮬레이션 PC)에서 실행
ros2 run mascot_robot operator_web --ros-args -p default_robot:=chest -p port:=8080
# 브라우저 접속: http://<chest-ip>:8080
```
- **수동 제어 안전 상한**: 단독 `0.35 m/s · 1.00 rad/s` (기본 캡 `0.12 / 0.50`), 열차(`TRAIN 3`) `0.15 m/s · 0.25 rad/s`, 가감속 램프 `0.60 m/s² · 1.80 rad/s²`, **데드맨 타임아웃 `0.35 s`**, 핀 고정 `E-STOP`.

<p align="center">
  <img src="assets/webui_camera.png" width="48%" alt="웹 UI 카메라 및 LiDAR (시뮬레이션 데이터)"/>
  <img src="assets/webui_control.png" width="48%" alt="웹 UI 열차 수동 제어 및 임무 (시뮬레이션 데이터)"/>
</p>
<p align="center"><sub>※ 위 웹 UI 화면은 MuJoCo 시뮬레이션 데이터를 연결해 캡처한 예시입니다.</sub></p>

---

## 6. 저장소 구조 및 하드웨어(CAD · 출력 · 배선)

순수 소스 코드 규모는 **456개 파일, 63,038줄, 3.77 MB**입니다.

| 폴더 | 주요 내용 |
|---|---|
| `software/ros2/src/` | ROS 2 7개 패키지 (`mascot_base`, `mascot_interfaces`, `mascot_robot`[`operator_web.py`, `web_ui.html`], `mascot_perception`, `mascot_skills`[`train.py`, `dock.py`, `load.py`], `mascot_mission`, `mascot_sim`) |
| `software/ros2/pi/` | Raspberry Pi 초기 설치(`setup_pi.sh`), 원격 배포(`deploy_pi.sh`), `systemd` 서비스 |
| `software/simulation/` | MuJoCo 로봇 모델(XML/메시), 무작위 세계 생성기, 기구 시나리오 검증 |
| `hardware/cad/` | 통합 CAD(`MASCOT.step.gz`) + `source/` 48개 스크립트 (OCP 8.0.1 기반 언팩·간극·DFM·도킹·질량 감사) |
| `hardware/print/` · `parts/` · `wiring/` | 3MF 출력 베드 패킹(21개 스크립트), `BOM.md`, 브라우저용 조립·배선 가이드(`Assembly-Guide.html`, `Wiring-Assembly.html`) |
| `research/fastsim_v2/` · `sbot_v2/` | 빠른 시뮬레이터(`sim.py`), v3 학습(`v3_train.sh`), 영상 리플레이(`record.py`), 가중치 추출(`export_np.py`) |
| `research/v2_20261123/v3/` | v3 평가 하네스(`test_v3.py`), 해시 동결(`freeze.sha256`), MuJoCo sim2sim 분석 |
| `research/hw_1212/` · `video_1215/` | 실물 3대 일괄 브링업(`bringup.sh`), 30개 MuJoCo 씬 렌더러(`scene_video.py`, `render.sh`) |

**CAD STEP 복원 및 하드웨어 가이드 열기:**
```bash
python3 hardware/cad/source/unpack_step.py   # hardware/cad/MASCOT.step 복원
# 브라우저에서 조립·배선 가이드 열기:
#   hardware/print/Assembly-Guide.html
#   hardware/wiring/Wiring-Assembly.html
```
