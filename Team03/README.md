# BDS — 영상 기반 보크 판정 보조 시스템

**BDS (Balk Detection System)** · ANCHOR 캡스톤디자인 3조 **참붕어빵** 최종 구현 코드

투수 영상에서 관절·공·글러브·투수판을 관측하고, 측정값으로 찾은 핵심 장면과 수치를 시각언어모델(Qwen3-VL-8B + LoRA)에 함께 넣어 **보크 여부와 조항 후보**를 판정하는 웹 플랫폼입니다. 심판을 대체하지 않고, 판단에 필요한 장면과 측정값을 근거로 보여주는 **보조 시스템**입니다.

- **팀원**: 장수인 (20243298, 팀장) · 김석민 (20213061)
- **지도교수**: 이강희
- **대상 조항** (공식야구규칙 6.02(a))
  - **B01**: 투구 동작을 시작한 뒤 중단
  - **B13**: 세트포지션에서 완전히 정지하지 않고 투구
  - **B07**: 투수판에 발을 대지 않고 투구 관련 동작 (독립 규칙으로 검사)

<p align="center">
  <img src="assets/demo_B07.gif" width="90%" alt="직접 촬영한 B07(투수판 미접촉) 영상을 BDS로 분석하는 화면 (4배속)"/>
  <br/><sub>직접 촬영한 B07 재현 영상을 플랫폼에서 분석하는 과정 (4배속, 원본: <code>demo/보크B7_장수인_자막.mp4</code>)</sub>
</p>

---

## 목차
1. [핵심 특징](#1-핵심-특징)
2. [시스템 구조](#2-시스템-구조)
3. [실험 결과](#3-실험-결과)
4. [저장소 구조](#4-저장소-구조)
5. [설치와 실행](#5-설치와-실행)
6. [사용 방법](#6-사용-방법)
7. [모델과 가중치](#7-모델과-가중치)
8. [학습 코드와 데이터](#8-학습-코드와-데이터)
9. [시연 영상](#9-시연-영상)
10. [문서](#10-문서)

---

## 1. 핵심 특징

1. **규칙은 장면을 고르고, 모델이 판단한다** — 관절 측정으로 손 모음·정지·동작 시작 후보를 찾고 그 앞뒤 장면을 골라 넣습니다. 규칙 엔진의 보크 결론은 모델 입력에 넣지 않습니다.
2. **사진 + 그래프 + 측정값을 함께 입력** — 투수 사진 10장, 발 확대 사진, 움직임 그래프, 측정값 JSON을 Qwen3-VL에 함께 넣습니다. v11은 손 모음 이후 동작 사진을 최대 24장 더 넣습니다.
3. **문장 생성 없이 점수로 판정** — `"balk":` 다음 한 칸의 true/false 점수로 보크 점수 `p_balk`를 구합니다. 같은 입력이면 항상 같은 값이 나옵니다.
   - `p_balk` 0.85 이상: **보크**
   - 0.5 이상: **보크 의심**
4. **B07 독립 규칙** — 동작 시작 순간 양발이 투수판에서 떨어져 있고 주자가 있으면, 모델 점수와 별도로 보크로 반영합니다.
5. **웹 플랫폼** — 영상 업로드 또는 브라우저 녹화로 분석합니다.
   - 진행 단계, 근거 장면, 움직임 그래프, 조항 후보를 한 화면에 보여줍니다.
   - 보크면 "보크", 의심이면 "보크 의심" 음성으로 알립니다. 정상은 무음입니다.

## 2. 시스템 구조

<p align="center"><img src="assets/architecture.png" width="95%" alt="관측 → 측정·단계 → 입력 묶음 → Qwen 판정"/></p>

| 단계 | 사용 기술 | 하는 일 |
|---|---|---|
| 관측 | BaseballCV PHC v3 + ByteTrack, RTMPose-m Halpe26, glove_tracking v4 | 투수 찾기·추적, 관절 26개, 공·글러브·투수판. 직접 촬영 영상은 YOLO11m 사람 검출과 흰 발판 후보 사용 |
| 측정·단계 | `measurements.py`, `phase_core.py`, `glove_join.py` | 손목 간격, 몸통·팔·다리 속도, 무릎 높이 → 손 모음 / 준비 자세 / 정지(0.2초) / 동작 시작 후보 |
| 입력 묶음 | `stage_selector.py`, `c_features.py`, `temporal_evidence.py` | 사진 10장 선택, 발 사진, 움직임 그래프, 측정값 JSON, (v11) 시간순 사진 |
| 판정 | `judge.py`, `qwen_motion.py`, `b07_rules.py` | Qwen3-VL-8B + LoRA 점수, B01·B13 조항 질의, B07 규칙 결합 |
| 화면 | `server.py`, `static/` | 업로드·녹화, 진행 상태, 결과·근거·그래프, 음성 알림 |

<p align="center"><img src="assets/lora.png" width="90%" alt="LoRA 구조와 설정"/></p>

**LoRA 설정**
- 대상: 언어 모델 attention의 q/k/v/o
- 크기: r = 8, α = 16, dropout 0.05
- 양자화: 4비트 NF4 (비전 인코더와 lm_head는 양자화에서 제외)
- 학습 파라미터: 7,667,712 / 8,774,791,408 (약 0.087%)
- 어댑터 파일: 약 30MB

## 3. 실험 결과

모든 수치는 `results/`의 예측 파일로 확인할 수 있습니다. 보크 점수 0.5 이상을 보크로 봅니다.

### 3.1 본학습 1·2·3 — 공통 검증 21개 (보크 8 · 정상 13)

| 모델 | 정확도 | 보크 검출 | 정상 오탐 |
|---|---:|---:|---:|
| 본학습1 | 15/21 (71.4%) | 5/8 | 3/13 |
| 본학습2 | 12/21 (57.1%) | 7/8 | 8/13 |
| **본학습3** | **18/21 (85.7%)** | 6/8 | **1/13** |

본학습3 전체 검증 41개: 37/41, 보크 6/8, 오탐 2/33 (`results/main_training/main3/`)

### 3.2 입력 조건 비교 — 검증 41개 (보크 8 · 정상 33)

경우 2(발 사진 + 움직임 그래프 + 측정값 글)에 입력을 하나씩 더해 같은 설정으로 학습했습니다.

| 경우 | 경우 2에 더한 입력 | 사진 수 | 정확도 | 보크 검출 | 정상 오탐 | AUROC |
|---|---|---:|---:|---:|---:|---:|
| 경우 2 (기준) | – | 2 | 34/41 | 1/8 | 0/33 | 0.568 |
| 경우 4 | 연속 16프레임 타일 | 3 | 31/41 | 0/8 | 2/33 | 0.686 |
| **경우 3** | **주요 장면 10장** | 12 | **36/41** | **6/8** | 3/33 | **0.970** |
| 경우 1 | 주요 장면 10장 + 타일 | 13 | 34/41 | 5/8 | 4/33 | 0.830 |

→ 주요 장면 10장을 더해야 보크를 잡았고, 경우 3을 플랫폼 v10의 입력으로 채택했습니다 (`results/input_ablation/`).

### 3.3 시간순 입력과 v11 — 검증 MLB 31개 (보크 6 · 정상 25)

<p align="center"><img src="assets/results_v11.png" width="95%" alt="경우3·v10·v11 비교와 v11 혼동행렬"/></p>

| 조건 | 정확도 | 보크 검출 | 0.85 이상 | 정상 오탐 | AUROC |
|---|---:|---:|---:|---:|---:|
| 경우 3 | 26/31 | 4/6 | 4/6 | 3/25 | 0.953 |
| v10 | 28/31 | 5/6 | 4/6 | 2/25 | 0.973 |
| **v11** | **29/31** | **6/6** | 5/6 | 2/25 | **0.980** |

- v11 혼동행렬: TP 6, FN 0, FP 2, TN 23 → 재현율 100% (6/6), 정밀도 75% (6/8)
- 시간 정보가 없는 스튜디오 사진 묶음은 이 비교에서 제외했습니다 (`results/v10_v11/`).

> ⚠️ 검증 보크가 6~8개뿐이고 같은 검증 표본으로 체크포인트를 골랐기 때문에, 위 수치는 독립 평가셋에서 다시 확인해야 합니다.

## 4. 저장소 구조

```
Team03/
├── README.md
├── code/                         # 최종 구현 코드 (웹 플랫폼)
│   ├── install.sh                #   설치 진입점 (uv → BDS/install_ubuntu.sh)
│   ├── start.sh                  #   서버 실행 진입점
│   └── BDS/
│       ├── bds_platform/         #   웹 서버·파이프라인·판정·화면
│       │   ├── server.py, pipeline.py, judge.py, qwen_motion.py, b07_rules.py, ...
│       │   ├── models/           #   모델 설정(v10, v11, 시험용)과 C3_key10 LoRA 어댑터
│       │   ├── static/           #   index.html, app.js, style.css, 알림 음성
│       │   └── tests/            #   회귀 테스트
│       ├── BDS_Lab_CInput_20261206/   # 관측·측정·단계·장면 선택·Qwen 공통 코드
│       │   ├── cv/               #   BaseballCV·ByteTrack·RTMPose 실행
│       │   ├── measurements.py, phase_core.py, stage_selector.py, c_features.py, qwen_train.py
│       ├── CODE_GUIDE.txt        #   파일별 역할 안내
│       ├── README.txt            #   상세 설치·실행 안내
│       ├── check_install.py, run_checks.py, verify_package.py
│       └── requirements-runtime.txt
├── training/                     # 본학습3 학습 파이프라인 (참고 코드, 실행순서.txt)
├── data/                         # 209개 표본 라벨·분할, 입력 예시, 직접 촬영 영상 → data/README.md
├── results/                      # 본학습1·2·3, 입력 조건 비교, v10·v11 예측·지표
├── demo/                         # 직접 촬영 영상 시연 녹화 (자막)
├── docs/                         # 최종 보고서·발표자료·설치 매뉴얼·코드 설명서·SW 등록 문서
└── assets/                       # README 그림
```

## 5. 설치와 실행

> 처음 실행하는 사람을 위한 단계별 안내입니다. 명령은 모두 **분석용 Ubuntu GPU 서버의 터미널**에서 실행합니다. 화면은 같은 서버나 다른 컴퓨터의 웹 브라우저로 봅니다.

### 5.0 준비물 확인

`docs/BDS_설치및사용매뉴얼.pdf` 기준입니다.

| 항목 | 기준 |
|---|---|
| 서버 OS | 64비트(x86_64) Ubuntu Linux (macOS·Windows에서는 `install.sh`가 바로 종료됨) |
| GPU | CUDA 지원 NVIDIA GPU + 드라이버, VRAM 24GB 이상 권장 (개발·시연: RTX 4090) |
| 메모리 | RAM 32GB 이상 권장 |
| 저장 공간 | 50GB 이상 여유 권장 (사전학습 가중치 + 가상환경 + 분석 결과) |
| 네트워크 | 설치와 첫 실행 때 PyTorch, Qwen3-VL-8B, BaseballCV, RTMPose 가중치를 내려받음 |
| 기본 명령 | `git`, `python3`, `curl` 또는 `wget` |

GPU가 보이는지 먼저 확인합니다. 표가 나오고 GPU 이름이 보여야 합니다.

```bash
nvidia-smi
```

### 5.1 코드 받기

```bash
git clone https://github.com/mairobotlab/capstone2026.git
cd capstone2026/Team03/code
```

이후 명령은 모두 `Team03/code` 폴더에서 실행합니다.

### 5.2 설치 (최초 1회)

```bash
bash install.sh
```

`install.sh`가 하는 일은 다음과 같습니다.

| 순서 | 내용 |
|---|---|
| 1 | Ubuntu x86_64인지, `python3`·`nvidia-smi`가 동작하는지 확인 |
| 2 | 패키지 관리자 `uv`가 없으면 사용자 계정(`~/.local/bin`)에 설치 (관리자 권한 불필요) |
| 3 | `code/BDS/.venv`에 Python 3.12 가상환경 생성 — 시스템 Python은 건드리지 않음 |
| 4 | PyTorch 2.7.1 + torchvision 0.22.1 (CUDA 12.8) 설치 |
| 5 | `requirements-runtime.txt`(Transformers 4.57.1, PEFT 0.17.1, bitsandbytes 0.48.2, ONNX Runtime GPU 1.22.0, Ultralytics 8.3.221 등)와 rtmlib 0.0.16 설치 |
| 6 | `check_install.py --gpu`로 패키지와 GPU 인식 확인 |

마지막에 `Installation checks passed`와 `[3/3] 설치 완료`가 보이면 성공입니다.

### 5.3 설치 점검 (선택이지만 권장)

```bash
cd BDS
.venv/bin/python check_install.py --gpu          # 패키지·GPU 인식
.venv/bin/python check_install.py --cv-forward   # 검출·자세 모델을 내려받아 실제 GPU 추론까지 확인
.venv/bin/python run_checks.py                   # 회귀 테스트 (CPU)
cd ..
```

`--gpu`만으로는 ONNX가 실제 CUDA 추론에 성공했는지 알 수 없습니다. 실제 영상을 넣기 전에 `--cv-forward`를 한 번 돌려 두는 것이 좋습니다.

### 5.4 서버 실행

```bash
bash start.sh
```

- 터미널에 `BDS: C3_key10_motion_sequence_v11 — ...`와 `CUDA: True`, GPU 이름이 출력되면 서버가 켜진 것입니다.
- 브라우저에서 **http://127.0.0.1:8000** 에 접속합니다.
- 서버를 끄려면 그 터미널에서 `Ctrl+C`를 누릅니다.
- **첫 판정**은 Qwen3-VL-8B 등 큰 사전학습 가중치를 내려받느라 오래 걸립니다. 두 번째부터는 캐시를 다시 씁니다.

**다른 컴퓨터에서 접속할 때**
- 같은 네트워크: `http://<서버IP>:8000` (서버 방화벽에서 8000 포트 허용 필요)
- 외부: 서버에서 터널을 열어 나온 주소로 접속합니다. 예: `cloudflared tunnel --url http://localhost:8000`

### 5.5 첫 판정 해 보기 — 저장소의 직접 촬영 영상으로

`data/self_recorded/`에 팀이 직접 찍은 영상이 있어 바로 시험할 수 있습니다.

1. 브라우저 화면에서 **영상 올리기**를 누르고 `data/self_recorded/보크7.MOV`를 끌어 놓거나 선택합니다.
2. 조건을 아래처럼 고릅니다.
   - 촬영 방식: **직접 촬영** (화면에서 가장 크게 보이는 사람을 투수로 사용)
   - 주자: **있음**
   - 투구 자세: **세트**
   - 모델: 기본값(v11) 또는 v10
3. **판정 시작**을 누릅니다. 진행 단계가 순서대로 표시됩니다.
   - 영상 확인 → 투수·관절 추정 → 동작 측정 → 근거 장면 → 판정
4. 결과 화면에서 판정 등급, 보크 점수, 조항 후보, B07 규칙 결과, 근거 장면, 움직임 그래프를 확인합니다.
   - 저장소에 기록된 같은 영상의 결과(v10)는 `data/examples/self_balk7_B07/decision.json`에 있습니다.
   - 그때는 Qwen 0.04(정상)였지만, B07 규칙이 투수판 비접촉을 찾아 최종 **보크**로 판정했습니다.
5. 다른 영상도 같은 방법으로 시험합니다.

| 영상 | 고를 조건 | 재현한 상황 |
|---|---|---|
| `보크1.mov`, `보크b1_뒤.MOV` | 직접 촬영 · 주자 있음 · 자세는 영상에 맞게 | B01 투구 중단 |
| `보크13.mov`, `보크b13_뒤.MOV` | 직접 촬영 · 주자 있음 · 세트 | B13 정지 없는 투구 |
| `보크7.MOV`, `보크b7_뒤.MOV` | 직접 촬영 · 주자 있음 · 세트 | B07 투수판 미접촉 |
| `정상1.MOV`, `정상2.MOV`, `정상3.mov` | 직접 촬영 · 주자 있음 · 자세는 영상에 맞게 | 정상 투구 |

MLB 중계 영상을 넣을 때는 촬영 방식을 **중계 화면**으로 고르고, 투구 한 번이 들어가도록 분석 구간(시작·끝 초)을 지정합니다.

### 5.6 결과 파일 보기

판정 하나마다 `code/BDS/bds_platform/jobs/<작업ID>/` 폴더가 생깁니다.

| 파일 | 내용 |
|---|---|
| `status.json` | 작업 조건과 진행 상태 |
| `decision.json` | 최종 판정 (`p_balk`, 등급, B07 반영 여부) |
| `qwen_packet.json` | 모델에 넣은 측정값 묶음 |
| `qwen_prompt.txt` | 모델에 넣은 글 입력 전문 |
| `series.json` | 화면 그래프용 손목 간격·움직임 시계열 |
| `cv_cache/clip/observations.jsonl` | 프레임별 투수 상자·관절·공·글러브·투수판 관측 |

### 5.7 모델 바꾸기와 다시 분석하기

**모델 바꾸기**
- 화면의 모델 선택에서 v11 / v10 / 시험용(`demo_mock`)을 고릅니다.
- 서버 기본값을 바꾸려면 `code/BDS/bds_platform/config.json`의 `default_model`을 바꿉니다.
  - v10: `C3_key10_b01_evidence_v10`
  - v11: `C3_key10_motion_sequence_v11`
- `demo_mock`은 화면 흐름 점검용이며 실제 판정이 아닙니다.

**관절 재사용 분석**
- 같은 작업을 다시 판정할 때는 이미 뽑은 관절 좌표를 그대로 쓰고, 측정·사진 선택·Qwen 판정만 다시 합니다.
- 화면에서 과거 기록을 열어 **관절 재사용 분석**을 누르거나, 터미널에서 실행합니다.

```bash
cd BDS/bds_platform
python3 reanalyze_cached.py --list                                          # 작업 목록
python3 reanalyze_cached.py --job <작업ID>                                   # v11로 재분석
python3 reanalyze_cached.py --job <작업ID> --model C3_key10_b01_evidence_v10 # v10으로 비교
```

`--job`은 켜져 있는 서버(기본 `http://127.0.0.1:8000`)에 재분석을 요청하므로, 다른 터미널에서 서버를 켜 둔 상태로 실행합니다.

### 5.8 자주 만나는 문제

| 증상 | 원인과 해결 |
|---|---|
| `NVIDIA GPU 또는 드라이버를 확인할 수 없습니다` | `nvidia-smi`가 동작하도록 드라이버를 먼저 설치합니다. Docker 안이라면 GPU를 연결해 컨테이너를 실행합니다. |
| `uv is required` / uv 다운로드 실패 | 네트워크를 확인하고 `curl -LsSf https://astral.sh/uv/install.sh \| sh` 후 `export PATH="$HOME/.local/bin:$PATH"` 다음 다시 `bash install.sh` |
| 패키지 다운로드 중 timeout | `export UV_HTTP_TIMEOUT=600` 후 다시 설치 |
| `libGL.so.1` 오류 (화면 없는 서버) | `BDS/.venv/bin/python -m pip install opencv-python-headless==4.11.0.86`로 바꿔 설치 |
| triton 등에서 C 컴파일러 없음 오류 | `gcc`가 있는 환경(예: 연구실 Docker 컨테이너)에서 설치·실행합니다. 관리자 권한이 없으면 `sudo apt install`이 불가하므로 컨테이너를 사용합니다. |
| `서버 포트를 사용할 수 없습니다` | 8000 포트를 쓰는 기존 서버를 `Ctrl+C`로 끄거나 `config.json`의 `port`를 바꿉니다. |
| `어댑터 파일을 ... 넣은 뒤 실행하세요` | `bds_platform/models/C3_key10_motion_v7/adapter/`에 `adapter_model.safetensors`가 있는지 확인합니다 (git clone 시 함께 받아짐). |
| GPU 메모리 부족 | 다른 GPU 작업을 끄고, 분석 구간을 투구 한 번 길이로 줄입니다. v11은 사진이 많아 v10보다 메모리를 더 씁니다. |
| 디스크 부족 | Hugging Face 캐시 위치를 큰 디스크로 옮깁니다. 예: `export HF_HOME=/큰디스크/hf_cache` 후 `bash start.sh` |

더 자세한 설명은 `docs/BDS_설치및사용매뉴얼.pdf`와 `code/BDS/README.txt`를 참고하세요.

### 5.9 이미 설치된 다른 Python 환경을 쓸 때 (선택)

새로 설치하지 않고 기존 가상환경을 연결할 수 있습니다.

```bash
export BDS_PYTHON=/경로/.venv/bin/python        # Qwen·서버용 Python
export BDS_CV_PYTHON=/경로/.venv_cv/bin/python  # (CV용 환경을 따로 만든 경우만)
bash BDS/start_server.sh
```

## 6. 사용 방법

<p align="center">
  <img src="assets/demo_input.jpg" width="32%" alt="투수·관절 관측"/>
  <img src="assets/demo_graph.jpg" width="32%" alt="손목 간격·움직임 그래프"/>
  <img src="assets/demo_result.jpg" width="32%" alt="판정 결과와 근거"/>
</p>

1. **영상 넣기:** 영상 파일을 올리거나 브라우저 카메라로 녹화합니다.
2. **조건 고르기:**
   - 분석 구간(시작·끝 초)
   - 촬영 방식(중계 화면 / 직접 촬영)
   - 주자 유무, 투구 자세(모름 / 세트 / 와인드업)
   - 모델(v11 / v10 / 시험용)
3. **판정 시작:** 영상 확인 → 투수·관절 추정 → 동작 측정 → 근거 장면 → 판정 순서로 진행 상황이 표시됩니다.
4. **결과 확인:**
   - 판정 등급(보크 / 의심 / 정상)과 보크 점수
   - 조항 후보(B01·B13), B07 규칙 결과
   - 근거 장면, 손목 간격·움직임 그래프
   - 음성 알림
5. **재분석:** 같은 영상은 저장된 관절 좌표를 다시 써서 검출을 반복하지 않고 판정만 다시 할 수 있습니다.

## 7. 모델과 가중치

| 모델 설정 (`code/BDS/bds_platform/models/`) | 입력 | 어댑터 |
|---|---|---|
| `C3_key10_b01_evidence_v10` (v10) | 사진 10장 + 발 사진 + 움직임 그래프 + 측정값 | `C3_key10_motion_v7/adapter` |
| `C3_key10_motion_sequence_v11` (기본값) | v10 입력 + 손 모음 이후 시간순 사진 최대 24장, B01·B13 질의 | `C3_key10_motion_v7/adapter` |
| `demo_mock` | 화면·흐름 점검용 (모델 없음, 판정 아님) | – |

- **포함된 가중치:** 저장소에는 **C3_key10 LoRA 어댑터**(`adapter_model.safetensors`, 약 30MB)가 들어 있습니다.
- **처음 실행할 때 내려받는 것:** 기본 모델 `Qwen/Qwen3-VL-8B-Instruct`(revision 고정), BaseballCV 검출기, RTMPose ONNX는 처음 실행할 때 자동으로 받습니다.
- **v11 성능 수치와의 관계:** 3.3의 v11 결과(29/31)는 시간순 입력에 맞춰 **다시 학습한 어댑터**의 결과입니다. 이 저장소의 `C3_key10_motion_sequence_v11` 설정은 C3_key10 어댑터에 시간순 입력을 더한 구성이며, 재학습 어댑터 가중치는 포함하지 않았습니다.

## 8. 학습 코드와 데이터

### 학습 (`training/`)
- 본학습3의 학습 파이프라인 코드입니다. 실행 순서는 `training/실행순서.txt`에 있습니다.
- **학습 설정:**
  - 3 epoch, batch 1 × 누적 4, 학습률 5e-5, AdamW cosine, warmup 0.1, weight decay 0.01, seed 20261125
  - 정답 JSON 부분에서만 손실 계산 (balk 토큰 가중 0.5, 스튜디오 표본 가중 0.35)
- **체크포인트 선택:** 직접 검토한 MLB 검증 11개의 손실이 가장 낮은 것을 골랐습니다.
- **필요한 입력:** 학습 168개 / 검증 41개 입력 묶음과 관측 캐시가 따로 필요합니다(저장소 미포함).

### 데이터 (`data/`) — 자세한 내용은 [`data/README.md`](data/README.md)

| 출처 | 개수 | 저장소 포함 |
|---|---:|---|
| AI Hub 「스포츠 영상 데이터(야구)」 스튜디오 재현 | 45 | 목록·라벨만 (원본은 AI Hub 신청) |
| 직접 검토한 MLB 중계 영상 | 64 | 목록·라벨·경기/이벤트 ID만 (MLB 저작물) |
| 추가 정상 MLB | 100 | 목록·라벨만 |
| 팀 직접 촬영 영상 (B01·B13·B07 재현, 정상) | 9 | ✅ 원본 포함 (`data/self_recorded/`) |

입력 예시(`data/examples/`)는 웹 플랫폼이 실제로 만든 측정값 JSON·프롬프트·판정 기록입니다.

| 예시 | 결과 |
|---|---|
| mlb_003 | p_balk 0.94 → 보크, B01 0.99 |
| 직접 촬영 보크7.MOV | Qwen 0.04(정상) → B07 규칙으로 보크 |

## 9. 시연 영상

`demo/`의 영상은 팀원이 직접 촬영한 보크 재현 영상을 플랫폼에서 분석한 화면 녹화입니다(자막 포함).

| 파일 | 내용 | 길이 |
|---|---|---:|
| [`보크B1_장수인_자막.mp4`](demo/보크B1_장수인_자막.mp4) | B01 투구 중단 | 47초 |
| [`보크B1_김석민_자막.mp4`](demo/보크B1_김석민_자막.mp4) | B01 투구 중단 | 58초 |
| [`보크B13_장수인_자막.mp4`](demo/보크B13_장수인_자막.mp4) | B13 정지 없는 투구 | 39초 |
| [`보크B7_장수인_자막.mp4`](demo/보크B7_장수인_자막.mp4) | B07 투수판 미접촉 | 49초 |

## 10. 문서

| 문서 | 파일 |
|---|---|
| 최종 상세설계 및 구현 보고서 | [`docs/3조_최종상세설계및구현보고서.pdf`](docs/3조_최종상세설계및구현보고서.pdf) |
| 최종 발표자료 | [`docs/3조_최종발표.pdf`](docs/3조_최종발표.pdf) · [슬라이드별 설명](docs/3조_최종발표_슬라이드별_설명.md) |
| 설치 및 사용 매뉴얼 | [`docs/BDS_설치및사용매뉴얼.pdf`](docs/BDS_설치및사용매뉴얼.pdf) (docx 원본 포함) |
| 코드 설명서 | [`docs/BDS_최종구현_코드설명서.pdf`](docs/BDS_최종구현_코드설명서.pdf) · [함수·클래스 찾아보기](docs/함수_클래스_찾아보기.tsv) |
| 소프트웨어 등록 문서 | [`docs/BDS_소프트웨어등록문서.pdf`](docs/BDS_소프트웨어등록문서.pdf) (hwp·hwpx 원본 포함) |

### 사용한 사전학습 모델·라이브러리
- Qwen3-VL-8B-Instruct, PyTorch, Transformers, PEFT, bitsandbytes, ONNX Runtime GPU
- RTMPose (rtmlib), BaseballCV, Ultralytics YOLO, ByteTrack
- 각 라이선스는 해당 배포처를 따릅니다. Ultralytics는 AGPL-3.0입니다.

> 본 시스템의 결과는 판정 참고 자료이며, 최종 판정은 심판의 권한입니다.
