제출본 안내 (2026-12-18)
처음 사용하는 경우 상위 01_최종구현코드 폴더에서 bash install.sh → bash start.sh 순서로 실행합니다.
사용자 조작은 02_설치및사용매뉴얼의 최신 문서를 따릅니다. 아래 내용은 개발 환경 참고 설명입니다.
최대 입력 토큰은 16,000이며, 아래 2026-12-15 공유본 설명을 계승했습니다.
압축 해제 경로는 상위 제출 패키지의 설치 및 사용 매뉴얼을 우선합니다.

BDS 팀원 공유용 실행 코드 · 2026-12-15
===================================

이 ZIP 하나를 전달하면 됩니다. 이전 패치 ZIP을 순서대로 적용할 필요가 없는 전체 실행 코드입니다.
기준: 2026-12-14 v11 손 모음 이후 시간순 입력 수정본. 기존 C3_key10 LoRA 가중치 포함.
새 시간순 입력에 맞춰 추가 학습한 어댑터가 아니라, 기존 어댑터에 입력과 프롬프트를 바꾼 버전입니다.

1. 포함 범위
------------
- bds_platform/: 웹 화면, 업로드/촬영, 서버, CV 실행, 관절 측정, 이미지 선택, Qwen 판정, 결과 설명
- BDS_Lab_CInput_20261206/: 플랫폼이 실제로 가져다 쓰는 공통 관측/측정/Qwen 코드와 추론 설정
- bds_platform/models/C3_key10_motion_v7/adapter/: C3_key10 어댑터 및 함께 저장된 토크나이저 파일
- 모델 설정: 최신 v11, 비교용 v10, 화면 점검용 demo_mock
- 설치/실행/검사 스크립트, 코드 안내, 최신 변경 설명, 회귀 테스트 및 파일 SHA256 목록

MLB/스튜디오 학습 영상, 라벨링 원본, 과거 학습 결과, 실습실의 기존 jobs/관절 캐시는 포함하지 않았습니다.
이번 묶음은 현재 웹 판정 프로그램 공유용이며 본학습1/2/3 전체 실험을 재학습하는 데이터 패키지는 아닙니다.

Qwen 기본 8B 모델, BaseballCV 검출기, RTMPose ONNX, 일반 사람 검출기는 ZIP에 포함하지 않았습니다.
설치된 C3 어댑터와 달리 이 대형 사전학습 가중치들은 기존 코드가 처음 사용할 때 인터넷으로 받습니다.
이미 같은 사용자 계정의 캐시에 있으면 재사용합니다. 최초 설치·모델 준비에는 네트워크와 충분한 디스크 공간이 필요합니다.
모델 다운로드 주소와 Qwen 고정 revision은 CODE_GUIDE.txt 및 원본 코드에 있습니다.

2. 새 Ubuntu / RTX 4090 컴퓨터에서 시작
---------------------------------------
NVIDIA 드라이버가 설치돼 있고 nvidia-smi에서 GPU가 보여야 합니다.
이 구성은 Python 3.12 + PyTorch 2.7.1 CUDA 12.8 + ONNX Runtime GPU 1.22.0을 사용합니다.
운영체제 CUDA 표시와 실제 Python 패키지 CUDA 버전을 혼동하지 마세요.

ZIP을 원하는 폴더에 둔 후 터미널에서:

  python3 -m zipfile -e "3조_코드설명서_20243298_장수인_20213061_김석민.zip" .
  cd "3조_코드설명서_20243298_장수인_20213061_김석민/01_최종구현코드/BDS"
  python3 verify_package.py

uv가 이미 있으면 바로 다음 설치 단계로 갑니다. 없으면 사용자 계정에 설치합니다:

  curl -LsSf https://astral.sh/uv/install.sh -o /tmp/bds-uv-install.sh
  sh /tmp/bds-uv-install.sh
  export PATH="$HOME/.local/bin:$PATH"

설치 및 실행:

  bash install_ubuntu.sh
  bash start_server.sh

브라우저: http://127.0.0.1:8000
설치는 공유 폴더 안의 .venv에만 수행하며 기존 BDS_Lab4090 환경을 변경하지 않습니다.
서버 기본 모델은 '시간순 동작 추가 · B01·B13'입니다.
다른 서버가 8000 포트를 사용한다면 기존 서버를 종료하거나 bds_platform/config.json의 port를 바꿉니다.
FFmpeg가 설치돼 있으면 영상 변환에 사용하며 없으면 기존 OpenCV 경로를 사용합니다.

선택 검사:

  .venv/bin/python check_install.py --gpu
  .venv/bin/python check_install.py --cv-forward
  .venv/bin/python run_checks.py

--cv-forward는 검출기와 자세 모델을 내려받고 실제 합성 이미지 GPU 추론까지 검사합니다.
--gpu만으로는 ONNX가 실제 CUDA 추론에 성공했다고 결론내리지 않습니다.
Node.js는 화면 코드 테스트에만 필요하며 서버 실행에는 필요하지 않습니다.

3. 이미 실행되던 실습실 환경 사용
---------------------------------
기존 환경이 동작한다면 새로 설치하지 않고 아래처럼 연결할 수 있습니다.
경로는 실제 가상환경 위치에 맞게 바꿉니다.

  cd ~/shared_dir/bds/BDS_team_share_20261215
  export BDS_PYTHON=/home/gpu/shared_dir/bds/BDS_Lab4090/.venv/bin/python

기존에 CV용 별도 가상환경을 만들었다면 이것도 설정합니다:

  export BDS_CV_PYTHON=/home/gpu/shared_dir/bds/BDS_Lab_CInput_20261206/.venv_cv_cu128/bin/python

그 폴더가 없다면 위 BDS_CV_PYTHON 줄은 실행하지 않습니다.
기존 Qwen/CV 환경이 서로 달랐다면 BDS_CV_PYTHON 지정이 중요합니다.

  bash start_server.sh

코드 및 work 경로는 공유 폴더 기준 상대 경로여서 /home/gpu가 아닌 사용자 계정에서도 사용할 수 있습니다.
기존 서버나 Cloudflare 설정을 이 패키지가 자동으로 변경하지 않습니다.
이 ZIP에는 공개 접속 주소나 Cloudflare 자격 증명이 없습니다.

4. 영상 판정과 관절 재사용
---------------------------
새 영상: 업로드/촬영 → 방송 영상 또는 직접 촬영 선택 → 주자·자세 조건 → 판정 시작.
직접 촬영에서는 일반 사람 검출기로 투수를 선택하고 공·글러브·판도 관측합니다.
조건은 실제 장면에 맞게 선택합니다. 화면 점검용 mock은 실제 보크 판정 모델이 아닙니다.

기존 관절을 재사용하려면 이전 서버의 jobs/<작업ID>/ 폴더 전체를
새 공유본 bds_platform/jobs/<작업ID>/에 복사해야 합니다.
서버를 종료한 상태에서 서로 다른 작업ID 폴더를 복사하고, 같은 이름이 있으면 덮어쓰지 않습니다.
최소한 준비 영상(data/media/clip.mp4), cv_cache/clip/observations.jsonl, status.json,
캐시 재사용 확인 파일(packets/clip/C_complete.json 또는 reuse_receipt.json)이 필요하므로 전체 폴더 복사를 권합니다.
현재 ZIP에 해당 기록은 없습니다. 실습실 PC에서 별도로 가져와야 합니다.

복사 후 서버 실행 → 새로고침 → 모델 v11 선택 → 과거 기록 열기 → '관절 재사용 분석'.
영상/관절의 해시, 프레임 수, 시간·해상도 일치를 확인하고 CV를 재실행하지 않습니다.
추가 사진 추출, 측정, Qwen 판단만 다시 하며 이전 결과는 유지합니다.
오래된 기록은 터미널에서 확인할 수 있습니다:

  cd bds_platform
  python3 reanalyze_cached.py --list
  python3 reanalyze_cached.py --job 작업ID

v10과 비교할 때:

  python3 reanalyze_cached.py --job 작업ID --model C3_key10_b01_evidence_v10

5. 최신 동작
------------
- 기본 입력: 주요 투수 사진10 + 발 확대1 + 움직임 그래프1 + 측정값/규칙.
- v11 추가: 손 모음 약 0.3초 전부터 동일 연속 장면의 끝까지 시간순 사진 최대24.
  손 모음 → 첫 움직임 → 재정지 → 재시작 → 마지막 투구/후속 동작을 함께 검토합니다.
  24장은 모든 연속 프레임이 아니라 주요 순간과 사이 구간을 선택한 사진입니다.
- 정지 후보는 전체 관절 프레임의 몸통·팔·다리 움직임을 함께 사용하며 기준은 0.2초입니다.
  이는 실험용 측정 기준으로, 공식 규칙이 정한 최소 정지 시간을 뜻하지 않습니다.
- Qwen 전체 질의에서 B01과 B13을 함께 검토합니다. 필요하면 조항별로 추가 질의합니다.
  조항별 추가 점수의 최댓값으로 전체 보크 점수를 올리지 않습니다.
- 공 미검출만으로 공을 안 던졌다고 보거나 B01로 강제하지 않습니다.
- B07은 독립 규칙 결과를 최종 판정에 반영하며 손 모음 검출과 분리돼 있습니다.
- 발밑 흰 판 관측, 손/글러브 보완, 엄격한 저동작 측정, 화면 기술 문구 숨김도 포함합니다.

6. 결과 및 검증 범위
--------------------
새 결과는 bds_platform/jobs/<작업ID>/에 쌓입니다.
status.json, decision.json, qwen_packet.json, motion_sequence.json,
qwen_input_audit.json, qwen_prompt.txt 등을 함께 보면 실제 입력을 확인할 수 있습니다.

이 공유본의 CPU 코드/캐시/입력 생성/웹 API 검증 내역은 docs/SHARE_VERIFICATION.json에 있습니다.
본 공유 작업에서 새 Ubuntu 설치, 실제 4090 Qwen 추론, 변경 입력의 정확도는 실행하지 않았습니다.
v11 입력은 기존 C3 어댑터 학습 입력과 다르므로 먼저 기존 정상/B01/B13 사례로 비교합니다.
입력 이미지·최대 3회 질의가 늘어나 메모리와 시간이 증가할 수 있습니다.
이전에 보고한 본학습 정확도를 v11 성능이라고 인용하면 안 됩니다.

설치 관련 참고:
https://docs.astral.sh/uv/getting-started/installation/
https://pypi.org/pypi/rtmlib/0.0.16/json
