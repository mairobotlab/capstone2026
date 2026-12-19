# MuJoCo 영상 노트 (mj_video.py, 11-29)

V3_DESIGN_KO.md 5절의 영상: MuJoCo 시행의 상태 기록에서 고품질 영상을 다시 그린다. 물리는 다시 돌리지 않는다. 기록된
qpos를 그 시행의 모델에 다시 넣고 그린다.

## 1. 만들 영상 다섯 개와 명령

저장소 루트에서, python은 하나씩 (`py1.sh` 잠금):

```bash
P="bash research/v2_20261123/v3/mj/py1.sh /home/leesg17/miniconda3/envs/mascot/bin/python research/v2_20261123/v3/mj/mj_video.py"
# MASCOT 1/2/3세트: 상태 기록 접두어 + 그 시행의 보관 폴더 (node*.log, 학습 팔이면 staged_*.npz)
$P <STATE_DIR>/state_<seed> --events <trial folder> --title 'MASCOT · learned policy' --out research/v2_20261123/v3/mj/out/mascot_2set.mp4
# s-bot 1/2세트: 상태 기록 stem (사건은 기록 안에 있다)
$P <sbot runs>/<stem> --title 's-bot · learned policy' --out research/v2_20261123/v3/mj/out/sbot_2set.mp4
```

- GPU가 비어 있으면 `--gl egl` (다른 쪽 사용 < 2 GB일 때만, `nvidia-smi`로 확인). 기본은 osmesa (CPU).
- `--speed` 기본 10 (모의 10초 = 영상 1초): 2000 s 임무 = 영상 200 s (3:20).
- `--png T OUT.png` (여러 번): 그 시각의 한 장만. `--t0/--t1`: 일부 구간만. `--lang ko`: 한국어 글자.
- `--selftest`: 사슬, 구성 이름, 로봇 순서 (3세트), s-bot 가구 종류 복원, 자막 대기열, 선 교차, 글자 배치 검사.

### MASCOT 시행에 필요한 설정 (v3 MuJoCo 실행기)

- `MASCOT_STATE_LOG=<dir>`: 상태 기록 (`state_<seed>.json` + `.f32`, 20 Hz).
- `MASCOT_KEEP_TRIALS=1`: 이게 없으면 **성공한 시행의 폴더 (node*.log)가 지워진다**
  (`software/ros2/src/mascot_sim/mascot_sim/trials.py` `_run_one`). 그러면 자막은 결과 .jsonl의 도킹, 구성 결정,
  하역 시각, 마지막 사건뿐이고, 상자 발견 시각이 없어 "발견" 수와 흐리게 그리기가 꺼진다.
  v2 실행기 `p9b/mj_arms.sh`는 이 변수를 `unset`한다. v3 실행기에서는 켜야 한다.
- `TMPDIR`를 `runs/` 아래로 (시행 폴더가 그 아래에 생긴다; /tmp에 두지 않는다).
- 학습 팔의 운반 결정 자막은 시행 폴더의 `staged_<head>.npz` (`bridge_v2.Staged.save`)에서 읽는다
  (`MASCOT_STAGED_LOG`를 따로 주면 그 폴더도 `--events`에 넣는다).

## 2. 화면

- 1920×1080, 30 fps, H.264 (libx264 crf 18, yuv420p). 왼쪽 1360 px 경기장 (바로 위에서 전체), 오른쪽 560 px 패널,
  아래 120 px 자막 띠 (경기장 밖).
- 색: 초록은 목표뿐 (`mascot_sim.PALETTE` tower). 상자/물체는 단계/종류 1, 2, 3 = 빨강, 노랑, 파랑. 로봇은 세트별
  (1 회청, 2 보라, 3 갈색), 가구는 회색. s-bot의 S6 색 (목표 파랑, 물체 초록/빨강/노랑)은 이 규칙으로 다시 칠한다.
- 목표 구역 (전달 반경)은 연한 초록 원판 + 초록 테. 벽 밖으로 나가는 부분은 지운다 (s-bot 반경 2 m).
- 글자: 상자 "Box T1 (short)" 등, s-bot "Object C1 (light)" / C2 (medium) / C3 (heavy). 아직 발견되지 않은 것은
  흐리게. 가구 종류 (Chair, Table, Bag, Post), 목표 ("Goal tower", s-bot "Goal light")와 배달 수, 유닛
  ("H-A docked · carrying T1", 세트 2·3은 H2…, H3…; s-bot은 R1-R3 = 세트 1, R4-R6 = 세트 2).
- 패널: 임무 시계 (sim time), 배속, 배달/발견 수, 모듈별 이동/정지와 누적, 세트별 구성 시간띠와 지금 구성, 최근 사건.

## 3. 자막

| 종류 | MASCOT (mission 사건) | s-bot (상태 기록) |
|---|---|---|
| 발견 | `inspect` (box, ok) | 다시 계산 (아래 4절) |
| 적재 / 거부 | `load` OK / 그 밖 | `ACQUIRE` OK / `ACQUIRE_FAILED` ("gripped" / "grip failed") |
| 하역 / 배달 | `unload` OK | `DELIVER` OK |
| 분리 | `UNDOCK` OK | `DECOUPLED` (앞/뒤 크기로 이름 나눔) |
| 도킹 | `DOCK` OK | `COUPLED` |
| 구성 결정 (바꾸려 할 때만) | `compose` want ≠ now | 결과 줄 `decisions`의 answer ≠ now |
| 운반 결정 (학습 팔) | `staged_<head>.npz`의 alloc+carry (머리가 답했을 때; 자료 범위 밖이면 그렇다고 적음) | 기록에 없음 |
| 임무 끝 | `end` (why), 판정자가 모두 배달을 본 시각 "All N boxes delivered" | 결과 줄 ok / why (`horizon` → time limit) |

- 몰림 처리: 영상 1.5 s 안에 온 사건은 최대 3개까지 한 묶음 (한 줄씩). 묶음은 마지막 사건이 일어난 뒤에 나오고
  (미리 나오지 않음) 영상 2.5 s 이상 보인 뒤 다음 묶음으로 넘어간다 (최대 4 s). 몰리면 줄을 서서 늦게 나오며
  버리지 않는다. 각 줄에 그 사건의 모의 시각이 붙는다. 영상 끝은 남은 자막이 다 나올 때까지 마지막 상태로 늘인다.
- 지연 (10배속): 가장 늦은 묶음이 사건보다 모의 시간 MASCOT 2세트 24 s (영상 2.5 s; 시작 직후 결정·분리 6개),
  s-bot 2세트 17 s (영상 1.7 s) 늦었다. 실행할 때마다 `subtitles:` 줄에 찍힌다.
- 패널의 사건 목록은 시각순 전체 기록이고, 지금 띠에 있는 사건을 굵게 표시한다.

## 4. s-bot "발견": 기록의 found 행, 없으면 카메라 재현

- 11-29부터의 기록에는 `[t, uid, 'found', o]` 행이 있다 (STATE_LOG.md). 있으면 그것을 쓴다: 물체마다 첫 found 행의
  시각과 그 유닛 (그 시각의 구성원)이 자막 "R1-R2 found Object C3 (heavy)"와 흐리게 그리기의 끝이다. 목표의 첫
  found 행도 자막으로 낸다 ("found Goal light"). 'heard' 행 (접촉으로 전해 들음)은 쓰지 않는다.
  - 확인 (`sbot/runs/smoke_v3_found/v2_dev_1set_w0_L0_rinf_s0`): found 행 6개 (목표 포함) = 발견 자막 6개, 시각이
    모두 같다; 구성 결정 43개에서 이름 수 차이 0. PNG `out/found_rows_0013.png`, `found_rows_0190.png`.
- 패널 오른쪽 "Modules" 줄에 출처를 적는다: "found times: logged" 또는 "found times: camera replay". 실행 출력에도
  `found times from ...`로 찍힌다.
- found 행이 없는 옛 기록 (11-27 smoke 등)만 아래 카메라 재현을 쓴다.
- 카메라 재현: s-bot 카메라 규칙 (`sbot_env._sees`)을 기록된 자세에 다시 적용한다: 매 임무 초, 각 유닛의 앞 로봇 위치에서, 물체 종류별 거리 (`sbot_v2/systems/sbot.json`
  class_range_m: 1 0.37 m, 2 0.7 m, 3 0.37 m) 안이고 장애물 벽에 가리지 않으면 (0.15 m 안은 항상) 발견.
  그보다 먼저 목표로 잡히거나 실리면 그때 발견으로 친다.
- 검증: 기록의 구성 결정마다 남은 "이름 붙은 물체 수"와 비교한다 (`found check` 출력, 매 실행).
  v3 smoke 기록 6개 (1·2세트 × H1none, H1split, Gcomp1), 결정 193개:
  - 거리 여유 0 m: 늦은 곳 15개 (최대 498 s, 중앙값 43 s), 이른 곳 0. 시선 검사를 빼도 같다.
    (예: 물체 하나가 0.384 m까지만 다가간 로봇에게 0.37 m 규칙으로 이름 붙었다.)
  - 0.015 m: 193개 모두 같다. 0.0175 m 이상: 이른 곳 5개 (최대 76 s).
  - 그래서 `SbotLog.SIGHT_TOL = 0.015` (모의기가 유닛 위치를 기록된 자세와 1.5 cm쯤 다르게 쥘 때가 있다).
    맞춘 값이므로 새 기록에서는 `found check`의 차이를 본다 (0이 아니면 자막의 발견 시각이 그만큼 어긋난다).
- (11-29: `sbot_mjrun.py`가 found/heard 행을 쓰게 되어 새 기록은 정확하다; 위 첫 항목.)

## 5. 속도 (이 PC, 11-29, 다른 작업 21개가 돌 때)

2세트, 기본 10배속, 200 s (EGL) / 100 s (osmesa) 모의 구간의 짧은 영상으로 쟀다 (그리기 + H.264 인코딩, 벽시계).

| | EGL (GPU) | osmesa (CPU) |
|---|---|---|
| MASCOT 2세트 (11-22 w0 split) | 13.1 프레임/s (0.077 s) | 2.36 프레임/s (0.42 s) |
| s-bot 2세트 (smoke Gcomp1) | 11.7 프레임/s (0.085 s) | 4.84 프레임/s (0.21 s) |
| 2000 s 임무 전체 (6000 프레임 + 끝 자막 ~75) | MASCOT ~8 분, s-bot ~9 분 | MASCOT ~43 분, s-bot ~21 분 |

- osmesa에서 MASCOT이 느린 까닭은 MuJoCo 그리기 자체다 (`mjr_render` 0.39 s/프레임; 글자와 패널은 ~0.1 s).
- 3세트는 모듈이 많아 조금 더 걸릴 것이다 (아직 기록이 없어 재지 못함).
- 기록 읽기와 분석은 몇 초 (MASCOT 2세트 1.5 s: 판정자를 행마다 돌림).

## 6. 확인한 것

- `--selftest` 통과.
- PNG를 눈으로 봄 (`out/`):
  - MASCOT 2세트, 노드 로그 (11-22 w0 split, 실패 시행): 시작 2 s, 분리 20 s, 도킹 60 s, 하역 232 s, 600 s,
    끝 1083 s (`m2_*.png`); 한국어 600 s (`m2_ko_0600.png`).
  - MASCOT 2세트, 결과 .jsonl만 (11-22 w0 mascot, 성공 시행; 폴더가 지워짐): 210 s, 1140 s (`m2j_*.png`).
    하역이 두 번 찍히던 것 (목록 892 s, 사건 896 s)을 고쳤다.
  - MASCOT 3세트: 기록이 아직 없어, 2세트 기록에 세트 2를 1.2 m 옮겨 H3 C3 A3로 붙인 가짜로 글자와 패널만 봄
    (60 s, 600 s; `m3fake_*.png`): 모듈 9줄, 시간띠 3줄, 사건 5줄이 1080 안에 들어간다.
  - s-bot 2세트 (smoke Gcomp1): 0, 66 (도킹), 400, 812 (배달 + 분리), 1700 s (끝); H1split 300 s.
  - s-bot 1세트 (smoke H1split): 4 (분리), 48 (도킹), 145 (배달), 1475 s (끝); 한국어 145 s.
  - 짧은 영상 4개 (`clip_*.mp4`, 1920×1080, 30 fps, h264, yuv420p; ffprobe)에서 프레임을 뽑아 봄.
- 고친 것: s-bot 물리 시각이 1699.9999…라 정수 초 기록 항목을 놓쳐 마지막 배달과 끝이 안 보이던 것 (반올림);
  기록 끝 뒤에 줄 선 자막이 잘리던 것 (영상 끝을 늘림); s-bot 목표 구역 (반경 2 m)이 벽 밖으로 나가던 것 (가림);
  시작 직후 몰림에서 자막이 30 s 넘게 밀리던 것 (묶음 3줄, 띠 120 px).
- EGL과 osmesa 그림은 같다 (같은 프레임 비교). 위에서 본 그림이라 그림자는 거의 보이지 않는다.

## 7. 남은 일

- v3 MuJoCo 실행기에 `MASCOT_STATE_LOG`, `MASCOT_KEEP_TRIALS=1`, `TMPDIR=runs/...` (1절). 없으면 성공한 시행의
  자막이 크게 준다.
- MASCOT 3세트: 진짜 기록으로 한 번 확인 (몸 이름 HEAD3…, `mascot_sim.world_scene`의 `r.upper()` 관례를 가정;
  `[m3.mission]` 로그). 렌더러 쪽은 세트 수에 상관없게 짰다.
- 운반 결정 자막: 형식은 `bridge_v2.Staged._note` (alloc + carry)를 따랐지만 v3 학습 팔의 진짜 기록으로는 아직
  못 봤다. 시각은 staged 기록의 t (세트의 첫 결정 = 0)에 그 세트의 첫 `compose` 사건 시각을 더한 것이다.
- s-bot 발견: 11-29부터의 기록은 found 행으로 정확하다 (4절). 옛 기록만 카메라 재현 (근사).
- 다섯 영상의 실제 렌더 (시행이 끝난 뒤). EGL이면 한 편 ~8-9 분.
