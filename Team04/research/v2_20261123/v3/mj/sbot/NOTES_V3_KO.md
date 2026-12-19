# s-bot MuJoCo v3 준비 노트 (11-29, 도움 에이전트 B)

범위: `v3/mj/sbot/` 아래만. 동결 파일 (`fastsim_v2/*.py`, `sbot_v2/*.py`, `fastsim_v2/diag/*.py`, `compose.py`)은 그대로.
시험 세계와 시험 결과는 열지 않았다. 모든 python은 `v3/mj/py1.sh`를 거쳤다. 커밋 없음.

## 1. 학습된 팔: `sbot_mjrun.py --v3 R`

- 새 인자 `--v3 R`: v3 시험이 s-bot의 L<R>을 만드는 방식 그대로다.
  - 모델 경로는 `test_v3.v3_spec('sbot', 'L<R>')`에서 받는다. 구성 head `../sbot_v2/runs/v3_comp_s<R>/head_60.pt`, 탐색 fit `v3_explore_r<R>_f{0,1,2}`, 배정 fit `v3_alloc_r<R>_f{0,1,2}`.
  - 정책은 `test_v3.guarded_base`로 만든다. 이것이 `joint_rpi.base`에 CarrySupport를 씌운다. 한계는 그 복제의 배정 기록 (`../sbot_v2/results/v3/train/a_r<R>.npz`, `support.records_of`)에서 읽는다.
  - 구성 결정은 `test_v2.Rec`로 기록한다 (답은 바뀌지 않음). 정책 틀은 `sbot_planned.SPlanned(rec, explorer, None, allocator)`로 `test_v2.one`과 같다.
  - 행에 `carry_beyond`를 남긴다. 한계를 넘어 규칙의 답을 쓴 횟수다 (`test_v3.one_counted`와 같은 값).
  - `--arm`을 주지 않으면 `L<R>`이 된다.
  - 코드를 복사하지 않고 `test_v3`의 함수를 그대로 불렀다. 그래서 시험과 갈라질 자리가 없다.
- 새 인자 `--arm named`: v3 조건별 선택 규칙이다.
  - `results/v3/sbot_named.json[<세트>,<통신>]`에서 규칙 이름을 읽는다. K2와 H1apart의 설정은 `sbot_k2_selected.json`, `sbot_apart_selected.json`의 같은 조건에서 읽는다. `test_v2.run`이 `test_v3` 아래에서 읽는 방식과 같다 (`named()`).
  - 행에 `rule` (정해진 규칙)과 `par` (그 설정)를 남긴다.
- 기존 동작은 그대로다. `--comp`와 규칙 팔은 같은 경로를 탄다. 행에 필드 `rule`, `v3`, `carry_beyond`가 더해질 뿐이다. 바꾸기 전 사본은 `runs/sbot_mjrun_pre_v3arm.py` (sha1 16c04a66)이다.
- 통신 무제한의 선택 규칙 (v3 선택 파일): 1세트 H1apart θ 0.5, 2세트 H1apart θ 1.0. 두 경우 모두 K2가 아니다.

## 2. 규칙 팔 (통신 무제한)

- `--arm named`: 위 1절.
- `--arm H1split`, `--arm H1none`: `dev_map.chooser('sbot', ...)`로 만든다 (11-27 이식 그대로, 매개변수 없음).

## 3. 일치 검사: `--fast` 대 v3 시험 코드 (개발 세계만)

- 도구: `eq_check_v3.py`.
  - `ref`는 `test_v3.v3()` 뒤에 `test_v2.one`을 부른다. 이것은 `test_v3.one_counted`다. 선택 규칙의 이름과 설정은 이 파일이 `results/v3`에서 따로 읽는다. `sbot_mjrun.named`과 독립이다.
  - `compare`는 다음을 비교한다.
    - 모든 팔: ok, t, end, why.
    - L0: 구성 결정 기록 전체 (JSON이 같은지)와 carry_beyond.
    - 규칙 팔: `results/v3/dev_map_sbot.jsonl` (선택의 근거인 개발 지도)의 같은 임무와도 비교한다.
  - `--fast` 쪽은 `fast_pred_v3.sh`를 개발 세계에 돌린 것이다. 그래서 분석에서 쓸 스크립트와 CLI 경로 자체를 시험한 셈이다.
- 범위: `layouts/v2_dev_{1,2}set.json`의 세계 0-7, env seed 0, 통신 무제한. 팔은 L0, 선택 규칙 (H1apart θ 0.5 / 1.0), H1split, H1none. 모두 64 임무다.
- **결과: 64/64 같음 (PASS)** (`runs/eq/compare.txt`).
  - L0 32 임무의 결정 기록과 carry_beyond가 모두 같다. carry_beyond는 모두 0이다.
  - 규칙 32 임무는 개발 지도와도 모두 같다.
- 파이프라인은 `FASTSIM_SENSE=b0`로 시험을 돌린다. 그래서 같은 기준을 `b0`로 세계 0-3 × 1·2세트 (32 임무)에서 다시 만들었다. 결과는 sbot `--fast` 행과 32/32 같다 (`runs/eq/compare_b0.txt`). s-bot에서 `FASTSIM_SENSE`는 결과에 영향이 없다. 이 값을 읽는 곳은 `head_train.make_env`뿐이고, s-bot은 `sbot_env.make_env`를 쓴다.
- 벽시계: `--fast` 임무 하나는 python 시작을 포함해 약 7 s다 (64 임무에 7분 47초). 기준 쪽은 한 프로세스에서 임무당 1-14 s다.
- 참고 (성능 아님, 기록만): 개발 세계 2세트에서 L0이 선택 규칙보다 느린 세계가 많다 (세계 3, 5, 7에서 3264, 3666, 3583 s 대 1350, 1727, 2041 s). MASCOT v3의 2·3세트 결과 (V2_LOG 38-39)와 같은 방향이다.

## 4. 분석 세계: `p9/worlds/v2mj_{1,2}set.json` 그대로 쓰기를 제안

- 후보는 MASCOT MuJoCo 분석 세계다. 세트 수마다 6개다 (1세트 seed 710000-710005, 2세트 720000-720005). 연기 시험용은 `v2smoke_{1,2}set.json` (710006-7, 720006-7)이다.
- **형식과 생성기가 s-bot 개발·시험 세계와 같다.**
  - s-bot은 따로 세계 파일을 갖지 않는다. 개발과 시험에서 MASCOT과 같은 `layouts/v2_{dev,test}_<n>set.json`을 쓴다 (`test_v2.layouts`, `dev_map.one`). s-bot 쪽 차이는 `sbot_env.name_robots`가 H, C, A를 R1-R3으로 바꾸는 것뿐이다.
  - v2mj 파일은 `p9/worlds_v2.py gen`이 만들었다. 이것은 `worlds._job` (= `worlds.layout`의 v2 경로: `v2_draw`의 개수와 판 범위, 층화 i mod 6, 최종 층에 대한 loadable 규칙, 다시 뽑기)으로, 개발·시험 세계와 같은 생성기다. 키 집합 19개가 개발 파일과 같다.
  - 판 크기와 상자 수는 개발 범위 안이다. 1세트는 판 6.55-8.84 × 6.23-8.07 m, 상자 5-9개. 2세트는 판 9.33-11.87 × 9.09-11.44 m, 상자 10-13개. 층 0-5를 하나씩 갖는다.
  - seed 700000대는 학습 (400000), 개발 (500000), 시험 (600000)과 겹치지 않는다.
- **s-bot 정적 점검 (`wcheck_v3.py`; 임무도 결정도 돌리지 않음).** s-bot 빠른 시뮬레이터에서 시작 상태의 참 지도 (벽, 가구, 바닥의 모든 물체)로 본다.
  - 형식과 도킹 시작.
  - 모든 물체에 그 등급에 필요한 크기 (등급 k는 로봇 k대)의 곧은 진입로가 있는지 (`sbot_env.Env.approaches`, 기술 자신의 판정).
  - 시작 위치에서 그 크기의 경로 계획 반경으로 진입로 시작점에 닿는지.
  - 목표의 놓기 거리 (release standoff + 0.15 m)에 크기 1-3이 닿는지. s-bot은 탑 둘레 공간 제약이 없다 (`release.ring` false).
  - **결과: v2mj 1세트 6/6, 2세트 6/6, smoke 4/4 결함 없음.** 기준선인 개발 세계도 1세트 96/96, 2세트 96/96 결함 없음이다 (`runs/eq/wcheck.txt`).
  - 음성 대조 (`wcheck_v3.py selftest`, 통과): 개발 세계 0의 물체 0을 닫힌 0.6 m 벽 사각형으로 둘러싸면 "object 0 (class 2): no run-in"으로 잡는다. 그래서 이 점검은 실패할 수 있다. 처음에는 판 구석에 놓아 대조하려 했는데 잡히지 않았다. 판 안쪽에서 대각선으로 들어오는 진입로가 있기 때문이다. 이것은 점검의 결함이 아니라 잘못 고른 대조였다.
  - 한계: 시작 상태만 본다. 생성기의 loadable 규칙은 MASCOT (B0의 싣기 접근)용이고 s-bot의 판정과 다르다. 개발 세계도 192/192 통과한다. 그래서 이 점검이 말하는 것은 "분석 세계가 s-bot이 개발·시험된 세계와 같은 수준으로 유효하다"까지다.
- 파일 sha256 (11-24 생성 뒤 바뀌지 않음): `v2mj_1set.json` 084b7f04b809…, `v2mj_2set.json` 8711b561b9fe…
- 결론: 새 seed는 필요 없다. v2mj 파일 그대로를 제안한다. 연기 시험은 개발 세계 0에서 했다 (아래 6절). 분석 세계에서는 아무 임무도 돌리지 않았다.

## 5. 스크립트 (`v3/mj/sbot/`)

- `fast_pred_v3.sh [WORLD_PREFIX] [LIS] [OUT]`
  - 기본: `p9/worlds/v2mj` 세계 0-5, `runs/v3_fastpred`.
  - 임무: {1, 2세트} × 세계 × {`--v3 0` (L0), `--arm named`, `--arm H1split`, `--arm H1none`}, 통신 무제한, env seed 0, `--fast`. 한 번에 python 하나다.
  - 출력: `OUT/rows.jsonl`과 `OUT/video_pick.json`. video_pick은 세트 수마다 L0 빠른 시뮬레이터 시간의 낮은 쪽 중앙값 세계다 (6개 중 3번째로 짧은 것, 같으면 세계 번호가 작은 것; V2_LOG 40).
  - 막는 것: `pipeline.done` 전에는 분석 세계를 거부한다 (개발 세계 `layouts/v2_dev`만 허용). `OUT/rows.jsonl`이 이미 있으면 거부한다.
  - 예상 시간: 48 임무 × 약 7 s ≈ 6분.
- `mj_analysis_v3.sh`
  - 인자 없이 부르면 `pipeline.done`을 확인하고 두 레인을 띄운다. 레인마다 `systemd-run --user --scope -p MemoryMax=6G --unit=sbotmj-v3-<X>-<시각> nice -n 10`이다.
  - 레인 A는 세계 0, 2, 4, 레인 B는 1, 3, 5다. 둘 다 1·2세트, 4팔이다. 각 레인은 python 하나로 24 임무를 차례로 돈다.
  - 출력: `runs/v3_analysis/{A,B}/` 아래 `rows.jsonl`, `<stem>.json`과 `.npz` (상태 기록), `lane.log`. 레인마다 따로 두어 두 프로세스가 한 rows 파일에 동시에 쓰지 않게 했다. 결정 기록이 든 행은 수십 KB라 한 번의 쓰기로 붙는다는 보장이 없다.
  - 이어 돌리기: 상태 기록 `<stem>.json`이 있으면 건너뛴다.
  - stem: `v2mj_<n>set_w<li>_{L0,named,H1split,H1none}_rinf_s0`.
  - `runs/`는 git 무시다.
  - 실행은 사용자가 MuJoCo 사전 등록 뒤에 한다.

## 6. MuJoCo 연기 시험: v3 학습된 팔 (개발 세계 0, 통신 무제한, env seed 0)

명령 (`research/fastsim_v2`에서, 위 환경 변수와 함께):

```
bash ../v2_20261123/v3/mj/py1.sh bash -c "systemd-run --user --scope -q -p MemoryMax=6G --unit=sbotmj-v3smoke-<n>-<시각> nice -n 10 \
  /home/leesg17/mascot_work/venv-learn/bin/python -B ../v2_20261123/v3/mj/sbot/sbot_mjrun.py --sets <n> --li 0 --radio inf --seed 0 \
  --v3 0 --out ../v2_20261123/v3/mj/sbot/runs/smoke_v3"
```

출력: `runs/smoke_v3/rows.jsonl`, `v2_dev_<n>set_w0_L0_rinf_s0.{json,npz}`, `s<n>.log`.

### 1세트 (06:16-06:22)
- 전달 성공, 743 s. 빠른 시뮬레이터는 같은 임무에서 1048 s다 (0.71배). 벽시계 376.5 s다. 이때 다른 python 20개가 같이 돌았다.
- carry_beyond 0, chain_order_mismatch 0, 결합 1, 분리 2, 잡기 5/5 성공 (실패 0).
- 서로 다른 유닛 로봇의 겹침 3번, 6.2 s. 바닥 물체 접촉 0 s, 로봇-벽·장애물 접촉 0 s. 상태 기록 검사 [0.0, 0.000645] m.
- 구성 결정은 43번이다 (빠른 시뮬레이터 12번). 답은 처음 세 번 (0 s 2+1, 12 s 3, 93 s 2+1) 뒤로 모두 2+1이다. 구성 변화는 빠른 시뮬레이터와 같다 (0, 19, 99 s에 2+1 → 3 → 2+1).
  - 늘어난 까닭: 258-602 s에 R1 (RR)과 R3 (R)가 번갈아 묻는다. 두 유닛이 아는 사건 묶음이 다르다 ("사라진 물체" 수 R1 3, R3 1).
  - 세트의 바람 기록 (`planned.rec`, Knowledge.want)은 만남으로 전해진다. 한 유닛이 묻고 기록하면 다른 유닛은 자기 사건과 다른 `ev`를 보고 다시 묻는다.
  - MuJoCo에서는 R1이 385 s 뒤 짧은 EXPLORE를 약 10 s마다 끝낸다 (EXPLORE OK 57번). 그래서 결정 시점이 잦고, 묻기가 빠른 시뮬레이터보다 많다.
  - 이것은 동결된 결정 층의 성질이 MuJoCo의 시각에서 드러난 것이다. 다리의 결함은 아니다. 답이 바뀌지 않으므로 고치지 않고 기록한다. 이전 연기 시험의 규칙 팔도 2세트에서 MuJoCo 쪽 묻기가 더 많았다 (H1split 56 대 42, Gcomp1 72 대 46).

### 2세트 (06:28-06:51)
- 전달 성공, 2095 s. 빠른 시뮬레이터는 1478 s다 (1.42배). 벽시계 1348 s (22.5분)다.
  - 이것은 ~10분 지침을 넘었다. 까닭은 CPU 다툼이다. 16코어에 부하 21-22 (s-bot 시험 일꾼 18개 + 다른 에이전트)였고, `nice 10`인 이 프로세스는 코어의 약 30 %만 받았다 (06:39 `ps`).
  - 1세트의 376 s도 같은 조건이다. 시험이 끝난 뒤 (부하 ≲ 2 레인)에는 2-3배 짧을 것으로 본다 (추정, 재지 않음).
- carry_beyond 0, chain_order_mismatch 0, 결합 4/4 성공, 분리 5, arrive_near 1.
- 잡기 11 성공, 2 실패. 실패 둘 다 `not there`다 (ACQUIRE NOT_FOUND: 764 s M2:R2, 1996 s M2:R1). `MjEnv._acquire`의 판정이다. 잡기 단계가 시작될 때 유닛이 물체의 실제 위치에서 0.95 m (standoff 0.5 + 0.45) 넘게 떨어져 있었거나, 물체가 이미 바닥에 없거나 다른 로봇이 쥐고 있었다는 뜻이다.
- 서로 다른 유닛 로봇의 겹침 (서로 통과) 17번, 62.5 s. 바닥 물체 접촉 12.0 s. 로봇-벽·장애물 접촉 16.8 s, 잡은 물체-벽·장애물 접촉 38.8 s. 상태 기록 검사 [0.0, 0.000671] m.
- 구성 결정 81번 (빠른 시뮬레이터 48번), 구성 바꿈 10번 (빠른 시뮬레이터 18번).
  - 처음 100 s는 같다. M1은 3 → 2+1 → 1+1+1 → 2+1, M2는 3 → 2+1.
  - 그 뒤 MuJoCo는 M2가 671 s에 1+1+1, 780 s에 2+1이다. M1은 1153-1221 s에 2+1 → 1+1+1 → 2+1 → 3이고, 1283 s에 RRR로 결합한다. 빠른 시뮬레이터는 192-1296 s에 바꿈이 더 잦다 (14번).
  - 결정 시각이 달라 경로가 갈라진다 (V2_LOG 34의 열린 위험 그대로).
- EXPLORE 208번 끝, WAIT 3, RENDEZVOUS 1.
- 바닥 물체 밀림 (상태 기록에서 잼: 바닥을 떠나기 전 처음 자리에서 2 cm 넘게 움직인 물체; 스크립트는 scratchpad의 일회용, 결과만 여기 적음): 1세트 없음. 2세트 물체 7 (등급 2)이 1006 s에 집히기 전 0.111 m 밀렸다.

### 덧붙임: 선택 규칙 팔 `--arm named` 1세트 (06:53-07:00)
- 매개변수가 있는 규칙 팔은 11-27 이식에서 MuJoCo로 확인되지 않았다 (V2_LOG 34). 그래서 분석 레인을 띄우기 전에 한 번 돌렸다.
- 규칙은 H1apart θ 0.5 (`rule`, `par`가 행에 바르게 남음)다. 전달 성공, 823 s (빠른 시뮬레이터 940 s, 0.88배), 벽시계 418 s.
- 잡기 5/5, 결합 2/2, 분리 2, chain_order_mismatch 0, 바닥 물체 접촉 0 s.
- **겹침 25번, 95.4 s.** 셋으로 흩어진 뒤 다른 유닛의 로봇끼리 서로 통과한다. 유닛 사이 회피가 없기 때문이다 (V2_LOG 34의 열린 위험).
- 구성 결정 50번 (빠른 시뮬레이터 14번).
- 2세트 named는 돌리지 않았다 (부하 아래 약 20분이고, 같은 코드 경로).

## 7. 남은 일과 열린 위험

- **남은 일**
  1. `pipeline.done`이 생기면 `bash fast_pred_v3.sh`를 돌린다 (python 1개, 약 6분). 그 결과 `runs/v3_fastpred/rows.jsonl`, `video_pick.json`이 MuJoCo 사전 등록의 예측과 영상 세계가 된다.
     - 07:03에 기다리는 단위를 띄웠다: `systemd-run --user --unit=sbotmj-v3-fastpred -p MemoryMax=4G --nice=5`. bash 고리가 60 s마다 `pipeline.done`을 보고, 생기면 `fast_pred_v3.sh`를 한 번 돈다. `pipeline.stop`이 생기면 돌지 않고 끝난다. 기다리는 동안 python은 없다.
     - 기록: `journalctl --user -u sbotmj-v3-fastpred`. 멈추기: `systemctl --user stop sbotmj-v3-fastpred`.
     - 07:03의 시험 진행은 35800/58368이었다 (05:43부터 분당 약 170 임무). 이 속도면 끝은 09:20 무렵이다 (어림).
  2. 사전 등록 뒤 사용자가 `bash mj_analysis_v3.sh`를 띄운다. 레인 A, B를 동시에 돌린다.
     - 벽시계는 부하가 없을 때 재지 않았다. 부하 아래의 값은 1세트 L0 6.3분, named 7분, 2세트 L0 22.5분이었다.
     - 시험 뒤에는 2-3배 빠를 것으로 본다. 레인 하나에 1세트 12 임무 + 2세트 12 임무라 대략 2-4시간으로 어림한다 (추정).
  3. 영상 에이전트에 넘길 것: 상태 기록은 `runs/v3_analysis/{A,B}/<stem>.{json,npz}`이고, 행에 `rule`, `par`, `v3`, `carry_beyond`가 더해졌다 (STATE_LOG.md 행 표 고침).
- **열린 위험 (고치지 않고 기록; 성능 조정 금지)**
  - 다른 유닛 로봇의 서로 통과: 1세트 L0 6.2 s, named 95.4 s, 2세트 L0 62.5 s.
  - 바닥 물체 밀림: 2세트 L0 접촉 12 s, 최대 0.111 m.
  - 잡기 실패 `not there`: 2세트 L0 2번.
  - 결정 시각 차이 때문에 MuJoCo와 빠른 시뮬레이터의 임무별 결과가 다르다 (0.71배, 1.42배, 0.88배). 구성 묻기는 MuJoCo에서 2-4배 많다 (6절의 ping-pong). 그래서 임무별 예측은 방향 판정에만 쓴다 (사전 등록에서 정할 일).
  - 분석 세계는 시작 상태만 점검했다 (4절).

## 8. 덧붙임 (11-29 07:0x, 리드 요청): 상태 기록에 물체 "found" 사건

- 왜: 영상 도구 (`v3/mj/mj_video.py`)가 s-bot 상태 기록에서 물체를 처음 찾은 시각을 알 수 없었다. 그래서 카메라 규칙을 1.5 cm 허용 오차로 다시 흉내 냈다.
- 바꾼 것 (`sbot_mjrun.py`, MjEnv; 바꾸기 전 사본 `runs/sbot_mjrun_pre_found.py`):
  - 유닛 자신의 카메라가 물체 o를 (또는 'goal'을) 그 유닛의 지식에서 처음 이름 붙이면 `[t, uid, 'found', o]`를 남긴다.
  - 만남의 지식 합치기로 처음 이름 붙은 기록을 받으면 `[t, uid, 'heard', o]`를 남긴다.
  - `_look`과 `_contacts`를 감싸 전후의 이름 붙은 집합만 읽는다. 기록은 `env.found_log`에 따로 두고 `env.log` (임무 층 기록)는 건드리지 않는다.
  - JSON을 쓸 때 `events`에 t 순으로 합친다 (안정 정렬: 두 목록 각각의 순서 유지).
  - `--fast`는 MjEnv를 쓰지 않으므로 영향이 없다. STATE_LOG.md Events 절을 고쳤다.
- 확인 (a): 1세트 L0 개발 세계 0 MuJoCo를 다시 돌렸다 (`runs/smoke_v3_found/`, `compare.txt`).
  - 행은 `code` (파일 해시 d09f4519 → 08003302)와 `wall_s`만 다르다. t 743, ok, 결정 43개 모두 같다.
  - npz의 t와 qpos는 비트 단위로 같다. timeline도 같다.
  - found/heard를 뺀 events는 이전 70줄과 같다. 새 줄은 found 6, heard 5다.
  - 목표는 0 s에 R1이 찾았다 (그때 도킹된 한 유닛이었다. 나뉜 유닛은 지식을 물려받으므로 heard 줄이 없다). 물체는 2 (12 s), 1 (189 s, R3), 0 (272 s), 3 (609 s), 4 (620 s) 순서다. 각 heard는 같은 초에 다른 유닛에 있다 (통신 무제한에서 만남은 감지 뒤 같은 초에 돈다).
- 확인 (b): 개발 세계 `--fast` 4 임무 (1세트 w0 L0, w1 named, 2세트 w0 L0, w2 H1split)는 `runs/eq/fast/rows.jsonl`과 `code`, `wall_s` 말고 같다 (`runs/eq/fast_found/rows.jsonl`).
- 기다리는 단위 `sbotmj-v3-fastpred`는 시작될 때 이 판을 읽는다. `--fast` 결과는 같으므로 문제없다.
