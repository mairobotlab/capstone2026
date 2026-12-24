# 실물 데모: 멀티로봇 창고 WES

시뮬레이션(`../simulation`)에서 만든 WES 개념(작업 배정, 보관·출고 흐름, 직접 출고, 현장 불일치 대응)을 **실제 소형 차량 3대**로 바닥 위에서 보여주는 데모입니다. 코드는 [`picar/`](picar/)에 있습니다.

> `picar/`는 별도 Git 저장소(`github.com/graviny/picar`)입니다. 이 폴더에서 수정한 내용은 `picar/` 안에서 따로 커밋합니다.

![실물 시험 화면](picar/figure/realtest.png)

## 구성

```text
         천장의 RealSense D455 (컬러 + 깊이)
                    │  USB3
                    ▼
     노트북 main.py ── 위치 추정 · 장애물 지도 · A* · 경로 추종 · 작업 배정(WES)
        │  WebSocket            │  miIO (같은 Wi-Fi)        │  HTTP :8080
        ▼                       ▼                           ▼
   PiCar-B2, PiCar-4WD      샤오미 로봇청소기            작업자 폰 화면 / 창고 관리 화면
   (Raspberry Pi 서버)       (vacuum_control 재사용)       (Pi의 물리 버튼도 연결 가능)
```

| 차량 | 구동 | 표식 | 비고 |
| --- | --- | --- | --- |
| `B2` | 앞바퀴 조향 + 뒷바퀴 구동(Ackermann) | AprilTag 36h11 #422 | 제자리 회전 불가, 최소 회전 반경 0.35 m |
| `4WD` | 좌우 바퀴 속도 차(차동) | ArUco 4x4 #1 | 제자리 회전 가능 |
| `VAC` | 차동(청소기 수동 모드) | ArUco 4x4 #0 | 최대 0.1 m/s, 출발 시 준비 시간 약 6초 |

- **좌표계:** 바닥 ArUco 4x4 태그 4개(10~13번)로 정합니다. 13번 중심이 원점, 12번 방향이 +x, 단위는 m이고 축척은 깊이로 계산합니다.
- **창고 배치(바닥 위):** 아래쪽 = 입고 물건, 왼쪽 = 로봇 대기 위치, 가운데 세로줄 = 보관 칸 `S1~S3`(x = 1.6 m), 오른쪽 세로줄 = 출고 칸 `O1~O3`(x = 2.8 m).
- **물건 인식:** 깊이 장애물 지도의 덩어리와 진한 색·어두운·밝은 색 점으로 바닥 위 상자를 찾습니다. 물품 ID를 카메라로 읽지는 않습니다.

## 동작 흐름

1. 상자를 입고장에 놓고 `t` 키(또는 폰의 **입고 등록**)를 누르면 카메라가 새 물건을 찾습니다.
2. WES가 쉬는 로봇에 작업을 배정합니다. `eta`는 예상 이동 시간 합이 최소인 배정, `random`은 비교용 무작위 배정입니다. 예상 속도는 주행하면서 실측값으로 계속 고칩니다.
3. 로봇이 물건 앞까지 A* 경로로 가서 적재(`load_s`초 대기 또는 작업자 버튼)를 하고, 목적지 칸 옆에 내려놓습니다.
4. 흐름(`--flow`)에 따라 다음 작업이 생깁니다.

| `--flow` | 동작 |
| --- | --- |
| `store` (기본) | 입고 → 보관 칸. 보관 `store_wait_s`초 뒤 출고 칸으로 |
| `order` | 입고 `store_wait_s`초 뒤 주문 생성, 그때 보관 상자를 출고 |
| `crossdock` | `order` + 동적 직접 출고. 주문이 이미 있으면 보관을 건너뛰고, 운반 중에도 목적지를 출고 칸으로 바꿈(직접 출고 시간이 보관 경유의 `xdock_margin`배보다 작을 때만) |

로봇끼리는 경로를 서로 피하고, `deadlock_s`초 이상 막히면 경로를 다시 계산하거나 한 대가 후진해 비켜 줍니다. 전진 명령 중 움직이지 않으면 조금 후진한 뒤 재계획합니다. 태그가 `lost_timeout_s`초 넘게 안 보이면 그 차는 멈춥니다.

## 준비물

- Windows 노트북, Python 3.9 이상
- Intel RealSense D455 (USB3 권장, USB2면 해상도·프레임이 자동으로 낮아짐), 바닥 전체가 보이게 천장에 고정
- 바닥 태그 4장([`picar/tag/`](picar/tag/)의 `floor_4x4_10~13.png`), 각 차량 위 태그
- PiCar-B2·PiCar-4WD: Raspberry Pi에서 WebSocket 차량 서버(포트 8765)가 돌고 있어야 함. **서버 코드는 이 저장소에 없습니다.**
- 로봇청소기: 노트북과 같은 Wi-Fi, miIO 토큰

설치:

```powershell
cd demonstration\picar
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r vacuum_control\requirements-navigation.txt pyyaml websockets
```

`requirements-navigation.txt`에 numpy, opencv-python, pyrealsense2, 청소기 제어 의존성이 들어 있습니다. 청소기를 쓰지 않아도 같은 명령으로 설치하면 됩니다.

## 실행 순서

명령은 `demonstration\picar` 폴더에서 실행합니다.

### 1. 설정 확인

[`picar/config.yaml`](picar/config.yaml)에서 각 차량의 `url`(PiCar 서버 주소), `ip`(청소기), 태그 번호·높이, 대기 위치(`home`)를 현장에 맞게 고칩니다. 청소기 토큰은 파일에 쓰지 말고 실행할 때 입력하거나 환경 변수 `VACUUM_TOKEN`으로 줍니다.

### 2. 바닥 보정 (카메라를 옮겼을 때만)

```powershell
python calib.py
```

바닥 태그 4개가 보이는 상태에서 실행하면 깊이로 바닥 평면을 맞추고 카메라 자세와 픽셀→바닥 변환을 `calib.npz`에 저장합니다. 출력의 평면 잔차(mm)와 태그 중심 좌표로 결과를 확인합니다.

### 3. 데모 실행

```powershell
python main.py                       # 실제 차량
python main.py --sim                 # 차량 없이: 가상 로봇이 실제 카메라 영상·장애물 지도 위를 주행
python main.py --flow crossdock      # 직접 출고 흐름
python main.py --confirm button      # 적재·하역을 작업자 버튼으로 확인
python main.py --test                # 직접 출고 비교 데모(crossdock + 운반 중 주문)
```

`--sim`도 카메라는 필요합니다. 카메라와 차량이 모두 없을 때는 아래 [시험](#시험)만 돌릴 수 있습니다.

| 인자 | 뜻 |
| --- | --- |
| `--config` | 설정 파일(기본 `config.yaml`) |
| `--sim` | 차량 대신 운동 모델로 가상 주행 |
| `--policy eta\|random` | 배정 방식(기본 `tasks.policy`) |
| `--flow store\|order\|crossdock` | 작업 흐름(기본 `tasks.flow`) |
| `--confirm timer\|button` | 적재·하역 확인 방식(기본 `tasks.confirm`) |
| `--goal NAME:x,y` | 클릭 대신 목표점 지정(여러 번 가능) |
| `--headless`, `--frames N`, `--snapshot 파일`, `--tasks N` | 화면 없이 실행, N프레임 뒤 종료, 마지막 화면 저장, N프레임에 `t` 자동 입력(시험용) |

### 4. 키보드 (카메라 창)

| 키 | 동작 |
| --- | --- |
| `1` `2` `3` | 클릭할 차 선택 |
| 마우스 클릭 | 선택한 차의 목표점 |
| `space` | 전체 정지 / 다시 시작 |
| `t` | 새 입고 물건 등록 → 자동 배정 |
| `l` / `Enter` | 선택한 차의 적재·하역 완료 |
| `o` / `a` `s` `d` `f` | 출고 트럭 출발(출고 칸 전체 / O1~O4만 비움) |
| `p` | 배정 방식 전환 `eta` ↔ `random` |
| `5`~`0` | 처음 찾은 상자 1~6번을 새 입고로 다시 등록 |
| `h` | 모두 대기 위치로 |
| `m` | 선택한 차 수동 조종(`w`/`s` 속도, `a`/`d` 조향, `x` 정지) |
| `c` | 목표 지우기 |
| `q` | 종료 |

## 작업자·관리 화면

실행하면 콘솔에 주소가 나옵니다(포트 `tasks.hmi_port`, 기본 8080, `0`이면 끔).

| 주소 | 용도 |
| --- | --- |
| `http://<노트북 IP>:8080/` | 작업자 폰: 로봇별 상태, **적재 완료/하역 완료**, 입고 등록, 트럭 출발, 전체 정지 |
| `/?robot=B2` | 차량에 붙인 태블릿용 한 대 전체 화면 |
| `/warehouse` | 창고 관리 화면: 보관·출고 칸, 예약 목적지, 로봇 위치·경로, 운반 중 물품, 최근 이벤트 |

Raspberry Pi에 버튼과 LED를 달면 [`gpio_button.py`](picar/gpio_button.py)가 폰 버튼과 같은 역할을 합니다.

```bash
python3 gpio_button.py --hmi http://<노트북 IP>:8080 --robot B2
```

### 현장 불일치 실험 (관리 화면 단축키)

실제 창고에서 기록과 현장이 어긋나는 상황을 **실험 데이터로 모사**합니다. WES 기록은 바꾸지 않고, 로봇이 그 칸에 도착했을 때 "현장 확인" 결과로 보고합니다. 실제 상자를 치우거나 센서로 물품 ID를 읽는 기능은 아닙니다.

| 키 | 모사하는 상황 | 로봇 도착 시 처리 |
| --- | --- | --- |
| `Z` | 입고 물품 소실 | `missing`으로 보고, 예약 해제, 작업 종료, 대기 위치 복귀. 작업자 화면에 빨간 알림 |
| `X` | 같은 라인 안에서 두 물품 위치가 바뀜 | 두 물품의 위치 기록 정정, 기존 픽업 취소, 1초 뒤 실제 물품 앞의 로봇에 출고를 우선 배정 |
| `C` | 출고된 것으로 기록된 상자가 현장에 남음 | 출고 칸은 WES에서 비지만 실물은 남아 있음 |
| `V` | 같은 라인의 빈 자리로 물품이 옮겨짐 | 옮겨진 위치에서 확인 |

자세한 규칙은 [`picar/WMS.md`](picar/WMS.md)에 있습니다. 실험 상태는 서버를 다시 시작하면 초기화됩니다.

## 결과 기록

`runtime/wes_log.csv`에 배정 방식별 작업 기록(이동 거리, 시간 등)이 쌓여 `eta`와 `random`을 비교할 수 있습니다. `runtime/`은 Git에 올리지 않습니다.

## 파일

| 파일 | 역할 |
| --- | --- |
| `main.py` | 메인 루프: 카메라 → 위치 → 장애물 지도 → 배정 → 경로 → 명령, 화면·키 처리 |
| `config.yaml` | 카메라, 바닥 태그, 차량, 지도, 작업, 제어 설정 (주석에 실측 근거) |
| `calib.py` | 바닥 보정 → `calib.npz` |
| `camera.py` | RealSense 컬러·깊이 정렬 |
| `localization.py` | ArUco/AprilTag 검출, 태그 높이·오프셋 보정, 지수 평활 |
| `obstacle_map.py` | 깊이 → 점유 격자(5 cm), 여러 프레임 누적, 로봇 몸 제외 |
| `planner.py` | A* + 경로 평활 |
| `controller.py` | 경로 추종(Ackermann pure pursuit, 차동 회전 후 직진), `--sim` 운동 모델 |
| `tasks.py` | 바닥 물건 찾기, 배정(`eta`/`random`), 물건 앞 정지 위치 |
| `picar_client.py` | PiCar WebSocket 클라이언트, 청소기 클라이언트, 가상 차량 |
| `hmi.py`, `warehouse.html` | 작업자 화면·창고 관리 화면 서버(표준 라이브러리만 사용) |
| `warehouse_state.py`, `warehouse_simulation.py` | 관리 화면용 상태, 현장 불일치 실험(Z/X/C/V) |
| `gpio_button.py` | Pi 물리 버튼·LED |
| `vacuum_control/` | 샤오미 청소기 단독 제어와 D455 주행 도구. [자체 README](picar/vacuum_control/README.md) |
| `tag/` | 인쇄용 태그 이미지 |
| `tests/` | 하드웨어 없는 창고 상태·화면 시험 |

## 시험

카메라·차량 없이 서버와 창고 상태 연동을 확인합니다. JS 시험은 Node.js가 필요합니다.

```powershell
python -m unittest discover -s tests -v
node tests/test_warehouse.js
node tests/test_worker_missing.js
```

청소기 도구 시험은 `vacuum_control` 폴더에서 `python -m unittest discover -s tests -q`로 돌립니다.

## 한계

- 물품 식별은 카메라로 하지 않습니다. 재고는 WES의 작업 기록이고, 불일치는 단축키로 모사합니다.
- 바닥 공간이 약 3.6 × 2.5 m라 보관·출고 칸이 각 3개뿐입니다. 처리량 비교는 시뮬레이션에서 합니다.
- PiCar 차량 서버 코드는 이 저장소에 없습니다.
