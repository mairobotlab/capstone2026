# MASCOT Raspberry Pi 4 실물 배포 & Sim2Real 테스트 가이드

이 문서는 **(1) 라이다(RPLIDAR C1)와 카메라(Arducam B0176)만 연결한 1단계 벤치 테스트**, **(2) 휴대폰/노트북 핫스팟 실시간 모니터링 및 수동 제어**, **(3) 로봇 3대 완성 시 microSD 플래싱·복제 및 전신 운용**까지 전체 절차를 정리한다.

---

## 0. 준비물 및 네트워크 설계 (`fleet.env`)

- **보드 / OS**: Raspberry Pi 4 Model B + microSD 32 GB (A1/A2) + **Ubuntu Server 22.04.5 LTS (64-bit, arm64)**
  - ROS 2 Humble이 `apt` 바이너리로 공식 지원되는 OS이므로 Ubuntu 22.04 Server 64-bit을 사용한다.
- **네트워크 고정 IP** ([`fleet.env`](fleet.env) 기본값 — iPhone 핫스팟 대역 `172.20.10.0/28` 호환):
  - Laptop: `172.20.10.10`
  - HEAD: `172.20.10.11` (`mascot-head.local`) — 시간 서버(chrony) + 미션 + 웹 콘솔(`:8080`)
  - CHEST: `172.20.10.12` (`mascot-chest.local`)
  - ABDOMEN: `172.20.10.13` (`mascot-abdomen.local`)
- **Wi-Fi 비밀번호 설정 (절대 git 커밋 금지)**:
  ```bash
  cp software/ros2/pi/wifi.env.example software/ros2/pi/wifi.env
  nano software/ros2/pi/wifi.env   # WIFI1_PSK(핫스팟), WIFI2_PSK(공유기) 입력
  ```
  `fleet.env`의 `WIFI1_SSID`(예: 아이폰 이름을 영문 ASCII `mascot-hotspot`으로 설정)와 `WIFI2_SSID`도 본인 환경에 맞게 수정한다.

---

## 1. SD 카드 플래싱 & Headless 첫 부팅 (모니터·키보드 불필요)

### 1-1. Ubuntu 22.04 Server 64-bit 굽기
- **방법 A — Raspberry Pi Imager (GUI, 추천)**
  1. `CHOOSE DEVICE`: **Raspberry Pi 4**
  2. `CHOOSE OS`: **Other general-purpose OS → Ubuntu → Ubuntu Server 22.04.5 LTS (64-bit)**
  3. `CHOOSE STORAGE`: microSD 선택 → **OS Customisation은 "No"(건너뛰기)** 클릭 후 Write (아래 `prepare_sd.sh`가 네트워크/SSH/오버레이를 일괄 작성함).
- **방법 B — Linux CLI (`xzcat` + `dd`)**
  ```bash
  lsblk   # SD 카드 장치명 확인 (예: /dev/sdb — 절대 OS 디스크 지정 금지!)
  xzcat ubuntu-22.04.5-preinstalled-server-arm64+raspi.img.xz | sudo dd of=/dev/sdX bs=4M status=progress conv=fsync
  sync
  ```

### 1-2. 부팅 파티션 자동 설정 (`prepare_sd.sh`)
굽기가 끝나면 microSD를 PC에 다시 꽂아 `system-boot` 파티션이 마운트된 경로(보통 `/media/$USER/system-boot`)를 확인하고 실행한다:

```bash
software/ros2/pi/prepare_sd.sh head /media/$USER/system-boot
```

이 스크립트가 SD 카드에 자동으로 기록하는 항목:
- `network-config`: 핫스팟/공유기 자동 접속 + 고정 보조 IP(`172.20.10.11/28`) + `KR` 5 GHz 규제 도메인
- `user-data`: 호스트명 `mascot-head`, `Asia/Seoul` 시간대, `mascot` 계정(PC의 SSH 공개키 등록 + 초기 비밀번호 `mascot`), `avahi-daemon`(mDNS `.local`) 활성화
- `config.txt`: `i2c_arm`, `i2c_vc`(B0176 전동 초점용 `/dev/i2c-10`), `camera_auto_detect=0` + `dtoverlay=ov5647`, `vc4-kms-v3d`, `rotary-encoder` × 2, `pwm-2chan`(하드웨어 서보 PWM)

### 1-3. Pi 4 첫 부팅 및 ROS 2 설치 (`setup_pi.sh`)
1. iPhone **개인용 핫스팟 화면을 열어둔 상태**에서 노트북을 먼저 연결한 뒤 Pi 전원을 켠다 (첫 cloud-init 부팅은 약 1~2분 소요).
2. SSH 접속:
   ```bash
   ssh mascot@172.20.10.11      # 또는 ssh mascot@mascot-head.local
   ```
3. 저장소를 클론(또는 PC에서 `deploy_pi.sh`로 전송)한 뒤 **벤치 모드(`--bench`)**로 설치한다:
   ```bash
   git clone <REPO_URL> ~/MASCOT
   cd ~/MASCOT
   # PC에서 wifi.env를 복사: scp software/ros2/pi/wifi.env mascot@172.20.10.11:~/MASCOT/software/ros2/pi/
   software/ros2/pi/setup_pi.sh head --bench
   sudo reboot
   ```
   - `--bench` 옵션은 부팅 서비스(`mascot-robot.service`)의 기본 `MODE=bench`로 설정해, **모터·엔코더·IMU가 아직 없어도** 부팅 즉시 라이다 + 카메라 + 객체인식 + 웹 콘솔(`:8080`)이 자동 실행되게 한다.
   - `setup_pi.sh`는 RPLIDAR C1 USB 어댑터(CP210x `10c4:ea60`)에 `/dev/rplidar` udev 심볼릭 링크도 등록한다.

---

## 2. Phase 1: 라이다 + 카메라만 연결한 실시간 테스트

### 2-1. 물리 연결 & OS 레벨 사전 점검 (SSH)
1. **RPLIDAR C1**을 Pi 4 USB 포트에 연결:
   ```bash
   ls -l /dev/rplidar /dev/ttyUSB*
   ```
2. **Arducam B0176 (OV5647)** FFC 리본 케이블을 Pi 4 CSI 포트에 연결(파란 테이프가 이더넷/USB 쪽) 후 확인:
   ```bash
   # 카메라 인식 확인 (ov5647 표시되어야 함)
   ros2 run camera_ros camera_node --ros-args -p width:=1280 -p height:=960 -p sensor_mode:=1296:972 -p format:=RGB888
   # 별도 터미널에서 Arducam B0176 전동 초점(VCM 0x0c) 확인:
   ros2 run mascot_robot focus --probe
   ```

### 2-2. 벤치 스택 실행 (수동 또는 systemd 서비스)
부팅 시 `mascot-robot.service`가 자동 실행되지만, 터미널에서 로그를 보며 테스트할 때는 서비스를 잠시 멈추고 직접 띄운다:
```bash
sudo systemctl stop mascot-robot.service
ros2 launch mascot_robot sensors_bench.launch.py robot:=head bench_lean_deg:=0.0
```
- 책상 위에 평평하게 올려둔 경우 `bench_lean_deg:=0.0`, 출력된 차체 스키드 위에 올린 경우 `bench_lean_deg:=0.818`.
- `sensors_bench.launch.py`가 띄우는 노드:
  - `robot_driver (gpio:=fake, hold_at_ready:=false)`: 정적 TF + 정지 상태 `/head/odom`·`/head/imu`
  - `sllidar_node` + `scan_adapter`: 실제 RPLIDAR C1 → `/head/scan` (**RELIABLE QoS**, 500 bins from `-π`)
  - `camera_ros`: 실제 Arducam B0176 (캘리브레이션 전에는 `ov5647_nominal_1280x960.yaml` 자동 폴백)
  - `objects`: 실시간 LiDAR + 카메라 박스/타워 융합
  - `operator_web`: `http://172.20.10.11:8080` 실시간 웹 콘솔

### 2-3. 단계별 센서 & Sim2Real 검증 테스트

1. **전동 초점 맞추기 (Arducam B0176)** — 30~60 cm 앞에 텍스트/체커보드/AprilTag를 두고 실행:
   ```bash
   ros2 run mascot_robot focus --auto --robot head
   # 수동 조절도 가능: ros2 run mascot_robot focus --set 520
   ```
   (웹 콘솔의 `Focus (B0176)` 슬라이더로도 실시간 영상을 보며 맞출 수 있다.)

2. **통합 센서·인식·속도 진단 (`sensor_test`)**:
   ```bash
   ros2 run mascot_robot sensor_test --robot head --stage all --duration 5 --save-dir ~/bench_out
   ```
   확인 항목:
   - **`hw`**: `scan_raw` 레이아웃(`sllidar_ros2` 실제 `angle_min`/`increment`), `scan` RELIABLE 500-bin 10 Hz, `camera_info` & `image_raw` 10 Hz / `bgr8` / 선명도 / 프레임 지연, **Pi 4 실측 추론 시간** (`boxes 0.5x`, `tags full/300px`).
   - **`lidar`**: 전(`0°`)/좌(`+90°`)/우(`-90°`)/후(`±180°`) 최근접 거리 출력 → 정면에 손을 대고 `nearest.bearing_deg`를 읽어 `config/calibration/head.yaml`의 `laser_yaw_deg`를 맞춘다. 또한 50 mm 폭 박스 후보 검출 목록을 출력하므로 실제 1·2·3단 박스/타워를 0.5 m, 1.0 m, 1.5 m에 놓고 C1 스캔면 기울기(`lidar_cone_deg`)로 1단 박스(110 mm)가 보이는지 확인한다.
   - **`vision`**: 실제 컬러 박스(빨강/노랑/파랑)·타워(초록)·AprilTag 36h11(ID 10/20) 검출 결과 출력 + `~/bench_out/head_vision_annotated.jpg` 저장.
   - **`hsv`**: 화면 중앙 사각형의 실측 `H(0~360°), S, V`를 `mascot_perception.boxes.CLASSES`와 비교 → **실내 조명 아래 실제 박스 색상이 시뮬레이션 HSV 창 안에 들어오는지** 즉시 확인한다.

3. **Preflight (센서 전용 모드)**:
   ```bash
   ros2 run mascot_mission preflight --ros-args -p members:=[head] -p sensors_only:=true
   ```

4. **Pi 4 연산 벤치마크 (카메라 + 2D 미션 의사결정 시간 실측)**:
   ```bash
   python3 ~/MASCOT/software/ros2/pi/pi_bench.py --worlds 2
   ```

5. **카메라 내부 파라미터 & 마운트 캘리브레이션** (벤치 테스트 통과 후):
   - 노트북에서 체커보드 캘리브레이션:
     ```bash
     source software/ros2/pi/laptop.env
     ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 image:=/head/camera/image_raw camera:=/head/camera
     ```
     저장된 `ost.yaml`을 Pi의 `~/calibration/head_camera.yaml`에 복사하고 `mascot_robot/config/calibration/head.yaml`의 `camera_info_url`에 `file:///home/mascot/calibration/head_camera.yaml`을 기입한다.
   - 마운트 기울기(roll/pitch) 캘리브레이션: 바닥 0.3~0.5 m 앞에 AprilTag 36h11을 평평하게 놓고:
     ```bash
     ros2 run mascot_skills calibrate --ros-args -p robot:=head -p what:=camera -p floor_tag:=0 -p floor_tag_m:=0.10
     ```

---

## 3. 핫스팟 연결: 휴대폰 & 노트북 실시간 모니터링 + 수동 제어

### 3-1. 휴대폰(iPhone/Android) & 노트북 웹 콘솔 (앱 설치 불필요)
핫스팟에 Pi와 노트북이 연결된 상태에서, **핫스팟을 연 휴대폰 자체 브라우저(Safari/Chrome)** 또는 **노트북 브라우저**에서 연다:

- `http://172.20.10.11:8080` (또는 `http://mascot-head.local:8080`)

제공 기능:
1. **실시간 카메라 스트림 (MJPEG, ~60–120 KB/s)**:
   - raw 37 MB/s를 Wi-Fi로 쏘지 않고 Pi에서 640×480 JPEG로 압축해 핫스팟이 막히지 않는다.
   - `Overlay: ON/OFF` 토글로 실시간 박스/타워/AprilTag 검출 오버레이 확인(수동 주행 시 `OFF`로 하면 지연이 최소).
   - Arducam B0176 감지 시 하단 `Focus (B0176)` 슬라이더로 실시간 초점 조절.
2. **실시간 2D LiDAR & Occupancy Map 캔버스**:
   - 전/좌/우/후 최소 거리 배지 + 360° 스캔 포인트 + 감지된 박스(빨/노/파)/타워(초록) 표시.
   - `Map` 탭으로 전환하면 미션 실행 중 `/mission/map` 실시간 표시.
3. **텔레메트리 & 상태**:
   - 로봇별 `ONLINE`/`READY`, Odom, IMU Pitch/Roll, Hook/Gate 각도, 센서 Hz(LiDAR/Cam/IMU).
4. **안전 수동 제어 (`Monitor` → `Manual`)**:
   - 페이지 열람 시 기본 **`MONITOR` 읽기 전용** (실수 터치로 움직이지 않음).
   - `Manual` 전환 후 대상(`HEAD`, `CHEST`, `ABDOMEN`, 또는 3대 동시 `TRAIN`) 선택.
   - **Dead-Man 안전장치**: 터치 조이스틱 / D-pad / 노트북 키보드 `W A S D`·화살표 모두 **누르고 있는 동안만 구동**, 손을 떼거나 창 포커스가 벗어나거나 Wi-Fi가 0.35초 끊기면 서버가 즉시 정지(`0, 0`).
   - 기본 속도 상한 `0.12 m/s`, `0.50 rad/s` (부드러운 가감속 램프 적용), 게이트(`0°/90°`)·후크(`0°/75°`) 버튼, 상단 고정 빨간 **`E-STOP`** (키보드 `Space` — `/train/stop` + 전 로봇 0속도 즉시 전송).
5. **미션 제어 & 이벤트 로그**:
   - `Start Mission`(`/mission/start`), `Stop Mission`(`/train/stop`), `Resume Train`(`/train/resume`) 및 실시간 `/mission/event` 로그.

### 3-2. 노트북 ROS 2 CLI / RViz2 연동 (선택)
```bash
software/ros2/pi/laptop.sh              # 최초 1회 (chrony가 HEAD 시계 추종 + cyclonedds.xml 생성)
source software/ros2/pi/laptop.env      # 매 터미널
ros2 topic list
```

---

## 4. 실제 로봇 3대 완성 시 SD 카드 배포 & 마스터 클로닝 전략

3대(`head`, `chest`, `abdomen`)마다 ROS 2와 `sllidar_ros2`를 처음부터 3번 빌드하면 1시간 이상 걸린다. **HEAD 1대를 완벽히 세팅한 뒤 SD 이미지를 복제하고 신원만 5초 만에 바꾸는 방식**이 가장 빠르고 안전하다.

### 방법 A: 마스터 SD 복제 + `--identity` 전환 (추천)
1. `head` Pi에서 설치·빌드·벤치 테스트를 마친 뒤 정상 종료(`sudo poweroff`)하고 microSD를 PC에 꽂는다.
2. PC에서 마스터 이미지 추출 (또는 SD 카드 2개에 순차 복제):
   ```bash
   # 백업 (장치명 /dev/sdX 반드시 lsblk로 재확인!)
   sudo dd if=/dev/sdX bs=4M status=progress | gzip > mascot_master_pi4.img.gz

   # CHEST용 새 microSD에 쓰기 (ABDOMEN도 반복)
   gzip -dc mascot_master_pi4.img.gz | sudo dd of=/dev/sdY bs=4M status=progress conv=fsync
   sync
   ```
3. **CHEST** 카드를 꽂아 부팅(초기에는 `172.20.10.11`로 올라오므로 HEAD는 꺼둔 상태에서 1대씩 진행!) → SSH 접속 후 **한 줄 실행**:
   ```bash
   software/ros2/pi/setup_pi.sh chest --identity
   sudo reboot
   ```
   - 호스트명 `mascot-chest`, SSH 호스트 키 재발급, 고정 IP `172.20.10.12`, chrony 클라이언트(HEAD 추종), `/etc/mascot/robot.env` (`ROBOT=chest`)가 한 번에 바뀐다.
4. **ABDOMEN** 카드도 동일하게 부팅 후:
   ```bash
   software/ros2/pi/setup_pi.sh abdomen --identity
   sudo reboot
   ```
5. 이제 HEAD + CHEST + ABDOMEN 3대를 동시에 켜면 각자 `.11`, `.12`, `.13`으로 자동 접속해 CycloneDDS로 서로 발견한다.

### 방법 B: 3장을 처음부터 개별 플래싱
각 SD 카드에 Ubuntu 22.04를 굽고 PC에서 `prepare_sd.sh head|chest|abdomen /media/$USER/system-boot` → 각 Pi에서 `setup_pi.sh head|chest|abdomen` 실행.

---

## 5. 일상 개발: PC에서 Pi로 빠른 코드 배포 (`deploy_pi.sh`)

시뮬레이터에서 코드를 고친 뒤 Pi에 바로 반영해 테스트할 때:
```bash
# 단일 Pi (벤치 모드 유지)
software/ros2/pi/deploy_pi.sh head --build --restart

# 3대 동시 배포 + 미션 모드 전환
software/ros2/pi/deploy_pi.sh all --mode mission --build --restart
```

---

## 6. Phase 2: 전신 조립 완료 후 운용 체크리스트

전장(MDD3A, N20 엔코더, A076-B 서보, GY-521 IMU, ADS1115 ADC)까지 모두 연결되면:
1. [`../README.md#bring-up-calibration-mascot_robotconfigrobotyaml`](../README.md) 순서대로 캘리브레이션 수행:
   - 바퀴/엔코더 방향 + `encoder_check` → 서보 펄스 폭 → IMU 방향(`i2cdetect -y 1`에서 `0x68` 확인) → 후크 포텐쇼미터(`0x48` 확인, `hook_bound_deg` ≤ 2.6° 검증) → `calibrate what:=gyro` → `calibrate what:=wheels` → `calibrate what:=camera` → 각 로봇의 `mascot_robot/config/calibration/<robot>.yaml`에 저장.
2. 각 Pi의 `/etc/mascot/robot.env`에서 미션 모드 활성화:
   ```bash
   MODE=mission
   SETS=1          # count-free v3 미션 (0이면 미션 노드 미실행, 수동/스킬 테스트 전용)
   M2=true         # 분리·결합 사용 시 true, 고정 3대 결합체 M1은 false
   WEB=true
   ```
   수정 후 `sudo systemctl restart mascot-robot.service`.
3. 노트북에서 최종 사전 점검:
   ```bash
   source software/ros2/pi/laptop.env
   ros2 run mascot_mission preflight
   ```
4. `PREFLIGHT OK` 확인 후 휴대폰/노트북 웹 콘솔(`http://172.20.10.11:8080`)의 **Start Mission** 클릭 (또는 `ros2 topic pub --once /mission/start std_msgs/msg/Empty {}`).
