# Raspberry Pi 4 / 5 혼용 추가 검토 — 2026-11-06

사용자는 Pi4와 Pi5가 섞여 있다고 확인했다. 후속 답변의 Pi5×2/Pi4×1은 “일 것 같다”는 잠정 수량이며 HEAD/CHEST/ABDOMEN 배정, RAM/revision, 냉각장치 제품·케이스·전원선은 미확인이다. 방열판/팬 사용은 확인됐다. 이하 Pi4는 기존 설계의 **Pi4 Model B**, Pi5는 일반 **Pi5 SBC** 도면을 대상으로 한다. 실물 라벨로 이 식별을 최종 확인해야 한다. 후속 질문에서 라이다3대 모두 RPLIDAR C1이라고 별도로 확정했다.

**결론:** 두 모델의 주 장착구멍 패턴은 같으므로 보스 좌표를 바꿀 이유는 아직 없다. 그러나 Pi5를 Pi4 형상 그대로 간섭검사하는 것은 유효하지 않다. Pi5의 카메라포트·포트배치·냉각·전원 요구를 반영해야 한다. 가장 직접적으로 영향을 받는 출력부품은 **HEAD_upper_base, CHEST_upper_base, ABDOMEN_upper_base**이다. H/A/C 배정이 아직 없어도 각 상판에서 Pi4와 Pi5 두 구성을 모두 검증하는 공용 설계는 가능하다. 배정 미정만을 이유로 공용설계 검토를 중단할 필요는 없지만, 냉각체·꽂힌 케이블·보드 바닥면까지 검증해야 한다. 이 조사에서 master CAD, STL, BOM 또는 상위 문서를 수정하지 않았다.

## 공식 치수도면 대조

PDF3종을 다운로드하고 각1페이지를 PNG로 렌더하여 시각 대조했다. 열람한 공식 제품페이지는 기구PDF를 직접 연결했으며 공식 Pi5 STEP/솔리드 CAD를 이 조사에서 확보하지 못했다; 다음 CAD 수정 때 도면을 완전한 전자부품 형상으로 취급해서는 안 된다. 원문과 렌더는 `pi-mixed/`에 보관했다.

| 항목 | Pi4 Model B | Pi5 | CAD상 의미 |
|---|---:|---:|---|
| PCB 평면 크기 | 85 × 56 | 85 × 56 | 기존 보드 평면 배치 유지 가능성 있음 |
| 주 장착홀 중심 간격 | 58 × 49 | 58 × 49 | 기존 M2.5 출력 보스의 XY 패턴을 공통으로 사용 가능 |
| 주 장착홀 | 4개, Ø2.7 | 4개, Ø2.7 | 기존 M2.5 체결과 명목상 대응. 나사머리·보스 접촉면까지 검증한 것은 아님 |
| 기준 코너의 홀 중심-보드 가장자리 | 3.5 | 3.5 | 같은 보드 좌표 변환 사용 가능 |
| USB-C 중심의 보드 왼쪽 가장자리로부터 거리 | 7.7 | 11.2 | 전원 커넥터가3.5 이동; 기존 전원선 경로 재검증 |
| micro-HDMI 중심의 같은 기준 거리 | 22.5, 36.0 | 25.8, 39.2 | Pi4는7.7+14.8,+13.5로 도면 치수를 합산. 서비스 접근 재검증 |
| USB 스택 중심의 보드 아래 가장자리로부터 거리 | 9, 27 | 29.1, 47 | 두 USB 스택 위치가 달라 기존 USB 플러그 예약공간 재사용 불가 |
| Ethernet 중심의 같은 기준 거리 | 45.75 | 10.2 | USB와 Ethernet 배치가 바뀜 |
| 카메라 연결 | 전용 CSI 15핀 | CAM/DISP0·1 각각22핀 mini | 리본·루트·커넥터 접근 공간 변경 |
| 냉각체 고정 | 실제 냉각체에 따라 다름 | 주 체결홀과 별개인 Ø3 냉각체용 구멍2개 표시 | Ø3을 주 PCB 체결홀로 혼동하지 말 것 |

치수 출처: [Pi4 공식 기구도](https://datasheets.raspberrypi.com/rpi4/raspberry-pi-4-mechanical-drawing.pdf), [Pi5 최신 공식 기구도](https://pip.raspberrypi.com/documents/RP-008347-DS-1-raspberry-pi-5-mechanical-drawing.pdf). 카메라포트 출처: [Raspberry Pi 공식 카메라 연결 문서](https://www.raspberrypi.com/documentation/accessories/camera-software.html).

Pi5 도면 자체는 치수가 근사 참고치이고 제조자료로 사용하지 말며 모든 부품이 표현되지 않았다고 명시한다. 따라서 위 표는 실물 체결·주변소자·공차 검증을 대체하지 않는다. 이는 새 승인 절차가 아니라 자료 자체의 정확도 한계다. Pi4 도면은 PCB 두께를 치수로 주지 않으며, 현 CAD의1.6은 기존 주석상 모델링 여유값이다. Pi5에도 그 값을 실측값으로 넘겨서는 안 된다.

## 현재 CAD에서 확인한 구체적 영향

`hardware/cad/model-index.json`의 세 모듈은 모두 `*_Pi4_PCB_REF`, `*_Pi4_USB_STACKS_REF`, `*_Pi4_ETHERNET_REF`, `*_Pi4_GPIO_REF`, `*_Pi4_POWER_HDMI_REF`로 구성된다. Pi5·냉각판·팬 형상이 없다. HEAD의 현재 상태를 `pi-mixed/existing-pi-cad-reference.json`으로 추출했다. CHEST/ABDOMEN은 각각 X축150/300 이동한 같은 배치다.

- **상판의 Pi 보스:** `*_upper_base`의6mm 높이, 반지름2.5 출력 보스 및 M2.5×12 체결이다. HEAD의 보스 중심은 X58.5/116.5, Y43.5/92.5로58×49에 대응한다. 보드 아래면Z74, 가정 두께1.6으로 위면Z75.6이다. Pi5의 바닥 소자·냉각체 클립 돌출·M2.5 나사머리 간섭을 검증해야 하며, 동일 홀 패턴만으로 이 Z구조까지 합격시킬 수 없다.
- **USB 예약공간의 명확한 누락:** 현재 `HEAD_Pi_USB_PLUG_ACCESS`는 X8~31.8, Y60~98, Z76~98이다. 현재 보드 방향을 유지하면 공식 도면 좌표를 HEAD 좌표로 옮기는 평면 변환은 `X=120−u`, `Y=96−v`다. Pi4 USB 중심Y는87/69이고, Pi5 USB 중심Y는66.9/**49**가 된다. 따라서 Pi5의 Y49 USB 포트는 현 USB 예약공간 밖이다. 이는 기존 예약공간이 Pi5용 검증이 아니라는 구체적 증거이며, 곧바로 상판과 충돌한다는 뜻은 아니다. 해당 USB 플러그·선 외형을 넣은 후 충돌 여부를 계산해야 한다.
- **전원/HDMI:** 현 `*_Pi4_POWER_HDMI_REF`는 합쳐진 직육면체 여유형상이며 `HEAD_Pi_USBC_BEND`는 X72~109,Y98~108,Z74~92다. Pi5 커넥터 위치·선의 실제 출구·플러그 길이로 다시 구성해야 한다.
- **CSI 리본:** `HEAD_CSI_ROUTE` X28.5~31.5,Y32~98,Z93~96 및 `HEAD_CSI_RISE` X28.5~31.5,Y32~47,Z76~93은 일반 예약공간일 뿐 실제 케이블 모델이 아니다. Pi5에서 쓸 CAM/DISP0/1 선택·새 리본 폭·커넥터 잠금레버·냉각체와의 간섭을 반영해야 한다. 카메라 브래킷은 상판에 통합되어 있어 경로 변경이 필요하면 `*_upper_base`도 영향받는다.
- **현재 검증 결과의 한계:** `hardware/cad/verification/connector-keepouts.json`의 충돌0은 기존 예약공간에 대한 결과다. Pi5, 팬, 바뀐USB 위치, 실제 케이블을 검증한 결과로 재사용하면 안 된다.
- **다른 출력물:** 이번 Pi 자료만으로 `*_lower_L/R`, motor cap, hook, gate, lidar plate를 바꿔야 한다는 근거는 찾지 못했다. 향후 Pi/전원/리본 배치 변경이 이 부품들과 간섭하면 변경 범위가 넓어질 수 있다. Pi 변경만으로 전부 재출력을 지시하지 않는다.

## B0176와 주문 리본

[Arducam 정확 B0176 가이드](https://docs.arducam.com/Raspberry-Pi-Camera/Motorized-Focus-Camera/Quick-Start-Guide/OV5647-Motorized-Focus-Camera/)는 B0176를 **15핀, bottom-contact, OV5647**로 식별하며 Pi5용 초점제어 절차도 제공한다. 따라서 B0176 자체가 Pi5와 원천적으로 호환되지 않는다는 결론은 잘못이다. Pi4와 Pi5의 autofocus tuning 경로는 다르며, 문서에는 Pi4 `vc4`, Pi5 `pisp` 구분과 `ov5647,vcm` 설정이 있다. 실제 OS와 드라이버에서 영상/자동초점 동작시험은 아직 하지 않았다.

[Raspberry Pi 공식 연결 문서](https://www.raspberrypi.com/documentation/accessories/camera-software.html)에 따르면 Pi4까지는 표준15핀 포트를, Pi5는22핀 mini포트를 사용한다. 따라서 **주문20cm 리본이 표준15↔15 케이블이면 Pi5에 직접 꽂을 수 없다.** 주문명만으로 케이블 끝단 핀수를 최종 식별하지 않았으므로 확인 항목으로 남긴다. 앞선 정확 판매페이지의 B0176 동봉15cm FFC도 Pi A/B용이며 Pi5용 변환 케이블 동봉 근거는 없었다.

Pi5에 B0176를 연결하는 각 위치에는 적절한 **카메라용15↔22 Standard–Mini 케이블**이 필요하다. [공식 Camera Cable](https://www.raspberrypi.com/products/camera-cable/)은200/300/500mm 길이를 제공하지만, 현재 실제 리본 경로·굽힘·서비스 루프가 없으므로 특정 길이의 충분함은 아직 확정하지 않는다. 같은15↔22라는 이유만으로 임의 디스플레이용 배선이나 다른 핀배열의 FFC를 선정하지 않는다. 카메라3개 모두 각각 Pi에 연결한다면 필요한 변환 케이블 수는 Pi5 대수와 같으며, 현재 그 대수가 미확인이다.

## 냉각체와 전원

[공식 Active Cooler 기구도](https://datasheets.raspberrypi.com/cooling/raspberry-pi-active-cooler-mechanical-drawing.pdf)의 외형 치수는 **63.50 × 42.50 × 13.70**이다.13.70은 그림상 상단부터 아래 클립 끝까지의 전체 높이로, 이를 PCB 위 높이라고 곧바로 더하면 안 된다. 제품 설치위치·PCB 접촉면·하부 클립 돌출·흡입/배출 공간을 별도로 배치해야 한다. [제품 설명](https://www.raspberrypi.com/products/active-cooler/)은 Pi5 전용이며 스프링 push-pin으로 장착하고 Pi5의4핀 팬 헤더에서 전원을 공급한다고 명시한다. 이 쿨러는 보유품으로 확인된 것이 아니라 공식 비교 기준이다. Pi4의 현재 냉각체 종류도 미확인이다.

공식 카메라 설치 문서는 Active Cooler가 설치되면 Pi5 카메라포트 접근이 어려울 수 있어 리본을 먼저 연결하는 순서를 제안한다. 상판에 기판을 체결한 상태에서도 잠금레버 접근·탈착이 가능한지 검토해야 한다. 현재 CAD의 냉각 형상 부재 때문에 흡입/배출·주변 케이블 간섭·열부하 검증은 미완료다. [Pi5 제품 설명](https://www.raspberrypi.com/products/raspberry-pi-5/)은 능동냉각 시 최상의 성능을 내며 Pi4 전용 케이스에는 맞지 않는다고 명시한다. MASCOT은 자체 개방 상판이므로 그 설명만으로 MASCOT 상판의 충돌을 단정하지 않는다.

전원은 [공식 하드웨어 문서](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#power-supply)에서 Pi4 권장3A, Pi5 권장5A를 제시한다. Pi5는5V/3A 양질의 공급으로 부팅 가능하지만 USB와 팬 헤더가 공유하는 주변기기 예산이600mA로 제한된다. 적절한5V/5A USB-PD 공급을 감지하면1.6A로 늘어난다. 따라서 향후 구매할 UBEC에 단순히“5A”라고 적혀 있다는 사실만으로 USB-C PD 인식·전압강하·Pi5+USB라이다+팬의 부하 적합성을 확인했다고 볼 수 없다. 펌웨어의 전류값 설정 변경이 실제 전원 능력을 늘리지는 않는다.

현 CAD의 `HEAD_UBEC5A_0`는50×17×10 Hobbywing30607000 하우징 가정이며 전선/전류/열 검증이 미완료라고 명시되어 있다. 사용자는 UBEC 미보유를 확인했다. Pi 혼용에 맞는 전원 모듈·커넥터·선규격이 정해지면 해당 상판의 고정·케이블 공간도 함께 대조해야 한다. 라이다 모델은 C1으로 확정됐지만, 실제 USB 어댑터·팬·카메라를 포함한 전류예산과 전원 경로 적합성은 아직 검증하지 않았다.

## 사용자 확인으로 남는 항목

1. 잠정 수량 Pi5×2/Pi4×1의 실물 대조, H/A/C 배정, 실물의 정확한 보드명·revision.
2. 각 보드의 냉각체/팬/케이스 보유 상태와 정확 제품명. 없다면 향후 선택할 냉각 구성.
3. 주문20cm 리본의 양쪽 끝 핀수/제품 링크, Pi5용15↔22 카메라 케이블 보유 여부.
4. 예정 UBEC 및 Pi 전원 연결방식·케이블. 실부하 시험에서 저전압, USB 리셋, 자동초점과 영상 유지, 냉각 상태 확인.
5. 라이다는 C1×3 확인 완료. 실제 케이블·어댑터·전류 예산은 별도로 확인한다.

## 자료 이력과 검증 범위

- PDF3종은 직접 다운로드·렌더·시각검사했다. Pi5 제품페이지가 연결하는 최신 PIP PDF도 추가 확보했고, `datasheets.raspberrypi.com` 버전과의 해시 비교 결과는 sources manifest에 기록한다.
- Raspberry Pi 카메라/전원 HTML은 검색·웹 열람 도구로 본문을 읽었다. 직접 shell HTML 다운로드는403이어서 로컬 원문이 확보됐다고 표시하지 않는다.
- Arducam 이전 URL은 리디렉션 페이지다. 내용 판단에는 최종 B0176 가이드 URL을 사용했다.
- 로컬 CAD는 index·source·기존 검증파일을 읽고 현재 좌표를 추출했다. Pi5 새 solid 생성·CAD collision 재계산·실물조립·실제 운전시험을 수행한 것은 아니다.
