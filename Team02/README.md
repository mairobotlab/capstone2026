# 물류센터 멀티로봇 WES 최적화

캡스톤 디자인 팀 **404 Context Not Found**의 프로젝트입니다.

**물류센터의 재고·작업 상태 불일치 상황에서 멀티로봇 작업 검증 및 동적 재계획을 위한 WES 최적화**를 연구합니다. 실제 주문 데이터로 만든 창고 시뮬레이션에서 WES 정책을 설계·학습·검증하고, 그 개념을 소형 차량 3대로 실물 시연합니다.

## 폴더

| 폴더 | 내용 | 자세히 |
| --- | --- | --- |
| [`simulation/`](simulation/) | Webots 창고 시뮬레이터, Mock WMS, WES 정책(헝가리안·CEM 배정, 지나가며 읽기, 동적 직접 출고, 확인 생략), 실험 설계·결과, 원본 데이터셋 | [simulation/README.md](simulation/README.md) |
| [`demonstration/`](demonstration/) | 실물 데모: 천장 RealSense D455로 PiCar 2대와 로봇청소기를 추적하고, A* 주행과 작업 배정, 작업자·창고 관리 화면, 현장 불일치 모사 | [demonstration/README.md](demonstration/README.md) |

## 핵심 결과

최종 WES(헝가리안 배정 + 지나가며 읽기 + 동적 직접 출고 + 확인 생략)는 예약 날짜 25일에서 팀 기본 WES 대비 처리량을 로봇 4~14대 기준 약 +7~15% 높였고, 전 실험에서 오출고는 0이었습니다. 수치와 조건은 [공급 정책 WES 정리](simulation/webots/docs/supply_handoff.md)에 있습니다.

## 빠른 시작

```powershell
# 시뮬레이션: Webots R2025a, Python 3.11
cd simulation\webots
python -m unittest discover -s tests -v
python tools/gen_world.py --date 2023-03-09 --duration 3600 --seed 42   # 이후 Webots에서 worlds/warehouse.wbt 열기

# 실물 데모: Python 3.9+, RealSense D455
cd demonstration\picar
python calib.py      # 카메라를 옮겼을 때만
python main.py       # 차량 없이는 --sim
```

## 데이터와 라이선스

- 주문 데이터: [Order Picking Dataset from a Warehouse of a Footwear Manufacturing Company](https://doi.org/10.17632/pf2w725pw3.1) (CC BY 4.0)
- Webots 질감: Webots 프로젝트(Apache 2.0)
- `demonstration/picar`: MIT License, 별도 저장소 `github.com/graviny/picar`
