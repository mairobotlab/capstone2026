"""R4 assembly viewer and walkthrough: the assembly order of cad/prototypes/easy-assembly-r4/README.md as 3D steps.

Every R4 print (brep/), the purchased parts (R36J cache; the motor from the supplier STEP) and the fasteners as owned
(socket M3, cross-head pan M2.5x12, cross-head countersunk M3x8), in assembly position. Each part enters at one step
along a drawn path; sub-assemblies (roof + columns, motor + wheel, cap, gate, hook, lidar plate) are rigs staged
above their seats and lowered in. The same scene drives the viewer and the walkthrough checks:

    parts-<MODULE>.js    meshes (module-local mm) and steps for viewer/index.html
    walkthrough.json     (--walk) every drawn path swept against what is already there, the assembled state of each
                         step, tool paths at the moment each fastener is tightened (and again on the finished robot),
                         finger room for each nut placed by hand

Display and walkthrough only: the fits themselves are build_assembly_r4.py's checks.

    conda run -n mascot python hardware/cad/source/build_assembly_viewer_r4.py            # viewer data
    conda run -n mascot python hardware/cad/source/build_assembly_viewer_r4.py --walk HEAD   # walkthrough
"""
import base64
import gzip
import json
import math
import re
import sys
import time
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Trsf

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'parts/source'))
sys.path.insert(0, str(HERE.parents[1] / 'print/source'))
import cadlib as B  # noqa: E402
import build_assembly_r4 as R  # noqa: E402
from build_trials_r4 import keepers, press_gauge  # noqa: E402  (the printed small parts, as the trial pack makes them)
from prototype_c1_screw_mount import ANGLE as C1_ANGLE, HOLES as C1_HOLES, PIVOT as C1_PIVOT  # noqa: E402
from prototype_motor_can_clamp import placement, rigid  # noqa: E402
from audit_motor_supplier_surfaces import placed_motor  # noqa: E402
from step_io import read_parts  # noqa: E402

OUT = R.OUT / 'viewer'
LETTER = {'HEAD': 'H', 'CHEST': 'C', 'ABDOMEN': 'A'}
MARKERS = HERE.parents[1] / 'print/markers'

# ---------------------------------------------------------------- steps (README "조립 순서"), module letters, view
STEPS = [
    ('0', 'HCA', '준비', ['출력물의 서포트를 떼고, 서보 휠의 고무 타이어를 벗깁니다.',
                         '5 V 분기(USB-C·서보 V·G·커패시터)와 배터리 분기(XT30·퓨즈·Y)를 미리 만들되 UBEC 쪽 끝은 비워 둡니다. 서보 테스터에 5 V를 연결해 둡니다.',
                         'AprilTag 스티커(H는 ID 10, C는 ID 20)는 지붕만 있을 때 태그 판의 뒤쪽 면(+x)에 붙입니다.'],
     (1.0, 0.75, 0.55)),
    ('1a', 'HCA', '지붕 — M2.5 너트 12개', ['지붕을 뒤집어 수건 위에 놓고, 아랫면 육각 자리 12곳(Pi 4 · 라이다 판 4 · MDD3A 4)에 M2.5 너트를 엄지로 끝까지 눌러 넣습니다.'],
     (-0.55, -1.0, 1.1)),
    ('1b', 'HCA', '지붕 — 기둥 6개', ['지붕을 바로 놓고, 높이 60–70 mm·폭 70 mm 이하의 상자를 지붕 가운데(|y| < 35) 밑에 받칩니다. 기둥과 떨어진 자리입니다.',
                                 '윗면 육각 자리 6곳에 M3 너트를 넣습니다. 기둥(수나사가 위)을 아래에서 돌려 넣는 동안 너트를 위에서 눌러 둡니다. 수나사가 너트를 밀어 올립니다.',
                                 '손가락이 들어가지 않는 두 곳(배터리 칸 앞, H·C의 서보 자리 옆)은 육각렌치 끝으로 누릅니다. 배터리 칸 앞 기둥의 수나사가 너트 위로 1.6 mm보다 길면 끝에 열수축 캡을 씌웁니다.'],
     (-0.75, -1.0, 0.35)),
    ('2a', 'HCA', '하판 — 바퀴', ['바퀴 게이지(03)를 모터 축에 끼워 기어박스 앞면에 댑니다.',
                              '기어박스 앞면을 받친 채 바퀴 허브를 축에 눌러 게이지에 닿게 합니다. 모터 뒤쪽(엔코더)을 누르지 마세요.',
                              '허브(튀어나온 쪽)가 모터 쪽입니다. 거꾸로 끼우면 하판과의 틈이 1.0 → 0.5 mm가 됩니다.'],
     (-1.0, -0.45, 0.8)),
    ('2b', 'HCA', '하판 — 캡 너트', ['게이지를 뺍니다.', '모터 캡 두 개의 윗면 육각 자리에 M3 너트를 두 개씩 넣습니다.'],
     (-0.8, -0.55, 1.0)),
    ('2c', 'HCA', '하판 — 모터', ['모터를 요람에 내려놓습니다. 기어박스 앞판(바퀴 쪽)은 바퀴 쪽 턱 사이의 홈으로 갑니다.',
                              '엔코더 커넥터는 L 모터는 뒤(+x), R 모터는 앞(−x)을 향합니다(R은 L을 180° 돌린 방향). 요람은 어느 쪽으로도 들어가므로 놓기 전에 확인합니다.'],
     (-0.8, -0.65, 0.55)),
    ('2d', 'HCA', '하판 — 캡 체결', ['캡을 모터 위에 올립니다. 하판을 한 손에 수평으로 들고 엄지로 캡 위를 누른 채, 아래에서 M3×30 두 개를 2–3바퀴씩 걸어 둡니다. 너트가 들리면 엄지로 누릅니다.',
                                '그다음 번갈아 조여, 양쪽 귀가 받침에 닿으면 멈춥니다. 닿은 뒤 1/4바퀴 넘게 더 조이지 마세요.'],
     (-0.7, -0.75, -0.6)),
    ('2e', 'HCA', '하판 — 모터 선 · UBEC', ['모터 6핀 케이블을 지금 꽂습니다. 지붕을 얹은 뒤에는 커넥터에 손이 닿지 않습니다. 모터 기판의 인쇄로 모터 두 선과 엔코더 네 선을 구별해 표시합니다(선 색으로 판단하지 않음).',
                                       'UBEC: 점퍼가 5 V인지 사진을 찍고, 출력 플러그를 잘라 맨선으로 만듭니다(지붕 구멍 Ø6). 하판 R 앞쪽 바닥(x 8–58, y −96…−79)에 EVA 테이프로 붙입니다. 안쪽 긴 변을 y −79(기둥 바깥)에 맞추면 바퀴와 4 mm 떨어집니다. 무게중심을 앞으로 당기는 자리입니다.',
                                       '입력·출력 선이 페라이트 링 뒤로 200 mm 이상 되게 하고(짧으면 같은 굵기로 이어 열수축), 뒤 끝(x 58)에서 곧바로 안쪽(+y)·위로 빼 모터 R 선과 함께 묶어 둡니다.',
                                       '바퀴를 손으로 돌려 받침 벽에 닿지 않는지 봅니다(틈 1.0 mm). 모터를 배터리에 바로 이어 돌리지 않습니다.'],
     (-0.85, -1.0, 0.75)),
    ('3a', 'HA', '게이트 — 판과 힌지', ['힌지의 육각 자리 4곳에 M3 너트를 넣습니다.',
                                    '판을 아래에서 위로 밀어 올려 윗변을 힌지 턱 밑에 넣습니다. 옆에서 대면 윗변이 턱에 걸립니다.',
                                    '판 쪽에서 M3×8 접시머리 4개로 붙입니다. 볼트가 너트를 열린 쪽으로 밀어내므로 너트를 손가락으로 받치거나 열린 쪽을 테이프로 막습니다.'],
     (-1.0, 0.8, 0.55)),
    ('3b', 'HA', '게이트 — 키퍼와 휠', ['키퍼 링(14)의 마주 보는 두 육각 구멍에 M3 너트를 넣고, 링의 핀을 휠의 빈 구멍에 끼워 휠 뒤에 댑니다. 핀 덕분에 링이 돌지 않습니다.'],
     (-1.0, 0.8, 0.55)),
    ('3c', 'HA', '게이트 — 휠을 서보에', ['서보에 클램프 A를 끼우고, 서보 테스터로 서보를 1500 µs에 둡니다.',
                                    '휠의 볼트 구멍 두 개가 게이트를 약 45° 연 각도에 오는 이(齒)에 휠을 끼웁니다. 중립이 45°이면 0–90°가 중립의 ±45°입니다.',
                                    'M2×4 중심 나사(서보 동봉)를 조입니다. 아직 힌지가 없어 드라이버가 곧게 들어갑니다.'],
     (-1.0, 0.8, 0.55)),
    ('3d', 'HA', '게이트 — 힌지를 휠에', ['게이트를 45° 연 각도로 휠 앞에 댑니다.',
                                    '와셔(04)를 끼운 M3×12 두 개를 축 쪽에서 키퍼 너트에 두세 바퀴씩 건 뒤 번갈아 조입니다. 한쪽은 힌지에 가려 2.5 mm L자 렌치가 필요합니다.'],
     (-1.0, -0.9, 0.55)),
    ('3e', 'HA', '게이트 — 클램프 A', ['서보 테스터를 뽑습니다(서보에 전원 없음).', '게이트를 손으로 천천히 0–90° 돌려 긁히는 곳이 없는지 봅니다. 이후 그림은 게이트를 닫힘 위치로 그립니다.'],
     (-1.0, 0.8, 0.55)),
    ('3f', 'HA', '게이트 — 하판에', ['먼저 높이 40 mm 블록(책) 두 개를 깔고 두 하판을 그 위에 세운 뒤, 블록 사이 탁자 위에 폭 78 mm·높이 60–80 mm 상자를 세워 하판이 안쪽으로 넘어지지 않게 합니다.',
                                 '하판 L의 서보 자리 두 곳에 LEGO 핀을 끝까지 꽂습니다.',
                                 '축을 받침에, 서보 귀를 핀에 맞춰 묶음 전체를 한 번에 내려놓습니다.',
                                 '서보 선은 게이트가 도는 곳을 피해 둡니다.'],
     (-1.0, 0.8, 0.75)),
    ('4a', 'HCA', '지붕 얹기', ['모터 선, UBEC 맨선, 게이트 서보 선을 배선 표의 구멍으로 위로 빼면서, 지붕+기둥을 두 하판 위에 내립니다. 선은 케이블 타이로 고정하고 게이트가 도는 곳에는 두지 않습니다.',
                             '기둥 6개가 하판의 자리에 오고, 지붕 홈이 하판의 키에 맞물리며, 지붕이 게이트 축을 덮습니다.'],
     (-0.85, -1.0, 0.75)),
    ('4b', 'HCA', '기둥 체결', ['모듈을 눕히지도 들지도 않습니다. 두 하판은 아직 서로 묶여 있지 않습니다. 3f(C는 4a)에서 깐 블록 위에 그대로 둔 채, 한 손으로 지붕을 누르며 아래에서 M3×8을 2.5 mm L자 렌치(짧은 쪽을 볼트에 꽂음)로 조입니다.',
                             '순서: ① 블록 앞의 (5, ±74) 두 개. ② 통로 상자를 게이트 없는 쪽(H는 뒤, A는 앞, C는 아무 쪽)으로 뺍니다. ③ (92·112, ±53) 네 개. 상자가 있으면 이 네 개는 렌치가 30–55°밖에 돌지 않습니다.',
                             '다 조였으면 두 하판이 묶였으니 모듈을 들어 받침 블록을 뺍니다.'],
     (-0.35, -0.6, -1.0)),
    ('5a', 'HC', '후크 — 서보 준비', ['후크 서보를 열어 전위차계 가운데 다리에 가는 선을 납땜하고, 서보 선과 함께 케이스 아래쪽 끝으로 뺍니다. ADS1115로 걸림을 확인하는 선입니다(배선도 참조).',
                                  '서보를 닫고, 서보 테스터로 돌리면서 멀티미터로 그 선의 전압이 변하는지 봅니다.'],
     (0.8, -1.0, 0.6)),
    ('5b', 'HC', '후크 — 키퍼와 후크', ['키퍼 링의 이웃한 두 육각 구멍(위·뒤, 갈고리 쪽)에 너트를 넣고, 링의 핀을 휠의 빈 구멍(아래)에 끼워 휠 뒤에 댑니다.',
                                  '후크를 휠 앞에 놓습니다. 두 돌기가 휠 구멍에, 둥근 칼라가 휠 면에 닿습니다.'],
     (0.8, -1.0, 0.6)),
    ('5c', 'HC', '후크 — 혼 볼트', ['와셔(04)를 끼운 M3×20 두 개를 후크 → 휠 → 키퍼 너트 순서로 체결합니다.'],
     (0.8, 1.0, 0.5)),
    ('5d', 'HC', '후크 — 서보에', ['서보에 클램프 B를 끼우고, 서보 테스터로 서보를 1500 µs에 둡니다.',
                               '후크가 닫힘 받침보다 0–18° 위(열린 쪽)에 오는 이에 휠을 끼웁니다. 받침보다 아래로 끼우면 서보가 받침을 누른 채 멈춥니다.',
                               '중심 나사를 조이기 전에 서보+후크를 지붕 자리에 잠깐 올려 각도를 보고, 아니면 한 이 옮깁니다. 그다음 후크 구멍 너머로 M2×4 중심 나사를 조입니다.'],
     (0.8, 1.0, 0.5)),
    ('5e', 'HC', '후크 — 축 튜브', ['축 튜브(13)를 후크의 축 구멍에 넣습니다.'],
     (0.8, 1.0, 0.5)),
    ('5f', 'HC', '후크 — 지붕에', ['지붕의 서보 쪽 귀(가운데에서 먼 쪽)의 육각 자리에 후크 축 너트를 서보 쪽에서 넣습니다. 자리 끝에 턱이 없으므로 너트 면이 보스 면과 같아질 때까지만 누릅니다.',
                               '서보 자리에 LEGO 핀 2개를 꽂고, 튜브가 빠지지 않게 손가락으로 막은 채 서보+후크(클램프 B)를 내려놓습니다. 후크는 두 귀 사이로 들어갑니다.'],
     (0.8, -1.0, 0.7)),
    ('5g', 'HC', '후크 — 축', ['모듈 가운데 쪽에서 M3×10을 가운데 쪽 귀 → 튜브 → 너트 순서로 체결합니다. 서보 테스터를 뽑고 후크를 손으로 천천히 0–75° 돌려 걸림이 없는지 봅니다.'],
     (0.35, 0.9, 0.8)),
    ('6a', 'HCA', '전자 — MDD3A', ['나사 단자가 모듈 가운데(+y)를 보게 놓습니다. 배터리 쪽으로 두면 테두리에 막혀 선이 들어가지 않습니다.',
                                '단자 배선(모터 두 선씩, 퓨즈를 거친 배터리 전원)을 먼저 하고 M2.5×12 4개로 체결합니다. 나사는 누르지 말고 먼저 반대로 돌려 나사산을 찾은 뒤 조입니다(지붕 밑 너트가 밀려 빠지지 않게).'],
     (-0.6, -1.0, 1.0)),
    ('6b', 'HCA', '전자 — Pi', ['Pi를 놓기 전에 Pi 밑 구멍으로 올라온 모터 L 선·게이트 서보 선을 Pi 앞이나 바깥으로 빼 둡니다(Pi 밑에 끼지 않게).',
                             '카메라 FFC를 먼저 꽂습니다. Pi 5에는 그다음 냉각기(Active Cooler)를 끼우고 팬 선을 꽂습니다. FFC는 z 100 아래로 Pi 위를 건너게 둡니다.',
                             'M2.5×12 4개로 체결합니다. ㄱ자 USB-C 플러그는 위나 뒤로 향하게 하고 선을 지붕 위에 고정합니다(아래로 늘어지면 바퀴에 걸림).'],
     (-0.5, 1.0, 1.0)),
    ('6c', 'HCA', '전자 — IMU', ['IMU(KS0170)를 Pi 뒤 자리(L 쪽, +y)에 EVA 테이프로 붙입니다. 보드의 X 화살표는 앞(−x), 부품 면은 위. 그러면 핀 줄이 +y를 봅니다.',
                              '보드 크기는 사진 비례 추정입니다. 실측해 자리를 확인합니다.'],
     (0.6, -1.0, 1.0)),
    ('6d', 'HCA', '전자 — C1을 판에', ['C1을 라이다 판에 M2.5×6 4개로 붙입니다. 7 mm 이상은 C1을 망가뜨립니다. C1 선은 판의 −y 쪽으로 뺍니다.'],
     (-0.8, -0.7, -0.45)),
    ('6e', 'HCA', '전자 — 라이다 판', ['라이다 판을 지붕 보스에 얹고 M2.5×12 4개로 체결합니다. 위치는 뒤 홈 2개가 잡습니다.', 'C1 몸통 옆 0.7 mm에서 돌리므로 축 지름 4.5 mm 이하의 가는 PH1 드라이버를 씁니다.'],
     (-0.8, -0.7, 0.9)),
    ('6f', 'HCA', '전자 — USB 어댑터 · 새 부품', ['UBEC 맨선 네 가닥을 지붕 위에서 배터리 분기와 5 V 분기에 납땜하고 열수축으로 덮습니다(인두는 출력물에서 멀리).',
                                          'C1 USB 어댑터를 라이다 판 R 쪽(−y) 자리에 EVA 테이프로 붙이고 C1 선과 USB 선을 잇습니다. Pi 5는 가운데 USB 묶음에 꽂습니다.',
                                          'ADS1115(H·C)와 LED는 초록 상자 자리에 붙입니다. 퓨즈 홀더는 배터리 선에, 커패시터는 UBEC 5 V 분기에 있습니다. 남는 선은 바퀴 축(초록 선)보다 앞쪽에 묶습니다.',
                                          'Pi 헤더에 듀폰을 꽂습니다(배선도 핀 지도). 좌우를 건너는 선은 태그 판 앞(x 60 앞)에서 지붕에 붙여 넘기고, 태그 시선(x 66–113, y 28–40)에는 두지 않습니다.'],
     (0.6, -1.0, 1.0)),
    ('6g', 'HCA', '전자 — 카메라', ['카메라 쪽 FFC를 먼저 꽂고, 카메라를 홈의 기울기를 따라 비스듬히 밀어 넣어 테이프로 붙입니다.', '남는 FFC는 축 앞에서 접어 테이프로 고정하고, 라이다 스캔면(z 104.8)보다 높이 세우지 않습니다.'], (-1.0, 0.55, 0.6)),
    ('6h', 'HCA', '전자 — 배터리', ['밑에 EVA 띠를 깔고, 선이 뒤(열린 끝)를 보게 배터리를 테두리 안에 넣습니다. 맨 마지막입니다.',
                                 'BX100 경보기는 배터리 윗면에 붙이고 밸런스 선에 꽂습니다(충전할 때 뽑음).'],
     (-0.7, -1.0, 0.9)),
    ('7a', 'HCA', '확인 — 모터와 자세', ['첫 전원은 단계적으로: ① XT30 단락이 없는지 보고, Pi USB-C·서보·MDD3A VB를 뽑은 채 배터리를 연결해 UBEC 출력 5.0–5.2 V를 멀티미터로 잽니다. ② MDD3A VB를 꽂고 시험 버튼. ③ Pi·서보를 꽂고 부팅해 5 V가 4.9 V 이상인지 봅니다.',
                                    '첫 기동은 서보를 움직이지 않는 설정(hold_at_ready 끔)으로 합니다.',
                                    'MDD3A의 시험 버튼으로 두 바퀴가 도는지·방향을 봅니다. M1 버튼은 L(+y) 바퀴, M2 버튼은 R 바퀴를 돌려야 합니다. 아니면 M1·M2 선을 바꿉니다. 첫 주행에서 좌회전 명령으로 왼쪽으로 도는지도 봅니다.',
                                    '혼자 세워 둔 모듈이 앞으로 기울어 있는지 봅니다(앞 스키드 밑 종이가 끼고 뒤는 빠짐). 뒤로 앉으면 남는 선을 앞쪽에 묶고, 그래도 앉으면 앞 끝에 추를 붙입니다(x≈5에서 1 mm에 약 10 g).'],
     (0.0, -1.0, 0.12)),
    ('7b', 'HA', '확인 — 게이트', ['H와 A는 열리는 방향이 반대이고, 어느 펄스 쪽이 닫힘인지는 서보에 따라 다릅니다. 1500에서 20 µs씩 움직여 방향을 확인합니다.',
                                '닫힘은 −2° 멈춤 바로 전, 열림은 90°(지붕에 닿기 전)에 맞춥니다.'],
     (-1.0, 0.8, 0.6)),
    ('7c', 'HC', '확인 — 후크', ['열림 방향을 먼저 확인합니다(기본값 2333 µs가 받침 쪽일 수 있음). 잠금 펄스는 받침에 막 닿는 값에서 서보가 웅웅거리지 않을 때까지 조금 풉니다. 열림은 75°입니다.',
                              '전위차계 값을 잠금과 열림에서 읽어 소프트웨어 설정에 넣습니다.'],
     (0.8, -1.0, 0.6)),
]
FIT_ALL = {'4a', '4b', '7a', '7b', '7c', '0'}
# IMU (KS0170 from its photo: 19.5 x 28.7 board, 8 pins in the board plane on a short edge, X along the pins, Y away):
# x0, y0, y1 of the board, and 0 = X forward (pins +y) / 180 = X backward (pins -y: would need a software mount angle).
# H and C: 0.8 mm off the raised roof block at x 142, 1.7 mm behind the Pi (x 120). CHEST: the roof behind the Pi
# ends at y 64 (window) and y < 40 is the tag sightline (y 28.4-39.6, the follower's camera to C's tag), so the board
# lies on y 40.5-69.2 with its last 5 mm and the plug over the window (tag_rays checks it).
# ABDOMEN: the only flat 20 x 28 patch near the rear is x 130-150, y -82.7..-54 (roof height map, z 68).
IMU_SPOT = {'HEAD': (121.7, 44.0, 72.7, 0), 'CHEST': (121.7, 40.5, 69.2, 0), 'ABDOMEN': (130.0, -82.7, -54.0, 0)}
# taped parts without a CAD model: label, (x0, x1 module-local, y0, y1, z0, z1)
_ADAPTER = ('C1 USB 어댑터', (58.0, 91.0, -50.0, -34.0, 69.0, 81.0))
_LED_H, _LED_CA = ('LED', (1.0, 11.0, -60.0, -40.0, 69.0, 75.0)), ('LED', (1.0, 13.0, -52.0, -33.0, 69.0, 75.0))
_ADS = ('ADS1115', (126.0, 144.0, -16.0, 12.0, 69.0, 76.0))
_BX100 = ('BX100 경보기 (배터리 위)', (17.0, 57.0, -97.0, -72.0, 88.0, 99.0))
SPOTS = {'HEAD': [('6f', *_ADAPTER), ('6f', *_LED_H), ('6f', *_ADS), ('6h', *_BX100)],
         'CHEST': [('6f', *_ADAPTER), ('6f', *_LED_CA), ('6f', *_ADS), ('6h', *_BX100)],
         'ABDOMEN': [('6f', *_ADAPTER), ('6f', *_LED_CA), ('6h', *_BX100)]}
AXLE_STEP = '6f'                 # the step that shows the axle line: what is added there goes ahead of it
CAMERA_IN = (-26 * math.sin(math.radians(20)), 0, 26 * math.cos(math.radians(20)))   # along the 17 deg slot: free from 15 to 40 deg


def steps_of(module):
    out = []
    for sid, mods, title, text, view in STEPS:
        if LETTER[module] not in mods:
            continue
        text = list(text)
        if sid == '0' and module == 'ABDOMEN':
            text = text[:2]
        if sid == '1b' and module == 'ABDOMEN':
            text = text[:2] + ['손가락이 들어가지 않는 배터리 칸 앞 (5, −74)은 육각렌치 끝으로 누릅니다. 그 기둥의 수나사가 너트 위로 1.6 mm보다 길면 끝에 열수축 캡을 씌웁니다.']
        if sid == '4a' and module == 'ABDOMEN':
            text = text + ['게이트 서보 선은 지붕 아랫면을 따라 앞으로 끌어 Pi 밑 둥근 구멍(Ø8.6, x 50–58.6)으로 올립니다. 지붕을 다 내린 뒤 위에서 당겨 아래쪽을 팽팽하게 하고 지붕 위에서 묶습니다(짐칸·게이트 쪽으로 처지지 않게).']
        if sid == '4a' and module == 'CHEST':
            text = [x.replace('모터 선, UBEC 맨선, 게이트 서보 선을', '모터 선과 UBEC 맨선을').replace('맞물리며, 지붕이 게이트 축을 덮습니다.', '맞물립니다.').replace(' 게이트가 도는 곳에는 두지 않습니다.', '').replace('고정하고', '고정합니다.') for x in text]
            text = ['C는 3단계가 없으므로 여기서 먼저 높이 40 mm 블록 두 개를 깔고 두 하판을 그 위에 세운 뒤, 블록 사이 탁자 위에 폭 78 mm·높이 60–80 mm 상자를 세워 하판이 안쪽으로 넘어지지 않게 합니다.'] + text
        if sid == '6c' and module == 'CHEST':
            text = [text[0], 'C는 보드의 +y 끝(핀 쪽) 약 5 mm와 플러그가 지붕 창 위로 나옵니다. 테이프는 나머지 78 %에 붙입니다. 뒤 모듈 카메라가 C 태그를 보는 길(y 28–40)을 비우려는 자리입니다.', text[1]]
        if sid == '6c' and module == 'ABDOMEN':
            text = ['IMU(KS0170)를 지붕 R 쪽(−y) 뒤의 평평한 자리(x 130–149.5)에 EVA 테이프로 붙입니다. 보드의 X 화살표는 앞(−x), 부품 면은 위.', text[1]]
        if sid == '6a' and module == 'HEAD':
            text = text + ['H는 단자 앞이 지붕 앞 열린 홈 위이므로 선을 지붕에 묶어 게이트 쪽으로 처지지 않게 합니다.']
        if sid == '6f' and module == 'ABDOMEN':
            text = [text[0], text[1], 'LED는 초록 상자 자리에 붙입니다. 퓨즈 홀더는 배터리 선에, 커패시터는 UBEC 5 V 분기에 있습니다. 남는 선은 바퀴 축(초록 선)보다 앞쪽에 묶습니다.']
        if sid in ('3a', '3b', '3c', '3d', '3e', '3f', '7b') and module == 'ABDOMEN':
            view = (-view[0], view[1], view[2])          # ABDOMEN's gate is at the rear
        out.append({'id': sid, 'title': title, 'text': text, 'view': view, 'fit': 'all' if sid in FIT_ALL else 'focus'})
    return out


# ---------------------------------------------------------------- fasteners as owned
def axis_matrix(d):
    """Rotation taking +z to the unit vector d (d along a main axis)."""
    d = np.asarray(d, float)
    if np.allclose(d, (0, 0, 1)):
        return np.eye(3)
    if np.allclose(d, (0, 0, -1)):
        return np.diag([1.0, -1.0, -1.0])
    z = d / np.linalg.norm(d)
    x = np.cross((0, 0, 1), z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def place(shape, origin, d):
    """A fastener built along +z with its bearing face at z 0 (head below, thread above), turned so the thread points
    along d and moved to origin."""
    s = rigid(shape, axis_matrix(d))
    return B.move(s, *origin)


def socket_screw(length, d=3.0, head_d=5.5, head_h=3.0, key=2.5):
    head = B.cut(B.cylz(0, 0, -head_h, head_d / 2, head_h), R.hexz(0, 0, key, -head_h - .1, -head_h + .55 * d))
    return B.fuse(head, B.cylz(0, 0, 0, d / 2, length))


def pan_screw(length, d=2.5, head_d=5.0, head_h=1.75):
    head = B.cut(B.cylz(0, 0, -head_h, head_d / 2, head_h), B.box(-1.6, 1.6, -.3, .3, -head_h - .1, -head_h + .9),
                 B.box(-.3, .3, -1.6, 1.6, -head_h - .1, -head_h + .9))
    return B.fuse(head, B.cylz(0, 0, 0, d / 2, length))


def nut_z(x, y, af, z0, z1, hole_r, corners_on_y=True):
    return B.cut(R.hexz(x, y, af, z0, z1, corners_on_y=corners_on_y), B.cylz(x, y, z0 - .1, hole_r, z1 - z0 + .2))


def nut_y(x, z, af, y0, y1, hole_r=1.5, corners_on_z=True):
    r = af / math.sqrt(3)
    start = 90 if corners_on_z else 0
    hexa = B.prism_xz([(x + r * math.cos(math.radians(a)), z + r * math.sin(math.radians(a))) for a in range(start, start + 360, 60)], y0, y1)
    return B.cut(hexa, B.cyly(x, y0 - .1, z, hole_r, y1 - y0 + .2))


def lego_peg(x, y, top):
    """LEGO Technic friction pin #2780: Ø4.8 x 15.8 with its Ø6.2 x 0.8 collar in the seat's counterbore."""
    return B.fuse(B.cylz(x, y, top - 7.9, 2.4, 15.8), B.cylz(x, y, top - .8, 3.1, .8))


def keeper_ring(cx, y_face, cz, toward):
    """Trial-pack piece 14 on the axis (cx, cz) along y: the ring 2 mm thick from the wheel's back face y_face away
    from the wheel (toward -1: -y, the hook; +1: +y, the gate), its pin in the wheel's free hole (hook 270, gate 90 deg)."""
    k = B.move(keepers(1)[0], -13, -13, 0)
    if toward < 0:
        return B.move(B.rot(k, (0, 0, 0), (1, 0, 0), -90), cx, y_face - 2.0, cz)     # z -> +y (pin to the wheel), y -> -z
    return B.move(B.rot(k, (0, 0, 0), (1, 0, 0), 90), cx, y_face + 2.0, cz)          # z -> -y (pin to the wheel), y -> +z


def top_z(shape, x, y, r_in, r_out, z0, z1):
    """Highest material of shape in the ring r_in..r_out round (x, y), z0..z1: a screw head's bearing face."""
    ring = B.cut(B.cylz(x, y, z0, r_out, z1 - z0), B.cylz(x, y, z0 - .1, r_in, z1 - z0 + .2))
    c = B.common(shape, ring)
    assert B.volume(c) > 1e-3, (x, y)
    return B.bounds(c)[5]


# ---------------------------------------------------------------- the scene
def tag_cells(module):
    m = {'HEAD': 10, 'CHEST': 20}[module]
    svg = (MARKERS / f'{module}-inset-AprilTag36h11-ID{m}-11p25mm.svg').read_text()
    cell = [[0] * 10 for _ in range(10)]
    for x, y, w in re.findall(r'<rect x="([\d.]+)" y="([\d.]+)" width="([\d.]+)" height="[\d.]+" fill="black"/>', svg):
        cell[int(round(float(y) / 2.5))][int(round(float(x) / 2.5))] = 1
    return m, [''.join(map(str, r)) for r in cell]


MOTOR_RAW = None


def scene(module):
    global MOTOR_RAW
    dx = R.MODULES[module]
    hook, gate = module in R.HOOK_DX, module in R.GATE_AX
    new = lambda n: R.load(R.OUT / 'brep' / f'{module}_{n}.brep')
    cache = lambda n: R.load(R.CAD / 'cache' / f'{module}_{n}.brep')
    P = []

    def add(pid, label, cat, shape, step, rig='module', frm=(0, 0, 0), t=(0, 1), spin=None, until=None, to=None,
            tout=(0, .35), mates=(), tool=None, finger=None, coarse=False, solid=None):
        P.append(dict(id=pid, label=label, cat=cat, shape=shape, step=step, rig=rig, frm=list(map(float, frm)), t=list(t),
                      spin=spin, until=until, to=to and list(map(float, to)), tout=list(tout), mates=list(mates),
                      tool=tool, finger=finger, coarse=coarse, solid=solid))

    # roof rig: the roof and what hangs on it before it goes on the lower plates
    add('roof', '지붕', 'print', new('upper_base'), '0', rig='roof')
    if module in ('HEAD', 'CHEST'):
        tid, _ = tag_cells(module)
        add('tag', f'AprilTag ID {tid}', 'tag', B.box(66.0 + dx, 66.1 + dx, 34 - 5.625, 34 + 5.625, 74.5 - 5.625, 74.5 + 5.625),
            '0', rig='roof', frm=(14, 0, 0), t=(.35, 1))
    nuts = [(x, y) for x, y, _ in R.PI_NUTS] + R.LIDAR_NUTS + R.MDD3A_NUTS
    for i, (x, y) in enumerate(nuts):
        k = i / len(nuts)
        add(f'm25nut{i + 1}', 'M2.5 너트', 'steel', nut_z(x + dx, y, 5.0, 64.15, 66.15, 1.25), '1a', rig='roof',
            frm=(0, 0, -12), t=(.45 + .4 * k, .6 + .4 * k), finger=dict(kind='thumb', at=(x + dx, y, 64.15), d=(0, 0, -1)))
    for i, (x, y, flats) in enumerate(R.roof_column_axes(module)):
        nut = B.cut(R.roof_nut_recess(x, y, flats, 5.5, 66.0, 68.4), B.cylz(x, y, 65.9, 1.5, 2.7))
        add(f'colnut{i + 1}', 'M3 너트', 'steel', nut, '1b', rig='roof', frm=(0, 0, 12), t=(.4, .62),
            finger=dict(kind='finger', at=(x, y, 68.4), d=(0, 0, 1)))
        so = B.fuse(B.cut(R.hexz(x, y, 5.0, 14.0, 64.0), B.cylz(x, y, 13.9, 1.5, 8.1)), B.cylz(x, y, 64.0, 1.5, 6.0))
        add(f'standoff{i + 1}', '기둥 FIT0064 (M3 암–수 50)', 'brass', so, '1b', rig='roof', frm=(0, 0, -34), t=(.58, 1),
            spin='z', mates=[f'colnut{i + 1}'])
    if hook:
        hx = 132.0 + dx
        add('hookaxlenut', 'M3 너트', 'steel', B.cut(R.hex_y(hx, 88.0, 5.5, -33.45, -31.05), B.cyly(hx, -34, 88.0, 1.5, 4)),
            '5f', frm=(0, -12, 0), t=(0, .2), finger=dict(kind='finger', at=(hx, -33.45, 88.0), d=(0, -1, 0)))

    # lower plates and motors
    for letter in 'LR':
        add(f'lower{letter}', f'하판 {letter}', 'print', new(f'lower_{letter}'), '2a', frm=(0, 0, -12), t=(0, .25))
    if MOTOR_RAW is None:
        MOTOR_RAW = read_parts(R.SUPPLIER)[0]['shape']
    M = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)              # gauge local -> HEAD +y motor frame: slot opens down
    for side, letter in R.SIDES.items():
        put = lambda s: placement(s, dx, side)
        mr, cr = f'motor{letter}', f'cap{letter}'
        add(f'motor{letter}', 'N20 모터', 'motor', placed_motor(MOTOR_RAW, dx, side), '2a', rig=mr, frm=(0, 0, 25), t=(.28, .52),
            coarse=True, solid=placed_motor(motor_solid(), dx, side), mates=[f'wheel{letter}', f'cap{letter}'])
        gauge = put(B.move(rigid(press_gauge(), M), 69.0, 95.0, 22.0))      # on the gearbox face y 95, hub face 97
        add(f'gauge{letter}', '바퀴 게이지 (03)', 'small', gauge, '2a', rig=mr, frm=(0, 0, 15), t=(.5, .68), until='2b', to=(0, 0, 15))
        add(f'wheel{letter}', 'Pololu 1420 바퀴', 'wheel', cache(f'wheel_OEM_{side}'), '2a', rig=mr, frm=(0, side * 26, 0),
            t=(.68, 1), coarse=True)
        add(f'cap{letter}', '모터 캡', 'print', B.move(new(f'motor_cap_{side}'), 0, 0, -R.SQUEEZE), '2b', rig=cr, frm=(0, 0, 18), t=(.3, .58))
        for j, x in enumerate(R.X_BOLTS):
            add(f'capnut{letter}{j + 1}', 'M3 너트', 'steel', put(R.motor_nut(x, R.SQUEEZE)), '2b', rig=cr, frm=(0, 0, 12),
                t=(.58 + .2 * j, .8 + .2 * j), finger=dict(kind='finger', at=put_pt((x, R.Y_BOLT, R.TOP - R.SQUEEZE), dx, side), d=(0, 0, 1)))
            bolt = put(place(socket_screw(30.0), (x, R.Y_BOLT, R.FLOOR_UNDER), (0, 0, 1)))
            add(f'capbolt{letter}{j + 1}', 'M3×30 소켓머리', 'steel', bolt, '2d', frm=(0, 0, -36), t=(.45 + .25 * j, .75 + .25 * j),
                spin='z', mates=[f'capnut{letter}{j + 1}'],
                tool=dict(kind='hex2.5', at=put_pt((x, R.Y_BOLT, R.FLOOR_UNDER - 3.0), dx, side), d=(0, 0, -1)))

    # gate (HEAD, ABDOMEN): flap + hinge + wheel on the servo, lowered onto the lower plates
    if gate:
        ax = R.GATE_AX[module]
        hinge = new('gate_hinge')
        add('hinge', '게이트 힌지', 'print', hinge, '3a', rig='gateBody', frm=(0, 0, 12), t=(0, .22))
        esc = None
        for i, (n, p) in enumerate(sorted((n, p) for n, p in R.INDEX.items() if n.startswith(f'{module}_gate_joint_nut'))):
            b = p['bounds_mm']
            yc, zc = (b[1] + b[4]) / 2, (b[2] + b[5]) / 2
            x0 = b[0] if module == 'HEAD' else b[3] - 2.4
            r = 5.5 / math.sqrt(3)
            hexagon = [(x0, yc + r * math.cos(math.radians(a)), zc + r * math.sin(math.radians(a))) for a in range(0, 360, 60)]
            nut = B.cut(B.prism(hexagon, (2.4, 0, 0)), B.cylx(x0 - .1, yc, zc, 1.5, 2.6))
            if esc is None:
                free = [s for s in (1, -1) if sum(max(0, B.common_volume(B.move(nut, s * d, 0, 0), hinge) or 0) for d in (1, 3, 6)) < 1e-3]
                assert len(free) == 1, free
                esc = free[0]
            add(f'jointnut{i + 1}', 'M3 너트', 'steel', nut, '3a', rig='gateBody', frm=(esc * 10, 0, 0), t=(.22 + .06 * i, .4 + .06 * i),
                finger=dict(kind='finger', at=(x0 + (2.4 if esc > 0 else 0), yc, zc), d=(esc, 0, 0)))
        add('flap', '게이트 판', 'print', new('gate_flap'), '3a', rig='gateBody', frm=(0, 0, -24), t=(.5, .75))   # top edge goes under the hinge lip: from below
        for i, n in enumerate(sorted(n for n in R.INDEX if n.startswith(f'{module}_gate_joint_M3x8_csk'))):
            s = R.load(R.CAD / 'cache' / f'{n}.brep')
            b = B.bounds(s)
            face = b[0] if esc > 0 else b[3]
            add(f'jointbolt{i + 1}', 'M3×8 접시머리 (십자)', 'steel', s, '3a', rig='gateBody', frm=(-esc * 14, 0, 0), t=(.75 + .05 * i, .9 + .025 * i),
                spin='x', mates=[f'jointnut{j}' for j in range(1, 5)],
                tool=dict(kind='ph2', at=(face, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2), d=(-esc, 0, 0)))
        add('gatewheel', 'A076 서보 휠 (동봉)', 'black', cache('gate_OEM_wheel'), '3b', rig='gateWheel', frm=(0, 0, 12), t=(0, .32))
        add('gatekeeper', '너트 키퍼 링 (14)', 'small', keeper_ring(ax, 59.0, 60.0, +1), '3b', rig='gateWheel', frm=(0, 12, 0), t=(.3, .56))
        for i, s in enumerate((-1, 1)):
            add(f'gatekeepnut{i + 1}', 'M3 너트', 'steel', nut_y(ax + 8 * s, 60.0, 5.5, 59.0, 61.4), '3b', rig='gateWheel', frm=(0, 10, 0),
                t=(.6 + .2 * i, .8 + .2 * i), finger=dict(kind='finger', at=(ax + 8 * s, 61.4, 60.0), d=(0, 1, 0)))
        servo = cache('GATE_M5_A076B')
        servo = B.move(servo, 0, 0, (60.0 - R.PLATE_TO_SHAFT) - B.bounds(servo)[2])
        add('gateservo', 'A076-B 서보 + 클램프 A', 'black', servo, '3c', rig='gate', frm=(0, 22, 0), t=(0, .28),
            mates=['gatewheel', 'gatecentre', 'gatepeg1', 'gatepeg2'])
        for i, n in enumerate(sorted(n for n in R.INDEX if n.startswith(f'{module}_gate_horn_bolt_M3x12'))):
            s = B.move(R.load(R.CAD / 'cache' / f'{n}.brep'), 0, -1.0, 0)      # 1 mm washer under the head: tip 1.25 mm off the servo
            b = B.bounds(s)
            x, z = (b[0] + b[3]) / 2, (b[2] + b[5]) / 2
            add(f'gatewasher{i + 1}', '와셔 (04)', 'small', B.cut(B.cyly(x, 49.0, z, 2.9, 1.0), B.cyly(x, 48.9, z, 1.7, 1.2)), '3d', rig='gateBody',
                frm=(0, -10, 0), t=(.62 + .04 * i, .74 + .04 * i))
            add(f'gatehornbolt{i + 1}', 'M3×12 소켓머리', 'steel', s, '3d', rig='gateBody', frm=(0, -14, 0), t=(.76 + .1 * i, .9 + .1 * i),   # a hinge rib 17 mm back
                spin='y', mates=['gatekeepnut1', 'gatekeepnut2'], tool=dict(kind='hex2.5', at=(x, b[1], z), d=(0, -1, 0)))
        add('gatecentre', 'M2×4 중심 나사 (서보 동봉)', 'steel', cache('gate_OEM_centre_screw'), '3c', rig='gateWheel', frm=(0, -16, 0),
            t=(.62, 1), spin='y', mates=['gatewheel', 'gateservo'], tool=dict(kind='ph1', at=(ax, 51.0, 60.0), d=(0, -1, 0)))
        lx0 = R.SEATS[f'{module}_lower_L'][1]
        top = 60.0 - R.PLATE_TO_SHAFT
        for i, (_, _, _, (lx, ly)) in enumerate(R.GATE_SEATS):
            add(f'gatepeg{i + 1}', 'LEGO 마찰 핀 (키트 동봉)', 'black', lego_peg(lx + lx0, ly, top), '3f', frm=(0, 0, 16), t=(0, .28),
                mates=['gateservo'], finger=dict(kind='finger', at=(lx + lx0, ly, top + 7.9), d=(0, 0, 1)))

    # passage box between the untied plates, on the table between the blocks (3f, C 4a); it leaves through the gate-free
    # end in 4b once the two front columns hold the plates: while it stands, an L-key turns only 30-55 deg at (92/112, +-53)
    bx0, bx1 = {'HEAD': (60.0, 140.0), 'CHEST': (40.0, 110.0), 'ABDOMEN': (20.0, 100.0)}[module]
    add('box', '받침 상자 (폭 78·높이 60–80)', 'spot', B.box(bx0 + dx, bx1 + dx, -39.0, 39.0, -40.0, 30.0), '4a' if module == 'CHEST' else '3f',
        frm=(0, 0, 70), t=(.2, .4), until='4b', to=(-150.0 if module == 'ABDOMEN' else 150.0, 0, 0), tout=(.3, .48))
    # columns to the lower plates, from below: the two front ones first (box still in), the four others after it is out
    k, front, back = 0, 0, 0
    for letter in 'LR':
        for x, y in R.column_axes(module, letter):
            k += 1
            if x < 50:
                tw, front = (.04 + .12 * front, .14 + .12 * front), front + 1
            else:
                tw, back = (.52 + .12 * back, .62 + .12 * back), back + 1
            add(f'colbolt{k}', 'M3×8 소켓머리', 'steel', place(socket_screw(8.0), (x, y, 10.05), (0, 0, 1)), '4b', frm=(0, 0, -22),
                t=tw, spin='z', mates=[f'standoff{k2}' for k2 in range(1, 7)],
                tool=dict(kind='hex2.5', at=(x, y, 7.05), d=(0, 0, -1)))

    # hook (HEAD, CHEST): hook + wheel + keeper on the servo, lowered between the roof's ears
    if hook:
        hx = 132.0 + dx
        add('hookwheel', 'A076 서보 휠 (동봉)', 'black', cache('M5_A076B_wheel'), '5b', rig='hookBundle', frm=(0, 0, 12), t=(0, .3))
        add('hookkeeper', '너트 키퍼 링 (14)', 'small', keeper_ring(hx, -42.0, 88.0, -1), '5b', rig='hookBundle', frm=(0, -12, 0), t=(.28, .5))
        for i, (x, z) in enumerate(R.HORN_XZ):
            add(f'hookkeepnut{i + 1}', 'M3 너트', 'steel', nut_y(x + dx, z, 5.5, -44.4, -42.0, corners_on_z=(z == 88.0)), '5b', rig='hookBundle',
                frm=(0, -10, 0), t=(.54 + .1 * i, .7 + .08 * i), finger=dict(kind='finger', at=(x + dx, -44.4, z), d=(0, -1, 0)))
        add('hook', '후크', 'hookprint', new('direct_hook'), '5b', rig='hookBundle', frm=(0, 16, 0), t=(.84, 1))
        for i, (x, z) in enumerate(R.HORN_XZ):
            x += dx
            add(f'washer{i + 1}', '와셔 (04)', 'small', B.cut(B.cyly(x, -25.7, z, 2.9, 1.0), B.cyly(x, -26, z, 1.7, 2)), '5c', rig='hookBundle',
                frm=(0, 10, 0), t=(.05 * i, .35 + .05 * i))
            add(f'hornbolt{i + 1}', 'M3×20 소켓머리', 'steel', place(socket_screw(20.0), (x, -24.7, z), (0, -1, 0)), '5c', rig='hookBundle',
                frm=(0, 26, 0), t=(.4 + .25 * i, .75 + .25 * i), spin='y', mates=[f'hookkeepnut{i + 1}'],
                tool=dict(kind='hex2.5', at=(x, -21.7, z), d=(0, 1, 0)))
        servo = cache('M5_A076B_bracket_servo')
        servo = B.move(servo, 0, 0, (88.0 - R.PLATE_TO_SHAFT) - B.bounds(servo)[2])
        add('hookservo', 'A076-B 서보 (+ 클램프 B는 5d)', 'black', servo, '5a', rig='hook', frm=(0, 0, 16), t=(0, .5),
            mates=['hookwheel', 'hookcentre', 'hookpeg1', 'hookpeg2'])
        add('hookcentre', 'M2×4 중심 나사 (서보 동봉)', 'steel', cache('OEM_M2_centre_screw_envelope'), '5d', rig='hookBundle', frm=(0, 26, 0),
            t=(.72, 1), spin='y', mates=['hookwheel', 'hookservo'], tool=dict(kind='ph1', at=(hx, -34.0, 88.0), d=(0, 1, 0)))
        add('tube', '축 튜브 (13)', 'small', B.cut(B.cyly(hx, -30.9, 88.0, 2.65, 5.8), B.cyly(hx, -31, 88.0, 1.7, 6)), '5e', rig='hookBundle',
            frm=(0, 16, 0))
        for i, (_, _, _, (lx, ly)) in enumerate(R.HOOK_SEATS):
            add(f'hookpeg{i + 1}', 'LEGO 마찰 핀 (키트 동봉)', 'black', lego_peg(lx + dx, ly, 88.0 - R.PLATE_TO_SHAFT), '5f', frm=(0, 0, 16),
                t=(.2 + .06 * i, .4 + .04 * i), mates=['hookservo'], finger=dict(kind='finger', at=(lx + dx, ly, 88.0 - R.PLATE_TO_SHAFT + 7.9), d=(0, 0, 1)))
        add('hookaxle', 'M3×10 소켓머리', 'steel', place(socket_screw(10.0), (hx, -23.0, 88.0), (0, -1, 0)), '5g', frm=(0, 22, 0),
            spin='y', mates=['hookaxlenut', 'tube'], tool=dict(kind='hex2.5', at=(hx, -20.0, 88.0), d=(0, 1, 0)))

    # electronics from above
    mdd = B.rot(cache('MDD3A_OEM'), (34.5 + dx, -39.0, 0), (0, 0, 1), 180)    # terminals to +y: facing the battery they meet its rim
    add('mdd3a', 'Cytron MDD3A (단자가 +y)', 'mdd3a', mdd, '6a', frm=(0, 0, 32), t=(0, .45), coarse=True)
    for i, (x, y) in enumerate(R.MDD3A_NUTS):
        x += dx
        z = top_z(mdd, x, y, 1.4, 2.6, 60, 90)
        add(f'mddbolt{i + 1}', 'M2.5×12 십자 둥근머리', 'steel', place(pan_screw(12.0), (x, y, z), (0, 0, -1)), '6a', frm=(0, 0, 16),
            t=(.45 + .12 * i, .65 + .12 * i), spin='z', mates=[f'm25nut{9 + i}', 'mdd3a'], tool=dict(kind='ph1', at=(x, y, z + 1.75), d=(0, 0, 1)))
    pi = [cache(n) for n in ('Pi4_PCB_REF', 'Pi4_USB_STACKS_REF', 'Pi4_ETHERNET_REF', 'Pi4_GPIO_REF', 'Pi4_POWER_HDMI_REF')]
    add('pi', 'Raspberry Pi (CAD: Pi 4 외형)', 'board', pi, '6b', frm=(0, 0, 32), t=(0, .45))
    for i, (x, y, _) in enumerate(R.PI_NUTS):
        x += dx
        z = top_z(pi[0], x, y, 1.4, 2.6, 70, 80)
        add(f'pibolt{i + 1}', 'M2.5×12 십자 둥근머리', 'steel', place(pan_screw(12.0), (x, y, z), (0, 0, -1)), '6b', frm=(0, 0, 16),
            t=(.45 + .12 * i, .65 + .12 * i), spin='z', mates=[f'm25nut{1 + i}', 'pi'], tool=dict(kind='ph1', at=(x, y, z + 1.75), d=(0, 0, 1)))
    plate = new('lidar_top_plate')
    add('plate', '라이다 판', 'print', plate, '6d', rig='c1', frm=(0, 0, 12), t=(0, .28))
    add('c1', 'RPLIDAR C1', 'lidar', cache('C1_BODY_OEM'), '6d', rig='c1', frm=(0, 0, 22), t=(.28, .58), coarse=True)
    tilt = lambda s: B.rot(s, (C1_PIVOT[0] + dx, 0, C1_PIVOT[2]), (0, 1, 0), C1_ANGLE)
    for i, (x, y) in enumerate(C1_HOLES):
        s = tilt(place(pan_screw(6.0, head_d=5.0, head_h=2.5), (x + dx, y, 72.0), (0, 0, 1)))
        add(f'c1screw{i + 1}', 'M2.5×6', 'steel', s, '6d', rig='c1', frm=(0, 0, -12), t=(.6 + .1 * i, .75 + .08 * i), spin='z', mates=['c1'],
            tool=dict(kind='ph1', at=tilt_point(x + dx, y, 69.5, dx), d=(0, 0, -1)))
    for i, (x, y) in enumerate(R.LIDAR_NUTS):
        x += dx
        z = top_z(plate, x, y, 1.4, 2.6, 68, 80)
        add(f'platebolt{i + 1}', 'M2.5×12 십자 둥근머리', 'steel', place(pan_screw(12.0), (x, y, z), (0, 0, -1)), '6e', frm=(0, 0, 16),
            t=(.5 + .12 * i, .65 + .1 * i), spin='z', mates=[f'm25nut{5 + i}'], tool=dict(kind='ph1', at=(x, y, z + 1.75), d=(0, 0, 1)))
    roof = P[0]['shape']
    (bx0, by0, by1, yaw) = IMU_SPOT[module]
    zt = B.bounds(B.common(roof, B.box(bx0 + dx, bx0 + dx + 19.5, by0, by1, 60, 75)))[5]
    pin_y = (by1, by1 + 20.0) if yaw == 0 else (by0 - 20.0, by0)
    add('imu', 'IMU KS0170 (사진 비례 추정 19.5×28.7)', 'imu', B.box(bx0 + dx, bx0 + dx + 19.5, by0, by1, zt + 1.0, zt + 4.5), '6c', frm=(0, 0, 22))
    # right-angle header: pins at the PCB's top face, Dupont housings 2.5 mm tall on them (PCB on 1 mm EVA, 1.6 mm thick)
    add('imuplug', '자리: IMU 핀·플러그', 'spot', B.box(bx0 + dx, bx0 + dx + 20.3, *pin_y, zt + 2.6, zt + 5.1), '6c', frm=(0, 0, 22))
    # UBEC: on lower plate R's floor ahead of the axle (21 g moved 101 mm forward: about +3 mm of CG margin)
    add('ubec', 'UBEC 5A (50×17×10)', 'ubec', B.box(8.0 + dx, 58.0 + dx, -96.0, -79.0, 15.0, 25.0), '2e', frm=(0, 0, 26), t=(.35, .75))
    for i, (sid, label, bx) in enumerate(SPOTS[module]):
        z0 = bx[4]
        if sid != '6h':                                   # on the roof: from its top under the footprint, + 1 mm EVA
            z0 = B.bounds(B.common(roof, B.box(bx[0] + dx, bx[1] + dx, bx[2], bx[3], 60, 90)))[5] + 1.0
        add(f'spot{i + 1}', f'자리: {label}', 'spot', B.box(bx[0] + dx, bx[1] + dx, bx[2], bx[3], z0, z0 + bx[5] - bx[4]), sid,
            frm=(0, 0, 14), t=(.6, .95) if sid == '6h' else (.2 + .1 * i, .6 + .1 * i))
    for i, y0 in enumerate((62.0, -112.0)):
        # laid before the plates stand together (3f, C 4a): the untied stack is never lifted onto them
        add(f'block{i + 1}', '받침 블록 40 mm', 'spot', B.box(28.0 + dx, 122.0 + dx, y0, y0 + 50.0, -40.0, 0.0), '4a' if module == 'CHEST' else '3f',
            frm=(0, 0, -20), t=(0, .2),
            until=('5a' if hook else '6a'), to=(0, 0, -20))
    add('camera', 'Arducam B0176 카메라', 'board', [cache('B0176_PCB'), cache('B0176_lens_layout')], '6g', frm=CAMERA_IN)
    add('battery', 'VEGA 3S 650 mAh', 'battery', R.battery(module), '6h', frm=(0, 0, 30), t=(0, .5))
    return P


def put_pt(p, dx, side):
    """placement() for a point given in HEAD's +y motor frame."""
    x, y, z = p
    if side < 0:
        x, y = 150.0 - x, -y
    return (x + dx, y, z)


def motor_solid():
    """Solid stand-in for the supplier N20 STEP, which is a surface model (58 open shells, 0 solids, so its Boolean
    volumes mean nothing): can Ø12 with flats 10 apart, gearbox plates 10 x 12 (y 15.1-15.9, 18.3-19.1, 23.3-24.1)
    with the pillars and gears inside |x| 4.4, |z| 5.4 between them, front boss Ø4 to
    y 24.9, D shaft Ø3 (flat 1.0 off the axis) to y 34.3, encoder PCB with its connector and magnet cover behind the
    can. Sizes are the bounds of the STEP's own shells (source frame: shaft +y, D flat -z), 0.02 mm under so that
    nominal contacts are not counted as overlaps."""
    u = .02
    can = B.common(B.cyly(0, 0, 0, 6.0 - u, 15.1), B.box(-5 + u, 5 - u, -.1, 15.2, -6, 6))
    plates = [B.box(-5 + u, 5 - u, y0, y1, -6 + u, 6 - u) for y0, y1 in ((15.1, 15.9), (18.3, 19.1), (23.3, 24.1))]
    gear = B.fuse(B.box(-4.4, 4.4, 15.1, 24.1, -5.4, 5.4), *plates)      # plates full, pillars and gears inside
    boss = B.cyly(0, 24.1, 0, 2.0 - u, .8)
    shaft = B.cut(B.cyly(0, 24.9, 0, 1.5 - u, 9.4), B.box(-2, 2, 24.8, 34.4, -2, -1.0))
    pcb = B.box(-13.5 + u, 5 - u, -4.2, -.02, -6 + u, 6 - u)
    plug = B.box(-13.5 + u, -8.5 - u, -4.7, -1.0, -5.3, 5.3)
    magnet = B.cyly(0, -6.0, 0, 4.6 - u, 3.5)
    return B.fuse(can, gear, boss, shaft, pcb, plug, magnet)


def tilt_point(x, y, z, dx):
    p, a = (C1_PIVOT[0] + dx, C1_PIVOT[2]), math.radians(C1_ANGLE)
    u, w = x - p[0], z - p[1]
    return (p[0] + u * math.cos(a) + w * math.sin(a), y, p[1] - u * math.sin(a) + w * math.cos(a))


def rigs_of(module):
    """Rig: parent, pivot, axis, and keyframes {step: {off, deg, vis, t}} (pose from that step on)."""
    dx = R.MODULES[module]
    ver = json.loads((R.OUT / 'verification.json').read_text())
    rigs = {'module': dict(parent=None, pivot=[75 + dx, 108.0, 0.0], axis=[1, 0, 0], keys={}),
            'roof': dict(parent='module', pivot=[75 + dx, 0.0, 80.0], axis=[1, 0, 0],
                         keys={'1a': dict(deg=180, t=[0, .42]), '1b': dict(deg=0, t=[0, .38]), '2a': dict(vis=False, off=[0, 0, 120], t=[0, .3]),
                               '4a': dict(vis=True, off=[0, 0, 0], t=[0, 1])})}
    for letter in 'LR':
        rigs[f'motor{letter}'] = dict(parent='module', pivot=[75 + dx, 0, 30], axis=[0, 1, 0],
                                      keys={'2a': dict(off=[0, 0, 46], t=[0, 0]), '2c': dict(off=[0, 0, 0], t=[0, 1])})
        rigs[f'cap{letter}'] = dict(parent='module', pivot=[75 + dx, 0, 30], axis=[0, 1, 0],
                                    keys={'2b': dict(off=[0, 0, 82], t=[0, 0]), '2d': dict(off=[0, 0, 0], t=[0, .45])})
    if module in R.GATE_AX:
        ax, sg = R.GATE_AX[module], ver['gates'][module]['opening_sign']
        piv = [ax, 0.0, 60.0]
        rigs['gate'] = dict(parent='module', pivot=piv, axis=[0, 1, 0], keys={'3a': dict(off=[0, 0, 62], t=[0, 0]), '3f': dict(off=[0, 0, 0], t=[.3, 1])})
        rigs['gateBody'] = dict(parent='gate', pivot=piv, axis=[0, 1, 0],
                                keys={'3a': dict(off=[0, -36, 0], t=[0, 0]), '3d': dict(off=[0, 0, 0], deg=45 * sg, t_deg=[0, .28], t_off=[.3, .6]),
                                      '3e': dict(deg=0, t=[.1, .7]), '7b': dict(anim=90 * sg)})
        rigs['gateWheel'] = dict(parent='gate', pivot=piv, axis=[0, 1, 0],
                                 keys={'3b': dict(off=[0, -16, 0], deg=45 * sg, t=[0, 0]), '3c': dict(off=[0, 0, 0], t=[.28, .58]),
                                       '3e': dict(deg=0, t=[.1, .7]), '7b': dict(anim=90 * sg)})
    if module in R.HOOK_DX:
        hx, sg = 132.0 + dx, ver['hooks'][f'{module}_direct_hook']['opening_sign']
        rigs['hook'] = dict(parent='module', pivot=[hx, 0, 88.0], axis=[0, 1, 0], keys={'5a': dict(off=[0, 0, 52], t=[0, 0]), '5f': dict(off=[0, 0, 0], t=[.45, 1])})
        rigs['hookBundle'] = dict(parent='hook', pivot=[hx, 0, 88.0], axis=[0, 1, 0],
                                  keys={'5b': dict(off=[0, 32, 0], t=[0, 0]), '5d': dict(off=[0, 0, 0], t=[0, .6]), '7c': dict(anim=75 * sg)})
    rigs['c1'] = dict(parent='module', pivot=[86 + dx, 0, 75], axis=[0, 1, 0], keys={'6d': dict(off=[0, 0, 52], t=[0, 0]), '6e': dict(off=[0, 0, 0], t=[0, .48])})
    return rigs


# ---------------------------------------------------------------- tessellation and viewer data
def tessellate(shapes, coarse=False):
    lin, ang = (.1, .5) if coarse else (.04, .3)
    vs, ts = [], []
    for shape in (shapes if isinstance(shapes, list) else [shapes]):
        BRepMesh_IncrementalMesh(shape, lin, False, ang, True)
        e = TopExp_Explorer(shape, TopAbs_FACE)
        while e.More():
            f = TopoDS.Face(e.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(f, loc)
            if tri is not None:
                tr = loc.Transformation()
                base = len(vs)
                for i in range(1, tri.NbNodes() + 1):
                    p = tri.Node(i).Transformed(tr)
                    vs.append((p.X(), p.Y(), p.Z()))
                rev = f.Orientation() == TopAbs_REVERSED
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get()
                    ts.append((base + a - 1, base + c - 1, base + b - 1) if rev else (base + a - 1, base + b - 1, base + c - 1))
            e.Next()
    return np.asarray(vs, np.float64), np.asarray(ts, np.int64)


TOOL_KO = {'hex2.5': '2.5 mm 육각렌치', 'ph1': '십자 드라이버 PH1', 'ph2': '십자 드라이버 PH2'}
SUB_STEPS = ('3a', '3d', '5b', '5c', '6d')       # fasteners inside a sub-assembly: reached again by taking it off


def r4_lines(module):
    """What build_assembly_r4.py verified, by README step (verification.json)."""
    v = json.loads((R.OUT / 'verification.json').read_text())
    L = {}
    mm = v['m25_nuts'][module]
    L['1a'] = [('ok', f"R4 검사: M2.5 너트 {len(mm['nuts'])}개 모두 자리·눌러 넣는 길·나사 길 겹침 0")] if mm['pass'] else []
    L['1b'] = [('ok', 'R4 검사: 기둥 너트 자리와 떨어뜨려 넣는 길 겹침 0 · 수나사 6 mm까지 지붕과 겹침 0')] if v['columns'][module]['pass'] else []
    rf = v['roofs'][f'{module}_upper_base']
    if 'hook_axle_nut_in_roof_mm3' in rf:
        L['5f'] = [('ok', f"R4 검사: 후크 축 너트가 서보 쪽에서 들어가는 길 겹침 0 · 서보 중심 나사까지 {rf['hook_axle_nut_to_servo_centre_screw_mm']:.2f} mm")]
    mo = [r for k, r in v['motor'].items() if k.startswith(module)]
    L['2d'] = [('ok', f"R4 검사: 캡 귀가 받침에 닿을 때 캔 누름 {mo[0]['cap_to_rail_gap_mm']:.1f} mm · 볼트 머리 바닥에 평평 · 볼트 끝이 너트 위로 {mo[0]['bolt_tip_above_nut_mm']:.1f} mm")]
    if module in R.GATE_AX:
        g = v['gates'][module]
        L['3f'] = [('ok', 'R4 검사: LEGO 핀 길과 서보 자리 겹침 0 · 축 높이 60 일치')]
        L['4a'] = [('ok', f"R4 검사: 지붕을 게이트 위로 내릴 때 겹침 {g['roof_lowered_onto_gate_mm3']:.0f}")]
    L.setdefault('4a', []).append(('ok', f"R4 검사: 지붕 첫 층 0.3 mm 퍼짐에도 하판과 겹침 {rf['bed_layer_bulge_0p3_vs_lower_mm3']:.0f}"))
    if module in R.HOOK_DX:
        h = v['hooks'][f'{module}_direct_hook']
        L['5e'] = [('ok', f"R4 검사: 후크 0–75° 전 구간 겹침 0 (휠·볼트·와셔·너트·키퍼 포함) · 칼라와 휠 틈 {h['collar_to_wheel_face_gap_mm']:.1f}")]
    li = v['lidar'][module]
    L['6e'] = [('ok', f"R4 검사: 판이 지붕 보스에 얹힘(겹침 0) · 입구 여유 {li['mouth_room_55,8_mm']:.1f} mm · 뒤 홈 위치 여유 {li['locating_play_117,8_mm']:.1f} mm")]
    return L


def step_lines(module, parts):
    """Per step: the R4 checks and, if walkthrough-<MODULE>.json exists, the walkthrough's own results."""
    lab = {p['id']: p['label'] for p in parts}
    out = {sid: list(v) for sid, v in r4_lines(module).items()}
    f = OUT / f'walkthrough-{module}.json'
    if not f.exists():
        return {sid: [list(x) for x in v] for sid, v in out.items()}
    w = json.loads(f.read_text())
    for row in w['steps']:
        sid, L = row['step'], out.setdefault(row['step'], [])
        moved = [p for p in parts if p['step'] == sid and any(p['frm'])]
        if row['path_overlaps']:
            for k, h in row['path_overlaps'].items():
                a, b = k.split('|')
                L.append(('stop', f"넣는 길에서 {lab[a]}이(가) {lab[b]}와 겹침 {h.get('max_mm3', '?')} mm³"))
        elif row['booleans']:
            L.append(('ok', f"그림의 길대로 넣을 때 다른 부품과 겹침 없음 (BRep {row['booleans']}회)"))
        if row['settled_overlaps']:
            for k, v in row['settled_overlaps'].items():
                a, b = k.split('|')
                L.append(('stop', f"끼운 뒤 {lab[a]}와 {lab[b]} 겹침 {v} mm³"))
        elif moved:
            L.append(('ok', '끼운 뒤 다른 부품과 겹침 없음'))
    tool_by = {}
    for pid, r in w.get('tools', {}).items():
        tool_by.setdefault((r['step'], lab[pid], r['kind']), []).append(r)
    for (sid, label, kind), rows in tool_by.items():
        L = out.setdefault(sid, [])
        tip = [x for x in rows if x['when_tightened']['tip']]
        shaft = [x for x in rows if x['when_tightened']['shaft']]
        later = [x for x in rows if x['finished_module']['tip']]
        if tip:
            L.append(('stop', f"{label}: {TOOL_KO[kind]} 끝이 닿지 않음 ({len(tip)}/{len(rows)})"))
        elif shaft:
            arcs = [x.get('l_key_free_arc_deg') for x in shaft]
            if all(a is not None and a >= 60 for a in arcs):
                L.append(('ok', f"{label}: 곧은 공구는 걸림({len(shaft)}/{len(rows)}). L자 렌치 짧은 쪽을 꽂으면 긴 쪽이 {min(arcs)}° 넘게 자유롭게 돎"))
            else:
                L.append(('warn', f"{label}: 곧은 {TOOL_KO[kind]}는 걸림, L자 렌치나 짧은 공구 필요 ({len(shaft)}/{len(rows)})"))
        else:
            L.append(('ok', f"{label} ×{len(rows)}: {TOOL_KO[kind]}가 곧게 들어감"))
        if later and not tip and sid not in SUB_STEPS:
            L.append(('warn', f"{label}: 완성 후에는 공구가 닿지 않음 ({len(later)}/{len(rows)}), 다시 조이려면 분해 필요"))
        elif not later and sid not in SUB_STEPS:
            L.append(('ok', f"{label}: 완성된 모듈에서도 다시 조일 수 있음"))
    fin_by = {}
    for pid, r in w.get('fingers', {}).items():
        fin_by.setdefault((r['step'], lab[pid], r['kind']), []).append(r)
    for (sid, label, kind), rows in fin_by.items():
        L = out.setdefault(sid, [])
        nof = [x for x in rows if x[kind]]
        if not nof:
            L.append(('ok', f"{label} ×{len(rows)}: {'엄지' if kind == 'thumb' else '손가락'}(Ø{14 if kind == 'thumb' else 9})이 너트 면까지 들어감"))
        else:
            tw = [x for x in nof if x['tweezers']]
            L.append(('stop' if tw else 'warn', f"{label}: 손가락이 들어가지 않는 곳 {len(nof)}/{len(rows)}" + (f", Ø3(육각렌치 끝·핀셋)도 안 됨 {len(tw)}" if tw else ", Ø3인 육각렌치 끝·핀셋으로는 됨")))
    for sid, m in w.get('motion', {}).items():
        L = out.setdefault(sid, [])
        what = '게이트' if any('gate' in r for r in m['rigs']) else '후크'
        stop = {k: h for k, h in m['overlaps'].items() if what == '게이트' and k in ('hinge|roof', 'roof|hinge') and all(a < 0 for a, _ in h)}
        if stop:                                  # past closed (0 deg) the hinge meets the roof: the designed closed stop (R4 check)
            L.append(('ok', f"게이트를 닫힘(0°) 너머 {max(a for h in stop.values() for a, _ in h):g}°까지 돌리면 힌지가 지붕에 닿음: 설계한 닫힘 멈춤면"))
        if any(k not in stop for k in m['overlaps']):
            for k, h in ((k, h) for k, h in m['overlaps'].items() if k not in stop):
                a, b = k.split('|')
                L.append(('stop', f"{what}가 움직일 때 {lab[a]}와 {lab[b]} 겹침 ({h[0][0]:g}–{h[-1][0]:g}°)"))
        else:
            lo = 0 if stop else m['angles_deg'][0]
            L.append(('ok', f"{what} {lo:g}–{m['angles_deg'][1]:g}° 전 구간 (3° 간격), 볼트·너트·키퍼 포함 겹침 없음"))
    cl = w.get('wheel_clearance_mm', {})
    if cl:
        worst = min(((v, k, s) for k, row in cl.items() for s, v in row.items() if isinstance(v, float)), default=None)
        if worst:
            L = out.setdefault('7a', [])
            L.append(('ok' if worst[0] >= .5 else 'warn', f"바퀴와 주변의 가장 좁은 틈 {worst[0]:.2f} mm ({lab[worst[2]]})"))
    tf = OUT / 'tag-rays.json'
    tag = json.loads(tf.read_text()) if tf.exists() else {}
    rows = [r for r in tag.get('rows', []) if r['lead'] == module and (r.get('dy_mm', 0), r.get('yaw_deg', 0)) == (0, 0)]
    for follow in dict.fromkeys(r['follow'] for r in rows):
        rs = [r for r in rows if r['follow'] == follow]
        bad = [r for r in rs if r['visible'] < r.get('of', 9)]
        name = {'HEAD': 'H', 'CHEST': 'C', 'ABDOMEN': 'A'}[follow]
        if not bad:
            out.setdefault('7a', []).append(('ok', f"도킹 시야: {name} 카메라에서 이 모듈 태그 {rs[0].get('of', 9)}점(7×7)이 간격 {rs[0]['gap']}–{rs[-1]['gap']} mm, 후크 닫힘·열림 모두 보임 (렌즈 중심과 1 mm 아래, 두 모듈의 모든 부품과 광선 검사). 정렬 오차 옆 ±{tag.get('lateral_ok_mm')} mm·요 ±{tag.get('yaw_ok_deg')}°까지 모두 보임"))
        else:
            by = sorted({b for r in bad for parts in r.get('blocked', {}).values() for b in parts})
            out.setdefault('7a', []).append(('stop', f"도킹 시야: {name} 카메라에서 태그가 가려짐 (간격 {min(r['gap'] for r in bad)} mm부터, {', '.join(by) or '시야 밖'})"))
    return {sid: [list(x) for x in v] for sid, v in out.items()}


def write_index():
    page = (OUT / 'page.html').read_text()
    (OUT / 'index.html').write_text('<!doctype html>\n<html lang="ko">\n<head>\n<meta charset="utf-8">\n'
                                    '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n'
                                    '</head>\n<body>\n' + page + '\n</body>\n</html>\n')


HW = Path(__file__).resolve().parents[2]
R4_PART = {'upper_base': '지붕', 'lower_L': '하판 L', 'lower_R': '하판 R', 'motor_cap_1': '모터 캡 L', 'motor_cap_-1': '모터 캡 R',
           'lidar_top_plate': '라이다 판', 'gate_flap': '게이트 판', 'gate_hinge': '게이트 힌지', 'direct_hook': '후크'}
TRIAL_PART = {'01': ('01 모터 받침', 'trial'), '02-1': ('02-1 모터 캡 누름 0.2', 'trial'), '02-2': ('02-2 모터 캡 누름 0.4', 'trial'),
              '02-3': ('02-3 모터 캡 누름 0.6', 'trial'), '03': ('03 바퀴 게이지 (조립 도구)', 'trialreal'),
              '04': ('04 와셔 ×10', 'trialreal'), '05': ('05 하판 기둥 자리', 'trial'), '06': ('06 지붕 기둥 너트 자리', 'trial'),
              '07': ('07 서보 옆 너트 자리', 'trial'), '08': ('08 배터리 옆 너트 자리', 'trial'), '09': ('09 후크 서보 자리·귀', 'trial'),
              '10': ('10 게이트 서보 자리', 'trial'), '11': ('11 H 후크', 'trialreal'), '12': ('12 공차 사다리', 'trial'),
              '13': ('13 축 튜브 ×6', 'trialreal'), '14': ('14 키퍼 링 ×5', 'trialreal')}
PROP_NAME = {'cargo_tier1': '1단', 'cargo_tier2': '2단', 'cargo_tier3': '3단', 'landmark': '탑'}
PROP_PIECE = {'male': 'male 컵', 'female': 'female 컵', 'bottom': '아래 컵', 'middle': '가운데 관', 'top': '위 컵'}
_R4_NOTES = ['현재 R4 CAD 값입니다(R4 검사 모두 통과). 시험팩 결과로 구멍·홈·누름 값이 바뀌면 다시 만들어 드립니다.',
             '부품은 출력 방향으로 놓여 있습니다. 배율 100%, 돌리지 않습니다. 코끼리발 보정 0.15 mm(시험팩과 같은 값).',
             '서포트는 슬라이서에서 "빌드 플레이트에서만"으로 켜고 미리보기로 확인합니다. 하판은 모터 받침 아랫면에 꼭 필요합니다.']
_PROP_NOTES = ['한 판의 조각은 모두 같은 지정 색 필라멘트로 뽑습니다. 시험팩 결과와 상관없이 언제든 뽑아도 됩니다.',
               '닫힌 바닥이 아래, 열린 끝이 위입니다. 속은 비어 있으니 인필을 채우지 않습니다(벽 1.2 mm).',
               '조립: 10 mm 끼움 턱에 EVA 테이프 네 장, 또는 1 mm 틈을 메우는 에폭시.']
PLATES = [
    ('먼저 출력', 'trials', '시험팩 14종', 'print/assembly-trials-r4/MASCOT_R4_TRIALS_220mm.3mf', None, [
        '로봇 부품을 뽑을 때와 같은 필라멘트·설정으로 먼저 한 판 뽑아 끼워 봅니다. 결과로 로봇 출력판의 구멍·홈·누름 값을 맞춥니다.',
        '로봇에 그대로 쓰는 조각(주황): 04 와셔, 11 H 후크(여유분), 13 축 튜브 중 맞는 굵기 2개, 14 키퍼 링. 03 바퀴 게이지는 조립 도구입니다. 나머지(회색)는 맞춤 시험용입니다.',
        '코끼리발 보정 0.15 mm. 서포트는 01에만, "빌드 플레이트에서만".']),
] + [('로봇 출력판', f'{m[0].lower()}{n}', f'{KO_MOD} {n}/2', f'print/r4-plates/MASCOT_R4_{m}_{n}_220mm.3mf', None, _R4_NOTES)
     for m, KO_MOD in (('HEAD', 'H 머리'), ('CHEST', 'C 가슴'), ('ABDOMEN', 'A 배')) for n in (1, 2)] + [
    ('화물·랜드마크', 'red', '빨강 · 1단 상자 2개', 'print/lightweight-scene-props/MASCOT_ARRIVAL_CARGO_TIER1_1_220mm.3mf', '#cc1414', _PROP_NOTES),
    ('화물·랜드마크', 'yellow', '노랑 · 2단 상자', 'print/lightweight-scene-props/MASCOT_ARRIVAL_CARGO_TIER2_1_220mm.3mf', '#f2cc14', _PROP_NOTES),
    ('화물·랜드마크', 'blue', '파랑 · 3단 상자 (세 조각)', 'print/lightweight-scene-props/MASCOT_ARRIVAL_CARGO_TIER3_1_220mm.3mf', '#1440cc',
     _PROP_NOTES + ['가운데 관은 위아래가 열려 베드에 닿는 면이 1.2 mm 벽뿐이므로 브림(5 mm 정도)을 켭니다.']),
    ('화물·랜드마크', 'green', '초록 · 랜드마크 탑', 'print/lightweight-scene-props/MASCOT_ARRIVAL_LANDMARK_1_220mm.3mf', '#198c33', _PROP_NOTES),
]


def plate_label(name):
    """Korean label, category and module of one object in a plate 3MF."""
    for m in R.MODULES:
        if name.startswith(m + '_'):
            return f'{LETTER[m]} {R4_PART[name[len(m) + 1:]]}', 'print', m
    key = name.split('_')[0]
    if key in TRIAL_PART:
        return TRIAL_PART[key][0], TRIAL_PART[key][1], None
    for k, ko in PROP_NAME.items():
        if name.startswith(k + '_'):
            piece, *copy = name[len(k) + 1:].split('_')
            return f"{ko} {PROP_PIECE[piece]}" + (f' {copy[0]}' if copy else ''), 'prop', None
    raise KeyError(name)


def plates_data():
    """viewer/plates.js: every print plate as placed in its 3MF (the files the printer gets), same mesh encoding."""
    import trimesh
    blob, plates = bytearray(), []
    for group, pid, title, rel, col, notes in PLATES:
        path = HW / rel
        meshes = trimesh.load(path).dump()
        assert meshes, rel
        parts, boxes = [], []
        for mesh in meshes:
            name = mesh.metadata.get('name')
            label, cat, mod = plate_label(name)
            v, f = np.asarray(mesh.vertices, float), np.asarray(mesh.faces)
            lo, hi = v.min(0), v.max(0)
            boxes.append((lo, hi))
            sc = np.maximum(hi - lo, 1e-6) / 65535.0
            vo = len(blob)
            blob += np.round((v - lo) / sc).astype('<u2').tobytes()
            while len(blob) % 4:
                blob += b'\0'
            wide = len(v) > 65535
            io = len(blob)
            blob += f.astype('<u4' if wide else '<u2').tobytes()
            while len(blob) % 4:
                blob += b'\0'
            parts.append({'id': name, 'label': label, 'cat': cat, 'mod': mod, 'size': np.round(hi - lo, 1).tolist(),
                          'lo': np.round(lo, 4).tolist(), 'sc': sc.tolist(), 'vo': vo, 'vc': len(v), 'io': io, 'ic': int(f.size),
                          'w': int(wide), 'ctr': np.round((lo + hi) / 2, 3).tolist()})
        edge = min(min(lo[0], lo[1], 220 - hi[0], 220 - hi[1]) for lo, hi in boxes)
        gap = min((max(max(b[0][0] - a[1][0], a[0][0] - b[1][0]), max(b[0][1] - a[1][1], a[0][1] - b[1][1]))
                   for i, a in enumerate(boxes) for b in boxes[i + 1:]), default=None)
        assert edge >= 5 - .01 and (gap is None or gap >= 8 - .01), (rel, edge, gap)      # the layouts' own 5 / 8 mm rules
        plates.append({'id': pid, 'group': group, 'title': title, 'file': 'hardware/' + rel, 'col': col, 'notes': notes,
                       'parts': parts, 'tallest': round(float(max(hi[2] for _, hi in boxes)), 1),
                       'edge': round(float(edge), 1), 'gap': None if gap is None else round(float(gap), 1)})
    raw = gzip.compress(bytes(blob), 9, mtime=0)
    js = ('(window.MASCOT_R4 = window.MASCOT_R4 || {})["PLATES"] = ' +
          json.dumps({'bed': 220, 'plates': plates, 'bin': base64.b64encode(raw).decode()}, separators=(',', ':'), ensure_ascii=False) + ';\n')
    (OUT / 'plates.js').write_text(js)
    print('plates', len(plates), 'plates', sum(len(p['parts']) for p in plates), 'parts', f'{len(js) / 1e6:.2f} MB', flush=True)


def viewer_data(module):
    dx = R.MODULES[module]
    parts = scene(module)
    blob, meta = bytearray(), []
    for p in parts:
        v, t = tessellate(p['shape'], p['coarse'])
        v[:, 0] -= dx
        lo, hi = v.min(0), v.max(0)
        sc = np.maximum(hi - lo, 1e-6) / 65535.0
        q = np.round((v - lo) / sc).astype('<u2')
        vo = len(blob)
        blob += q.tobytes()
        while len(blob) % 4:
            blob += b'\0'
        wide = len(v) > 65535
        io = len(blob)
        blob += t.astype('<u4' if wide else '<u2').tobytes()
        while len(blob) % 4:
            blob += b'\0'
        m = {k: p[k] for k in ('id', 'label', 'cat', 'step', 'rig', 'frm', 't', 'spin', 'until', 'to', 'tout')}
        m.update(lo=np.round(lo, 4).tolist(), sc=sc.tolist(), vo=vo, vc=len(v), io=io, ic=int(t.size), w=int(wide),
                 ctr=np.round((lo + hi) / 2, 3).tolist())
        meta.append(m)
    rigs = rigs_of(module)
    for r in rigs.values():
        r['pivot'] = [r['pivot'][0] - dx, r['pivot'][1], r['pivot'][2]]
    data = {'module': module, 'letter': LETTER[module], 'dx': dx, 'steps': steps_of(module), 'rigs': rigs, 'parts': meta,
            'axle_x': 75.0, 'axle_step': AXLE_STEP, 'triangles': int(sum(m['ic'] for m in meta) // 3)}
    if module in ('HEAD', 'CHEST'):
        tid, cells = tag_cells(module)
        data['tag'] = {'id': tid, 'cells': cells, 'center': [66.11, 34.0, 74.5], 'size': 11.25}
    data['walk'] = {'steps': step_lines(module, parts)}
    audit = OUT / 'audit.json'
    if audit.exists():
        a = json.loads(audit.read_text())
        data['findings'] = [f for f in a['findings'] if LETTER[module] in f['modules']]
        data['audit_summary'] = a.get('summary', [])
    raw = gzip.compress(bytes(blob), 9, mtime=0)
    js = ('(window.MASCOT_R4 = window.MASCOT_R4 || {})[' + json.dumps(module) + '] = ' +
          json.dumps(dict(data, bin=base64.b64encode(raw).decode()), separators=(',', ':'), ensure_ascii=False) + ';\n')
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f'parts-{module}.js').write_text(js)
    print(module, len(meta), 'parts', data['triangles'], 'triangles', f'{len(js) / 1e6:.2f} MB', flush=True)


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    mods = args or list(R.MODULES)
    if '--walk' in sys.argv:
        from walkthrough_r4 import walk  # noqa: E402
        for m in mods:
            walk(m)
    elif '--tags' in sys.argv:
        from walkthrough_r4 import tag_rays  # noqa: E402
        tag_rays()
    else:
        for m in mods:
            t0 = time.time()
            viewer_data(m)
            print(m, f'{time.time() - t0:.0f} s', flush=True)
        plates_data()
        write_index()
