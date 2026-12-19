"""Build print/Assembly-Guide.html: a step-by-step 3D assembly guide for each robot, from the CAD.

The step order follows the R36 split-chassis assembly (lower rails, drive and gates first; the roof
with its columns, camera, hook and boards as a separate bench sub-assembly; then the roof is lowered
onto the rails and bolted from below) with the R36E gate (flap + hinge) added. Every part flies in
along a path that is checked on the BRep solids: the part is moved back along its path in small steps
and must not overlap any part already in place (overlap > 0.001 mm3). Where a part has several
possible directions, the first free one is used; a part with no free path is reported on the page.

Needs cad/cache (cad/source/unpack_step.py) and cad/cache/review-mesh.json.gz (tessellate_step_mesh.py).

    python hardware/print/source/build_assembly.py
"""
from pathlib import Path
import base64, gzip, json, math, struct, sys
from concurrent.futures import ProcessPoolExecutor

O = Path(__file__).resolve().parents[1]
C = O.parent / 'cad'
sys.path.insert(0, str(C / 'source'))
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_GTrsf, gp_Mat, gp_XYZ
from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir

M = json.loads((C / 'model-index.json').read_text())
Q = M['parts']
MX = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
KO = {'HEAD': '머리', 'CHEST': '가슴', 'ABDOMEN': '배'}
GATE_S = {'HEAD': 1, 'ABDOMEN': -1}             # inner side of the gate: +x HEAD, -x ABDOMEN
INSTALL_NOTE = {'HEAD': '게이트 R쪽 끝의 멈춤 팔(축 아래 15 mm)은 R 하판 베어링 윗판의 홈으로 내려간다.'}
BOLT_NOTE = {'HEAD': '앞쪽(−x) 머리 통로로',
             'ABDOMEN': '뒤쪽(+x, 로봇 뒤 끝)에서 머리 통로로 밀어 넣고(2.5 mm 육각렌치도 뒤에서), 너트는 앞쪽 벽 위 홈에 위에서 '
                        '떨어뜨려 5.5 mm 스패너로 잡은 채'}
STAGE_ROOF = (0, 0, 150)                         # bench sub-assemblies are shown away from the chassis


def stage_gate(mod):
    return (-GATE_S[mod] * 90, 0, 90)             # in front of HEAD, behind ABDOMEN, above the rails
T17 = math.radians(17)
CAM = (-math.cos(T17), 0, -math.sin(T17))        # camera optical axis (forward, 17 deg down)

# ---------------------------------------------------------------- part labels
PRINT_KO = {'lower_L': '하판 L (+y)', 'lower_R': '하판 R (−y)', 'upper_base': '상판', 'gate_flap': '게이트 판',
            'gate_hinge': '게이트 축', 'direct_hook': '후크', 'lidar_top_plate': '라이다 상판',
            'motor_cap_1': '모터 캡 L', 'motor_cap_-1': '모터 캡 R'}
BUY_KO = {'motor': 'N20 모터', 'wheel': '바퀴 60×8', 'servo': 'A076-B 서보 (게이트)', 'gate_wheel': '서보 순정 휠(키트 동봉)',
          'dock_servo': 'A076-B 서보 + 브래킷 (후크)', 'servo_wheel': '서보 순정 휠(키트 동봉)', 'camera': 'B0176 카메라',
          'pi4': 'Raspberry Pi 4', 'pi4_connector': None, 'motor_driver': 'MDD3A 모터 드라이버',
          'power_converter': 'UBEC 5 A', 'battery': '3S 650 mAh 배터리', 'imu': 'GY-521 IMU', 'lidar': 'RPLIDAR C1',
          'gate_horn_fastener': None, 'horn_fastener': None}
HW_KO = [('gate_joint_M3x8_csk', 'M3×8 접시머리 (ISO 10642)'), ('gate_joint_nut', 'M3 얇은 너트'),
         ('motor_cap_bolt_M3x30', 'M3×30 볼트'), ('motor_cap_nut', 'M3 얇은 너트'),
         ('gate_horn_bolt_M3x12', 'M3×12 볼트'), ('gate_horn_thin_nut', 'M3 얇은 너트'),
         ('gate_OEM_centre_screw', '서보 동봉 M2×4 중심 나사'), ('OEM_M2_centre_screw', '서보 동봉 M2×4 중심 나사'),
         ('gate_mount_bolt_M4x25', 'M4×25 볼트'), ('gate_mount_nut', 'M4 너트'),
         ('gate_bearing_bolt_M3x20', 'M3×20 볼트'), ('gate_bearing_thin_nut', 'M3 얇은 너트'),
         ('structure_FF_M3_L50', 'M3 암암 기둥 50 mm'), ('upper_M3x8', 'M3×8 볼트'),
         ('lower_M3x8', 'M3×8 볼트'),
         ('Pi_side_nut', 'M2.5 너트'), ('Pi_top_M2p5x12', 'M2.5×12 볼트'),
         ('top_M2p5x12', 'M2.5×12 볼트'), ('lidar_nut', 'M2.5 너트'),
         ('B0176_M2x10', 'M2×10 볼트'), ('B0176_M2nut', 'M2 너트'),
         ('kit_bolt_M4x25', 'M4×25 버튼 볼트'), ('kit_nut_M4', 'M4 너트'),
         ('horn_bolt', 'M3×20 볼트'), ('horn_nut', 'M3 얇은 너트'), ('horn_front_washer', 'M3 와셔 0.5 mm'),
         ('hook_axle', 'M3×10 접시머리 (후크 축)'), ('hook_nut', 'M3 얇은 너트'), ('hook_sleeve', 'M3 원형 스페이서 Ø5×5 (나사 없음)'),
         ('hook_washer', 'M3 와셔'), ('catch_bolt_M3x12', 'M3×12 볼트'), ('catch_nut_M3', 'M3 얇은 너트'),
         ('catch_sleeve', 'M3 원형 스페이서 Ø5×5 (나사 없음)'), ('catch_washer', 'M3 와셔'),
         ('driver_M2p5x12', 'M2.5×12 볼트'), ('driver_nut', 'M2.5 너트')]


# What to do where the straight-path check does not pass cleanly (shown under that step).
NOTES = [(None, 'hook_nut', '후크 축 너트는 귀 안의 홈에 틈 없이 들어간다(0.2 mm 이하 스침). 출력 후 홈이 빡빡하면 줄로 다듬는다.')]


def short(n):
    return n.split('_', 1)[1]


def hw(n):
    s = short(n)
    return next((v for k, v in HW_KO if s.startswith(k)), None)


def label(n):
    q = Q[n]
    if q['kind'] == 'PRINT':
        return PRINT_KO[short(n)]
    if hw(n):
        return hw(n)
    assert q['kind'] != 'HARDWARE_REF', n
    if q['role'] == 'camera' and not n.endswith('_PCB'):   # lens and FFC are envelopes of the one camera
        return None
    return BUY_KO[q['role']]


def cls(n):
    return 'p' if Q[n]['kind'] == 'PRINT' else 'h' if hw(n) else 'b'


def sy(n):
    b = Q[n]['bounds_mm']; return 1 if b[1] + b[4] > 0 else -1


def v(*a):
    return tuple(float(x) for x in a)


def line(d, L):
    return [v(*(c * L for c in d))]


AX = [(0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)]

# ---------------------------------------------------------------- steps
# A step: (key, title, modules or None, text, phases, extra). A phase is a list of (selector, spec).
# spec: {'path': fn(n) -> waypoints}  or  {'dirs': fn(n) -> [unit vectors], 'L': mm}.
# The selector gets the name without the module prefix and the part's role.
R = lambda *roles: (lambda s, r: r in roles)
P = lambda *pre: (lambda s, r: any(s.startswith(p) for p in pre))


def outboard(L, lift=0):
    return {'path': lambda n: [v(0, sy(n) * L, lift)] + ([v(0, 0, lift)] if lift else [])}


def straight(d, L=40):
    return {'dirs': lambda n: [d], 'L': L}


def search(L=30, first=None):
    return {'dirs': lambda n: ([first(n)] if first else []) + [d for d in AX if not first or d != tuple(first(n))], 'L': L}


def pi_nut(n):
    # the side-insertion path of the Pi nuts, as in cad/source/audit_tools.py
    b = Q[n]['bounds_mm']
    return [v(0, -9.5, -2.6), v(0, 0, -2.6)] if (b[1] + b[4]) / 2 - 0 < 60 else [v(0, 16, 0)]


STEPS = [
    ('rails', '좌우 하판 놓기', None,
     '<p>좌우 하판을 통로 벽(안쪽 면 사이 80 mm)이 마주 보게 평행하게 놓는다. 이 단계에서는 둘이 연결되어 있지 않다. '
     '상판을 덮고 아래에서 볼트를 조여야 하나의 차체가 된다. 게이트 축을 손잡이로 쓰지 않는다.</p>',
     [[(R('lower_base'), outboard(70))]], {}),
    ('motor', '모터 캡 너트와 모터', None,
     '<p>M3 얇은 너트 4개를 하판의 모터 캡 너트 홈에 먼저 넣는다. 머리·배는 게이트 서보 브래킷용 M4 너트 2개도 L 하판 홈에 '
     '이때 넣는다(바퀴를 끼우면 한쪽 홈이 가려진다). 모터는 동봉된 6핀–낱선 케이블을 먼저 꽂고(국내 판매 묶음과 길이 확인), 바깥쪽에서 옆으로 넣은 뒤 '
     '8 mm 내려 기어박스 받침에 앉힌다. 엔코더 기판은 조이지 않는다. 순정 모터 브래킷은 치수 검증 전까지 보관하며 출력 캡과 겹쳐 끼우지 않는다.</p>',
     [[(P('motor_cap_nut', 'gate_mount_nut'), search(25))], [(R('motor'), outboard(60, 8))]], {}),
    ('cap', '모터 캡', None,
     '<p>캡을 옆에서 넣어 5 mm 내려 기어박스를 덮고, 위에서 M3×30 볼트를 넣어 아래 너트에 조인다 '
     '(2.5 mm 육각). 캡과 모터 사이 틈은 설계상 0.2 mm다.</p>',
     [[(R('motor_cap'), outboard(45, 5))], [(P('motor_cap_bolt'), straight((0, 0, 1), 45))]], {}),
    ('wheel', '바퀴', None,
     '<p>캡을 조인 뒤 바퀴를 모터 D축에 끼운다. 바퀴를 먼저 끼우면 모터가 옆으로 들어가는 길이 막힌다.</p>',
     [[(R('wheel'), outboard(40))]], {}),
    ('gate_joint', '게이트 판 + 축 결합 (작업대)', ('HEAD', 'ABDOMEN'),
     '<p>R36E에서 서포트 없이 출력하려고 게이트를 판과 축으로 나눴다. 작업대에서 먼저 합친다.</p>'
     '<ol><li>게이트 축 등판 안쪽의 육각 홈 4곳에 M3 얇은 너트를 밀어 넣는다. 홈이 너트보다 0.2 mm 커서 빠질 수 있으니 '
     '테이프로 막거나 등판이 위를 보게 놓고 작업한다.</li>'
     '<li>게이트 판 윗변은 축 관 아래에 맞물리는 곡면이라 옆에서는 들어가지 않는다. 판을 아래에서 밀어 올려 관 밑에 끼우고 '
     '등판에 댄 뒤, M3×8 접시머리 4개를 바깥면에서 조인다(2 mm 육각). 머리가 바깥면과 '
     '같은 높이까지 들어가야 한다. 튀어나오면 열린 게이트가 지붕 아래를 지날 때 걸릴 수 있다.</li></ol>',
     [[(lambda s, r: s == 'gate_hinge', {'path': lambda n: []})],
      [(P('gate_joint_nut'), {'dirs': lambda n: [(GATE_S[Q[n]['module']], 0, 0)], 'L': 30})],
      [(lambda s, r: s == 'gate_flap', straight((0, 0, -1), 40))],
      [(P('gate_joint_M3x8_csk'), {'dirs': lambda n: [(-GATE_S[Q[n]['module']], 0, 0)], 'L': 30})]],
     {'group': 'gate'}),
    ('gate_servo', '서보와 게이트 연결 (작업대)', ('HEAD', 'ABDOMEN'),
     '<ol><li>A076-B에 동봉된 Ø24 순정 휠을 게이트 축의 혼 원판에 대고 M3×12 볼트 2개를 저널 쪽에서 넣어(축에 난 볼트 머리 통로를 따라) '
     '바깥에서 얇은 너트로 고정한다.</li>'
     '<li>서보 축을 휠에 끼우고, 서보 동봉 M2×4 중심 나사를 게이트 축 반대쪽 끝의 Ø5.2 관통 구멍으로 밀어 넣어, 같은 구멍으로 '
     '넣은 긴 공구(약 110 mm)로 조인다. '
     '동봉 나사 머리 형식(육각 소켓)은 받은 부품으로 확인한다.</li></ol>'
     '<p>서보는 게이트 닫힘 0°, 열림 90°로 쓴다. 조립 전에 서보를 0°로 맞춰 두면 게이트가 닫힌 자세로 끼워진다.</p>',
     [[(R('gate_wheel'), straight((0, 1, 0), 30))],
      [(P('gate_horn_bolt'), search(30, lambda n: (0, -1, 0))),
       (P('gate_horn_thin_nut'), search(20, lambda n: (0, 1, 0)))],
      [(R('servo'), straight((0, 1, 0), 45))],
      [(P('gate_OEM_centre_screw'), {'path': lambda n: [v(0, -110, 0)]})]],
     {'group': 'gate'}),
    ('gate_install', '게이트를 하판에 내려놓기', ('HEAD', 'ABDOMEN'),
     '<ol><li>서보·휠·게이트를 한 덩어리로 위에서 내려, 게이트 축 저널을 좌우 하판의 베어링 받침에 올리고 서보 브래킷을 '
     'L 하판 받침에 맞춘다. INSTALL_NOTE</li><li>서보 브래킷은 위에서 M4×25 볼트를 넣어, 앞서 넣은 M4 너트에 조인다.</li>'
     '<li>저널 위를 가로지르는 M3×20 볼트를 BOLT_NOTE 넣고 얇은 너트로 조여, 저널이 빠지지 않게 막는다(반경 틈 0.45 mm).</li></ol>'
     '<p>게이트를 손으로 0~90° 돌려 걸림이 없는지 본다. 90°에서 멈춤 팔이 하판에 닿는다.</p>',
     [[('install', 'gate', None)],
      [(P('gate_mount_bolt'), straight((0, 0, 1), 45))],
      [(P('gate_bearing_bolt'), search(40, lambda n: (-GATE_S[Q[n]['module']], 0, 0))),     # head at -x HEAD, +x ABDOMEN (R36F)
       (P('gate_bearing_thin_nut'), search(20, lambda n: (1, 0, 0) if Q[n]['module'] == 'HEAD' else (0, 0, 1)))]],
     {}),
    ('columns', '상판에 구조 기둥 6개 (작업대)', None,
     '<p>여기부터는 상판을 따로 조립한다. 빈 상판 아래에 M3 암암 기둥(50 mm) 6개를 대고, 위에서 M3×8 볼트로 '
     '고정한다. 기둥 육각 몸통을 아래에서 잡고 조인다. 기둥 나사 깊이가 4.1 / 6.0 mm 삽입을 받는지 받은 부품으로 확인한다.</p>',
     [[(R('upper_base'), {'path': lambda n: []})],
      [(R('structure_standoff'), straight((0, 0, -1), 40))],
      [(R('structure_upper_bolt'), straight((0, 0, 1), 30))]],
     {'group': 'roof'}),
    ('roof_nuts', '너트와 라이다 받침 (작업대)', None,
     '<ol><li>Pi 고정용 M2.5 너트 4개를 상판 옆 홈으로 밀어 넣는다(보드를 얹기 전에).</li>'
     '<li>모터 드라이버용 M2.5 너트 4개를 홈에 넣는다.</li>'
     '<li>라이다 상판용 M2.5 너트 4개를 상판 아래의 육각 홈에 밀어 올려 넣는다. 받침(5 mm)은 상판에 함께 출력되어 있다. '
     '볼트는 마지막 라이다 단계에서 위에서 조인다. 그때까지 너트가 빠지지 않게 마스킹 테이프로 막아 두어도 된다.</li></ol>',
     [[(P('Pi_side_nut'), {'path': pi_nut}), (P('driver_nut'), search(20)), (P('lidar_nut'), straight((0, 0, -1), 20))]],
     {'group': 'roof'}),
    ('camera', '카메라 (작업대)', None,
     '<p>카메라를 다른 지붕 장비보다 먼저 단다. FFC 케이블을 카메라에 꽂은 뒤, 카메라를 앞에서 17° 기울어진 카메라 판에 '
     '대고 M2×10 볼트 4개와 M2 너트로 고정한다. 판 아래는 FFC가 지나가는 자리라 막지 않는다.</p>',
     [[(R('camera'), {'dirs': lambda n: [(-1, 0, 0), CAM, (0, 0, 1)], 'L': 45})],
      [(P('B0176_M2x10'), search(30, lambda n: CAM))],
      [(P('B0176_M2nut'), search(20, lambda n: tuple(-c for c in CAM)))]],
     {'group': 'roof'}),
    ('boards', '보드와 IMU (작업대)', None,
     '<ol><li>Pi 4: 상판에 함께 출력된 6 mm 받침 4개 위에 보드를 얹고, 위에서 M2.5×12 볼트로 앞서 넣은 너트에 조인다.</li>'
     '<li>MDD3A 모터 드라이버: 위에서 M2.5×12 볼트로 고정한다. 단자 배선은 라이다 상판을 얹기 전에 끝낸다.</li>'
     '<li>UBEC 5 A를 제자리에 놓고, GY-521 IMU는 X 화살표가 로봇 앞(−x)을 보게 지붕 위에 양면테이프로 붙인다.</li></ol>'
     '<p>배선은 <a href="../wiring/Wiring-Assembly.html">배선 조립도</a>를 따른다. 모터·엔코더·게이트 선은 하판 쪽, '
     'Pi·드라이버·도킹 서보·센서 선은 상판 쪽이다.</p>',
     [[(R('pi4', 'pi4_connector'), straight((0, 0, 1), 45)), (R('motor_driver'), straight((0, 0, 1), 45))],
      [(P('Pi_top_M2p5x12', 'driver_M2p5x12'), straight((0, 0, 1), 35))],
      [(R('power_converter', 'imu'), straight((0, 0, 1), 40))]],
     {'group': 'roof'}),
    ('hook', '도킹 후크 (작업대)', ('HEAD', 'CHEST'),
     '<ol><li>작업대에서 서보 순정 휠(키트 동봉)과 출력 후크를 M3×20 볼트·와셔·얇은 너트로 먼저 묶는다. '
     '서보 동봉 M2×4 나사로 휠을 서보에 고정한다.</li>'
     '<li>M4 너트 2개를 상판 홈에 넣고, 서보·후크를 위에서 내려 M4×25 버튼 볼트로 조인다(2.5 mm 육각).</li>'
     '<li>후크 축: 원형 스페이서(금속 Ø5×5, 나사 없음)와 와셔를 후크 구멍에 맞추고, +y 쪽에서 M3×10 접시머리를 넣어 반대편 귀 안에 '
     '가둔 얇은 너트에 조인다. 회전은 스페이서 위에서 일어난다(후크 구멍 Ø5.5, 스페이서 Ø5). 후크를 손으로 0~75° 돌려 '
     '걸림이 없는지 본다.</li></ol>',
     [[(P('kit_nut_M4'), search(25)), (P('hook_nut'), search(20))],
      [(lambda s, r: r in ('dock_servo', 'servo_wheel', 'hook', 'horn_fastener', 'hook_sleeve', 'hook_washer'),
        straight((0, 0, 1), 60))],
      [(P('kit_bolt_M4x25'), straight((0, 0, 1), 40))],
      [(R('hook_axle'), search(30, lambda n: (0, 1, 0)))]],
     {'group': 'roof'}),
    ('catch', '앞 캐치 (작업대)', ('CHEST', 'ABDOMEN'),
     '<p>상판 앞 귀 사이에 스페이서와 와셔를 끼우고, M3×12 볼트를 넣어 M3 얇은 너트로 끝까지 조인다. 앞 로봇의 후크가 이 '
     '스페이서에 걸린다.</p>',
     [[(P('catch_sleeve', 'catch_washer'), search(30, lambda n: (0, 0, -1)))],
      [(P('catch_bolt'), search(30, lambda n: (0, 1, 0))), (P('catch_nut'), search(20, lambda n: (0, -1, 0)))]],
     {'group': 'roof'}),
    ('roof_install', '상판을 하판 위에 내리고 아래에서 볼트', None,
     '<ol><li>상판 조립체를 수직으로 내려 통로 벽 윗면(z 64)과 위치결정 턱에 맞춘다. 게이트 받침은 하판에 남고 상판의 '
     '홈으로 빠져나온다.</li>'
     '<li>차체를 받쳐 하판 아래에 공구 공간을 만들고, 아래에서 M3×8 볼트 6개를 기둥에 조인다. '
     '볼트로 판을 억지로 끌어 맞추지 않는다.</li></ol>'
     '<p>R36E 확인: 게이트를 닫았을 때 게이트 축 등판 윗모서리가 지붕 아래 0.2 mm에 온다. 게이트가 끝까지 닫히지 '
     '않으면 등판 윗모서리를 0.2~0.3 mm 사포질한다.</p>',
     [[('install', 'roof', {'path': lambda n: []})],
      [(R('structure_lower_bolt'), straight((0, 0, -1), 35))]],
     {}),
    ('lidar', '라이다', None,
     '<p>RPLIDAR C1을 라이다 상판에 붙이고(고정 테이프는 설계 범위 밖), 케이블을 상판의 열린 슬롯으로 뺀 뒤, '
     '상판을 지붕의 받침 4개에 얹어 위에서 M2.5×12 볼트 4개를 받침 아래 너트에 조인다. 볼트 끝은 천장면(z 64)에서 끝나 '
     '통로로 튀어나오지 않는다.</p>',
     [[(R('lidar_plate', 'lidar'), straight((0, 0, 1), 60))], [(R('lidar_mount_top'), straight((0, 0, 1), 30))]], {}),
    ('battery', '배터리', None,
     '<p>배터리는 전원 점검을 마친 뒤 마지막에 트레이에 올리고 스트랩으로 묶는다. 배터리 커넥터는 첫 통전 전까지 '
     '분리해 둔다(<a href="../wiring/Wiring-Assembly.html">배선 조립도</a>의 전원 넣기 전 점검).</p>',
     [[(R('battery'), straight((0, 0, 1), 50))]], {}),
]


# ---------------------------------------------------------------- path checks on the BRep solids
_shapes = {}


def shape(n):
    if n not in _shapes:
        s = TopoDS_Shape(); assert BRepTools.Read_s(s, str(C / 'cache' / (n + '.brep')), BRep_Builder()); _shapes[n] = s
    return _shapes[n]


def samples(path):
    """Offsets along the path, from the final position outwards: fine near the seat, coarser beyond."""
    pts = [v(0, 0, 0)] + [tuple(w) for w in reversed(path)]
    out = []
    for a, b in zip(pts, pts[1:]):
        d = [b[i] - a[i] for i in range(3)]; L = math.sqrt(sum(x * x for x in d))
        if L < 1e-9:
            continue
        ts = sorted({*[t for t in (0.3, 0.6, 1, 1.5, 2, 3, 4, 5, 6.5, 8, 10, 12.5, 15) if t < L],
                     *[t for t in range(20, int(L), 6)], L})
        out += [tuple(a[i] + d[i] * t / L for i in range(3)) for t in ts]
    return out


def shrunk(n, gap=0.15):
    """The part made gap mm smaller on every side (scaled about its box centre), for the zero-clearance test."""
    b = Q[n]['bounds_mm']; c = [(b[i] + b[i + 3]) / 2 for i in range(3)]
    k = [max(b[i + 3] - b[i] - 2 * gap, 0.05) / max(b[i + 3] - b[i], 1e-9) for i in range(3)]
    g = gp_GTrsf(); g.SetVectorialPart(gp_Mat(k[0], 0, 0, 0, k[1], 0, 0, 0, k[2]))
    g.SetTranslationPart(gp_XYZ(*[c[i] * (1 - k[i]) for i in range(3)]))
    return BRepBuilderAPI_GTransform(shape(n), g, True).Shape()


def hits(names, path, placed):
    """Parts in place that the moving names meet along the path: [(part, by, kind)]. kind: 'block';
    'skin', every overlap no thicker than 0.2 mm (a CAD sliver no printer lays down, or a graze);
    'tight', free once the moving part is 0.15 mm smaller all round (a nominal zero-clearance fit)."""
    seen = {}
    for off in samples(path):
        for n in names:
            b = Q[n]['bounds_mm']; bb = [b[i] + off[i % 3] for i in range(6)]
            for m in placed:
                c = Q[m]['bounds_mm']
                if all(min(bb[i + 3], c[i + 3]) - max(bb[i], c[i]) > 1e-5 for i in range(3)):
                    x = B.common(B.move(shape(n), *off), shape(m))
                    vol = B.volume(x) if x is not None else None
                    if vol is None or vol > 1e-3:
                        e = B.bounds(x) if vol else [0, 0, 0, 9, 9, 9]
                        seen[(n, m)] = max(seen.get((n, m), 0), min(e[i + 3] - e[i] for i in range(3)))
    out = []
    for (n, m), thick in sorted(seen.items()):
        if thick <= 0.2:
            kind = 'skin'
        else:
            s = shrunk(n)
            kind = 'tight' if all((B.common_volume(B.move(s, *off), shape(m)) or 0) <= 1e-3 for off in samples(path)) else 'block'
        out.append((n, m, kind))
    return out


def worst(bad):
    return max(['ok'] + [k for _, _, k in bad], key=['ok', 'skin', 'tight', 'block'].index)


CAPTIVE = ('motor_cap_nut', 'gate_joint_nut', 'Pi_side_nut', 'driver_nut', 'lidar_nut', 'kit_nut_M4', 'gate_mount_nut', 'hook_nut')


def tool_reach(n, d, placed):
    """How far a straight tool (a small driver or hex key, or a nut driver for a loose nut) reaches out along d
    from the fastener before it meets a part in place: [(length, first part hit)]. None if not a fastener."""
    lab = hw(n) or ''
    s = short(n)
    if not any(k in lab for k in ('볼트', '나사', '접시머리', '너트')) or s.startswith(CAPTIVE):
        return None
    b = Q[n]['bounds_mm']; c = [(b[i] + b[i + 3]) / 2 for i in range(3)]
    ext = max(sum(d[i] * (b[i + 3] if d[i] > 0 else b[i]) for i in range(3)) - sum(d[i] * c[i] for i in range(3)), 0)
    if '너트' in lab:                                    # socket over the nut corners
        r = max(b[i + 3] - b[i] for i in range(3) if abs(d[i]) < 0.5) / 2 + 1.0
    else:
        r = 2.5 if 'M4' in lab else 2.0                  # 4 mm precision driver / hex key shank, 5 mm for M4
    reach, hit = 0, None
    for L in (10, 20, 40, 60):
        o = [c[i] + d[i] * (ext + 0.3) for i in range(3)]
        cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*o), gp_Dir(*d)), r, L).Shape(); bb = B.bounds(cyl)
        hit = next((m for m in placed if m != n and not ('너트' in lab and any(k in (hw(m) or '') for k in ('볼트', '나사', '접시머리')))
                    and all(min(bb[i + 3], Q[m]['bounds_mm'][i + 3]) - max(bb[i], Q[m]['bounds_mm'][i]) > 1e-5
                                                        for i in range(3)) and (B.common_volume(cyl, shape(m)) or 0) > 1e-3), None)
        if hit:
            break
        reach = L
    return dict(part=n, tool='nut driver' if '너트' in lab else 'driver', reach_mm=reach, first_hit=hit)


def plan(mod):
    parts = {n for n, q in Q.items() if q['module'] == mod and q['kind'] != 'RESERVE'}
    done, group_of, rows, placed = set(), {}, [], {None: [], 'gate': [], 'roof': []}
    for key, title, mods, text, phases, extra in STEPS:
        if mods and mod not in mods:
            continue
        grp = extra.get('group')
        step = dict(key=key, title=title, text=text.replace('INSTALL_NOTE', INSTALL_NOTE.get(mod, '')).replace('BOLT_NOTE', BOLT_NOTE.get(mod, '')), group=grp, phases=[], blocked=[])
        for phase in phases:
            ph = []
            for sel_, *rest in phase:
                if sel_ == 'install':
                    g, spec = rest
                    names = [n for n in group_of if group_of[n] == g]
                    path = [v(*stage_gate(mod)), v(0, 0, 90)] if g == 'gate' else [v(*STAGE_ROOF)]
                    bad = hits(names, path, placed[None])
                    step['blocked'] += [dict(part=a, by=b, kind=k) for a, b, k in bad]
                    for n in names:
                        group_of[n] = None
                    placed[None] += names
                    ph.append(dict(install=g, path=path))
                    continue
                spec = rest[0]
                names = sorted(n for n in parts - done if sel_(short(n), Q[n]['role']))
                for n in names:
                    world = placed[grp]
                    if 'path' in spec:
                        path, bad = spec['path'](n), None
                        bad = hits([n], path, world) if path else []
                    else:                     # the set length, else just clear of the seat (own length + 3 mm)
                        tried = []
                        for d in spec['dirs'](n):
                            b_ = Q[n]['bounds_mm']
                            short_ = max(sum(abs(d[i]) * (b_[i + 3] - b_[i]) for i in range(3)) + 3, 8)
                            for L in sorted({spec['L'], round(short_, 1)}, reverse=True):
                                path = line(d, L)
                                bad = hits([n], path, world)
                                tried.append((path, bad))
                                if not bad:
                                    break
                            if not bad:
                                break
                        if bad:                   # least severe of the tried paths, first one on a tie
                            path, bad = min(tried, key=lambda x: ['ok', 'skin', 'tight', 'block'].index(worst(x[1])))
                    step['blocked'] += [dict(part=a, by=b, kind=k) for a, b, k in bad]
                    ph.append(dict(part=n, path=[list(w) for w in path]))
                    group_of[n] = grp
                done |= set(names)
            for x in ph:
                if 'part' in x:
                    placed[grp].append(x['part'])
            for x in ph:                              # tighten once the whole phase is in place
                if 'part' in x and x['path']:
                    w = x['path'][0]; L = math.sqrt(sum(c * c for c in w)) or 1
                    r = tool_reach(x['part'], [c / L for c in w], placed[grp])
                    if r:
                        step.setdefault('tools', []).append(r)
            step['phases'].append(ph)
        moved = {x['part'] for ph in step['phases'] for x in ph if 'part' in x}
        step['notes'] = [txt for m, pre, txt in NOTES if (m in (None, mod)) and any(short(n).startswith(pre) for n in moved)
                         and any(short(bb['part']).startswith(pre) for bb in step['blocked'])]
        rows.append(step)
        short_tools = [r for r in step.get('tools', []) if r['reach_mm'] < 20]
        print(mod, key, sum(len(p) for p in step['phases']), 'items,', len(step['blocked']), 'blocked,',
              len(step.get('tools', [])), 'tools,', len(short_tools), 'short:', [(short(r['part']), r['reach_mm'], r['first_hit']) for r in short_tools], flush=True)
    missing = sorted(parts - done)
    assert not missing, (mod, missing)
    return mod, rows


# ---------------------------------------------------------------- meshes (as cad/source/build_viewer.py)
def pack(mods):
    mesh = {p['name']: p for p in json.load(gzip.open(C / 'cache/review-mesh.json.gz', 'rt'))}
    out = {}
    for mod in mods:
        names = sorted(n for n, q in Q.items() if q['module'] == mod and q['kind'] != 'RESERVE')
        lo = [min(Q[n]['bounds_mm'][i] for n in names) - 1 for i in range(3)]
        hi = [max(Q[n]['bounds_mm'][i + 3] for n in names) + 1 for i in range(3)]
        sc = [(hi[i] - lo[i]) / 65535 for i in range(3)]
        verts, i16, i32, parts = bytearray(), bytearray(), bytearray(), []
        for n in names:
            tri = mesh[n]['tri']; grid = 0.30 if len(tri) > 20000 else 0.05
            vmap, vs, fs = {}, [], []
            for t in tri:
                ii = []
                for p in t:
                    k = tuple(round(p[i] / grid) for i in range(3))
                    j = vmap.get(k)
                    if j is None:
                        j = vmap[k] = len(vs); vs.append([k[i] * grid for i in range(3)])
                    ii.append(j)
                if len(set(ii)) == 3:
                    fs.append(ii)
            vo = len(verts) // 6
            for p in vs:
                verts += struct.pack('<3H', *[max(0, min(65535, round((p[i] - lo[i]) / sc[i]))) for i in range(3)])
            w = len(vs) > 65535
            io = len(i32) // 4 if w else len(i16) // 2
            for t in fs:
                if w:
                    i32 += struct.pack('<3I', *t)
                else:
                    i16 += struct.pack('<3H', *t)
            parts.append(dict(n=n, vo=vo, vc=len(vs), io=io, ic=len(fs) * 3, w=int(w)))
        b64 = lambda b: base64.b64encode(bytes(b)).decode()
        out[mod] = dict(lo=[lo[0] - MX[mod], lo[1], lo[2]], sc=sc, verts=b64(verts), i16=b64(i16), i32=b64(i32), parts=parts)
    return out


if __name__ == '__main__':
    import hashlib
    assert hashlib.sha256((C / 'MASCOT.step').read_bytes()).hexdigest() == M['source_step_sha256'], 'run unpack_step.py'
    mods = ['HEAD', 'CHEST', 'ABDOMEN']
    with ProcessPoolExecutor(3) as ex:
        plans = dict(ex.map(plan, mods))
    plate = {}
    L = json.loads((O / 'layout/layout-checks.json').read_text())
    for p in L['modules']:
        for r in p['rows']:
            plate[r['name']] = f"{KO[p['module']]} {p['plate']}"
    geo = pack(mods)
    data = dict(revision=M['revision'], sha=M['source_step_sha256'], modules=[], stage_roof=STAGE_ROOF)
    for mod in mods:
        steps = plans[mod]
        info = {}
        for n in {x['part'] for s in steps for ph in s['phases'] for x in ph if 'part' in x}:
            info[n] = dict(l=label(n), c=cls(n), pl=plate.get(n), r=Q[n]['role'])
        data['modules'].append(dict(key=mod, ko=KO[mod], x=MX[mod], stage_gate=stage_gate(mod) if mod in GATE_S else None, steps=steps, info=info, geo=geo[mod]))
    blocked = sum(len(s['blocked']) for m in data['modules'] for s in m['steps'])
    tpl = (O / 'source/assembly_template.html').read_text()
    js = json.dumps(data, ensure_ascii=False, separators=(',', ':')); assert '</script' not in js
    page = tpl.replace('/*DATA*/null', js)
    (O / 'Assembly-Guide.html').write_text(page)
    print('Assembly-Guide.html', round(len(page) / 1e6, 2), 'MB;', blocked, 'blocked paths')
