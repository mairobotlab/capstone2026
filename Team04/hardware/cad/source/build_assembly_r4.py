"""R4: the R3 prints made easy to assemble and robust (user, 2026-11-06: no nut pushed into a narrow gap; use the
standoffs, bolts and nuts they have and the hardware bundled with the parts; nothing thin; a sturdy robot).

Motor caps (6 lower plates, 6 caps): the M3x30 now goes in from BELOW, through the floor and the motor block, into
a regular nut dropped into an open hex recess on top of the cap. Nothing to slide into the 2.6 mm track (R2/R3),
which is filled; the caps can be re-tightened from under the robot with the roof on. The ears still stop on the
block after squeezing the can by SQUEEZE; the squeeze steps sit on whole 0.2 mm print layers (the cap prints top
down, so its squeeze is a layer count: 0.10 and 0.25 printed the same).

Columns (18 FIT0064 standoffs) hang from the roof: female end down on an M3x8 from below through the lower plate's
floor (R2's bottom collars and their loose nuts are gone; the floor is flat and solid under each head), male stud up
through the roof into a regular nut dropped into a recess on the roof top (2.0 mm web: a stud of 4.4 mm or more takes
the whole nut). Both ends go in from where the hands are; the roof comes off with 6 bolts from below.

Roofs: the slot over the H/A lower_R gate support had zero clearance on three faces (ABDOMEN's ended in a 0.36 mm
wall) and gets 0.2 mm a face; the camera slot goes from 25.0 to 25.6 mm for a 25 mm board; the battery rims rise
from z 74 to z 82 (outer, inner, front; the column-bolt notch and the low lead end stay) so the pack cannot hop
out; the hook-axle nut pocket (sealed behind 0.02 mm skins, for a thin nut nobody has) opens through the outer ear
face for a regular nut pressed in from outside; the hook-axle ears (2 x 6 mm posts, 21 MPa when a docked train is
lifted by one end) widen to 12 mm below the axle (x 126-138, up to z 84); the docking catch (CHEST, ABDOMEN) becomes
a Ø5 bar printed between its ears, so there is nothing to assemble there (R36J: M3x12, sleeve, two washers, thin
nut held loose in a 6 mm gap); the 1.0 mm AprilTag fin (HEAD, CHEST) gets a brace behind it.

Hooks (HEAD, CHEST): between the hook body (y -30.29) and the A076 wheel face (y -36) the horn was two Ø4.8 tubes
with 0.8 mm walls and nothing to seat on the wheel, so tightening the horn bolts pulled the wheel off its spline.
Each tube gets a Ø6.5 collar down to the wheel face (y -36); the Ø4.8 positive-drive spigots stay below it. The
horn bolts (M3x20) need a 1 mm printed washer under the head (the trial pack has them), else their tips touch the
servo case from 26 deg of opening.

Small parts printed with the set (no washers, sleeves or thin nuts are owned): ten Ø5.8/Ø3.4 x 1.0 washers under the
hook horn bolt heads (M3x20) and the gate horn bolt heads (M3x12), and Ø3.4-bore x 5.8 axle tubes (outer Ø5.0-5.3, the
trial picks one) in place of the steel sleeve + two washers on the hook axles (5.8 < the 6.0 ear gap, so the bolt
cannot squeeze the ears onto the hook). The docking catch is a printed Ø5 bar. The sealed Ø4.2 void in the
CHEST and ABDOMEN lower_L (R36J) is filled.

Gates (HEAD, ABDOMEN): back to R36J's two prints, flap and hinge (R2's one-piece gate stood 64 mm tall on a 3 mm edge
with its centre of mass at that edge and needed support inside its 100 mm bore; the flap now prints flat and strong,
the hinge on its spine), joined by 4 M3x8 countersunk with regular nuts in the hinge's 2.6 mm pockets. The roof caps
the journals: the lower plates' bearing towers end at z 64 and roof strips fill over them, so the 4 M3x20 cross bolts
and their nuts are gone. HEAD's 3 x 3.4 mm stop arm (servo stall across its layers) is cut off: the gate stops on the
roof at 94 deg if driven past 90.

M2.5 nuts (Pi, MDD3A, lidar plate: 12 per roof): one feature everywhere, a hex pocket open on the roof's underside
(its bed face) with a 0.3 mm lead-in, sized as a press fit by the trial ladder: press the nuts in with the roof upside
down before it goes on the columns. The Pi pockets lose their side slots (nuts slid in from the side), the MDD3A nuts
leave their slotted bosses (pushed into a 2.3 mm slot) for the same pocket under the roof.

Servo seats (HEAD/CHEST roofs, HEAD/ABDOMEN lower_L): the A076-B clamp's lugs are LEGO beam ends, 7.9 mm thick and
flush with the clamp plate, not the full-height ears R36J drew, so its M4x25 could clamp nothing. The servo now sits
clamp plate down on its seat (shaft = seat + 8.48: hooks z 79.52, gates z 51.52) and is held by the kit's own LEGO
friction pegs (4 per kit, one per lug) in printed peg holes; the M4 holes and nut slots are filled. Clamp A goes on
the gates, clamp B on the hooks (plate down, the shaft nearer the right lug = gate).

Bed faces (a first-layer bulge of up to 0.3 mm): in the roof's first 0.3 mm, 0.4 mm of room round everything of the
lower plates that rises into the roof (keys, H/A gate supports), worked out from the lower plates themselves; the
four blind 9 x 0.8 mm slots in the battery rims (0.6 mm skins, no mating part) are filled. Lidar plates: the plate
is 3 mm thick and tilted 0.82 deg, so its front recesses were 0.5 mm deep; they become clearance and the plate
locates on the rear two (Ø7 lead-in, then 1 mm of Ø6.4 on the Ø5.8 bosses), whose 0.8 mm wall to the plate edge
becomes 1.7 mm. Still set the slicer's elephant-foot compensation (about 0.15 mm), the same for trials and parts.

    conda run -n mascot python hardware/cad/source/build_assembly_r4.py
"""
import hashlib
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh

import cadlib as B
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape
from prototype_motor_can_clamp import export_stl, placement, rigid
from step_io import read_parts

HW = Path(__file__).resolve().parents[2]
CAD = HW / 'cad'
R2 = CAD / 'prototypes/easy-assembly-r2'
R3 = CAD / 'prototypes/easy-assembly-r3'
OUT = CAD / 'prototypes/easy-assembly-r4'
SUPPLIER = HW / 'parts/research/DCGM-N20-12V-EN-200RPM-3D/DCGM-N20-12V-EN-200RPM/GM12-N20-BBR-298-10D.STEP'
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
SIDES = {1: 'L', -1: 'R'}
INDEX = json.loads((CAD / 'model-index.json').read_text())['parts']

# Motor cap, HEAD's +y motor in assembly mm (the other five are placed copies)
X_BOLTS, Y_BOLT = (63.0, 87.0), 79.75
FLOOR_UNDER = 10.0                   # floor underside under the bolts (10.0-10.1 in R3: the head may sit 0.1 low)
TOP = 39.0                           # cap top, unclamped
NUT_AF, NUT_H = 5.8, 2.6             # recess for a regular M3 nut (AF 5.5 x 2.4), flats facing +-x
SQUEEZE = 0.4                        # set by the trial; the trial caps are 0.2 / 0.4 / 0.6 (1 / 2 / 3 grooves)
MOTOR_REGION = (52, 98, 60, 97, 7, 45)

# Servo seats: (seat footprint x0,x1,y0,y1; fill from z; shaft z; lug axis x,y; peg hole horizontal in print)
PLATE_TO_SHAFT = 8.48                 # A076 drawing: clamp-plate face to the output shaft
PEG_D = {False: 4.9, True: 5.0}       # peg hole dia printed vertical / horizontal (to be set from the trial ladder)
PEG_DEPTH, PEG_CB_D, PEG_CB_H = 8.2, 6.4, 0.9   # LEGO friction peg: 7.9 per side, collar in the counterbores
HOOK_SEATS = [((106.12, 115.12, -64.69, -55.69), 67.0, 88.0, (110.62, -60.19)),
              ((138.12, 147.12, -64.69, -55.69), 67.0, 88.0, (142.62, -60.19))]
GATE_SEATS = [((10.92, 19.62, 72.69, 81.69), 41.48, 60.0, (15.12, 77.19)),
              ((42.62, 51.32, 72.69, 81.69), 41.48, 60.0, (47.12, 77.19))]
SEATS = {'HEAD_upper_base': (HOOK_SEATS, 0.0, False), 'CHEST_upper_base': (HOOK_SEATS, 150.0, False),
         'HEAD_lower_L': (GATE_SEATS, 0.0, True), 'ABDOMEN_lower_L': (GATE_SEATS, 398.5, True)}
SERVO = {'HEAD_upper_base': 'HEAD_M5_A076B_bracket_servo', 'CHEST_upper_base': 'CHEST_M5_A076B_bracket_servo',
         'HEAD_lower_L': 'HEAD_GATE_M5_A076B', 'ABDOMEN_lower_L': 'ABDOMEN_GATE_M5_A076B'}


def servo_seats(part, name):
    seats, dx, horizontal = SEATS[name]
    for (x0, x1, y0, y1), z_fill, z_shaft, (lx, ly) in seats:
        x0, x1, lx, top = x0 + dx, x1 + dx, lx + dx, z_shaft - PLATE_TO_SHAFT
        part = B.fuse(part, B.box(x0, x1, y0, y1, z_fill, top))                      # M4 hole and nut slot
        part = B.cut(part, B.box(x0 - .01, x1 + .01, y0 - .01, y1 + .01, top, top + .6),   # seat down to the plate
                     B.cylz(lx, ly, top - PEG_DEPTH, PEG_D[horizontal] / 2, PEG_DEPTH + .1),
                     B.cylz(lx, ly, top - PEG_CB_H, PEG_CB_D / 2, PEG_CB_H + .1))
    return part


def check_servo_seats(new, old):
    rows = {}
    for name, (seats, dx, horizontal) in SEATS.items():
        part = new[name]
        top = seats[0][2] - PLATE_TO_SHAFT
        pegs = [B.cylz(lx + dx, ly, top - 7.9, 2.4, 15.8) for _, _, _, (lx, ly) in seats]
        env = load(CAD / 'cache' / f'{SERVO[name]}.brep')
        env = B.move(env, 0, 0, top - B.bounds(env)[2])
        skip = ('kit_bolt_M4', 'kit_nut_M4', 'gate_mount_bolt_M4', SERVO[name], 'motor_cap', 'N20_12V_EN_REF')
        row = {'valid_single_solid': BRepCheck_Analyzer(part).IsValid() and B.n_solids(part) == 1,
               'seat_top_z': top, 'shaft_z': top + PLATE_TO_SHAFT,
               'pegs_in_part_mm3': sum(overlap(pg, part) for pg in pegs),
               'servo_on_seat_in_part_mm3': overlap(env, part),
               'servo_vs_other_prints': {n: v for n, s in new.items() if n != name if (v := overlap(env, s)) > 1e-6},
               'servo_vs_master_hardware': {n: v for n, s in master_near(B.bounds(env), skip=skip).items()
                                            if (v := overlap(env, s)) > 1e-6}}
        row['pass'] = (row['valid_single_solid'] and row['pegs_in_part_mm3'] < 1e-3
                       and row['servo_on_seat_in_part_mm3'] < 1e-3 and not row['servo_vs_other_prints']
                       and not row['servo_vs_master_hardware'])
        rows[name] = row
        print('servo seat', name, 'pass' if row['pass'] else 'FAIL',
              {k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items() if k != 'pass'}, flush=True)
    return rows


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    shape = TopoDS_Shape()
    assert BRepTools.Read_s(shape, str(path), BRep_Builder()) and BRepCheck_Analyzer(shape).IsValid(), path
    return shape


def hexz(x, y, af, z0, z1, corners_on_y=True):
    r = af / math.sqrt(3)
    start = 90 if corners_on_y else 0
    return B.prism_xy([(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))
                       for a in range(start, start + 360, 60)], z0, z1)


def motor_lower(rail, dx, side):
    """Fill R3's nut track (both bolts) and R3's 0.1 mm dimples under the old holes; keep the Ø3.3 bolt holes."""
    put = lambda s: placement(s, dx, side)
    fills = [B.box(60.0, 66.45, 75.0, 93.4, 14.0, 16.8), B.box(83.55, 90.0, 75.0, 93.4, 14.0, 16.8)]
    fills += [B.cylz(x, 90.5, 10.0, 1.75, 0.2) for x in X_BOLTS]        # flush with the floor underside z 10.0
    fills += [B.box(x - 3.5, x + 3.5, Y_BOLT - 3.25, Y_BOLT + 3.25, 10.0, 10.15) for x in X_BOLTS]   # flat under the heads
    rail = B.fuse(rail, *[put(s) for s in fills])
    return B.cut(rail, *[put(B.cylz(x, Y_BOLT, 9.9, 1.65, 20.2)) for x in X_BOLTS])


def motor_cap(squeeze, marks):
    """Ears (x 58.5-68 / 82-91.5, y 74.5-85) stop on the motor block after squeezing a nominal Ø12 can by
    `squeeze`; the R6 bridge (y 76-83.5) is the only face on the can. A regular M3 nut drops into the open
    recess on top of each ear (0.3 mm lead-in against the bed's first-layer flare, since the cap prints top
    down). `marks` dimples on the +x ear's +y face tell the squeezes apart."""
    z0 = 30.0 + squeeze
    cap = B.fuse(B.box(58.5, 68, 74.5, 85.0, z0, TOP), B.box(82, 91.5, 74.5, 85.0, z0, TOP),
                 B.cut(B.box(68, 82, 76.0, 83.5, 33.5, TOP), B.cyly(75, 75.9, 30, 6.0, 7.7)))
    cuts = []
    for x in X_BOLTS:
        cuts += [B.cylz(x, Y_BOLT, z0 - .1, 1.65, TOP - z0 + .2),
                 hexz(x, Y_BOLT, NUT_AF, TOP - NUT_H, TOP + .1, corners_on_y=True),
                 hexz(x, Y_BOLT, NUT_AF + .6, TOP - .3, TOP + .1, corners_on_y=True)]
    cuts += [B.cyly(84.5 + 2 * k, 84.5, (z0 + TOP) / 2, .6, .6) for k in range(marks)]      # dimples, not grooves (fins)
    return B.cut(cap, *cuts)


def motor_nut(x, squeeze):
    """The nut resting in the recess of a tightened cap (cap moved down by squeeze)."""
    z = TOP - NUT_H - squeeze
    return B.cut(hexz(x, Y_BOLT, 5.5, z, z + 2.4, corners_on_y=True), B.cylz(x, Y_BOLT, z - .1, 1.5, 2.6))


def motor_bolt(x):
    """M3x30 socket head from below: head Ø5.5 x 3 under the floor, 30 mm of thread up through the nut."""
    return B.fuse(B.cylz(x, Y_BOLT, FLOOR_UNDER - 3.0, 2.75, 3.0), B.cylz(x, Y_BOLT, FLOOR_UNDER, 1.5, 30.0))


def gap(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    d.Perform()
    assert d.IsDone()
    return d.Value()


def overlap(a, b):
    v = B.common_volume(a, b)
    if v is None:
        raise ValueError('Boolean failed: not a pass')
    return max(0.0, v)


def battery(module):
    return load(CAD / 'cache' / f'{module}_VEGA650_BODY.brep')


def master_near(bounds, pad=1.0, skip=('motor_cap', 'N20_12V_EN_REF')):
    """R36J purchased parts, references and cable reserves near bounds (printed parts are checked separately)."""
    out = {}
    for n, p in INDEX.items():
        b = p['bounds_mm']
        if p['kind'] == 'PRINT' or any(s in n for s in skip):
            continue
        if all(b[k] < bounds[k + 3] + pad and b[k + 3] > bounds[k] - pad for k in range(3)):
            out[n] = load(CAD / 'cache' / f'{n}.brep')
    return out


# Column collars (lower plates): stud down from the shoulder seat z 14.0 into a regular nut in a bottom-open pocket
COLUMN_XY = [(5, 74), (92, 53), (112, 53), (5, -74), (92, -53), (112, -53)]   # +0.5 in y at (112,-53) on HEAD/CHEST
COLUMN_NUT_AF, COLUMN_CEILING, SHOULDER_Z = 5.8, 12.0, 14.0


def column_axes(module, letter):
    dx = MODULES[module]
    for xl, y in COLUMN_XY:
        if (y > 0) == (letter == 'L'):
            yield dx + xl, (y + .5 if module in ('HEAD', 'CHEST') and (xl, y) == (112, -53) else y)


def hex_mf(x, y, af, z0, z1):
    """The column pockets' hexagon (corners on +-y), as prototype_mf_column_joint.hexz."""
    r = af / math.sqrt(3)
    return B.prism_xy([(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a))) for a in range(30, 390, 60)], z0, z1)


def column_lower(part, module, letter):
    """Remove the bottom collar, fill its nut pocket, keep the Ø3.3 hole: the M3x8 head bears flat at z 10.05."""
    for x, y in column_axes(module, letter):
        part = B.cut(part, B.cylz(x, y, 7.9, 4.6, 2.15))
        part = B.fuse(part, B.cylz(x, y, 10.05, 3.6, 3.95))
        part = B.cut(part, B.cylz(x, y, 9.9, 1.65, 4.2))
    return part


def roof_column_axes(module):
    dx = MODULES[module]
    for xl, y in COLUMN_XY:
        yield dx + xl, (y + .5 if module in ('HEAD', 'CHEST') and (xl, y) == (112, -53) else y), (xl, y) == (112, -53)


def roof_nut_recess(x, y, flats_on_y, af=COLUMN_NUT_AF, z0=66.0, z1=68.1):
    return hexz(x, y, af, z0, z1, corners_on_y=not flats_on_y)


def check_columns(new):
    """Lower: M3x8 head (Ø5.5 x 3) under the floor and its thread up through the floor into the standoff; roof: the
    nut in its recess, its drop-in path, the stud (Ø3, up to s 6) through the roof and nut; the heads against every
    other print of the docked train; the stud tips against the battery."""
    rows = {}
    others = list(new.values())
    for module in MODULES:
        res = []
        for letter in 'LR':
            name = f'{module}_lower_{letter}'
            part = new[name]
            for x, y in column_axes(module, letter):
                head = B.cylz(x, y, 10.05 - 3.0, 2.75, 3.0)
                bolt = B.fuse(head, B.cylz(x, y, 10.05, 1.5, 8.0))
                res.append({'lower_axis': [x, y], 'bolt_in_plate_mm3': overlap(bolt, part),
                            'head_bears_on_floor_gap_mm': gap(head, part),
                            'head_vs_other_prints_mm3': sum(overlap(head, o) for o in others if o is not part)})
        roof = new[f'{module}_upper_base']
        bat = battery(module)
        for x, y, flats in roof_column_axes(module):
            nut = B.cut(roof_nut_recess(x, y, flats, 5.5, 66.0, 68.4), B.cylz(x, y, 65.9, 1.5, 2.7))
            stud = B.cylz(x, y, 64.0, 1.5, 6.0)
            res.append({'roof_axis': [x, y], 'nut_in_roof_mm3': overlap(nut, roof),
                        'nut_drop_in_path_mm3': sum(overlap(B.move(nut, 0, 0, d), roof) for d in (1.0, 3.0, 5.0)),
                        'stud6_in_roof_mm3': overlap(stud, roof), 'stud6_tip_to_battery_mm': gap(stud, bat)})
        ok = all(r.get('bolt_in_plate_mm3', 0) < 1e-3 and r.get('head_bears_on_floor_gap_mm', 0) < .06
                 and r.get('head_vs_other_prints_mm3', 0) < 1e-3 and r.get('nut_in_roof_mm3', 0) < 1e-3
                 and r.get('nut_drop_in_path_mm3', 0) < 1e-3 and r.get('stud6_in_roof_mm3', 0) < 1e-3 for r in res)
        rows[module] = {'joints': res, 'pass': ok}
        print('columns', module, 'pass' if ok else 'FAIL', [r for r in res if not (r.get('bolt_in_plate_mm3', 0) < 1e-3 and r.get('nut_in_roof_mm3', 0) < 1e-3)], flush=True)
    return rows


def hex_y(x, z, af, y0, y1):
    """Hexagonal prism along y, corners on +-z (prints self-supporting in a roof that lies flat)."""
    r = af / math.sqrt(3)
    return B.prism_xz([(x + r * math.cos(math.radians(a)), z + r * math.sin(math.radians(a))) for a in range(90, 450, 60)], y0, y1)


RIM_SLOTS = [(15.0, -66.0), (47.0, -66.0), (15.0, -102.0), (47.0, -102.0)]   # R36J: 9.0 x 0.8, z 64-70.1, no mate


def rim_slot(x, y, dx, pad=.05):
    return (x + dx - pad, x + dx + 9.0 + pad, y - .4 - pad, y + .4 + pad, 64.0, 70.1 + pad)


LEAD_R, LEAD_H = 0.4, 0.3            # bed-face lead-ins: radial room and height (first-layer bulge up to 0.3)


def roof_mouths(roof, lowers, module):
    """Within LEAD_H of the roof's underside (the bed face) the roof keeps LEAD_R from everything of the lower plates
    that rises into it (keys, the H/A gate supports), so a first-layer bulge cannot stop the roof going on."""
    dx = MODULES[module]
    win = B.box(dx - 2, dx + 152, -110, 110, 64.05, 64.0 + LEAD_H)
    rising = [s for low in lowers if B.volume(s := B.common(low, win)) > 1e-6]
    rising = B.fuse(*rising) if len(rising) > 1 else rising[0]
    rising = B.fuse(rising, B.move(rising, 0, 0, -.2))                              # down through the bed face
    grown = B.fuse(*[B.move(rising, LEAD_R * math.cos(k * math.pi / 8), LEAD_R * math.sin(k * math.pi / 8), 0) for k in range(16)])
    regions, e = [], TopExp_Explorer(grown, TopAbs_SOLID)
    while e.More():
        b = B.bounds(e.Current())
        regions.append(B.box(b[0] - 1, b[3] + 1, b[1] - 1, b[4] + 1, 63.5, 64.8))
        print('roof mouth', module, [round(v, 2) for v in b], flush=True)
        e.Next()
    return B.cut(roof, grown), regions


def roof_fixes(part, module):
    """Returns (part, {fix: [region boxes]})."""
    dx = MODULES[module]
    regions, adds, cuts = {}, [], []
    if module in ('HEAD', 'ABDOMEN'):
        x0, x1 = (18.9, 51.1) if module == 'HEAD' else (417.4, 449.6)
        slot = [B.box(x0 - .2, x0 + .02, -53.2, -39.0, 63.9, 68.05), B.box(x1 - .02, x1 + .2, -53.2, -39.0, 63.9, 68.05),
                B.box(x0 - .2, x1 + .2, -53.2, -52.98, 63.9, 68.05)]
        if module == 'ABDOMEN':
            slot.append(B.box(449.58, 450.1, -53.2, -39.0, 63.9, 68.05))      # the 0.36 mm end wall
        cuts += slot
        regions['gate_support_slot'] = [B.box(x0 - .5, x1 + 1.0, -53.5, -38.5, 63.5, 68.5)]
    for x, y, flats in roof_column_axes(module):
        cuts.append(roof_nut_recess(x, y, flats))
        regions.setdefault('column_nut_recesses', []).append(B.box(x - 4, x + 4, y - 4, y + 4, 65.5, 68.5))
    camera = [B.box(13.9 + dx, 23.1 + dx, 21.18, 21.52, 70.9, 95.1), B.box(13.9 + dx, 23.1 + dx, 46.48, 46.82, 70.9, 95.1)]
    cuts += camera
    regions['camera_slot'] = [B.box(13.5 + dx, 23.5 + dx, 20.9, 47.1, 70.5, 95.5)]
    rims = [B.box(4.0 + dx, 66.0 + dx, -103.0, -101.0, 73.9, 82.0), B.box(4.0 + dx, 66.0 + dx, -67.0, -65.0, 73.9, 82.0),
            B.cut(B.box(4.0 + dx, 6.0 + dx, -103.0, -65.0, 73.9, 82.0), B.box(3.9 + dx, 6.1 + dx, -79.5, -68.5, 73.8, 82.1))]
    # the notch is 11 mm (was 7.3) so a hex key end goes in straight to hold the (5, -74) column nut while the standoff is
    # turned in from below. Below z 73.9 the old Ø7.3 bore stays, so a finger does not reach the nut.
    # (A thicker front rim to keep the pack off that column's stud does not fit: the bay is 58 mm for a 57 mm pack.)
    adds += rims
    adds += [B.box(*rim_slot(x, y, dx)) for x, y in RIM_SLOTS]          # blind slots with 0.6 mm skins, open on the bed
    regions['battery_rims'] = [B.box(3.5 + dx, 66.5 + dx, -103.5, -64.5, 73.5, 82.5)]
    regions['battery_rim_slots'] = [B.box(14.5 + dx, 56.5 + dx, -103.0, -65.0, 63.5, 70.5)]
    if module in ('HEAD', 'CHEST'):
        hx = 132.0 + dx
        adds.append(B.cyly(hx, -33.45, 88.0, 4.25, 0.5))                      # boss: the pocket holds the whole nut
        cuts.append(hex_y(hx, 88.0, 5.8, -33.55, -31.05))
        regions['hook_axle_nut'] = [B.box(hx - 4.5, hx + 4.5, -33.7, -30.5, 83.5, 92.5)]
        adds += [B.box(hx - 6, hx + 6, -33.0, -31.0, 67.9, 84.0), B.box(hx - 6, hx + 6, -25.0, -23.0, 69.9, 84.0)]
        regions['hook_axle_ears'] = [B.box(hx - 6.5, hx + 6.5, -33.5, -22.5, 67.5, 84.5)]
        adds.append(B.box(62.0 + dx, 65.02 + dx, 29.4, 38.6, 67.9, 77.0))     # behind the tag fin (x 65-66)
        regions['tag_fin_brace'] = [B.box(61.5 + dx, 65.5 + dx, 29.0, 39.0, 67.5, 77.5)]
    if module in ('CHEST', 'ABDOMEN'):
        cx = 157.0 + dx - 150.0                               # the catch sits at local x 7 of the follower
        adds.append(B.cyly(cx, -31.05, 88.0, 2.5, 6.1))
        regions['catch_bar'] = [B.box(cx - 3, cx + 3, -31.5, -24.5, 85, 91)]
    if adds:
        part = B.fuse(part, *adds)
    return B.cut(part, *cuts), regions


def check_roofs(new):
    rows = {}
    for module, dx in MODULES.items():
        name = f'{module}_upper_base'
        roof = new[name]
        row = {'valid_single_solid': BRepCheck_Analyzer(roof).IsValid() and B.n_solids(roof) == 1}
        if module in ('HEAD', 'ABDOMEN'):
            low = new[f'{module}_lower_R']
            row['slot_shift_0p1_vs_lower_R_mm3'] = {f'{ax}{sg}': overlap(B.move(roof, *[sg * .1 if a == ax else 0 for a in 'xyz']), low)
                                                   for ax in 'xy' for sg in (1, -1)}
        pcb = load(CAD / 'cache' / f'{module}_B0176_PCB.brep')
        row['camera_pcb_gap_mm'] = gap(roof, pcb)
        bat = battery(module)
        row['battery_in_roof_mm3'] = overlap(bat, roof)
        row['battery_lift_to_clear_rims_mm'] = 82.0 - 70.0
        tool = B.cylz(5 + dx, -74, 69.5, 3.0, 40)            # countersunk column bolt (5,-74): head and driver from above
        row['column_bolt_5_-74_driver_path_mm3'] = overlap(tool, roof)
        row['rims_vs_master'] = {n: v for n, s in master_near((3.5 + dx, -103.5, 73.5, 66.5 + dx, -64.5, 82.5),
                                                               skip=('VEGA650_BODY', 'motor_cap', 'N20_12V_EN_REF')).items()
                                 if (v := overlap(B.common(roof, B.box(3.5 + dx, 66.5 + dx, -103.5, -64.5, 74.0, 82.5)), s)) > 1e-6}
        row['rim_slots_void_mm3'] = sum(B.volume(B.cut(B.box(*rim_slot(x, y, dx, pad=0)), roof)) for x, y in RIM_SLOTS)
        # first-layer bulge: the roof's bed-face layer moved 0.3 mm any way must not reach the lower plates
        bed = B.common(roof, B.box(dx - 2, dx + 152, -110, 110, 64.05, 64.0 + LEAD_H))
        lows = B.fuse(new[f'{module}_lower_L'], new[f'{module}_lower_R'])
        row['bed_layer_bulge_0p3_vs_lower_mm3'] = max(overlap(B.move(bed, .3 * math.cos(k * math.pi / 4), .3 * math.sin(k * math.pi / 4), 0), lows)
                                                      for k in range(8))
        if module in ('HEAD', 'CHEST'):
            hx = 132.0 + dx
            nut = B.cut(hex_y(hx, 88.0, 5.5, -33.45, -31.05), B.cyly(hx, -34, 88.0, 1.5, 4))      # face flush with the boss
            screw = load(CAD / 'cache' / f'{module}_OEM_M2_centre_screw_envelope.brep')
            row['hook_axle_nut_in_roof_mm3'] = overlap(nut, roof)
            row['hook_axle_nut_path_from_outside_mm3'] = sum(overlap(B.move(nut, 0, -d, 0), roof) for d in (1.0, 2.5, 4.0))
            row['hook_axle_nut_to_servo_centre_screw_mm'] = gap(nut, screw)
        ok = (row['valid_single_solid'] and row['camera_pcb_gap_mm'] >= .25 and row['battery_in_roof_mm3'] < 1e-3
              and row['rim_slots_void_mm3'] < 1e-3 and row['bed_layer_bulge_0p3_vs_lower_mm3'] < 1e-3
              and row['column_bolt_5_-74_driver_path_mm3'] < 1e-3 and not row['rims_vs_master']
              and all(v < 1e-3 for v in row.get('slot_shift_0p1_vs_lower_R_mm3', {}).values())
              and row.get('hook_axle_nut_in_roof_mm3', 0) < 1e-3 and row.get('hook_axle_nut_path_from_outside_mm3', 0) < 1e-3
              and row.get('hook_axle_nut_to_servo_centre_screw_mm', 1) >= .3)
        row['pass'] = ok
        rows[name] = row
        print('roof', module, 'pass' if ok else 'FAIL', {k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items() if k != 'pass'}, flush=True)
    return rows


# Hooks: axis along y through (132 + dx, z 88); horn bolts at (132, 96) and (140, 88) (+dx); wheel face y -36
HOOK_AXIS_XZ, HORN_XZ = (132.0, 88.0), ((132.0, 96.0), (140.0, 88.0))
HOOK_DX = {'HEAD': 0.0, 'CHEST': 150.0}
COLLAR_R, BORE_R = 3.25, 1.6125


def hook_collars(part, module):
    """Ø6.5 collars from the wheel face (y -36) to the body; Ø7 bosses through the body to the outer face (the lugs
    round the bolt holes had 0.8 mm walls); the claw and arm end brought out 0.25 mm to the outer face y -25.7 so
    the whole outer face lies on the bed (they started 0.25 mm above it, a 38 mm cantilever with no first layer)."""
    dx = HOOK_DX[module]
    part = B.fuse(part, *[B.cyly(x + dx, -36.0, z, COLLAR_R, 6.0) for x, z in HORN_XZ],
                  *[B.cyly(x + dx, -30.35, z, 3.5, 4.65) for x, z in HORN_XZ])
    slab = B.common(part, B.box(142.4 + dx, 170.0 + dx, -26.06, -25.96, 70.0, 100.0))
    part = B.fuse(part, slab, *[B.move(slab, 0, d, 0) for d in (.08, .16, .26)])
    return B.cut(part, *[B.cyly(x + dx, -37.6, z, BORE_R, 12.0) for x, z in HORN_XZ])     # the bore, all the way through


def check_hooks(new, old):
    rows = {}
    for module, dx in HOOK_DX.items():
        name = f'{module}_direct_hook'
        hook, hook0 = new[name], old[name]
        ax = (HOOK_AXIS_XZ[0] + dx, 0.0, HOOK_AXIS_XZ[1])
        # opening direction: the one in which R2's hook (R36J-verified motion) clears its own roof all the way
        roof = new[f'{module}_upper_base']
        hit = {sg: sum(overlap(B.rot(hook0, ax, (0, 1, 0), sg * d), roof) for d in (30, 50, 70)) for sg in (1, -1)}
        sign = min(hit, key=hit.get)
        servo = B.move(load(CAD / 'cache' / f'{module}_M5_A076B_bracket_servo.brep'), 0, 0, -0.36)
        still = {f'{module}_upper_base': new[f'{module}_upper_base'], 'servo_lowered': servo}
        for n in (f'{module}_hook_axle', f'{module}_hook_sleeve', f'{module}_UBEC5A_0', f'{module}_OEM_M2_centre_screw_envelope'):
            still[n] = load(CAD / 'cache' / f'{n}.brep')
        still['hook_axle_nut_regular'] = B.cut(hex_y(ax[0], 88.0, 5.5, -33.45, -31.05), B.cyly(ax[0], -34, 88.0, 1.5, 4))
        still['hook_axle_tube'] = B.cut(B.cyly(ax[0], -30.9, 88.0, 2.65, 5.8), B.cyly(ax[0], -31, 88.0, 1.7, 6))
        for n in ('lower_L', 'lower_R'):
            still[f'{module}_{n}'] = new[f'{module}_{n}']
        follower = 'CHEST' if module == 'HEAD' else 'ABDOMEN'
        for n in ('upper_base', 'lower_L', 'lower_R'):
            still[f'{follower}_{n}'] = new[f'{follower}_{n}']
        # what turns with the hook: the A076 wheel, the horn bolts with the printed 1 mm washers, regular nuts
        moving = [load(CAD / 'cache' / f'{module}_M5_A076B_wheel.brep')]
        for x, z in HORN_XZ:
            x += dx
            moving += [B.cyly(x, -44.7, z, 1.5, 20.0),                                                       # M3x20 shank
                       B.cyly(x, -24.7, z, 2.75, 3.0), B.cut(B.cyly(x, -25.7, z, 2.9, 1.0), B.cyly(x, -26, z, 1.7, 2)),
                       B.cut(hex_y(x, z, 5.5, -44.4, -42.0), B.cyly(x, -45, z, 1.5, 4))]
        keeper = B.cut(B.cyly(ax[0], -44.0, 88.0, 12.0, 2.0), B.cyly(ax[0], -44.1, 88.0, 4.3, 2.2))
        moving.append(keeper)
        moving = B.fuse(*moving)
        worse, worst = {}, {}
        for deg in range(0, 76, 3):
            a = sign * deg
            h, h0 = B.rot(B.fuse(hook, moving), ax, (0, 1, 0), a), B.rot(B.fuse(hook0, moving), ax, (0, 1, 0), a)
            for n, sh in still.items():
                v, v0 = overlap(h, sh), overlap(h0, sh)
                if v > v0 + 1e-3:
                    worse.setdefault(n, []).append((deg, round(v, 4), round(v0, 4)))
                if v > 1e-3:
                    worst[n] = max(worst.get(n, 0.0), v)
        wheel = load(CAD / 'cache' / f'{module}_M5_A076B_wheel.brep')
        row = {'valid_single_solid': BRepCheck_Analyzer(hook).IsValid() and B.n_solids(hook) == 1,
               'opening_sign': sign, 'r2_hook_roof_overlap_by_sign': hit, 'collar_to_wheel_face_gap_mm': gap(hook, wheel),
               'collisions_new_vs_r2_hook': worse, 'any_overlap_r4_mm3': worst}
        row['pass'] = row['valid_single_solid'] and not worse and row['collar_to_wheel_face_gap_mm'] < .05
        rows[name] = row
        print('hook', module, 'pass' if row['pass'] else 'FAIL', row, flush=True)
    return rows


# Gates: axis along y through (ax, z 60); bearing towers of the lower plates at |y| 39.9-44.6 above z 64
GATE_AX = {'HEAD': 36.5, 'ABDOMEN': 435.0}
GATE_STRIPS = {'HEAD': [(18.0, 55.0, 40.1, 44.4), (18.0, 55.0, -44.4, -40.1)],
               'ABDOMEN': [(419.6, 450.0, 40.1, 44.4), (416.5, 450.0, -44.4, -40.1)]}
HEAD_ARM = [(33.0, 40.0, -50.1, -46.75, 44.0, 57.95), (33.0, 40.0, -46.8, -46.55, 44.0, 54.0)]


def gate_towers(part, module, letter):
    ax, sg = GATE_AX[module], (1 if letter == 'L' else -1)
    y0, y1 = sorted((sg * 39.9, sg * 44.6))
    return B.cut(part, B.box(ax - 19, ax + 19, y0, y1, 64.0, 75.0)), B.box(ax - 19.5, ax + 19.5, y0 - .5, y1 + .5, 63.5, 75.5)


def gate_strips(roof, module):
    boxes = [B.box(x0, x1, y0, y1, 64.0, 68.0) for x0, x1, y0, y1 in GATE_STRIPS[module]]
    return B.fuse(roof, *boxes), [B.box(x0 - .5, x1 + .5, y0 - .5, y1 + .5, 63.5, 68.5) for x0, x1, y0, y1 in GATE_STRIPS[module]]


def check_gates(new, old_r36j):
    rows = {}
    for module, ax in GATE_AX.items():
        flap, hinge = new[f'{module}_gate_flap'], new[f'{module}_gate_hinge']
        row = {'valid_single_solids': all(BRepCheck_Analyzer(x).IsValid() and B.n_solids(x) == 1 for x in (flap, hinge))}
        if module == 'HEAD':
            row['arm_removed_mm3'] = B.volume(old_r36j['HEAD_gate_hinge']) - B.volume(hinge)
        # joint: regular nuts where R36J had thin ones, M3x8 countersunk from the flap face
        nuts = []
        for n, p in INDEX.items():
            if n.startswith(f'{module}_gate_joint_nut'):
                b = p['bounds_mm']                                     # R36J's thin nut: axis x, corners on +-y
                yc, zc = (b[1] + b[4]) / 2, (b[2] + b[5]) / 2
                x0 = b[0] if module == 'HEAD' else b[3] - 2.4          # bears on the face toward the screw head
                r = 5.5 / math.sqrt(3)
                hexagon = [(x0, yc + r * math.cos(math.radians(a)), zc + r * math.sin(math.radians(a))) for a in range(0, 360, 60)]
                nuts.append(B.cut(B.prism(hexagon, (2.4, 0, 0)), B.cylx(x0 - .1, yc, zc, 1.5, 2.6)))
        row['regular_joint_nuts_in_hinge_mm3'] = sum(overlap(n, hinge) for n in nuts)
        row['regular_joint_nuts_in_flap_mm3'] = sum(overlap(n, flap) for n in nuts)
        # sweep: the whole unit turns about (ax, z 60) along y
        moving = B.fuse(flap, hinge, load(CAD / 'cache' / f'{module}_gate_OEM_wheel.brep'))
        moving0 = B.fuse(old_r36j[f'{module}_gate_flap'], old_r36j[f'{module}_gate_hinge'], load(CAD / 'cache' / f'{module}_gate_OEM_wheel.brep'))
        servo = load(CAD / 'cache' / f'{module}_GATE_M5_A076B.brep')
        servo = B.move(servo, 0, 0, (60.0 - PLATE_TO_SHAFT) - B.bounds(servo)[2])
        still = {f'{module}_upper_base': new[f'{module}_upper_base'], f'{module}_lower_L': new[f'{module}_lower_L'],
                 f'{module}_lower_R': new[f'{module}_lower_R'], 'servo_on_new_seat': servo}
        bottom = lambda sh, a: B.bounds(B.rot(sh, (ax, 0, 60), (0, 1, 0), a))
        out_sign = -1 if module == 'HEAD' else 1                          # HEAD opens to the front (-x), ABDOMEN to the rear
        sign = 1 if (bottom(flap, 30)[0] + bottom(flap, 30)[3]) / 2 * out_sign > (bottom(flap, -30)[0] + bottom(flap, -30)[3]) / 2 * out_sign else -1
        worse, worst = {}, {}
        for deg in list(range(-2, 91, 3)) + [90]:
            m, m0 = B.rot(moving, (ax, 0, 60), (0, 1, 0), sign * deg), B.rot(moving0, (ax, 0, 60), (0, 1, 0), sign * deg)
            for n, sh in still.items():
                v, v0 = overlap(m, sh), overlap(m0, sh)
                if v > v0 + 1e-3:
                    worse.setdefault(n, []).append((deg, round(v, 3), round(v0, 3)))
                if v > 1e-3:
                    worst.setdefault(n, []).append((deg, round(v, 3)))
        row.update({'opening_sign': sign, 'collisions_new_vs_r36j_gate': worse, 'overlaps_by_angle_mm3': worst})
        # the roof keeps the journals down; the roof comes down onto the finished gate without touching it
        row['gate_lifted_0p6_hits_roof_mm3'] = overlap(B.move(moving, 0, 0, .6), new[f'{module}_upper_base'])
        row['roof_lowered_onto_gate_mm3'] = max(overlap(B.move(new[f'{module}_upper_base'], 0, 0, d), moving) for d in (0.0, 0.5, 2.0, 5.0, 10.0, 20.0))
        row['pass'] = (row['valid_single_solids'] and row['regular_joint_nuts_in_hinge_mm3'] < 1e-3
                       and row['regular_joint_nuts_in_flap_mm3'] < 1e-3 and not worse
                       and row['gate_lifted_0p6_hits_roof_mm3'] > .05 and row['roof_lowered_onto_gate_mm3'] < 1e-3)
        rows[module] = row
        print('gate', module, 'pass' if row['pass'] else 'FAIL', row, flush=True)
    return rows


# M2.5 nuts under the roof (module-local x): Pi with its side slot (+1 toward y < 43.5, -1 toward the roof edge),
# lidar plate, MDD3A (in a slotted boss at z 68-70.3 until R4)
PI_NUTS = [(58.5, 43.5, 'in'), (58.5, 92.5, 'out'), (116.5, 43.5, 'in'), (116.5, 92.5, 'out')]
LIDAR_NUTS = [(55.0, 8.0), (55.0, -8.0), (117.0, 8.0), (117.0, -8.0)]
MDD3A_NUTS = [(16.212, -60.59), (16.212, -17.41), (52.788, -60.59), (52.788, -17.41)]
M25_NUT_AF, M25_HOLE_R = 5.2, 1.4


def roof_m25_nuts(roof, module):
    dx = MODULES[module]
    fills, regions = [], []
    for x, y, side in PI_NUTS:
        y0, y1 = (29.95, y) if side == 'in' else (y, 102.95)
        fills.append(B.box(x + dx - 2.75, x + dx + 2.75, y0, y1, 64.0, 66.35))
        regions.append(B.box(x + dx - 3.5, x + dx + 3.5, y0 - .5, y1 + .5, 63.5, 66.8))
    for x, y in MDD3A_NUTS:
        fills.append(B.cylz(x + dx, y, 68.0, 4.45, 2.3))
        regions.append(B.box(x + dx - 5, x + dx + 11, y - 5, y + 5, 63.5, 70.8))
    roof = B.fuse(roof, *fills)
    cuts = []
    for x, y in [(x, y) for x, y, _ in PI_NUTS] + LIDAR_NUTS + MDD3A_NUTS:
        x += dx
        cuts += [hexz(x, y, M25_NUT_AF, 63.9, 66.25), hexz(x, y, M25_NUT_AF + .6, 63.9, 64.3), B.cylz(x, y, 63.9, M25_HOLE_R, 10.2)]
        regions.append(B.box(x - 4, x + 4, y - 4, y + 4, 63.5, 74.5))
    return B.cut(roof, *cuts), regions


def check_m25_nuts(new):
    rows = {}
    for module, dx in MODULES.items():
        roof = new[f'{module}_upper_base']
        res = []
        for x, y in [(x, y) for x, y, _ in PI_NUTS] + LIDAR_NUTS + MDD3A_NUTS:
            x += dx
            nut = B.cut(hexz(x, y, 5.0, 64.15, 66.15), B.cylz(x, y, 64, 1.25, 2.3))
            res.append({'axis': [x, y], 'nut_in_roof_mm3': overlap(nut, roof),
                        'press_in_from_below_mm3': sum(overlap(B.move(nut, 0, 0, -d), roof) for d in (1.0, 2.3)),
                        'screw_path_mm3': overlap(B.cylz(x, y, 64.0, 1.25, 10.0), roof)})
        ok = all(r['nut_in_roof_mm3'] < 1e-3 and r['press_in_from_below_mm3'] < 1e-3 and r['screw_path_mm3'] < 1e-3 for r in res)
        rows[module] = {'nuts': res, 'pass': ok}
        print('m25 nuts', module, 'pass' if ok else 'FAIL', [r for r in res if r['nut_in_roof_mm3'] > 1e-3 or r['screw_path_mm3'] > 1e-3], flush=True)
    return rows


LIDAR_PINS = [(55.0, 8.0), (55.0, -8.0), (117.0, 8.0), (117.0, -8.0)]   # roof bosses Ø5.8, tops z 73; recesses Ø6.4


def lidar_fix(plate, module):
    """The plate is 3 mm thick and tilted 0.82 deg, so the front recesses were 0.5 mm deep on the bed face: they become
    clearance (Ø7) and the plate locates on the rear two, which get a Ø7 lead-in to z 72 (1 mm still locates) and a
    round boss so the 0.8 mm wall to the plate edge becomes 1.7 mm (made from the plate's own profile, moved out)."""
    dx = MODULES[module]
    adds, cuts, regions = [], [], []
    for x, y in LIDAR_PINS:
        x += dx
        if x - dx > 100:
            sl = B.common(plate, B.box(x + 2.2, x + 4.0, y - 5.3, y + 5.3, 70.0, 77.0))
            adds.append(B.common(B.fuse(*[B.move(sl, d, 0, 0) for d in (.4, .8, 1.2)]), B.cylz(x, y, 70.0, 5.3, 7.0)))
            cuts.append(B.cylz(x, y, 70.0, 3.5, 2.0))
        else:
            cuts.append(B.cylz(x, y, 70.0, 3.5, 3.0))                # up to the ceiling z 73: the plate still rests on it
        regions.append(B.box(x - 5.5, x + 5.5, y - 5.5, y + 5.5, 70.5, 76.5))
    return B.cut(B.fuse(plate, *adds), *cuts), regions


def check_lidar(new):
    rows = {}
    for module, dx in MODULES.items():
        lid, roof = new[f'{module}_lidar_top_plate'], new[f'{module}_upper_base']
        row = {'valid_single_solid': BRepCheck_Analyzer(lid).IsValid() and B.n_solids(lid) == 1,
               'plate_in_roof_mm3': overlap(lid, roof), 'plate_to_roof_gap_mm': gap(lid, roof)}
        ok = row['valid_single_solid'] and row['plate_in_roof_mm3'] < 1e-3 and row['plate_to_roof_gap_mm'] < .01
        for x, y in LIDAR_PINS:
            x += dx
            rear, key = x - dx > 100, f'{x - dx:g},{y:g}'
            boss = B.common(roof, B.cylz(x, y, 68.5, 3.3, 4.6))
            row[f'mouth_room_{key}_mm'] = gap(B.common(lid, B.cylz(x, y, 70.0, 5.0, 2.0 if rear else 2.95)), boss)
            ok &= row[f'mouth_room_{key}_mm'] >= .55
            if rear:
                row[f'locating_play_{key}_mm'] = gap(B.common(lid, B.cylz(x, y, 72.05, 5.0, .9)), boss)
                row[f'rear_wall_{key}_mm'] = B.bounds(B.common(lid, B.box(x, x + 8, y - .05, y + .05, 71.6, 72.0)))[3] - (x + 3.5)
                ok &= .25 <= row[f'locating_play_{key}_mm'] <= .35 and row[f'rear_wall_{key}_mm'] >= 1.6
        row['pass'] = bool(ok)
        rows[module] = row
        print('lidar', module, 'pass' if ok else 'FAIL', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()}, flush=True)
    return rows


def flat_underside(plate, dx):
    """Turn about y that lays a lidar plate's underside flat on the bed. R2 made the plate a uniform 3 mm plate
    tilted 0.82 deg (R36J's was a wedge with a flat underside, so R36J's print rotation leaves R2's on one edge)."""
    z = [B.bounds(B.common(plate, B.box(x + dx - .02, x + dx + .02, 19.98, 20.02, 60, 90)))[2] for x in (51.5, 120.9)]
    phi = -math.atan((z[0] - z[1]) / 69.4)
    return np.array([[math.cos(phi), 0, math.sin(phi)], [0, 1, 0], [-math.sin(phi), 0, math.cos(phi)]])


REGIONS = {}   # part name -> boxes (assembly mm) its changes must stay inside


def allow(name, shape):
    REGIONS.setdefault(name, []).append(shape)


# R36J hardware that R4 replaces on purpose (its additions may occupy their space)
REPLACED = ('motor_cap', 'N20_12V_EN_REF', 'kit_bolt_M4', 'kit_nut_M4', 'gate_mount_bolt_M4', 'gate_mount_nut',
            'gate_bearing_bolt', 'gate_bearing_thin_nut', 'gate_joint_nut', 'gate_horn_thin_nut',
            'Pi_side_nut', 'lidar_nut', 'driver_nut',                        # R4's own: check_m25_nuts
            'catch_', 'M5_A076B_bracket_servo', 'GATE_M5_A076B', 'lower_M3x8')   # R4's own M3x8: check_columns
MOVED = {'HEAD_upper_M3x8_112_-53': (112.0, -52.5), 'CHEST_upper_M3x8_262_-53': (262.0, -52.5),
         'CHEST_upper_M3x8_112_-53': (262.0, -52.5)}   # R2 moved these roof bolts 0.5 mm in y


def check_additions(new, old):
    """Every piece of material R4 adds, in any part, against R36J's purchased parts, references and cable reserves
    (except those R4 replaces) and against the other 21 prints."""
    rows = {}
    for name in sorted(REGIONS):
        added = B.cut(new[name], old[name])
        if B.volume(added) < 1e-6:
            continue
        hits = {n: v for n, sh in master_near(B.bounds(added), skip=REPLACED + tuple(MOVED)).items()
                if (v := overlap(added, sh)) > 1e-4}
        for n, (x, y) in MOVED.items():                      # the moved bolts where they really are: head and shank
            if n.startswith(name.split('_')[0]) and (v := overlap(added, B.fuse(B.cylz(x, y, 67.9, 2.84, 3.0), B.cylz(x, y, 59.9, 1.5, 8.1)))) > 1e-4:
                hits[n + '_at_y-52.5'] = v
        hits.update({n: v for n, sh in new.items() if n != name if (v := overlap(added, sh)) > 1e-4})
        rows[name] = {'added_mm3': B.volume(added), 'overlaps': hits, 'pass': not hits}
        print('additions', name, 'pass' if not hits else f'FAIL {hits}', flush=True)
    return rows


def check_confinement(new, old):
    rows = {}
    for name in sorted(REGIONS):
        v = changed_outside(new[name], old[name], B.fuse(*REGIONS[name]) if len(REGIONS[name]) > 1 else REGIONS[name][0])
        rows[name] = {'change_outside_intended_regions_mm3': v, 'pass': v < 1e-3}
        print('confined', name, 'pass' if v < 1e-3 else f'FAIL {v:.4f}', flush=True)
    return rows


def changed_outside(new, old, region):
    keep_out = B.cut(B.box(-60, 520, -130, 130, -5, 140), region)
    return overlap(B.cut(new, old), keep_out) + overlap(B.cut(old, new), keep_out)


def check_motor(new, old, others, motor_raw):
    from audit_motor_supplier_surfaces import placed_motor
    rows = {}
    for module, dx in MODULES.items():
        for side, letter in SIDES.items():
            lname, cname = f'{module}_lower_{letter}', f'{module}_motor_cap_{side}'
            rail, cap = new[lname], new[cname]
            put = lambda s: placement(s, dx, side)
            bolts = [put(motor_bolt(x)) for x in X_BOLTS]
            nuts = [put(motor_nut(x, SQUEEZE)) for x in X_BOLTS]
            clamped = B.move(cap, 0, 0, -SQUEEZE)
            hard = bolts + nuts
            row = {
                'valid_single_solids': all(BRepCheck_Analyzer(s).IsValid() and B.n_solids(s) == 1 for s in (rail, cap)),
                'cap_to_rail_gap_mm': gap(cap, rail),
                'cap_to_can_gap_mm': gap(cap, placed_motor(motor_raw, dx, side)),
                'rail_to_can_gap_mm': gap(rail, placed_motor(motor_raw, dx, side)),
                'bolt_nut_in_rail_mm3': sum(overlap(h, rail) for h in hard),
                'heads_bear_on_floor_gap_mm': max(gap(put(B.cylz(x, Y_BOLT, FLOOR_UNDER - 3.0, 2.75, 3.0)), rail) for x in X_BOLTS),
                'bolt_nut_in_clamped_cap_mm3': sum(overlap(h, clamped) for h in hard),
                'bolt_tip_above_nut_mm': FLOOR_UNDER + 30.0 - (TOP - SQUEEZE),
                'nut_drops_in_from_above_mm3': sum(overlap(B.move(n, 0, 0, d), clamped) for n in nuts for d in (2.0, 4.0, 8.0)),
                'cap_bolts_nuts_vs_master_hardware': {n: v for n, s in master_near(B.bounds(B.fuse(cap, *hard))).items()
                                                      if (v := sum(overlap(h, s) for h in [cap, *hard])) > 1e-6},
                'cap_bolts_nuts_vs_other_prints': {n: v for n, s in others.items() if n not in (lname, cname)
                                                   if (v := sum(overlap(h, s) for h in [clamped, *hard])) > 1e-6},
            }
            row['pass'] = (row['valid_single_solids'] and abs(row['cap_to_rail_gap_mm'] - SQUEEZE) < 1e-3 and row['cap_to_can_gap_mm'] < 1e-3
                           and row['rail_to_can_gap_mm'] < 1e-3 and row['bolt_nut_in_rail_mm3'] < 1e-3
                           and row['heads_bear_on_floor_gap_mm'] < .01
                           and row['bolt_nut_in_clamped_cap_mm3'] < 1e-3 and row['bolt_tip_above_nut_mm'] >= .5
                           and row['nut_drops_in_from_above_mm3'] < 1e-3
                           and not row['cap_bolts_nuts_vs_master_hardware'] and not row['cap_bolts_nuts_vs_other_prints'])
            rows[f'{module}_{letter}'] = row
            print('motor', module, letter, 'pass' if row['pass'] else 'FAIL',
                  {k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items() if k != 'pass'}, flush=True)
    return rows


def main():
    for d in ('brep', 'stl'):
        (OUT / d).mkdir(parents=True, exist_ok=True)
    r3 = json.loads((R3 / 'verification.json').read_text())
    assert r3['all_pass']
    src = {}
    for f in r3['files']:
        n = f['name']
        src[n] = R3 / f['brep'] if f.get('changed_from_r2') else R2 / 'brep' / f'{n}.brep'
    old = {n: load(p) for n, p in src.items()}
    assert len(old) == 22
    for module in GATE_AX:                                   # the two-piece R36J gate replaces R2's one-piece gate
        del old[f'{module}_gate_integrated_PROTOTYPE']
        for piece in ('flap', 'hinge'):
            n = f'{module}_gate_{piece}'
            old[n], src[n] = load(CAD / 'cache' / f'{n}.brep'), CAD / 'cache' / f'{n}.brep'
    r36j_gates = {n: old[n] for n in old if '_gate_' in n}
    new = dict(old)
    new['HEAD_gate_hinge'] = B.cut(old['HEAD_gate_hinge'], *[B.box(*bx) for bx in HEAD_ARM])
    allow('HEAD_gate_hinge', B.box(32.5, 40.5, -50.6, -46.0, 43.5, 58.5))
    for module, dx in MODULES.items():
        for side, letter in SIDES.items():
            print('motor', module, letter, flush=True)
            new[f'{module}_lower_{letter}'] = motor_lower(old[f'{module}_lower_{letter}'], dx, side)
            new[f'{module}_motor_cap_{side}'] = placement(motor_cap(SQUEEZE, 2), dx, side)
            allow(f'{module}_lower_{letter}', placement(B.box(*MOTOR_REGION), dx, side))
    for module in MODULES:
        for letter in 'LR':
            name = f'{module}_lower_{letter}'
            new[name] = column_lower(new[name], module, letter)
            for x, y in column_axes(module, letter):
                allow(name, B.box(x - 5, x + 5, y - 5, y + 5, 7.5, SHOULDER_Z + .2))
    for module in MODULES:
        name = f'{module}_upper_base'
        new[name], regions = roof_fixes(new[name], module)
        for boxes in regions.values():
            for bx in boxes:
                allow(name, bx)
    for module, dx in HOOK_DX.items():
        name = f'{module}_direct_hook'
        new[name] = hook_collars(new[name], module)
        for x, z in HORN_XZ:
            allow(name, B.box(x + dx - 4, x + dx + 4, -38, -25.5, z - 4, z + 4))
        allow(name, B.box(142.0 + dx, 170.5 + dx, -26.2, -25.6, 69.5, 100.5))
    for module in ('CHEST', 'ABDOMEN'):                     # sealed Ø4.2 x 0.9 void at local (7, 62, 13-13.9)
        name, x = f'{module}_lower_L', MODULES[module] + 7.0
        new[name] = B.fuse(new[name], B.cylz(x, 62.0, 12.95, 2.25, 1.0))
        allow(name, B.box(x - 3, x + 3, 59, 65, 12.5, 14.5))
    for module in MODULES:
        name = f'{module}_upper_base'
        new[name], regions = roof_m25_nuts(new[name], module)
        for bx in regions:
            allow(name, bx)
    for module in GATE_AX:
        for letter in 'LR':
            name = f'{module}_lower_{letter}'
            new[name], region = gate_towers(new[name], module, letter)
            allow(name, region)
        name = f'{module}_upper_base'
        new[name], regions = gate_strips(new[name], module)
        for bx in regions:
            allow(name, bx)
    for name in SEATS:
        print('servo seats', name, flush=True)
        new[name] = servo_seats(new[name], name)
        seats, dx, _ = SEATS[name]
        for (x0, x1, y0, y1), zf, zs, _ in seats:
            allow(name, B.box(x0 + dx - .5, x1 + dx + .5, y0 - .5, y1 + .5, zf - .5, zs))
    for module in MODULES:                                   # last: needs the final lower plates
        name = f'{module}_upper_base'
        new[name], regions = roof_mouths(new[name], [new[f'{module}_lower_L'], new[f'{module}_lower_R']], module)
        for bx in regions:
            allow(name, bx)
        name = f'{module}_lidar_top_plate'
        new[name], regions = lidar_fix(old[name], module)
        for bx in regions:
            allow(name, bx)
    motor_raw = read_parts(SUPPLIER)[0]['shape']
    report = {'generator_sha256': sha(__file__), 'r3_verification_sha256': sha(R3 / 'verification.json'),
              'squeeze_mm': SQUEEZE, 'manufacturing_release': False}
    report['motor'] = check_motor(new, old, new, motor_raw)
    report['servo_seats'] = check_servo_seats(new, old)
    report['columns'] = check_columns(new)
    report['roofs'] = check_roofs(new)
    report['hooks'] = check_hooks(new, old)
    report['confinement'] = check_confinement(new, old)
    report['additions'] = check_additions(new, old)
    report['gates'] = check_gates(new, r36j_gates)
    report['m25_nuts'] = check_m25_nuts(new)
    report['lidar'] = check_lidar(new)
    rotations = {r['name']: np.asarray(r['rotation_matrix'])
                 for p in json.loads((HW / 'print/layout/layout-checks.json').read_text())['modules'] for r in p['rows']}
    for f in list((OUT / 'stl').glob('*.stl')) + list((OUT / 'brep').glob('*.brep')):
        f.unlink()
    in_r3 = {f['name'] for f in r3['files']}
    files = []
    for n in sorted(new):
        stl = OUT / 'stl' / f'{n}.stl'
        if new[n] is not old[n] or n not in in_r3:
            assert BRepTools.Write_s(new[n], str(OUT / 'brep' / f'{n}.brep'))
            rot = rotations[n] @ flat_underside(new[n], MODULES[n.split('_')[0]]) if n.endswith('_lidar_top_plate') else rotations[n]
            oriented = rigid(new[n], rot)
            oriented = B.move(oriented, *[-v for v in B.bounds(oriented)[:3]])
            files.append({'name': n, 'changed_from_r3': n in in_r3, 'stl': f'stl/{n}.stl', 'brep': f'brep/{n}.brep',
                          'source': str(src[n].relative_to(CAD)),
                          'mesh': export_stl(oriented, stl)})
            files[-1].update(sha256=sha(stl), brep_sha256=sha(OUT / 'brep' / f'{n}.brep'))
        else:
            source = R3 / 'stl' / f'{n}.stl'
            shutil.copyfile(source, stl)
            files.append({'name': n, 'changed_from_r3': False, 'stl': f'stl/{n}.stl', 'sha256': sha(stl),
                          'brep_source': str(src[n].relative_to(CAD))})
    report['files'] = files
    report['print_bed'] = {}                                  # each STL must stand on a real face, as R3's did
    for f in files:
        bed = lambda p: float((m := trimesh.load(p, force='mesh')).area_faces[m.triangles[:, :, 2].max(1) < 1e-3].sum())
        now, r3_stl = bed(OUT / f['stl']), R3 / 'stl' / f"{f['name']}.stl"
        was = bed(r3_stl) if r3_stl.exists() else None
        ok = now >= (.5 * was if was else 100.0)
        report['print_bed'][f['name']] = {'bed_contact_mm2': round(now, 1), 'r3_bed_contact_mm2': was and round(was, 1), 'pass': ok}
        if not ok:
            print('print bed FAIL', f['name'], now, was, flush=True)
    report['all_pass'] = all(r['pass'] for k in ('motor', 'servo_seats', 'columns', 'roofs', 'hooks', 'confinement', 'additions', 'gates', 'm25_nuts', 'lidar', 'print_bed') for r in report[k].values())
    (OUT / 'verification.json').write_text(json.dumps(report, indent=1) + '\n')
    print('all pass' if report['all_pass'] else 'FAILED', flush=True)
    return 0 if report['all_pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
