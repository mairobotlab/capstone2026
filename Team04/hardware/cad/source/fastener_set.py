"""Fewest bought fasteners: revision R36J = R36I with 16 kinds of fastener (258 pieces for three robots)
instead of 24 kinds (370 pieces).

  1. washers: only the ones that space or bear a turning part stay (hook-axle thrust washers, the two between
     each hook-horn bolt head and the horn, the catch-sleeve washers). Every other washer is dropped and the bolt
     head or nut it was under moves onto the face it sat on: lower column bolts, motor-cap bolts, gate-horn nuts,
     gate-mount and hook-servo M4 bolts, Pi and driver bolts, hook-horn nuts. The gate-mount M4 tips go 1 mm
     deeper, so their blind holes in the L rail are deepened 2 mm. Under the upper column bolts the roof
     counterbore floor is raised 0.5 mm instead, so they still go 5.5 mm into the standoffs (the thread depth
     to check on arrival is unchanged).
  2. M3 nuts: all thin (DIN 439, 1.8 mm). The motor-cap, gate-bearing, gate-joint and catch nuts keep their
     bearing face. The catch M3x15 with its nylon nut becomes an M3x12 with a thin nut.
  3. M2.5: one bolt (M2.5x12, the Pi's) and one nut everywhere.
     Pi: the 6 mm spacers become printed bosses on the roof (the one next to a motor-cap screwdriver path through
     the roof gets a flat, so the cap bolts can still be reached with the Pi removed).
     MDD3A: M2.5x8 -> M2.5x12, its hole continued down through the roof.
     Lidar plate: the F-F L5 standoffs and the eight M2.5x4 become printed 5 mm bosses on the roof and four
     M2.5x12 from the top into nuts pressed into hex pockets under the roof (as the Pi nuts). The plate's screw
     seats are raised to z 76 (was 75), so the bolt tips end at the roof underside (z 64).
Needs cad/cache of R36I (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json and the cache
BREPs of the changed parts (and removes those of the dropped parts). Then run export_prints.py and the audits.

    python cad/source/fastener_set.py
"""
from pathlib import Path
import gzip, hashlib, json, math
import cadlib as B
from OCP.BRepTools import BRepTools
from support_free import unify, read

O = Path(__file__).resolve().parents[1]
MX = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
DROP_WASHERS = ('upper_washer_', 'lower_washer_', 'motor_cap_washer_', 'gate_horn_washer_', 'gate_mount_washer_',
                'kit_washer_M4_', 'Pi_washer_', 'driver_washer_', 'horn_rear_washer_')
THIN_NUTS = ('motor_cap_nut_M3_', 'gate_bearing_plain_nut_', 'gate_joint_nut_', 'catch_nut_M3')
CBORE_R, COL_HOLE_R = 3.65, 1.65            # roof column counterbore (washer seat) and bolt hole
THIN = 1.8                                   # DIN 439 M3
PI_BOLT, PI_NUT = 'Pi_top_M2p5x12_116.5_43.5', 'Pi_side_nut_116.5_43.5'     # the one M2.5 bolt and nut
HOLE_R = 1.4                                 # M2.5 clearance in the roof (as the Pi and lidar holes)
PI_BOSS_R = 2.5                              # the 6 mm spacer's radius
CAP_BITS = [(x, y) for x in (63, 87) for y in (-90.5, 90.5)]   # motor-cap screwdriver path through the roof (audit_tools.py)
CAP_BIT_R = 2.6                              # its 5 mm bit + 0.1: the Pi boss next to it gets a flat
LIDAR_BOSS = (2.9, 68.0, 73.0)               # radius, roof top, plate underside
LIDAR_SEAT = (3.0, 76.0, 1.6)                # plate seat radius, raised seat top, plate hole radius
POCKET = (2.6, 63.9, 66.3)                   # nut pocket under the roof: half across flats (nut 5.0 + 0.2), z range
M4_DEEPEN = (2.2, 2.0)                       # gate-mount hole radius, depth added below the moved tip
NOTE = {'structure_upper_bolt': 'R36J: no washer; the roof counterbore floor is 0.5 mm higher in its place (insertion 5.5 unchanged).',
        'structure_lower_bolt': 'R36J: no washer, the head sits on the counterbore floor.',
        'motor_cap_fastener': 'R36J: no washer; thin M3 nut (DIN 439, 1.8 mm).',
        'gate_horn_fastener': 'R36J: no washers; every M3 nut thin (DIN 439, 1.8 mm).',
        'gate_bearing_fastener': 'R36J: thin M3 nut (DIN 439, 1.8 mm).',
        'gate_mount_fastener': 'R36J: no M4 washer.', 'kit_fastener': 'R36J: no M4 washer.',
        'horn_fastener': 'R36J: rear washer dropped, the nut on the horn; the 1 mm front stack stays.',
        'pi_fastener': 'R36J: no washer; a printed 6 mm roof boss in place of the spacer; tip 0.5 mm lower.',
        'driver_fastener': 'R36J: M2.5x12 (was M2.5x8 + washer), hole continued through the roof; tip 0.4 mm under it.',
        'catch': 'R36J: M3x12 + thin M3 nut (was M3x15 + nylon nut).'}
RENAME = {'catch_bolt_M3x15': 'catch_bolt_M3x12', 'gate_bearing_plain_nut_': 'gate_bearing_thin_nut_',
          'driver_M2p5x8_': 'driver_M2p5x12_'}


def short(n):
    return n.split('_', 1)[1]


def centre(b):
    return [(b[i] + b[i + 3]) / 2 for i in range(3)]


def coaxial(b, c, k):
    """Part box c holds the axis of box b (thin along k)."""
    m = centre(b)
    return all(c[i] < m[i] < c[i + 3] for i in range(3) if i != k)


def hexz(x, y, af2, z0, z1):
    r = af2 / math.cos(math.radians(30))                       # flats face +-x, as the Pi nuts
    return B.prism_xy([(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a))) for a in range(30, 390, 60)], z0, z1)


def slab(b, k, lo, hi):
    c = [b[0] - 1, b[1] - 1, b[2] - 1, b[3] + 1, b[4] + 1, b[5] + 1]; c[k], c[k + 3] = lo, hi
    return B.box(c[0], c[3], c[1], c[4], c[2], c[5])


def build(Q, shapes):
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    hw = [n for n in Q if Q[n]['kind'] == 'HARDWARE_REF']
    ch, drop, log = {}, [], {}

    def move(n, k, d):
        assert n not in ch, f'{n} moved twice'
        v = [0.0, 0.0, 0.0]; v[k] = d
        ch[n] = B.move(shapes[n], *v); log[n] = f'moved {"xyz"[k]} {d:+.1f}'

    # 1. washers
    for w in [n for n in hw if short(n).startswith(DROP_WASHERS)]:
        b = bb[w]; k = min(range(3), key=lambda i: b[i + 3] - b[i]); t = b[k + 3] - b[k]
        mates = [n for n in hw if Q[n]['module'] == Q[w]['module'] and n != w and 'washer' not in n and coaxial(b, bb[n], k)]
        if short(w).startswith('upper_washer_'):                          # roof counterbore floor up in its place:
            c = centre(b); roof = f"{Q[w]['module']}_upper_base"               # the bolt and its standoff insertion stay
            ch[roof] = B.cut(B.fuse(ch.get(roof, shapes[roof]), B.cylz(c[0], c[1], b[2], CBORE_R, t)), B.cylz(c[0], c[1], b[2] - 1, COL_HOLE_R, t + 2))
            log[roof] = 'column counterbore floors raised'; drop.append(w)
            continue
        nut = [n for n in mates if 'nut' in short(n) and (abs(bb[n][k] - b[k + 3]) < 0.02 or abs(bb[n][k + 3] - b[k]) < 0.02)]
        if nut:
            n, = nut
            move(n, k, -t if bb[n][k] > b[k] else t)                       # the nut onto the face the washer sat on
        else:
            n, = [n for n in mates if bb[n][k] < b[k] and bb[n][k + 3] > b[k + 3]]
            head_hi = bb[n][k + 3] - b[k + 3] < b[k] - bb[n][k]
            move(n, k, -t if head_hi else t)                               # the bolt head onto that face
        drop.append(w)
    # gate-mount tips 1 mm deeper: deepen their blind holes in the L rail
    for n in [n for n in hw if short(n).startswith('gate_mount_bolt_')]:
        b = B.bounds(ch[n]); c = centre(b); rail = f"{Q[n]['module']}_lower_L"
        assert c[1] > 0
        hole = B.cylz(c[0], c[1], b[2] - M4_DEEPEN[1], M4_DEEPEN[0], M4_DEEPEN[1] + 1.0)
        ch[rail] = B.cut(ch.get(rail, shapes[rail]), hole); log[rail] = 'gate-mount holes deepened'

    # 2. thin M3 nuts, bearing face kept (the face away from the bolt tip)
    for n in [n for n in hw if short(n).startswith(THIN_NUTS)]:
        b = bb[n]; k = min(range(3), key=lambda i: b[i + 3] - b[i])
        assert b[k + 3] - b[k] > THIN + 0.1 and abs(sorted(b[i + 3] - b[i] for i in range(3))[1] - 5.5) < 0.2, n
        bolt, = [m for m in hw if Q[m]['module'] == Q[n]['module'] and m != n and 'nut' not in short(m)
                 and 'washer' not in m and coaxial(b, bb[m], k) and bb[m][k] <= b[k] + 1e-6 and bb[m][k + 3] >= b[k + 3] - 1e-6]
        c = centre(b)[k]; tip_hi = abs(bb[bolt][k + 3] - c) < abs(bb[bolt][k] - c)
        lo, hi = (b[k], b[k] + THIN) if tip_hi else (b[k + 3] - THIN, b[k + 3])
        ch[n] = B.common(ch.get(n, shapes[n]), slab(b, k, lo, hi)); log[n] = f'thin nut {THIN} mm'
        if short(n).startswith('catch_nut'):                                # M3x15 -> M3x12: 3 mm off the tip
            t = bb[bolt][k + 3] if tip_hi else bb[bolt][k]; s = -1 if tip_hi else 1
            ch[bolt] = B.cut(shapes[bolt], slab(bb[bolt], k, min(t, t + 3 * s), max(t, t + 3 * s)))
            nb = B.bounds(ch[bolt]); assert abs((nb[k + 3] - nb[k]) - (bb[bolt][k + 3] - bb[bolt][k] - 3)) < 0.01
            assert (nb[k + 3] >= hi if tip_hi else nb[k] <= lo), 'catch bolt tip must clear the nut'
            log[bolt] = 'M3x15 -> M3x12'

    # 3. M2.5
    for mod, x0 in MX.items():
        tb, tn = shapes[f'{mod}_{PI_BOLT}'], shapes[f'{mod}_{PI_NUT}']
        tbb, tnb = bb[f'{mod}_{PI_BOLT}'], bb[f'{mod}_{PI_NUT}']
        tc = centre(tbb); roof = f'{mod}_upper_base'; r = ch.get(roof, shapes[roof])
        # MDD3A: M2.5x12 in place of M2.5x8, head where the washer-less M2.5x8 head is; hole on down through the roof
        for n in [n for n in hw if Q[n]['module'] == mod and short(n).startswith('driver_M2p5x8_')]:
            b = B.bounds(ch[n]); c = centre(b)
            assert all(abs((b[i + 3] - b[i]) - (tbb[i + 3] - tbb[i])) < 0.02 for i in (0, 1)), n
            ch[n] = B.move(tb, c[0] - tc[0], c[1] - tc[1], b[5] - tbb[5]); log[n] = 'M2.5x8 -> M2.5x12'
            r = B.cut(r, B.cylz(c[0], c[1], b[5] - tbb[5] + tbb[2] - 1.0, HOLE_R, bb[n][2] - (b[5] - tbb[5] + tbb[2] - 1.0) + 0.05))
        # Pi: printed bosses in place of the spacers
        for n in [n for n in Q if Q[n]['module'] == mod and Q[n]['role'] == 'pcb_spacer']:
            b = bb[n]; c = centre(b)
            boss = B.cylz(c[0], c[1], b[2], PI_BOSS_R, b[5] - b[2])
            for x, y in CAP_BITS:                                          # keep the motor-cap bit path clear
                if math.hypot(c[0] - x0 - x, c[1] - y) < PI_BOSS_R + CAP_BIT_R:
                    boss = B.cut(boss, B.cylz(x0 + x, y, b[2] - 1, CAP_BIT_R, b[5] - b[2] + 2))
            r = B.cut(B.fuse(r, boss), B.cylz(c[0], c[1], b[2] - 1, HOLE_R, b[5] - b[2] + 2))
            drop.append(n)
        # lidar plate: roof bosses, nut pockets, raised plate seats, M2.5x12 from the top
        plate = f'{mod}_lidar_top_plate'; p = shapes[plate]
        for n in [n for n in Q if Q[n]['module'] == mod and Q[n]['role'] == 'lidar_standoff']:
            b = bb[n]; c = centre(b); xy = short(n).split('_L5_')[1]
            assert abs(b[2] - LIDAR_BOSS[1]) < 0.01 and abs(b[5] - LIDAR_BOSS[2]) < 0.01, n
            r = B.fuse(r, B.cylz(c[0], c[1], LIDAR_BOSS[1], LIDAR_BOSS[0], LIDAR_BOSS[2] - LIDAR_BOSS[1]))
            r = B.cut(r, B.cylz(c[0], c[1], POCKET[1], HOLE_R, LIDAR_BOSS[2] - POCKET[1] + 1), hexz(c[0], c[1], POCKET[0], POCKET[1], POCKET[2]))
            p = B.fuse(p, B.cylz(c[0], c[1], LIDAR_BOSS[2], LIDAR_SEAT[0], LIDAR_SEAT[1] - LIDAR_BOSS[2]))
            p = B.cut(p, B.cylz(c[0], c[1], LIDAR_BOSS[2] - 1, LIDAR_SEAT[2], LIDAR_SEAT[1] - LIDAR_BOSS[2] + 2))
            bolt, nut = f'{mod}_top_M2p5x12_{xy}', f'{mod}_lidar_nut_{xy}'
            ch[bolt] = B.move(tb, c[0] - tc[0], c[1] - tc[1], (LIDAR_SEAT[1] + 2.5) - tbb[5])
            ch[nut] = B.move(tn, c[0] - tc[0], c[1] - tc[1], 0.0)
            assert abs(B.bounds(ch[bolt])[2] - 64.0) < 0.02 and abs(B.bounds(ch[nut])[2] - tnb[2]) < 1e-6
            log[bolt] = log[nut] = 'new'
            drop += [n, f'{mod}_bottom_M2p5x4_{xy}', f'{mod}_top_M2p5x4_{xy}']
        ch[roof], ch[plate] = r, p; log[roof] = 'Pi and lidar bosses, lidar nut pockets, driver holes'; log[plate] = 'seats raised to z 76'

    for n in drop:
        assert n in Q and n not in ch, n
    ch = {n: unify(s) for n, s in ch.items()}
    return ch, drop, log


def rename(n):
    for a, b in RENAME.items():
        s = short(n)
        if s.startswith(a):
            return n.split('_', 1)[0] + '_' + b + s[len(a):]
    return n


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36I', 'expects R36I'
    parent = M['source_step_sha256']
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
    shapes = {n: read(n) for n in Q}
    changed, drop, log = build(Q, shapes)
    for k, v in log.items():
        print(f'  {k}: {v}')
    print(f'  dropped {len(drop)}')
    for n in drop:
        del shapes[n]
    shapes.update(changed)
    mod_of = lambda n: n.split('_', 1)[0]
    # nothing may overlap a changed part in its own robot (reserves included)
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    for n in changed:
        for m, t in shapes.items():
            if m == n or mod_of(m) != mod_of(n):
                continue
            b, c = bb[n], bb[m]
            if all(min(b[i + 3], c[i + 3]) - max(b[i], c[i]) > 1e-6 for i in range(3)):
                v = B.common_volume(shapes[n], t)
                assert v is not None and v <= 1e-3, f'{n} overlaps {m} ({v} mm3)'
    # the index, in the old order: dropped parts out, renamed parts in place, new parts after their module's lidar plate
    parts = {}
    for n, q in Q.items():
        if n in drop:
            continue
        parts[rename(n)] = dict(q)
        if q['role'] == 'lidar_plate':
            for m in sorted(x for x in changed if x not in Q and mod_of(x) == q['module']):
                role, note = (('lidar_mount_top', 'M2.5x12 (the Pi bolt) from the plate seat at z 76 through a printed 5 mm roof boss into '
                               'the nut under the roof; tip flush with the roof underside (z 64).') if '_top_' in m else
                              ('lidar_nut', 'M2.5 nut (the Pi nut) pressed up into a hex pocket (5.2 AF) under the roof before the plate goes on.'))
                parts[m] = dict(kind='HARDWARE_REF', role=role, module=q['module'], note=note, source_url=None)
    shapes = {rename(n): s for n, s in shapes.items()}
    changed = {rename(n): s for n, s in changed.items()}
    assert set(parts) == set(shapes)
    for n, s in changed.items():
        q = parts[n]
        q.update(bounds_mm=B.bounds(s), volume_mm3=B.volume(s), solids=B.n_solids(s), valid=True, reference_open_shells=0)
        assert q['solids'] == 1, n
        s_ = short(n)
        if s_ == 'upper_base':
            q['note'] += (' R36J: column counterbore floors 0.5 mm higher (no washers), printed 6 mm Pi bosses and 5 mm lidar-plate bosses on the roof, hex pockets for the lidar nuts '
                          'under it, driver bolt holes through it.')
        elif s_ == 'lidar_top_plate':
            q['note'] = q['note'].replace('the four L5 standoffs', 'the four printed roof bosses').replace(
                'screw seats at z 75 (front counterbored, rear bossed)', 'screw seats raised to z 76 (R36J)')
        elif s_ == 'lower_L':
            q['note'] += ' R36J: gate-mount M4 blind holes 2 mm deeper (no washer under the M4 head).'
    for n, q in parts.items():                       # the hardware notes that named a dropped washer or a changed size
        if q['kind'] == 'HARDWARE_REF' and q['role'] in NOTE and 'R36J' not in q['note']:
            q['note'] += ' ' + NOTE[q['role']]
        if q['role'] == 'catch':
            q['note'] = q['note'].replace('M3x15 head5.68x3, nut AF5.5 H4', 'M3x12 head5.68x3, thin nut AF5.5 H1.8 (R36J)')
    for n in drop:
        (O / 'cache' / (n + '.brep')).unlink(missing_ok=True)
    for n, s in changed.items():                     # only once every part has passed
        BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))
    for n in [n for n in Q if rename(n) != n]:
        if rename(n) not in changed:
            BRepTools.Write_s(shapes[rename(n)], str(O / 'cache' / (rename(n) + '.brep')))
        (O / 'cache' / (n + '.brep')).unlink(missing_ok=True)
    step = O / 'MASCOT.step'
    B.export_step(step, shapes, 'MASCOT R36J')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    M.update(revision='R36J', parent_step_sha256=parent, source_step_sha256=sha, parts=parts)
    M['lidar_mount'] = dict(M['lidar_mount'], standoff='printed roof boss (R36J)')
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36J written:', sha, f'({len(changed)} changed, {len(drop)} dropped, {len(parts)} parts)')
