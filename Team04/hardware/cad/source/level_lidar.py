"""Level lidar: revision R36I = R36H + the C1 tilted back 0.82 deg on a wedge plate.

Standing, a robot rests on its wheels and front skids (tips 0.5 mm above the wheel plane, 35 mm ahead of the
axle), so it leans 0.82 deg nose down, and a C1 mounted flat on the roof scans on a plane that rises behind the
robot: 1 m behind it passes 14 mm higher, over a 110 mm (1-tier) box. The skids cannot come down to the wheel
plane (the wheels would carry a third of the weight). Instead each lidar top plate becomes a wedge: its top falls
0.82 deg towards the rear about the C1 centre (x 86, z 75; 2.44 mm thick at the front screws, 1.56 at the rear),
and the C1, taped to it, turns with it. With the robot standing, the scan plane is level.

The four plate screws keep their seats at z 75 (counterbored at the front pair, a 6 mm boss at the rear pair), so
the standoffs, screws and their engagement are unchanged. The plate's underside stays flat on the standoffs.
Needs cad/cache of R36H (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json (lidar_datum and
lidar_tilt_deg) and the cache BREPs of the changed parts. Then run export_prints.py and the audits.

    python cad/source/level_lidar.py
"""
from pathlib import Path
import gzip, hashlib, json, math
import cadlib as B
from OCP.BRepTools import BRepTools
from support_free import unify, read

O = Path(__file__).resolve().parents[1]
MX = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
TILT = math.degrees(math.atan(0.5 / 35.0))       # the standing lean: skid tips 0.5 mm up, 35 mm ahead of the axle
PIVOT = (86.0, 75.0)                              # C1 centre on the plate top (x, z), module-local
PLATE_Z = (73.0, 75.0)                            # plate underside (on the standoffs) and top
SCREWS = [(55.0, 8.0), (55.0, -8.0), (117.0, 8.0), (117.0, -8.0)]    # plate screws, module-local x, y
SEAT_R = 3.0                                      # counterbore / boss radius round a screw (head 4.5 mm; C1 edge at x 58.2)


def wedge_plate(s, x0):
    """The plate 1 mm thicker, cut by the plane through the pivot falling TILT towards the rear, with every
    screw seat back at z 75."""
    thick = B.fuse(s, B.move(s, dz=1.0))                                   # same outline and holes, z 73..76
    keep = B.rot(B.box(x0 - 200, x0 + 400, -200, 200, PIVOT[1] - 50, PIVOT[1]), (x0 + PIVOT[0], 0, PIVOT[1]), (0, 1, 0), TILT)
    w = B.common(thick, keep)                                              # top: z = 75 + (86 - x) tan(TILT)
    for x, y in SCREWS:
        seat = B.cylz(x0 + x, y, PLATE_Z[1], SEAT_R, 5)
        if x < PIVOT[0]:
            w = B.cut(w, seat)                                             # front: counterbore down to z 75
        else:
            boss = B.cut(B.cylz(x0 + x, y, PLATE_Z[0], SEAT_R, PLATE_Z[1] - PLATE_Z[0]), B.cylz(x0 + x, y, PLATE_Z[0] - 1, 1.6, 4))
            w = B.fuse(w, boss)                                            # rear: boss up to z 75 (hole kept)
    return w


def build(Q, shapes):
    ch, log = {}, {}
    for mod, x0 in MX.items():
        n = f'{mod}_lidar_top_plate'
        ch[n] = wedge_plate(shapes[n], x0)
        log[n] = B.volume(ch[n]) - B.volume(shapes[n])
        c = f'{mod}_C1_BODY_OEM'
        ch[c] = B.rot(shapes[c], (x0 + PIVOT[0], 0, PIVOT[1]), (0, 1, 0), TILT)
        log[c] = 0.0
    return {n: unify(s) for n, s in ch.items()}, log


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36H', 'expects R36H'
    parent = M['source_step_sha256']
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
    shapes = {n: read(n) for n in Q}
    changed, log = build(Q, shapes)
    for k, v in log.items():
        print(f'  {k}: {v:+.1f} mm3')
    shapes.update(changed)
    # nothing may overlap a changed part in its own robot (reserves included); the C1 stands on the plate
    bb = {n: B.bounds(s) for n, s in shapes.items()}
    for n in changed:
        for m, t in shapes.items():
            if m == n or Q[m]['module'] != Q[n]['module']:
                continue
            b, c = bb[n], bb[m]
            if all(min(b[i + 3], c[i + 3]) - max(b[i], c[i]) > 1e-6 for i in range(3)):
                v = B.common_volume(shapes[n], t)
                assert v is not None and v <= 1e-3, f'{n} overlaps {m} ({v} mm3)'
    parts = dict(Q)
    for n, s in changed.items():
        q = dict(Q[n])
        q.update(bounds_mm=B.bounds(s), volume_mm3=B.volume(s), solids=B.n_solids(s), valid=True, reference_open_shells=0)
        if n.endswith('lidar_top_plate'):
            assert q['solids'] == 1, n
            q['note'] = (f'Wedge plate 70x55 (R36I): underside flat on the four L5 standoffs, top falls {TILT:.2f} deg towards the '
                         'rear about the C1 centre (2.44 mm thick at the front screws, 1.56 at the rear); screw seats at z 75 '
                         '(front counterbored, rear bossed). Four 62x16 mounting holes, edge-open 24 mm cable slot.')
        parts[n] = q
    for n, s in changed.items():                     # only once every part has passed
        BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))
    t = math.radians(TILT); lx, lz = M['lidar_datum'][0], M['lidar_datum'][2]
    datum = [round(PIVOT[0] + (lx - PIVOT[0]) * math.cos(t) + (lz - PIVOT[1]) * math.sin(t), 3), 0,
             round(PIVOT[1] - (lx - PIVOT[0]) * math.sin(t) + (lz - PIVOT[1]) * math.cos(t), 3)]
    step = O / 'MASCOT.step'
    B.export_step(step, shapes, 'MASCOT R36I')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    M.update(revision='R36I', parent_step_sha256=parent, source_step_sha256=sha, parts=parts,
             lidar_datum=datum, lidar_tilt_deg=round(TILT, 3))
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36I written:', sha, f'({len(changed)} changed); lidar datum {datum}, tilt {TILT:.3f} deg (nose up)')
