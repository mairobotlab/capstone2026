"""Add the GY-521 (MPU-6050) IMU to every robot: revision R36C = R36B + IMU.

Each robot gets two parts, taped flat on the roof top (no printed part changes):
  <MOD>_IMU_GY521        SUPPLIER_ENVELOPE, board 21.2 x 16.4 mm, 4 mm tall with parts and tape
  <MOD>_IMU_HEADER       RESERVE, the 8-pin header and Dupont plugs along one long edge, 25 mm tall
Positions were chosen by a BREP search for free, flat roof area near the Pi header that keeps
out of the docking-tag sight line (roof y 28..40 on HEAD and CHEST) and below the lidar plane.

Idempotent: existing IMU parts are replaced. Needs cad/cache (run unpack_step.py first).
Writes MASCOT.step(.gz), model-index.json and the new parts' cache BREPs.

    python cad/source/add_imu.py
"""
from pathlib import Path
import gzip, hashlib, json
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape

O = Path(__file__).resolve().parents[1]
MX = {'HEAD': 0.0, 'CHEST': 150.0, 'ABDOMEN': 300.0}
ROOF_Z = 68.0
BOARD = (21.2, 16.4, 4.0)                 # x, y, z in the module frame
# module-local board corner (x0, y0) and the side the header runs along (+1: y0 + 16.4 edge, -1: y0 edge)
SPOT = {'HEAD': (120.0, 44.0, -1), 'CHEST': (120.0, 44.0, -1), 'ABDOMEN': (36.0, 16.0, +1)}
NOTE = ('GY-521 (MPU-6050) 21.2x16.4 mm, taped flat on the roof top, board X arrow pointing the robot forward '
        '(module -x) so the chip axes are the base_link axes. I2C bus 1: SDA pin 3, SCL pin 5, VCC pin 1 '
        '(shared with the wiring guide\'s "motor L" encoder), GND pin 6. Envelope includes components and 1 mm foam tape.')

M = json.loads((O / 'model-index.json').read_text())
Q = M['parts']
parent = M['source_step_sha256']
assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'


def read(n):
    s = TopoDS_Shape()
    assert BRepTools.Read_s(s, str(O / 'cache' / (n + '.brep')), BRep_Builder())
    return s


shapes = {n: read(n) for n, q in Q.items() if q['role'] not in ('imu', 'imu_harness')}
new = {}
for mod, (x0, y0, side) in SPOT.items():
    X = MX[mod] + x0
    new[f'{mod}_IMU_GY521'] = ('SUPPLIER_ENVELOPE', 'imu', mod, NOTE,
                               B.box(X, X + BOARD[0], y0, y0 + BOARD[1], ROOF_Z + 0.05, ROOF_Z + BOARD[2]))
    ye = y0 + BOARD[1] if side > 0 else y0
    new[f'{mod}_IMU_HEADER'] = ('RESERVE', 'imu_harness', mod, '8-pin 2.54 mm header with Dupont plugs and cable bend; keep clear.',
                                B.box(X, X + BOARD[0], min(ye, ye - side * 4.5), max(ye, ye - side * 4.5), ROOF_Z + BOARD[2], ROOF_Z + BOARD[2] + 25.0))

# nothing may overlap the new parts (reserves included)
for n, (_, _, _, _, s) in new.items():
    sb = B.bounds(s)
    for m, t in shapes.items():
        b = Q[m]['bounds_mm']
        if all(min(sb[i + 3], b[i + 3]) - max(sb[i], b[i]) > 1e-6 for i in range(3)):
            v = B.common_volume(s, t)
            assert v is not None and v <= 1e-3, f'{n} overlaps {m} ({v} mm3)'

parts = {n: q for n, q in Q.items() if q['role'] not in ('imu', 'imu_harness')}
for n, (kind, role, mod, note, s) in new.items():
    shapes[n] = s
    parts[n] = dict(kind=kind, role=role, module=mod, note=note, source_url=None, bounds_mm=B.bounds(s),
                    volume_mm3=B.volume(s), solids=B.n_solids(s), valid=True, reference_open_shells=0)
    BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))

step = O / 'MASCOT.step'
B.export_step(step, shapes, 'MASCOT R36C')
data = step.read_bytes()
(O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
sha = hashlib.sha256(data).hexdigest()
M.update(revision='R36C', parent_step_sha256=parent, source_step_sha256=sha, parts=parts,
         imu='GY-521 (MPU-6050) per robot, I2C bus 1; see parts *_IMU_GY521')
(O / 'model-index.json').write_text(json.dumps(M, indent=2))
# Printed parts are unchanged, so their STLs stay valid: rebind the print manifest to the new STEP.
for n, q in Q.items():
    if q['kind'] == 'PRINT':
        assert parts[n]['bounds_mm'] == q['bounds_mm'] and parts[n]['volume_mm3'] == q['volume_mm3'], n
pm = json.loads((O / 'print-manifest.json').read_text())
pm['source_step_sha256'] = sha
(O / 'print-manifest.json').write_text(json.dumps(pm, indent=2))
print('R36C written:', sha, f'({len(parts)} parts, {len(new)} new)')
