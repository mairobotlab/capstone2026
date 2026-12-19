"""Tilt the docking camera from 20 to 17 deg down: revision R36D = R36C + camera 17 deg.

At 20 deg the leader's tag sits at the top edge of the follower's image and is lost once
the robots settle on their skids; at 17 deg camera-only docking works in the simulation
(simulation/docs/Results-KO.md). The camera plate of each upper_base (between its two
posts, roof y 19.5..48.5) and the camera with its screws and nuts are turned 3 deg about
the optical datum, so the camera position is unchanged. The posts stay vertical; the plate
still meets their inner faces (y 21.5 / 46.5), which a rotation about y keeps in place.

Idempotent only from R36C. Needs cad/cache (run unpack_step.py first).
Writes MASCOT.step(.gz), model-index.json and the changed parts' cache BREPs.
Then run export_prints.py and the audits (see cad/README.md).

    python cad/source/tilt_camera.py
"""
from pathlib import Path
import gzip, hashlib, json
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape

O = Path(__file__).resolve().parents[1]
MX = {'HEAD': 0.0, 'CHEST': 150.0, 'ABDOMEN': 300.0}
OLD, NEW = 20.0, 17.0
PLATE = (12.0, 32.0, 19.5, 48.5, 70.0, 99.0)             # module-local box around the camera plate
POSTS = [(16.0, 22.0, 18.0, 21.5, 68.0, 96.0), (16.0, 22.0, 46.5, 50.0, 68.0, 96.0)]

M = json.loads((O / 'model-index.json').read_text())
Q = M['parts']
assert M['revision'] == 'R36C' and M['camera_down_deg'] == OLD, 'expects R36C with the 20 deg camera'
parent = M['source_step_sha256']
assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
cx, cy, cz = M['camera_datum']


def read(n):
    s = TopoDS_Shape()
    assert BRepTools.Read_s(s, str(O / 'cache' / (n + '.brep')), BRep_Builder())
    return s


shapes = {n: read(n) for n in Q}
changed = {}
for mod, mx in MX.items():
    turn = lambda s: B.rot(s, (mx + cx, cy, cz), (0, 1, 0), OLD - NEW)   # +3 deg about +y lifts the view
    region = B.cut(B.box(mx + PLATE[0], mx + PLATE[1], *PLATE[2:]), *[B.box(mx + p[0], mx + p[1], *p[2:]) for p in POSTS])
    base = shapes[f'{mod}_upper_base']
    plate = B.common(base, region)
    new = B.fuse(B.cut(base, region), turn(plate))
    assert B.n_solids(new) == 1, mod
    changed[f'{mod}_upper_base'] = new
    for n, q in Q.items():
        if q['module'] == mod and q['role'] in ('camera', 'camera_fastener'):
            changed[n] = turn(shapes[n])

# nothing in the same module may overlap the changed parts (reserves included); docked pairs: audit_r36.py
shapes.update(changed)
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
    parts[n] = dict(Q[n], bounds_mm=B.bounds(s), volume_mm3=B.volume(s), solids=B.n_solids(s))
    parts[n]['note'] = Q[n]['note'].replace('pitch20', 'pitch17')
    BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))

step = O / 'MASCOT.step'
B.export_step(step, shapes, 'MASCOT R36D')
data = step.read_bytes()
(O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
sha = hashlib.sha256(data).hexdigest()
M.update(revision='R36D', parent_step_sha256=parent, source_step_sha256=sha, parts=parts, camera_down_deg=NEW)
(O / 'model-index.json').write_text(json.dumps(M, indent=2))
print('R36D written:', sha, f'({len(changed)} parts changed)')
