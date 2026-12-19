"""Wider docking socket entry: revision R36H = R36G + a 20 mm entry in front of each docking slot.

The slot the 8 mm rod sits in (8.8 x 13 mm, x 4..24, CHEST and ABDOMEN front, y +-58, z 43) is unchanged, so the
docked fit is the same. Only the entry ahead of it changes: it was a 13.5 x 17.7 mm chamfer 4 mm deep; now it
opens from the slot at x 5.5 to 20 x 17.7 mm at the front face. In simulation a follower that starts up to 6 mm
off the leader's axis docks (was 4 mm), and docked pairs hold through carrying, a 360 deg spin, pulling apart and
pushing together as before.

The entry is cut in a collar fused to the front of the rail: from the passage wall (|y| 42) to |y| 69.5, 1.6 mm
clear of the structure column at (5, +-74); z 32.65..53.35; 7 mm deep. The collar rests on the passage wall, and
the entry faces rise at 45 deg or more, so the rails still print on their passage wall without new supports.
Needs cad/cache of R36G (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json and the cache
BREPs of the changed parts. Then run export_prints.py and the audits (see cad/README.md).

    python cad/source/socket_entry.py
"""
from pathlib import Path
import gzip, hashlib, json
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon
from OCP.gp import gp_Pnt
from support_free import unify, read

O = Path(__file__).resolve().parents[1]
MX = {'CHEST': 150, 'ABDOMEN': 300}          # modules with a docking socket at the front
SOCKET_Y, SOCKET_Z = 58.0, 43.0
SLOT_HW, SLOT_HH = 4.4, 6.5                  # the slot the rod sits in (unchanged)
MOUTH_HW, MOUTH_HH, DEPTH = 10.0, 8.85, 5.5  # entry at the front face, and where it meets the slot
WALL, PASSAGE = 1.5, 42.0                     # collar wall round the entry; collar reaches the passage wall


def rect(x, yc, hw, hh):
    p = BRepBuilderAPI_MakePolygon()
    for y, z in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)):
        p.Add(gp_Pnt(x, yc + y, SOCKET_Z + z))
    p.Close()
    return p.Wire()


def entry(x0, yc):
    """The entry opening: a frustum from the front face (extended 0.5 mm ahead) to the slot, plus the slot
    through the collar."""
    k = 0.5 / DEPTH
    ts = BRepOffsetAPI_ThruSections(True, True)
    ts.AddWire(rect(x0 - 0.5, yc, MOUTH_HW + (MOUTH_HW - SLOT_HW) * k, MOUTH_HH + (MOUTH_HH - SLOT_HH) * k))
    ts.AddWire(rect(x0 + DEPTH, yc, SLOT_HW, SLOT_HH))
    ts.Build()
    slot = B.box(x0 - 0.5, x0 + DEPTH + WALL + 1, yc - SLOT_HW, yc + SLOT_HW, SOCKET_Z - SLOT_HH, SOCKET_Z + SLOT_HH)
    return B.fuse(ts.Shape(), slot)


def build(shapes):
    """changed {name: shape}, log {what: mm3}"""
    ch, log = {}, {}
    for mod, x0 in MX.items():
        for side, sy in (('L', 1), ('R', -1)):
            n = f'{mod}_lower_{side}'
            yc = sy * SOCKET_Y
            s0 = shapes[n]
            y0, y1 = sorted((sy * PASSAGE, sy * (SOCKET_Y + MOUTH_HW + WALL)))
            collar = B.box(x0, x0 + DEPTH + WALL, y0, y1, SOCKET_Z - MOUTH_HH - WALL, SOCKET_Z + MOUTH_HH + WALL)
            s = B.cut(B.fuse(s0, collar), entry(x0, yc))
            added = B.volume(s) - B.volume(s0)
            assert 0 < added < B.volume(collar), (n, added)
            open_slot = B.common_volume(s, B.box(x0 + DEPTH, x0 + 24, yc - SLOT_HW + 0.05, yc + SLOT_HW - 0.05,
                                                 SOCKET_Z - SLOT_HH + 0.05, SOCKET_Z + SLOT_HH - 0.05)) or 0
            assert open_slot < 1e-3, (n, 'slot not clear', open_slot)
            ch[n], log[f'{n} entry collar'] = s, added
    return {n: unify(s) for n, s in ch.items()}, log


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36G', 'expects R36G'
    parent = M['source_step_sha256']
    assert hashlib.sha256((O / 'MASCOT.step').read_bytes()).hexdigest() == parent, 'run unpack_step.py first'
    shapes = {n: read(n) for n in Q}
    changed, log = build(shapes)
    for k, v in log.items():
        print(f'  {k}: +{v:.1f} mm3')
    shapes.update(changed)
    # nothing may overlap a changed part in its own robot (reserves included); docked pairs: audit_r36.py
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
        assert q['solids'] == 1, n
        parts[n] = q
    for n, s in changed.items():                     # only once every part has passed
        BRepTools.Write_s(s, str(O / 'cache' / (n + '.brep')))
    step = O / 'MASCOT.step'
    B.export_step(step, shapes, 'MASCOT R36H')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    M.update(revision='R36H', parent_step_sha256=parent, source_step_sha256=sha, parts=parts)
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36H written:', sha, f'({len(changed)} changed)')
