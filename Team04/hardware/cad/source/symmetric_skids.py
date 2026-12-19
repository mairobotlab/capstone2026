"""Symmetric skids: revision R36G = R36F + the mirror image of each rocker skid.

R36F had two rockers per robot on a diagonal: x 40 on lower_L (+y, the robot's right) and x 110 on lower_R
(-y, its left), where the R36B cone posts stood. Driving, the body rocks onto the rear skid (forward) or the
front skid (backward); both sit on one side of the robot's centre line, and in the simulation every robot pulled
to the left on its wheel encoders alone (9 deg over 1.2 m at 0.4 m/s). Mirroring the skids reverses the pull,
and skids on both sides remove it.

R36G adds the same R15 rocker (field_fit.rocker) at x 40 on lower_R and x 110 on lower_L, so each robot has four,
all with the tip at z 0.5: it still rests on its two wheels and the front pair, leaning 0.82 deg as before (the
17 deg docking camera is set for that lean).
Needs cad/cache of R36F (run unpack_step.py first). Writes MASCOT.step(.gz), model-index.json and the cache
BREPs of the changed parts. Then run export_prints.py and the audits (see cad/README.md).

    python cad/source/symmetric_skids.py
"""
from pathlib import Path
import gzip, hashlib, json
import cadlib as B
from OCP.BRepTools import BRepTools
from support_free import unify, read
from field_fit import MX, SKIDS, rocker

O = Path(__file__).resolve().parents[1]
NEW = [(x, -sy) for x, sy in SKIDS]           # module-local x, side (+1: lower_L): x 40 on R, x 110 on L


def build(shapes):
    """changed {name: shape}, log {what: added mm3}"""
    ch, log = {}, {}
    for mod, mx in MX.items():
        for x, sy in NEW:
            n = f"{mod}_lower_{'L' if sy > 0 else 'R'}"
            s = ch.get(n, shapes[n])
            r = rocker(mx + x, sy)
            v0 = B.volume(s)
            ch[n] = B.fuse(s, r)
            added = B.volume(ch[n]) - v0
            assert 150 < added < B.volume(r) + 1e-6, (n, x, added)    # a rocker of plate material, not a redesign
            log[f'{n} rocker x{x:g}'] = added
    return {n: unify(s) for n, s in ch.items()}, log


if __name__ == '__main__':
    M = json.loads((O / 'model-index.json').read_text())
    Q = M['parts']
    assert M['revision'] == 'R36F', 'expects R36F'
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
    B.export_step(step, shapes, 'MASCOT R36G')
    data = step.read_bytes()
    (O / 'MASCOT.step.gz').write_bytes(gzip.compress(data, mtime=0))
    sha = hashlib.sha256(data).hexdigest()
    M.update(revision='R36G', parent_step_sha256=parent, source_step_sha256=sha, parts=parts)
    (O / 'model-index.json').write_text(json.dumps(M, indent=2))
    print('R36G written:', sha, f'({len(changed)} changed)')
