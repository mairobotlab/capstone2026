"""Tessellate the baseline STEP into cache/review-mesh.json.gz for the browser viewer.

Deflection 0.5 mm. The STEP hash must match model-index.json and the part names
must match it exactly; both are asserted. The mesh is display data, not an audit input.

    python cad/source/tessellate_step_mesh.py
"""
from pathlib import Path
import json, gzip, hashlib

O = Path(__file__).resolve().parents[1]
from step_io import read_parts                                    # noqa: E402
from OCP.BRepMesh import BRepMesh_IncrementalMesh                 # noqa: E402
from OCP.BRep import BRep_Tool                                    # noqa: E402
from OCP.TopExp import TopExp_Explorer                            # noqa: E402
from OCP.TopAbs import TopAbs_FACE                                # noqa: E402
from OCP.TopoDS import TopoDS                                     # noqa: E402
from OCP.TopLoc import TopLoc_Location                            # noqa: E402


def main():
    S = O / 'MASCOT.step'
    idx = json.loads((O / 'model-index.json').read_text())
    meta = idx['parts']
    assert hashlib.sha256(S.read_bytes()).hexdigest() == idx['source_step_sha256'], 'STEP hash mismatch'
    out, names = [], set()
    for p in read_parts(S):
        n = p['name']
        names.add(n)
        s = p['shape']
        BRepMesh_IncrementalMesh(s, .5, False, .5, True)
        ex = TopExp_Explorer(s, TopAbs_FACE)
        tris = []
        while ex.More():
            f = TopoDS.Face(ex.Current())
            loc = TopLoc_Location()
            t = BRep_Tool.Triangulation_s(f, loc)
            if t is not None:
                tr = loc.Transformation()
                pts = [[q.X(), q.Y(), q.Z()] for q in
                       (t.Node(k).Transformed(tr) for k in range(1, t.NbNodes() + 1))]
                for k in range(1, t.NbTriangles() + 1):
                    tris.append([pts[j - 1] for j in t.Triangle(k).Get()])
            ex.Next()
        out.append(dict(name=n, kind=meta[n]['kind'], module=meta[n]['module'], role=meta[n]['role'], tri=tris))
    assert names == set(meta), 'STEP part set differs from model-index'
    with gzip.open(O / 'cache/review-mesh.json.gz', 'wt') as f:
        json.dump(out, f)
    print('meshed %d parts, %d triangles, from %s' % (len(out), sum(len(p['tri']) for p in out), idx['source_step_sha256']))


if __name__ == '__main__':
    main()
