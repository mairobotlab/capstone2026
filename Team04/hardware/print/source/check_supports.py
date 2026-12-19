"""Layer-by-layer support check of the 3MF plates, as a slicer sees them (not a slicer).

Each part is voxelised at 0.4 mm. A cell is self-supporting if the layer below has material within one
cell (the 45 deg rule), or if it lies on a bridge: a straight run of new cells along x or y, closed at
both ends by supported cells, at most BRIDGE_MM long. Loose ends up to LOOSE_END_MM beside a bridge (the
lines that end at a hole in a bridged plate) also pass. What is left needs support.
Writes layout/support-check.json (area and the triangles needing support, per part) and prints the areas.

    python hardware/print/source/check_supports.py
"""
from pathlib import Path
import json, sys, zipfile
import numpy as np, trimesh
from scipy import ndimage
from scipy.spatial import cKDTree
import xml.etree.ElementTree as E

O = Path(__file__).resolve().parents[1]
NS = '{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'
PITCH, BRIDGE_MM, LOOSE_END_MM = 0.4, 20.0, 2.0


class Grid:
    """Solid voxels by column parity: a vertical line through each cell centre, filled between its
    entry and exit through the surface. Light on memory, unlike trimesh's voxelizer on large parts."""

    def __init__(self, mesh, pitch):
        self.o = np.round(mesh.bounds[0], 4); self.p = pitch      # a 1e-7 mm export jitter must not move the grid
        n = np.ceil((mesh.bounds[1] - self.o) / pitch).astype(int) + 1
        cols = [[] for _ in range(n[0] * n[1])]
        eps = np.array([0.0137, 0.0071]) * pitch                     # keep the lines off shared edges
        for tri in mesh.triangles:
            a, b, c = tri[:, :2]
            det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
            if abs(det) < 1e-12:
                continue
            lo = np.floor((tri[:, :2].min(0) - self.o[:2]) / pitch - 0.5).astype(int)
            hi = np.ceil((tri[:, :2].max(0) - self.o[:2]) / pitch - 0.5).astype(int)
            ii, jj = np.meshgrid(np.arange(max(lo[0], 0), min(hi[0], n[0] - 1) + 1), np.arange(max(lo[1], 0), min(hi[1], n[1] - 1) + 1), indexing='ij')
            px = self.o[0] + (ii + 0.5) * pitch + eps[0]; py = self.o[1] + (jj + 0.5) * pitch + eps[1]
            l1 = ((b[0] - px) * (c[1] - py) - (c[0] - px) * (b[1] - py)) / det
            l2 = ((c[0] - px) * (a[1] - py) - (a[0] - px) * (c[1] - py)) / det
            l3 = 1 - l1 - l2
            m = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
            z = l1 * tri[0, 2] + l2 * tri[1, 2] + l3 * tri[2, 2]
            for i, j, zz in zip(ii[m], jj[m], z[m]):
                cols[i * n[1] + j].append(zz)
        self.matrix = np.zeros(n, bool)
        zc = self.o[2] + (np.arange(n[2]) + 0.5093) * pitch          # off the faces at odd whole mm (cell centres), else jitter picks the layer
        for k, zs in enumerate(cols):
            if len(zs) >= 2:
                zs = np.sort(zs)
                for z0, z1 in zip(zs[0::2], zs[1::2]):
                    self.matrix[k // n[1], k % n[1], (zc > z0) & (zc < z1)] = True

    def indices_to_points(self, idx):
        return self.o + (np.asarray(idx) + 0.5) * self.p


def unsupported(mesh):
    """Cells that need support: bool array (x, y, z) and the voxel grid."""
    vox = Grid(mesh, PITCH)
    g = vox.matrix.copy()                                    # indexed x, y, z
    need = np.zeros_like(g)
    ring = np.ones((3, 3), bool)
    reach = max(1, int(round(LOOSE_END_MM / PITCH)))
    for k in range(1, g.shape[2]):
        cur = g[:, :, k]
        ok = cur & ndimage.binary_dilation(g[:, :, k - 1], ring)       # 45 deg: one cell per layer
        bridged = np.zeros_like(cur)
        for _ in range(3):
            if not (cur & ~ok).any():
                break
            br = bridges(cur & ~ok, ok)
            if not br.any():
                break
            ok |= br; bridged |= br
        if bridged.any():                                                  # short loose ends beside a bridge, e.g. round a hole
            ok |= cur & ndimage.binary_dilation(bridged, ring, iterations=reach)
        need[:, :, k] = cur & ~ok
    return need, vox


def bridges(new, ok):
    """Runs of new cells along x or y, closed at both ends by supported cells, at most BRIDGE_MM long."""
    maxlen = int(BRIDGE_MM / PITCH)
    out = np.zeros_like(new)
    for axis in (0, 1):
        nn = np.moveaxis(new, axis, 0); kk = np.moveaxis(ok, axis, 0); oo = np.moveaxis(out, axis, 0)
        for j in np.nonzero(nn.any(0))[0]:
            idx = np.nonzero(nn[:, j])[0]
            for r in np.split(idx, np.nonzero(np.diff(idx) > 1)[0] + 1):
                a, b = r[0] - 1, r[-1] + 1
                if len(r) <= maxlen and a >= 0 and b < nn.shape[0] and kk[a, j] and kk[b, j]:
                    oo[r, j] = True
    return out


def plate_parts(path):
    root = E.fromstring(zipfile.ZipFile(path).read('3D/3dmodel.model'))
    for obj in root.iter(NS + 'object'):
        mesh = obj.find(NS + 'mesh')
        v = np.array([[float(x.attrib[k]) for k in 'xyz'] for x in mesh.find(NS + 'vertices')])
        f = np.array([[int(x.attrib[k]) for k in ('v1', 'v2', 'v3')] for x in mesh.find(NS + 'triangles')])
        yield obj.attrib['name'], trimesh.Trimesh(v, f, process=False)


if __name__ == '__main__':
    files = [Path(a) for a in sys.argv[1:]] or sorted(O.glob('MASCOT_*mm.3mf'))
    rows = []
    for fp in files:
        for name, m in plate_parts(fp):
            need, vox = unsupported(m)
            idx = np.argwhere(need)
            area = round(len(idx) * PITCH * PITCH)
            where = None
            if len(idx):
                pts = vox.indices_to_points(idx)
                where = [np.round(pts.min(0), 1).tolist(), np.round(pts.max(0), 1).tolist()]
            tris = []
            if len(idx):                          # downward faces next to a cell that needs support
                down = np.nonzero(m.face_normals[:, 2] < -0.2)[0]
                d, _ = cKDTree(pts).query(m.triangles_center[down])
                tris = down[d <= 1.5 * PITCH].tolist()
            rows.append(dict(plate=fp.name, part=name, support_area_mm2=area, support_region_plate_mm=where, support_triangles=tris))
            print(f'{fp.name:28s} {name:24s} needs support: {area:5d} mm2', where or '')
    if not sys.argv[1:]:
        (O / 'layout/support-check.json').write_text(json.dumps(dict(
            method=f'voxels {PITCH} mm; 45 deg rule; bridges up to {BRIDGE_MM} mm anchored at both ends; loose ends {LOOSE_END_MM} mm beside bridges',
            rows=rows), indent=2) + '\n')
