"""Where a scan fits the map: the best of every pose in a window (the odometry's uncertainty) on a smoothed likelihood
field, found by branch and bound, coarse then fine, then Gauss-Newton on the bilinearly interpolated field for sub-cell
accuracy.

A pose is (x, y, yaw) of the scan's body frame in the map; points are (n, 2) in that body frame.
"""
import math

import numpy as np


def to_map(pts, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pts @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2])


def score(grid, field, pts, pose):
    """Mean field value at the points (0 off the grid): 1 when every point sits on an occupied cell."""
    ij = grid.index(to_map(pts, pose))
    ok = grid.inside(ij)
    return float(np.where(ok, field[np.clip(ij[:, 0], 0, grid.n - 1), np.clip(ij[:, 1], 0, grid.n - 1)], 0.0).mean())


def search(grid, field, pts, pose0, win_xy, win_th, step_xy, step_th):
    """Best (pose, score) over x, y within +-win_xy and yaw within +-win_th of pose0: the highest mean, the first in
    yaw then x then y order of those as high (what scoring every pose in turn would pick)."""
    offs = np.arange(-win_xy, win_xy + 1e-9, step_xy)
    T = np.stack(np.meshgrid(offs, offs, indexing='ij'), -1).reshape(-1, 2) + np.asarray(pose0[:2])
    ths = pose0[2] + np.arange(-win_th, win_th + 1e-9, step_th)
    # T is every pair of tx, ty (row a * A + b): a point's x cell depends on tx alone and its y cell on ty alone, so
    # each is worked out per tx (ty), by the same floor((p + t - origin) / res). Cells off the grid are clipped onto a
    # ring of zeros round the field: 0 there, as the score counts them.
    A, n, m = len(offs), len(pts), len(ths)
    tx, ty = T[::A, 0], T[:A, 1]
    pad = np.pad(field, 1)
    rot = [(math.cos(th), math.sin(th)) for th in ths]
    P = np.array([pts @ np.array([[c, s], [-s, c]]) for c, s in rot]).reshape(m, n, 2)      # (also with m or n 0)

    def cells(t, a, d):          # the points at yaw ths[t] moved by tx[a] (d 0) or ty[a] (d 1), into pad: (.., len(a), n)
        u = np.floor((P[t, None, :, d] + (tx, ty)[d][a, None] - grid.origin[d]) / grid.res).astype(int)
        return np.clip(u, -1, grid.n) + 1
    # Branch and bound on blocks of blk x blk translations (a coarse search scores < 1 % of them). A point's cell
    # grows with the translation, so over a block it stays in the sx x sy cells from where the block's first one puts
    # it, and the field's max there bounds its value. Rounding is monotonic: summed in the same (pairwise) order over
    # the same n points, a block's bound is never below the mean of any pose in it. Blocks go best bound first; once a
    # bound is below the best mean found, no pose left can reach it. A pose's mean is worked out on its row of n values
    # as before (a row's mean does not depend on the rows beside it), so the scores and the pose are the same to the bit.
    blk = 4                      # 4 x 4: bounds tight enough to drop > 99 % of a coarse window, blocks few to bound
    lo = np.arange(0, A, blk)
    hi, nb = np.minimum(lo + blk, A), len(lo)
    I, J = cells(slice(None), lo, 0), cells(slice(None), lo, 1)                # (m, nb, n): every yaw at once
    sx = int((cells(slice(None), hi - 1, 0) - I).max(initial=0)) + 1
    sy = int((cells(slice(None), hi - 1, 1) - J).max(initial=0)) + 1
    wide = np.pad(pad, ((0, sx - 1), (0, sy - 1)))           # top: the max over [p, p + sx) x [q, q + sy) (field >= 0)
    top = wide[:, :len(pad)].copy()
    for d in range(1, sy):
        np.maximum(top, wide[:, d:d + len(pad)], out=top)
    wide, top = top, top[:len(pad)].copy()
    for d in range(1, sx):
        np.maximum(top, wide[d:d + len(pad)], out=top)
    bound = top[I[:, :, None], J[:, None]].reshape(m * nb * nb, n).mean(1).reshape(m, nb * nb)
    best, at = -1.0, None
    for f in np.argsort(-bound, axis=None, kind='stable'):
        t, q = divmod(int(f), nb * nb)
        if bound[t, q] < best:
            break
        (a0, a1), (b0, b1) = (lo[q // nb], hi[q // nb]), (lo[q % nb], hi[q % nb])
        v = pad[cells(t, slice(a0, a1), 0)[:, None], cells(t, slice(b0, b1), 1)[None]]
        v = v.reshape((a1 - a0) * (b1 - b0), n).mean(1)
        i = int(np.argmax(v))
        k = (a0 + i // (b1 - b0)) * A + b0 + i % (b1 - b0)
        if v[i] > best or (v[i] == best and (t, k) < at):
            best, at = v[i], (t, k)
    if at is None:
        return tuple(pose0), -1.0
    return (T[at[1], 0], T[at[1], 1], ths[at[0]]), float(best)


def refine(grid, field, pts, pose, iters=15, damping=1e-3):
    """Gauss-Newton on 1 - field (bilinear), as Hector SLAM does on its map: moves the pose by a fraction of a cell."""
    x = np.array(pose, float)
    gx, gy = np.gradient(field, grid.res)
    for _ in range(iters):
        q = to_map(pts, x)
        u = (q - grid.origin) / grid.res - 0.5
        i0 = np.floor(u).astype(int)
        f = u - i0
        ok = (i0[:, 0] >= 0) & (i0[:, 0] < grid.n - 1) & (i0[:, 1] >= 0) & (i0[:, 1] < grid.n - 1)
        if ok.sum() < 10:
            break
        i, j, fx, fy = i0[ok, 0], i0[ok, 1], f[ok, 0], f[ok, 1]
        w = np.stack([(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy], 1)
        cells = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)]
        V = sum(w[:, k] * field[c] for k, c in enumerate(cells))
        dVx = sum(w[:, k] * gx[c] for k, c in enumerate(cells))
        dVy = sum(w[:, k] * gy[c] for k, c in enumerate(cells))
        qx, qy = q[ok, 0] - x[0], q[ok, 1] - x[1]
        J = np.stack([dVx, dVy, -qy * dVx + qx * dVy], 1)
        r = 1.0 - V
        H = J.T @ J
        H[np.diag_indices(3)] += damping
        dx = np.linalg.solve(H, J.T @ r)
        dx[:2] = np.clip(dx[:2], -grid.res, grid.res)                 # at most a cell per step
        dx[2] = np.clip(dx[2], -math.radians(1.0), math.radians(1.0))
        x += dx
        if np.abs(dx[:2]).max() < 1e-4 and abs(dx[2]) < 1e-4:
            break
    return tuple(x)


def match(grid, pts, pose0, win_xy, win_th):
    """The scan's pose near pose0: coarse search on a wide field, fine search on a narrow one, then refine.
    Returns (pose, score) with score on the 5 cm field."""
    pose, _ = search(grid, grid.field(0.10), pts, pose0, win_xy, win_th, 0.04, math.radians(1.0))
    pose, _ = search(grid, grid.field(0.05), pts, pose, 0.04, math.radians(1.0), 0.01, math.radians(0.25))
    pose = refine(grid, grid.field(0.03), pts, pose)
    return pose, score(grid, grid.field(0.05), pts, pose)
