"""Box candidates in the RPLIDAR C1 scan: small things standing free, for the camera to identify.

A standing box, and the tower, is a 50 mm square section at the scan height (104.8 mm): in a scan, a short run of
returns (27-69 mm wide within 2 m, 1-3 returns beyond) nearer than what is beside it. Walls and the floor are long or
not free-standing, bags are wide, chair legs are thin (under 30 mm when close enough to tell). Table legs (30-50 mm)
look the same as boxes and are left to the camera, as is colour, so the tier. Lying boxes (50 mm tall) are under the
scan plane, and so are standing tier-1 boxes on a unit whose scan field tilts up (datasheet flatness 0-1.5 deg): the
camera has to look for those itself (simulation/source/lidar_data.py).

candidates(): one scan, in the laser frame. train_rects(): where the docked train's own modules are, to mask. Tracks:
many scans in the odometry frame; a candidate counts once it was seen from more than one scan, which drops single stray
returns.
"""
import numpy as np

HALF = 0.025                    # half a box section: the centre is this far behind the face we see


def clusters(r):
    """Runs of neighbouring returns without a range jump (one missing return bridged; the scan is a circle)."""
    n, idx = len(r), np.flatnonzero(np.isfinite(r))
    if not len(idx):
        return []
    ra = r[idx]
    out = np.split(idx, np.flatnonzero((np.diff(idx) > 2) | (np.abs(np.diff(ra)) >= 0.05 + 0.03 * ra[:-1])) + 1)
    if len(out) > 1 and idx[0] + n - idx[-1] <= 2 and abs(r[idx[0]] - r[idx[-1]]) < 0.05 + 0.03 * r[idx[-1]]:
        out[0] = np.concatenate([out.pop(), out[0]])
    return out


def train_rects(robot, train, margin=0.03):
    """The docked train's modules as (xmin, xmax, ymin, ymax) in this robot's base_link (x forward, 150 mm pitch);
    train: the robots docked in a row, head first (not docked: just this robot)."""
    i, n = (list(train).index(robot), len(train)) if robot in train else (0, 1)
    return [(-0.075 - 0.15 * (n - 1 - i) - margin, 0.075 + 0.15 * i + margin, -0.09, 0.09)]


def inside(p, rects):
    return any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for x0, x1, y0, y1 in rects)


def candidates(r, angle_min, angle_inc, max_range=4.0, max_width=0.08, min_width_close=0.03):
    """Box-like things in one scan (ranges r, m; inf = none), laser frame: [dict(xy, n, width, range, idx)]."""
    r = np.asarray(r, float)
    a = angle_min + angle_inc * np.arange(len(r))
    out = []
    for c in clusters(r):
        rc = r[c]
        rm = float(np.median(rc))
        if rm > max_range:
            continue
        side = [r[(c[0] - 1) % len(r)], r[(c[-1] + 1) % len(r)]]
        farther = sum(not np.isfinite(x) or x > rm + 0.08 for x in side)
        if farther < (2 if len(c) == 1 else 1):
            continue    # no background beside it (a wall between two nearer things); one return: on both sides (a wall seen edge-on)
        p = np.stack([rc * np.cos(a[c]), rc * np.sin(a[c])], 1)
        width = float(np.linalg.norm(p[-1] - p[0]))
        if width > max_width or (len(c) >= 3 and width < min_width_close):
            continue                                        # too wide for a box, or a thin leg seen well
        m = p.mean(0)
        xy = m + HALF * m / np.linalg.norm(m)               # the section's centre is behind the face
        out.append(dict(xy=xy, n=len(c), width=width, range=rm, idx=c))
    return out


class Tracks:
    """Candidates gathered over scans in a fixed (odometry) frame: nearby sightings merge; a track is confirmed after
    `need` sightings in different scans."""

    def __init__(self, gate=0.08, need=2):
        self.gate, self.need, self.t = gate, need, []       # t: dict(xy, n, scans, last)

    def add(self, pts, scan_id):
        for q in pts:
            q = np.asarray(q, float)
            best = min(self.t, key=lambda t: np.linalg.norm(t['xy'] - q), default=None)
            if best is not None and np.linalg.norm(best['xy'] - q) < self.gate:
                best['xy'] = (best['xy'] * best['n'] + q) / (best['n'] + 1)
                best['n'] += 1
                best['scans'].add(scan_id)
                best['last'] = scan_id
            else:
                self.t.append(dict(xy=q, n=1, scans={scan_id}, last=scan_id))

    def prune(self, scan_id, age=20):
        """Forget unconfirmed tracks not seen for `age` scans (a long mission would pile up stray returns)."""
        self.t = [t for t in self.t if len(t['scans']) >= self.need or scan_id - t['last'] < age]

    def confirmed(self):
        return [t for t in self.t if len(t['scans']) >= self.need]
