import math

import numpy as np

from mascot_perception.scan import Tracks, candidates, clusters, inside, train_rects

N = 500
A = -math.pi + 2 * math.pi / N * np.arange(N)


def cast(squares=(), circles=(), wall=3.0):
    """Ranges of a 2D scan from the origin: squares (cx, cy, side, yaw), circles (cx, cy, r), a round wall."""
    r = np.full(N, wall)
    for i, a in enumerate(A):
        d = np.array([math.cos(a), math.sin(a)])
        for cx, cy, rr in circles:
            b = d @ [cx, cy]
            q = b * b - (cx * cx + cy * cy - rr * rr)
            if q >= 0 and b - math.sqrt(q) > 0:
                r[i] = min(r[i], b - math.sqrt(q))
        for cx, cy, s, yaw in squares:                        # slab test in the square's own frame
            c, sn = math.cos(yaw), math.sin(yaw)
            o = np.array([-(c * cx + sn * cy), -(-sn * cx + c * cy)])
            v = np.array([c * d[0] + sn * d[1], -sn * d[0] + c * d[1]])
            with np.errstate(divide='ignore'):
                t1, t2 = (-s / 2 - o) / v, (s / 2 - o) / v
            tn, tf = np.minimum(t1, t2).max(), np.maximum(t1, t2).min()
            if tn <= tf and tn > 0:
                r[i] = min(r[i], tn)
    return r


def test_box_found_leg_and_wall_not():
    r = cast(squares=[(1.0, 0.3, 0.05, 0.4)], circles=[(0.5, -0.4, 0.012)])
    c = candidates(r, -math.pi, 2 * math.pi / N)
    assert len(c) == 1 and np.linalg.norm(c[0]['xy'] - [1.0, 0.3]) < 0.015   # the box; the 24 mm leg and the wall are not


def test_excluded_train_mate_and_wraparound():
    r = cast(squares=[(-0.3, 0.0, 0.05, 0.0), (1.2, -0.5, 0.05, 1.0)])
    rects = train_rects('head', ['head', 'chest', 'abdomen'])                  # the chest 150 mm, abdomen 300 mm behind
    c = [q for q in candidates(r, -math.pi, 2 * math.pi / N) if not inside(q['xy'], rects)]
    assert len(c) == 1 and np.linalg.norm(c[0]['xy'] - [1.2, -0.5]) < 0.015
    assert len(clusters(np.full(N, 2.0))) == 1                                # the scan is a circle: one wall, not two


def test_tracks_need_two_scans():
    t = Tracks()
    t.add([[1.0, 0.0], [2.0, 2.0]], 0)
    t.add([[1.02, 0.01]], 1)
    assert [list(np.round(x['xy'], 2)) for x in t.confirmed()] == [[1.01, 0.0]]
    t.prune(30)
    assert len(t.t) == 1                                                        # the unconfirmed one is forgotten
