import math
import types

import numpy as np

from mascot_skills.calibrate import match, resample


def room_scan(turned_deg, n=500, noise=0.01, seed=0):
    """A LaserScan of a 3 x 4 m room with a box in it, from a robot at (0.4, -0.3) turned by turned_deg."""
    g = np.random.default_rng(seed)
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    walls = [((-1.5, -2.0), (1.5, -2.0)), ((1.5, -2.0), (1.5, 2.0)), ((1.5, 2.0), (-1.5, 2.0)), ((-1.5, 2.0), (-1.5, -2.0)),
             ((0.8, 0.5), (1.1, 0.5)), ((1.1, 0.5), (1.1, 0.9)), ((1.1, 0.9), (0.8, 0.9)), ((0.8, 0.9), (0.8, 0.5))]
    p, r = np.array([0.4, -0.3]), []
    for ang in a + math.radians(turned_deg):
        d, best = np.array([math.cos(ang), math.sin(ang)]), np.inf
        for q0, q1 in walls:
            q0, q1 = np.array(q0), np.array(q1)
            m = np.array([d, q0 - q1]).T
            if abs(np.linalg.det(m)) < 1e-12:
                continue
            t, u = np.linalg.solve(m, q0 - p)
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        r.append(best + g.normal(0.0, noise))
    return types.SimpleNamespace(ranges=r, angle_min=-math.pi, angle_increment=2 * math.pi / n)


def test_match_finds_the_turn_past_whole_turns():
    """Scans 0.72 deg apart, 1 cm noise: the turn is found to 0.3 deg (0.04 % of two turns: the procedure's spec is
    0.1 %), either way, up to the search's edge."""
    a = resample(room_scan(0.0))
    for turned in (-21.6, -3.3, 0.0, 7.77, 25.0):
        got, cost = match(a, resample(room_scan(turned, seed=1)), 30.0)
        assert abs(got - turned) < 0.3, (turned, got)
        assert math.sqrt(cost) < 0.03
