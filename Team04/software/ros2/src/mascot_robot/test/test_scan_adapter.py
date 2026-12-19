import math

import numpy as np

from mascot_robot.scan_adapter import canonical


def test_an_sllidar_scan_lands_where_the_simulator_puts_it():
    # sllidar_ros2's C1 layout: 360 bins from pi - 359 deg upwards; the C1 mounted backwards (its zero behind: 180 deg).
    n_raw, yaw = 360, math.radians(180.0)
    a_min, inc = math.pi - math.radians(359.0), math.radians(1.0)
    raw = np.full(n_raw, 5.0)
    j = int(round((math.radians(30.0) - yaw - a_min) / inc)) % n_raw        # a thing 30 deg left of base_link x
    raw[j] = 1.0
    raw[(j + 180) % n_raw] = 0.0                                            # no return straight opposite it
    out = canonical(raw, a_min, inc, yaw, n=500)
    a = -math.pi + 2 * math.pi / 500 * np.arange(500)                        # the simulator's layout
    near = np.abs((a - math.radians(30.0) + math.pi) % (2 * math.pi) - math.pi) < math.radians(0.5)
    assert near.any() and np.all(out[near] == 1.0)
    assert np.count_nonzero(out == 1.0) <= 2                                 # 1 deg of the C1 = 1-2 bins of 0.72
    opposite = np.abs((a - math.radians(-150.0) + math.pi) % (2 * math.pi) - math.pi) < math.radians(0.5)
    assert np.all(np.isinf(out[opposite]))
    assert np.count_nonzero(np.isfinite(out)) >= 495                        # every other bin has its nearest sample


def test_the_simulators_own_layout_passes_unchanged():
    r = np.linspace(0.5, 3.0, 500)
    out = canonical(r, -math.pi, 2 * math.pi / 500, 0.0, n=500)
    assert np.allclose(out, r)


def test_a_gap_wider_than_two_steps_reads_no_return():
    a_min, inc = -math.pi, math.radians(1.0)
    raw = np.full(360, 2.0)
    out = canonical(raw[:300], a_min, inc, 0.0, n=500)                     # the last 60 deg missing
    a = -math.pi + 2 * math.pi / 500 * np.arange(500)
    gap = (a > math.radians(122.0)) & (a < math.radians(178.0))
    assert np.all(np.isinf(out[gap])) and np.all(np.isfinite(out[~gap & (a < math.radians(117.0))]))
