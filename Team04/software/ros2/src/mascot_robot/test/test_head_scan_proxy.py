"""Unit tests for head_scan_proxy reprojection geometry and scan_adapter laser_yaw_deg alignment."""
import math
import sys
import types
import numpy as np

# Allow pure-math tests to run on non-ROS machines too.
if 'rclpy' not in sys.modules:
    try:
        import rclpy  # noqa: F401
    except ImportError:
        rclpy_mod = types.ModuleType('rclpy')
        ex_mod = types.ModuleType('rclpy.executors')
        ex_mod.ExternalShutdownException = Exception
        node_mod = types.ModuleType('rclpy.node')
        node_mod.Node = object
        qos_mod = types.ModuleType('rclpy.qos')
        qos_mod.qos_profile_sensor_data = object()
        sm_mod = types.ModuleType('sensor_msgs')
        sm_msg = types.ModuleType('sensor_msgs.msg')
        sm_msg.LaserScan = object
        sys.modules.update({
            'rclpy': rclpy_mod, 'rclpy.executors': ex_mod, 'rclpy.node': node_mod,
            'rclpy.qos': qos_mod, 'sensor_msgs': sm_mod, 'sensor_msgs.msg': sm_msg,
        })

from mascot_robot.head_scan_proxy import reproject_scan
from mascot_robot.scan_adapter import canonical


def _make_canonical_scan(points_xy, n=500):
    """Build a synthetic canonical [-pi, pi) scan from donor-frame (x, y) obstacle points."""
    out = np.full(n, np.inf, dtype=float)
    step = 2.0 * math.pi / n
    for x, y in points_xy:
        r = math.hypot(x, y)
        a = math.atan2(y, x)
        k = int(math.floor((a + math.pi) / step + 0.5)) % n
        out[k] = min(out[k], r)
    return out, -math.pi, step


def test_reproject_forward_and_rear_wall_shift():
    # Donor (CHEST) sits at dx = -0.15 m behind HEAD.
    # Wall at x_head = +0.85 m is at x_chest = +1.00 m.
    # Wall at x_head = -1.00 m is at x_chest = -0.85 m.
    scan, amin, ainc = _make_canonical_scan([(1.00, 0.0), (-0.85, 0.0)])
    out = reproject_scan(scan, amin, ainc, dx=-0.15, dy=0.0, n=500)
    # Angle 0 is bin 250; angle -pi is bin 0.
    assert abs(out[250] - 0.85) < 1e-3, f'expected front 0.85 m, got {out[250]}'
    assert abs(out[0] - 1.00) < 1e-3, f'expected rear 1.00 m, got {out[0]}'


def test_reproject_lateral_parallax():
    # Point directly left of CHEST at (x_c = 0.0, y_c = +1.0) sits at (x_h = -0.15, y_h = +1.0) in HEAD frame.
    scan, amin, ainc = _make_canonical_scan([(0.0, 1.0)])
    out = reproject_scan(scan, amin, ainc, dx=-0.15, dy=0.0, n=500)
    expected_r = math.hypot(-0.15, 1.0)
    expected_a = math.atan2(1.0, -0.15)
    step = 2.0 * math.pi / 500
    k = int(math.floor((expected_a + math.pi) / step + 0.5)) % 500
    assert abs(out[k] - expected_r) < 1e-3, f'expected {expected_r:.4f} at bin {k}, got {out[k]}'


def test_self_mask_removes_unpowered_head_lidar_and_chassis():
    # Unpowered C1 on HEAD sits at x_c = +0.15, y_c = 0.0 (which transforms to x_h = 0.0, y_h = 0.0).
    # Rear ABDOMEN sits at x_c = -0.15, y_c = 0.0 (x_h = -0.30, y_h = 0.0).
    # Real obstacle stands just off-axis at x_c = +0.65, y_c = +0.18 (x_h = +0.50, y_h = +0.18).
    scan, amin, ainc = _make_canonical_scan([
        (0.15, 0.0), (0.17, 0.02), (0.13, -0.02),
        (-0.15, 0.0), (-0.18, 0.03),
        (0.65, 0.18),
    ])
    out = reproject_scan(scan, amin, ainc, dx=-0.15, dy=0.0, n=500)
    # Blocked center bin (250) and rear bin (0) must be masked to inf (NO false 0.0 m obstacle!).
    assert not np.isfinite(out[250]), f'front self-mask failed, got {out[250]}'
    assert not np.isfinite(out[0]), f'rear self-mask failed, got {out[0]}'
    # Real obstacle at (x_h = 0.50, y_h = 0.18) must remain intact at its exact transformed range & angle.
    exp_r = math.hypot(0.50, 0.18)
    exp_a = math.atan2(0.18, 0.50)
    k = int(math.floor((exp_a + math.pi) / (2.0 * math.pi / 500) + 0.5)) % 500
    assert abs(out[k] - exp_r) < 1e-3, f'expected {exp_r:.4f} at bin {k}, got {out[k]}'


def test_gap_fill_only_interpolates_continuous_surfaces():
    # Continuous rear wall at x_h = -0.50 m stretched slightly by parallax leaves no artificial holes,
    # while a sharp step discontinuity (0.50 m next to 2.00 m) is NOT bridged.
    n = 500
    step = 2.0 * math.pi / n
    scan = np.full(n, np.inf, dtype=float)
    # Place two rays at bins 124 and 126 at 1.00 m (leaving bin 125 empty -> should fill to ~1.00 m)
    for k in (124, 126):
        scan[k] = 1.00
    # Place two rays at bins 300 (0.50 m) and 302 (2.00 m) -> bin 301 must remain inf
    scan[300] = 0.50
    scan[302] = 2.00
    out = reproject_scan(scan, -math.pi, step, dx=0.0, dy=0.0, n=n, fill_gap_max_m=0.08)
    assert abs(out[125] - 1.00) < 1e-3
    assert not np.isfinite(out[301])


def test_sllidar_c1_arrow_forward_needs_180_deg_yaw():
    # sllidar_ros2 puts C1's device 0 deg (triangle arrow) at +180 deg (+pi) in scan_raw.
    # With C1 arrow pointing forward (same as camera), an object straight ahead at 0.60 m appears at +pi in scan_raw.
    n_raw = 500
    amin = -math.pi
    ainc = 2.0 * math.pi / n_raw
    raw = np.full(n_raw, np.inf, dtype=float)
    raw[0] = 0.60  # angle -pi == +pi (C1 device 0 deg = triangle arrow)
    aligned = canonical(raw, amin, ainc, math.radians(180.0), n=500)
    # Bin 250 is angle 0.0 rad (straight ahead in base_link).
    assert abs(aligned[250] - 0.60) < 1e-3, f'expected 0.60 m at angle 0 (bin 250), got {aligned[250]}'
    assert not np.isfinite(aligned[0])
