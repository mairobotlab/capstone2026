"""The hand-copied sensor and wheel geometry must match the CAD (cad/model-index.json).

Checks mascot_base.robot (ROS frames, sim and robot), simulation/source/mascot_sim.py (the MuJoCo
model) and mascot_robot/config/robot.yaml (must not override CAD geometry). Skipped outside the
repository (e.g. on a robot that has only the ROS workspace).
"""
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from mascot_base import robot as R

ROOT = Path(__file__).resolve().parents[5]          # the repository: software/ros2/src/mascot_base/test -> ../../../../..
INDEX = ROOT / 'hardware/cad/model-index.json'
if not INDEX.exists():
    pytest.skip('CAD index not found (not in the repository)', allow_module_level=True)
CAD = json.loads(INDEX.read_text())
PARTS = CAD['parts']
OFFSET_MM = {'HEAD': 0.0, 'CHEST': 150.0, 'ABDOMEN': 300.0}     # module origins in the CAD assembly
TOL = 5e-5                                                        # m (0.05 mm)


def centre_mm(part, mod):
    b = PARTS[part]['bounds_mm']
    c = [(b[i] + b[i + 3]) / 2 for i in range(3)]
    return [c[0] - OFFSET_MM[mod], c[1], c[2]]


def stl_vertices(path):
    """Vertices (mm) of a binary STL."""
    rec = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(path.read_bytes(), rec, offset=84)['v'].reshape(-1, 3).astype(float)


def rocker_tips(mod):
    """(x, y) mm, module frame, of each rocker skid tip line (z 0.5) in the printed lower plates."""
    tips = []
    for side in ('L', 'R'):
        b = PARTS[f'{mod}_lower_{side}']['bounds_mm']
        v = stl_vertices(ROOT / f'hardware/cad/stl/{mod}_lower_{side}.stl') + np.array(b[:3])   # the STLs sit at the origin
        low = v[v[:, 2] < 0.6]
        low[:, 0] -= OFFSET_MM[mod]
        low = low[np.argsort(low[:, 0])]
        for grp in np.split(low, np.nonzero(np.diff(low[:, 0]) > 5)[0] + 1):    # one group per rocker
            tips.append((float(np.mean(grp[:, 0])), float(np.mean(grp[:, 1]))))
    return tips


def to_base(p_mm):
    """Module frame (mm, CAD) -> base_link (m)."""
    return (R.AXLE_X_CAD - p_mm[0] / 1000, -p_mm[1] / 1000, p_mm[2] / 1000)


def close(a, b):
    return all(abs(x - y) <= TOL for x, y in zip(a, b))


def test_mascot_base_matches_cad():
    assert R.CAMERA_PITCH_DEG == CAD['camera_down_deg']
    assert close(R.CAMERA_XYZ, to_base(CAD['camera_datum']))
    assert close(R.LASER_XYZ, to_base(CAD['lidar_datum']))
    assert abs(R.LASER_PITCH_DEG + CAD.get('lidar_tilt_deg', 0)) < 1e-3                   # tilted back = negative pitch
    for robot in R.ROLES:                             # (the CAD's modules; a second set's are the same: robot.role)
        mod = R.CAD_NAME[robot]
        assert close(R.IMU_XYZ[robot], to_base(centre_mm(f'{mod}_IMU_GY521', mod))), robot
        for side, sign in (('1', 1), ('-1', -1)):
            w = PARTS[f'{mod}_wheel_OEM_{side}']['bounds_mm']
            c = centre_mm(f'{mod}_wheel_OEM_{side}', mod)
            assert abs(R.WHEEL_RADIUS - (w[3] - w[0]) / 2000) <= TOL
            assert abs(R.AXLE_X_CAD - c[0] / 1000) <= TOL
            assert abs(R.TRACK / 2 - sign * c[1] / 1000) <= TOL


def test_simulation_matches_cad():
    pytest.importorskip('mujoco')
    spec = importlib.util.spec_from_file_location('mascot_sim_model', ROOT / 'software/simulation/source/mascot_sim.py')
    S = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(S)
    assert S.CAMERA['down_deg'] == CAD['camera_down_deg']
    assert close(S.CAMERA['pos'], [v / 1000 for v in CAD['camera_datum']])
    assert close(S.LIDAR['pos'], [v / 1000 for v in CAD['lidar_datum']])
    assert abs(S.LIDAR.get('tilt_deg', 0) - CAD.get('lidar_tilt_deg', 0)) < 1e-3
    for mod in OFFSET_MM:
        assert close(S.IMU[mod], [v / 1000 for v in centre_mm(f'{mod}_IMU_GY521', mod)]), mod
    markers = json.loads((ROOT / 'hardware/print/markers/marker-manifest.json').read_text())['markers']
    for mk in markers:
        assert S.TAGS[mk['module']] == mk['id']
        assert close(S.TAG['centre'], [v / 1000 for v in mk['local_center_mm']])
        assert abs(S.TAG['paper_m'] - mk['paper_square_mm'] / 1000) <= TOL
        assert R.TAG_IDS[mk['module'].lower()] == mk['id'] and abs(R.TAG_CODE_M - mk['black_square_mm'] / 1000) <= TOL
        c = mk['local_center_mm']
        assert close(R.TAG_XYZ, [0.075 - c[0] / 1000, -c[1] / 1000, c[2] / 1000]) and mk['face_normal'] == [1, 0, 0]
    assert S.BODIES['source_step_sha256'] == CAD['source_step_sha256']   # sim assets built from this CAD
    for mod in OFFSET_MM:                                                   # one skid sphere per CAD rocker
        tips, sim = rocker_tips(mod), [(x * 1000, y * 1000) for x, y in S.SKIDS[mod]]
        assert len(tips) == len(sim), (mod, tips)
        for t in tips:
            assert min(math.dist(t, q) for q in sim) < 1.0, (mod, t, sim)


def test_robot_config_does_not_override_cad_geometry():
    cfg = yaml.safe_load((ROOT / 'software/ros2/src/mascot_robot/config/robot.yaml').read_text())
    params = cfg['/**/robot_driver']['ros__parameters']
    assert 'camera_pitch_deg' not in params, 'camera tilt comes from the CAD (mascot_base); set it only from a measurement'
