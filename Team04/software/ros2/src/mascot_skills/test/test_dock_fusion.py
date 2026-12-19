import math

import numpy as np

from mascot_base.robot import TAG_XYZ
from mascot_perception.tags import cone_deg
from mascot_skills.dock import fuse, interval, to_odom


def sightings(face_bias_deg, n=40, seed=1):
    """A leader standing at (1.0, 0.2, 30 deg) in odometry; its tag seen from n poses closing in from 350 to 110 mm near
    its axis (up to 8 mm off: a found tag is seen nearly face on), centres with 2 / 1 mm noise, faces' yaw with 15 deg
    noise plus a bias (the IPPE pick on the wrong side), moved off the line of sight by at most cone_deg as leader_pose
    does. Returns the sightings, the last pose and the true leader there."""
    g = np.random.default_rng(seed)
    leader = np.array([1.0, 0.2, math.radians(30)])
    c0, s0 = math.cos(leader[2]), math.sin(leader[2])
    tag = leader[:2] + [c0 * TAG_XYZ[0] - s0 * TAG_XYZ[1], s0 * TAG_XYZ[0] + c0 * TAG_XYZ[1]]
    obs = []
    for k in range(n):
        back, side = 0.35 - 0.24 * k / (n - 1), g.uniform(-0.008, 0.008)
        pose = np.array([*(tag - back * np.array([c0, s0]) + side * np.array([-s0, c0])), leader[2] + g.normal(0, math.radians(5))])
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = tag - pose[:2]
        tx, ty = c * dx + s * dy, -s * dx + c * dy
        los, face = math.atan2(ty, tx), leader[2] - pose[2] + math.radians(face_bias_deg + g.normal(0, 15))
        cone = math.radians(cone_deg(math.hypot(tx, ty)))
        seen = (tx + g.normal(0, 0.002), ty + g.normal(0, 0.001), los + min(cone, max(-cone, face - los)), los)
        obs.append((math.hypot(tx, ty), *to_odom(pose, seen)))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = leader[:2] - pose[:2]
    return obs, pose, (c * dx + s * dy, -s * dx + c * dy, leader[2] - pose[2])


def test_still_leader_seen_from_moving_follower():
    obs, pose, truth = sightings(0.0)
    x, y, yaw = fuse(obs, pose)
    assert abs(x - truth[0]) < 0.003 and abs(y - truth[1]) < 0.003 and abs(math.degrees(yaw - truth[2])) < 3


def test_faces_all_wrong_side_kept_by_lines_of_sight():
    obs, pose, truth = sightings(12.0)
    x, y, yaw = fuse(obs, pose)
    assert abs(math.degrees(yaw - truth[2])) < 5 and abs(y - truth[1]) < 0.004


def test_hook_interval_covers_the_mean():
    """A hook at 0.5 deg read at 50 Hz for 1 s with 1 deg of noise: the top of the interval is below the truth about
    once in a thousand; too few slices read gives no interval."""
    g = np.random.default_rng(3)
    miss = 0
    for _ in range(2000):
        m, h = interval([(k / 50, 0.5 + g.normal(0.0, 1.0)) for k in range(50)], 0.0, 1.0)
        miss += m + h < 0.5
        assert 0.1 < h < 1.5                                                 # 10 slices: its width varies
    assert miss <= 6
    assert interval([(k / 50, 0.0) for k in range(20)], 0.0, 1.0) is None     # 0.4 s of a 1 s window: 4 slices
