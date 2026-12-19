"""Lidar scans from the MuJoCo world, without ROS or physics steps: for testing navigation on the real geometry.

MjScanner(w) builds the world once (mascot_sim.build_world: CAD meshes, clutter, walls); place() puts the robots'
base_links at given poses (their free joints, keeping each module's resting tilt) and scan() casts a C1 scan exactly
as the sim bridge does (sim_bridge._scan_slice: the unit's zero error and scan-field flatness, mj_multiRay on the
floor/boxes/walls/robot-visual groups excluding the robot's own body, then noise, 15 mm steps and dropped returns),
all rays at once as the robot stands still.
"""
import math

import numpy as np

from mascot_base import robot as R

AXLE_X = 0.075       # base_link lies this far behind the module frame's origin (its front edge; the module faces -x)


class MjScanner:
    def __init__(self, w):
        import importlib.util
        import sys
        import mujoco
        from mascot_sim.sim_bridge import find_sim_dir
        src = find_sim_dir() / 'source'
        sys.path.insert(0, str(src))
        S = sys.modules.get('mascot_sim_model')
        if S is None:                            # the ROS package mascot_sim has the model's name: load it as the bridge does
            spec = importlib.util.spec_from_file_location('mascot_sim_model', src / 'mascot_sim.py')
            S = sys.modules['mascot_sim_model'] = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(S)
        self.S, self.mj, self.w = S, mujoco, w
        self.m, self.d, spawn = S.build_world(w)
        self.free = {}
        for r in w['robots']:
            adr = self.m.jnt_qposadr[self.m.joint(f'{R.CAD_NAME[r]}_free').id]
            self.free[r] = (adr, self.d.qpos[adr:adr + 7].copy(), spawn[r][2])
        self.dropout = ((w.get('sensors') or {}).get('lidar') or {}).get('dropout', 0.0)

    def place(self, poses):
        """poses {robot: (x, y, heading)} of base_link; robots not named stay where they are."""
        for r, (x, y, h) in poses.items():
            adr, q0, h0 = self.free[r]
            ym = h - math.pi
            q = self.d.qpos
            q[adr:adr + 3] = (x - math.cos(ym) * AXLE_X, y - math.sin(ym) * AXLE_X, q0[2])
            turn = np.array([math.cos((h - h0) / 2), 0.0, 0.0, math.sin((h - h0) / 2)])
            self.mj.mju_mulQuat(q[adr + 3:adr + 7], turn, q0[3:7])
        self.mj.mj_kinematics(self.m, self.d)

    def scan(self, robot, rng, n=500):
        c = self.w['robots'][robot]
        M = R.CAD_NAME[robot]
        site = self.m.site(f'{M}_lidar').id
        rays = self.S.lidar_dirs(n, c.get('lidar_yaw_error_deg', 0.0), c.get('lidar_cone_deg', 0.0))
        vec = (rays @ self.d.site_xmat[site].reshape(3, 3).T).ravel()
        dist, gid = np.empty(n), np.empty(n, np.int32)
        self.mj.mj_multiRay(self.m, self.d, self.d.site_xpos[site].copy(), vec, np.array([1, 1, 0, 0, 0, 0], np.uint8), 1,
                            self.m.body(M).id, gid, dist, None, n, R.LIDAR_RANGE[1])
        return self.S.lidar_ranges(dist, rng, self.S.LIDAR_NOISE, self.S.LIDAR_RES, self.dropout, R.LIDAR_RANGE[0])
