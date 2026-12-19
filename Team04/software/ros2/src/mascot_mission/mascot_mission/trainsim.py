"""A docked train in the 2D world, moved as run_plan moves it and with the errors the MuJoCo trials measured, for
closed-loop tests of navigation (navigate.Navigator) without MuJoCo.

Truth: a run goes 1 +- 3 % of what was asked, drifts sideways up to 1 cm per metre and turns up to 0.5 deg; a turn
turns 1 +- 1 % of the angle +- 0.5 deg about the train's middle, which itself slides up to `wander` (a 3-train's end
modules slide; CHEST moved 53-80 mm). Odometry reports members[0]'s motion with its own errors: runs 1 +- 2 %, turns
the gyro's 0.5 % + 0.5 deg, and in turns a sideways slide of up to `slide` (HEAD's wheels: up to 0.3 m). Every pose
the train passes through is checked against the world's true shapes: what it would have driven into is recorded.
"""
import math

import numpy as np

from mascot_mission.localize import compose, relative
from mascot_mission.sim2d import body_hits, rects_overlap, train_poses


class TrainSim:
    def __init__(self, W, members, head, body, rng, cones=None, slide=0.08, zeros=None):
        """cones, zeros: each member's lidar scan-cone tilt and zero direction error (deg), which the localizer does
        not know (worldgen lidar_cone_deg, lidar_yaw_error_deg)."""
        self.W, self.members, self.head, self.body, self.rng = W, list(members), tuple(head), body, rng
        self.cones, self.slide, self.zeros = cones or {}, slide, zeros or {}
        self.hits = []                               # (motion, tags) the true body touched
        self.peers = None                            # peers(): the other units' TrainSims (M2): seen, and touched

    def pivot(self):
        return compose(self.head, (-self.body.head_offset(), 0.0, 0.0))

    def _check(self, pv, what, grow=0.0):
        h = body_hits(self.W, pv[0], pv[1], pv[2], self.body.length, self.body.width, grow)
        for u in self.peers() if self.peers is not None else ():
            if rects_overlap(pv, self.body.length + 2 * grow, self.body.width + 2 * grow, u.pivot(), u.body.length, u.body.width):
                h = h | {'unit:' + '-'.join(u.members)}
        if h:
            self.hits.append((what, sorted(h)))

    def move(self, kind, v):
        u = self.rng.uniform
        before = self.head
        p0 = self.pivot()
        if kind == 'run':
            d = v * (1 + u(-0.03, 0.03))
            side, dth = abs(d) * u(-0.01, 0.01), math.radians(u(-0.5, 0.5))
            for s in np.linspace(0, 1, max(2, int(abs(d) / 0.01) + 1)):
                self._check(compose(p0, (s * d, s * side, s * dth)), 'run')
            p1 = compose(p0, (d, side, dth))
            rep = (v * (1 + u(-0.02, 0.02)), 0.0, 0.0)
        else:
            a = v * (1 + u(-0.01, 0.01)) + math.radians(u(-0.5, 0.5))
            slide = self.body.wander * min(1.0, abs(a) / (math.pi / 2))          # builds up as it turns (plan.Planner.wander)
            r, q = slide * math.sqrt(u(0, 1)), u(-math.pi, math.pi)
            for s in np.linspace(0, 1, max(2, int(abs(math.degrees(a))) + 1)):
                self._check((p0[0] + s * r * math.cos(q), p0[1] + s * r * math.sin(q), p0[2] + s * a), 'turn')
            p1 = (p0[0] + r * math.cos(q), p0[1] + r * math.sin(q), (p0[2] + a + math.pi) % (2 * math.pi) - math.pi)
            rep = None
        self.head = compose(p1, (self.body.head_offset(), 0.0, 0.0))
        true = relative(before, self.head)
        if rep is None:                              # a turn: the head's odometry, slid and with the gyro's error
            rep = (true[0] + u(-self.slide, self.slide), true[1] + u(-self.slide, self.slide),
                   true[2] * (1 + u(-0.005, 0.005)) + math.radians(u(-0.5, 0.5)))
        else:                                        # wheels do not measure the sideways drift
            rep = (rep[0], u(-0.005, 0.005), true[2] + math.radians(u(-0.3, 0.3)))
        return rep

    def place_robots(self):
        """Every module's lidar housing where it is: this train's and the other units'."""
        self.W.robots = train_poses(self.head, self.members)
        for u in self.peers() if self.peers is not None else ():
            self.W.robots.update(train_poses(u.head, u.members))

    def scans(self):
        self.place_robots()
        return {m: self.W.scan(m, self.W.robots[m], self.rng, cone_deg=self.cones.get(m, 0.0), zero_deg=self.zeros.get(m, 0.0))
                for m in self.members}
