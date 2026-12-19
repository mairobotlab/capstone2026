"""Where a moving unit (one module, or a docked train) is in the mission frame, and the map it builds.

The train moves in plans, one straight run or one turn on the spot (mascot_skills.train.run_plan), and stands still
between them. So: carry the pose forward with odometry while it moves; when it stands, put every member's scan
together in the head's base_link (the train's own modules masked), match it to the map within a window as wide as the
odometry can be wrong, and add it to the map. Standing still, the scans are not smeared by motion (a C1 turns
during its 0.1 s scan) and the three lidars need no time alignment.

The map frame is the train's head at the start (docked start: every module's place is known from it).
# ponytail: no loop closure; fine in a <= 6 m arena whose walls stay in view; add a pose graph if drift shows.
"""
import math

import numpy as np

from mascot_mission.grid import Grid
from mascot_mission.scanmatch import match, refine, score, search, to_map
from mascot_mission.sim2d import LASER_X, PITCH

# How far the odometry can be off after one plan: a straight run (wheels, 2-3 % + slip) or a turn on the spot
# (a 3-train's wheels slide: HEAD/ABDOMEN odometry off up to 0.3 m, the gyro heading a few degrees).
# After a skill (LoadBox: line-ups, a push, turns of up to 120 deg; Unload: a back-up and a run), several of these.
WINDOW = {'run': (0.12, math.radians(4.0)), 'turn': (0.35, math.radians(10.0)), 'skill': (0.6, math.radians(20.0))}
ACCEPT = 0.30        # least score (mean 5 cm field) to trust a match and add the scan to the map
JUMP, SURE = 0.20, 0.85   # a match that moves the pose more than JUMP m is trusted only with a score of SURE: MuJoCo,
                     # 2760 relocalizations after skills: shifts p50 7 mm, p99 63 mm; the three over 0.5 m (0.61-0.95)
                     # scored 0.51-0.62 and were wrong (worlds5 10: H-A put 0.95 m off mapped a second wall across
                     # the arena, C had no way to the merge), the true big ones (0.17-0.29 m) scored 0.97-0.99


def compose(a, b):
    """Pose b (in a's frame) after pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], (a[2] + b[2] + math.pi) % (2 * math.pi) - math.pi)


def relative(a, b):
    """Pose b in a's frame (b = compose(a, relative(a, b)))."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, (b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi)


class Localizer:
    def __init__(self, members, pose0=(0.0, 0.0, 0.0), grid=None):
        self.members = list(members)                 # head first; pose = members[0]'s base_link in the map
        self.pose = tuple(pose0)
        self.grid = grid or Grid()
        self.rel = [(-i * PITCH, 0.0, 0.0) for i in range(len(self.members))]   # each member in members[0]'s frame
        self.drop = None             # drop(points (k, 2), map frame) -> True where a return is not mapped (other units)

    def points(self, scans):
        """Every member's returns (scans {member: ranges}, angle_min -pi, increment 2 pi / n) in members[0]'s
        base_link, without those on the train itself; and each return's lidar position there."""
        P, O = [], []
        for i, m in enumerate(self.members):
            r = scans.get(m)
            if r is None:
                continue
            r = np.asarray(r, float)
            a = -math.pi + 2 * math.pi / len(r) * np.arange(len(r))
            ok = np.isfinite(r) & (r < 8.0)
            lx = LASER_X - i * PITCH
            P.append(np.stack([r[ok] * np.cos(a[ok]) + lx, r[ok] * np.sin(a[ok])], 1))
            O.append(np.tile([lx, 0.0], (ok.sum(), 1)))
        P, O = np.vstack(P), np.vstack(O)
        on_train = (P[:, 0] > -0.075 - PITCH * (len(self.members) - 1) - 0.03) & (P[:, 0] < 0.075 + 0.03) & (np.abs(P[:, 1]) < 0.12)
        return P[~on_train], O[~on_train]

    def moved(self, delta):
        """Odometry: members[0] moved by delta (x, y, yaw) in its own frame of before the move."""
        self.pose = compose(self.pose, delta)

    def own_points(self, scans, i):
        """members[i]'s returns in its own base_link, the train masked (as in points())."""
        if scans.get(self.members[i]) is None:
            return np.zeros((0, 2)), np.zeros((0, 2))
        P, O = self.points({self.members[i]: scans[self.members[i]]})
        return P + [i * PITCH, 0.0], O + [i * PITCH, 0.0]

    def refine_member(self, P, pose, win_xy=0.03, win_th=math.radians(3.0)):
        """One member's own scan against the map, near `pose`. Returns (pose, score)."""
        if len(P) < 30:
            return pose, 0.0
        p, _ = search(self.grid, self.grid.field(0.05), P, pose, win_xy, win_th, 0.01, math.radians(0.25))
        p = refine(self.grid, self.grid.field(0.03), P, p)
        return p, score(self.grid, self.grid.field(0.05), P, p)

    def bent(self, own):
        """Every member's points in members[0]'s base_link, each moved by its estimated dock bend (self.rel)."""
        P = [to_map(Pi, self.rel[i]) for i, (Pi, _) in enumerate(own) if len(Pi)]
        O = [to_map(Oi, self.rel[i]) for i, (_, Oi) in enumerate(own) if len(Oi)]
        return np.vstack(P), np.vstack(O)

    def joint_refine(self, own, head, iters=12, weight=1.0):
        """members[0]'s pose and every member's place in the train, together: Gauss-Newton on the 3 cm field over
        every member's points (the head pose gets all of them), each member's bend held near the straight train by a
        prior as stiff as the dock's play (along 5 mm, sideways 1 cm, 2 deg). Returns (head, rel)."""
        g = self.grid
        field = g.field(0.03)
        gx, gy = np.gradient(field, g.res)
        n = len(self.members)
        x = np.array(list(head) + [v for i in range(1, n) for v in self.rel[i]], float)
        nominal = np.array([v for i in range(1, n) for v in (-i * PITCH, 0.0, 0.0)])
        inv_var = weight / np.array([0.005, 0.01, math.radians(2.0)] * (n - 1)) ** 2
        rot = lambda a: np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        for _ in range(iters):
            H, b = np.zeros((len(x), len(x))), np.zeros(len(x))
            Rh = rot(x[2])
            for i, (P, _) in enumerate(own):
                if len(P) < 10:
                    continue
                rel = np.zeros(3) if i == 0 else x[3 * i:3 * i + 3]
                u = P @ rot(rel[2]).T + rel[:2]                           # the member's points in the head's frame
                q = u @ Rh.T + x[:2]
                w = (q - g.origin) / g.res - 0.5
                i0 = np.floor(w).astype(int)
                f = w - i0
                ok = (i0[:, 0] >= 0) & (i0[:, 0] < g.n - 1) & (i0[:, 1] >= 0) & (i0[:, 1] < g.n - 1)
                if ok.sum() < 10:
                    continue
                ci, cj, fx, fy = i0[ok, 0], i0[ok, 1], f[ok, 0], f[ok, 1]
                wts = [(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy]
                cells = [(ci, cj), (ci + 1, cj), (ci, cj + 1), (ci + 1, cj + 1)]
                V = sum(wk * field[c] for wk, c in zip(wts, cells))
                dV = np.stack([sum(wk * gx[c] for wk, c in zip(wts, cells)), sum(wk * gy[c] for wk, c in zip(wts, cells))], 1)
                qq, uu = q[ok] - x[:2], u[ok] - rel[:2]
                cols = [dV[:, 0], dV[:, 1], -qq[:, 1] * dV[:, 0] + qq[:, 0] * dV[:, 1]]      # head x, y, yaw
                idx = [0, 1, 2]
                if i > 0:
                    dR = dV @ Rh                                               # dV . Rh e_k: the member's x, y
                    lever = np.stack([-uu[:, 1], uu[:, 0]], 1) @ Rh.T          # Rh R'(yaw_i) p
                    cols += [dR[:, 0], dR[:, 1], (dV * lever).sum(1)]
                    idx += [3 * i, 3 * i + 1, 3 * i + 2]
                J = np.stack(cols, 1)
                r = 1.0 - V
                H[np.ix_(idx, idx)] += J.T @ J
                b[idx] += J.T @ r
            H[3:, 3:] += np.diag(inv_var)
            b[3:] -= inv_var * (x[3:] - nominal)
            H[np.diag_indices(len(x))] += 1e-3
            dx = np.linalg.solve(H, b)
            dx[0::3] = np.clip(dx[0::3], -g.res, g.res)
            dx[1::3] = np.clip(dx[1::3], -g.res, g.res)
            dx[2::3] = np.clip(dx[2::3], -math.radians(1.0), math.radians(1.0))
            x += dx
            if np.abs(dx).max() < 1e-5:
                break
        rel = [(0.0, 0.0, 0.0)] + [tuple(x[3 * i:3 * i + 3]) for i in range(1, n)]
        return tuple(x[:3]), rel

    def update_bends(self, own, head):
        """Where each member sits relative to members[0], from its own scan: the docks bend (up to 2.4 deg each seen in
        MuJoCo, and they add up along the train) and have 3.3 mm of play; a member's lidar zero error looks the same
        and is taken in with it. Kept within 5 deg and 3 cm of the straight train (a larger answer is a bad match)."""
        for i in range(1, len(self.members)):
            p, s = self.refine_member(own[i][0], compose(head, self.rel[i]))
            if s < ACCEPT:
                continue
            r = relative(head, p)
            if abs(r[0] + i * PITCH) < 0.03 and abs(r[1]) < 0.03 and abs(r[2]) < math.radians(5.0):
                self.rel[i] = r

    def correct(self, scans, motion='turn'):
        """The train stands still: match its scans to the map (window for the last `motion`), and map them.
        All members' scans together find members[0] (a wide window needs many points), each moved by its member's
        dock bend; then the bends are updated from each member's own scan, the pose refined once more with them, and
        every member's scan mapped from where it is. Returns dict(accepted, score, shift_m, turn_deg): how far the
        match moved the odometry's pose."""
        own = [self.own_points(scans, i) for i in range(len(self.members))]
        if not any(len(P) for P, _ in own):          # no scan came: nothing to correct with
            return dict(accepted=False, score=0.0, shift_m=0.0, turn_deg=0.0)
        if self.grid.empty():                        # the first scans: the map starts at members[0]
            P, O = own[0]
            self.map(to_map(O, self.pose), to_map(P, self.pose))
            self.update_bends(own, self.pose)
            for i, (Pi, Oi) in enumerate(own[1:], 1):          # the others once each, where their bends put them
                if len(Pi):
                    p = compose(self.pose, self.rel[i])
                    self.map(to_map(Oi, p), to_map(Pi, p))
            return dict(accepted=True, score=1.0, shift_m=0.0, turn_deg=0.0)
        P, O = self.bent(own)
        win_xy, win_th = WINDOW[motion]
        pose, s = match(self.grid, P, self.pose, win_xy, win_th)
        if s < ACCEPT:
            return dict(accepted=False, score=round(s, 3), shift_m=0.0, turn_deg=0.0)
        pose, rel = self.joint_refine(own, pose)
        for i, r in enumerate(rel[1:], 1):           # a bend beyond what a dock allows is a bad answer: keep the last
            if abs(r[0] + i * PITCH) < 0.03 and abs(r[1]) < 0.03 and abs(r[2]) < math.radians(5.0):
                self.rel[i] = r
        P, O = self.bent(own)
        shift = math.dist(pose[:2], self.pose[:2])
        if shift > JUMP and s < SURE:                # a far jump on a middling match: a wrong one, the odometry kept
            return dict(accepted=False, score=round(s, 3), shift_m=round(shift, 4), turn_deg=0.0)
        out = dict(accepted=True, score=round(s, 3), shift_m=round(shift, 4),
                   turn_deg=round(math.degrees(relative(self.pose, pose)[2]), 2))
        self.pose = pose
        self.map(to_map(O, pose), to_map(P, pose))
        return out

    def map(self, origins, hits):
        if self.drop is not None:
            keep = ~self.drop(hits)
            origins, hits = origins[keep], hits[keep]
        self.grid.update(origins, hits)
