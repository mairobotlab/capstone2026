"""The world at the lidar's height, in 2D: fast enough to test navigation and mission logic without MuJoCo.

World2D.from_world(w) reads a worldgen world (simulation/source/worldgen.py) the way mascot_sim.build_world builds it:
arena walls, the tower, boxes, chair legs (r 12 mm), table legs, bags, posts, each with its height. scan() casts a
C1's rays as mascot_sim does in MuJoCo, but flat: an object is hit where the unit's scan cone (flatness, datasheet
0-1.5 deg, + up) is still below the object's top, and a cone tilted down meets the floor. Other modules show as their
lidar housing (a 28 mm circle at scan height): that blocks what the CAD lidar audit reports (341 deg clear for HEAD or
ABDOMEN in a train, 322 deg for CHEST).
"""
import math

import numpy as np

LIDAR_Z = 0.104797          # scan centre height (mascot_base.robot.LASER_XYZ)
LASER_X = 0.075 - 0.086426  # scan centre along base_link x
HOUSING_R = 0.028           # C1 housing radius at scan height
BOX_LEN = {1: 0.110, 2: 0.215, 3: 0.320}
PITCH = 0.150


class World2D:
    def __init__(self):
        self.seg, self.seg_h, self.seg_tag = [], [], []       # (x1, y1, x2, y2), top height, owner
        self.cir, self.cir_h, self.cir_tag = [], [], []       # (x, y, r), top height, owner
        self.robots = {}                                      # name -> base_link pose (x, y, yaw): their lidar housings

    def rect(self, x, y, yaw, hx, hy, h, tag):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(x + c * u - s * v, y + s * u + c * v) for u, v in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
        for a, b in zip(pts, pts[1:] + pts[:1]):
            self.seg.append((*a, *b)), self.seg_h.append(h), self.seg_tag.append(tag)

    def circle(self, x, y, r, h, tag):
        self.cir.append((x, y, r)), self.cir_h.append(h), self.cir_tag.append(tag)

    @classmethod
    def from_world(cls, w, robot_poses=None):
        """robot_poses {name: (x, y, yaw)} of base_link; default: the world's spawn poses."""
        W = cls()
        sx, sy = w['arena']['size']
        for x, y, hx, hy in ((sx / 2, 0, 0, sy / 2), (-sx / 2, 0, 0, sy / 2), (0, sy / 2, sx / 2, 0), (0, -sy / 2, sx / 2, 0)):
            W.seg.append((x - hx, y - hy, x + hx, y + hy)), W.seg_h.append(w['arena'].get('wall_height', 0.3)), W.seg_tag.append('wall')
        t = w['tower']
        W.rect(t['x'], t['y'], math.radians(t.get('heading_deg', 0.0)), 0.025, 0.025, 0.15, 'tower')
        for i, b in enumerate(w['boxes']):
            L = BOX_LEN[b['tier']]
            yaw = math.radians(b.get('heading_deg', 0.0))
            if b.get('upright'):
                W.rect(b['x'], b['y'], yaw, 0.025, 0.025, L, f'box{i}')
            else:
                W.rect(b['x'], b['y'], yaw, L / 2, 0.025, 0.05, f'box{i}')
        for i, o in enumerate(w.get('obstacles', [])):
            x, y, h = o['x'], o['y'], math.radians(o.get('heading_deg', 0.0))
            c, s = math.cos(h), math.sin(h)
            at = lambda u, v: (x + u * c - v * s, y + u * s + v * c)
            if o['kind'] == 'chair':
                sz = o.get('size', (0.40, 0.40, 0.45))
                for u, v in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                    W.circle(*at(u * (sz[0] / 2 - 0.02), v * (sz[1] / 2 - 0.02)), 0.012, sz[2], f'obs{i}')
            elif o['kind'] == 'table':
                sz, lw = o.get('size', (1.2, 0.6, 0.72)), o.get('leg', 0.045)
                for u, v in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                    p = at(u * (sz[0] / 2 - lw), v * (sz[1] / 2 - lw))
                    W.circle(*p, lw / 2, sz[2], f'obs{i}') if o.get('round') else W.rect(*p, h, lw / 2, lw / 2, sz[2], f'obs{i}')
            elif o['kind'] == 'bag':
                sz = o.get('size', (0.30, 0.15, 0.35))
                W.rect(x, y, h, sz[0] / 2, sz[1] / 2, sz[2], f'obs{i}')
            elif o['kind'] == 'post':
                r, hg = o.get('size', (0.025, 0.72))
                W.circle(x, y, r, hg, f'obs{i}')
        W.robots = dict(spawn_poses(w) if robot_poses is None else robot_poses)
        W.freeze()
        return W

    def remove(self, tag):
        """Take an object out (a box loaded into the train)."""
        keep = [i for i, t in enumerate(self.seg_tag) if t != tag]
        self.seg, self.seg_h, self.seg_tag = [self.seg[i] for i in keep], [self.seg_h[i] for i in keep], [self.seg_tag[i] for i in keep]
        keep = [i for i, t in enumerate(self.cir_tag) if t != tag]
        self.cir, self.cir_h, self.cir_tag = [self.cir[i] for i in keep], [self.cir_h[i] for i in keep], [self.cir_tag[i] for i in keep]
        self.freeze()

    def put_lying_box(self, tag, x, y, yaw, tier):
        """A box lying on the floor (pushed out of the train)."""
        self.rect(x, y, yaw, BOX_LEN[tier] / 2, 0.025, 0.05, tag)
        self.freeze()

    def freeze(self):
        self.S = np.array(self.seg, float).reshape(-1, 4)
        self.Sh, self.St = np.array(self.seg_h, float), np.array(self.seg_tag)
        self.C = np.array(self.cir, float).reshape(-1, 3)
        self.Ch, self.Ct = np.array(self.cir_h, float), np.array(self.cir_tag)

    def cast(self, origin, angles, cone_deg=0.0, skip=()):
        """True range of each ray (world angles) from origin at scan height; inf where nothing is hit within 12 m."""
        o = np.asarray(origin, float)
        d = np.stack([np.cos(angles), np.sin(angles)], 1)
        tan_c = math.tan(math.radians(cone_deg))
        best = np.full(len(angles), np.inf)
        keep = ~np.isin(self.St, list(skip)) if skip else np.ones(len(self.S), bool)
        if keep.any():
            p1, e, H = self.S[keep, :2], self.S[keep, 2:] - self.S[keep, :2], self.Sh[keep]
            den = d[:, 0, None] * e[None, :, 1] - d[:, 1, None] * e[None, :, 0]
            w = p1[None] - o
            with np.errstate(divide='ignore', invalid='ignore'):
                t = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / den
                u = (w[..., 0] * d[:, None, 1] - w[..., 1] * d[:, None, 0]) / den
                z = LIDAR_Z + t * tan_c
            ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1) & (z < H[None]) & (z > 0)
            best = np.minimum(best, np.where(ok, t, np.inf).min(1))
        keep = ~np.isin(self.Ct, list(skip)) if skip else np.ones(len(self.C), bool)
        rob = [(x + LASER_X * math.cos(q), y + LASER_X * math.sin(q), HOUSING_R) for n, (x, y, q) in self.robots.items() if n not in skip]
        C = np.vstack([self.C[keep], np.array(rob, float).reshape(-1, 3)])
        Ch = np.concatenate([self.Ch[keep], np.full(len(rob), 0.2)])
        if len(C):
            c, r, H = C[:, :2], C[:, 2], Ch
            oc = o - c
            b = d @ oc.T                                        # rays x circles
            cc = (oc ** 2).sum(1) - r ** 2
            disc = b ** 2 - cc[None]
            with np.errstate(invalid='ignore'):
                t = -b - np.sqrt(disc)
                z = LIDAR_Z + t * tan_c
            ok = (disc >= 0) & (t > 1e-6) & (cc[None] > 0) & (z < H[None]) & (z > 0)
            best = np.minimum(best, np.where(ok, t, np.inf).min(1))
        if tan_c < 0:
            best = np.minimum(best, LIDAR_Z / -tan_c)          # a cone tilted down meets the floor
        best[best > 12.0] = np.inf
        return best

    def scan(self, robot, pose, rng=None, n=500, cone_deg=0.0, sigma=0.01, step=0.015, dropout=0.02, zero_deg=0.0):
        """A LaserScan's ranges (angle_min -pi, increment 2 pi / n, laser frame) for `robot` at base_link pose:
        noise, 15 mm steps and dropped returns as the C1 has them (rng None: exact). zero_deg: the unit's zero
        direction error (worldgen lidar_yaw_error_deg; mascot_sim.lidar_dirs turns the rays the same way)."""
        x, y, yaw = pose
        o = (x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw))
        a = -math.pi + 2 * math.pi / n * np.arange(n)
        r = self.cast(o, a + yaw + math.radians(zero_deg), cone_deg, skip=(robot,))
        if rng is not None:
            r = np.round((r + rng.normal(0, sigma, n)) / step) * step
            r[rng.random(n) < dropout] = np.inf
        r[r < 0.05] = np.inf
        return r


def body_hits(W, x, y, a, length, width, grow=0.0):
    """Tags of the world's objects that a body (length x width rectangle centred on (x, y), heading a, grown by `grow`
    on every side) overlaps, at any height: what it would drive into. Robots are not counted."""
    hl, hw = length / 2 + grow, width / 2 + grow
    c, s = math.cos(a), math.sin(a)
    to_body = lambda px, py: ((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c)
    hits = set()
    if len(W.S):
        u1, v1 = to_body(W.S[:, 0], W.S[:, 1])
        u2, v2 = to_body(W.S[:, 2], W.S[:, 3])
        # a segment overlaps the box iff it survives clipping to |u| <= hl, |v| <= hw (Liang-Barsky)
        t0, t1 = np.zeros(len(u1)), np.ones(len(u1))
        du, dv = u2 - u1, v2 - v1
        ok = np.ones(len(u1), bool)
        for p, q in ((-du, u1 + hl), (du, hl - u1), (-dv, v1 + hw), (dv, hw - v1)):
            with np.errstate(divide='ignore', invalid='ignore'):
                r = q / p
            par = p == 0
            ok &= ~(par & (q < 0))
            t0 = np.where(~par & (p < 0), np.maximum(t0, r), t0)
            t1 = np.where(~par & (p > 0), np.minimum(t1, r), t1)
        ok &= t0 <= t1
        hits |= set(W.St[ok])
    if len(W.C):
        u, v = to_body(W.C[:, 0], W.C[:, 1])
        du, dv = np.maximum(np.abs(u) - hl, 0), np.maximum(np.abs(v) - hw, 0)
        hits |= set(W.Ct[du * du + dv * dv <= W.C[:, 2] ** 2])
    return hits


def rects_overlap(a, la, wa, b, lb, wb):
    """Two rectangles (centre x, y, heading; length, width) overlap: no separating axis among their sides."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    for q in (a[2], a[2] + math.pi / 2, b[2], b[2] + math.pi / 2):
        c, s = math.cos(q), math.sin(q)
        ra = la / 2 * abs(math.cos(q - a[2])) + wa / 2 * abs(math.sin(q - a[2]))
        rb = lb / 2 * abs(math.cos(q - b[2])) + wb / 2 * abs(math.sin(q - b[2]))
        if abs(dx * c + dy * s) > ra + rb:
            return False
    return True


def spawn_poses(w):
    return {r: (c['x'], c['y'], math.radians(c.get('heading_deg', 0.0))) for r, c in (w.get('robots') or {}).items()}


def train_poses(head_pose, members):
    """base_link poses of a straight docked train, head first, 150 mm apart."""
    x, y, yaw = head_pose
    return {m: (x - i * PITCH * math.cos(yaw), y - i * PITCH * math.sin(yaw), yaw) for i, m in enumerate(members)}
