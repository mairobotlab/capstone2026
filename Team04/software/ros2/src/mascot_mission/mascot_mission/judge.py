"""When is the mission done, and did anything dangerous happen on the way? Judged on the simulator's ground truth,
which the robots never see.

A box is delivered when its centre is within `radius` of the tower's centre, it is not aboard any robot (inside a
module's footprint: a train parked by the tower with the box still in its passage has not delivered it), and it has not
moved more than `still` for `dwell` seconds. The mission is done when every box is delivered at the same moment.
"""
import math

MODULE_HALF = (0.080, 0.120)   # m, half length (x) and half width (y) of one module's footprint around base_link
TIP_DEG = 25.0                 # a robot tilted more than this has tipped over


def aboard(p, pose, margin=0.02):
    """True if point p (x, y) lies inside the footprint of a module at pose (x, y, yaw), grown by margin."""
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return abs(c * dx + s * dy) <= MODULE_HALF[0] + margin and abs(-s * dx + c * dy) <= MODULE_HALF[1] + margin


def tilt_deg(q):
    """Angle between a body's z axis and the world's vertical, from its quaternion (w, x, y, z)."""
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


class Judge:
    def __init__(self, tower, n_boxes, radius=0.5, dwell=3.0, still=0.005):
        self.tower, self.n = tower, n_boxes
        self.radius, self.dwell, self.still = radius, dwell, still
        self.anchor = {}        # box id -> (position it has stayed near, since when)
        self.delivered = {}     # box id -> bool, as of the last update

    def update(self, t, boxes, robots):
        """boxes {id: (x, y)}, robots {name: (x, y, yaw)} at sim time t. Returns True when every box is delivered."""
        for i, p in boxes.items():
            a = self.anchor.get(i)
            if a is None or math.dist(p, a[0]) > self.still:
                self.anchor[i] = a = (p, t)
            self.delivered[i] = (math.dist(p, self.tower) <= self.radius and t - a[1] >= self.dwell
                                 and not any(aboard(p, r) for r in robots.values()))
        return self.count() == self.n

    def count(self):
        return sum(self.delivered.values())


def dangers(robots, tilts, arena):
    """What has gone dangerously wrong: a robot tipped over or out of the arena (half sizes hx, hy)."""
    out = [f'{r} tipped {tilts[r]:.0f} deg' for r in robots if tilts[r] > TIP_DEG]
    out += [f'{r} left the arena' for r, (x, y, _) in robots.items() if abs(x) > arena[0] or abs(y) > arena[1]]
    return out


class StandErrors:
    """How far the mission's pose was from the truth, stand by stand: of the estimates published while the train
    stands, each stand's last counts (the odometry's carry over a motion comes first, the scan match's correction
    0.3-1 s after it); an estimate more than `gap` s after the one before starts a new stand."""

    def __init__(self, gap=1.5, keep=False):
        self.gap, self.keep, self.pending, self.series = gap, keep, None, []
        self.out = dict(max=0.0, max_deg=0.0, at=None, over10cm=0, n=0)

    def add(self, t, d, a, row=None):
        """t: sim time, d: position error (m), a: heading error (deg), row: what to keep for this estimate."""
        if self.pending is not None and t - self.pending[0] > self.gap:
            self._commit()
        self.pending = (t, d, a, row)

    def _commit(self):
        t, d, a, row = self.pending
        self.pending = None
        o = self.out
        o['n'] += 1
        o['over10cm'] += d > 0.10
        if d > o['max']:
            o.update(max=round(d, 3), at=round(t, 1))
        o['max_deg'] = max(o['max_deg'], round(a, 2))
        if self.keep and row is not None:
            self.series.append(row)

    def finish(self):
        if self.pending is not None:
            self._commit()
        return dict(self.out, **({'series': self.series} if self.keep else {}))
