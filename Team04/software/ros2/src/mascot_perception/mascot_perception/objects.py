"""What one robot has found around it: things from the lidar, told apart by the camera, in the odometry frame.

The lidar finds things (scan.candidates: box-sized, tracked over scans). The camera decides what they are when it is
close (boxes.detect, calibrated): a confirmed box or tower detection where a thing stands gives it its kind, its tier
(the box's colour) and whether it stands or lies; a thing the camera has looked at closely `obstacle_looks` times with
no box colour there is an obstacle (a chair or table leg, a post, a robot). What the lidar cannot see (lying boxes,
standing tier-1 boxes on a lidar whose scan tilts up) comes from confirmed camera detections alone. Where to go, the
map and sharing between robots are not here: they are learnt later (stage 4). A camera detection belongs to a lidar
thing by bearing (the camera measures sideways well) and loosely by range: from 80 mm up, a 0.3 deg pitch error (what a
calibration leaves) moves a floor point 65 mm at 1 m, so the range tolerance grows with its square; the lidar's
position (13 mm) is kept.
"""
import math
from collections import Counter

import numpy as np

KIND = {'tier1': ('box', 1), 'tier2': ('box', 2), 'tier3': ('box', 3), 'tower': ('tower', 0)}


class ObjectTable:
    def __init__(self, gate=0.08, need_votes=2, majority=0.8, obstacle_looks=3):
        self.gate, self.need_votes, self.majority, self.obstacle_looks = gate, need_votes, majority, obstacle_looks
        self.t, self.next_id = [], 1

    def _near(self, xy, gate=None):
        best = min(self.t, key=lambda o: np.linalg.norm(o['xy'] - xy), default=None)
        return best if best is not None and np.linalg.norm(best['xy'] - xy) < (gate or self.gate) else None

    def _seen_from(self, xy, origin):
        """The thing a camera detection at xy (seen from origin) belongs to: within 40 mm across the line of sight and
        0.03 + 0.12 r^2 m along it, the nearest across; else None."""
        v = np.asarray(xy, float) - origin
        r = float(np.linalg.norm(v))
        u = v / max(r, 1e-6)
        best, best_side = None, 0.04
        for o in self.t:
            w = o['xy'] - origin
            along, side = float(w @ u), abs(float(w[0] * u[1] - w[1] * u[0]))
            if side < best_side and abs(along - r) < 0.03 + 0.12 * along * along:
                best, best_side = o, side
        return best

    def _new(self, xy, t):
        o = dict(id=self.next_id, xy=np.array(xy, float), lidar=set(), lidar_xy=[], cam_xy=[], votes=Counter(), empty=0, last=t,
                 axes=[], faces=[], tinted=0)
        self.next_id += 1
        self.t.append(o)
        return o

    def _place(self, o):
        """Lidar positions (13 mm p50) before camera ones (11-27 mm within 1 m, worse beyond)."""
        o['xy'] = np.mean(o['lidar_xy'][-20:], 0) if len(o['lidar']) >= 2 else np.mean(o['cam_xy'][-20:], 0) if o['cam_xy'] else o['xy']

    def lidar(self, pts, scan_id, t):
        """Box-sized things in one scan, odometry frame."""
        for q in pts:
            q = np.asarray(q, float)
            o = self._near(q) or self._new(q, t)
            o['lidar'].add(scan_id)
            o['lidar_xy'].append(q)
            o['last'] = t
            self._place(o)

    def reanchor(self, pts, near=0.3, agree=0.03, least=2):
        """After a docked train turned on the spot: its wheels slid sideways, so this robot's odometry moved by up to
        0.3 m that no encoder measured, and every thing found before sits off where the lidar finds it now (as a new
        thing, its looks begun again, and the old one in front of it in the camera's view). The shift that brings
        the established things (two scans or more) onto this scan's points: each point and its nearest within `near`
        (each the other's nearest), when `least` or more of their offsets agree within `agree` of the median; every
        thing moves by their mean. Returns the shift, or None (too few to tell)."""
        est = [o for o in self.t if len(o['lidar']) >= 2]
        if len(est) < least or len(pts) < least:
            return None
        P, E = np.asarray(pts, float), np.array([o['xy'] for o in est])
        d = np.linalg.norm(P[:, None, :] - E[None, :, :], axis=2)
        i = np.arange(len(P))
        j = d.argmin(axis=1)
        mutual = (d[i, j] < near) & (d.argmin(axis=0)[j] == i)
        off = P[mutual] - E[j[mutual]]
        if len(off) < least:
            return None
        good = np.linalg.norm(off - np.median(off, axis=0), axis=1) < agree
        if good.sum() < least:
            return None
        shift = off[good].mean(axis=0)
        for o in self.t:
            o['xy'] = o['xy'] + shift
            o['lidar_xy'] = [q + shift for q in o['lidar_xy']]
            o['cam_xy'] = [q + shift for q in o['cam_xy']]
        return shift

    def camera(self, dets, t, looked_at, origin):
        """One camera look from odometry position origin (the camera). dets: [(xy odometry, cls, standing, confirmed
        [, a lying box's axis: rad in odometry])] (boxes.detect, moved into odometry). looked_at(xy): True when a thing there would be in clear view, close
        enough to judge (0.25-1.0 m)."""
        origin = np.asarray(origin, float)
        colour, tinted = [], set()
        for xy, cls, standing, confirmed, *axis in dets:
            o = self._seen_from(xy, origin)
            colour.append(o['xy'] if o is not None else np.asarray(xy, float))
            if not confirmed:
                if o is not None and len(o['lidar']) >= 2 and looked_at(o['xy']):
                    tinted.add(id(o))                       # colour on it, close and in clear view, and not a box's sizes
                continue                                    # colour but not the sizes yet: look again closer
            xy = np.asarray(xy, float)
            o = o or self._new(xy, t)
            o['votes'][(*KIND[cls], bool(standing))] += 1
            if axis and axis[0] is not None:                # a lying box's axis (mod pi), a standing one's face (mod pi/2)
                o['axes' if not standing else 'faces'].append(float(axis[0]) % (math.pi if not standing else math.pi / 2))
            o['cam_xy'].append(xy)
            o['last'] = t
            self._place(o)
        for o in self.t:                                    # a thing in clear view with no box colour on it: one empty look
            if len(o['lidar']) >= 2 and looked_at(o['xy']) and all(np.linalg.norm(o['xy'] - c) > 1.5 * self.gate for c in colour):
                o['empty'] += 1
            elif id(o) in tinted:
                o['tinted'] += 1

    def objects(self):
        out = []
        for o in self.t:
            if len(o['lidar']) < 2 and not o['votes']:
                continue                                    # one stray lidar return
            n = sum(o['votes'].values())
            (kind, tier, standing), best = o['votes'].most_common(1)[0] if n else (('unknown', 0, False), 0)
            if n >= self.need_votes and best >= self.majority * n:
                conf = best / (n + o['empty'])
            elif not n and o['empty'] + o['tinted'] >= self.obstacle_looks + (1 if o['tinted'] else 0):
                kind, tier, standing, conf = 'obstacle', 0, False, min(1.0, o['empty'] / (2 * self.obstacle_looks))
                # (tinted: a thing in a box's colour whose sizes are not a box's, looked at closely again and again: a
                # chair in a box's colour, the worlds have them; a box that close confirms in a look or two. One look
                # more than an empty one. A confirmed look later makes it a box again.)
            else:
                kind, tier, standing, conf = 'unknown', 0, False, 0.0
            a = np.array(o['axes'][-20:])                   # a lying box's axis: the mean of doubled angles (0 = pi)
            yaw = math.atan2(np.sin(2 * a).mean(), np.cos(2 * a).mean()) / 2 % math.pi if kind == 'box' and not standing and len(a) else math.nan
            f = np.array(o['faces'][-20:])                  # a standing box's faces: quadrupled (0 = 90 deg)
            if kind == 'box' and standing and len(f):
                yaw = math.atan2(np.sin(4 * f).mean(), np.cos(4 * f).mean()) / 4 % (math.pi / 2)
            out.append(dict(id=o['id'], xy=o['xy'], kind=kind, tier=tier, standing=standing, yaw=yaw, confidence=round(conf, 3),
                            lidar_scans=len(o['lidar']), camera_looks=best if n else o['empty'], last=o['last']))
        return out
