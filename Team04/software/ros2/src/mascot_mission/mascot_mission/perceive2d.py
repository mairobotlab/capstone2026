"""What the train finds, in the 2D world: lidar candidates through the robots' own code (mascot_perception.scan:
candidates() and Tracks, so table legs look like boxes and thin chair legs drop out as they do on the robots), and the
HEAD camera telling them apart, with a simple visibility model standing in for mascot_perception.objects.

Camera (HEAD's, 54 deg wide): an object is identified when it is within `reach` of the camera, within +-`half_fov` of
its axis, nothing taller than the camera stands in between, and a look succeeds (`p_look`: the train stands still with
the camera on it). It sees boxes the lidar cannot (lying ones, standing tier-1 ones under an up-tilted scan cone).
Knowledge: records as mascot_interfaces/Object has them (id, x, y, kind box|tower|obstacle|unknown, tier, standing).
"""
import math

import numpy as np

from mascot_perception.scan import Tracks, candidates, inside, train_rects
from mascot_mission.localize import compose
from mascot_mission.scanmatch import to_map
from mascot_mission.plan import FACE_ERR
from mascot_mission.sim2d import BOX_LEN, LASER_X

CAMERA = (0.075 - 0.008, -0.034)       # HEAD camera in base_link (mascot_base.robot.CAMERA_XYZ)
FACE_RANGE = 0.75                      # m: the objects node's face_range_m


def face_error(rng, r):
    """A standing box's faces as the camera's bottom edge gives them from r m (camera to centre), rad: MuJoCo, the
    detector on 108 views each 0.44-1.04 m (diagU face2.py): |error| p90 1.5, 5, 10, 10, 20 deg, at most 2, 10, 10, 28,
    30 deg (a half normal through the p90s, cut at the most)."""
    at = [0.44, 0.59, 0.74, 0.89, 1.04]
    sd, cap = np.interp(r, at, [0.9, 3.0, 6.1, 6.1, 12.2]), np.interp(r, at, [2.0, 10.0, 10.0, 28.0, 30.0])
    return math.radians(float(np.clip(rng.normal(0.0, sd), -cap, cap)))
CAMERA_Z = 0.080
SAME = 0.25            # a box (tower) sighted this near one already named so is that one: worldgen keeps boxes 0.61 m
                       # apart, and two closer could not be tipped or loaded anyway (MuJoCo seed 118: one box, a look
                       # 10.6 cm off, two entries, each blocking the other's load)
VACATED = 0.45         # m round where a box was loaded from: nothing new is named there, a box still to bring there is
                       # that one again (Knowledge.vacated, ghosts); boxes stand 0.61 m apart (worldgen)
LAID_GATE = 0.45       # a box sighted this near one laid by the tower is that one: a laid tier 3 seen 0.40 m off where it
                       # was laid (end on, taken for standing) was named anew outside the tower's 0.5 m, loaded again and
                       # counted twice, the last box never brought (MuJoCo worlds5 1). Boxes start 1.0 m or more from the
                       # tower (worldgen boxes_clear) and are laid 0.47-0.49 m from it


class Knowledge:
    """The objects one unit knows about, in the map frame."""

    def __init__(self):
        # v2 P9 (count-free): no box count (v1: Knowledge(n_boxes), its all_laid() ended the mission at n laid); the
        # robots do not know how many boxes there are (research/fastsim_v2: sim.Env._n_truth is the simulator's only)
        self.objects = []            # dict(id, xy, kind, tier, standing, looks, source)
        self.next_id = 1
        self.units = {}              # each unit's lidar tracks and scan count (units share the objects, not the tracks)
        self.searched_at = None      # v2 P9 (count-free): next_id when the set's search was last found over (Mission.
        #                              explore_step: nothing left to look at); None: not over (Mission.searched)

    def near(self, xy, gate=0.10, kind=None):
        """The object nearest xy within `gate`; within LAID_GATE a box laid by the tower (its place is the mission's
        reckoning until the camera sees it), within 0.20 m one a skill may have moved (pushed over: its middle moves
        8-19 cm); within its length + 15 cm one a failed load may have pushed over (Mission.load: it lies that far
        off); none aboard (it is no longer where it was found). kind: what a sighting names it (box, tower): the
        nearest named so within SAME first, but for boxes laid by the tower."""
        best, bd = None, math.inf
        fallen = lambda o: BOX_LEN.get(o.get('tier'), 0.32) + 0.15 if o.get('fallen') is not None and not o.get('looks') else 0.0
        for o in self.objects:
            d = math.dist(o['xy'], xy)
            wide = LAID_GATE if o.get('state') == 'laid' else 0.20 if o.get('moved') else 0.0
            if o.get('state') != 'aboard' and d < max(gate, wide, fallen(o)) and d < bd:
                best, bd = o, d
        same = [o for o in self.objects if kind and o['kind'] == kind and o.get('state') not in ('aboard', 'laid', 'at_tower')
                and math.dist(o['xy'], xy) < max(SAME, fallen(o))]      # (boxes laid by the tower lie end to end)
        return min(same, key=lambda o: math.dist(o['xy'], xy)) if same else best

    # v2 P9 (count-free): all_laid() (n boxes laid, none known still to bring) is gone; a mission ends when nothing is
    # left to do (Mission.decide: 'all laid' = the search over and no box known still to bring), as sim.Env._team_idle

    def add_scans(self, scans, member_poses, train=()):
        """Lidar candidates from every member's scan (member base_link poses in the map), tracked in the map frame;
        a confirmed track becomes an 'unknown' object for the camera to look at. train: the docked train, head
        first: its own modules are masked (mascot_perception.scan.train_rects)."""
        u = self.units.setdefault(tuple(train), dict(tracks=Tracks(gate=0.08, need=2), scan_no=0))
        u['scan_no'] += 1
        for m, r in scans.items():
            r = np.asarray(r, float)
            pts = [c['xy'] + np.array([LASER_X, 0.0]) for c in candidates(r, -math.pi, 2 * math.pi / len(r))]
            pts = [q for q in pts if not inside(q, train_rects(m, train))]
            if pts:
                u['tracks'].add(to_map(np.array(pts), member_poses[m]), u['scan_no'])
        u['tracks'].prune(u['scan_no'])
        for t in u['tracks'].confirmed():
            if self.near(t['xy']) is None and not self.vacated(t['xy']):
                self.objects.append(dict(id=self.next_id, xy=tuple(t['xy']), kind='unknown', tier=0, standing=True, looks=0,
                                         source='lidar'))
                self.next_id += 1

    def vacated(self, xy):
        """Where a box was loaded from (Mission.load): its lidar track outlives it a few scans (Tracks), and near() no
        longer answers for a box aboard; a new thing there would be that box's ghost (2D cur_r2: 8 % of the things the
        camera was sent to look at and named obstacles stood where a box had been loaded; MuJoCo worlds5 9: a loaded
        tier 1 named again 0.11 m off where it stood, three loads NOT_FOUND; worlds5 5: 0.23 and 0.29 m off, three
        each). Within VACATED: boxes stand 0.61 m apart (worldgen)."""
        return any(math.dist(o['loaded_from'], xy) < VACATED for o in self.objects if 'loaded_from' in o)

    def ghosts(self, box):
        """Boxes still to bring within VACATED of where `box` was loaded from: the same box, named elsewhere too (MuJoCo
        worlds5 5: LoadBox lost a tier 1 and placed it lying 0.5 m off; loaded where the camera named it again 0.35 m
        from there, the first stayed, 206 'load: no way' and the merge 1800 s late). Taken out of the knowledge."""
        out = [o for o in self.objects if o is not box and o['kind'] == 'box' and not o.get('state')
               and math.dist(o['xy'], box['loaded_from']) < VACATED]
        self.objects[:] = [o for o in self.objects if not any(o is g for g in out)]
        return out

    def boxes(self, kind='box'):
        return [o for o in self.objects if o['kind'] == kind]

    def tower(self):
        t = self.boxes('tower')
        return t[0] if t else None


class Camera2D:
    """HEAD's camera over the true world: what a look from a standing train identifies."""

    def __init__(self, W, world, rng, reach=1.0, half_fov=24.0, p_look=0.95, p_shade=0.15):
        """p_shade: the share of boxes and towers that show no colour from a sector of bearings 120 deg wide (a face
        in shade: MuJoCo's detector missed a tier-3 box and a tower so, each looked at twice; the objects node then
        calls it an obstacle)."""
        self.W, self.rng, self.reach, self.half = W, rng, reach, math.radians(half_fov)
        self.p = p_look
        self.truth = [('box', (b['x'], b['y']), b['tier'], b.get('upright', False), f'box{i}',
                       math.radians(b.get('heading_deg', 0.0)) % (math.pi / 2 if b.get('upright', False) else math.pi))
                      for i, b in enumerate(world['boxes'])]       # (a lying box's axis, a standing one's faces)
        self.truth.append(('tower', (world['tower']['x'], world['tower']['y']), 0, True, 'tower', float('nan')))
        for i, o in enumerate(world.get('obstacles', [])):
            parts = [(c[0], c[1]) for c, t in zip(W.C, W.Ct) if t == f'obs{i}']
            parts += [((s[0] + s[2]) / 2, (s[1] + s[3]) / 2) for s, t in zip(W.S, W.St) if t == f'obs{i}']
            self.truth += [('obstacle', p, 0, True, f'obs{i}', float('nan')) for p in parts]
        self.gone = set()            # tags of boxes loaded (no longer where they were)
        g = rng.spawn(1)[0]          # (its own stream: the world's other randomness as without it)
        self.shade = {t[4]: g.uniform(-math.pi, math.pi) for t in self.truth if t[0] in ('box', 'tower') and g.random() < p_shade}

    def dark(self, head, xy, tag):
        """No colour seen on it from where the camera is (its face in shade, from within 60 deg of its sector)."""
        s = self.shade.get(tag.split(':')[-1])
        if s is None:
            return False
        c = compose(head, (*CAMERA, 0.0))
        return abs((math.atan2(c[1] - xy[1], c[0] - xy[0]) - s + math.pi) % (2 * math.pi) - math.pi) < math.radians(60.0)

    def visible(self, head, xy, tag):
        c = compose(head, (*CAMERA, 0.0))
        d = math.dist(c[:2], xy)
        bearing = math.atan2(xy[1] - c[1], xy[0] - c[0]) - head[2]
        if d > self.reach or abs((bearing + math.pi) % (2 * math.pi) - math.pi) > self.half:
            return False
        hit = self.W.cast(c[:2], np.array([math.atan2(xy[1] - c[1], xy[0] - c[0])]),
                          skip=((tag,) if tag else ()) + tuple(self.W.robots))
        return not hit[0] < d - 0.06                                   # nothing nearer on the line of sight

    def seen(self, head, xy, tag, tier, yaw):
        """In view: the thing's centre, or for a lying box either end (a 0.32 m box turned across the view shows its
        end while its centre is outside: seen by its centre only, one was driven into)."""
        pts = [xy]
        if not math.isnan(yaw):
            h = BOX_LEN[tier] / 2 - 0.03
            pts += [(xy[0] + h * math.cos(yaw), xy[1] + h * math.sin(yaw)), (xy[0] - h * math.cos(yaw), xy[1] - h * math.sin(yaw))]
        return any(self.visible(head, q, tag) for q in pts)

    def look(self, head, kb, est=None, sight=None):
        """One look from the train standing at `head` (true pose; `est`: where it believes it is): every visible thing
        is identified with probability p, at the position the camera measures relative to the train, put into the map
        through the believed pose; an identified box or tower the lidar never gave is added (camera only). sight(xy):
        False where another unit stands in the line of sight (Mission.in_sight; the true world here has no units)."""
        from mascot_mission.localize import relative
        est = est or head
        for kind, xy_true, tier, standing, tag, yaw in self.truth:
            if tag in self.gone or not self.seen(head, xy_true, tag, tier, yaw) or self.rng.random() > self.p \
                    or (kind != 'obstacle' and self.dark(head, xy_true, tag)):
                continue
            xy = compose(est, (*relative(head, (*xy_true, 0.0))[:2], 0.0))[:2]
            if sight is not None and not sight(xy):
                continue
            o = kb.near(xy, gate=0.08, kind=None) if kind == 'obstacle' else kb.near(xy, gate=0.10, kind=kind)
            if o is not None and o.get('tipped'):                     # LoadBox placed it (mission_node.TrainROS.look:
                continue                                               # the objects node's votes are from when it stood)
            if o is None:
                if kind == 'obstacle' or kind == 'box' and kb.vacated(xy):
                    continue                                           # only lidar things become obstacles; a box
                                                                       # where one was loaded from is its old track
                o = dict(id=kb.next_id, xy=xy, kind='unknown', tier=0, standing=standing, looks=0, source='camera')
                kb.objects.append(o)
                kb.next_id += 1
            if o['kind'] in ('unknown', kind) or (kind != 'obstacle' and o['kind'] in ('obstacle', 'unnamed')):   # (a
                                                                       # look before saw no colour: in shade); the
                                                                       # camera's position: 11-27 mm within 1 m
                if kind != 'obstacle':                                 # the mean of its sightings
                    seen = np.asarray(xy) + self.rng.normal(0, 0.015, 2)
                    k = o['looks'] if o['kind'] == kind else 0
                    o['xy'] = tuple((np.asarray(o['xy']) * k + seen) / (k + 1)) if k else tuple(seen)
                o.update(kind=kind, tier=tier, standing=standing, tag=tag)
                if not math.isnan(yaw) and standing:                   # a standing box's faces: within FACE_RANGE
                    r = math.dist(compose(head, (*CAMERA, 0.0))[:2], xy_true)   # of the camera; LoadBox's own, lined
                    if r <= FACE_RANGE and not o.get('face_skill'):    # up, kept (mission_node)
                        seen = (yaw - head[2] + est[2] + face_error(self.rng, r)) % (math.pi / 2)
                        c, s_ = o.get('face_cs', (0.0, 0.0))           # the mean of quadrupled angles
                        o['face_cs'] = (c + math.cos(4 * seen), s_ + math.sin(4 * seen))
                        o['face'] = (math.atan2(o['face_cs'][1], o['face_cs'][0]) / 4) % (math.pi / 2)
                        o['face_err'] = FACE_ERR['seen']
                elif not math.isnan(yaw):                              # measured against the train, into the map; a
                    seen = (yaw - head[2] + est[2] + self.rng.normal(0, math.radians(2.0))) % math.pi   # mean of
                    c, s_ = o.get('axis_cs', (0.0, 0.0))               # doubled angles (an axis: either end)
                    o['axis_cs'] = (c + math.cos(2 * seen), s_ + math.sin(2 * seen))
                    o['yaw'] = (math.atan2(o['axis_cs'][1], o['axis_cs'][0]) / 2) % math.pi
                o['looks'] += 1
        # what the lidar gave and the camera looked at closely (0.25-1.0 m, in the image, nothing nearer in front) with
        # no box or tower there is an obstacle (mascot_perception.objects_node: "looked at, no box colour there")
        things = [t for t in self.truth if t[0] in ('box', 'tower') and t[4] not in self.gone and not self.dark(head, t[1], t[4])]
        for o in kb.objects:
            if o['kind'] != 'unknown' or o.get('source') != 'lidar':
                continue
            true_xy = compose(head, (*relative(est, (*o['xy'], 0.0))[:2], 0.0))[:2]   # where it really is
            c = compose(head, (*CAMERA, 0.0))
            if not 0.25 <= math.dist(c[:2], true_xy) <= 1.0 or not self.visible(head, true_xy, None) \
                    or (sight is not None and not sight(o['xy'])):
                continue
            if not any(math.dist(true_xy, t[1]) < 0.10 for t in things) and self.rng.random() < self.p:
                o['kind'] = 'obstacle'

    def covered(self, head, grid, blocked):
        """The fine-grid cells this look saw on the floor: within reach and the field of view, not behind anything."""
        c = compose(head, (*CAMERA, 0.0))
        n = int(self.reach / grid.res)
        out = []
        for a in np.linspace(-self.half, self.half, 49):
            d = np.arange(1, n + 1) * grid.res
            xy = np.stack([c[0] + d * math.cos(head[2] + a), c[1] + d * math.sin(head[2] + a)], 1)
            ij = grid.index(xy)
            ok = grid.inside(ij)
            ij = ij[ok]
            stop = np.flatnonzero(blocked[ij[:, 0], ij[:, 1]])
            out.append(ij[:stop[0] + 1] if len(stop) else ij)
        return np.vstack(out)
