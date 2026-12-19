import math
import sys

import numpy as np
import pytest

from mascot_mission.localize import Localizer, compose, relative
from mascot_mission.sim2d import World2D, train_poses

MEMBERS = ['head', 'chest', 'abdomen']
PLAN = [('run', 0.40), ('turn', 90), ('run', 0.50), ('turn', -60), ('run', 0.40), ('turn', 150), ('run', 0.60),
        ('turn', -90), ('run', 0.30), ('turn', 45), ('run', 0.50)]


def worldgen():
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    return worldgen


def test_ray_hits_wall_and_skips_own_housing():
    W = World2D.from_world({'arena': {'size': [4.0, 4.0]}, 'tower': {'x': 9.0, 'y': 9.0}, 'boxes': [], 'obstacles': []},
                           robot_poses={'head': (0.0, 0.0, 0.0), 'chest': (-0.15, 0.0, 0.0)})
    r = W.scan('head', (0.0, 0.0, 0.0))                       # exact: no noise
    a = -math.pi + 2 * math.pi / 500 * np.arange(500)
    ahead = np.argmin(np.abs(a))
    assert r[ahead] == pytest.approx(2.0 - (0.075 - 0.086426), abs=1e-6)     # scan centre sits 11 mm behind base_link
    assert r[np.argmin(np.abs(a - math.pi / 2))] == pytest.approx(2.0, abs=1e-3)
    behind = r[np.abs(np.abs(a) - math.pi) < math.radians(8)]
    assert np.all(behind < 0.2)                                 # CHEST's housing, 150 mm back, blocks the view behind


def test_floor_rings_seen_from_places_apart_are_not_things():
    """A scan field tilted down meets the floor in a ring around the lidar; rings seen from places VIEW apart cross,
    and their crossings must not read as things (seed 118 in 2D: they closed a box's way). A post 2 m off still is."""
    from mascot_mission.grid import Grid
    W = World2D.from_world({'arena': {'size': [11.0, 11.0]}, 'tower': {'x': 9.0, 'y': 9.0}, 'boxes': [],
                            'obstacles': [{'kind': 'post', 'x': 2.0, 'y': 1.0, 'size': (0.025, 0.72)}]},
                           robot_poses={'head': (0.0, 0.0, 0.0)})
    g = Grid(half=5.0)
    a = -math.pi + 2 * math.pi / 500 * np.arange(500)
    for x in (0.0, 0.3, 0.6, 0.9, 1.2):
        r = W.scan('head', (x, 0.0, 0.0), cone_deg=-1.5)           # the ring 4.0 m out: the worldgen's worst
        ok = np.isfinite(r)
        o = np.array([x - 0.011426, 0.0])
        g.update(np.tile(o, (ok.sum(), 1)), o + r[ok, None] * np.stack([np.cos(a[ok]), np.sin(a[ok])], 1))
    ij = np.argwhere(g.things())
    xy = g.origin + (ij + 0.5) * g.res
    assert len(xy) and np.all(np.hypot(xy[:, 0] - 2.0, xy[:, 1] - 1.0) < 0.06)


def drive(true, kind, amount, half):
    if kind == 'turn':
        return compose(true, (0.0, 0.0, math.radians(amount)))
    nxt = compose(true, (amount, 0.0, 0.0))
    return nxt if max(abs(nxt[0]), abs(nxt[1])) < half - 0.45 else None      # would run into the wall: skip


@pytest.mark.parametrize('seed,slide', [(s, 0.08) for s in range(8)] + [(s, 0.25) for s in range(8, 12)])
def test_train_finds_itself_after_every_plan(seed, slide):
    """Odometry errors per plan: runs +-3 % and +-1 deg; turns +-slide m sideways and +-4 deg. After each plan the
    standing train's match must put it within 3 cm and 1 deg of the truth."""
    w = worldgen().generate(seed)
    rng = np.random.default_rng(seed)
    half = min(w['arena']['size']) / 2
    h = w['robots']['head']
    true = (h['x'], h['y'], math.radians(h['heading_deg']))
    W = World2D.from_world(w, robot_poses={})
    cone = {m: w['robots'][m].get('lidar_cone_deg', 0.0) for m in MEMBERS}

    def scans(head):
        W.robots = train_poses(head, MEMBERS)
        return {m: W.scan(m, W.robots[m], rng, cone_deg=cone[m]) for m in MEMBERS}

    loc = Localizer(MEMBERS, true)                              # map frame = world frame, to compare directly
    loc.correct(scans(true))
    for kind, amount in PLAN:
        nxt = drive(true, kind, amount, half)
        if nxt is None:
            continue
        d = relative(true, nxt)
        if kind == 'run':
            e = (amount * rng.uniform(-0.03, 0.03), rng.uniform(-0.01, 0.01), math.radians(rng.uniform(-1, 1)))
        else:
            e = (rng.uniform(-slide, slide), rng.uniform(-slide, slide), math.radians(rng.uniform(-4, 4)))
        loc.moved((d[0] + e[0], d[1] + e[1], d[2] + e[2]))
        true = nxt
        res = loc.correct(scans(true), kind)
        err, th = math.dist(loc.pose[:2], true[:2]), abs(math.degrees(relative(true, loc.pose)[2]))
        assert res['accepted'] and err < 0.03 and th < 1.0, dict(kind=kind, amount=amount, err=err, th=th, **res)
