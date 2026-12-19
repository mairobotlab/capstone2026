"""The localizer on MuJoCo's lidar (the CAD meshes, each unit's zero error and scan-field flatness, which the localizer
does not know), same plans and odometry errors as test_localize. Slower: one model per world (about 3 s)."""
import math

import numpy as np
import pytest

from mascot_mission.localize import Localizer, relative
from mascot_mission.mjscan import MjScanner
from mascot_mission.sim2d import train_poses
from test_localize import MEMBERS, PLAN, drive, worldgen


def run(seed, slide):
    """Per plan: (kind, error before the match m, error against the map m, heading against the map deg, accepted,
    score). The map frame is fixed by the first scans, turned by the head lidar's zero error about the start; nothing
    in the mission sees that turn, so the error is taken after it (the one rotation about the start that fits best)."""
    w = worldgen().generate(seed)
    rng = np.random.default_rng(seed)
    half = min(w['arena']['size']) / 2
    h = w['robots']['head']
    true = (h['x'], h['y'], math.radians(h['heading_deg']))
    start = true
    mj = MjScanner(w)

    def scans(head):
        mj.place(train_poses(head, MEMBERS))
        return {m: mj.scan(m, rng) for m in MEMBERS}

    loc = Localizer(MEMBERS, true)
    loc.correct(scans(true))
    out = []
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
        before = math.dist(loc.pose[:2], true[:2])
        res = loc.correct(scans(true), kind)
        out.append((kind, before, true, tuple(loc.pose), res['accepted'], res['score']))
    T = np.array([o[2][:2] for o in out]) - start[:2]
    E = np.array([o[3][:2] for o in out]) - start[:2]
    phi = math.atan2((T[:, 0] * E[:, 1] - T[:, 1] * E[:, 0]).sum(), (T * E).sum())
    R = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])
    return [(kind, before, float(np.linalg.norm(e - R @ t)), math.degrees(relative((0, 0, tr[2] + phi), (0, 0, est[2]))[2]), ok, score)
            for (kind, before, tr, est, ok, score), t, e in zip(out, T, E)]


@pytest.mark.parametrize('seed,slide', [(s, 0.08) for s in range(8)] + [(s, 0.25) for s in range(8, 12)])
def test_train_finds_itself_on_mujoco_scans(seed, slide):
    for kind, before, err, heading, ok, score in run(seed, slide):
        assert ok and err < 0.03 and abs(heading) < 2.5, dict(kind=kind, before=before, err=err, heading=heading, score=score)
