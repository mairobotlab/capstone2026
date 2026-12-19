"""v2 P9 (count-free): the robots are never told how many boxes there are (research/fastsim_v2: only the simulator knows
the count; the units estimate what they have not found). Fails if the count leaks back into the robot stack."""
import copy
import inspect

import numpy as np

from test_localize import worldgen

COUNT = {'n', 'n_boxes', 'boxes', 'count'}


def test_the_constructors_take_no_box_count():
    from mascot_mission.m2 import Team
    from mascot_mission.mission import Mission
    from mascot_mission.mission_node import MissionNode
    from mascot_mission.perceive2d import Knowledge
    for f in (Knowledge.__init__, Mission.__init__, Team.__init__):
        assert not set(inspect.signature(f).parameters) & COUNT, f.__qualname__
    assert not hasattr(Knowledge(), 'n')
    src = inspect.getsource(MissionNode.__init__)
    assert 'sets=1' in src and 'boxes=' not in src           # the node's parameters: the sets, no box count


class OnlyTheTrain:
    """The train as the mission may use it (mission.py's module docstring): reading anything else of the simulator
    (its world, the box list) fails."""
    API = {'move', 'odom', 'scans', 'look', 'load_box', 'skill_box', 'skill_attempts', 'unload', 'now', 'spend', 'idle',
           'blind'}

    def __init__(self, train):
        object.__setattr__(self, '_t', train)

    def __getattr__(self, k):
        if k not in self.API:
            raise AssertionError(f'the mission read train.{k}')
        return getattr(self._t, k)


def _mission(w, seed, shade=None, limit=300.0):
    """A docked train's mission in the 2D world as mission2d.run_2d makes it (the mission node's settings), with no
    harness stop (Mission.done) -- the robots' side only."""
    from mascot_mission.mission import Mission
    from mascot_mission.mission2d import MEMBERS, Train2D
    log = []
    train = Train2D(w, np.random.default_rng(seed), log=log)
    if shade is not None:
        train.cam.shade = dict(shade)                         # (the same faces in shade: their draws are per thing)
    m = Mission(OnlyTheTrain(train), MEMBERS, start=train.head0, radius=0.5, adaptive_gap=True, limit=limit, log=log,
                spread=2.0, floor_rule=True)
    return m, m.run(), train


def test_a_2d_mission_decides_alike_whatever_the_count():
    """Two worlds that differ only in a box no robot can sense (beyond the arena's wall): the same mission, note by
    note -- nothing the robots do depends on how many boxes there are."""
    w = worldgen().generate(3)
    w2 = copy.deepcopy(w)
    far = dict(w['boxes'][0], x=w['arena']['size'][0] / 2 + 1.0, y=0.0)   # outside the walls: never seen
    w2['boxes'].append(far)
    m, why, t = _mission(w, 3)
    m2_, why2, _ = _mission(w2, 3, shade=t.cam.shade)
    assert why == why2 and m.log == m2_.log and len(m.log) > 8
    assert any(e['what'] == 'load' for e in m.log)                     # (it got as far as loading a box)
    assert m.prior_n == 7.5 and isinstance(m.unfound(), int)           # an estimate, from the one-set prior
