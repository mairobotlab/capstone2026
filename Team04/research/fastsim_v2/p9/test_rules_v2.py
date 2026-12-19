"""v2 P9 (B2): the robots' rule choosers (mission_node.rule_choose on m2.Snap) answer as the fast simulator's (planned.py:
fixed('HCA') = P0, split_once = S1, hold = H1none, first_split = H1split, apart(theta) = H1apart, first_kept(1) =
FIXsplit; explore_train.RULES) in every situation of a grid: the team now; all three offered or staying left out; the
boxes the set knows on the floor (none, tier 1, 2, 3, 1 and 3, 3 and 3), one of them another set's (claimed); the start or
later; the seen share (under, at and over theta); the first set or another. The fast simulator's side reads a stand-in
env with MASCOT's own system description (compositions, capacities) and those records. Also H1apart's own decision
point (apart.event) and FIXsplit's fixed flag. Run from research/fastsim_v2, mascot conda env, ROS sourced:
    python -B p9/test_rules_v2.py      (or pytest p9/test_rules_v2.py)"""
import itertools
import json
import sys
from pathlib import Path
from types import SimpleNamespace

FAST = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FAST))
import planned  # noqa: E402
import sim  # noqa: E402
from mascot_mission import m2  # noqa: E402
from mascot_mission.mission_node import rule_choose, v2_selected  # noqa: E402
from mascot_mission.perceive2d import Knowledge  # noqa: E402

SYS = sim.System(json.loads((FAST / 'systems/mascot.json').read_text()))
EVERY = ('HCA', 'HA+C', 'H+C+A')
KNOWN = ((), (1,), (2,), (3,), (1, 3), (3, 3))


def fast_rule(name, theta):
    return dict(P0=planned.fixed('HCA'), S1=planned.split_once, H1none=planned.hold, H1split=planned.first_split,
                H1apart=planned.apart(theta), FIXsplit=planned.first_kept(1))[name]


def situation(known, claimed, first, t, seen):
    """(fast env, uid; robot kb): the same boxes on the floor, the first of them another set's claim if claimed."""
    uid = 'M1:H' if first else 'M2:H';objs, claims, kb = {}, {}, Knowledge()
    for i, tier in enumerate(known):
        objs[i] = dict(xy=(float(i), 0.), t=0., cls=tier, err=.03, state='floor')
        kb.objects.append(dict(id=i + 1, xy=(float(i), 0.), kind='box', tier=tier, standing=True, looks=1))
        if claimed and i == 0:
            claims[i] = ('M3:H', t - 10.)
            kb.objects[-1]['claimed'] = '/m3'
    env = SimpleNamespace(t=t, sys=SYS, units={uid: SimpleNamespace(uid=uid, know=SimpleNamespace(objs=objs, claims=claims))},
                          seen_share=lambda u: seen)
    return env, uid, kb


def test_the_robot_rules_answer_as_the_fast_simulator_s():
    n, bad = 0, []
    for name, (sets, radio) in itertools.product(('P0', 'S1', 'H1none', 'H1split', 'H1apart', 'FIXsplit'), ((1, float('inf')), (2, 2.))):
        theta = float(v2_selected('apart', sets, radio)[0])
        for now, forced, known, claimed, start, seen, first in itertools.product(EVERY, (False, True), KNOWN, (False, True), (True, False),
                                                                                (theta - .1, theta, theta + .1), (True, False)):
            if claimed and not known:
                continue
            opts = tuple(f for f in EVERY if not (forced and f == now))
            env, uid, kb = situation(known, claimed, first, 0. if start else 500., seen)
            want = fast_rule(name, theta)(env, uid, now, list(opts))
            robot = rule_choose(name, first, sets, radio)
            if not start:                                 # (the start was asked before: its first ask)
                robot(m2.Snap(team='HCA', units={}, options=EVERY))
            got = robot(m2.Snap(team=now, units={}, options=opts, redock=m2.redock(kb), seen=seen))
            n += 1
            if got != want:
                bad.append((name, sets, radio, now, opts, known, claimed, start, round(seen, 2), first, want, got))
            if name == 'H1apart':
                ev = fast_rule(name, theta).event(env, uid)
                team = SimpleNamespace(first=SimpleNamespace(seen_share=lambda: seen))
                if robot.event(team) != ev:
                    bad.append(('H1apart event', sets, radio, round(seen, 2), first, ev))
            if name == 'FIXsplit' and not (robot.fixed and getattr(fast_rule(name, theta), 'fixed', False)):
                bad.append(('FIXsplit fixed',))
    print(f'{n} situations, {len(bad)} differ' + (f': {bad[:5]}' if bad else ''))
    assert not bad
    assert rule_choose('named', True, 1, float('inf')).rule == json.loads((FAST / 'results/v2/named.json').read_text())['1,inf']


if __name__ == '__main__':
    test_the_robot_rules_answer_as_the_fast_simulator_s()
    print('ok')
