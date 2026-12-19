"""v3 MJ: the robots' rule choosers with the v3 selections (mission_node.rule_choose, MASCOT_SELECTED=v3: results/v3)
answer as the fast simulator's arms of the v3 MuJoCo analysis at radio unlimited -- p9/test_rules_v2.py's grid of
situations (team now, staying offered or not, the boxes known, another set's claim, start or later, seen share under / at /
over theta, first set or not), for every rule at (1, inf), (2, inf), (3, inf); the fast side's theta and named rule read
from results/v3 as fast_pred_v3.py (test_v2.run's way) reads them, the robot's through v2_selected. Also: without
MASCOT_SELECTED the v2 files and v2's one-set key, as before. Run from research/fastsim_v2, mascot conda env, ROS sourced:
    python -B ../v2_20261123/v3/mj/mascot/test_rules_v3.py"""
import itertools
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

FAST = Path(__file__).resolve().parents[4] / 'fastsim_v2'
sys.path[:0] = [str(FAST), str(FAST / 'p9')]
import test_rules_v2 as R2  # noqa: E402
from mascot_mission import m2  # noqa: E402
from mascot_mission.mission_node import rule_choose, v2_selected  # noqa: E402

INF = float('inf')


def main():
    named2, apart2 = (json.loads((FAST / f'results/v2/{n}.json').read_text()) for n in ('named', 'apart_selected'))
    named3, apart3 = (json.loads((FAST / f'results/v3/{n}.json').read_text()) for n in ('named', 'apart_selected'))
    os.environ.pop('MASCOT_SELECTED', None)          # v2 as before: results/v2, one set always '1,inf'
    assert v2_selected('apart', 1, 2.) == apart2['1,inf'] and v2_selected('named', 2, 2.) == named2['2,2']
    os.environ['MASCOT_SELECTED'] = 'v3'
    assert v2_selected('named', 1, 2.) == named3['1,2'] != named3['1,inf']      # (v3: one set at its own radio)
    n, bad = 0, []
    for name, sets in itertools.product(('P0', 'S1', 'H1none', 'H1split', 'H1apart', 'FIXsplit', 'named'), (1, 2, 3)):
        real = named3[f'{sets},inf'] if name == 'named' else name
        theta = float(apart3[f'{sets},inf'][0])      # (the fast side: results/v3 as fast_pred_v3 / test_v2.run read it)
        assert float(v2_selected('apart', sets, INF)[0]) == theta
        robot0 = rule_choose(name, True, sets, INF)
        assert robot0.rule == real, (name, sets, robot0.rule, real)
        for now, forced, known, claimed, start, seen, first in itertools.product(R2.EVERY, (False, True), R2.KNOWN, (False, True), (True, False),
                                                                                (theta - .1, theta, theta + .1), (True, False)):
            if claimed and not known:
                continue
            opts = tuple(f for f in R2.EVERY if not (forced and f == now))
            env, uid, kb = R2.situation(known, claimed, first, 0. if start else 500., seen)
            fast = R2.fast_rule(real, theta)
            want = fast(env, uid, now, list(opts))
            robot = rule_choose(name, first, sets, INF)
            if not start:
                robot(m2.Snap(team='HCA', units={}, options=R2.EVERY))
            got = robot(m2.Snap(team=now, units={}, options=opts, redock=m2.redock(kb), seen=seen))
            n += 1
            if got != want:
                bad.append((name, sets, now, opts, known, claimed, start, round(seen, 2), first, want, got))
            if real == 'H1apart':
                team = SimpleNamespace(first=SimpleNamespace(seen_share=lambda: seen))
                if robot.event(team) != fast.event(env, uid):
                    bad.append(('H1apart event', name, sets, round(seen, 2), first))
            if real == 'FIXsplit' and not (robot.fixed and getattr(fast, 'fixed', False)):
                bad.append(('FIXsplit fixed', name, sets))
    print(f'v3 rules at radio unlimited: {n} situations, {len(bad)} differ' + (f': {bad[:5]}' if bad else ''))
    print('named (v3, unlimited):', {s: named3[f'{s},inf'] for s in (1, 2, 3)}, 'theta:', {s: apart3[f'{s},inf'][0] for s in (1, 2, 3)})
    assert not bad
    print('test_rules_v3: PASS')


if __name__ == '__main__':
    main()
