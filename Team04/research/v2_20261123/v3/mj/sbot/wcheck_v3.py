"""v3 s-bot MuJoCo task 4 (11-29): are the MuJoCo analysis worlds valid s-bot worlds? Static checks only (no mission,
no decision), the same on the s-bot dev worlds for the base rate. Per world, in the s-bot fast simulator at its start
(sbot_env.make_env, env seed of repeat 0, radio unlimited; the true map: walls, furniture and every object on the floor):
  format   the layout keys of the dev files; sets as the file says; the docked start (one HCA chain per set)
  grip     every object has a straight run-in (sbot_env.Env.approaches on the true world, the skill's own test) for the
           unit size its class needs (class k: k robots)
  reach    from the start, the planner (that unit's radius) reaches a run-in start of every object, and the goal's
           release distance (release standoff + 0.15 m, sim.Env.candidates' DELIVER) for unit sizes 1-3 (s-bot has no
           tower room: release.ring false)
Run from research/fastsim_v2 (venv-learn, FASTSIM_SENSE=sbot ...): python -B ../v2_20261123/v3/mj/sbot/wcheck_v3.py FILE... | selftest"""
import json
import math
import sys

sys.path.insert(0, '.');sys.path.insert(0, '../sbot_v2')
import head_train  # noqa: E402
import sbot_env  # noqa: E402
from sim import load_layouts  # noqa: E402

KEYS = set(json.load(open('layouts/v2_dev_1set.json'))['layouts'][0])


def check(lay):
    bad = []
    if set(lay) != KEYS:
        bad.append(f'keys {sorted(set(lay) ^ KEYS)}')
    if any(len(t) != 3 or [m.split(':')[1] for m in t] != ['H', 'C', 'A'] for t in lay['units']):
        bad.append('start not docked HCA')
    env = sbot_env.make_env(lay, head_train.env_seed(lay, 0), math.inf);s = env.sys;sd = s.s['acquire']['standoff_m']
    u = next(iter(env.units.values()));start = (u.x, u.y);g = env.grid
    for o, ob in enumerate(env.objects):
        n = int(s.requires(ob['cls'])['passage_m']);ut = 'R' * n;rad = s.unit(ut)['radius_m'];bx, by = ob['xy']
        ths = env.approaches(o, ut)
        if not ths:
            bad.append(f'object {o} (class {ob["cls"]}): no run-in');continue
        if not any(math.isfinite(g.reach(rad, start, (bx - sd * math.cos(t), by - sd * math.sin(t)), .3)) for t in ths):
            bad.append(f'object {o} (class {ob["cls"]}): no run-in start reachable by {ut}')
    for n in (1, 2, 3):
        if not math.isfinite(g.reach(s.unit('R' * n)['radius_m'], start, env.goal_xy, s.s['release']['standoff_m'] + .15)):
            bad.append(f'goal not reachable by {"R" * n}')
    cls = [int(ob['cls']) for ob in env.objects]
    return bad, dict(objects=len(cls), by_class={k: cls.count(k) for k in (1, 2, 3)}, arena=lay['arena'], sets=len(lay['units']))


def selftest():
    """The check can fail: dev world 0 with object 0 walled in (a closed 0.6 m square of wall segments round it: no
    run-in, nothing reaches it). (A corner is no control: the run-in comes from inside the arena.)"""
    lay = load_layouts('layouts/v2_dev_1set.json')[0]
    assert check(lay)[0] == []
    x, y, h = lay['boxes'][0]['x'], lay['boxes'][0]['y'], .3
    sq = [[x - h, y - h, x + h, y - h], [x + h, y - h, x + h, y + h], [x + h, y + h, x - h, y + h], [x - h, y + h, x - h, y - h]]
    lay['segments'] = lay['segments'] + sq;lay['seg_tags'] = lay['seg_tags'] + ['obs_test'] * 4
    bad = check(lay)[0];assert any(b.startswith('object 0') for b in bad), bad
    print('wcheck selftest: pass', bad)


if __name__ == '__main__':
    if sys.argv[1:] == ['selftest']:
        selftest();sys.exit()
    for f in sys.argv[1:]:
        L = load_layouts(f);nb = 0
        for li, lay in enumerate(L):
            bad, info = check(lay);nb += bool(bad)
            if bad or len(L) <= 8:
                print(f'{f} w{li} seed {lay["seed"]}: {info} {"OK" if not bad else bad}')
        print(f'== {f}: {len(L)} worlds, {nb} with a defect')
