"""Stage S2 of system B (research log 8.79, pre-registered): its rules on the dev layouts, with the frozen harness's
mission function (diag/regret_map.one) and the tuned rule's procedure (diag/k1k2: train layouts, 24 per size, seed 0,
every radio and mix; the setting with the smallest worst-cell gap to the best setting in its cell). One and two sets.
v2 P7 (11-23, V2_LOG_KO.md 14): the v2 worlds (DEV, TRAIN; never v2_test_*), their own tiers only (MIXES), the
identical-robot model. Still v1 here, to be redone in P8: the world counts per file (48 dev, 24 train), k2tune (k1k2.k2_rule
reads MASCOT's composition names: not ported yet), the dev-map design. The P7 dev sample is
../v2_20261123/checks/p7_sbot_sample.py.
Run from research/fastsim_v2 (relative layout paths):
  python -B ../sbot_v2/sbot_dev.py k2tune [procs]   -> results/k2_tune_train.json, results/k2_selected.json
  python -B ../sbot_v2/sbot_dev.py map [procs]      -> results/rules_dev.json
  python -B ../sbot_v2/sbot_dev.py report
  python -B ../sbot_v2/sbot_dev.py compare OLD.json   (mission by mission against an earlier map)
  python -B ../sbot_v2/sbot_dev.py monitor            (the S3 dev monitor's rule numbers from this map)
  python -B ../sbot_v2/sbot_dev.py cache RULES.json   (every rule mission of an S3 rules cache against this map)
Each mission's record also carries what the environment counted (couplings, openings, pull-outs of a unit cut off where
it formed, failure ends): head_train.play is observed, the mission functions are the frozen ones."""
import ast
import json
import sys
from multiprocessing import Pool

import numpy as np

import sbot_run  # noqa: F401  (B's environment, rule model and rules in place of MASCOT's)
from sbot_env import HERE

sys.path.insert(0, str(sbot_run.sbot_env.FAST / 'diag'))
import k1k2  # noqa: E402
import regret_map  # noqa: E402

import head_train  # noqa: E402

LAST = {}
_play = head_train.play


def _observed(env, pol, *a, **k):
    """head_train.play as it is; afterwards what the environment counted in this mission."""
    t = _play(env, pol, *a, **k);st = env.stats
    LAST.clear();LAST.update(couples=st['couples'], decouples=st['decouples'], settles=st.get('settles', 0), trapped=st.get('trapped', 0),
                             fails=dict(st['failures']))
    return t


head_train.play = _observed


def tune_one(a):
    return dict(k1k2.one(a), **LAST)


def map_one(a):
    return dict(regret_map.one(a), **LAST)


INF = float('inf')
DEV = [('layouts/v2_dev_1set.json', (INF,)), ('layouts/v2_dev_2set.json', (1., 2., 3., INF))]      # (v2 P7: v2 worlds)
TRAIN = [('layouts/v2_train_1set.json', (INF,)), ('layouts/v2_train_2set.json', (1., 2., 3., INF))]
MIXES = ('nominal',)            # (v2 P7: each world's own tiers; v1 drew 'no3', 'nominal', 'heavy' per mission)
RULES = ('P0', 'S1', 'A3', 'D3', 'SDF', 'MIX', 'K2')     # the comparators; HOLD is the rule model's own default
OUT = HERE / 'results';TUNE, SEL, MAP = OUT / 'k2_tune_train.json', OUT / 'k2_selected.json', OUT / 'rules_dev.json'


def run(jobs, fn, procs, out):
    assert not out.exists(), f'{out} exists'
    R = []
    print(len(jobs), 'missions ->', out, flush=True)
    with Pool(procs, maxtasksperchild=40) as p:
        for i, x in enumerate(p.imap_unordered(fn, jobs, chunksize=4), 1):
            R.append(x)
            if i % 500 == 0:
                print(f'{i}/{len(jobs)}', flush=True)
    out.parent.mkdir(exist_ok=True);json.dump(R, open(out, 'w'))
    return R


def sets_of(f):
    return 1 if '1set' in f else 2


def k2tune(procs):
    J = [(f, li, 0, r, mix, 'k2', g) for f, radios in TRAIN for li in range(24) for r in radios for mix in MIXES
         for g in k1k2.k2_grid(sets_of(f))]
    R = run(J, tune_one, procs, TUNE);sel = {}
    for N in (1, 2):
        by = {}
        for x in R:
            if x['sets'] == N:
                by.setdefault((x['mix'], x['r']), {}).setdefault(x['arm'], []).append(x['t'])
        cells = sorted(by);arms = sorted(by[cells[0]])
        mean = {(c, a): np.mean(by[c][a]) for c in cells for a in arms}
        gap = {a: max(mean[(c, a)] - min(mean[(c, b)] for b in arms) for c in cells) for a in arms}
        best = min(arms, key=lambda a: (gap[a], np.mean([mean[(c, a)] for c in cells])))
        sel[N] = list(ast.literal_eval(best.split(':', 1)[1]))
        print(f'{N} set(s): selected {best} worst-cell gap {gap[best]:.0f} s; next: ' +
              ', '.join(f'{a} {gap[a]:.0f}' for a in sorted(arms, key=gap.get)[1:4]), flush=True)
    json.dump({str(k): v for k, v in sel.items()}, open(SEL, 'w'))


def dev_map(procs):
    arms = {r: (r, '', '') for r in RULES if r != 'K2'};arms['HOLD'] = ('HOLD', '', '');arms['K2'] = (f'K2:{SEL}', '', '')
    J = [(f, li, s, r, mix, arm, spec, 'world') for f, radios in DEV for li in range(48) for s in (0, 1) for r in radios
         for mix in MIXES for arm, spec in arms.items() if not (arm == 'MIX' and sets_of(f) == 1)]   # (MIX with one set is P0)
    run(J, map_one, procs, MAP)


def report(R=None):
    R = R or json.load(open(MAP))
    for N in (1, 2):
        X = [x for x in R if x['sets'] == N];arms = sorted({x['arm'] for x in X}, key=lambda a: (a == 'HOLD', a))
        rules = [a for a in arms if a in RULES];cells = sorted({(x['mix'], x['r']) for x in X});by = {}
        for x in X:
            by.setdefault((x['mix'], x['r'], x['arm']), []).append(x['t'])
        print(f'== {N} set(s): {len(X)} missions, {len(cells)} cells (mix, radio)')
        for a in arms:
            xs = [x for x in X if x['arm'] == a];ok = [x for x in xs if x['ok']]
            why = {};[why.__setitem__(x['why'], why.get(x['why'], 0) + 1) for x in xs if not x['ok']]
            print(f'   {a:5s} finished {len(ok)}/{len(xs)} ({100 * len(ok) / len(xs):.1f} %)  mean {np.mean([x["t"] for x in xs]):6.0f} s'
                  f'  successes over 7200 s {sum(x["t"] > 7200 for x in ok)}  failures {why}')
        reg = {a: [] for a in arms};best = []
        for c in cells:
            m = {a: np.mean(by[(*c, a)]) for a in arms};b = min(rules, key=m.get);best.append(b)
            for a in arms:
                reg[a].append(m[a] - m[b])
            print(f'      {c[0]:7s} radio {c[1]:>4}: best {b:4s} ' + ' '.join(f'{a} {m[a] - m[b]:+.0f}' for a in arms))
        print('   regret to the best rule per cell (s): ' + ', '.join(f'{a} worst {max(reg[a]):+.0f} mean {np.mean(reg[a]):+.0f}' for a in arms))
        print('   best rule per cell: ' + ', '.join(f'{r} {best.count(r)}' for r in rules if best.count(r)))
        print(f'   smallest worst-cell regret among the comparators: {min(rules, key=lambda a: (max(reg[a]), np.mean(reg[a])))}')
        lim = [i for i, c in enumerate(cells) if np.isfinite(c[1])]      # (H3's comparator, paper VI-D: limited radio only)
        if lim:
            w = {a: max(reg[a][i] for i in lim) for a in rules}
            print(f'   over the {len(lim)} cells with a limited radio (H3, paper VI-D): ' + ', '.join(f'{a} {w[a]:+.0f}' for a in sorted(rules, key=w.get))
                  + f'; smallest {min(rules, key=lambda a: (w[a], np.mean([reg[a][i] for i in lim])))}')
        if 'settles' in X[0]:
            print('   environment counts per arm: ' + ', '.join(
                f"{a} pull-outs {sum(x['settles'] for x in X if x['arm'] == a)} cut off {sum(x['trapped'] for x in X if x['arm'] == a)} "
                f"reconfigurations max {max(x['couples'] + x['decouples'] for x in X if x['arm'] == a)}" for a in arms))


def compare(old):
    """Mission by mission against an earlier map: every changed time must come with a pull-out (the only change since)."""
    R = json.load(open(MAP));key = lambda x: (x['sets'], x['li'], x['s'], x['r'], x['mix'], x['arm'])
    O = {key(x): x for x in json.load(open(old))};n = same = 0;bad = []
    for x in R:
        o = O.get(key(x))
        if o is None:
            continue
        n += 1;same += o['t'] == x['t']
        if o['t'] != x['t'] and not x.get('settles'):
            bad.append((key(x), o['t'], x['t']))
    changed = [(key(x), O[key(x)]['t'], x['t']) for x in R if key(x) in O and O[key(x)]['t'] != x['t']]
    print(f'{n} missions in both: {same} identical, {n - same} changed, {len(bad)} changed without a pull-out')
    for c in changed:
        print('   ', c)
    assert not bad, bad[:10]


def monitor(R=None):
    """The rules' numbers that S3's dev monitor will log (head_train: dev worlds 0-23, seeds 0 and 1, one set at radio inf,
    two sets at 1/2/3 m, nominal and no3; each rule's mean against P0's in %, 2 decimals), from this map's same missions
    (research log 8.82: they must be equal; MIX with one set is P0)."""
    R = R or json.load(open(MAP));out = {}
    for N, radios in ((1, (INF,)), (2, (1., 2., 3.))):
        for mix in ('nominal', 'no3'):
            X = [x for x in R if x['sets'] == N and x['li'] < 24 and x['r'] in radios and x['mix'] == mix]
            m = {a: np.mean([x['t'] for x in X if x['arm'] == a]) for a in ('P0', 'S1', 'MIX', 'D3', 'SDF') if any(x['arm'] == a for x in X)}
            out[f'{N}:{mix}'] = dict(n=sum(x['arm'] == 'P0' for x in X), **{a: round(100 * (m[a] / m['P0'] - 1), 2) for a in m})
    print(json.dumps(out))
    return out


def cache(path):
    """Every rule mission of an S3 rules cache (head_train --rules) against this map's same mission: the times must be
    equal (research log 8.82; MIX with one set is not in the map)."""
    d = json.load(open(path));M = {(x['sets'], x['li'], x['s'], x['r'], x['mix'], x['arm']): x['t'] for x in json.load(open(MAP))}
    n = bad = 0
    for (fi, li, s, r, ti, w), v in d['runs']:
        k = (sets_of(d['meta']['dev'][fi]), li, s, float(r), ti, w)
        if k in M:
            n += 1;bad += M[k] != v['t']
    print(f'{len(d["runs"])} rule missions in the cache, {n} of them in the map: {n - bad} equal, {bad} different')
    assert n and not bad


if __name__ == '__main__':
    cmd = sys.argv[1];procs = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2].isdigit() else 10
    print('sbot_dev code', json.dumps(sbot_run.hashes()), flush=True)
    if cmd in ('compare', 'cache'):
        (compare if cmd == 'compare' else cache)(sys.argv[2]);sys.exit()
    {'k2tune': lambda: k2tune(procs), 'map': lambda: (dev_map(procs), report()), 'report': report, 'monitor': monitor}[cmd]()
