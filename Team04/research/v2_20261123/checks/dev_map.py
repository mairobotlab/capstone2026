"""v2 P8 (11-23, V2_LOG_KO.md 15): the dev map (V2_DESIGN_KO.md 7.4 G2) for MASCOT and s-bot -- every arm on every dev
world (never v2_test_*), env seeds 0 and 1, every condition, the system's time limit (diag/k2v2.system: MASCOT 4200 s,
s-bot sbot_env.HORIZON); the inputs of the pre-registration (H1 arms, H2/H3's per-condition selected rule and excesses).
Run from research/fastsim_v2 with FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  python -B ../v2_20261123/checks/dev_map.py run --system mascot|sbot [--procs 4] [--worlds 0:96] [--sets 1,2,3]
         [--arms P0,K2,...] [--out FILE] [--sel-k2 FILE] [--sel-apart FILE]
  python -B ../v2_20261123/checks/dev_map.py report --system mascot|sbot [--out FILE]
  python -B ../v2_20261123/checks/dev_map.py test      (the report's arithmetic on made-up rows)
Arms: the comparison rules (MASCOT P0 S1 MIX MIX2 B0 D3 SDF; s-bot P0 S1 A3 D3 SDF MIX: explore_train.RULES /
sbot_rules.RULES), K2 with the per-condition selected setting (results/v2/{,sbot_}k2_selected.json), H1's arms (H1none =
hold from the docked start, H1split = planned.first_split, H1apart = planned.apart with the per-condition selected theta
(results/v2/{,sbot_}apart_selected.json), H1apart0 = apart(0), the same-rule arm) and the descriptive fixed arms (FIXsplit,
FIXapart: the first set's start composition kept, no regroup). Conditions: 1 set radio unlimited; 2 sets (and MASCOT 3
sets) 1, 2, 3 m and unlimited. Rows (one JSON per line, appended as missions end; a run skips rows already in --out, keyed
by sets, world, seed, radio, arm and its parameters): system, sets, li, s, r, arm, par, ok, t (failure: horizon + 600 s),
end, why, stratum. Default --out results/v2/dev_map_{system}.jsonl.
Report, per condition (sets x radio) and stratum (worlds.STRATA = tier 3 share bin x count half): mean time per arm;
'goal not reachable' (design 3) missions left out paired -- for every arm the missions where it or any comparison
candidate could not reach the goal; for H1's contrasts, where any H1 arm could not -- and a sensitivity version that counts them as failures (horizon + 600 s); each
arm's excess over the fastest candidate in that (condition, stratum) and its maximum over strata; the per-condition
selected rule (candidates: every rule arm -- the comparison rules, K2, the H1 arms, the fixed arms; the smallest largest excess on dev, ties by the mean, as
diag/k2v2.select); H1's contrasts (split - none, split - apart(theta), split - apart(0)) per condition and pooled per set
count (radios 1, 2, 3 m and strata equally weighted; unlimited separately, design 3); failure rates per arm and cause;
pairs of arms identical (ok, t) on every shared mission."""
import argparse
import collections
import itertools
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, '.');sys.path.insert(0, 'diag')
import explore_train  # noqa: E402
import head_train  # noqa: E402
import k1k2  # noqa: E402
import k2v2  # noqa: E402
import planned  # noqa: E402
import worlds  # noqa: E402
from sim import load_layouts  # noqa: E402

INF = float('inf')
SETS = {'mascot': (1, 2, 3), 'sbot': (1, 2)}
RULES = {'mascot': ('P0', 'S1', 'MIX', 'MIX2', 'B0', 'D3', 'SDF'), 'sbot': ('P0', 'S1', 'A3', 'D3', 'SDF', 'MIX')}
H1 = ('H1none', 'H1split', 'H1apart', 'H1apart0')
FIX = ('FIXsplit', 'FIXapart')
OUT = Path('results/v2')


def arms(sy):
    return RULES[sy] + ('K2',) + H1 + FIX


def cands(sy):
    # every rule arm (V2_LOG 20, 11-23, before training and the test): the fixed arms and the H1 arms are rules that
    # need only what is known before the mission, and FIXsplit had the smallest largest excess on dev in 2 conditions
    return arms(sy)


def registry(sy):
    if sy == 'mascot':
        return explore_train.RULES
    k2v2.system(sy)                                  # (puts sbot_v2 on the path)
    import sbot_rules
    return sbot_rules.RULES


def chooser(sy, arm, par):
    if arm == 'K2':
        return k1k2.k2_rule(*par)
    if arm == 'H1apart':
        return planned.apart(*par)
    return registry(sy)[arm]


def one(a):
    sy, sets, li, s, r, arm, par = a
    lay = load_layouts(f'layouts/v2_dev_{sets}set.json')[li];mk, Pol, H = k2v2.system(sy)
    env = mk(lay, head_train.env_seed(lay, s), r, horizon=H)
    t = head_train.play(env, Pol(chooser(sy, arm, par)))
    return dict(system=sy, sets=sets, li=li, s=s, r=r, arm=arm, par=par, ok=env.success, t=t, end=env.t,
                why=None if env.success else (env.stuck or ('horizon' if env.t >= env.H else 'other')), stratum=lay['v2']['stratum'])


def key(x):
    return (x['sets'], x['li'], x['s'], x['r'], x['arm'], None if x['par'] is None else tuple(x['par']))


def load(path):
    p = Path(path)
    return [json.loads(L) for L in p.read_text().splitlines() if L.strip()] if p.exists() else []


def run(a):
    sy = a.system;out = Path(a.out or OUT / f'dev_map_{sy}.jsonl');lo, hi = map(int, a.worlds.split(':'))
    pre = k2v2.prefix(sy);sel = {}
    for fam, f in (('K2', a.sel_k2 or OUT / f'{pre}k2_selected.json'), ('H1apart', a.sel_apart or OUT / f'{pre}apart_selected.json')):
        sel[fam] = json.loads(Path(f).read_text()) if Path(f).exists() else {}
    want = a.arms.split(',') if a.arms else arms(sy)
    assert set(want) <= set(arms(sy)), f'unknown arms {set(want) - set(arms(sy))}'
    sets_ = [int(x) for x in a.sets.split(',')] if a.sets else SETS[sy]
    jobs = []
    for sets in sets_:
        n = len(load_layouts(f'layouts/v2_dev_{sets}set.json'))
        for r in k2v2.RADIOS[sets]:
            for arm in want:
                par = None
                if arm in sel:
                    c = f'{sets},{r:g}'
                    if c not in sel[arm]:
                        sys.exit(f'no selected {arm} parameters for {sy} condition {c}: run diag/k2v2.py select first (or --sel-*)')
                    par = list(sel[arm][c])
                jobs += [(sy, sets, li, s, r, arm, par) for li in range(lo, min(hi, n)) for s in (0, 1)]
    done = {key(x) for x in load(out)}
    todo = sorted((j for j in jobs if key(dict(zip(('system', 'sets', 'li', 's', 'r', 'arm', 'par'), j))) not in done),
                  key=lambda j: (j[1], j[4], j[2], j[3], j[5]))          # (a mission's arms together: paired rows early)
    print(f'{sy}: {len(jobs)} missions, {len(jobs) - len(todo)} already in {out}, running {len(todo)}', flush=True)
    k2v2.system(sy);registry(sy)                                         # (imported before the workers fork)
    out.parent.mkdir(parents=True, exist_ok=True)
    with Pool(a.procs, maxtasksperchild=50) as p, open(out, 'a') as f:
        for i, x in enumerate(p.imap_unordered(one, todo, chunksize=1)):
            f.write(json.dumps(x) + '\n');f.flush()
            if (i + 1) % 200 == 0:
                print(f'  {i + 1}/{len(todo)}', flush=True)


def gnr(x):
    return not x['ok'] and (x['why'] or '').startswith('goal not reachable')


def means(by, A, excl):
    """{stratum: {arm: mean t}} over the missions every arm of A has; excl: those where any arm of A could not reach the
    goal left out (paired), else counted as they are (failure = horizon + 600 s)."""
    ms = set.intersection(*(set(by[a]) for a in A))
    if excl:
        ms -= {m for a in A for m in ms if gnr(by[a][m])}
    out = {}
    for st in range(worlds.STRATA):
        M = [m for m in ms if by[A[0]][m]['stratum'] == st]
        if M:
            out[st] = {a: float(np.mean([by[a][m]['t'] for m in M])) for a in A}
    return out, len(ms)


def excess(by, A, Cc, excl):
    """Each arm of A paired with the candidates Cc: ({arm: {stratum: {arm': mean}}}, {arm: {stratum: its excess over the
    fastest candidate}})."""
    mm = {a: means(by, list(dict.fromkeys(Cc + [a])), excl)[0] for a in A}
    return mm, {a: {st: mm[a][st][a] - min(mm[a][st][c] for c in Cc) for st in mm[a]} for a in A}


def select_rule(mm, exc, Cc):
    """The per-condition selected rule: the candidate with the smallest largest excess over strata (ties: the smaller
    mean over strata; as diag/k2v2.select)."""
    gap = {a: max(exc[a].values()) for a in Cc}
    return min(Cc, key=lambda a: (gap[a], np.mean([mm[a][st][a] for st in mm[a]]))), gap


def test():
    """The report's arithmetic on made-up rows (dev_map.py test): paired exclusion, sensitivity, excess, selection."""
    row = lambda arm, li, t, why=None: dict(li=li, s=0, ok=why is None, t=t, why=why, stratum=li // 2)   # noqa: E731
    T = {'P0': (100, 200, 300, 400), 'S1': (150, 4800, 240, 340), 'H1split': (90, 210, 4800, 300)}
    by = {a: {(li, 0): row(a, li, t, 'goal not reachable (x)' if (a, li) == ('S1', 1) else 'team idle' if t == 4800 else None)
              for li, t in enumerate(ts)} for a, ts in T.items()}
    m, n = means(by, ['P0', 'S1'], True)
    assert n == 3 and m == {0: {'P0': 100, 'S1': 150}, 1: {'P0': 350, 'S1': 290}}, m
    m, n = means(by, ['P0', 'S1'], False)
    assert n == 4 and m[0] == {'P0': 150, 'S1': 2475}, m
    assert means(by, ['P0'], True)[0][0] == {'P0': 150}            # (S1's goal-not-reachable not in this basis)
    mm, exc = excess(by, ['P0', 'S1', 'H1split'], ['P0', 'S1'], True)
    assert exc['P0'] == {0: 0, 1: 60} and exc['S1'] == {0: 50, 1: 0} and exc['H1split'] == {0: -10, 1: 2260}, exc
    assert select_rule(mm, exc, ['P0', 'S1'])[0] == 'S1'
    mm, exc = excess(by, ['P0', 'S1'], ['P0', 'S1'], False)       # (sensitivity: S1's 4800 s counts, P0 selected)
    assert exc['S1'][0] == 2325 and select_rule(mm, exc, ['P0', 'S1'])[0] == 'P0'
    print('dev_map test: pass')


def report(a):
    sy = a.system;R = load(a.out or OUT / f'dev_map_{sy}.jsonl')
    if not R:
        sys.exit('no rows')
    C = cands(sy)
    print(f'{sy}: {len(R)} rows')
    conds = sorted({(x['sets'], x['r']) for x in R})
    h1stat = collections.defaultdict(list)            # (sets, unlimited?, contrast, mode) -> cell differences
    for c in conds:
        X = [x for x in R if (x['sets'], x['r']) == c];by = collections.defaultdict(dict)
        last = {x['arm']: x['par'] for x in X}                 # (a selection changed since: only the rows of the latest)
        X = [x for x in X if x['par'] == last[x['arm']]]
        for x in X:
            by[x['arm']][(x['li'], x['s'])] = x
        A = [a_ for a_ in arms(sy) if a_ in by];Cc = [a_ for a_ in C if a_ in by]
        par = {a_: last[a_] for a_ in ('K2', 'H1apart') if a_ in by}
        print(f'\n=== {sy} {c[0]} set(s), radio {c[1]:g}: {len({(x["li"], x["s"]) for x in X})} missions; parameters {par}')
        for mode, excl in (('goal-not-reachable missions left out (paired)', True), ('sensitivity: counted as failures', False)):
            m, n = means(by, Cc, excl)
            if not m:
                continue
            mm, exc = excess(by, A, Cc, excl)
            print(f'  [{mode}] candidates on {n} missions; mean t by stratum (s), then excess over the fastest candidate')
            print('    arm      ' + ''.join(f'{"st" + str(st):>7s}' for st in m) + '  | excess' + ''.join(f'{"st" + str(st):>6s}' for st in m) + '    max')
            fmt = lambda d, st, w: f'{d[st]:{w}.0f}' if st in d else ' ' * (w - 1) + '-'   # noqa: E731
            for a_ in A:
                print(f'    {a_:8s} ' + ''.join(fmt({st: v[a_] for st, v in mm[a_].items()}, st, 7) for st in m) + '  |       ' +
                      ''.join(fmt(exc[a_], st, 6) for st in m) + f'  {max(exc[a_].values()):5.0f}')
            sel, gap = select_rule(mm, exc, Cc)
            print(f'    selected rule: {sel} (largest excess {gap[sel]:.0f} s); next ' +
                  ', '.join(f'{a_} {gap[a_]:.0f}' for a_ in sorted(Cc, key=gap.get) if a_ != sel)[:200])
            hh = [a_ for a_ in H1 if a_ in by]
            if 'H1split' in hh and len(hh) > 1:
                mh, nh = means(by, hh, excl)
                line = []
                for other in ('H1none', 'H1apart', 'H1apart0'):
                    if other in hh:
                        d = [mh[st]['H1split'] - mh[st][other] for st in mh]
                        h1stat[(c[0], c[1] == INF, other, excl)] += d
                        line.append(f'split - {other[2:]} {np.mean(d):+.0f} s (strata {", ".join(f"{v:+.0f}" for v in d)})')
                print(f'    H1 on {nh} missions: ' + '; '.join(line))
        fails = '; '.join(f'{a_} {sum(not x["ok"] for x in by[a_].values())}/{len(by[a_])} ' +
                          str(dict(collections.Counter((x['why'] or '').split(' (')[0] for x in by[a_].values() if not x['ok'])))
                          for a_ in A if any(not x['ok'] for x in by[a_].values()))
        print(f'  failures (all missions): {fails or "none"}')
    print('\nH1 pooled per set count (cells = radio x stratum, equally weighted; mean of split - other):')
    for (sets, unl, other, excl), d in sorted(h1stat.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2], not kv[0][3])):
        print(f'  {sets} set(s) {"unlimited" if unl and sets > 1 else "radios" if sets > 1 else "unlimited"} split - {other[2:]}: '
              f'{np.mean(d):+.1f} s over {len(d)} cells ({"paired exclusion" if excl else "sensitivity"})')
    print('\nIdentical arms (ok, t) on every shared mission, per set count (>= 90 % listed):')
    for n in sorted({x['sets'] for x in R}):
        by = collections.defaultdict(dict)
        for x in R:
            if x['sets'] == n:
                by[x['arm']][(x['r'], x['li'], x['s'])] = (x['ok'], x['t'])
        A = [a_ for a_ in arms(sy) if a_ in by]
        for p_, q in itertools.combinations(A, 2):
            sh = set(by[p_]) & set(by[q]);same = sum(by[p_][k] == by[q][k] for k in sh)
            if sh and same >= .9 * len(sh):
                print(f'  {n} set(s): {p_} = {q}: {same}/{len(sh)}' + ('' if same == len(sh) else '  (not all)'))


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('mode', choices=('run', 'report', 'test'))
    ap.add_argument('--system', choices=('mascot', 'sbot'), default='mascot');ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--worlds', default='0:96');ap.add_argument('--sets', default=None);ap.add_argument('--arms', default=None)
    ap.add_argument('--out', default=None);ap.add_argument('--sel-k2', default=None);ap.add_argument('--sel-apart', default=None)
    a = ap.parse_args()
    {'run': run, 'report': report, 'test': lambda a: test()}[a.mode](a)
