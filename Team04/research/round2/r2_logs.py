"""Round 2, step 1, C0 (ROUND2_PLAN.md 4b): what the v3 test's own records say, no simulation. Reads the composition
records of the learned arms (L0-L2) in results/v3/test_map_<system>.jsonl(.gz) and pairs every mission with the
dev-selected rule's mission on the same world, env seed and radio.
  1. per team size and radio: composition decisions asked per mission (and per 100 s), changes, splits (mid-mission:
     t > 0), re-docks, failures, and the time over the selected rule;
  2. does changing more cost time? across missions (Spearman), and within the same mission across the three replicates
     (pairs of replicates on the same world, seed and radio: the world's difficulty cancels): seconds per extra change,
     95 % interval by bootstrap over worlds;
  3. unlimited radio against 3 m (the s-bot collapse): are decisions asked more often, and is each answer a change more
     often?
  python -B ../round2/r2_logs.py mascot|sbot        (from research/fastsim_v2; numpy and scipy only)"""
import collections
import gzip
import itertools
import json
import sys
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

INF = float('inf')
MULTI = {'mascot': (2, 3), 'sbot': (2,)}
norm = lambda p: json.dumps([None if x is None else float(x) for x in p] if isinstance(p, list) else p)   # ([1] = [1.0])
units = lambda form: form.count('+') + 1


def rows_of(sy):
    p = Path(f'results/v3/test_map_{sy}.jsonl')
    f = p.open() if p.exists() else gzip.open(f'{p}.gz', 'rt')
    with f:
        for x in f:
            if x.strip():
                yield json.loads(x)


def selected(sy):
    pre = '' if sy == 'mascot' else 'sbot_';sel = {k: (v, None) for k, v in json.loads(Path(f'results/v3/{pre}named.json').read_text()).items()}
    for arm, n in (('K2', 'k2'), ('H1apart', 'apart')):
        for k, v in json.loads(Path(f'results/v3/{pre}{n}_selected.json').read_text()).items():
            if sel.get(k, (None,))[0] == arm:
                sel[k] = (arm, v)
    return sel


def cond(n, r):
    return f'{n},{"inf" if r == INF else int(r)}'


def stats(comp):
    ch = [c for c in comp if c[4] != c[2]]
    return dict(n=len(comp), changes=len(ch), splits=sum(units(c[4]) > units(c[2]) for c in ch),
                mid_splits=sum(units(c[4]) > units(c[2]) and c[0] > 0 for c in ch), redocks=sum(units(c[4]) < units(c[2]) for c in ch))


def main(sy):
    sel = selected(sy);rule, L = {}, {}
    for x in rows_of(sy):
        k = (x['sets'], x['li'], x['s'], x['r'])
        if x['arm'] in ('L0', 'L1', 'L2') and 'comp' in x:
            L[k + (x['arm'],)] = dict(t=x['t'], ok=x['ok'], why=x.get('why'), **stats(x['comp']))
        else:
            arm, par = sel.get(cond(x['sets'], x['r']), (None, None))
            if x['arm'] == arm and norm(x['par']) == norm(par):
                rule[k] = x['t']
    print(f'{sy}: {len(L)} learned missions with composition records, {len(rule)} selected-rule missions')
    g = collections.defaultdict(list)
    for k, v in L.items():
        if k[:4] in rule:
            g[(k[0], k[3])].append(dict(v, excess=v['t'] - rule[k[:4]], key=k))
    print('\n1. per mission (mean over the three replicates and all test worlds)')
    for (n, r), V in sorted(g.items()):
        m = lambda f: np.mean([v[f] for v in V])
        print(f'  {n} set(s) radio {"inf" if r == INF else int(r)}: decisions {m("n"):5.1f} ({100 * np.mean([v["n"] / v["t"] for v in V]):.2f} per 100 s), '
              f'changes {m("changes"):5.2f}, splits {m("splits"):4.2f} (mid {m("mid_splits"):4.2f}), re-docks {m("redocks"):4.2f}, '
              f'failures {sum(not v["ok"] for v in V)}/{len(V)}, over the rule {m("excess"):+6.1f} s')
    print('\n2. does changing more cost time? (multi-set; failures at the horizon + 600 s, as the test)')
    rng = np.random.default_rng(0)
    for n in MULTI[sy]:
        V = [v for (n_, r), Vs in g.items() if n_ == n for v in Vs]
        if len(V) < 3:
            print(f"  {n} sets: no missions");continue
        rho = spearmanr([v['changes'] for v in V], [v['excess'] for v in V])[0]
        by = collections.defaultdict(dict)
        for v in V:
            by[v['key'][:4]][v['key'][4]] = v
        pairs = collections.defaultdict(list)            # world -> (d changes, d time) of replicate pairs on one mission
        for k, d in by.items():
            for a, b in itertools.combinations(sorted(d), 2):
                pairs[k[1]].append((d[a]['changes'] - d[b]['changes'], d[a]['t'] - d[b]['t']))
        P = np.array([p for w in pairs for p in pairs[w]], float).reshape(-1, 2)
        if len(P) < 3:
            print(f"  {n} sets: {len(P)} replicate pairs (all three replicates needed on a mission)");continue
        slope = lambda Q: float(np.polyfit(Q[:, 0], Q[:, 1], 1)[0]) if len(Q) > 2 and Q[:, 0].std() > 0 else np.nan
        W = sorted(pairs);bs = [slope(np.array([p for w in rng.choice(W, len(W)) for p in pairs[w]], float)) for _ in range(1000)]
        print(f'  {n} sets: across missions Spearman(changes, time over the rule) {rho:+.2f} ({len(V)} missions); within a mission '
              f'across replicates {slope(P):+.1f} s per extra change [95 % {np.nanpercentile(bs, 2.5):+.1f}, {np.nanpercentile(bs, 97.5):+.1f}], '
              f'Spearman {spearmanr(P[:, 0], P[:, 1])[0]:+.2f} ({len(P)} pairs)')
    print('\n3. unlimited radio against 3 m (multi-set)')
    for n in MULTI[sy]:
        a, b = g.get((n, 3.)), g.get((n, INF))
        if a and b:
            f = lambda V, k: np.mean([v[k] for v in V])
            print(f'  {n} sets: decisions per mission {f(a, "n"):.1f} -> {f(b, "n"):.1f}, per 100 s {100 * np.mean([v["n"] / v["t"] for v in a]):.2f} -> '
                  f'{100 * np.mean([v["n"] / v["t"] for v in b]):.2f}; share of answers that change {f(a, "changes") / f(a, "n"):.3f} -> '
                  f'{f(b, "changes") / f(b, "n"):.3f}; mid-mission splits {f(a, "mid_splits"):.2f} -> {f(b, "mid_splits"):.2f}; '
                  f'failures {sum(not v["ok"] for v in a)} -> {sum(not v["ok"] for v in b)}; over the rule {f(a, "excess"):+.1f} -> {f(b, "excess"):+.1f} s')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'mascot')
