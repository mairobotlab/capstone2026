"""The v3 test's reported items (PREREG_V3_*_KO.md 2, "보고 항목"; not verdicts): per condition and pooled per set count,
mean mission time of the learned policy (L = mean of L0-L2), the condition's selected rule and the base policy (H1none),
the share of the base-to-rule gap the learned policy closed, failures per replicate (and why), and how often the carry
limit acted. Missions where any of these arms had the goal not reachable are left out (paired), as in the main test.
Run from research/fastsim_v2 with venv-learn: python -B ../v2_20261123/v3/test_extra_v3.py mascot|sbot"""
import collections
import json
import sys

import numpy as np

sys.path.insert(0, '../v2_20261123/v3')
import test_v3  # noqa: E402

test_v3.v3();T, D = test_v3.T, test_v3.D
sy = sys.argv[1] if len(sys.argv) > 1 else 'mascot'
R = [x for x in D.load(T.rows_path(sy, 'test')) if x.get('split') == 'test']
tab = T.table(R, sy);sel = json.loads((test_v3.V3 / f'{test_v3.k2v2.prefix(sy)}named.json').read_text())
REP = ['L0', 'L1', 'L2']


def block(conds):
    t = collections.defaultdict(list);fail = collections.Counter();why = collections.Counter();cb = n = 0
    for c in conds:
        by = tab[c];s = sel[f'{c[0]},{c[1]:g}'];A = ['L', s, 'H1none'] + REP
        ms = [m for m in set.intersection(*(set(by[a]) for a in A)) if not any(T.gnr(by[a][m]) for a in A)]
        for m in ms:
            for a, k in (('L', 'L'), (s, 'rule'), ('H1none', 'base')):
                t[k].append(by[a][m]['t'])
            for a in REP + [s]:
                if not by[a][m]['ok']:
                    fail[a if a in REP else 'rule'] += 1;why[(by[a][m]['why'] or '?').split(':')[0][:40]] += a in REP
            cb += sum(by[a][m].get('carry_beyond', 0) > 0 for a in REP);n += len(REP)
    L, S, B = (np.mean(t[k]) for k in ('L', 'rule', 'base'))
    gap = f'{100 * (B - L) / (B - S):.0f} %' if B - S > 5 else 'n/a (base within 5 s of the rule)'
    return (f'learned {L:.0f} s, rule {S:.0f} s ({100 * (L / S - 1):+.1f} %), base {B:.0f} s ({100 * (L / B - 1):+.1f} %), '
            f'gap closed {gap}; failures {dict(fail)} (learned why {dict(why)}); carry limit acted in {cb}/{n} = {100 * cb / n:.1f} %')


print(f'{sy} v3 test: {len(R)} rows')
for sets in D.SETS[sy]:
    main = test_v3.main_conds(tab, sets)
    print(f'\n{sets} set(s) pooled 1-3 m: {block(main)}')
    for c in main + test_v3.inf_conds(tab, sets):
        print(f'  radio {c[1]:g} ({sel[f"{c[0]},{c[1]:g}"]}): {block([c])}')
