"""Interim look at the running v3 MASCOT test (user asked 11-28 00:4x; V2_LOG 37): read-only, no decision depends on it,
the pipeline and the frozen files are untouched. Only conditions whose every arm has all its missions are used.
Run from research/fastsim_v2 with venv-learn: python -B ../v2_20261123/v3/interim_look.py [B]"""
import collections
import json
import sys

import numpy as np

sys.path.insert(0, '../v2_20261123/v3')
import test_v3  # noqa: E402

test_v3.v3();T, D = test_v3.T, test_v3.D
B = int(sys.argv[1]) if len(sys.argv) > 1 else 2000
R = [x for x in D.load(T.rows_path('mascot', 'test')) if x.get('split') == 'test']
n = collections.Counter((x['sets'], x['r'], x['arm']) for x in R)
want = max(n.values());arms = {a for (_, _, a) in n}
done = sorted({(s, r) for (s, r, _) in n if all(n[(s, r, a)] == want for a in arms)})
R = [x for x in R if (x['sets'], x['r']) in done]
tab = T.table(R, 'mascot');sel = json.loads((test_v3.V3 / 'named.json').read_text())
print(f'{len(R)} rows; complete conditions {done} ({want} missions per arm)')
for c in done:
    by = tab[c];s = sel[f'{c[0]},{c[1]:g}'];A = ['L', s, 'H1none']
    ms = [m for m in set.intersection(*(set(by[a]) for a in A)) if not any(T.gnr(by[a][m]) for a in A)]
    mt = {a: np.mean([by[a][m]['t'] for m in ms]) for a in A}
    fail = {a: sum(not by[a][m]['ok'] for m in ms) for a in ('L0', 'L1', 'L2', s)}
    cb = sum(by[f'L{r}'][m].get('carry_beyond', 0) > 0 for r in range(3) for m in ms)
    print(f'  {c[0]} set {c[1]:g} m: learned {mt["L"]:.0f} s, selected rule {s} {mt[s]:.0f} s ({100 * (mt["L"] / mt[s] - 1):+.1f} %), '
          f'base {mt["H1none"]:.0f} s ({100 * (mt["L"] / mt["H1none"] - 1):+.1f} %); failures {fail}; carry limit acted in {cb}/{3 * len(ms)}')
for conds_of, what in ((test_v3.main_conds, 'MAIN 1-3 m'), (test_v3.inf_conds, 'unlimited')):
    print(f'\n## {what} (goal not reachable left out, paired; boot {B})')
    test_v3.stats({c: tab[c] for c in done}, 'mascot', conds_of, sel, B, True)
