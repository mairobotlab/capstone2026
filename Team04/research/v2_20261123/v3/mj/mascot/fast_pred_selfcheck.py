"""v3 MJ: fast_pred_v3's mission runner (test_v3.v3() in memory, worlds swapped) reproduces the v3 dev map's rule rows
(results/v3/dev_map_mascot.jsonl: the selection's own missions) on v2's dev worlds at radio unlimited -- a check that the
in-memory v3 settings are the test's. From research/fastsim_v2, venv-learn: python -B ../v2_20261123/v3/mj/mascot/fast_pred_selfcheck.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fast_pred_v3 as P  # noqa: E402

P.V.v3();P.T.k2v2.system('mascot');P.T.D.registry('mascot')        # (dev worlds: test_v3.v3_layouts, v2's dev files)
rows = [json.loads(L) for L in Path('results/v3/dev_map_mascot.jsonl').read_text().splitlines()]
want = {}
for x in rows:
    if x['r'] == float('inf') and x['arm'] in ('H1none', 'H1split', 'FIXsplit', 'H1apart') and x['li'] < 2 and x['s'] == 0:
        want[(x['sets'], x['li'], x['arm'], json.dumps(x['par']))] = x
bad = 0
for (sets, li, arm, par), x in sorted(want.items()):
    y = P.V.one_counted(('mascot', 'dev', sets, li, 0, float('inf'), arm, json.loads(par)))
    same = (y['ok'], y['t']) == (x['ok'], x['t']);bad += not same
    print(sets, li, arm, par, 'dev map', x['ok'], x['t'], 'here', y['ok'], y['t'], 'same' if same else 'DIFFERS', flush=True)
print(f'fast_pred self-check: {len(want) - bad}/{len(want)} the same')
sys.exit(1 if bad or not want else 0)
