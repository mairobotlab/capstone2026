"""Fast-simulator predictions for the MuJoCo v3 analysis (PREREG_MJ_V3_KO.md 6-7): per system, set count and contrast,
the mean paired difference over the 6 analysis worlds, the two arms' mean time, the predicted direction (none when
|difference| < 10 % of the two arms' mean) and the per-world signs. Read-only. Run: python3 pred_table.py"""
import collections
import json
from pathlib import Path

H = Path(__file__).parent
SRC = {'MASCOT': H / 'mascot/fast_pred/mj.jsonl', 's-bot': H / 'sbot/runs/v3_fastpred/rows.jsonl'}
# B3 (all apart - C only split) needs no extra trial only where the selected rule is H1apart (named)
B3 = {('MASCOT', 1), ('s-bot', 1), ('s-bot', 2)}


def direction(d, m):
    return 'none (|d| < 10 %)' if abs(d) < 0.1 * m else ('first arm faster' if d < 0 else 'second arm faster')


for sy, p in SRC.items():
    t = collections.defaultdict(dict);bad = []
    for x in map(json.loads, p.read_text().splitlines()):
        a = x.get('mj_arm', x['arm']);a = 'L' if a == 'L0' else a
        t[(x['sets'], a)][x['li']] = x['t']
        if not x['ok']:
            bad.append((x['sets'], a, x['li'], x['why']))
    for sets in sorted({s for s, _ in t}):
        cs = [('B1 H1split - H1none', 'H1split', 'H1none'), ('B2 L - named', 'L', 'named')]
        if (sy, sets) in B3:
            cs.append(('B3 H1apart(named) - H1split', 'named', 'H1split'))
        for name, a, b in cs:
            w = sorted(set(t[(sets, a)]) & set(t[(sets, b)]))
            d = [t[(sets, a)][i] - t[(sets, b)][i] for i in w]
            md = sum(d) / len(d);m = sum(t[(sets, a)][i] + t[(sets, b)][i] for i in w) / 2 / len(w)
            print(f'| {sy} | {sets} | {name} | {md:+.0f} | {m:.0f} | {direction(md, m)} | '
                  f'{sum(x < 0 for x in d)} < 0, {sum(x > 0 for x in d)} > 0 of {len(w)} |')
    print(f'{sy} failures in the predictions: {bad or "none"}')
