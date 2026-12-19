"""Seed-by-seed comparison of trial result files: python3 compare.py a.jsonl b.jsonl [...] (first file = reference)."""
import json
import sys


def rd(f):
    try:
        return {r['seed']: r for r in (json.loads(l) for l in open(f) if l.strip())}
    except FileNotFoundError:
        return {}


def why(r):
    if 'moves' in r:                                         # train trials: each move's error and who stopped it
        return '; '.join(f"m{m['move']} {'done' if m['done'] else 'STOP'} err {m['error']}" +
                         ('' if m['done'] else ' ' + str([v[1] for v in m['states'].values() if v[1]][:1])[:90]) for m in r['moves'])
    return f"{r.get('outcome', r.get('error', ''))}"[:110]


def danger(r):
    return bool((r.get('skill_loaded') and not r.get('truly_loaded')) or (r.get('skill_latched') and not r.get('truly_latched'))
                or r.get('false_separated'))


files = sys.argv[1:]
res = [rd(f) for f in files]
seeds = sorted(set().union(*res))
for f, r in zip(files, res):
    print(f'{f}: {sum(x["ok"] for x in r.values())}/{len(r)} ok, dangerous {sum(danger(x) for x in r.values())}')
for s in seeds:
    rows = [r.get(s) for r in res]
    if all(x and x['ok'] for x in rows):
        continue
    print(f'seed {s}:')
    for f, x in zip(files, rows):
        print(f"   {f.split('/')[-1][:24]:24s} {'-' if x is None else ('OK  ' if x['ok'] else 'FAIL') + ' ' + why(x)}")
