"""v3 s-bot MuJoCo task 3 (11-29): sbot_mjrun.py --fast must give exactly what the v3 test code gives for the same
mission (DEV worlds only). Run from research/fastsim_v2 (venv-learn, FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1
FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1):
  ref OUT.jsonl SETS LIS   the v3 test's rows: test_v3.v3() then test_v2.one (= test_v3.one_counted) for L0, the selected
                           rule at radio inf (read here from results/v3/sbot_named.json and the selection files, as
                           test_v2.run does) and H1split, H1none; worlds LIS (e.g. 0,1,2,3) of layouts/v2_dev_<SETS>set.json
  compare REF.jsonl FAST_ROWS.jsonl   field by field: ok, t, end, why; L0 also the composition decisions and carry_beyond;
                           rule arms also against results/v3/dev_map_sbot.jsonl (the dev map the selection was made on)"""
import json
import sys
import time

sys.path.insert(0, '.');sys.path.insert(0, '../v2_20261123/v3')
INF = float('inf')


def ref(out, sets, lis):
    import test_v3 as V
    V.v3();T = V.T
    c = f'{sets},inf';rule = json.loads(open('results/v3/sbot_named.json').read())[c]
    par = {'K2': 'sbot_k2_selected.json', 'H1apart': 'sbot_apart_selected.json'}.get(rule)
    par = list(json.loads(open(f'results/v3/{par}').read())[c]) if par else None
    with open(out, 'a') as f:
        for li in lis:
            for arm, p in (('L0', None), (rule, par), ('H1split', None), ('H1none', None)):
                w = time.time();x = T.one(('sbot', 'dev', sets, li, 0, INF, arm, p));x['wall_s'] = round(time.time() - w, 1)
                f.write(json.dumps(x) + '\n');f.flush()
                print(sets, li, arm, p, x['ok'], x['t'], x.get('carry_beyond'), x['wall_s'], flush=True)


def load(p):
    return [json.loads(L) for L in open(p) if L.strip()]


def compare(refp, fastp):
    R = {(x['sets'], x['li'], x['arm']): x for x in load(refp) if x['s'] == 0 and x['r'] == INF}
    F = {(x['sets'], x['li'], x['rule'] or x['arm']): x for x in load(fastp) if x['sim'] == 'fast' and 'v2_dev_' in x['world']}
    DM = {(x['sets'], x['li'], x['arm'], tuple(x['par'] or ())): x for x in load('results/v3/dev_map_sbot.jsonl') if x['s'] == 0 and x['r'] == INF}
    bad = n = 0
    for k in sorted(R):
        r, f = R[k], F.get(k)
        if f is None:
            print(k, 'no --fast row');bad += 1;continue
        diff = [q for q in ('ok', 't', 'end', 'why') if r[q] != f[q]]
        if k[2] == 'L0':
            diff += [] if json.dumps(r['comp']) == json.dumps(f['decisions']) else ['decisions']
            diff += [] if r.get('carry_beyond') == f['carry_beyond'] else ['carry_beyond']
        else:
            assert f['par'] == r['par'], (k, f['par'], r['par'])
        d = DM.get((k[0], k[1], k[2], tuple(r['par'] or ())))
        dm = '' if d is None else ('dev map same' if (d['ok'], d['t'], d['end']) == (r['ok'], r['t'], r['end']) else f"DEV MAP DIFFERS {d['t']}")
        n += 1;bad += bool(diff)
        print(k, f"par {r['par']}", f"ok {r['ok']} t {r['t']} carry_beyond {r.get('carry_beyond')} n_dec {f['n_decisions']}",
              'SAME' if not diff else f'DIFF {diff}: ref {[r[q] for q in diff if q in r]} fast {[f[q] for q in diff if q in f]}', dm)
    print(f'compare: {n} missions, {bad} differ ({"PASS" if not bad and n else "FAIL"})')


if __name__ == '__main__':
    if sys.argv[1] == 'ref':
        ref(sys.argv[2], int(sys.argv[3]), [int(v) for v in sys.argv[4].split(',')])
    else:
        compare(sys.argv[2], sys.argv[3])
