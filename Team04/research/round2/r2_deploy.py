"""Round 2, experiment D (ROUND2_PLAN.md 4): does damping pi_1's composition answers at deployment, with no training,
close the multi-set gap? pi_1 = the deployed v3 policy (r2lib.pi1); only its composition chooser changes:
  margin   seconds of predicted gain needed to leave the default answer (HeadChooser.tie_s; v3: 1 s)
  anchor   the default answer: 'hold' (the base policy's answer, v3) or 'stay' (the composition the set has now)
  cooldown seconds after one of its own changes during which the set keeps its composition when staying is offered
Dev worlds only (layouts/v2_dev_<n>set.json, env seeds 0 and 1: the rows of results/v3/dev_map_<system>.jsonl, so every
mission pairs with the dev-selected rule's). The test worlds are not touched.
  run --sets 2,3 --radios 1,2,3,inf --reps 0,1,2 --variants V0,V1,... [--worlds 0:96] --procs P --out FILE.jsonl
  report FILE.jsonl [...]
Run from research/fastsim_v2 with R2_SYSTEM and the v3 environment variables (ROUND2_PLAN.md 5). run appends one JSON
line per mission (resumable)."""
import argparse
import collections
import functools
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r2lib as L  # noqa: E402
import numpy as np  # noqa: E402
import planned  # noqa: E402
from sim import load_layouts  # noqa: E402

H = L.head_train
norm = lambda p: json.dumps([None if x is None else float(x) for x in p] if isinstance(p, list) else p)   # ([1] = [1.0])
VARIANTS, Damped = L.VARIANTS, L.Damped


@functools.lru_cache(maxsize=None)
def dev_layouts(sets):
    return load_layouts(f'layouts/v2_dev_{sets}set.json')


def mission(a):
    sets, li, s, radio, rep, var = a
    mk, Pol, Hz = L.V.k2v2.system(L.SYSTEM)
    lay = dev_layouts(sets)[li]
    env = mk(lay, H.env_seed(lay, s), radio, horizon=Hz);b = L.pi1(rep, sets)
    ch = Damped(b['chooser'].head, *VARIANTS[var])
    t = H.play(env, Pol(ch, b['explorer'], None, b['allocator']))
    return dict(system=L.SYSTEM, sets=sets, li=li, s=s, r=radio, rep=rep, variant=var, ok=env.success, t=t,
                why=None if env.success else (env.stuck or ('horizon' if env.t >= env.H else 'other')), changes=ch.changes,
                decoupled=sum(x[2] == 'DECOUPLED' for x in env.log), coupled=sum(x[2] == 'COUPLED' for x in env.log))


def run(a):
    out = Path(a.out);done = set()
    key = lambda x: (x['sets'], x['li'], x['s'], x['r'], x['rep'], x['variant'])
    if out.exists():
        done = {key(json.loads(x)) for x in out.read_text().splitlines() if x.strip()}
    lo, hi = map(int, a.worlds.split(':'))
    jobs = [(n, li, s, r, rep, v) for n in map(int, a.sets.split(',')) for li in range(lo, hi) for s in (0, 1)
            for r in [float(x) for x in a.radios.split(',')] for rep in map(int, a.reps.split(',')) for v in a.variants.split(',')]
    jobs = [j for j in jobs if (j[0], j[1], j[2], j[3], j[4], j[5]) not in done]
    print(f'{len(jobs)} missions to run ({len(done)} done) -> {out}', flush=True)
    with Pool(a.procs, maxtasksperchild=50) as pool, out.open('a') as fo:
        for i, x in enumerate(pool.imap_unordered(mission, jobs, chunksize=4)):
            fo.write(json.dumps(x) + '\n')
            if (i + 1) % 200 == 0:
                fo.flush();print(f'{i + 1}/{len(jobs)}', flush=True)


def report(files):
    """Per team size and radio: each variant's mean time over the three replicates, its paired difference with V0 and with
    the dev-selected rule (results/v3/<prefix>named.json and dev_map rows, the same worlds and env seeds), failures and
    composition changes per mission. Failures count as the horizon + 600 s (head_train.play)."""
    rows = [json.loads(x) for f in files for x in Path(f).read_text().splitlines() if x.strip()]
    sy = rows[0]['system'];pre = '' if sy == 'mascot' else 'sbot_'
    named = json.loads(Path(f'results/v3/{pre}named.json').read_text())
    sel = {**{k: (v, None) for k, v in named.items()}}
    for f, n in (('K2', 'k2'), ('H1apart', 'apart')):                       # (the selected rules' parameters)
        for k, v in json.loads(Path(f'results/v3/{pre}{n}_selected.json').read_text()).items():
            if sel.get(k, (None,))[0] == f:
                sel[k] = (f, v)
    dev = collections.defaultdict(dict)
    for x in map(json.loads, Path(f'results/v3/dev_map_{sy}.jsonl').read_text().splitlines()):
        dev[(x['sets'], x['r'])][(x['li'], x['s'], x['arm'], norm(x['par']))] = x['t']
    g = collections.defaultdict(lambda: collections.defaultdict(dict))
    for x in rows:
        g[(x['sets'], x['r'])][x['variant']][(x['li'], x['s'], x['rep'])] = x
    for (n, r) in sorted(g):
        rk = f'{n},{"inf" if r == float("inf") else int(r)}';arm, par = sel.get(rk, (None, None))
        V = g[(n, r)];base = V.get('V0', {})
        print(f'\n{sy} {n} set(s), radio {rk.split(",")[1]}; dev-selected rule {arm} {par if par is not None else ""}')
        for v in sorted(V):
            xs = V[v];keys = sorted(xs)
            t = np.array([xs[k]['t'] for k in keys])
            d0 = [xs[k]['t'] - base[k]['t'] for k in keys if k in base]
            dr = [xs[k]['t'] - dev[(n, r)][(k[0], k[1], arm, norm(par))] for k in keys if (k[0], k[1], arm, norm(par)) in dev[(n, r)]]
            print(f'  {v} {VARIANTS[v]}: mean {t.mean():7.1f} s over {len(t)}; - V0 {np.mean(d0):+7.1f} s; - rule '
                  f'{np.mean(dr) if dr else float("nan"):+7.1f} s; failures {sum(not xs[k]["ok"] for k in keys)}; '
                  f'changes/mission {np.mean([xs[k]["changes"] for k in keys]):.2f}')


MULTI = {'mascot': (2, 3), 'sbot': (2,)}      # the team sizes of the multi-set gap (ROUND2_PLAN.md 1)


def gate(files):
    """G1 (ROUND2_PLAN.md 6): per variant and multi-set team size, the paired mean of (variant - V0) over worlds, env seeds,
    radios and replicates, its 95 % interval (bootstrap over worlds, 2000), and failures. A variant passes when in every
    multi-set team size of the system: mean <= -30 s, interval upper bound < 0, failures <= V0's + 1 % of the missions."""
    rows = [json.loads(x) for f in files for x in Path(f).read_text().splitlines() if x.strip()]
    sy = rows[0]['system'];by = collections.defaultdict(dict);g = np.random.default_rng(0);passing = []
    for x in rows:
        by[(x['sets'], x['variant'])][(x['li'], x['s'], x['r'], x['rep'])] = x
    print(f'\nGATE G1 {sy} (multi-set team sizes {MULTI[sy]}):')
    for v in sorted({x['variant'] for x in rows} - {'V0'}):
        ok, txt = True, []
        for n in MULTI[sy]:
            a, b = by.get((n, v), {}), by.get((n, 'V0'), {});ks = sorted(set(a) & set(b))
            if not ks:
                ok = False;txt.append(f'{n} sets: no rows');continue
            d = collections.defaultdict(list)
            for k in ks:
                d[k[0]].append(a[k]['t'] - b[k]['t'])
            W = sorted(d);m = float(np.mean([y for w in W for y in d[w]]))
            bs = [np.mean(np.concatenate([d[w] for w in g.choice(W, len(W))])) for _ in range(2000)]
            lo, hi = np.percentile(bs, [2.5, 97.5]);fv, f0 = sum(not a[k]['ok'] for k in ks), sum(not b[k]['ok'] for k in ks)
            ok &= m <= -30. and hi < 0. and fv <= f0 + .01 * len(ks)
            txt.append(f'{n} sets {m:+.1f} s [{lo:+.1f}, {hi:+.1f}], failures {fv} vs {f0} of {len(ks)}')
        print(f'  {v} {VARIANTS[v]}: {"PASS" if ok else "fail"}; ' + '; '.join(txt))
        if ok:
            passing.append((sum(np.mean([a_['t'] for a_ in by[(n, v)].values()]) for n in MULTI[sy]), v))
    print(f'  G1: {"PASS, stabilised pi_1 = " + min(passing)[1] if passing else "FAIL (no variant passes)"}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('run', 'report'));ap.add_argument('files', nargs='*')
    ap.add_argument('--sets', default='2,3');ap.add_argument('--radios', default='1,2,3,inf');ap.add_argument('--reps', default='0,1,2')
    ap.add_argument('--variants', default=','.join(VARIANTS));ap.add_argument('--worlds', default='0:96')
    ap.add_argument('--procs', type=int, default=4);ap.add_argument('--out', default=None)
    a = ap.parse_args()
    run(a) if a.cmd == 'run' else (report(a.files), gate(a.files))
