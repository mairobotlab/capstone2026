"""v2 single test (V2_DESIGN_KO.md 5, 7.7; pre-registration V2_LOG_KO.md 19): arms on dev or test worlds, the per-condition
selected rule named from the dev map, and the hypotheses' statistics. Run from research/fastsim_v2 with venv-learn and
FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  test_v2.py name   --system mascot|sbot           the dev map's per-condition selected rule -> results/v2/{,sbot_}named.json
  test_v2.py run    --system S --split dev|test [--procs N] [--arms A,B] [--worlds lo:hi] [--sets 1,2]
  test_v2.py report --system S --split dev|test [--rows FILE] [--boot 10000]
  test_v2.py selftest                              (the statistics on made-up rows with known answers)
Arms: dev_map's (comparison rules, K2, H1 arms, fixed arms) and the learned ones -- L<r> = the three decisions learned
(replicate r: composition head runs/v2_comp_s<r>/head_60.pt, exploration and allocation the mean of the fits f0-f2),
G<r> = the composition head only (B0's exploration and allocation). s-bot's from research/sbot_v2/runs. 'L' in the report
= the mission-wise mean of L0-L2 (design 5 H2), likewise 'G'.
--split test reads layouts/v2_test_* and only when V2_FINAL_TEST=1 and every file of the freeze list
(results/v2/{,sbot_}freeze.sha256) matches (checks/freeze_v2.sh)."""
import argparse
import collections
import hashlib
import json
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, str(Path(__file__).parent))
import dev_map as D  # noqa: E402
import head_train  # noqa: E402
import joint_rpi as J  # noqa: E402
import k2v2  # noqa: E402
import planned  # noqa: E402
import worlds  # noqa: E402
from sim import load_layouts  # noqa: E402

INF = float('inf')
OUT = Path('results/v2')
LEARNED = tuple(f'{k}{r}' for k in 'LG' for r in range(3))


def runs_dir(sy):
    return Path('runs') if sy == 'mascot' else Path('../sbot_v2/runs')


def learned_spec(sy, arm):
    """(composition head, exploration fits, allocation fits) of a learned arm; G: no exploration or allocation."""
    R = runs_dir(sy);r = int(arm[1])
    comp = str(R / f'v2_comp_s{r}/head_60.pt')
    ex = ','.join(str(R / f'v2_explore_r{r}_f{f}/explore.pt') for f in range(3))
    al = ','.join(str(R / f'v2_alloc_r{r}_f{f}/alloc.pt') for f in range(3))
    return (comp, ex, al) if arm[0] == 'L' else (comp, '', '')


def layouts(sets, split):
    return load_layouts(f'layouts/v2_{split}_{sets}set.json')


def freeze_ok(sy):
    f = OUT / f'{k2v2.prefix(sy)}freeze.sha256'
    if os.environ.get('V2_FINAL_TEST') != '1' or not f.exists():
        return False, 'V2_FINAL_TEST=1 and a freeze list are needed for the test worlds'
    bad = [p for h, p in (L.split(maxsplit=1) for L in f.read_text().splitlines() if L.strip())
           if not Path(p).exists() or hashlib.sha256(Path(p).read_bytes()).hexdigest() != h]
    return not bad, f'freeze check: {len(bad)} files differ {bad[:5]}'


class Rec:
    """A learned arm's composition chooser, recorded (V2_LOG_KO.md 21; analysis only, the answers unchanged -- checked
    bit for bit on dev): per call [t, unit, now, options, answer, events (named, delivered, goal known, redock), the
    unit's seen share]."""
    def __init__(self, ch):
        self.ch, self.log = ch, []

    def __getattr__(self, k):               # (event, fixed, ...: the chooser's own)
        if k.startswith('__') or k == 'ch':
            raise AttributeError(k)
        return getattr(self.ch, k)

    def __call__(self, env, uid, now, opts):
        w = self.ch(env, uid, now, opts)
        self.log.append([round(env.t, 1), uid, now, list(opts), w, list(planned.events(env, uid)), round(env.seen_share(uid), 3)])
        return w


def one(a):
    sy, split, sets, li, s, r, arm, par = a
    lay = layouts(sets, split)[li];mk, Pol, H = k2v2.system(sy)
    env = mk(lay, head_train.env_seed(lay, s), r, horizon=H);rec = None
    if arm in LEARNED:
        b = J.base(*learned_spec(sy, arm), sets);rec = Rec(b['chooser'])
        pol = Pol(rec if os.environ.get('V2_NO_REC') != '1' else b['chooser'], b['explorer'], None, b['allocator'])
    else:
        pol = Pol(D.chooser(sy, arm, par))
    t = head_train.play(env, pol)
    return dict(system=sy, split=split, sets=sets, li=li, s=s, r=r, arm=arm, par=par, ok=env.success, t=t, end=env.t,
                why=None if env.success else (env.stuck or ('horizon' if env.t >= env.H else 'other')), stratum=lay['v2']['stratum'],
                **({'comp': rec.log} if rec is not None and os.environ.get('V2_NO_REC') != '1' else {}))


def rows_path(sy, split):
    return OUT / f'{split}_map_{sy}.jsonl' if split == 'test' else OUT / f'dev_map_{sy}.jsonl'


def run(a):
    sy = a.system
    if a.split == 'test':
        ok, msg = freeze_ok(sy);print(msg, flush=True)
        if not ok:
            sys.exit('refused: ' + msg)
    out = Path(a.out or rows_path(sy, a.split));lo, hi = map(int, a.worlds.split(':'))
    pre = k2v2.prefix(sy);sel = {f: json.loads((OUT / f'{pre}{n}_selected.json').read_text()) for f, n in (('K2', 'k2'), ('H1apart', 'apart'))}
    want = a.arms.split(',') if a.arms else list(D.arms(sy)) + list(LEARNED)
    assert set(want) <= set(D.arms(sy)) | set(LEARNED), f'unknown arms {set(want) - set(D.arms(sy)) - set(LEARNED)}'
    for arm in (w for w in want if w in LEARNED):
        for f in ','.join(learned_spec(sy, arm)).split(','):
            assert not f or Path(f).exists(), f'{arm}: no {f}'
    jobs = []
    for sets in ([int(x) for x in a.sets.split(',')] if a.sets else D.SETS[sy]):
        n = len(layouts(sets, a.split))
        for r in k2v2.RADIOS[sets]:
            for arm in want:
                par = list(sel[arm][f'{sets},{r:g}']) if arm in sel else None
                jobs += [(sy, a.split, sets, li, s, r, arm, par) for li in range(lo, min(hi, n)) for s in (0, 1)]
    done = {D.key(x) for x in D.load(out)}
    todo = sorted((j for j in jobs if D.key(dict(zip(('system', 'split', 'sets', 'li', 's', 'r', 'arm', 'par'), j))) not in done),
                  key=lambda j: (j[2], j[5], j[3], j[4], j[6]))
    print(f'{sy} {a.split}: {len(jobs)} missions, {len(jobs) - len(todo)} in {out}, running {len(todo)}', flush=True)
    k2v2.system(sy);D.registry(sy)
    with Pool(a.procs, maxtasksperchild=50) as p, open(out, 'a') as f:
        for i, x in enumerate(p.imap_unordered(one, todo, chunksize=1)):
            f.write(json.dumps(x) + '\n');f.flush()
            if (i + 1) % 200 == 0:
                print(f'  {i + 1}/{len(todo)}', flush=True)


# ---------------------------------------------------------------- statistics
def gnr(x):
    return not x['ok'] and (x['why'] or '').startswith('goal not reachable')


def table(R, sy):
    """{(sets, radio): {arm: {(li, s): row}}} with the latest K2 / H1apart parameters per condition and L, G = the
    mission-wise mean of their replicates (on missions all three have; goal not reachable if any replicate is)."""
    out = collections.defaultdict(lambda: collections.defaultdict(dict))
    last = {}
    for x in R:
        last[(x['sets'], x['r'], x['arm'])] = x['par']
    for x in R:
        if x['par'] == last[(x['sets'], x['r'], x['arm'])]:
            out[(x['sets'], x['r'])][x['arm']][(x['li'], x['s'])] = x
    for c, by in out.items():
        for k in 'LG':
            reps = [by[f'{k}{r}'] for r in range(3) if f'{k}{r}' in by]
            if len(reps) == 3:
                ms = set.intersection(*(set(b) for b in reps))
                by[k] = {m: dict(reps[0][m], arm=k, t=float(np.mean([b[m]['t'] for b in reps])), ok=all(b[m]['ok'] for b in reps),
                                 why=next((b[m]['why'] for b in reps if gnr(b[m])), None) or next((b[m]['why'] for b in reps if not b[m]['ok']), None))
                         for m in ms}
    return out


def cell_means(by, A, excl, worlds_w=None):
    """{stratum: {arm: mean t}} on the missions every arm of A has (excl: goal not reachable for any arm of A left out);
    worlds_w: {li: weight} (a bootstrap resample: a world drawn k times counts k times)."""
    ms = set.intersection(*(set(by[a]) for a in A))
    if excl:
        ms = {m for m in ms if not any(gnr(by[a][m]) for a in A)}
    out = {}
    for st in range(worlds.STRATA):
        M = [m for m in ms if by[A[0]][m]['stratum'] == st]
        w = np.array([1. if worlds_w is None else worlds_w.get(m[0], 0) for m in M])
        if M and w.sum() > 0:
            out[st] = {a: float(np.dot(w, [by[a][m]['t'] for m in M]) / w.sum()) for a in A}
    return out


def h2_stat(tab, sets, conds, Cc, sel, arm, excl, ww=None):
    """max over (condition, stratum) of arm's excess over the fastest candidate minus the same for the condition's
    selected rule; both on one basis per condition (the candidates and arm)."""
    ea, es = [], []
    for c in conds:
        by = tab[c];A = [a for a in Cc if a in by] + [arm]
        m = cell_means(by, A, excl, ww)
        for st, v in m.items():
            best = min(v[a] for a in A if a != arm)
            ea.append(v[arm] - best);es.append(v[sel[f'{c[0]},{c[1]:g}']] - best)
    return max(ea) - max(es), max(ea), max(es)


def h1_stat(tab, conds, other, excl, ww=None):
    """mean over (condition, stratum) cells of mean(H1split) - mean(other), on missions the three H1 arms have."""
    d = []
    for c in conds:
        m = cell_means(tab[c], ['H1split', 'H1none', 'H1apart'], excl, ww)
        d += [v['H1split'] - v[other] for v in m.values()]
    return float(np.mean(d))


def boot(fn, tab, sets, conds, B, seed=0):
    """fn(ww) on B world resamples drawn within strata (each stratum keeps its count of worlds)."""
    by = next(iter(tab[conds[0]].values()))
    st = collections.defaultdict(set)
    for (li, s), x in by.items():
        st[x['stratum']].add(li)
    st = {k: sorted(v) for k, v in st.items()};g = np.random.default_rng(seed);out = []
    for _ in range(B):
        ww = collections.Counter()
        for v in st.values():
            ww.update(g.choice(v, len(v)).tolist())
        out.append(fn(dict(ww)))
    return np.array(out)


def holm(ps, alpha=.05):
    order = sorted(range(len(ps)), key=lambda i: ps[i]);out = [False] * len(ps)
    for k, i in enumerate(order):
        if ps[i] > alpha / (len(ps) - k):
            break
        out[i] = True
    return out


def report(a):
    sy, B = a.system, a.boot
    R = D.load(a.rows or rows_path(sy, a.split))
    R = [x for x in R if x.get('split', 'dev') == a.split]
    tab = table(R, sy);Cc = list(D.cands(sy))
    sel = json.loads(Path(a.named or OUT / f'{k2v2.prefix(sy)}named.json').read_text())
    print(f'{sy} {a.split}: {len(R)} rows; selected rules (dev) {sel}')
    for excl, mode in ((True, 'goal not reachable left out, paired'), (False, 'sensitivity: counted as failures')):
        print(f'\n##### {mode}')
        res = []
        for sets in D.SETS[sy]:
            conds = [c for c in sorted(tab) if c[0] == sets and (c[1] != INF or sets == 1)]
            if not conds or not all('L' in tab[c] for c in conds):
                continue
            est, el, es = h2_stat(tab, sets, conds, Cc, sel, 'L', excl)
            bs = boot(lambda ww: h2_stat(tab, sets, conds, Cc, sel, 'L', excl, ww)[0], tab, sets, conds, B)
            p = float((bs >= 0).mean());res.append((sets, est, p, el, es, np.percentile(bs, [2.5, 97.5])))
            reps = ', '.join(f'L{r} {h2_stat(tab, sets, conds, Cc, sel, f"L{r}", excl)[0]:+.0f}' for r in range(3) if all(f'L{r}' in tab[c] for c in conds))
            g = f'; G {h2_stat(tab, sets, conds, Cc, sel, "G", excl)[0]:+.0f}' if all('G' in tab[c] for c in conds) else ''
            print(f'  H2/H3 {sets} set(s): max excess learned {el:.0f} s, selected rule {es:.0f} s, difference {est:+.0f} s '
                  f'[{bs.mean():+.0f}; 95 % {res[-1][5][0]:+.0f}, {res[-1][5][1]:+.0f}], p(one-sided) {p:.4f} ({reps}{g})')
        if sy == 'mascot':
            ok = holm([r[2] for r in res])
            print('  H2 Holm (sets ' + ', '.join(str(r[0]) for r in res) + '): ' + ', '.join(f'{r[0]} set(s) {"PASS" if o else "fail"}' for r, o in zip(res, ok)))
        else:
            print('  H3 (two sets, one test at 5 %): ' + ', '.join(f'{r[0]} set(s) p {r[2]:.4f} {"PASS" if r[2] < .05 else "fail"}' + (' (reported)' if r[0] == 1 else '') for r in res))
        if all('H1split' in tab[c] for c in tab):
            h1 = []
            for sets in D.SETS[sy]:
                conds = [c for c in sorted(tab) if c[0] == sets and (c[1] != INF or sets == 1)]
                for other in ('H1none', 'H1apart') if conds else ():
                    est = h1_stat(tab, conds, other, excl)
                    bs = boot(lambda ww: h1_stat(tab, conds, other, excl, ww), tab, sets, conds, B)
                    h1.append((sets, other, est, float((bs >= 0).mean()), np.percentile(bs, [2.5, 97.5])))
            ok = holm([x[3] for x in h1])
            for (sets, other, est, p, ci), o in zip(h1, ok):
                print(f'  H1 {sets} set(s) split - {other[2:]}: {est:+.0f} s [95 % {ci[0]:+.0f}, {ci[1]:+.0f}], p {p:.4f} -> {"PASS" if o else "fail"} (Holm of {len(h1)})')
            for c in sorted(tab):                # (design 5 H1: where all apart is significantly faster, H1 fails there)
                if 'H1apart' in tab[c] and (c[1] != INF or c[0] == 1):
                    bs = boot(lambda ww: h1_stat(tab, [c], 'H1apart', excl, ww), tab, c[0], [c], B)
                    if (bs <= 0).mean() < .05:
                        print(f'  H1 condition {c[0]} set(s) radio {c[1]:g}: all apart significantly faster '
                              f'(split - apart {h1_stat(tab, [c], "H1apart", excl):+.0f} s, p {(bs <= 0).mean():.4f}) -> H1 fails there')


def name(a):
    """The per-condition selected rule from the dev map (goal not reachable left out, paired; dev_map.report's rule)."""
    sy = a.system;R = D.load(a.rows or rows_path(sy, 'dev'));tab = table(R, sy);Cc = list(D.cands(sy));out = {}
    for c, by in sorted(tab.items()):
        cc = [x for x in Cc if x in by];mm, exc = D.excess(by, cc, cc, True);s, gap = D.select_rule(mm, exc, cc)
        out[f'{c[0]},{c[1]:g}'] = s
        print(f'{sy} {c[0]} set(s) radio {c[1]:g}: {s} (largest excess {gap[s]:.0f} s); next ' +
              ', '.join(f'{x} {gap[x]:.0f}' for x in sorted(cc, key=gap.get) if x != s)[:160])
    Path(a.named or OUT / f'{k2v2.prefix(sy)}named.json').write_text(json.dumps(out, indent=1))


def selftest():
    """Known answers: two strata x 4 worlds, one condition; rules P0, S1; the learned replicates."""
    R = []
    T = {'P0': [100, 100, 100, 100, 300, 300, 300, 300], 'S1': [200, 200, 200, 200, 200, 200, 200, 200],
         'L0': [150] * 8, 'L1': [150] * 8, 'L2': [150] * 8, 'H1split': [100] * 8, 'H1none': [130] * 8, 'H1apart': [90] * 4 + [150] * 4}
    for arm, ts in T.items():
        for li, t in enumerate(ts):
            for s in (0, 1):
                R.append(dict(sets=1, r=INF, arm=arm, par=None, li=li, s=s, ok=True, t=t, why=None, stratum=li // 4))
    tab = table(R, 'mascot');c = [(1, INF)]
    # excess: stratum 0 best 100 (P0) -> L 50, S1 100; stratum 1 best 200 (S1) -> L -50, P0 100. max L 50.
    assert h2_stat(tab, 1, c, ['P0', 'S1'], {'1,inf': 'S1'}, 'L', True) == (50 - 100, 50, 100)
    assert h2_stat(tab, 1, c, ['P0', 'S1'], {'1,inf': 'P0'}, 'L', True) == (50 - 100, 50, 100)
    assert h1_stat(tab, c, 'H1none', True) == -30 and h1_stat(tab, c, 'H1apart', True) == (10 - 50) / 2
    ww = {0: 4, 4: 4}                                         # (a resample of worlds 0 and 4 only: same means)
    assert h2_stat(tab, 1, c, ['P0', 'S1'], {'1,inf': 'S1'}, 'L', True, ww)[0] == -50
    bs = boot(lambda w: h2_stat(tab, 1, c, ['P0', 'S1'], {'1,inf': 'S1'}, 'L', True, w)[0], tab, 1, c, 50)
    assert (bs == -50).all(), bs                              # (worlds within a stratum are alike here)
    assert holm([.01, .02, .04]) == [True, True, True] and holm([.01, .03, .04]) == [True, False, False]
    R2 = [dict(x, ok=False, why='goal not reachable (x)', t=4800) if (x['arm'], x['li']) == ('L1', 0) else x for x in R]
    tab2 = table(R2, 'mascot')                                # (L gnr on world 0: left out for all arms there)
    assert gnr(tab2[(1, INF)]['L'][(0, 0)]) and len(cell_means(tab2[(1, INF)], ['P0', 'L'], True)) == 2
    print('test_v2 selftest: pass')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('mode', choices=('name', 'run', 'report', 'selftest'))
    ap.add_argument('--system', choices=('mascot', 'sbot'), default='mascot');ap.add_argument('--split', choices=('dev', 'test'), default='dev')
    ap.add_argument('--procs', type=int, default=4);ap.add_argument('--arms', default=None);ap.add_argument('--worlds', default='0:192')
    ap.add_argument('--sets', default=None);ap.add_argument('--out', default=None);ap.add_argument('--rows', default=None)
    ap.add_argument('--boot', type=int, default=10000);ap.add_argument('--named', default=None)   # (name's output / report's input)
    a = ap.parse_args()
    {'name': name, 'run': run, 'report': report, 'selftest': lambda a: selftest()}[a.mode](a)
