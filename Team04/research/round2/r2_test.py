"""Round 2, step 4 (ROUND2_PLAN.md 8; pre-registration ROUND2_PREREG.md) and the fast simulator's side of step 5 (8b).
The v3 test's own mission runner and statistics (test_v3 / checks/test_v2, unchanged files), with in memory only:
the round-2 test worlds, the round-2 arms, and the round-2 freeze list. Arms (each over replicates 0-2):
  L0-L2   v3's learned policy as tested
  RI RQ RP RK RS   the round-2 heads of ROUND2_PLAN.md 6 (runs/r2_<I|Q|P|K|S<Vk>>_s<r>/head_60.pt) with replicate r's v3
          exploration and allocation fits and carry guard; RS deployed with its damping Vk
  RV      v3's heads with the stabilised damping Vk and no training (only if G1 passed)
  every rule of the v3 test (dev_map's arms), for the H2 statistic
Run from research/fastsim_v2 (run_round2.sh sets everything):
  worlds                              layouts/r2_test_<n>set.json, n = 1, 2, 3 (both systems use them)
  freeze --system S [--stabilised Vk] results/r2/<p>families.json and results/r2/<p>freeze.sha256 (never overwritten)
  run    --system S [--procs P]       needs R2_FINAL_TEST=1 and an intact freeze list -> results/r2/test_map_S.jsonl
  report --system S [--boot 10000]    H4 (each trained family against RQ, Holm), H2 per family, means, mechanism
  mjpred --system S --winner RX [--procs P]   the fast simulator on the MuJoCo worlds (p9/worlds/v2mj_<n>set.json,
                                      unlimited radio, env seed 0): L0, named, RX0 -> results/r2/mj_fastpred_S.jsonl; then
                                      per set count the predictions and the video world (RX0's lower-median world)"""
import argparse
import collections
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('cmd', choices=('worlds', 'freeze', 'run', 'report', 'mjpred'));ap.add_argument('--system', choices=('mascot', 'sbot'), default='mascot')
ap.add_argument('--stabilised', default=None);ap.add_argument('--procs', type=int, default=8);ap.add_argument('--boot', type=int, default=10000)
ap.add_argument('--worlds', default='0:192');ap.add_argument('--winner', default=None);ap.add_argument('--split', default='test')
ap.add_argument('--sets', default=None);ap.add_argument('--arms', default=None)
A = ap.parse_args()
os.environ['R2_SYSTEM'] = A.system
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r2lib as L  # noqa: E402

V, T, D = L.V, L.V.T, L.V.D
INF, SY = float('inf'), A.system
PRE = '' if SY == 'mascot' else 'sbot_'
OUT = Path(os.environ.get('R2_OUT', 'results/r2'))          # (R2_OUT, R2_CKPT_ROOT: other folders, for testing this file)
FAMS = ('RI', 'RQ', 'RP', 'RK', 'RS', 'RV')
MULTI = {'mascot': (2, 3), 'sbot': (2,)}
FILES = dict(test='layouts/r2_test_{n}set.json', dev='layouts/v2_dev_{n}set.json', mj='p9/worlds/v2mj_{n}set.json')


def ckpt(fam, r, vk=None):
    """A round-2 composition head (runs/ of the system)."""
    return Path(os.environ.get('R2_CKPT_ROOT', T.runs_dir(SY))) / f'r2_{fam[1] if fam != "RS" else "S" + vk}_s{r}/head_60.pt'


def families():
    f = OUT / f'{PRE}families.json'
    return json.loads(f.read_text()) if f.exists() else dict(families=[], stabilised=None)


def spec(sy, arm):
    """test_v2.learned_spec for every arm here: (composition head, exploration fits, allocation fits)."""
    if arm[0] in 'LG':
        return V.v3_spec(sy, arm)
    fam, r = arm[:2], int(arm[2]);_, ex, al = V.v3_spec(sy, f'L{r}');vk = families()['stabilised']
    comp = V.v3_spec(sy, f'L{r}')[0] if fam == 'RV' else str(ckpt(fam, r, vk))
    return comp, ex, al


_VK = [None]


def base(comp, ex, al, sets=None):
    """test_v3.guarded_base, and the damped chooser when the mission's arm is RS or RV."""
    b = V.guarded_base(comp, ex, al, sets)
    if _VK[0] is not None:
        b['chooser'] = L.Damped(b['chooser'].head, *L.VARIANTS[_VK[0]])
    return b


def setup():
    """The v3 test's settings, then the round-2 ones (in memory; set before the pool: forked workers inherit them)."""
    V.v3()
    fam = families();arms = [f'{k}{r}' for k in fam['families'] for r in range(3)]
    T.LEARNED = tuple(f'L{r}' for r in range(3)) + tuple(arms)
    T.learned_spec, T.J.base = spec, base
    T.layouts = lambda sets, split: V.load_layouts(FILES[split].format(n=sets))
    T.freeze_ok = freeze_ok
    _ONE[0], _VKS[0] = T.one, fam['stabilised']
    T.one = one_r2                                  # (module level: the pool sends it to the workers by name)
    return arms


_ONE, _VKS = [None], [None]


def one_r2(a):
    """test_v3's mission (one_counted), the RS and RV arms with the stabilised damping."""
    _VK[0] = _VKS[0] if a[6][:2] in ('RS', 'RV') else None
    try:
        return _ONE[0](a)
    finally:
        _VK[0] = None


def freeze_list():
    """The files the test depends on, relative to research/fastsim_v2: v3's freeze list, round 2's code and
    pre-registration, the round-2 checkpoints, the test worlds and the families file."""
    v3 = [x.split(maxsplit=1)[1] for x in (Path('results/v3') / f'{PRE}freeze.sha256').read_text().splitlines() if x.strip()]
    fam = families();r2 = [str(ckpt(k, r, fam['stabilised'])) for k in fam['families'] if k != 'RV' for r in range(3)]
    return v3 + sorted(f'../round2/{p.name}' for p in Path('../round2').glob('*.py')) + ['../round2/ROUND2_PREREG.md'] + r2 + \
        [FILES['test'].format(n=n) for n in D.SETS[SY]] + [str(OUT / f'{PRE}families.json')]


def freeze_ok(sy):
    f = OUT / f'{PRE}freeze.sha256'
    if os.environ.get('R2_FINAL_TEST') != '1' or not f.exists():
        return False, 'R2_FINAL_TEST=1 and a round-2 freeze list (results/r2) are needed for the test worlds'
    bad = [p for h, p in (x.split(maxsplit=1) for x in f.read_text().splitlines() if x.strip())
           if not Path(p).exists() or hashlib.sha256(Path(p).read_bytes()).hexdigest() != h]
    return not bad, f'round-2 freeze check: {len(bad)} files differ {bad[:5]}'


def cmd_worlds():
    for n in (1, 2, 3):
        out = Path(FILES['test'].format(n=n))
        if out.exists():
            print(f'{out} exists');continue
        subprocess.run([sys.executable, '-B', 'worlds.py', '--v2', '--split', 'test', '--sets', str(n), '--n', '192', '--offset', '384',
                        '--procs', str(A.procs), '--out', str(out)], check=True)


def cmd_freeze():
    OUT.mkdir(parents=True, exist_ok=True);f = OUT / f'{PRE}freeze.sha256';ff = OUT / f'{PRE}families.json'
    if f.exists() or ff.exists():
        sys.exit(f'{f} or {ff} exists: not overwritten')
    assert A.stabilised is None or A.stabilised in L.VARIANTS, A.stabilised
    found = [k for k in FAMS[:5] if all(ckpt(k, r, A.stabilised).exists() for r in range(3))]
    fams = found + (['RV'] if A.stabilised else [])
    assert 'RQ' in fams or not found, 'a trained family needs its control RQ'
    assert Path('../round2/ROUND2_PREREG.md').exists() and all(Path(FILES['test'].format(n=n)).exists() for n in D.SETS[SY]), 'prereg or worlds missing'
    ff.write_text(json.dumps(dict(families=fams, stabilised=A.stabilised), indent=1))
    lines = [f'{hashlib.sha256(Path(p).read_bytes()).hexdigest()}  {p}' for p in freeze_list()]
    f.write_text('\n'.join(lines) + '\n')
    print(f'{ff}: {fams}; {f}: {len(lines)} files, list sha256 {hashlib.sha256(f.read_bytes()).hexdigest()[:16]}')


def cmd_run():
    arms = setup();A.out = str(OUT / f'test_map_{SY}.jsonl') if A.split == 'test' else str(OUT / f'dev_check_{SY}.jsonl')
    A.arms = A.arms or ','.join(list(D.arms(SY)) + [f'L{r}' for r in range(3)] + arms);OUT.mkdir(parents=True, exist_ok=True)
    T.run(A)


def family_rows(tab, keys):
    """test_v2.table's mission-wise mean over the three replicates, for the round-2 families."""
    for c, by in tab.items():
        for k in keys:
            reps = [by[f'{k}{r}'] for r in range(3) if f'{k}{r}' in by]
            if len(reps) == 3:
                ms = set.intersection(*(set(b) for b in reps))
                by[k] = {m: dict(reps[0][m], arm=k, t=float(np.mean([b[m]['t'] for b in reps])), ok=all(b[m]['ok'] for b in reps),
                                 why=next((b[m]['why'] for b in reps if T.gnr(b[m])), None) or next((b[m]['why'] for b in reps if not b[m]['ok']), None))
                         for m in ms}


def diff_stat(tab, conds, a, b, excl, ww=None):
    """Mean over (condition, stratum) cells of mean(a) - mean(b) (test_v2.h1_stat's form)."""
    d = [v[a] - v[b] for c in conds for v in T.cell_means(tab[c], [a, b], excl, ww).values()]
    return float(np.mean(d))


def boot_multi(fn, tab, conds_by_sets, B, seed=0):
    """fn({sets: ww}) on B resamples of the worlds within strata, each team size its own worlds (test_v2.boot's draw)."""
    g = np.random.default_rng(seed);strata = {}
    for n, conds in conds_by_sets.items():
        st = collections.defaultdict(set)
        for (li, s), x in next(iter(tab[conds[0]].values())).items():
            st[x['stratum']].add(li)
        strata[n] = {k: sorted(v) for k, v in st.items()}
    out = []
    for _ in range(B):
        ww = {}
        for n, st in strata.items():
            c = collections.Counter()
            for v in st.values():
                c.update(g.choice(v, len(v)).tolist())
            ww[n] = dict(c)
        out.append(fn(ww))
    return np.array(out)


def cmd_report():
    setup();fam = families();rows = D.load(OUT / f'test_map_{SY}.jsonl' if A.split == 'test' else OUT / f'dev_check_{SY}.jsonl')
    tab = T.table(rows, SY);family_rows(tab, fam['families']);sel = json.loads((Path('results/v3') / f'{PRE}named.json').read_text())
    Cc = list(D.cands(SY));trained = [k for k in fam['families'] if k not in ('RQ', 'RV')]
    print(f'{SY} round 2 {A.split}: {len(rows)} rows; families {fam["families"]} (stabilised {fam["stabilised"]}); selected rules {sel}')
    main = lambda n: [c for c in sorted(tab) if c[0] == n and c[1] != INF and all(k in tab[c] for k in ['L'] + fam['families'])]
    for excl, mode in ((True, 'goal not reachable left out, paired'), (False, 'sensitivity: counted as failures')):
        print(f'\n##### H4, multi-set team sizes {MULTI[SY]}, radios 1-3 m; {mode}')
        cb = {n: main(n) for n in MULTI[SY] if main(n)};ps = []
        for k in trained:
            if not cb or 'RQ' not in fam['families']:
                break
            f = lambda ww: float(np.mean([diff_stat(tab, cb[n], k, 'RQ', excl, None if ww is None else ww[n]) for n in cb]))
            est, bs = f(None), boot_multi(f, tab, cb, A.boot);ps.append((k, est, float((bs >= 0).mean()), np.percentile(bs, [2.5, 97.5])))
        for (k, est, p, ci), ok in zip(ps, T.holm([x[2] for x in ps]) if ps else []):
            print(f'  H4 {k} - RQ: {est:+.1f} s [95 % {ci[0]:+.1f}, {ci[1]:+.1f}], p(one-sided) {p:.4f} -> {"PASS" if ok else "fail"} (Holm of {len(ps)})')
        for k in [x for x in fam['families'] if x != 'RQ']:
            for n in cb:
                print(f'  {k} - L (v3), {n} sets: {diff_stat(tab, cb[n], k, "L", excl):+.1f} s; {k} - RQ {diff_stat(tab, cb[n], k, "RQ", excl):+.1f} s'
                      if 'RQ' in fam['families'] else f'  {k} - L (v3), {n} sets: {diff_stat(tab, cb[n], k, "L", excl):+.1f} s')
        for what, conds_of in (('1-3 m', main), ('unlimited', lambda n: [c for c in sorted(tab) if c[0] == n and c[1] == INF])):
            print(f'\n##### H2 (worst-cell excess over the dev-selected rule), radios {what}; {mode}')
            for n in D.SETS[SY]:
                conds = conds_of(n)
                for k in ['L'] + fam['families']:
                    if conds and all(k in tab[c] for c in conds):
                        est, el, es = T.h2_stat(tab, n, conds, Cc, sel, k, excl)
                        bs = T.boot(lambda ww: T.h2_stat(tab, n, conds, Cc, sel, k, excl, ww)[0], tab, n, conds, A.boot)
                        print(f'  {n} set(s) {k:2s}: max excess {el:5.0f} s, rule {es:5.0f} s, difference {est:+5.0f} s '
                              f'[95 % {np.percentile(bs, 2.5):+.0f}, {np.percentile(bs, 97.5):+.0f}], p(one-sided) {(bs >= 0).mean():.4f}')
    print('\n##### mean time (s) and failures per team size and radio; composition changes per mission (learned arms)')
    for c in sorted(tab):
        by = tab[c];parts = []
        for k in ['L'] + fam['families']:
            if k in by:
                ch = [np.mean([sum(x[4] != x[2] for x in by[f'{k}{r}'][m].get('comp', [])) for r in range(3)]) for m in by[k]] if k != 'L' else \
                     [np.mean([sum(x[4] != x[2] for x in by[f'L{r}'][m].get('comp', [])) for r in range(3)]) for m in by[k]]
                parts.append(f'{k} {np.mean([x["t"] for x in by[k].values()]):.0f} ({sum(not x["ok"] for x in by[k].values())} failed, '
                             f'{np.mean(ch):.1f} changes)')
        print(f'  {c[0]} set(s) radio {c[1]:g}: ' + '; '.join(parts))


def cmd_mjpred():
    """As v3/mj/mascot/fast_pred_v3.py for round 2's winner: the MuJoCo worlds in the fast simulator."""
    arms = setup();assert A.winner and f'{A.winner}0' in arms, f'--winner must be a frozen family, one of {sorted({a[:2] for a in arms})}'
    sel = json.loads((Path('results/v3') / f'{PRE}named.json').read_text())
    pars = {f: json.loads((Path('results/v3') / f'{PRE}{n}_selected.json').read_text()) for f, n in (('K2', 'k2'), ('H1apart', 'apart'))}
    out = OUT / f'mj_fastpred_{SY}.jsonl';done = {(x['sets'], x['li'], x['mj_arm']) for x in D.load(out)} if out.exists() else set()
    jobs = []
    for n in ([int(x) for x in A.sets.split(',')] if A.sets else D.SETS[SY]):
        for li in range(len(T.layouts(n, 'mj'))):
            for mj_arm in ('L0', 'named', f'{A.winner}0'):
                arm = sel[f'{n},inf'] if mj_arm == 'named' else mj_arm
                par = list(pars[arm][f'{n},inf']) if arm in pars else None
                if (n, li, mj_arm) not in done:
                    jobs.append(((SY, 'mj', n, li, 0, INF, arm, par), mj_arm))
    from multiprocessing import Pool
    T.k2v2.system(SY);D.registry(SY)
    with Pool(A.procs) as p, out.open('a') as f:
        for x, (_, mj_arm) in zip(p.imap(T.one, [j for j, _ in jobs]), jobs):
            x['mj_arm'] = mj_arm;x.pop('comp', None);f.write(json.dumps(x) + '\n');f.flush()
    R = collections.defaultdict(dict)
    for x in D.load(out):
        R[x['sets']][(x['li'], x['mj_arm'])] = x['t']
    w = f'{A.winner}0'
    for n in sorted(R):
        lis = sorted({li for li, _ in R[n]});t = lambda a: [R[n].get((li, a), np.nan) for li in lis]
        order = sorted(lis, key=lambda li: R[n].get((li, w), np.inf));vid = order[(len(order) - 1) // 2]
        print(f'{SY} {n} set(s), MuJoCo worlds {lis}: {w} {t(w)}, L0 {t("L0")}, named {t("named")}; predicted {w} - L0 '
              f'{np.nanmean(np.subtract(t(w), t("L0"))):+.0f} s, {w} - named {np.nanmean(np.subtract(t(w), t("named"))):+.0f} s; '
              f'video world li {vid} (the lower median of {w})')


{'worlds': cmd_worlds, 'freeze': cmd_freeze, 'run': cmd_run, 'report': cmd_report, 'mjpred': cmd_mjpred}[A.cmd]()
