"""v3 test (V3_DESIGN_KO.md): checks/test_v2.py's mission runner and statistics with the v3 differences set in memory only
(no v2 file changes):
  radios 1, 2, 3 m and unlimited for every set count (k2v2.RADIOS); the v3 models (runs/v3_*, ../sbot_v2/runs/v3_*);
  test worlds layouts/v3_test_<n>set.json (dev: v2's dev worlds); selections, rows and freeze list in results/v3;
  V3_FINAL_TEST=1 and an intact freeze list for the test worlds; the learned carry answers limited to the range of
  their training records (support.py, design 1.7; rows carry 'carry_beyond', how often the limit gave the rule's answer).
Statistics: test_v2's table, cell_means, h2_stat, h1_stat, boot, holm unchanged; the condition list is the only
parameter: main = 1, 2, 3 m for every set count (design 1.5); reported = unlimited, each set count alone. s-bot has one
and two sets (V2_LOG 30) and its H3 is H2's test over them (Holm over its two set counts).
Run from research/fastsim_v2 with venv-learn and FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  merge --system S        v2's selections + one set 1-3 m (results/v3/radio1) -> results/v3/{,sbot_}{k2_selected,
                          apart_selected,named}.json; v2's dev rows + radio1's rule rows -> results/v3/dev_map_S.jsonl
  run --system S --split dev|test [--arms A,B] [--procs 4] [--worlds 0:192]
  report --system S --split dev|test [--boot 10000]
  selftest                with v2's condition rule this module's statistics give checks/test_mascot_report.txt's
                          estimates on v2's test rows (fastsim_v2/results/v2)"""
import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks');sys.path.insert(0, '../v2_20261123/v3')
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402
import dev_map as D  # noqa: E402
from sim import load_layouts  # noqa: E402
import support as SUP  # noqa: E402

INF = float('inf')
V2, V3 = Path('results/v2'), Path('results/v3')
RADIOS = (1., 2., 3., INF)


def v3_spec(sy, arm):
    R = T.runs_dir(sy);r = int(arm[1])
    comp = str(R / f'v3_comp_s{r}/head_60.pt')
    ex = ','.join(str(R / f'v3_explore_r{r}_f{f}/explore.pt') for f in range(3))
    al = ','.join(str(R / f'v3_alloc_r{r}_f{f}/alloc.pt') for f in range(3))
    return (comp, ex, al) if arm[0] == 'L' else (comp, '', '')


def v3_layouts(sets, split):
    return load_layouts(f'layouts/{"v3" if split == "test" else "v2"}_{split}_{sets}set.json')


def v3_freeze_ok(sy):
    f = V3 / f'{k2v2.prefix(sy)}freeze.sha256'
    if os.environ.get('V3_FINAL_TEST') != '1' or not f.exists():
        return False, 'V3_FINAL_TEST=1 and a freeze list (results/v3) are needed for the test worlds'
    bad = [p for h, p in (L.split(maxsplit=1) for L in f.read_text().splitlines() if L.strip())
           if not Path(p).exists() or hashlib.sha256(Path(p).read_bytes()).hexdigest() != h]
    return not bad, f'freeze check: {len(bad)} files differ {bad[:5]}'


_BASE, _ONE, LAST = T.J.base, T.one, []


def guarded_base(comp, explore, alloc, sets=None):
    """joint_rpi.base with the carry answers limited to the records' range (support.py; design 1.7)."""
    b = _BASE(comp, explore, alloc, sets)
    if b['allocator'] is not None:
        b['allocator'] = SUP.CarrySupport(b['allocator'], SUP.bound(SUP.records_of(alloc)));LAST.append(b['allocator'])
    return b


def one_counted(a):
    """test_v2.one + how often the carry limit gave the rule's answer in that mission (carry_beyond)."""
    LAST.clear();x = _ONE(a)
    if LAST:
        x['carry_beyond'] = LAST[-1].beyond
    return x


def v3():
    """The v3 settings, in memory (also in forked workers: set before the pool)."""
    k2v2.RADIOS = {n: RADIOS for n in (1, 2, 3)}
    T.OUT = D.OUT = k2v2.OUT = V3
    T.learned_spec, T.layouts, T.freeze_ok = v3_spec, v3_layouts, v3_freeze_ok
    T.J.base, T.one = guarded_base, one_counted                  # (design 1.7: deployment only)


def main_conds(tab, sets):
    return [c for c in sorted(tab) if c[0] == sets and c[1] != INF]


def inf_conds(tab, sets):
    return [c for c in sorted(tab) if c[0] == sets and c[1] == INF]


def v2_conds(tab, sets):                     # (v2's rule, for the selftest)
    return [c for c in sorted(tab) if c[0] == sets and (c[1] != INF or sets == 1)]


def stats(tab, sy, conds_of, sel, B, excl, out=print):
    """test_v2.report's H2/H3 and H1 blocks with the condition list as a parameter; returns the estimates."""
    Cc = list(D.cands(sy));res = [];est_all = {}
    for sets in D.SETS[sy]:
        conds = conds_of(tab, sets)
        if not conds or not all('L' in tab[c] for c in conds):
            continue
        est, el, es = T.h2_stat(tab, sets, conds, Cc, sel, 'L', excl);est_all[('H2', sets)] = (est, el, es)
        bs = T.boot(lambda ww: T.h2_stat(tab, sets, conds, Cc, sel, 'L', excl, ww)[0], tab, sets, conds, B)
        p = float((bs >= 0).mean());ci = np.percentile(bs, [2.5, 97.5]);res.append((sets, p))
        reps = ', '.join(f'L{r} {T.h2_stat(tab, sets, conds, Cc, sel, f"L{r}", excl)[0]:+.0f}' for r in range(3) if all(f'L{r}' in tab[c] for c in conds))
        g = f'; G {T.h2_stat(tab, sets, conds, Cc, sel, "G", excl)[0]:+.0f}' if all('G' in tab[c] for c in conds) else ''
        out(f'  H2/H3 {sets} set(s) {[c[1] for c in conds]}: max excess learned {el:.0f} s, selected rule {es:.0f} s, difference {est:+.0f} s '
            f'[{bs.mean():+.0f}; 95 % {ci[0]:+.0f}, {ci[1]:+.0f}], p(one-sided) {p:.4f} ({reps}{g})')
    if res:                                  # (v3: H2 for MASCOT, H3 for s-bot, the same test)
        ok = T.holm([r[1] for r in res])
        out(f'  {"H2" if sy == "mascot" else "H3"} Holm (sets ' + ', '.join(str(r[0]) for r in res) + '): ' + ', '.join(f'{r[0]} set(s) {"PASS" if o else "fail"}' for r, o in zip(res, ok)))
    if all('H1split' in tab[c] for c in tab):
        h1 = []
        for sets in D.SETS[sy]:
            conds = conds_of(tab, sets)
            for other in ('H1none', 'H1apart') if conds else ():
                est = T.h1_stat(tab, conds, other, excl);est_all[('H1', sets, other)] = est
                bs = T.boot(lambda ww: T.h1_stat(tab, conds, other, excl, ww), tab, sets, conds, B)
                h1.append((sets, other, est, float((bs >= 0).mean()), np.percentile(bs, [2.5, 97.5])))
        ok = T.holm([x[3] for x in h1])
        for (sets, other, est, p, ci), o in zip(h1, ok):
            out(f'  H1 {sets} set(s) split - {other[2:]}: {est:+.0f} s [95 % {ci[0]:+.0f}, {ci[1]:+.0f}], p {p:.4f} -> {"PASS" if o else "fail"} (Holm of {len(h1)})')
        for sets in D.SETS[sy]:
            for c in conds_of(tab, sets):        # (design 5 H1: where all apart is significantly faster, H1 fails there)
                if 'H1apart' in tab[c]:
                    bs = T.boot(lambda ww: T.h1_stat(tab, [c], 'H1apart', excl, ww), tab, c[0], [c], B)
                    if (bs <= 0).mean() < .05:
                        out(f'  H1 condition {c[0]} set(s) radio {c[1]:g}: all apart significantly faster '
                            f'(split - apart {T.h1_stat(tab, [c], "H1apart", excl):+.0f} s, p {(bs <= 0).mean():.4f}) -> H1 fails there')
    return est_all


def report(a):
    sy = a.system;R = [x for x in D.load(T.rows_path(sy, a.split)) if x.get('split', 'dev') == a.split]
    tab = T.table(R, sy);sel = json.loads((V3 / f'{k2v2.prefix(sy)}named.json').read_text())
    print(f'{sy} v3 {a.split}: {len(R)} rows; selected rules (dev) {sel}')
    for conds_of, what in ((main_conds, 'MAIN: 1, 2, 3 m'), (inf_conds, 'REPORTED: unlimited')):
        for excl, mode in ((True, 'goal not reachable left out, paired'), (False, 'sensitivity: counted as failures')):
            print(f'\n##### {what}; {mode}')
            stats(tab, sy, conds_of, sel, a.boot, excl)


NEW = {'mascot': {(1, 1.), (1, 2.), (1, 3.)}, 'sbot': {(1, 1.), (1, 2.), (1, 3.)}}


def merge(a):
    """v2's selections and dev rows + the new conditions' (results/v3/radio1: one set 1-3 m); exactly the new conditions
    must come from there and none of them from v2."""
    sy = a.system;pre = k2v2.prefix(sy);V3.mkdir(parents=True, exist_ok=True);want = {f'{n},{r:g}' for n, r in NEW[sy]}
    for n in ('k2_selected', 'apart_selected', 'named'):
        d = json.loads((V2 / f'{pre}{n}.json').read_text());new = json.loads((V3 / 'radio1' / f'{pre}{n}.json').read_text())
        assert set(new) == want and not set(new) & set(d), (n, sorted(new), sorted(d))
        d.update(new);(V3 / f'{pre}{n}.json').write_text(json.dumps(d, indent=1))
        print(f'{pre}{n}: {len(d)} conditions', {k: d[k] for k in sorted(new)})
    rows = [x for x in D.load(V2 / f'dev_map_{sy}.jsonl') if x['arm'] not in T.LEARNED]
    new = [x for x in D.load(V3 / 'radio1' / f'dev_map_{sy}.jsonl') if x['arm'] not in T.LEARNED]
    assert {(x['sets'], x['r']) for x in new} == NEW[sy] and not {(x['sets'], x['r']) for x in rows} & NEW[sy]
    with open(V3 / f'dev_map_{sy}.jsonl', 'w') as f:
        for x in rows + new:
            f.write(json.dumps(x) + '\n')
    print(f'dev_map_{sy}: {len(rows)} v2 rule rows + {len(new)} rule rows of the new conditions')


def selftest():
    T.OUT = D.OUT = k2v2.OUT = V2
    R = [x for x in D.load(V2 / 'test_map_mascot.jsonl') if x.get('split', 'dev') == 'test']
    tab = T.table(R, 'mascot');sel = json.loads((V2 / 'named.json').read_text())
    e = stats(tab, 'mascot', v2_conds, sel, 20, True, out=lambda s: None)
    want = {('H2', 1): (-133, 52, 185), ('H2', 2): (122, 182, 61), ('H2', 3): (-22, 105, 127)}       # (checks/test_mascot_report.txt)
    for k, v in want.items():
        assert tuple(round(x) for x in e[k]) == v, (k, e[k], v)
    h1 = {(1, 'H1none'): -31, (1, 'H1apart'): -5, (2, 'H1none'): -85, (2, 'H1apart'): 12, (3, 'H1none'): -54, (3, 'H1apart'): 56}
    for (n, o), v in h1.items():
        assert round(e[('H1', n, o)]) == v, (n, o, e[('H1', n, o)], v)
    assert main_conds({(1, INF): 0, (1, 2.): 0, (2, INF): 0, (2, 1.): 0}, 1) == [(1, 2.)] and inf_conds({(1, INF): 0, (1, 2.): 0}, 1) == [(1, INF)]
    print('test_v3 selftest: pass (v2 estimates reproduced: H2 -133/+122/-22, H1 -31/-5/-85/+12/-54/+56)')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('mode', choices=('merge', 'run', 'report', 'selftest'))
    ap.add_argument('--system', choices=('mascot', 'sbot'), default='mascot');ap.add_argument('--split', choices=('dev', 'test'), default='dev')
    ap.add_argument('--procs', type=int, default=4);ap.add_argument('--arms', default=None);ap.add_argument('--worlds', default='0:192')
    ap.add_argument('--sets', default=None);ap.add_argument('--boot', type=int, default=10000)
    a = ap.parse_args()
    if a.mode == 'selftest':
        selftest()
    else:
        v3()
        if a.mode == 'run':
            if a.split == 'test':
                assert os.environ.get('V3_FINAL_TEST') == '1', 'V3_FINAL_TEST=1 for the test worlds'
            T.run(argparse.Namespace(system=a.system, split=a.split, procs=a.procs, arms=a.arms, worlds=a.worlds, sets=a.sets, out=None))
        else:
            {'merge': merge, 'report': report}[a.mode](a)
