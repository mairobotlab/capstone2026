"""Round 2, step 5 (ROUND2_PLAN.md 8b, ROUND2_PREREG.md): the round-2 winner in MuJoCo.
  export FAM R          MASCOT: the round-2 head of family FAM (I, Q, P or K), replicate R, with replicate R's v3
                        exploration and allocation fits, as the robot stack's numpy plug-ins (v3/mj/mascot/export_v3.py
                        with the round-2 head) -> research/round2/mj/npz/r2_<FAM>_r<R>.npz
  check FAM R           the npz against the torch heads on 8 dev missions in the fast simulator (export_v3 fastsim + check)
  sbot --sets N --li I --arm L0|named|R<FAM>0
                        s-bot: one mission on MuJoCo world I (p9/worlds/v2mj_<N>set.json, unlimited radio) with
                        v3/mj/sbot/sbot_mjrun.py (a round-2 arm: its --v3 R with the round-2 head in place of v3's)
                        -> research/round2/mj/sbot/rows.jsonl and the state log beside it (the videos)
  report                MASCOT (research/round2/mj/runs/*/result.jsonl) and s-bot (mj/sbot/rows.jsonl) against the fast
                        simulator's predictions (results/r2/mj_fastpred_<system>.jsonl, r2_test.py mjpred) as v3's MuJoCo
                        stage; failure layers by hand in research/round2/mj/fail_layers.json {"<key>": "exec"|"decision"}
Run from research/fastsim_v2 with the learner's python and the v3 environment variables (FASTSIM_SENSE=b0 for MASCOT,
sbot for s-bot); the MASCOT trials themselves run with research/round2/mj/r2_trial.sh (the robot stack's conda env).
The damped family S is not supported in MuJoCo (the robot stack has no damping): tell us if it wins."""
import collections
import json
import os
import runpy
import sys
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parents[1];V3MJ = RES / 'v2_20261123/v3/mj'
MJ = Path(os.environ.get('R2_MJ_DIR', RES / 'round2/mj'))      # (R2_MJ_DIR, R2_CKPT_ROOT: other folders, for testing this file)
sys.path[:0] = [str(V3MJ / 'mascot'), str(RES / 'v2_20261123/v3'), str(RES / 'v2_20261123/checks'), str(RES / 'fastsim_v2/diag'), '.']
INF = float('inf')


def head(sy, fam, r):
    root = Path(os.environ.get('R2_CKPT_ROOT', 'runs' if sy == 'mascot' else '../sbot_v2/runs'))
    p = root / f'r2_{fam}_s{r}/head_60.pt'
    assert fam in 'IQPK' and p.exists(), f'no round-2 head {p} (the damped family S cannot run in MuJoCo)'
    return str(p)


def patch_spec(sy, fam, r):
    """test_v3.v3_spec('<sy>', 'L<r>') -> the round-2 head of FAM with replicate r's v3 fits."""
    import test_v3
    v3 = test_v3.v3_spec
    test_v3.v3_spec = lambda s, arm: (head(sy, fam, r),) + tuple(v3(s, arm)[1:]) if arm == f'L{r}' else v3(s, arm)
    return test_v3


def export(fam, r):
    import export_v3 as E
    v3spec = E.spec
    E.spec = lambda r_: (head('mascot', fam, r_),) + tuple(v3spec(r_)[1:])
    out = MJ / f'npz/r2_{fam}_r{r}.npz';out.parent.mkdir(parents=True, exist_ok=True)
    E.export(r, out)
    z = np.load(out);arr = {k: z[k] for k in z.files};meta = json.loads(str(arr.pop('meta')))
    meta.update(round2_family=fam);np.savez(out, meta=np.array(json.dumps(meta)), **arr)
    print(f'{out}: round 2 family {fam}, replicate {r}')


def check(fam, r):
    import export_v3 as E
    npz = MJ / f'npz/r2_{fam}_r{r}.npz';stem = MJ / f'npz/check_r2_{fam}_r{r}'
    jobs = [f'layouts/v2_dev_{n}set.json:{li}:{rad}' for n, li, rad in ((1, 0, 'inf'), (1, 1, '2'), (2, 0, 'inf'), (2, 1, '1'),
                                                                        (2, 2, '3'), (3, 0, 'inf'), (3, 1, '2'), (3, 2, '1'))]
    E.fastsim(str(npz), str(stem), jobs)
    ok = E.check(str(npz), [f'{stem}_{i}.npz' for i in range(len(jobs))], 100)
    print(f'check {npz.name}: {"PASS" if ok else "FAIL"}');sys.exit(0 if ok else 1)


def sbot(a):
    out = MJ / 'sbot';out.mkdir(parents=True, exist_ok=True)
    argv = ['--sets', str(a.sets), '--li', str(a.li), '--radio', 'inf', '--world', f'p9/worlds/v2mj_{a.sets}set.json', '--out', str(out)]
    if a.arm == 'named':
        argv += ['--arm', 'named']
    elif a.arm == 'L0':
        argv += ['--v3', '0', '--arm', 'L0']
    else:                                              # R<FAM>0: v3's --v3 0 with the round-2 head
        patch_spec('sbot', a.arm[1], int(a.arm[2]));argv += ['--v3', a.arm[2], '--arm', a.arm]
    sys.argv = [str(V3MJ / 'sbot/sbot_mjrun.py')] + argv
    runpy.run_path(sys.argv[0], run_name='__main__')


def report():
    """Per system and team size: exceptions, dangers, completions, failure layers; the directions of winner - L0 and
    winner - named on the worlds where all three finished, against the fast simulator's prediction (no direction under
    10 % of the mean time); sensitivity: decision-layer failures at 4800 s; composition changes per mission."""
    lay = json.loads((MJ / 'fail_layers.json').read_text()) if (MJ / 'fail_layers.json').exists() else {}
    R = collections.defaultdict(dict)                  # (system, sets) -> {(li, arm): row}
    for f in sorted((MJ / 'runs').glob('*/result.jsonl')):
        n, seed, arm = f.parent.name.split('_')[:3];n = int(n[0]);x = json.loads(f.read_text().splitlines()[0])
        li = int(seed) - 700000 - 10000 * n
        R[('mascot', n)][(li, arm)] = dict(ok=bool(x.get('ok')) and 'error' not in x, t=x.get('time_s'), why=x.get('end'), err=x.get('error'),
                                          danger=len(x.get('dangers') or []), key=f.parent.name)
    if (MJ / 'sbot/rows.jsonl').exists():
        for x in map(json.loads, (MJ / 'sbot/rows.jsonl').read_text().splitlines()):   # (MuJoCo rows only)
            R[('sbot', x['sets'])][(x['li'], x['arm'])] = dict(ok=x['ok'], t=x['t'], why=x.get('why'), err=None, danger=0,
                                                               key=f'sbot_{x["sets"]}set_{x["li"]}_{x["arm"]}')
    for (sy, n), rows in sorted(R.items()):
        fp = Path(f'results/r2/mj_fastpred_{sy}.jsonl');F = {}
        if fp.exists():
            for x in map(json.loads, fp.read_text().splitlines()):
                if x['sets'] == n:
                    F[(x['li'], x['mj_arm'])] = x['t']
        arms = sorted({a for _, a in rows});win = next((a for a in arms if a[0] == 'R'), None)
        print(f'\n{sy} {n} set(s): arms {arms}')
        for a in arms:
            rs = {li: v for (li, b), v in rows.items() if b == a}
            print(f'  {a:6s} {sum(v["ok"] for v in rs.values())}/{len(rs)} completed; exceptions {sum(bool(v["err"]) for v in rs.values())}, '
                  f'dangers {sum(v["danger"] for v in rs.values())}; failures {[(li, v["why"], lay.get(v["key"])) for li, v in sorted(rs.items()) if not v["ok"]]}')
        if not win:
            continue
        W = sorted({li for li, _ in rows if all((li, a) in rows for a in (win, 'L0', 'named'))})
        for other in ('L0', 'named'):
            pred = [F[(li, win)] - F[(li, other)] for li in W if (li, win) in F and (li, other) in F]
            mean = np.mean([F[(li, a)] for li in W for a in (win, other) if (li, a) in F]) if pred else np.nan
            pd = 0 if not pred or abs(np.mean(pred)) < .1 * mean else np.sign(np.mean(pred))
            for ver in ('main', 'sens'):
                d = []
                for li in W:
                    a_, b_ = rows[(li, win)], rows[(li, other)]
                    if any(not v['ok'] and lay.get(v['key']) == 'exec' for v in (a_, b_)):
                        continue                         # (execution-layer failures paired out, as v3)
                    if ver == 'main' and not (a_['ok'] and b_['ok']):
                        continue
                    d.append((a_['t'] if a_['ok'] else 4800.) - (b_['t'] if b_['ok'] else 4800.))
                verdict = 'no world' if not d else ('value only (no direction predicted)' if pd == 0 else
                                                    'direction AGREES' if np.sign(np.mean(d)) == pd else 'direction DISAGREES')
                print(f'  {win} - {other} ({ver}): MuJoCo {np.mean(d) if d else np.nan:+.0f} s over {len(d)} worlds, predicted '
                      f'{np.mean(pred) if pred else np.nan:+.0f} s: {verdict}')
        un = [k for (li, a), v in rows.items() if not v['ok'] and lay.get(v['key']) not in ('exec', 'decision') for k in [v['key']]]
        if un:
            print(f'  unclassified failures {un}: classify them in research/round2/mj/fail_layers.json')


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('export', 'check', 'sbot', 'report'));ap.add_argument('args', nargs='*')
    ap.add_argument('--sets', type=int);ap.add_argument('--li', type=int);ap.add_argument('--arm')
    a = ap.parse_args()
    if a.cmd == 'export':
        export(a.args[0], int(a.args[1]))
    elif a.cmd == 'check':
        check(a.args[0], int(a.args[1]))
    elif a.cmd == 'sbot':
        sbot(a)
    else:
        report()
