"""MuJoCo v3 analysis as fixed in PREREG_MJ_V3_KO.md 4 and 6 (read-only).
  A  the learned arm: exceptions, dangers (MASCOT), completions next to the selected rule (named).
  B  per contrast and set count, over the worlds where every arm of that set count has a MuJoCo result: the mean paired
     difference and its sign against the fast simulator's prediction (mj/pred_table.py); per-world sign agreement.
     main: both arms finished (failures left out, execution-layer ones paired out); sens1: decision-layer failures at 4800 s;
     sens2: every failure at 4800 s.
  s-bot per trial: overlap seconds between units, pushed floor objects (moved >= PUSH m from where they lay while on the
     floor, from the state log), grip failures.
MASCOT failures need a layer: mj/mascot/fail_layers.json {"<n>set_<seed>_<arm>": "exec"|"decision", ...} (written by hand
from the trial's logs, with the cause in V2_LOG). Run with venv-learn: python -B mj_analysis_v3.py [sbot|mascot]"""
import ast
import collections
import json
import math
import sys
from pathlib import Path

import numpy as np

H = Path(__file__).parent
FAIL_T, PUSH, GRIP_WIN = 4800.0, 0.05, 2.0
ARMS = ['L', 'named', 'H1split', 'H1none']
C = [('B1 split - none', 'H1split', 'H1none'), ('B2 learned - rule', 'L', 'named'), ('B3 apart(rule) - split', 'named', 'H1split')]
B3 = {('mascot', 1), ('sbot', 1), ('sbot', 2)}


def fast(sy):
    p = H / ('mascot/fast_pred/mj.jsonl' if sy == 'mascot' else 'sbot/runs/v3_fastpred/rows.jsonl');t = {}
    for x in map(json.loads, p.read_text().splitlines()):
        a = x.get('mj_arm', x['arm']);t[(x['sets'], 'L' if a == 'L0' else a, x['li'])] = x['t']
    return t


def pushed(stem):
    """Objects moved >= PUSH m while lying on the floor (timeline state 'floor'), from where they lay; the GRIP_WIN s before
    an object turns 'aboard' are left out (the grip itself moves it, V2_LOG 42)."""
    d = json.loads(Path(f'{stem}.json').read_text());z = np.load(f'{stem}.npz')
    tl = ast.literal_eval(d['timeline']) if isinstance(d['timeline'], str) else d['timeline']
    objs = ast.literal_eval(d['objects']) if isinstance(d['objects'], str) else d['objects']
    T, Q = z['t'], z['qpos'];tt = np.array([e['t'] for e in tl]);n = 0
    for k, o in enumerate(objs):
        a = o['qadr'];state = [e['objects'][k][0] for e in tl];start = None;moved = 0.
        grips = np.array([tt[j] for j in range(1, len(tl)) if state[j] == 'aboard' and state[j - 1] == 'floor'])
        for i, t in enumerate(T):
            s = state[max(0, np.searchsorted(tt, t, 'right') - 1)]
            if s == 'floor' and len(grips) and ((grips >= t) & (grips - t <= GRIP_WIN)).any():
                continue
            if s != 'floor':
                start = None;continue
            xy = Q[i, a:a + 2]
            if start is None:
                start = xy.copy()
            moved = max(moved, float(np.hypot(*(xy - start))))
        n += moved >= PUSH
    return n


def load(sy):
    R = {}
    if sy == 'sbot':
        for f in sorted((H / 'sbot/runs/v3_analysis').glob('[AB]/rows.jsonl')):
            for x in map(json.loads, f.read_text().splitlines()):
                a = 'L' if x['arm'] == 'L0' else x['arm'];m = x['mj']
                R[(x['sets'], a, x['li'])] = dict(ok=x['ok'], t=x['t'] if x['ok'] else None, why=x['why'], layer=None, err=None,
                    danger=0, overlap_s=m.get('overlap_s', 0.), grip_failed=m.get('grip_failed', 0),
                    pushed=pushed(f.parent / x['log']), carry_beyond=x.get('carry_beyond'))
                if not x['ok']:
                    R[(x['sets'], a, x['li'])]['layer'] = 'decision' if (x.get('fail') or '').startswith('decision') else None
    else:
        lay = json.loads((H / 'mascot/fail_layers.json').read_text()) if (H / 'mascot/fail_layers.json').exists() else {}
        for n in (1, 2, 3):
            for li in range(6):
                for a in ARMS:
                    k = f'{n}set_{700000 + 10000 * n + li}_{"L0" if a == "L" else a}';f = H / 'mascot/runs' / k / 'result.jsonl'
                    if not f.exists():
                        continue
                    x = json.loads(f.read_text().splitlines()[0])
                    R[(n, a, li)] = dict(ok=bool(x.get('ok')) and 'error' not in x, t=x.get('time_s'), why=x.get('end'),
                                         err=x.get('error'), danger=len(x.get('dangers') or []), layer=lay.get(k))
    return R


def main(sy):
    R, F = load(sy), fast(sy)
    print(f'## {sy} MuJoCo v3 ({len(R)} trials)')
    for n in sorted({k[0] for k in R}):
        W = [li for li in range(6) if all((n, a, li) in R for a in ARMS)]
        print(f'\n### {n} set(s): worlds with all four arms {W}')
        for a in ARMS:
            rs = [R[(n, a, li)] for li in range(6) if (n, a, li) in R]
            line = (f'  {a:8s} {sum(r["ok"] for r in rs)}/{len(rs)} completed; exceptions {sum(bool(r["err"]) for r in rs)}, '
                    f'dangers {sum(r["danger"] for r in rs)}; failures {[(li, R[(n, a, li)]["why"], R[(n, a, li)]["layer"]) for li in range(6) if (n, a, li) in R and not R[(n, a, li)]["ok"]]}')
            if sy == 'sbot':
                line += (f'; overlap s {[round(r["overlap_s"]) for r in rs]}, pushed {[r["pushed"] for r in rs]}, '
                         f'grip failures {[r["grip_failed"] for r in rs]}')
            print(line)
        unl = [(n, a, li) for li in W for a in ARMS if not R[(n, a, li)]['ok'] and R[(n, a, li)]['layer'] not in ('exec', 'decision')]
        if unl:
            print(f'  unclassified failures {unl}: B not computed (classify first)');continue
        for name, a, b in C:
            if name.startswith('B3') and (sy, n) not in B3:
                continue
            fd = [F[(n, a, li)] - F[(n, b, li)] for li in W];fm = np.mean(fd);fmean = np.mean([F[(n, x, li)] for li in W for x in (a, b)])
            pred = 0 if abs(np.mean([F[(n, a, li)] - F[(n, b, li)] for li in range(6)])) < 0.1 * np.mean(
                [F[(n, x, li)] for li in range(6) for x in (a, b)]) else np.sign(np.mean([F[(n, a, li)] - F[(n, b, li)] for li in range(6)]))
            out = []
            for ver in ('main', 'sens1', 'sens2'):
                d, fdw = [], []
                for li, f0 in zip(W, fd):
                    ra, rb = R[(n, a, li)], R[(n, b, li)]
                    if any(not r['ok'] and r['layer'] == 'exec' for r in (ra, rb)) and ver != 'sens2':
                        continue
                    if ver == 'main' and not (ra['ok'] and rb['ok']):
                        continue
                    ta, tb = (r['t'] if r['ok'] else FAIL_T for r in (ra, rb));d.append(ta - tb);fdw.append(f0)
                if not d:
                    out.append(f'{ver}: no world');continue
                md = np.mean(d);agree = sum(np.sign(x) == np.sign(y) for x, y in zip(d, fdw))
                verdict = ('value only (no direction predicted)' if pred == 0 else
                           ('direction AGREES' if np.sign(md) == pred else 'direction DISAGREES'))
                out.append(f'{ver}: MuJoCo mean {md:+.0f} s over {len(d)} worlds, {verdict}; per-world sign agreement {agree}/{len(d)}')
            print(f'  {name}: fast prediction {fm:+.0f} s on these worlds (two-arm mean {fmean:.0f} s; predicted '
                  f'{ {0: "none", 1.0: "second arm faster", -1.0: "first arm faster"}[pred] })')
            for o in out:
                print(f'    {o}')
        mt = {a: np.mean([R[(n, a, li)]['t'] for li in W if R[(n, a, li)]['ok']] or [np.nan]) for a in ARMS}
        ft = {a: np.mean([F[(n, a, li)] for li in W]) for a in ARMS}
        print('  mean time of completed trials, MuJoCo (fast simulator, same worlds):', ', '.join(f'{a} {mt[a]:.0f} ({ft[a]:.0f})' for a in ARMS))
        if sy == 'sbot':
            print('  learned carry_beyond:', [R[(n, 'L', li)]['carry_beyond'] for li in W])


if __name__ == '__main__':
    for sy in (sys.argv[1:] or ['sbot', 'mascot']):
        main(sy)
