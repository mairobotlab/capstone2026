"""v3 MJ: the fast simulator's result on the MuJoCo worlds -- the MuJoCo analysis's predictions (V3_DESIGN_KO.md 5) and
the video world. As fs_on_mj.py did for v2: the v3 test's own mission runner (test_v3.v3(): v3 models, results/v3
selections, CarrySupport, carry_beyond counted) with only the world file swapped; radio unlimited (the MuJoCo
condition), env seed 0. Arms: L0 (replicate r0, CarrySupport), named (the condition's selected rule, results/v3/named.json
at '<sets>,inf'; its theta from apart_selected.json), H1split, H1none.
Run from research/fastsim_v2 with venv-learn, FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  python -B ../v2_20261123/v3/mj/mascot/fast_pred_v3.py run mj|smoke [--sets 1,2,3] [--arms L0,named,H1split,H1none] [--procs 1]
      worlds p9/worlds/v2mj_<n>set.json (analysis) or v2smoke_<n>set.json; rows appended to v3/mj/mascot/fast_pred/<split>.jsonl
      (done ones skipped); --procs 1: in this process (no pool)
  python -B ../v2_20261123/v3/mj/mascot/fast_pred_v3.py report mj|smoke    the table, and per set count the video world:
      the world whose L0 time is the lower median of its worlds (V2_LOG_KO.md 40)"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, '../v2_20261123/v3')
import test_v3 as V  # noqa: E402
from sim import load_layouts  # noqa: E402

T = V.T
HERE = Path(__file__).resolve().parent
FILES = dict(mj='p9/worlds/v2mj_{n}set.json', smoke='p9/worlds/v2smoke_{n}set.json')
INF = float('inf')


def layouts(sets, split):
    return load_layouts(FILES[split].format(n=sets))


def setup():
    V.v3();T.layouts = layouts                    # (after v3(): its test worlds never read here)
    T.k2v2.system('mascot');T.D.registry('mascot')


def jobs(split, sets_list, arms):
    named = json.loads((V.V3 / 'named.json').read_text())
    sel = {f: json.loads((V.V3 / f'{n}_selected.json').read_text()) for f, n in (('K2', 'k2'), ('H1apart', 'apart'))}
    out = []
    for sets in sets_list:
        for arm in arms:
            real = named[f'{sets},inf'] if arm == 'named' else arm
            par = list(sel[real][f'{sets},inf']) if real in sel else None
            out += [(arm, ('mascot', split, sets, li, 0, INF, real, par)) for li in range(len(layouts(sets, split)))]
    return out


def _one(j):
    arm, a = j
    return dict(V.one_counted(a), mj_arm=arm, seed=layouts(a[2], a[1])[a[3]]['seed'])


def run(a):
    setup();out = HERE / f'fast_pred/{a.split}.jsonl';out.parent.mkdir(exist_ok=True)
    key = lambda x: (x['sets'], x['li'], x['mj_arm'])
    done = {key(json.loads(L)) for L in out.read_text().splitlines()} if out.exists() else set()
    todo = [j for j in jobs(a.split, [int(x) for x in a.sets.split(',')], a.arms.split(',')) if (j[1][2], j[1][3], j[0]) not in done]
    print(f'{len(todo)} missions to run ({len(done)} done)', flush=True)
    if a.procs > 1:
        from multiprocessing import Pool
        p = Pool(a.procs, maxtasksperchild=20);it = p.imap_unordered(_one, todo, chunksize=1)
    else:
        it = map(_one, todo)
    with open(out, 'a') as f:
        for x in it:
            x.pop('comp', None);f.write(json.dumps(x) + '\n');f.flush()
            print(x['sets'], x['li'], x['seed'], x['mj_arm'], x['arm'], x['ok'], round(x['t'], 1), x.get('carry_beyond'), flush=True)


def report(a):
    R = [json.loads(L) for L in (HERE / f'fast_pred/{a.split}.jsonl').read_text().splitlines()]
    for sets in sorted({x['sets'] for x in R}):
        rows = {(x['li'], x['mj_arm']): x for x in R if x['sets'] == sets};arms = sorted({k[1] for k in rows})
        print(f'\n{sets} set(s), radio unlimited, env seed 0: time s (ok; carry_beyond for L0)')
        print('world  seed    ' + ''.join(f'{m:>18s}' for m in arms))
        for li in sorted({k[0] for k in rows}):
            print(f'{li:5d}  {rows[li, arms[0]]["seed"]:6d}  ' + ''.join(
                f'{rows[li, m]["t"]:10.1f} ({"ok" if rows[li, m]["ok"] else "FAIL"}{"; " + str(rows[li, m].get("carry_beyond")) if m.startswith("L") else ""})'.rjust(18)
                if (li, m) in rows else ' ' * 18 for m in arms))
        L0 = sorted((x['t'], x['li'], x['seed']) for k, x in rows.items() if k[1] == 'L0')
        if L0:
            t, li, seed = L0[(len(L0) - 1) // 2]
            print(f'video world ({sets} set(s)): li {li}, seed {seed} (L0 {t:.1f} s, the lower median of {len(L0)})')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('run', 'report'));ap.add_argument('split', choices=tuple(FILES))
    ap.add_argument('--sets', default='1,2,3');ap.add_argument('--arms', default='L0,named,H1split,H1none')
    ap.add_argument('--procs', type=int, default=1);a = ap.parse_args()
    {'run': run, 'report': report}[a.cmd](a)
