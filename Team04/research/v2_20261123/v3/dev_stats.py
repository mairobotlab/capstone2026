"""v3 predictions' basis (V3_DESIGN_KO.md 4.3): the merged v3 dev map (results/v3/dev_map_<sy>.jsonl, rule arms only) with
the v3 statistics (test_v3.stats: H1 with main = 1, 2, 3 m, and unlimited apart) and, per set count, the selected rule's
largest stratum excess over the main conditions (the comparator's side of H2/H3). Run from research/fastsim_v2 with
venv-learn and the usual settings: python -B ../v2_20261123/v3/dev_stats.py [--system mascot] [--boot 2000]"""
import argparse
import json
import sys

sys.path.insert(0, '../v2_20261123/v3')
import test_v3 as V  # noqa: E402

T, D = V.T, V.D

if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--system', default='mascot');ap.add_argument('--boot', type=int, default=2000)
    a = ap.parse_args();sy = a.system;V.v3()
    R = [x for x in D.load(V.V3 / f'dev_map_{sy}.jsonl')];tab = T.table(R, sy)
    sel = json.loads((V.V3 / f'{V.k2v2.prefix(sy)}named.json').read_text());Cc = list(D.cands(sy))
    print(f'{sy} v3 dev: {len(R)} rule rows; selected {sel}')
    for name, conds_of in (('MAIN 1-3 m', V.main_conds), ('unlimited', V.inf_conds)):
        print(f'\n## {name}')
        for sets in D.SETS[sy]:
            conds = conds_of(tab, sets);cells = []
            for c in conds:
                by = tab[c];A = [x for x in Cc if x in by];m = T.cell_means(by, A, True)
                for st, v in m.items():
                    best = min(v.values());s = sel[f'{c[0]},{c[1]:g}']
                    cells.append((v[s] - best, c[1], st, s))
            w = max(cells)
            print(f'  {sets} set(s): selected rules {[sel[f"{c[0]},{c[1]:g}"] for c in conds]}; their largest excess {w[0]:.0f} s '
                  f'(radio {w[1]:g}, stratum {w[2]}, {w[3]})')
        V.stats(tab, sy, conds_of, sel, a.boot, True)
