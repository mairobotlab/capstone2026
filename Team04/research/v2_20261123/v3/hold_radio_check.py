"""v3 (V3_DESIGN_KO.md 2; 11-27): the base policy (planned.hold from the docked start) at ONE set is one docked unit, so the radio range cannot act: dev worlds 0, 8, ..., 88 x env seeds 0, 1 x radio unlimited, 1, 2, 3 m must give the same (ok, time). If so the time limit rule (V2_LOG 6) gives the v2 limit for the new conditions. Run from research/fastsim_v2 with venv-learn and FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0. Result 11-27: 24 missions x 4 radios, differing 0; code hash 3877d594934c."""
import sys
sys.path.insert(0, '.')
from multiprocessing import Pool
import head_train, planned
from sim import load_layouts
def one(a):
    li, s, r = a
    lay = load_layouts('layouts/v2_dev_1set.json')[li]
    env = head_train.make_env(lay, head_train.env_seed(lay, s), r, None, 'nominal', horizon=10800.)
    t = head_train.play(env, planned.Planned(planned.hold))
    return (li, s, r, env.success, env.t)
if __name__ == '__main__':
    print('code hash', head_train.code_hash())
    J = [(li, s, r) for li in range(0, 96, 8) for s in (0, 1) for r in (float('inf'), 1., 2., 3.)]
    with Pool(3) as p:
        R = p.map(one, J)
    by = {}
    for li, s, r, ok, t in R:
        by.setdefault((li, s), []).append((ok, t))
    bad = [k for k, v in by.items() if len(set(v)) > 1]
    print(f'{len(by)} missions x 4 radios: differing {len(bad)}', bad[:5])
