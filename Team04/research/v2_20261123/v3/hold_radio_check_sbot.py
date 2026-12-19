"""v3 (V3_DESIGN_KO.md 2): as hold_radio_check.py for s-bot -- its base policy (planned.hold from the docked start in
s-bot's rule model) at ONE set is one unit, so the radio range cannot act: dev worlds 0, 8, ..., 88 x env seeds 0, 1 x
radio unlimited, 1, 2, 3 m must give the same (ok, time); then the s-bot time limit (4800 s) holds for the new conditions.
Run from research/fastsim_v2 with venv-learn and the usual settings."""
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag')
import head_train  # noqa: E402
import k2v2  # noqa: E402
import planned  # noqa: E402
from sim import load_layouts  # noqa: E402


def one(a):
    li, s, r = a
    mk, Pol, H = k2v2.system('sbot')
    lay = load_layouts('layouts/v2_dev_1set.json')[li]
    env = mk(lay, head_train.env_seed(lay, s), r, None, 'nominal', horizon=10800.)
    head_train.play(env, Pol(planned.hold))
    return (li, s, r, env.success, env.t)


if __name__ == '__main__':
    k2v2.system('sbot')
    J = [(li, s, r) for li in range(0, 96, 8) for s in (0, 1) for r in (float('inf'), 1., 2., 3.)]
    with Pool(3) as p:
        R = p.map(one, J)
    by = {}
    for li, s, r, ok, t in R:
        by.setdefault((li, s), []).append((ok, t))
    bad = [k for k, v in by.items() if len(set(v)) > 1]
    print(f's-bot: {len(by)} missions x 4 radios: differing {len(bad)}', bad[:5], '; max time', max(t for *_, t in R))
