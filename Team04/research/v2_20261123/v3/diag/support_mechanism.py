"""V2_LOG 32 mechanism check (not a result; the v2 test worlds were already opened by the v2 test): the three v2 L2
missions of V2_LOG 31 that carried the last box to the time limit, again with support.CarrySupport (bound from v2's own
records results/v2/train/a_r2.npz = 3.07). Expected: the box is delivered (the rule's answer once past 368 s carried).
Run from research/fastsim_v2 with venv-learn and the usual settings."""
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks');sys.path.insert(0, '../v2_20261123/v3')
import head_train  # noqa: E402
import joint_rpi as J  # noqa: E402
import k2v2  # noqa: E402
import support as SUP  # noqa: E402
import test_v2 as T  # noqa: E402


def one(m):
    li, s, r = m
    lay = T.layouts(2, 'test')[li];mk, Pol, H = k2v2.system('mascot')
    env = mk(lay, head_train.env_seed(lay, s), r, horizon=H)
    b = J.base(*T.learned_spec('mascot', 'L2'), 2)
    al = SUP.CarrySupport(b['allocator'], SUP.bound('results/v2/train/a_r2.npz'))
    t = head_train.play(env, Pol(b['chooser'], b['explorer'], None, al))
    return m, env.success, t, al.beyond


if __name__ == '__main__':
    k2v2.system('mascot')
    with Pool(3) as p:
        for m, ok, t, n in p.map(one, [(40, 1, 1.), (58, 0, 1.), (104, 0, 2.)]):
            print(f'L2 2 sets world {m[0]} seed {m[1]} radio {m[2]:g}: v2 test 4800 (time limit); with the limit ok {ok} t {t:.0f}, limit acted {n} times')
