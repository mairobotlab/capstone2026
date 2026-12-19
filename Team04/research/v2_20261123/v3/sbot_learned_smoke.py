"""v3 plumbing check (s-bot's v2 test never ran): checks/test_v2.one with s-bot learned arms at one to three sets, dev
world 0, env seed 0, radio 2 m. Composition: s-bot's stage-1 head (sbot_v2/runs/v2_comp1_s0/head_60.pt); the L arm's
exploration and allocation fits are MASCOT's v2 ones (same input widths; plumbing only, the behaviour means nothing).
Each mission must end without an error. Run from research/fastsim_v2 with venv-learn and the usual settings."""
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402
import dev_map as D  # noqa: E402


def spec(sy, arm):
    comp = '../sbot_v2/runs/v2_comp1_s0/head_60.pt'
    ex = ','.join(f'runs/v2_explore_r0_f{f}/explore.pt' for f in range(3));al = ','.join(f'runs/v2_alloc_r0_f{f}/alloc.pt' for f in range(3))
    return (comp, ex, al) if arm[0] == 'L' else (comp, '', '')


T.learned_spec = spec


def job(a):
    arm, n = a
    x = T.one(('sbot', 'dev', n, 0, 0, 2., arm, None))
    return arm, n, x['ok'], x['t'], x['why'], len(x.get('comp', []))


if __name__ == '__main__':
    k2v2.system('sbot');D.registry('sbot')
    with Pool(3) as p:
        for r in p.map(job, [(a, n) for a in ('G0', 'L0') for n in (1, 2, 3)]):
            print('arm %s sets %d: ok %s t %.0f why %s, composition calls %d' % r, flush=True)
