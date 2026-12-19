"""v3 (user 11-27: s-bot under the same conditions as MASCOT, one to THREE sets): s-bot at three sets -- every rule arm
of dev_map (K2 with a middle grid setting, H1apart theta .5) on dev worlds 0 and 1 of three sets, env seed 0, radio 2 m,
s-bot's horizon. Each must end (success, or a recorded cause). Run from research/fastsim_v2 with venv-learn and the
usual settings: python -B ../v2_20261123/v3/sbot3_smoke.py [--procs 2]"""
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import k1k2  # noqa: E402
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402
import dev_map as D  # noqa: E402


def job(a):
    arm, par, li = a
    return arm, li, T.one(('sbot', 'dev', 3, li, 0, 2., arm, par))


if __name__ == '__main__':
    procs = int(sys.argv[sys.argv.index('--procs') + 1]) if '--procs' in sys.argv else 2
    g = k1k2.k2_grid(3);k2 = list(g[len(g) // 2])
    jobs = [(a, k2 if a == 'K2' else [.5] if a == 'H1apart' else None, li) for a in D.arms('sbot') for li in (0, 1)]
    k2v2.system('sbot');D.registry('sbot')
    with Pool(procs) as p:
        R = p.map(job, jobs, chunksize=1)
    for arm, li, x in R:
        print(f"{arm} world {li}: ok {x['ok']} t {x['t']:.0f} why {x['why']}")
    print(f"s-bot 3 sets: {sum(x['ok'] for _, _, x in R)}/{len(R)} succeeded; causes {sorted({str(x['why']) for _, _, x in R if not x['ok']})}")
