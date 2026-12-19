"""Round 2, experiment A (ROUND2_PLAN.md 3): the label audit. At composition decisions that pi_1 (the deployed v3
policy) actually meets, every option is played to the end K times under each continuation (r2lib.CONTS: hold = v3's
labels, hold_x = hold with pi_1's exploration and allocation, keep_x = the composition kept to the end with pi_1's
exploration and allocation, pi1 = pi_1 whole), common random numbers across options
and continuations. No training; it measures what the candidate explanations of the multi-set gap predict.
  collect --rep R --dev F@radios [...] --missions N --per-ep 3 --k 16 --procs P --seed S --out FILE.jsonl
  report FILE.jsonl [...]
Run from research/fastsim_v2 with R2_SYSTEM and the v3 environment variables (ROUND2_PLAN.md 5). collect appends one
JSON line per mission (resumable: missions already in FILE are skipped)."""
import argparse
import collections
import json
import random
import sys
import time
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r2lib as L  # noqa: E402
import numpy as np  # noqa: E402
import compose  # noqa: E402
import planned  # noqa: E402
from sim import load_layouts  # noqa: E402

H = L.head_train


class RecChooser(planned.HeadChooser):
    """pi_1's composition chooser (greedy, as joint_rpi.chooser builds it) that keeps q, the anchor and the answer."""
    def q(self, env, uid, opts, b=0):
        q, S, C = super().q(env, uid, opts, b)
        self.last = (np.array(q, float).tolist(), int(b))
        return q, S, C

    def __call__(self, env, uid, now, options):
        self.pending, self.stay_ok = None, now in options      # (staying not offered: pi_1 masks its q)
        ans = super().__call__(env, uid, now, options)
        if self.pending is not None:
            self.pending['chosen'] = ans
        return ans


def mission(a):
    """One mission of pi_1 (two passes: the second branches at min(per_ep, n) of its composition decisions, uniform)."""
    key, lay, li, seed, radio, rep, per_ep, k = a
    sets = L.sets_of(lay);b = L.pi1(rep, sets);t0 = time.time()

    def run(at):
        recs, dec, box = [], [], []
        env = H.make_env(lay, seed, radio, None)

        def rec(env_, uid, now, names, S, C):
            dec.append((env_.t, now, list(names)))
            if len(dec) - 1 in at:
                ev = planned.events(env_, uid);n = len(recs)
                T = {c: [[float(L.rollout(env_, uid, f, ev, seed * 101 + n * 13 + s, c, rep, sets, box[0])) for s in range(k)]
                         for f in names] for c in L.CONTS}
                x = dict(t=float(env_.t), uid=uid, now=now, names=list(names), stay_ok=ch.stay_ok, q=ch.last[0], b=ch.last[1], T=T)
                recs.append(x);ch.pending = x
        ch = RecChooser(b['chooser'].head, mode='greedy', rec=rec)
        pol = planned.Planned(ch, b['explorer'], None, b['allocator']);box.append(pol)
        t = H.play(env, pol)
        return t, env.success, recs, dec
    t, ok, recs, dec = run(set())
    at = H.at_uniform(len(dec), per_ep, seed)
    same = True
    if at:
        t, ok, recs, dec2 = run(at);same = dec2 == dec
    return dict(key=key, system=L.SYSTEM, rep=rep, sets=sets, li=li, seed=seed, radio=radio, t=t, ok=ok, n_dec=len(dec), same=same,
                decisions=recs, wall_s=round(time.time() - t0, 1))


def collect(a):
    out = Path(a.out);done = set()
    if out.exists():
        done = {json.loads(x)['key'] for x in out.read_text().splitlines() if x.strip()}
    rnd = random.Random(a.seed);jobs = []
    for spec in a.dev:
        f, _, rs = spec.partition('@');lays = load_layouts(f);radios = [float(r) for r in (rs or 'inf').split(',')]
        for i in range(a.missions):            # (radios in turn, layouts and seeds drawn: the same list on every rerun)
            li = rnd.randrange(len(lays));seed = rnd.randrange(10 ** 8);radio = radios[i % len(radios)]
            key = f'{Path(f).stem}|{li}|{seed}|{radio}|{a.rep}'
            if key not in done:
                jobs.append((key, lays[li], li, seed, radio, a.rep, a.per_ep, a.k))
    print(f'{len(jobs)} missions to run ({len(done)} done) -> {out}', flush=True)
    with Pool(a.procs, maxtasksperchild=4) as pool, out.open('a') as fo:
        for i, x in enumerate(pool.imap_unordered(mission, jobs, chunksize=1)):
            fo.write(json.dumps(x) + '\n');fo.flush()
            print(f'{i + 1}/{len(jobs)} {x["key"]}: {len(x["decisions"])} decisions, same {x["same"]}, {x["wall_s"]:.0f} s', flush=True)


MULTI = {'mascot': (2, 3), 'sbot': (2,)}      # the team sizes of the multi-set gap (ROUND2_PLAN.md 1)


def opt_means(c, d, lo=0, hi=None):
    """Each option's mean time under continuation c over rollouts lo:hi; staying, when not offered, is +inf (out)."""
    T = np.array(d['T'][c], float)[:, lo:hi]
    return T.mean(1) + np.where([j == 0 and not d['stay_ok'] for j in range(len(d['names']))], np.inf, 0.)


def best(c, d, K=None):
    return int(np.argmin(opt_means(c, d, 0, K)))


def chosen(d):
    return d['names'].index(d['chosen'])


def room(d, c='pi1'):
    """pi_1's regret under continuation c, cross-fitted (no max bias): the best option picked on rollouts 0-7, the
    seconds pi_1's choice loses to it measured on rollouts 8-15 (the same common random numbers for every option)."""
    k = len(d['T'][c][0]) // 2;b = int(np.argmin(opt_means(c, d, 0, k)));e = opt_means(c, d, k)
    return float(e[chosen(d)] - e[b])


def persist(d):
    """The paper's hypothesis measured at one decision (staying offered): the seconds a switch to the option that is best
    when the set keeps it saves under keep_x (the composition kept to the end) minus under hold_x (one step, then the
    base policy), both with pi_1's exploration and allocation. Cross-fitted: the option picked on keep_x rollouts 1-8,
    both savings measured on rollouts 9-16. 0 when staying is best."""
    k = len(d['T']['keep_x'][0]) // 2;f = int(np.argmin(opt_means('keep_x', d, 0, k)))
    ek, eh = opt_means('keep_x', d, k), opt_means('hold_x', d, k)
    return float((ek[0] - ek[f]) - (eh[0] - eh[f]))


def boot_ci(x, n=2000, seed=0):
    x = np.asarray(x, float);g = np.random.default_rng(seed)
    m = [x[g.integers(0, len(x), len(x))].mean() for _ in range(n)]
    return float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))


def report(files):
    """The audit's numbers per system, team size and radio class (main 1-3 m / unlimited), then gates G2, G3 and G4
    (ROUND2_PLAN.md 6) over the multi-set team sizes."""
    rows = [json.loads(x) for f in files for x in Path(f).read_text().splitlines() if x.strip()]
    g = collections.defaultdict(list)
    for m in rows:
        for d in m['decisions']:
            g[(m['system'], m['sets'], 'inf' if m['radio'] == float('inf') else 'main')].append((m, d))
    bad = sum(not m['same'] for m in rows)
    print(f'{len(rows)} missions, {sum(len(m["decisions"]) for m in rows)} decisions; trajectories differing between passes {bad}'
          + ('  <- NOT 0: report this' if bad else ''))
    for key in sorted(g):
        D = [d for _, d in g[key]];mid = [d for d in D if d['t'] > 0.]
        out = [f'\n{key[0]} {key[1]} set(s), radio {key[2]}: {len(D)} decisions ({len(D) - len(mid)} at t = 0)']
        for c in L.CONTS:
            pick = np.mean([chosen(d) == best(c, d) for d in D]);agree = np.mean([best(c, d, 4) == best(c, d) for d in D])
            sw = [opt_means(c, d)[0] - opt_means(c, d)[1:].min() for d in D if len(d['names']) > 1 and d['stay_ok']]
            out.append(f'  {c:6s}: pi_1 picks its best {pick:.2f}; pi_1 regret (cross-fitted) {np.mean([room(d, c) for d in D]):+6.1f} s, '
                       f'mid-mission {np.mean([room(d, c) for d in mid]) if mid else np.nan:+6.1f} s; best with K=4 = with K=16 {agree:.2f}; '
                       f'best switch over staying {np.mean(sw) if sw else np.nan:+6.1f} s')
        for c1, c2 in (('hold', 'pi1'), ('hold', 'hold_x'), ('hold_x', 'pi1'), ('hold_x', 'keep_x')):
            out.append(f'  best option differs, {c1} vs {c2}: {np.mean([best(c1, d) != best(c2, d) for d in D]):.2f}')
        print('\n'.join(out))
    for sy in sorted({m['system'] for m in rows}):
        D = [d for m in rows if m['system'] == sy and m['sets'] in MULTI[sy] for d in m['decisions']]
        mid = [d for d in D if d['t'] > 0.]
        if len(mid) < 100:
            print(f'\nGATES {sy}: {len(mid)} mid-mission multi-set decisions (< 100): collect more before reading the gates');continue
        r = [room(d) for d in mid];lo, hi = boot_ci(r)
        flip = np.mean([best('hold', d) != best('pi1', d) for d in mid])
        noise = np.mean([best('hold', d, 4) != best('hold', d) for d in D])
        fit = np.mean([chosen(d) == best('hold', d) for d in D])
        g2 = (np.mean(r) >= 15. and lo > 0.) or flip >= .25;g4 = noise >= .30
        ps = [persist(d) for d in mid if d['stay_ok'] and len(d['names']) > 1];plo, phi = boot_ci(ps) if ps else (np.nan, np.nan)
        g3 = bool(ps) and np.mean(ps) >= 15. and plo > 0.
        print(f'\nGATES {sy} ({len(D)} multi-set decisions, {len(mid)} mid-mission):'
              f'\n  room: pi_1 regret under its own continuation {np.mean(r):+.1f} s [95 % {lo:+.1f}, {hi:+.1f}]; '
              f'best option differs hold vs pi1 {flip:.2f}\n  G2 (room for a policy-iteration step): {"PASS" if g2 else "FAIL"} '
              f'(room >= 15 s with the interval above 0, or differs >= 0.25)'
              f'\n  persistence: a switch to the option best when kept saves {np.mean(ps) if ps else np.nan:+.1f} s more under keep_x '
              f'than under hold_x [95 % {plo:+.1f}, {phi:+.1f}] ({len(ps)} decisions)'
              f'\n  G3 (one-step labels undervalue a persistent role): {"PASS" if g3 else "FAIL"} (>= 15 s with the interval above 0)'
              f'\n  G4 (label noise): {"FLAG" if g4 else "no"} (best with K=4 differs from K=16 under hold {noise:.2f}; flag at >= 0.30)'
              f'\n  fit (descriptive): pi_1 picks the hold K=16 best {fit:.2f}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('collect', 'report'));ap.add_argument('files', nargs='*')
    ap.add_argument('--rep', type=int, default=0);ap.add_argument('--dev', nargs='*', default=[]);ap.add_argument('--missions', type=int, default=16)
    ap.add_argument('--per-ep', type=int, default=3);ap.add_argument('--k', type=int, default=16);ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--seed', type=int, default=0);ap.add_argument('--out', default=None)
    a = ap.parse_args()
    collect(a) if a.cmd == 'collect' else report(a.files)
