"""v2 P9: the learned arm's heads as numpy plug-ins (staged_mj's classes and file format: what the mission node runs,
where there is no torch) and the parity check, gate (c) (research/v2_20261123/V2_LOG_KO.md 22). Run from
research/fastsim_v2 with venv-learn (torch):
  python -B p9/np_v2.py export OUT.npz --final R            the final test's replicate R (test_v2.learned_spec: runs/v2_comp_sR/
                                                             head_60.pt, runs/v2_explore_rR_f{0,1,2}, runs/v2_alloc_rR_f{0,1,2})
  python -B p9/np_v2.py export OUT.npz --comp C --explore X0,X1,X2 --alloc A0,A1,A2     (any heads; development)
  python -B p9/np_v2.py check NPZ DEC.npz [...]             gate (c): every decision the bridge recorded (bridge_v2.Staged.save:
        its features, the numpy q the run computed, the choice taken) through the torch heads the npz was exported from,
        loaded as the test loads them (joint_rpi.load_comp, explore_rpi.load), and through the numpy heads here: the
        torch q and both numpy q within staged_mj.TOL, and the torch choice (as the plug-ins pick: staged_mj.PICK) the
        one taken; at least --need (100) decisions with 2 or more options. Exit 0 iff it passes.
  python -B p9/np_v2.py fastsim NPZ layouts/v2_dev_2set.json:LI:RADIO [...] --out STEM    v2 dev missions in the fast
        simulator with the numpy plug-ins, every decision recorded for check (the set counts the 2D world cannot run)."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

P9 = Path(__file__).resolve().parent
FAST = P9.parent
sys.path.insert(0, str(FAST))
import staged_mj  # noqa: E402
import compose  # noqa: E402
import explore_head as X  # noqa: E402

FINAL = 'runs/v2_comp_s{r}/head_60.pt', 'runs/v2_explore_r{r}_f{f}/explore.pt', 'runs/v2_alloc_r{r}_f{f}/alloc.pt'


def export(out, comp, explores, allocs):
    """staged_mj.export with the heads given (paths relative to research/fastsim_v2 or absolute) -> out (.npz)."""
    import torch
    assert len(explores) == len(allocs), 'staged_mj.load reads as many alloc fits as explore fits'
    arr, src = {}, {}
    files = [('comp', comp)] + [(f'explore/f{f}', p) for f, p in enumerate(explores)] + [(f'alloc/f{f}', p) for f, p in enumerate(allocs)]
    for key, p in files:
        path = Path(p) if Path(p).is_absolute() else FAST / p
        d = torch.load(path, map_location='cpu', weights_only=False)
        arr.update({f'{key}/{k}': v.numpy() for k, v in (d['struct'] if key == 'comp' else d['explore']).items()})
        src[str(p)] = hashlib.sha256(path.read_bytes()).hexdigest()
        if key == 'comp':
            meta = dict(temp=float(d['s_temp']), members=len({k.split('.')[1] for k in d['struct']}),
                        trained=dict(sense=d['sense'], ring=d['ring'], commit=d['commit'], code=d['code']))
            assert 'members.0.q.0.weight' in d['struct'], 'staged_mj.NpEns reads an ensemble (members.<i>.)'
    meta.update(sources=src, comp=str(comp), explore=[str(p) for p in explores], alloc=[str(p) for p in allocs], fits=len(explores),
                cd=dict(comp=arr['comp/members.0.q.0.weight'].shape[1] - compose.SD, explore=arr['explore/f0/q.0.weight'].shape[1] - X.SD,
                        alloc=arr['alloc/f0/q.0.weight'].shape[1] - X.SD),
                how='chooser planned.HeadChooser(min over members, greedy, tie 1 s); explorer X.Explorer(mean of fits, greedy, '
                    'tie 0); allocator alloc_rpi.Allocator(mean of fits, margin 0) -- as joint_rpi.base')
    assert meta['cd']['comp'] == compose.CD and meta['trained'] == dict(sense='b0', ring='1', commit='0', code=meta['trained']['code'])
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    np.savez(out, meta=np.array(json.dumps(meta)), **arr)
    print(out, len(arr), 'arrays;', json.dumps({k: meta[k] for k in ('temp', 'members', 'trained', 'fits', 'cd')}))


def check(npz, decs, need=100):
    """Gate (c) (see the module doc): every recorded decision with 2 or more options. Per kind: how many, the largest
    |q torch - q numpy| here and |q torch - q numpy in the run| (the mission node's numpy), the choices. PASS: every
    decision within staged_mj.TOL with the same choice, at least `need` decisions, and every kind among them
    (composition, exploration, trip plan, D1's look-on)."""
    import torch
    import explore_rpi as E
    import joint_rpi as J
    sys.path.insert(0, str(P9))
    meta = json.loads(str(np.load(npz)['meta']));comp, ex, al, _ = staged_mj.load(npz)
    at = lambda p: str(p if Path(p).is_absolute() else FAST / p)
    th = dict(comp=J.load_comp(at(meta['comp'])), explore=E.load(','.join(at(p) for p in meta['explore'])),
              alloc=E.load(','.join(at(p) for p in meta['alloc'])))
    for k, p in meta['sources'].items():
        assert hashlib.sha256(Path(at(k)).read_bytes()).hexdigest() == p, f'{k} changed since the export'
    npy = dict(comp=comp, explore=ex, alloc=al);tol = dict(staged_mj.TOL)
    n, same, one, dn, dr, dev, src = {}, {}, 0, {}, {}, {}, {}
    for f in decs:
        z = np.load(f, allow_pickle=True);dm = json.loads(str(z['meta']))
        assert Path(dm['npz']).name == Path(npz).name, f'{f}: decisions of {dm["npz"]}, not {npz}'
        for S, C, q_run, d in zip(z['S'], z['C'], z['q'], dm['decisions']):
            if not len(S):
                one += 1;continue                     # (the head not asked: one option)
            k = d['kind'];S = np.asarray(S, np.float32);C = np.asarray(C, np.float32)
            assert len(C) >= 2, (f, d)
            b = (d.get('b', 0),) if k == 'comp' else ()   # (the composition head's anchor as asked: V2_LOG_KO.md 24)
            with torch.no_grad():
                qt = th[k](torch.from_numpy(S)[None], torch.from_numpy(C[:, :th[k].cd])[None], *b)[0].numpy()
            qn = npy[k](S, C[:, :npy[k].cd], *b)
            a_, b_ = float(np.abs(qt - qn).max()), float(np.abs(qt - np.asarray(q_run)).max())
            pt, pn = (np.array(q, float) for q in (qt, qn))
            if k == 'comp' and not d['stay']:
                pt[0] = pn[0] = -np.inf               # (staying not an option: HeadChooser masks it)
            kk = k + ('/carry' if d.get('carry') else '')
            PK = (lambda q: compose.pick(q, 'greedy', None, 30., .1, 1., stay_prior=30., base=b[0])) if b else staged_mj.PICK[k]
            ok = max(a_, b_) <= tol[k] and PK(pt) == d['j'] == PK(pn)
            n[kk] = n.get(kk, 0) + 1;same[kk] = same.get(kk, 0) + ok;dev[kk] = dev.get(kk, 0) + (d['j'] != 0)
            dn[kk] = max(dn.get(kk, 0.), a_);dr[kk] = max(dr.get(kk, 0.), b_)
            src.setdefault(kk, set()).add(dm.get('source', '2D'))
            if not ok:
                print(f'  DIFFERS {f} t {d["t"]} {kk}: taken {d["j"]}, torch {PK(pt)}, numpy {PK(pn)}, anchor {b}, '
                      f'|dq| here {a_:.2e}, in the run {b_:.2e}')
    total = sum(n.values());kinds = {'comp', 'explore', 'alloc', 'alloc/carry'}
    good = total >= need and same == n and set(n) >= kinds           # (every decision of the arm, D1's look-on too)
    if not set(n) >= kinds:
        print(f'gate (c): no decision with >= 2 options of {sorted(kinds - set(n))}')
    for kk in sorted(n):
        print(f'gate (c) {kk:13s} {n[kk]:5d} decisions with >= 2 options ({", ".join(sorted(src[kk]))}): same choice and q within '
              f'{tol[kk.split("/")[0]]:.0e} in {same[kk]}/{n[kk]}; max |q torch - q numpy| here {dn[kk]:.1e}, in the run {dr[kk]:.1e}; '
              f'taken other than option 0 in {dev[kk]}')
    print(f'gate (c): {"PASS" if good else "FAIL"} ({total} decisions with >= 2 options (need {need}), {len(decs)} missions, '
          f'{one} more with one option not counted; numpy {np.__version__}, torch {torch.__version__}; heads {meta["comp"]}, '
          f'{len(meta["explore"])}+{len(meta["alloc"])} fits)')
    return good


def _fastsim_job(a):
    """One v2 dev mission in the fast simulator with the numpy plug-ins (bridge_v2.plugins; built as test_v2.one builds a
    learned arm), every decision recorded as bridge_v2.Staged records it."""
    f, li, s, radio, npz, out = a
    sys.path.insert(0, str(P9))
    import alloc_rpi as A
    import bridge_v2 as B
    import head_train
    import planned
    from sim import load_layouts
    lay = load_layouts(str(FAST / f))[li];b = B.plugins(npz);H = b['heads'];log = []

    def ask(kind, call, rec, **kw):
        H[kind].last = None
        out_ = call()
        S, C, q, b_ = H[kind].last if H[kind].last is not None else (None, None, None, 0)
        log.append(dict(kind=kind, S=S, C=C, q=q, b=int(b_), j=rec(out_), **kw))
        return out_

    def chooser(env, uid, now, options):
        names = [now] + [x for x in options if x != now]
        return ask('comp', lambda: b['chooser'](env, uid, now, options), names.index, t=env.t, unit=uid, stay=now in options)

    def explorer(env, uid, cands):
        return ask('explore', lambda: b['explorer'](env, uid, cands), lambda c: next(i for i, x in enumerate(cands) if x is c), t=env.t, unit=uid)

    def allocator(env, uid, opts):
        return ask('alloc', lambda: b['allocator'](env, uid, opts), lambda c: 0 if c is None else next(i for i, x in enumerate(opts) if x is c),
                   t=env.t, unit=uid, **({'carry': True} if A.is_carry(opts) else {}))
    env = head_train.make_env(lay, head_train.env_seed(lay, s), radio, None, 'nominal')
    t = head_train.play(env, planned.Planned(chooser, explorer, None, allocator))
    S, C, Q = (np.empty(len(log), object) for _ in range(3))
    for i, x in enumerate(log):
        S[i], C[i], Q[i] = (np.zeros(0, np.float32) if x[k] is None else np.asarray(x[k]) for k in ('S', 'C', 'q'))
    meta = dict(npz=str(npz), numpy=np.__version__, source=f'fast simulator {len(lay["units"])} set(s)', layout=f, li=li, s=s, radio=radio,
                t=t, ok=env.success, decisions=[{k: v for k, v in x.items() if k not in ('S', 'C', 'q')} for x in log])
    np.savez(out, S=S, C=C, q=Q, meta=np.array(json.dumps(meta, default=str)))
    return f, li, radio, round(t, 1), env.success, len(log)


def fastsim(npz, out, jobs, procs=2):
    """v2 dev missions (jobs: 'layouts/F.json:LI:RADIO') in the fast simulator, the numpy plug-ins deciding, every decision
    saved to out_<n>.npz for check (the set counts 2D cannot run: staged_mj.check's way, on the fast simulator's states).
    Each decision taken there being the torch heads' too (check), the whole mission is the torch arm's."""
    from multiprocessing import Pool
    J_ = [(j.split(':')[0], int(j.split(':')[1]), 0, float(j.split(':')[2]), npz, f'{out}_{i}.npz') for i, j in enumerate(jobs)]   # (env seed 0)
    with Pool(procs, maxtasksperchild=1) as p:
        for r in p.imap_unordered(_fastsim_job, J_):
            print('fastsim', r, flush=True)


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('export', 'check', 'fastsim'));ap.add_argument('npz')
    ap.add_argument('decs', nargs='*');ap.add_argument('--final', type=int);ap.add_argument('--comp')
    ap.add_argument('--explore', default='');ap.add_argument('--alloc', default='');ap.add_argument('--need', type=int, default=100)
    ap.add_argument('--out');ap.add_argument('--procs', type=int, default=2)
    a = ap.parse_args()
    if a.cmd == 'export':
        if a.final is not None:
            r = a.final;a.comp = FINAL[0].format(r=r);ex = [FINAL[1].format(r=r, f=f) for f in range(3)];al = [FINAL[2].format(r=r, f=f) for f in range(3)]
        else:
            ex, al = a.explore.split(','), a.alloc.split(',')
        export(a.npz, a.comp, ex, al)
    elif a.cmd == 'fastsim':
        fastsim(a.npz, a.out, a.decs, a.procs)
    else:
        sys.exit(0 if check(a.npz, a.decs, a.need) else 1)
