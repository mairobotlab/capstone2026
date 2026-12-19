"""v2 P9 gate (c) follow-up (V2_LOG_KO.md 23): the final heads' composition q differs torch vs numpy by up to 1.9e-5
temperature units (staged_mj.TOL comp 1e-5). Is that the arithmetic (float32 sums in another order) or the plug-in?
  (1) the same records through torch and numpy both in float64: the implementation's own difference;
  (2) per composition decision the margin of the choice (compose.pick greedy: the top two options' gap and the gap of
      q[best] - q[stay] to the tie threshold 1/30): a float32 difference below the smallest margin cannot change a choice.
Run from research/fastsim_v2 with venv-learn:  python -B p9/gate_c_fp.py [TAG]   (records of p9b/gate_c/TAG, final)"""
import glob
import json
import sys
from pathlib import Path

import numpy as np
import torch

P9 = Path(__file__).resolve().parent
sys.path.insert(0, str(P9.parent))
import joint_rpi as J  # noqa: E402
import staged_mj  # noqa: E402

TAG = sys.argv[1] if len(sys.argv) > 1 else 'final'
G = P9.parent.parent / 'v2_20261123/p9b/gate_c' / TAG
TIE = 1. / 30.                                   # (staged_mj.PICK comp: tie_s 1 s / temp 30 s)
for r in range(3):
    npz = P9 / f'npz/learned_r{r}.npz';meta = json.loads(str(np.load(npz)['meta']))
    th = J.load_comp(str(P9.parent / meta['comp'])).double()
    comp = staged_mj.load(npz)[0]
    for m in comp.m:                                 # (the numpy members in float64)
        m.layers = [(W.astype(np.float64), b.astype(np.float64)) for W, b in m.layers]
    d64 = d32 = 0.;margins = []
    for f in sorted(glob.glob(str(G / f'r{r}_w*.npz')) + glob.glob(str(G / f'fs_r{r}_*.npz'))):
        z = np.load(f, allow_pickle=True);dm = json.loads(str(z['meta']))
        for S, C, q_run, d in zip(z['S'], z['C'], z['q'], dm['decisions']):
            if not len(S) or d['kind'] != 'comp':
                continue
            S64, C64 = np.asarray(S, np.float64), np.asarray(C, np.float64)[:, :comp.cd];b = d.get('b', 0)   # (anchor, V2_LOG 24)
            with torch.no_grad():
                qt = th(torch.from_numpy(S64)[None], torch.from_numpy(C64)[None], b)[0].numpy()
            x = np.concatenate([np.broadcast_to(S64, (len(C64), len(S64))), C64], -1)
            q = np.stack([f(x)[:, 0] for f in comp.m]) - C64[:, 1] * 120. / comp.temp;qn = (q - q[:, b:b + 1]).min(0)
            d64 = max(d64, float(np.abs(qt - qn).max()));d32 = max(d32, float(np.abs(np.asarray(q_run) - qn).max()))
            p = np.array(qn, float)
            if not d['stay']:
                p[0] = -np.inf
            fin = np.sort(p[np.isfinite(p)])[::-1];j = int(np.argmax(p))
            gap = fin[0] - fin[1] if len(fin) > 1 else np.inf
            tie = abs(p[j] - p[b] - TIE) if j != b else np.inf
            margins.append(min(gap, tie))
    margins = np.array(margins)
    print(f'r{r}: {len(margins)} composition decisions; torch vs numpy both float64: max |dq| {d64:.1e}; the run\'s float32 '
          f'numpy vs float64: max {d32:.1e}; smallest choice margin {margins.min():.2e} (decisions with margin < 1e-3: '
          f'{int((margins < 1e-3).sum())}, < 1e-4: {int((margins < 1e-4).sum())})')
