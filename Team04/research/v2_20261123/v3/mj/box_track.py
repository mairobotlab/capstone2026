"""Where a MASCOT MuJoCo box went (failure causes, V2_LOG 51). Read-only on a run's state log.
  python -B box_track.py RUN_DIR BOX [BOX ...]
Per box: the spans (1 s steps) in which it moved > 1 cm/s, with its distance to the tower before and after."""
import json
import sys
from pathlib import Path

import numpy as np

run = Path(sys.argv[1]);st = next((run / 'state').glob('state_*.json'));h = json.loads(st.read_text())
q = np.fromfile(st.with_suffix('.f32'), np.float32).reshape(-1, h['nq'] + 1)[::int(h['hz'])]
t, q = q[:, 0] - q[0, 0], q[:, 1:]
w = h['world'];T = np.array([w['tower']['x'], w['tower']['y']]);nb = len(w['boxes']);a0 = h['nq'] - 7 * nb
for i, b in enumerate(w['boxes']):
    assert np.hypot(q[0, a0 + 7 * i] - b['x'], q[0, a0 + 7 * i + 1] - b['y']) < 0.01, f'box {i}: qpos is not the world position'
for i in map(int, sys.argv[2:]):
    xy = q[:, a0 + 7 * i:a0 + 7 * i + 2];z = q[:, a0 + 7 * i + 2];d = np.hypot(*(xy - T).T)
    mv = np.r_[False, np.hypot(*np.diff(xy, axis=0).T) > 0.01];print(f'box {i}: start tower {d[0]:.2f} m')
    k = 0
    while k < len(t):
        if mv[k]:
            e = k
            while e + 1 < len(t) and (mv[e + 1] or mv[min(e + 3, len(t) - 1)]):
                e += 1
            print(f'  {t[k - 1]:7.1f}-{t[e]:7.1f} s  moved {np.hypot(*(xy[e] - xy[k - 1])):.2f} m, z {z[k - 1]:.3f}->{z[e]:.3f}, '
                  f'tower {d[k - 1]:.2f}->{d[e]:.2f} m')
            k = e
        k += 1
    print(f'  end: tower {d[-1]:.3f} m')
