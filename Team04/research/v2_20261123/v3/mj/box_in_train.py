"""Each box in each module's body frame (+x = the module's rear, MuJoCo), V2_LOG 51: aboard boxes keep their place.
Read-only.  python -B box_in_train.py RUN_DIR T0 T1 BOX [BOX ...]   (log seconds, every 0.5 s)"""
import json
import sys
from pathlib import Path

import numpy as np

run = Path(sys.argv[1]);st = next((run / 'state').glob('state_*.json'));h = json.loads(st.read_text())
q = np.fromfile(st.with_suffix('.f32'), np.float32).reshape(-1, h['nq'] + 1);t = q[:, 0] - q[0, 0];q = q[:, 1:]
w = h['world'];a0 = h['nq'] - 7 * len(w['boxes']);adr = [0, 11, 21, 31, 42, 52][:3 * round(a0 / 31)]
for k in np.where((t >= float(sys.argv[2])) & (t <= float(sys.argv[3])))[0][::10]:
    out = []
    for b in map(int, sys.argv[4:]):
        B = q[k, a0 + 7 * b:a0 + 7 * b + 3];best = None
        for a in adr:
            x, y, qw, qz = q[k, a], q[k, a + 1], q[k, a + 3], q[k, a + 6];yaw = 2 * np.arctan2(qz, qw)
            dx, dy = B[0] - x, B[1] - y;u, v = dx * np.cos(yaw) + dy * np.sin(yaw), -dx * np.sin(yaw) + dy * np.cos(yaw)
            if best is None or np.hypot(u, v) < np.hypot(*best[1:3]):
                best = (a, u, v)
        out.append(f'box {b}: q{best[0]} u {best[1]:+.3f} v {best[2]:+.3f} z {B[2]:.3f}')
    print(f'{t[k]:7.1f}  ' + '  '.join(out))
