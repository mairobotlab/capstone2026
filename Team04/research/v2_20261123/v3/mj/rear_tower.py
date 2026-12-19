"""Where the tower stood from each module (body frame: +x = the module's rear, MuJoCo), V2_LOG 51. Read-only.
  python -B rear_tower.py RUN_DIR T0 T1   (log seconds)"""
import json
import sys
from pathlib import Path

import numpy as np

run = Path(sys.argv[1]);st = next((run / 'state').glob('state_*.json'));h = json.loads(st.read_text())
q = np.fromfile(st.with_suffix('.f32'), np.float32).reshape(-1, h['nq'] + 1);t = q[:, 0] - q[0, 0];q = q[:, 1:]
w = h['world'];T = np.array([w['tower']['x'], w['tower']['y']])
a0 = h['nq'] - 7 * len(w['boxes']);adr = [0, 11, 21, 31, 42, 52][:3 * round(a0 / 31)]
for k in np.where((t >= float(sys.argv[2])) & (t <= float(sys.argv[3])))[0][::int(sys.argv[4]) if len(sys.argv) > 4 else 20]:
    out = []
    for a in adr:
        x, y, qw, qz = q[k, a], q[k, a + 1], q[k, a + 3], q[k, a + 6];yaw = 2 * np.arctan2(qz, qw)
        dx, dy = T - (x, y);u, v = dx * np.cos(yaw) + dy * np.sin(yaw), -dx * np.sin(yaw) + dy * np.cos(yaw)
        out.append(f'q{a}: u {u:+.2f} v {v:+.2f}')
    print(f'{t[k]:7.1f}  ' + '  '.join(out))
