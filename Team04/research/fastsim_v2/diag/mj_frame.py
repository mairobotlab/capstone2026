"""A frame of a recorded MuJoCo run rendered again, with any camera (11-14): the bridge's state log (MASCOT_STATE_LOG:
state_<seed>.json the world, .f32 rows [t, qpos]) -> the same model (mascot_sim.world_scene), its state at time T, a
free camera, and with --fig1 the paper's Fig. 1 light (research/figures/fig1/stage.py: soft directional light, white
sky, 16 samples; no physics is run).
Usage (conda env mascot; MUJOCO_GL=egl, or osmesa on the CPU):
  diag/mj_frame.py STATE_PREFIX T OUT.png [--fig1] [--size W H] [--cam LOOKX LOOKY LOOKZ DISTANCE AZIMUTH ELEVATION]
  (default camera: straight above the arena, all of it in view)"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'software/simulation/source'))


def load(prefix):
    h = json.loads(Path(str(prefix) + '.json').read_text())
    return h, np.fromfile(str(prefix) + '.f32', np.float32).reshape(-1, h['nq'] + 1)


def model(world, W, H, fig1=False, fovy=30):
    """build_world's model from its XML, the offscreen buffer sized W x H; fig1: stage.py's light and sky."""
    import mujoco
    import mascot_sim as S
    mods, boxes, params, xml, _ = S.world_scene(world)
    x = S.scene(mods, boxes, params=params, weld_docked=False, extra=xml + S.seams_xml(world))
    a = '<visual><global offwidth="1920" offheight="1440"/>'
    assert a in x, 'the scene XML changed: the offscreen size is set elsewhere now'
    x = x.replace(a, f'<visual><global offwidth="{W}" offheight="{H}" fovy="{fovy}"/>' + (
        '<quality shadowsize="16384" offsamples="16"/><headlight ambient=".44 .44 .44" diffuse=".26 .26 .26" specular=".05 .05 .05"/>' if fig1 else ''))
    if fig1:
        b = '<light pos="0 0 3" dir="0 0 -1"/>'
        assert b in x, 'the scene XML changed: its light is written differently now'
        x = x.replace(b, '<light directional="true" pos="-2 -3 6" dir=".15 .30 -.94" diffuse=".40 .40 .40" specular=".10 .10 .10" castshadow="true"/>'
                         '<light directional="true" pos="3 2 5" dir="-.4 -.3 -.86" diffuse=".12 .12 .13" castshadow="false"/>')
        x = x.replace('<asset>', '<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="16" height="16"/>')
    m = mujoco.MjModel.from_xml_string(x)
    if fig1:
        m.geom_rgba[m.geom('floor').id] = (0.83, 0.84, 0.85, 1)
    else:
        S.apply_appearance(m, world.get('appearance'))
    return m, mujoco.MjData(m)


def frame(prefix, t, out, fig1=False, size=(1920, 1440), cam=None):
    import mujoco
    from PIL import Image
    h, rows = load(prefix);W, H = size
    m, d = model(h['world'], W, H, fig1)
    assert m.nq == h['nq'], f"the model has {m.nq} positions, the log {h['nq']}: not the world it was recorded in"
    row = rows[int(np.argmin(np.abs(rows[:, 0] - t)))]
    d.qpos[:] = row[1:];mujoco.mj_forward(m, d)
    c = mujoco.MjvCamera()
    if cam is None:
        sx, sy = h['world'].get('arena', {}).get('size', (6., 6.))
        c.lookat[:] = (0., 0., 0.);c.azimuth, c.elevation = 90., -89.9
        c.distance = 1.06 * max(sy / 2, sx / 2 * H / W) / math.tan(math.radians(m.vis.global_.fovy) / 2)
    else:
        c.lookat[:] = cam[:3];c.distance, c.azimuth, c.elevation = cam[3:]
    r = mujoco.Renderer(m, H, W);opt = mujoco.MjvOption();opt.geomgroup[:] = (1, 1, 1, 0, 0, 0)
    r.update_scene(d, c, opt);Image.fromarray(r.render()).save(out)
    return float(row[0])


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) < 3:
        sys.exit(__doc__)
    num = lambda flag, n: [float(v) for v in a[a.index(flag) + 1:a.index(flag) + 1 + n]] if flag in a else None
    size = num('--size', 2)
    t = frame(a[0], float(a[1]), a[2], '--fig1' in a, tuple(int(v) for v in size) if size else (1920, 1440), num('--cam', 6))
    print(f'{a[2]}: the state at t = {t:.2f} s')
