"""Check the camera calibration procedure (mascot_perception.tags) in MuJoCo, against each camera's true mount error.

Per world of a perception_data 'boxes' set (same camera mount errors): the robot stands before an AprilTag
(36h11 ID 0, 100 mm code on a 125 mm sheet) lying on the floor 0.30-0.40 m ahead, within 30 mm of the camera's line and turned any way; floor_tilt
gives roll and pitch. Then it stands docked behind a leader; docked_yaw gives yaw. Each from 5 camera frames (image
noise differs). Prints the errors and writes <data set>/calib.json {world: [roll, pitch, yaw]} for eval_boxes.py --calib.

    python simulation/source/eval_calibration.py ~/mascot_data/boxes
"""
import json, math, multiprocessing as mp, sys, tempfile
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_perception'))
W, H = 1280, 960
SHEET, CODE = 0.125, 0.100             # 100 mm code on a 125 mm white square (a bigger sheet must lie farther: worse pitch)


def sheet_png(path):
    import cv2
    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 0, 800)
    img = cv2.copyMakeBorder(tag, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)   # 1000 px: code 800 = 100 mm of 125
    cv2.imwrite(path, img)


def one(job):
    seed, cam_err, png = job
    import mujoco, cv2, mascot_sim as S, worldgen as WG, perception_data as P
    from mascot_perception.tags import find, floor_tilt, docked_yaw
    g = np.random.default_rng(20_000 + seed)
    K = None
    # 1. floor sheet
    w = WG.generate(seed, robots=0, n_boxes=0, clutter=0.0, keep_clear=[(0, 0, 0.3), (0.35, -0.034, 0.2)])
    w['robots'] = {'head': dict(x=0.0, y=0.0, camera_error_deg=cam_err)}
    tx, ty, tyaw = g.uniform(0.30, 0.40), -0.034 + g.uniform(-0.03, 0.03), g.uniform(0, 360)   # in line with the camera (34 mm right)
    assets = f'<texture name="calib" type="2d" file="{png}"/><material name="calib" texture="calib" specular="0" shininess="0"/>'
    xml = (f'<geom name="calib_sheet" type="box" size="{SHEET / 2} {SHEET / 2} 0.0002" pos="{tx:.4f} {ty:.4f} 0.0002" '
           f'euler="0 0 {tyaw:.2f}" material="calib" contype="0" conaffinity="0"/>')
    m, d, _ = S.build_world(w, extra=xml, extra_assets=assets)
    dr = S.Driver(m, d)
    dr.servo('HEAD_gate', 0); dr.servo('HEAD_hook', 0)
    P.put(m, d, 'HEAD', 0.0, 0.0, 0.0)
    mujoco.mj_forward(m, d)
    dr.run(0.35)
    ren = mujoco.Renderer(m, H, W)
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[m.camera('HEAD_camera').id]) / 2)
    K = np.array([[f, 0, W / 2 - 0.5], [0, f, H / 2 - 0.5], [0, 0, 1]])
    tilts = []
    for _ in range(5):
        ren.update_scene(d, camera='HEAD_camera')
        img = S.camera_model(ren.render(), g, w['sensors']['camera'])
        c = find(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), want=0).get(0)
        if c is not None:
            tilts.append(floor_tilt(c, K, CODE))
    ren.close()
    if not tilts:
        return seed, None, 'floor tag not found'
    roll, pitch = np.median(np.array(tilts), 0)
    # 2. docked behind a leader (CHEST behind HEAD)
    w2 = WG.generate(seed, robots=0, n_boxes=0, clutter=0.0, keep_clear=[(0.15, 0, 0.3), (0, 0, 0.3)])
    w2['robots'] = {'head': dict(x=0.15, y=0.0), 'chest': dict(x=0.0, y=0.0, camera_error_deg=cam_err)}
    m, d, _ = S.build_world(w2)
    dr = S.Driver(m, d)
    for mod in ('HEAD', 'CHEST'):
        dr.servo(f'{mod}_hook', 0)
    dr.servo('HEAD_gate', 0)
    dr.run(0.5)
    ren = mujoco.Renderer(m, H, W)
    yaws = []
    for _ in range(5):
        ren.update_scene(d, camera='CHEST_camera')
        img = S.camera_model(ren.render(), g, w2['sensors']['camera'])
        c = find(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), want=10).get(10)
        if c is not None:
            yaws.append(docked_yaw(c, K, roll, pitch))
    ren.close()
    if not yaws:
        return seed, None, 'docked tag not found'
    return seed, [float(roll), float(pitch), float(np.median(yaws))], None


if __name__ == '__main__':
    D = Path(sys.argv[1]).expanduser()
    rows = [json.loads(l) for l in open(D / 'labels.jsonl')]
    err = {}
    for r in rows:
        err.setdefault(r['world'], r['camera_error_deg'])
    png = str(Path(tempfile.mkdtemp()) / 'calib_tag0.png')
    sheet_png(png)
    out, dev = {}, []
    with mp.get_context('spawn').Pool(12) as pool:
        for seed, est, why in pool.imap_unordered(one, [(s, e, png) for s, e in sorted(err.items())]):
            if est is None:
                print('world', seed, why)
                continue
            out[str(seed)] = est
            ce = err[seed]
            truth = (ce[0], -ce[1], ce[2])                     # worldgen (roll, pitch up +, yaw) -> FloorCamera (pitch down +)
            dev.append([e - t for e, t in zip(est, truth)])
    dev = np.abs(np.array(dev))
    print(f'{len(out)}/{len(err)} worlds calibrated; |error| p50 / p90 / max (deg): '
          + ', '.join(f'{k} {np.percentile(dev[:, i], 50):.2f} / {np.percentile(dev[:, i], 90):.2f} / {dev[:, i].max():.2f}' for i, k in enumerate(('roll', 'pitch', 'yaw'))))
    (D / 'calib.json').write_text(json.dumps(out))
