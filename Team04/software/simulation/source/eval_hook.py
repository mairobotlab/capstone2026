"""Can the follower's camera tell a latched hook from an unlatched one? The pull test, in MuJoCo.

The hook is out of the follower camera's view, so engagement is judged by what it does, measured on the leader's tag
while the leader holds its place on its wheel encoders:
  1. re-seat: after the first close the hook always opens fully again, the follower pushes in (duty PUSH, 0.4 s) and the
     hook closes while it keeps pushing. A claw resting on the catch sleeve (held there by friction under the servo's
     push, it survives both a push and a hard pull, and sits only 3-5 mm short, inside the camera's +-1.5 mm range error)
     is freed and drops over the catch; a latched hook latches again.
  2. pull: then the follower pulls back hard (duty PULL, 0.6 s, as hard as the dock scenario's tug of war). Latched, the
     tag stays put (the catch has under 1 mm of play); not latched, it draws away. A difference over a second with the
     same camera, so its calibration bias cancels. Judged only on the camera (mascot_perception.tags on noisy renders, 10 frames a second, the camera's mount
off by up to 2 deg and calibrated to within about half a degree). The truth is the catch itself: held while its sleeve
centre stays within 25.9 mm of the hook pivot and 15 deg of the claw, the hook above -10 deg (dock scenario's rule).

Start states, per pair (HEAD+CHEST, CHEST+ABDOMEN):
  latched    docked, hook closed
  pulled_in  follower 0.7-2 mm short, hook closed: its lead-in draws the catch in (it latches)
  on_sleeve  follower 3-5 mm short, hook closed: the claw rests on the sleeve at about -18 deg
  over       follower 8-16 mm short, hook closed: it closes fully in front of the catch, holding nothing
  open       docked, hook left open (a servo that did not move)

    python simulation/source/eval_hook.py --trials 200
"""
import argparse, json, math, multiprocessing as mp, sys, collections
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_perception'))
W, H = 1280, 960
STATES = ('latched', 'pulled_in', 'on_sleeve', 'over', 'open')
MOVED_MM = 10.0                   # the pull test: drew away more than this = not latched (latched <= 4, not latched >= 105)
PULL = 0.5                        # follower duty backwards during the test
PUSH = 0.3                        # follower duty forward during the seating push


def trial(job):
    k, seed = job
    import mujoco, cv2, mascot_sim as S, worldgen as WG, run_scenarios as RS
    from mascot_base.robot import TAG_IDS
    from mascot_perception.camera import FloorCamera
    from mascot_perception.tags import find, leader_pose
    g = np.random.default_rng(30_000 + seed)
    state = STATES[k % len(STATES)]
    lead, fol = ('head', 'chest') if g.random() < 0.5 else ('chest', 'abdomen')
    L, F = lead.upper(), fol.upper()
    short = {'latched': 0.0, 'open': 0.0, 'pulled_in': g.uniform(0.0007, 0.002), 'on_sleeve': g.uniform(0.003, 0.005), 'over': g.uniform(0.008, 0.016)}[state]
    ce = [float(np.clip(g.normal(0, 0.8), -2, 2)) for _ in range(3)]
    w = WG.generate(seed, robots=0, n_boxes=0, clutter=0.0, keep_clear=[(0.15, 0, 0.3), (-0.02, 0, 0.3)])
    w['robots'] = {lead: dict(x=0.150, y=0.0), fol: dict(x=-short, y=0.0, camera_error_deg=ce)}
    m, d, _ = S.build_world(w)
    dr = S.Driver(m, d)
    for mod in (L, F):
        for part in ('gate', 'hook'):
            if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:
                dr.servo(f'{mod}_{part}', 0)
    hj = m.jnt_qposadr[m.joint(f'{L}_hook').id]
    if state in ('pulled_in', 'on_sleeve', 'over'):            # start open, then close onto the catch
        d.qpos[hj] = math.radians(-75)
        d.ctrl[m.actuator(f'{L}_hook').id] = math.radians(-75)
        dr.servo(f'{L}_hook', -75)
        mujoco.mj_forward(m, d)
        dr.run(0.3)
        dr.servo(f'{L}_hook', 0)
    if state == 'open':
        dr.servo(f'{L}_hook', -75)
    hold = RS.Hold(m, d, L)

    def run(sec):
        for _ in range(int(round(sec / 0.005))):
            dr.step(10)
            hold()
    run(1.0)
    ren = mujoco.Renderer(m, H, W)
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[m.camera(f'{F}_camera').id]) / 2)
    K = np.array([[f, 0, W / 2 - 0.5], [0, f, H / 2 - 0.5], [0, 0, 1]])
    resid = g.normal(0, 0.3, 3)                                 # what calibration leaves (eval_calibration.py: p90 ~0.5 deg)
    cam = FloorCamera(K, mount_rpy_deg=(ce[0] + resid[0], -ce[1] + resid[1], ce[2] + resid[2]))

    def look():
        ren.update_scene(d, camera=f'{F}_camera')
        img = S.camera_model(ren.render(), g, w['sensors']['camera'])
        c = find(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), want=TAG_IDS[lead]).get(TAG_IDS[lead])
        return None if c is None else leader_pose(c, cam)[0]

    li, fi = m.body(L).id, m.body(F).id

    def held():                                                 # the catch sleeve in the claw (run_scenarios.dock's rule)
        R, Rf = d.xmat[li].reshape(3, 3), d.xmat[fi].reshape(3, 3)
        c = R.T @ (d.xpos[fi] + Rf @ np.array([0.007, -0.028, 0.088]) - d.xpos[li])
        r = math.hypot(c[0] - 0.132, c[2] - 0.088)
        ang = math.degrees(math.atan2(c[2] - 0.088, c[0] - 0.132)) - math.degrees(d.qpos[hj])
        return r < 0.0259 and abs(ang) < 15 and math.degrees(d.qpos[hj]) > -10
    import perception_data as PD
    frames = lambda n: [x for x in (look() for _ in range(n)) if x is not None]
    x0 = frames(5)
    true_seat = (PD.in_robot(PD.base_pose(m, d, F), *PD.base_pose(m, d, L)[:2])[0] - 0.150) * 1000
    hook = (lambda deg: None) if state == 'open' else (lambda deg: dr.servo(f'{L}_hook', deg))   # 'open': a dead servo
    hook(-75)                                                   # 1. re-seat: open fully,
    run(0.4)
    for _ in range(4):                                          #    push in (module forward is -x: - duty is forward),
        dr.drive(F, -PUSH, -PUSH)
        run(0.1)
    hook(0)                                                     #    close while still pushing
    for _ in range(5):
        dr.drive(F, -PUSH, -PUSH)
        run(0.1)
    dr.drive(F, 0.0, 0.0)
    run(0.3)
    x1 = frames(5)
    ok = held()
    during = []
    for i in range(6):                                          # 2. pull back hard, a frame every 0.1 s
        dr.drive(F, PULL, PULL)
        run(0.1)
        ok = ok and held()
        x = look()
        if x is not None and i >= 3:
            during.append(x)
    dr.drive(F, 0.0, 0.0)
    ren.close()
    moved = (float(np.linalg.norm(d.xpos[li] - d.xpos[fi])) - 0.150) * 1000
    if len(x0) < 3 or len(x1) < 3 or len(during) < 2:
        verdict, pushed, seen = 'no tag', None, None
    else:
        pushed = (np.median(x0) - np.median(x1)) * 1000        # came closer during the push
        seen = (np.median(during) - np.median(x1)) * 1000       # drew away during the pull
        verdict = 'latched' if seen < MOVED_MM else 'not latched'
    truth = 'latched' if ok else 'not latched'
    return dict(seed=seed, state=state, pair=f'{L}+{F}', short_mm=round(short * 1000, 2), hook_deg=round(math.degrees(d.qpos[hj]), 1),
                truly_moved_mm=round(moved, 2), true_seat_mm=round(float(true_seat), 2),
                camera_push_mm=None if pushed is None else round(float(pushed), 2), camera_pull_mm=None if seen is None else round(float(seen), 2),
                truth=truth, verdict=verdict)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--trials', type=int, default=200)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    rows = []
    with mp.get_context('spawn').Pool(12) as pool:
        for r in pool.imap_unordered(trial, [(k, k) for k in range(a.trials)]):
            rows.append(r)
    conf = collections.Counter((r['state'], r['truth'], r['verdict']) for r in rows)
    print(f'{len(rows)} pull tests. (start state, truth, camera verdict): count')
    for key in sorted(conf):
        print(f'  {key}: {conf[key]}')
    wrong = [r for r in rows if r['verdict'] != 'no tag' and r['verdict'] != r['truth']]
    print(f'camera verdict wrong: {len(wrong)}; no tag seen: {sum(r["verdict"] == "no tag" for r in rows)}')
    lat = [r['camera_pull_mm'] for r in rows if r['truth'] == 'latched' and r['camera_pull_mm'] is not None]
    unl = [r['camera_pull_mm'] for r in rows if r['truth'] == 'not latched' and r['camera_pull_mm'] is not None]
    if lat and unl:
        print(f'camera-measured draw-away: latched max {max(lat):.2f} mm (p99 {np.percentile(lat, 99):.2f}); not latched min {min(unl):.2f} mm')
    for r in wrong[:10]:
        print('  WRONG', r)
    if a.out:
        Path(a.out).write_text('\n'.join(json.dumps(r) for r in rows) + '\n')
