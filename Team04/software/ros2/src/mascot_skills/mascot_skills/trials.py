"""Trials of the skills for `ros2 run mascot_sim trials` (each in its own random world, judged on ground truth).

    ros2 run mascot_sim trials mascot_skills.trials:dock --seeds 0:100 --workers 12 --camera --out dock.jsonl
"""
import math
import sys

import numpy as np


def _worldgen():
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    return worldgen


def _pot():
    """MASCOT_HOOK_POT=false: dock_server without the leader's hook potentiometer (the robots run so: camera seat + pull)."""
    import os
    return ['-p', f"require_hook_pot:={os.environ.get('MASCOT_HOOK_POT', 'true')}"]


def stress():
    """The stress profile the runner was given (--stress: off, nominal, worst)."""
    import os
    return os.environ.get('MASCOT_STRESS', 'nominal')


def dock_world(seed):
    """A random world with a leader and a follower 100-250 mm behind it, within 8 mm and 5 deg of its axis (where the
    leader's tag is wholly visible). The follower's camera sits off its mount by up to 2 deg."""
    g = np.random.default_rng(40_000 + seed)
    lead, fol = ('head', 'chest') if g.random() < 0.5 else ('chest', 'abdomen')
    h = float(g.uniform(-math.pi, math.pi))
    gap, off, yaw = float(g.uniform(0.10, 0.25)), float(g.uniform(-0.008, 0.008)), math.radians(float(g.uniform(-5, 5)))
    back = 0.150 + gap
    fx, fy = -back * math.cos(h) - off * math.sin(h), -back * math.sin(h) + off * math.cos(h)
    w = _worldgen().generate(seed, robots=0, n_boxes=2, clutter=0.6, keep_clear=[(0, 0, 0.35), (fx, fy, 0.35), (fx / 2, fy / 2, 0.3)],
                             stress=stress())
    w['sensors']['net']['local'] = [fol]                   # the skill runs on the follower: its own commands stay on it
    err = lambda s: [round(float(np.clip(g.normal(0, s), -2, 2)), 2) for _ in range(3)]
    w['robots'] = {lead: dict(x=0.0, y=0.0, heading_deg=round(math.degrees(h), 2), wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)]),
                   fol: dict(x=round(fx, 4), y=round(fy, 4), heading_deg=round(math.degrees(h + yaw), 2), camera_error_deg=err(0.8),
                             wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)])}
    ce = w['robots'][fol]['camera_error_deg']
    res = [float(v) for v in g.normal(0, 0.3, 3)]                          # what the calibration leaves (eval_calibration.py: p90 about 0.5 deg)
    w['trial'] = dict(leader=lead, follower=fol, start_gap_mm=round(gap * 1000, 1), start_offset_mm=round(off * 1000, 1),
                      start_yaw_deg=round(math.degrees(yaw), 2), mount_rpy_deg=[round(ce[0] + res[0], 3), round(-ce[1] + res[1], 3), round(ce[2] + res[2], 3)])
    return w


CONFIGS = {                      # leader, its train (docked ahead of it), follower, its train (docked behind it)
    'ha': ('head', [], 'abdomen', []),                   # ABDOMEN straight behind HEAD
    'join': ('chest', ['head'], 'abdomen', []),          # ABDOMEN joins the back of a docked HEAD-CHEST
    'pair': ('head', [], 'chest', ['abdomen']),          # a docked CHEST-ABDOMEN joins behind HEAD
}


def dock_cfg_world(seed, cfg):
    """dock_world for a CONFIGS combination: the leader's train docked ahead of it, the follower's docked behind it."""
    lead, lt, fol, ft = CONFIGS[cfg]
    P = _worldgen().SPAWN_PITCH
    g = np.random.default_rng(41_000 + 1000 * list(CONFIGS).index(cfg) + seed)
    h = float(g.uniform(-math.pi, math.pi))
    gap, off, yaw = float(g.uniform(0.10, 0.25)), float(g.uniform(-0.008, 0.008)), math.radians(float(g.uniform(-5, 5)))
    back = 0.150 + gap
    fx, fy = -back * math.cos(h) - off * math.sin(h), -back * math.sin(h) + off * math.cos(h)
    pos = {lead: (0.0, 0.0, h), fol: (fx, fy, h + yaw)}
    for i, r in enumerate(lt, 1):                          # ahead of the leader, docked
        pos[r] = (P * i * math.cos(h), P * i * math.sin(h), h)
    for i, r in enumerate(ft, 1):                          # behind the follower, docked, along its heading
        pos[r] = (fx - P * i * math.cos(h + yaw), fy - P * i * math.sin(h + yaw), h + yaw)
    keep = [(x, y, 0.35) for x, y, _ in pos.values()] + [(fx / 2, fy / 2, 0.3)]
    w = _worldgen().generate(seed, robots=0, n_boxes=2, clutter=0.6, keep_clear=keep, stress=stress())
    w['sensors']['net']['local'] = [fol]
    err = lambda s_: [round(float(np.clip(g.normal(0, s_), -2, 2)), 2) for _ in range(3)]
    w['robots'] = {r: dict(x=round(x, 5), y=round(y, 5), heading_deg=round(math.degrees(hh), 2),
                           wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)]) for r, (x, y, hh) in pos.items()}
    w['robots'][fol]['camera_error_deg'] = ce = err(0.8)
    res = [float(v) for v in g.normal(0, 0.3, 3)]
    w['trial'] = dict(config=cfg, leader=lead, follower=fol, leader_train=lt, follower_train=ft, start_gap_mm=round(gap * 1000, 1),
                      start_offset_mm=round(off * 1000, 1), start_yaw_deg=round(math.degrees(yaw), 2),
                      mount_rpy_deg=[round(ce[0] + res[0], 3), round(-ce[1] + res[1], 3), round(ce[2] + res[2], 3)])
    return w


def _gap(ctx, a, b):
    """Ground truth: follower b's dock against leader a's (gap m, across m), at the dock points in 3D (train_trials._pair):
    on the worst floor's 1 mm seams a module tilted against its neighbour moves its floor-level origin while the dock stays
    put (a latched pair read 4.4 mm apart at the origins, 0.9 mm at the dock, the leader tilted 1.9 deg on a seam)."""
    from mascot_skills.train_trials import _pair
    return _pair(ctx, a, b)


def _relative(ctx, lead, fol):
    """Ground truth: the leader's base_link in the follower's floor frame (x, y m, yaw deg)."""
    xl, yl, hl = ctx.pose(lead)
    xf, yf, hf = ctx.pose(fol)
    c, s = math.cos(hf), math.sin(hf)
    dx, dy = xl - xf, yl - yf
    return c * dx + s * dy, -s * dx + c * dy, math.degrees((hl - hf + math.pi) % (2 * math.pi) - math.pi)


def dock(ctx):
    """Dock with the skill (camera only), then test the result with ground truth: docked in place, hook closed, and
    still together after a hard pull (duty 0.6 for 1 s) that the trial makes itself. The dangerous failure is the skill
    saying latched when it is not."""
    from geometry_msgs.msg import Twist
    from mascot_interfaces.action import Dock
    from rclpy.action import ActionClient
    from std_msgs.msg import Float64MultiArray
    t = ctx.world['trial']
    lead, fol = t['leader'], t['follower']
    lt, ft = t.get('leader_train', []), t.get('follower_train', [])
    joints = list(zip([*reversed(lt), lead], [*reversed(lt), lead][1:])) + list(zip([fol, *ft], ft))   # the other docked joints
    m = t['mount_rpy_deg']
    holds = [ctx.publisher(f'/{r}/cmd_vel', Twist) for r in [lead, *lt]]      # made now: a publisher needs discovery first
    duties = [ctx.publisher(f'/{r}/wheel_duty', Float64MultiArray) for r in [fol, *ft]]
    ctx.launch('mascot_skills', 'dock_server', '--ros-args', '-p', f'robot:={fol}', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]', *_pot())
    client = ActionClient(ctx.node, Dock, f'/{fol}/dock')
    ctx.wait(20.0, until=lambda: client.server_is_ready())
    if not client.server_is_ready():
        return dict(ok=False, error='dock server did not start')
    phases = []                                                     # ground truth when the skill changes phase

    def on_feedback(msg):
        f = msg.feedback
        if not phases or phases[-1]['phase'] != f.phase:
            (g, y), yw = _gap(ctx, lead, fol), _relative(ctx, lead, fol)[2]
            phases.append(dict(phase=f.phase, t=round(ctx.t, 1), skill_gap_mm=round(f.gap_mm, 1), skill_offset_mm=round(f.offset_mm, 1),
                               true_gap_mm=round(g * 1000, 1), true_offset_mm=round(y * 1000, 1), true_yaw_deg=round(yw, 2)))
    fut = client.send_goal_async(Dock.Goal(leader=lead, follower=fol, leader_train=lt, follower_train=ft), feedback_callback=on_feedback)
    ctx.wait(10.0, until=fut.done)
    handle = fut.result()
    if handle is None or not handle.accepted:
        return dict(ok=False, error='goal refused')
    rf = handle.get_result_async()
    t0 = ctx.t
    ctx.wait(150.0, until=rf.done)
    if not rf.done():
        return dict(ok=False, error='no result within 150 s', **t)
    r = rf.result().result
    x, _, yw = _relative(ctx, lead, fol)
    g, y = _gap(ctx, lead, fol)
    hook = ctx.truth_joints.get(lead, {}).get('hook_joint', float('nan'))
    # the trial's own retention check: pull hard with the leader holding
    import time as _t
    end = _t.monotonic() + 3
    while _t.monotonic() < end and not all(p.get_subscription_count() for p in holds + duties):
        ctx.spin()
    ctx.wait(1.0, every=lambda: ([p.publish(Twist()) for p in holds], [p.publish(Float64MultiArray(data=[-0.6, -0.6])) for p in duties]))
    ctx.wait(0.3, every=lambda: [p.publish(Float64MultiArray(data=[0.0, 0.0])) for p in duties])
    g2 = _gap(ctx, lead, fol)[0]
    held = g2 * 1000 < 5.0                    # still within the catch's play (a latched pair stretches about 3.3 mm)
    in_slot = abs(g) < 0.005 and abs(y) < 0.003 and abs(yw) < 2.0      # after a pull the pair sits stretched a little
    others = {f'{a}-{b}': round(_gap(ctx, a, b)[0] * 1000, 2) for a, b in joints}   # still docked?
    truth = in_slot and hook < math.radians(5) and held and all(abs(v) < 5.0 for v in others.values())
    return dict(ok=bool(r.latched and truth), other_joints_gap_mm=others, skill_latched=bool(r.latched), truly_latched=bool(truth), outcome=r.outcome, code=int(r.code),
                attempts=int(r.attempts), pull_draw_away_mm=round(float(r.pull_draw_away_mm), 2), seat_gap_mm=round(float(r.seat_gap_mm), 2),
                seat_offset_mm=round(float(r.seat_offset_mm), 2), seat_yaw_deg=round(float(r.seat_yaw_deg), 2), dock_s=round(ctx.t - t0, 1),
                end_gap_mm=round(g * 1000, 2), end_offset_mm=round(y * 1000, 2), end_yaw_deg=round(yw, 2),
                end_base_gap_mm=round((x - 0.150) * 1000, 2),
                hook_deg=round(math.degrees(hook), 1), skill_hook_deg=round(float(r.hook_deg), 2),
                skill_hook_deg_high=round(float(r.hook_deg_high), 2), held_hard_pull=bool(held), hard_pull_moved_mm=round((g2 - g) * 1000, 2), phases=phases,
                **{k: v for k, v in t.items() if k != 'mount_rpy_deg'})


dock.world = dock_world


UNDOCK = {                       # the train (head first) and the joint to split: (leader, follower)
    'hc': (['head', 'chest'], ('head', 'chest')),
    'ca': (['chest', 'abdomen'], ('chest', 'abdomen')),
    'ha': (['head', 'abdomen'], ('head', 'abdomen')),
    'hc_a': (['head', 'chest', 'abdomen'], ('chest', 'abdomen')),        # ABDOMEN leaves the back of the train
    'h_ca': (['head', 'chest', 'abdomen'], ('head', 'chest')),           # the CHEST-ABDOMEN pair leaves HEAD
}


def undock_world(seed, cfg, stuck=0.2):
    """A docked train (UNDOCK[cfg]) in a random world; in a share `stuck` of worlds the leader's hook servo is stuck."""
    train, (lead, fol) = UNDOCK[cfg]
    g = np.random.default_rng(43_000 + 1000 * list(UNDOCK).index(cfg) + seed)
    h = float(g.uniform(-math.pi, math.pi))
    P = _worldgen().SPAWN_PITCH
    pos = {r: (-P * i * math.cos(h), -P * i * math.sin(h)) for i, r in enumerate(train)}
    back = 0.15 * (len(train) - 1) + 0.3                   # room behind the train to back away into
    keep = [(x, y, 0.35) for x, y in pos.values()] + [(-back * math.cos(h), -back * math.sin(h), 0.35)]
    w = _worldgen().generate(seed, robots=0, n_boxes=2, clutter=0.6, keep_clear=keep, stress=stress())
    w['sensors']['net']['local'] = [fol]
    w['robots'] = {r: dict(x=round(x, 5), y=round(y, 5), heading_deg=round(math.degrees(h), 2),
                           wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)]) for r, (x, y) in pos.items()}
    ce = [round(float(np.clip(g.normal(0, 0.8), -2, 2)), 2) for _ in range(3)]
    w['robots'][fol]['camera_error_deg'] = ce
    fault = bool(g.random() < stuck)
    if fault:
        w['robots'][lead]['faults'] = ['hook_stuck']
    i = train.index(fol)
    res = [float(v) for v in g.normal(0, 0.3, 3)]
    w['trial'] = dict(config=cfg, leader=lead, follower=fol, leader_train=[r for r in train[:i] if r != lead], follower_train=train[i + 1:],
                      stuck_hook=fault, mount_rpy_deg=[round(ce[0] + res[0], 3), round(-ce[1] + res[1], 3), round(ce[2] + res[2], 3)])
    return w


def undock(ctx):
    """Undock with the skill, judged on ground truth. Hook working: separated (gap at least the clearance less 15 mm,
    seen by the skill), the leader's side drawn under 5 mm, the leader's hook closed, the other joints still docked.
    Hook stuck: the skill says it did not release, the leader drawn under 10 mm, the pair still docked. The dangerous
    failures: saying separated when still latched, and dragging the leader."""
    from mascot_interfaces.action import Undock
    from rclpy.action import ActionClient
    t = ctx.world['trial']
    lead, fol, lt, ft = t['leader'], t['follower'], t['leader_train'], t['follower_train']
    train = [*lt, lead, fol, *ft]
    joints = [(a, b) for a, b in zip(train, train[1:]) if (a, b) != (lead, fol)]
    m = t['mount_rpy_deg']
    ctx.launch('mascot_skills', 'dock_server', '--ros-args', '-p', f'robot:={fol}', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]', *_pot())
    client = ActionClient(ctx.node, Undock, f'/{fol}/undock')
    ctx.wait(20.0, until=lambda: client.server_is_ready() and all(r in ctx.truth for r in train))
    if not client.server_is_ready():
        return dict(ok=False, error='dock server did not start')
    ctx.wait(1.0)
    start = {r: ctx.pose(r) for r in train}
    phases = []
    fut = client.send_goal_async(Undock.Goal(leader=lead, follower=fol, leader_train=lt, follower_train=ft),
                                 feedback_callback=lambda msg: phases.append(msg.feedback.phase) if not phases or phases[-1] != msg.feedback.phase else None)
    ctx.wait(10.0, until=fut.done)
    handle = fut.result()
    if handle is None or not handle.accepted:
        return dict(ok=False, error='goal refused')
    rf = handle.get_result_async()
    t0 = ctx.t
    ctx.wait(90.0, until=rf.done)
    if not rf.done():
        return dict(ok=False, error='no result within 90 s', **{k: v for k, v in t.items() if k != 'mount_rpy_deg'})
    r = rf.result().result
    gap = _gap(ctx, lead, fol)[0] * 1000
    drawn = max(math.dist(start[x][:2], ctx.pose(x)[:2]) for x in [lead, *lt]) * 1000
    others = {f'{a}-{b}': round(_gap(ctx, a, b)[0] * 1000, 2) for a, b in joints}
    hook = math.degrees(ctx.truth_joints.get(lead, {}).get('hook_joint', float('nan')))
    if t['stuck_hook']:
        ok = (not r.separated) and drawn < 10.0 and abs(gap) < 5.0 and all(abs(v) < 5.0 for v in others.values())
    else:
        ok = r.separated and gap >= 100.0 - 15.0 and drawn < 5.0 and hook < 5.0 and all(abs(v) < 5.0 for v in others.values())
    return dict(ok=bool(ok), separated=bool(r.separated), outcome=r.outcome, code=int(r.code), attempts=int(r.attempts), skill_gap_mm=round(float(r.gap_mm), 1),
                true_gap_mm=round(gap, 1), leader_drawn_mm=round(drawn, 1), skill_leader_moved_mm=round(float(r.leader_moved_mm), 1),
                hook_deg=round(hook, 1), skill_hook_deg=round(float(r.hook_deg), 1), other_joints_gap_mm=others, undock_s=round(ctx.t - t0, 1), phases=phases,
                false_separated=bool(r.separated and gap < 20.0), **{k: v for k, v in t.items() if k != 'mount_rpy_deg'})


def undock_hc(ctx):
    return undock(ctx)


def undock_ca(ctx):
    return undock(ctx)


def undock_ha(ctx):
    return undock(ctx)


def undock_hc_a(ctx):
    return undock(ctx)


def undock_h_ca(ctx):
    return undock(ctx)


for _cfg, _fn in (('hc', undock_hc), ('ca', undock_ca), ('ha', undock_ha), ('hc_a', undock_hc_a), ('h_ca', undock_h_ca)):
    _fn.world = (lambda c: lambda seed: undock_world(seed, c))(_cfg)
    _fn.__doc__ = f'undock() for {UNDOCK[_cfg]} (the train, the joint split)'


def dock_ha(ctx):
    return dock(ctx)


def dock_join(ctx):
    return dock(ctx)


def dock_pair(ctx):
    return dock(ctx)


for _cfg, _fn in (('ha', dock_ha), ('join', dock_join), ('pair', dock_pair)):
    _fn.world = (lambda c: lambda seed: dock_cfg_world(seed, c))(_cfg)
    _fn.__doc__ = f"dock() in the '{_cfg}' combination: {CONFIGS[_cfg]} (leader, its train, follower, its train)."


def calibrate_world(seed):
    """A random world with HEAD standing alone and free: room to turn, 1.3 m clear ahead, a flat floor (no tile seams:
    bring-up is done on a prepared surface). Uncalibrated (calibrated: false): the robot as it comes to bring-up; its
    own node runs the calibration (net local)."""
    g = np.random.default_rng(48_000 + seed)
    h = float(g.uniform(-math.pi, math.pi))
    keep = [(0.0, 0.0, 0.4)] + [(d * math.cos(h), d * math.sin(h), 0.3) for d in (0.45, 0.9, 1.3)]
    w = _worldgen().generate(seed, robots=0, n_boxes=3, clutter=0.6, keep_clear=keep, size=(4.0, 6.0), stress=stress())
    w['sensors']['net']['local'] = ['head']                 # the arena 4-6 m, centred: the run stays 0.5 m off its walls
    w['robots'] = {'head': dict(x=0.0, y=0.0, heading_deg=round(math.degrees(h), 2))}
    w['calibrated'] = False
    w.pop('floor', None)                                    # bring-up on a flat floor: no tile seams
    w['trial'] = dict(tape_error_mm=round(float(g.uniform(-2.0, 2.0)), 2))    # a tape read and a mark made by hand
    return w


def _calibrate(ctx, what):
    import json
    from mascot_sim.sim_bridge import robot_stress
    from std_msgs.msg import Float64, String
    got = []
    ctx.node.create_subscription(String, '/head/calibrate/result', lambda m: got.append(json.loads(m.data)), 1)
    ctx.wait(20.0, until=lambda: 'head' in ctx.truth)
    ctx.launch('mascot_skills', 'calibrate', '--ros-args', '-p', 'robot:=head', '-p', f'what:={what}')
    w = ctx.world
    truth = {**robot_stress(w.get('stress'), w.get('seed', 0), 'head'), **w['robots']['head'].get('stress', {})}
    if what == 'wheels':                                    # the tape: a mark when it says so, measured when it says so
        tape, mark = ctx.publisher('/head/calibrate/measured_m', Float64), []

        def status(m):
            if m.data == 'mark' and not mark:
                mark.append(ctx.pose('head')[:2])
            elif m.data == 'measure' and mark:
                tape.publish(Float64(data=math.dist(mark[0], ctx.pose('head')[:2]) + w['trial']['tape_error_mm'] / 1000))
        ctx.node.create_subscription(String, '/head/calibrate/status', status, 10)
        ctx.wait(150.0, until=lambda: got)
    else:
        ctx.wait(150.0, until=lambda: got)
    if not got:
        return dict(ok=False, error='no result')
    r = got[0]
    if what == 'gyro':
        err = r['gyro_scale'] - truth.get('gyro_scale', 0.0)
        return dict(ok=abs(err) <= 0.001, err_pct=round(err * 100, 4), truth_pct=round(truth.get('gyro_scale', 0.0) * 100, 3), **r)
    from mascot_base.robot import WHEEL_RADIUS
    from mascot_sim.sim_bridge import ROLLING               # the model's wheels roll a little further than their radius
    e_true = truth.get('wheel_radius_err', [0.0, 0.0])
    err = [r[f'wheel_radius_{s}'] / (WHEEL_RADIUS * ROLLING * (1 + e)) - 1 for s, e in zip(('left', 'right'), e_true)]
    return dict(ok=max(abs(e) for e in err) <= 0.005, err_pct=[round(e * 100, 4) for e in err],
                truth_pct=[round(e * 100, 3) for e in e_true], **r)


def calibrate_gyro(ctx):
    """The gyro's scale by turns matched on the lidar (mascot_skills.calibrate), against the truth: within 0.1 %."""
    return _calibrate(ctx, 'gyro')


def calibrate_wheels(ctx):
    """The wheels' sizes by a straight run and a tape (+-2 mm), against the truth: within 0.5 % each (what the
    calibrated worst profile assumes is left; the truth itself is known to about 0.1 %: ROLLING)."""
    return _calibrate(ctx, 'wheels')


calibrate_gyro.world = calibrate_world
calibrate_wheels.world = calibrate_world
