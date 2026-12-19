"""Mission trials for `ros2 run mascot_sim trials` (each in its own random world, judged on ground truth).

    ros2 run mascot_sim trials mascot_mission.trials:mission --seeds 0:100 --workers 8 --camera --node "<mission nodes>"
    ros2 run mascot_sim trials mascot_mission.trials:smoke --seeds 0:4 --workers 4        # judge plumbing, no robots move
    ros2 run mascot_sim trials mascot_mission.trials:m1 --seeds 0:24 --workers 2 --camera --stall 10000   # M1, the skills
    MASCOT_BOXES=5 MASCOT_TOWER_CLEAR=1.0 ros2 run mascot_sim trials mascot_mission.trials:plan --seeds 1:2 --workers 1 \
        --camera --stall 7200      # the planner, as the final evaluation ran it
"""
import functools
import itertools
import math
import os
import sys

from mascot_mission.judge import Judge, StandErrors, dangers, tilt_deg


def mission_world(seed):
    """A random world as worldgen makes it (docked train, 2-6 boxes, tower, clutter; the runner's stress profile),
    without the boxes that start within 1 m of the tower: those would need no transport. If that removes every box,
    the one farthest from the tower stays. Every box then stands MASCOT_BOX_CLEAR (default 0.5 m, the operating rule;
    0: the worlds as before 2026-10-14) from walls and furniture (worldgen.boxes_clear moves those that do not).
    MASCOT_BOXES=n: n boxes of random tiers (the user's evaluation from 2026-10-15: 5), none left out: those within 1 m
    of the tower are moved instead. MASCOT_TOWER_CLEAR=d: the tower d m or more from walls and furniture (the user's,
    2026-10-15: 1.0; worldgen.tower_clear), then the boxes cleared of it."""
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    n = int(os.environ.get('MASCOT_BOXES', '0'))
    w = worldgen.generate(seed, n_boxes=n or None, stress=os.environ.get('MASCOT_STRESS', 'nominal'))
    t = (w['tower']['x'], w['tower']['y'])
    if not n:
        far = [b for b in w['boxes'] if math.dist((b['x'], b['y']), t) > 1.0]
        w['boxes'] = far or [max(w['boxes'], key=lambda b: math.dist((b['x'], b['y']), t))]
    tclear = float(os.environ.get('MASCOT_TOWER_CLEAR', '0'))
    if tclear > 0:
        worldgen.tower_clear(w, seed, tclear)
    clear = float(os.environ.get('MASCOT_BOX_CLEAR', '0.5'))
    if clear > 0 or n:
        worldgen.boxes_clear(w, seed, clear, near_tower=bool(n))
        boxes_loadable(w, seed, worldgen)
    return w


def true_grid(w):
    """The world's walls and furniture as things on a fully seen grid (sim2d.World2D's segments and circles; the
    boxes and the tower are the planner's objects)."""
    import numpy as np
    from mascot_mission.grid import Grid
    from mascot_mission.sim2d import World2D
    W = World2D.from_world(w, robot_poses={})
    sx, sy = w['arena']['size']
    g = Grid(half=max(sx, sy) / 2 + 0.5)
    c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
    X, Y = np.meshgrid(c, c, indexing='ij')
    near = g.res * math.sqrt(0.5)                     # (a cell an edge passes through)
    occ = (np.abs(X) > sx / 2) | (np.abs(Y) > sy / 2)
    for (x1, y1, x2, y2), tag in zip(W.seg, W.seg_tag):
        if not (tag.startswith('box') or tag == 'tower'):
            ex, ey = x2 - x1, y2 - y1
            t = np.clip(((X - x1) * ex + (Y - y1) * ey) / max(ex * ex + ey * ey, 1e-12), 0.0, 1.0)
            occ |= np.hypot(X - (x1 + t * ex), Y - (y1 + t * ey)) <= near
    for x, y, r in W.cir:
        occ |= np.hypot(X - x, Y - y) <= r + near
    g.seen[:] = True
    g.lo[occ], g.near[occ] = 3.0, True
    return g


def loadable(w, i, grid, margin=False):
    """Whether the docked train, from where it starts, reaches a pose LoadBox starts from at box i (plan.facing, as
    the mission asks it: the line within LoadBox's face limit, room to tip it, drive over it and back up), on the
    world as it is: every wall and leg known, its faces exact, nothing unseen. margin: for a new spot, a line within
    10 deg of a face's normal (aim LINE_ERR), clear of the band up to 15 LoadBox may refuse (as the camera sees the
    faces, 5 deg off: calibration world 113, a box 0.15 m off the corner passed on that band only). Without it the
    worlds5 boxes all pass (every one loaded in MuJoCo) and the calibration worlds' four no train could load fail."""
    import numpy as np
    from mascot_mission.plan import LINE_ERR, REFUSE_S, Body, Planner, facing, facing_align
    from mascot_mission.sim2d import BOX_LEN
    b, h, body = w['boxes'][i], w['robots']['head'], Body(3)
    a = math.radians(h['heading_deg'])
    start = (h['x'] - body.head_offset() * math.cos(a), h['y'] - body.head_offset() * math.sin(a), a)
    xy = (b['x'], b['y'])
    objs = [(o['x'], o['y'], 0.065) for o in w['boxes']] + [(w['tower']['x'], w['tower']['y'], 0.06)]
    goal = facing(xy, BOX_LEN[b['tier']], face=math.radians(b.get('heading_deg', 0.0)) % (math.pi / 2),
                  aim=LINE_ERR if margin else 0.0)
    P = Planner(grid, body)
    res = P.search(start, goal, objs, facing_align(xy, body))
    if not res['ok'] or not margin:
        return res['ok']
    x, y, a = res['states'][-2] if len(res['states']) > 1 and res['states'][-1][:2] == res['states'][-2][:2] else res['states'][-1]
    return goal(P, *(np.array([v]) for v in (x, y, a)))[0] < REFUSE_S    # (the state it ends on: a line in the band
                                                                         # costs REFUSE_S)


def boxes_loadable(w, seed, worldgen, tries=400):
    """The user's rule (2026-10-16: no box where the robot cannot get in, between a wall and a chair): a box the docked
    train cannot load (loadable) moves to a random spot that keeps worldgen.boxes_clear's rules and is loadable, drawn
    from its own stream (seed, 8), so the rest of the world stays as it was (worlds5: no box moved; the calibration
    worlds 101-120: the four no train could load, by a corner and a chair or by a wall and chairs). Returns the
    indices of the boxes moved."""
    import numpy as np
    g, grid = np.random.default_rng([int(seed), 8]), true_grid(w)
    sx, sy = w['arena']['size']
    robots = [(r['x'], r['y']) for r in w['robots'].values()]
    t = (w['tower']['x'], w['tower']['y'])
    moved = []
    for i, b in enumerate(w['boxes']):
        if loadable(w, i, grid):
            continue
        for _ in range(tries):
            p = (float(g.uniform(-sx / 2 + 0.5, sx / 2 - 0.5)), float(g.uniform(-sy / 2 + 0.5, sy / 2 - 0.5)))
            if (worldgen.clearance(w, p) < 0.5 or math.dist(p, t) < 1.0 or any(math.dist(p, q) < 0.6 for q in robots)
                    or any(math.dist(p, (o['x'], o['y'])) < 0.61 for j, o in enumerate(w['boxes']) if j != i)):
                continue
            was = b['x'], b['y']
            b['x'], b['y'] = round(p[0], 4), round(p[1], 4)
            if not worldgen.check(w) and loadable(w, i, grid, margin=True):
                moved.append(i)
                break
            b['x'], b['y'] = was
        else:
            raise RuntimeError(f'world {seed}: no loadable spot for box {i}')
    return moved


def mission(ctx, timeout=1200.0):
    """Runs until every box is delivered (judge.Judge), something dangerous happens (judge.dangers), or `timeout`
    sim seconds pass. The robots are driven by whatever nodes the runner started (--node); this function only watches."""
    from visualization_msgs.msg import MarkerArray
    boxes = {}
    ctx.node.create_subscription(MarkerArray, '/sim/markers', lambda m: boxes.update(
        {mk.id: (mk.pose.position.x, mk.pose.position.y) for mk in m.markers if mk.ns == 'boxes'}), 2)
    robots = list(ctx.world['robots'])
    n = len(ctx.world['boxes'])
    if not ctx.wait(5.0, until=lambda: len(boxes) == n and all(r in ctx.truth for r in robots)):
        return dict(ok=False, error='no ground truth for the boxes or robots')
    j = Judge((ctx.world['tower']['x'], ctx.world['tower']['y']), n)
    arena = tuple(s / 2 for s in ctx.world['arena']['size'])
    t0, bad = ctx.t, []

    def done():
        poses = {r: ctx.pose(r) for r in robots}
        q = {r: ctx.truth[r].pose.pose.orientation for r in robots}
        bad.extend(x for x in dangers(poses, {r: tilt_deg((o.w, o.x, o.y, o.z)) for r, o in q.items()}, arena) if x not in bad)
        return j.update(ctx.t, dict(boxes), poses) or bool(bad)

    finished = ctx.wait(timeout, until=done)
    return dict(ok=finished and not bad, delivered=j.count(), boxes=n, time_s=round(ctx.t - t0, 1), dangers=bad)


mission.world = mission_world
smoke = functools.partial(mission, timeout=20.0)       # nothing drives the robots: expect 0 delivered, no dangers
smoke.world = mission_world


def survey_world(seed):
    """mission_world, each robot's camera mount known to within the 0.3 deg a calibration leaves and its own nodes
    on it (net local), as mascot_skills.train_trials.train_world makes them."""
    import numpy as np
    w = mission_world(seed)
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(47_000 + seed)
    for r, c in w['robots'].items():
        res, ce = g.normal(0, 0.3, 3), c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    return w


def _launch_module(ctx, module, *params):
    """ctx.launch for a node run as `python -m module` (the mission node is not installed as an executable yet)."""
    import subprocess
    import tempfile
    from pathlib import Path
    from mascot_sim.trials import _note_pid
    log = open(Path(ctx.workdir or tempfile.gettempdir()) / f'node{len(ctx.procs)}.log', 'w')
    fd = os.environ.get('MASCOT_DOMAIN_LOCK_FD')
    ctx.procs.append(subprocess.Popen([sys.executable, '-m', module, '--ros-args', '-p', 'use_sim_time:=true', *params],
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                      env=dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_LOGGING_BUFFERED_STREAM='0'),
                                      pass_fds=(int(fd),) if fd else ()))
    _note_pid(ctx.workdir, ctx.procs[-1].pid)
    return ctx.procs[-1]


def survey(ctx, timeout=2400.0):
    """The mission node in survey mode on the docked train (train agents, HEAD's objects node): it finds the tower and
    every box and goes where LoadBox would start for each box, then Unload at the tower; it loads nothing. Judged on
    the truth at each 'visit' it announces: LoadBox's precondition (HEAD 0.3-1.0 m from the true box, within 20 deg,
    the tier right), Unload's (the tower behind the rear end, UNLOAD_GAP + 0.03-0.75 m, within 15 deg). Fails on a
    box or tower missed, a visit off its precondition, a box that is not there, a box moved (driven into), a robot
    tipped or out of the arena."""
    import json
    from mascot_skills.train_trials import _agents
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from mascot_mission.plan import UNLOAD_GAP
    w = ctx.world
    got = _agents(ctx)
    if got is None:
        return dict(ok=False, error='no ground truth')
    members, _ = got
    m = w['robots'][members[0]]['mount_rpy_deg']
    ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', f'robot:={members[0]}', '-p', f'train:=[{",".join(members)}]',
               '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]')
    boxes0, boxes, events, visits = {}, {}, [], []

    def marks(msg):
        for mk in msg.markers:
            if mk.ns == 'boxes':
                boxes[mk.id] = (mk.pose.position.x, mk.pose.position.y)
                boxes0.setdefault(mk.id, boxes[mk.id])

    def event(msg):
        e = json.loads(msg.data)
        events.append(e)
        if e['what'] == 'visit':
            visits.append((e, {r: ctx.pose(r) for r in members}))
    ctx.node.create_subscription(MarkerArray, '/sim/markers', marks, 2)
    ctx.node.create_subscription(String, '/mission/event', event, 50)
    head0 = ctx.pose(members[0])                      # the mission's map frame: HEAD where it starts
    _launch_module(ctx, 'mascot_mission.mission_node', '-p', 'sets:=1', '-p', 'survey:=true',   # (v2 P9: no box count)
                   '-p', f'members:=[{",".join(members)}]', '-p', f'dump:={os.path.join(ctx.workdir or "/tmp", "mission_end.npz")}')
    arena = tuple(s / 2 for s in w['arena']['size'])
    t0, bad = ctx.t, []

    def done():
        poses = {r: ctx.pose(r) for r in members}
        q = {r: ctx.truth[r].pose.pose.orientation for r in members}
        bad.extend(x for x in dangers(poses, {r: tilt_deg((o.w, o.x, o.y, o.z)) for r, o in q.items()}, arena) if x not in bad)
        return any(e['what'] == 'end' for e in events) or bool(bad)
    ctx.wait(timeout, until=done)
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    T = (w['tower']['x'], w['tower']['y'])
    truth = [(b['x'], b['y'], b['tier']) for b in w['boxes']]
    reached, off, false, tower = set(), [], [], None
    c, s0 = math.cos(head0[2]), math.sin(head0[2])
    for e, poses in visits:
        xy = (head0[0] + c * e['xy'][0] - s0 * e['xy'][1], head0[1] + s0 * e['xy'][0] + c * e['xy'][1])   # into the world
        if e['kind'] == 'box':
            j = min(range(len(truth)), key=lambda i: math.dist(truth[i][:2], xy))
            if math.dist(truth[j][:2], xy) > 0.20:
                false.append([round(v, 3) for v in xy])
                continue
            h = poses[members[0]]
            d = math.dist(h[:2], truth[j][:2])
            brg = math.degrees(wrap(math.atan2(truth[j][1] - h[1], truth[j][0] - h[0]) - h[2]))
            if 0.30 <= d <= 1.0 and abs(brg) <= 20.0 and e['tier'] == truth[j][2]:
                reached.add(j)
            else:
                off.append(dict(box=j, d=round(d, 3), bearing=round(brg, 1), tier=e['tier'], true_tier=truth[j][2]))
        else:
            r = poses[members[-1]]
            rear = (r[0] - 0.075 * math.cos(r[2]), r[1] - 0.075 * math.sin(r[2]))
            D = math.dist(rear, T)
            brg = math.degrees(wrap(math.atan2(T[1] - rear[1], T[0] - rear[0]) - r[2] - math.pi))
            tower = dict(d=round(D, 3), bearing=round(brg, 1), ok=UNLOAD_GAP + 0.03 <= D <= UNLOAD_GAP + 0.75 and abs(brg) <= 15.0)
    moved = sorted(i for i in boxes if math.dist(boxes[i], boxes0[i]) > 0.02)
    end = next((e['why'] for e in events if e['what'] == 'end'), 'no end (timeout)')
    ok = len(reached) == len(truth) and tower is not None and tower['ok'] and not false and not off and not moved and not bad
    return dict(ok=ok, end=end, time_s=round(ctx.t - t0, 1), boxes=len(truth), reached=len(reached), off=off, false=false,
                tower=tower, bumped=moved, dangers=bad, events=len(events), last=events[-8:])


survey.world = survey_world


def m1(ctx, timeout=4000.0, one_per_trip=False, d3=False, planned=False):
    """M1 whole on the docked train: its train agents, HEAD's objects node, the skills' servers (LoadBox on HEAD with
    its camera's calibration, Unload on ABDOMEN with its lidar's zero, as their own trials start them) and the mission
    node. Runs until the mission ends and the judge has had its dwell, something dangerous happens, or `timeout` sim
    seconds. Judged on the truth: every box within 0.5 m of the tower, still 3 s, not aboard (judge.Judge); no robot
    tipped or out of the arena (judge.dangers); how near the train came to the tower (a contact: < 0); how far the
    mission's pose (/mission/pose, each time it changes, the train standing) was from the truth (loc_err); a module's
    footprint (judge.MODULE_HALF) over a wall, the tower or furniture (sim2d.body_hits, as the 2D trials judge: the
    first sim second of each); where every box ended (a box displaced but not delivered: driven into, or a load gone
    wrong). d3 (M2, m2.run_d3): every robot's objects node (a unit looks with its front robot's camera) and the Dock
    servers on CHEST and ABDOMEN (the followers) too; two robots not docked to each other touching (their footprints,
    0.15 x 0.24 m less 2 mm a side; docked pairs from the mission's DOCKING, DOCK and UNDOCK notes) fails it."""
    import json
    from mascot_skills.train_trials import _agents
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from mascot_mission.judge import MODULE_HALF
    from mascot_mission.sim2d import World2D, body_hits, rects_overlap
    w = ctx.world
    got = _agents(ctx)
    if got is None:
        return dict(ok=False, error='no ground truth')
    members, _ = got
    head, rear = members[0], members[-1]
    m = w['robots'][head]['mount_rpy_deg']
    mount = f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]'
    ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', f'robot:={head}', '-p', f'train:=[{",".join(members)}]', '-p', mount)
    ctx.launch('mascot_skills', 'load_server', '--ros-args', '-p', f'robot:={head}', '-p', mount)
    ctx.launch('mascot_skills', 'unload_server', '--ros-args', '-p', f'robot:={rear}',
               '-p', f"laser_yaw_deg:={w['robots'][rear].get('lidar_yaw_error_deg', 0.0)}")
    for r in members[1:] if d3 else ():
        c = w['robots'][r]['mount_rpy_deg']
        ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', f'robot:={r}', '-p', f'train:=[{r}]',
                   '-p', f'mount_rpy_deg:=[{c[0]},{c[1]},{c[2]}]')
        ctx.launch('mascot_skills', 'dock_server', '--ros-args', '-p', f'robot:={r}', '-p', f'mount_rpy_deg:=[{c[0]},{c[1]},{c[2]}]')
    boxes0, boxes, events = {}, {}, []
    docked, docking, between = set(zip(members, members[1:])), set(), {}       # (d3: robots touching robots)

    def marks(msg):
        for mk in msg.markers:
            if mk.ns == 'boxes':
                boxes[mk.id] = (mk.pose.position.x, mk.pose.position.y)
                boxes0.setdefault(mk.id, boxes[mk.id])
    ctx.node.create_subscription(MarkerArray, '/sim/markers', marks, 2)
    trace = []                                        # at each skill's end: every box's true place and HEAD's, so a
                                                      # box left far afterwards can be traced to the skill that did it

    def event(msg):
        e = json.loads(msg.data)
        events.append(e)
        if e['what'] in ('DOCKING', 'DOCK'):              # the follower's front against the leader's rear, true: where
            rel = relative(compose(ctx.pose(e['lead'][-1]), (-0.075, 0.0, 0.0)),    # Dock started and where it left it
                           compose(ctx.pose(e['fol'][0]), (0.075, 0.0, 0.0)))       # (seed 41: C's Dock behind H failed
            e['truth'] = dict(gap_mm=round(-rel[0] * 1000, 1), off_mm=round(rel[1] * 1000, 1),   # twice at the merge)
                              yaw_deg=round(math.degrees(rel[2]), 2))
        if e['what'] in ('DOCKING', 'DOCK', 'UNDOCK'):
            pair = (e['lead'][-1], e['fol'][0])
            docking.discard(pair)
            if e['what'] == 'DOCKING':
                docking.add(pair)
            elif e['what'] == 'DOCK' and e.get('code') == 'OK':
                docked.add(pair)
            elif e['what'] == 'UNDOCK' and e.get('code') == 'OK':
                docked.discard(pair)
        if e['what'] in ('load', 'unload'):
            trace.append(dict(t=round(ctx.t, 1), what=e['what'], code=e.get('code'), boxes={i: [round(v, 3) for v in p] for i, p in boxes.items()},
                              head=[round(v, 3) for v in ctx.pose(head)]))
    ctx.node.create_subscription(String, '/mission/event', event, 50)
    from geometry_msgs.msg import PoseStamped
    from mascot_mission.localize import compose, relative
    head0 = ctx.pose(head)                            # the map: HEAD where it starts
    stands = StandErrors(keep=bool(os.environ.get('MASCOT_TRACE')))

    def est(msg):                                     # where the mission had HEAD, against where it was
        q = msg.pose.orientation
        e = (msg.pose.position.x, msg.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        tw = ctx.truth[head].twist.twist
        if abs(tw.linear.x) > 0.01 or abs(tw.angular.z) > 0.02:    # moving: its odometry since, not a stand's
            return
        t = relative(head0, ctx.pose(head))
        d, a = math.dist(e[:2], t[:2]), abs(math.degrees((e[2] - t[2] + math.pi) % (2 * math.pi) - math.pi))
        tilt = []                                     # (traced: every member's roll and pitch, deg)
        for r in members if os.environ.get('MASCOT_TRACE') else ():
            q = ctx.truth[r].pose.pose.orientation
            tilt += [math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))),
                     math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))]
        stands.add(ctx.t, d, a, [round(ctx.t, 2)] + [round(v, 4) for v in (*e, *t)] + [round(v, 2) for v in tilt])
    ctx.node.create_subscription(PoseStamped, '/mission/pose', est, 10)
    n = len(w['boxes'])
    if not ctx.wait(10.0, until=lambda: len(boxes) == n):
        return dict(ok=False, error='no ground truth for the boxes')
    _launch_module(ctx, 'mascot_mission.mission_node', '-p', 'sets:=1', '-p', f'members:=[{",".join(members)}]',   # (v2 P9)
                   '-p', f'dump:={os.path.join(ctx.workdir or "/tmp", "mission_end.npz")}',
                   '-p', f'one_per_trip:={str(one_per_trip).lower()}', '-p', f'd3:={str(d3).lower()}',
                   '-p', f'planned:={str(planned).lower()}',
                   '-p', f"trace:={'true' if os.environ.get('MASCOT_TRACE') else 'false'}")   # (mission_node trace)
    T = (w['tower']['x'], w['tower']['y'])
    j = Judge(T, n)
    arena = tuple(s / 2 for s in w['arena']['size'])
    t0, bad, near, ended = ctx.t, [], [math.inf], []
    W, touched = World2D.from_world(dict(w, boxes=[]), robot_poses={}), {}      # walls, the tower, furniture
    still, last_t = {r: 0.0 for r in members}, [ctx.t]   # s each robot stood still (truth: under 1 cm/s, 0.02 rad/s)

    def done():
        if not ended:
            for r in members:
                tw = ctx.truth[r].twist.twist
                still[r] += (ctx.t - last_t[0]) * (math.hypot(tw.linear.x, tw.linear.y) < 0.01 and abs(tw.angular.z) < 0.02)
        last_t[0] = ctx.t
        poses = {r: ctx.pose(r) for r in members}
        q = {r: ctx.truth[r].pose.pose.orientation for r in members}
        bad.extend(x for x in dangers(poses, {r: tilt_deg((o.w, o.x, o.y, o.z)) for r, o in q.items()}, arena) if x not in bad)
        for x, y, a in poses.values():                     # the tower (50 mm square, any heading) to each module
            u, v = (T[0] - x) * math.cos(a) + (T[1] - y) * math.sin(a), -(T[0] - x) * math.sin(a) + (T[1] - y) * math.cos(a)
            near[0] = min(near[0], math.hypot(max(abs(u) - MODULE_HALF[0], 0.0), max(abs(v) - MODULE_HALF[1], 0.0)) - 0.0354)
            for tag in body_hits(W, x, y, a, 2 * MODULE_HALF[0], 2 * MODULE_HALF[1]):
                touched.setdefault(str(tag), round(ctx.t - t0, 1))
        for r1, r2 in itertools.combinations(members, 2) if d3 else ():
            if (r1, r2) not in docked | docking and (r2, r1) not in docked | docking and \
                    rects_overlap(poses[r1], 0.146, 0.236, poses[r2], 0.146, 0.236):
                between.setdefault(f'{r1}-{r2}', round(ctx.t - t0, 1))
        all_in = j.update(ctx.t, dict(boxes), poses)
        if any(e['what'] == 'end' for e in events) and not ended:
            ended.append(ctx.t)
        return bool(bad) or all_in or bool(ended and ctx.t - ended[0] > j.dwell + 2.0)
    ctx.wait(timeout, until=done)
    loc = stands.finish()
    end = next((e['why'] for e in events if e['what'] == 'end'),
               'judged delivered (before the mission ended)' if j.count() == n else 'no end (timeout)')
    far = {i: round(math.dist(boxes[i], T), 3) for i in boxes}
    displaced = sorted(i for i in boxes if not j.delivered.get(i) and math.dist(boxes[i], boxes0[i]) > 0.02)
    ok = j.count() == n and not bad and near[0] > 0.0 and not touched and not between
    return dict(ok=ok, end=end, time_s=round(ctx.t - t0, 1), boxes=n, delivered=j.count(), far=far, displaced=displaced,
                tower_clearance=round(near[0], 3), touched=touched, between=between, loc_err=loc, dangers=bad,
                still_s={r: round(s, 1) for r, s in still.items()},
                events=len(events), trace=trace, docks=[e for e in events if e['what'] in ('DOCKING', 'DOCK', 'UNDOCK')],
                skills=[{k: e[k] for k in ('what', 'code', 'box', 'boxes', 'gap') if k in e} for e in events if e['what'] in ('load', 'unload')],
                compose=[{k: e[k] for k in ('t', 'unit', 'now', 'want') if k in e} for e in events if e['what'] == 'compose'],  # (the
                spent=next((e['spent'] for e in reversed(events) if 'spent' in e), None),
                starts=next((e['starts'] for e in reversed(events) if 'starts' in e), None),
                units=next((e['units'] for e in reversed(events) if 'units' in e), None),
                count=next((e['count'] for e in reversed(events) if 'count' in e), None), last=events[-8:])


m1.world = survey_world
def m1_one(ctx, timeout=4000.0):
    """m1 with every box delivered before the next is loaded (mission.Mission one_per_trip). A function, not a
    functools.partial: a partial reaches the runner's spawned workers without its .world."""
    return m1(ctx, timeout, one_per_trip=True)


m1_one.world = survey_world


def m2(ctx, timeout=4000.0):
    """M2 (m2.run_d3: split, H-A carries while C scouts, docked again for a tier 3 box), one box per trip."""
    return m1(ctx, timeout, one_per_trip=True, d3=True)


m2.world = survey_world


def plan(ctx, timeout=4000.0):
    """The planner (m2.run_planned with compose.choose, boxes bundled): H-C-A, H-A + C or H, C, A apart, chosen
    again whenever something is found or laid. The mission the final evaluation ran (MASCOT_BOXES=5,
    MASCOT_TOWER_CLEAR=1.0)."""
    return m1(ctx, timeout, d3=True, planned=True)


plan.world = survey_world


def learned(ctx, timeout=4000.0):
    """sim2sim: the fast simulator's learned team policy deciding in B0's place (research/fastsim_20261021,
    sim2sim.run_learned: each unit's decisions and the compositions), the skills, world and judge as `plan`.
    MASCOT_LEARNED: the policy (.npz from export_np.py); or MASCOT_LEARNED_HEAD: option C, B0's run_planned with the
    learned composition head (head_train.py, .npz) choosing the team; MASCOT_FASTSIM: that directory. The decision layer gets the
    world's walls and furniture (as the fast simulator does); boxes and the tower only from the robots' perception."""
    import json
    import tempfile
    from pathlib import Path
    sys.path.insert(0, os.environ['MASCOT_FASTSIM'])
    import worlds
    worlds._setup = lambda: None                   # (the mission packages are importable here already)
    lay = worlds.from_world(ctx.world)
    import ring                                    # the tower's room on the static map (B0's geometry), as the head
    lay['ring'] = ring.layout_ring(lay)            # was trained with it (computed here, not in the mission node)
    p = Path(ctx.workdir or tempfile.gettempdir()) / 'learned_layout.json'
    p.write_text(json.dumps(lay))
    os.environ['MASCOT_LEARNED_LAYOUT'] = str(p)
    return m1(ctx, timeout, d3=True, planned=True)


learned.world = survey_world


SET_NAMES = {'M1:H': 'head', 'M1:C': 'chest', 'M1:A': 'abdomen', 'M2:H': 'head2', 'M2:C': 'chest2', 'M2:A': 'abdomen2'}


def sets_world(seed):
    """Two sets in one world (10-31): the world of the fast simulator's layout `seed` (MASCOT_LAYOUTS: its file,
    research/fastsim_20261021/layouts; MASCOT_FASTSIM: that directory), regenerated as its generator made it
    (world_adapter.generate at the layout's world_seed, the file's arena sizes) and checked to be that layout; the
    robots named for ROS (M1:H -> head, M2:H -> head2); each robot's camera mount known to within the 0.3 deg a
    calibration leaves and its own nodes on it, as survey_world. MASCOT_TIERS=no3: every tier 3 box a tier 2 (the
    fast simulator's 'no3')."""
    import json
    from pathlib import Path
    import numpy as np
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    sys.path.append(str(Path(os.environ['MASCOT_FASTSIM']).parent / 'capability_framework_20261018'))
    import world_adapter
    d = json.loads(Path(os.environ['MASCOT_LAYOUTS']).read_text())
    lay = next(l for l in d['layouts'] if l['seed'] == seed)
    w, _ = world_adapter.generate(lay['world_seed'], len(lay['boxes']), ('HCA',) * len(lay['units']), curriculum=True,
                                  loadable=True, size=tuple(d['size']))
    if len(w['boxes']) != len(lay['boxes']) or any(math.dist((b['x'], b['y']), (c['x'], c['y'])) > 1e-6 for b, c in zip(w['boxes'], lay['boxes'])):
        raise RuntimeError(f'layout {seed}: its world regenerated differs')
    w['robots'] = {SET_NAMES[u]: r for u, r in w['robots'].items()}
    w['seed'], w['delivery_radius'] = seed, float(lay.get('delivery_radius', 0.5))
    if os.environ.get('MASCOT_TIERS') == 'no3':
        for b in w['boxes']:
            b['tier'] = min(b['tier'], 2)
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(47_000 + seed)
    for r, c in w['robots'].items():
        res, ce = g.normal(0, 0.3, 3), c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    return w


def laid_times(events):
    """When each box was laid by the missions' own count ({head: [event]}): an Unload 'OK' lays its boxes, unless the
    mission notes 'unload: blind' right after it (mission.py F2, 11-22: Unload saw nothing behind, the boxes stay on the
    floor to be loaded again) -- 11-23 fix: the stopping rule counted those too and ended a two-set trial while the
    last box was still on its way (research log 8.89)."""
    out = []
    for ev in events.values():
        mine = []
        for e in ev:
            if e['what'] == 'unload' and e.get('code') == 'OK':
                mine += [e['t']] * len(e.get('boxes') or [0])
            elif e['what'] == 'unload: blind':
                del mine[len(mine) - len(e.get('boxes') or [0]):]
        out += mine
    return sorted(out)


def sets_of(robots):
    """v3 MJ: the sets among a world's robots (each docked train head<s>, chest<s>, abdomen<s>; s = '', '2' and, a third
    set, '3') and each set's mission node namespace by its HEAD ('' for the first, /m2, /m3); its map frame is
    'map' + s (plan_sets). Was: '' and '2' only."""
    sets = [[f'{role}{sfx}' for role in ('head', 'chest', 'abdomen')] for sfx in ('', '2', '3') if f'head{sfx}' in robots]
    return sets, {s[0]: ('' if s[0] == 'head' else f'/m{s[0][4:]}') for s in sets}


def plan_sets(ctx, timeout=4000.0, limit=None, told_arena=False):
    """Two sets, each B0 (m2.run_planned, compose.choose) on its own mission node (set 2's in namespace /m2, its map
    'map2'; v3 MJ: a third set's /m3, 'map3'), sharing the tower (the world's delivery radius) and the boxes; each tells
    the other where its units are
    and what it knows (mission_node.TeamLink, radio MASCOT_RADIO m, default 2; < 0 any range). Its skills' servers
    as `plan` for each set. Judged as m1 on all six robots: every box within the radius of the tower, no danger,
    no touch, no two robots of different sets touching (nor of one set not docked); ends when both missions have.
    v2 P9: limit, the missions' time limit (s; None: the node's default, 3600); told_arena: the missions are told the
    arena (its sides; a v2 mission input: Mission(arena), the v2 seen share)."""
    import json
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray
    from mascot_skills.train_trials import _agents
    from mascot_mission.judge import MODULE_HALF
    from mascot_mission.localize import compose, relative
    from mascot_mission.sim2d import World2D, body_hits, rects_overlap
    w = ctx.world
    got = _agents(ctx)
    if got is None:
        return dict(ok=False, error='no ground truth')
    robots, _ = got
    sets, ns = sets_of(robots)                        # (v3 MJ: up to three sets)
    for members in sets:
        head, rear = members[0], members[-1]
        m = w['robots'][head]['mount_rpy_deg']
        mount = f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]'
        ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', f'robot:={head}', '-p', f'train:=[{",".join(members)}]', '-p', mount)
        ctx.launch('mascot_skills', 'load_server', '--ros-args', '-p', f'robot:={head}', '-p', mount)
        ctx.launch('mascot_skills', 'unload_server', '--ros-args', '-p', f'robot:={rear}',
                   '-p', f"laser_yaw_deg:={w['robots'][rear].get('lidar_yaw_error_deg', 0.0)}")
        for r in members[1:]:
            c = w['robots'][r]['mount_rpy_deg']
            ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', f'robot:={r}', '-p', f'train:=[{r}]',
                       '-p', f'mount_rpy_deg:=[{c[0]},{c[1]},{c[2]}]')
            ctx.launch('mascot_skills', 'dock_server', '--ros-args', '-p', f'robot:={r}', '-p', f'mount_rpy_deg:=[{c[0]},{c[1]},{c[2]}]')
    boxes0, boxes, events = {}, {}, {s[0]: [] for s in sets}
    docked, docking, between = {p for s in sets for p in zip(s, s[1:])}, set(), {}
    set_of = {r: s[0] for s in sets for r in s}

    def marks(msg):
        for mk in msg.markers:
            if mk.ns == 'boxes':
                boxes[mk.id] = (mk.pose.position.x, mk.pose.position.y)
                boxes0.setdefault(mk.id, boxes[mk.id])
    ctx.node.create_subscription(MarkerArray, '/sim/markers', marks, 2)

    def event(msg, head):
        e = json.loads(msg.data)
        events[head].append(e)
        if e['what'] in ('DOCKING', 'DOCK', 'UNDOCK'):
            pair = (e['lead'][-1], e['fol'][0])
            docking.discard(pair)
            if e['what'] == 'DOCKING':
                docking.add(pair)
            elif e['what'] == 'DOCK' and e.get('code') == 'OK':
                docked.add(pair)
            elif e['what'] == 'UNDOCK' and e.get('code') == 'OK':
                docked.discard(pair)
    head0 = {s[0]: ctx.pose(s[0]) for s in sets}      # each set's map: its HEAD where it starts
    stands = {s[0]: StandErrors() for s in sets}

    def est(msg, head):
        q = msg.pose.orientation
        e = (msg.pose.position.x, msg.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        tw = ctx.truth[head].twist.twist
        if abs(tw.linear.x) > 0.01 or abs(tw.angular.z) > 0.02:
            return
        t = relative(head0[head], ctx.pose(head))
        stands[head].add(ctx.t, math.dist(e[:2], t[:2]), abs(math.degrees((e[2] - t[2] + math.pi) % (2 * math.pi) - math.pi)), [])
    for s in sets:
        ctx.node.create_subscription(String, f'{ns[s[0]]}/mission/event', lambda msg, h=s[0]: event(msg, h), 50)
        ctx.node.create_subscription(PoseStamped, f'{ns[s[0]]}/mission/pose', lambda msg, h=s[0]: est(msg, h), 10)
    n = len(w['boxes'])
    if not ctx.wait(10.0, until=lambda: len(boxes) == n):
        return dict(ok=False, error='no ground truth for the boxes')
    T = (w['tower']['x'], w['tower']['y'])
    radius, radio = w.get('delivery_radius', 0.5), float(os.environ.get('MASCOT_RADIO', '2.0'))
    sx, sy = w['arena']['size']
    for s in sets:
        h = head0[s[0]]                               # (the map takes the arena from where HEAD starts, any heading)
        half = max(6.5, max(math.dist(h[:2], (cx * sx / 2, cy * sy / 2)) for cx in (-1, 1) for cy in (-1, 1)) + 0.3)
        _launch_module(ctx, 'mascot_mission.mission_node', '-p', f'sets:={len(sets)}', '-p', f'members:=[{",".join(s)}]',   # (v2 P9)
                       '-p', f'radius:={radius}', '-p', f'map_half_m:={half:.2f}', '-p', 'd3:=true', '-p', 'planned:=true',
                       '-p', f'dump:={os.path.join(ctx.workdir or "/tmp", f"mission_end_{s[0]}.npz")}',
                       '-p', f"map_frame:=map{s[0][4:]}", '-p', f'team:={h[0]:.5f},{h[1]:.5f},{h[2]:.6f}',   # (v3 MJ: map, map2, map3)
                       '-p', f'radio_m:={radio}', *(['-p', f'limit_s:={float(limit)}'] if limit else []),   # (v2 P9)
                       *(['-p', f'arena:={sx},{sy}'] if told_arena else []),                                 # (v2 P9 B2)
                       *(['-r', f'__ns:={ns[s[0]]}'] if ns[s[0]] else []))   # (v3 MJ: /m2 or /m3)
    j = Judge(T, n, radius=radius)
    arena = (sx / 2, sy / 2)
    t0, bad, near, ended = ctx.t, [], [math.inf], {}
    W, touched = World2D.from_world(dict(w, boxes=[]), robot_poses={}), {}
    still, last_t = {r: 0.0 for r in robots}, [ctx.t]

    def done():
        for r in robots:
            tw = ctx.truth[r].twist.twist
            still[r] += (ctx.t - last_t[0]) * (math.hypot(tw.linear.x, tw.linear.y) < 0.01 and abs(tw.angular.z) < 0.02)
        last_t[0] = ctx.t
        poses = {r: ctx.pose(r) for r in robots}
        q = {r: ctx.truth[r].pose.pose.orientation for r in robots}
        bad.extend(x for x in dangers(poses, {r: tilt_deg((o.w, o.x, o.y, o.z)) for r, o in q.items()}, arena) if x not in bad)
        for x, y, a in poses.values():
            u, v = (T[0] - x) * math.cos(a) + (T[1] - y) * math.sin(a), -(T[0] - x) * math.sin(a) + (T[1] - y) * math.cos(a)
            near[0] = min(near[0], math.hypot(max(abs(u) - MODULE_HALF[0], 0.0), max(abs(v) - MODULE_HALF[1], 0.0)) - 0.0354)
            for tag in body_hits(W, x, y, a, 2 * MODULE_HALF[0], 2 * MODULE_HALF[1]):
                touched.setdefault(str(tag), round(ctx.t - t0, 1))
        for r1, r2 in itertools.combinations(robots, 2):
            if ((set_of[r1] != set_of[r2] or ((r1, r2) not in docked | docking and (r2, r1) not in docked | docking))
                    and rects_overlap(poses[r1], 0.146, 0.236, poses[r2], 0.146, 0.236)):
                between.setdefault(f'{r1}-{r2}', round(ctx.t - t0, 1))
        all_in = j.update(ctx.t, dict(boxes), poses)
        for h, ev in events.items():
            if h not in ended and any(e['what'] == 'end' for e in ev):
                ended[h] = ctx.t
        # v2 P9 (count-free): the trial stops on the truth (every box judged delivered: all_in), as the v2 simulator
        # ends on real delivery, or once both missions have ended, or at the time limit. Before (user, 11-01): also when
        # the missions' own Unloads had laid the true n (laid_times), a stop that read the box count
        return bool(bad) or all_in or (len(ended) == len(sets) and ctx.t - max(ended.values()) > j.dwell + 2.0)
    ctx.wait(timeout, until=done)
    end = {h: next((e['why'] for e in ev if e['what'] == 'end'), None) for h, ev in events.items()}
    far = {i: round(math.dist(boxes[i], T), 3) for i in boxes}
    displaced = sorted(i for i in boxes if not j.delivered.get(i) and math.dist(boxes[i], boxes0[i]) > 0.02)
    ok = j.count() == n and not bad and near[0] > 0.0 and not touched and not between
    per = lambda ev, k: next((e[k] for e in reversed(ev) if k in e), None)
    return dict(ok=ok, end=end, time_s=round(ctx.t - t0, 1), boxes=n, delivered=j.count(), far=far, displaced=displaced,
                tower_clearance=round(near[0], 3), touched=touched, between=between, dangers=bad, radio=radio,
                loc_err={h: s.finish() for h, s in stands.items()}, still_s={r: round(v, 1) for r, v in still.items()},
                events={h: len(ev) for h, ev in events.items()},
                docks={h: [e for e in ev if e['what'] in ('DOCKING', 'DOCK', 'UNDOCK')] for h, ev in events.items()},
                skills={h: [{k: e[k] for k in ('what', 'code', 'box', 'boxes', 'gap') if k in e} for e in ev if e['what'] in ('load', 'unload')]
                        for h, ev in events.items()},
                compose={h: [{k: e[k] for k in ('t', 'unit', 'now', 'want') if k in e} for e in ev if e['what'] == 'compose']
                         for h, ev in events.items()},
                spent={h: per(ev, 'spent') for h, ev in events.items()}, units={h: per(ev, 'units') for h, ev in events.items()},
                unloads=[round(t - t0, 1) for t in laid_times(events)],   # (each box an Unload laid, s from the start:
                last={h: ev[-6:] for h, ev in events.items()})           # the mission's own count, judged or not)


plan_sets.world = sets_world


def learned_sets(ctx, timeout=4000.0):
    """plan_sets with the fast simulator's composition head (MASCOT_LEARNED_HEAD: head_train's .pt/.npz, or rule:NAME,
    a rule of research/fastsim_20261021/planned on the same mirror: P0, S1, MIX, MIX2) choosing each set's team at
    B0's events, on that set's HEAD (sim2sim.learned_choose); the layout the mirror is built on is this world's own
    (MASCOT_LAYOUTS: its static map, the tower's room and B0's load approaches, as the head was trained)."""
    import json
    import tempfile
    from pathlib import Path
    d = json.loads(Path(os.environ['MASCOT_LAYOUTS']).read_text())
    p = Path(ctx.workdir or tempfile.gettempdir()) / 'learned_layout.json'
    p.write_text(json.dumps(next(l for l in d['layouts'] if l['seed'] == ctx.seed)))
    os.environ['MASCOT_LEARNED_LAYOUT'] = str(p)
    return plan_sets(ctx, timeout)


learned_sets.world = sets_world


def staged_sets(ctx, timeout=4000.0):
    """plan_sets with the staged model deciding in each set's B0 mission code (research log 8.68; research/
    fastsim_20261021/staged_bridge.py: composition, exploration, skill use, each on what that set knows). The model:
    MASCOT_STAGED_FILE, or the replicate of this world's place in MASCOT_LAYOUTS mod 3 (runs/staged/staged_r{r}.npz, the
    final test's learned arms). The nodes get only the layout's mission inputs (staged_bridge.OWN); every decision is
    saved under runs/staged/mj/ (MASCOT_STAGED_LOG), as the trial folder of a passed trial is not kept."""
    import json
    import tempfile
    from pathlib import Path
    d = json.loads(Path(os.environ['MASCOT_LAYOUTS']).read_text())
    li = next(i for i, l in enumerate(d['layouts']) if l['seed'] == ctx.seed)
    lay = d['layouts'][li]
    work = Path(ctx.workdir or tempfile.mkdtemp())
    p = work / 'staged_layout.json'
    p.write_text(json.dumps({k: lay[k] for k in ('seed', 'arena', 'robots', 'units', 'delivery_radius') if k in lay}))
    fast = Path(os.environ['MASCOT_FASTSIM'])
    os.environ['MASCOT_LEARNED_LAYOUT'] = str(p)
    os.environ['MASCOT_STAGED'] = os.environ.get('MASCOT_STAGED_FILE') or str(fast / f'runs/staged/staged_r{li % 3}.npz')
    os.environ['MASCOT_STAGED_LOG'] = str(fast / 'runs/staged/mj' / work.name)
    res = plan_sets(ctx, timeout)
    if isinstance(res, dict):
        res.update(staged=os.environ['MASCOT_STAGED'], staged_log=os.environ['MASCOT_STAGED_LOG'])
    return res


staged_sets.world = sets_world


V2_LIMIT = 4200.0          # v2 P9: the v2 time limit (research/fastsim_v2/head_train.HORIZON)


def sets_world_v2(seed):
    """v2 P9: a v2 world (research/fastsim_v2/p9/worlds_v2.py: worlds.py's v2 generator, seed base 700000) for plan_sets:
    the layout of this seed in MASCOT_LAYOUTS (a worlds_v2 file) regenerated and checked to be that layout's
    (worlds_v2.world_v2), the robots named for ROS; each robot's camera mount as sets_world."""
    import json
    from pathlib import Path
    import numpy as np
    sys.path.insert(0, str(Path(os.environ['MASCOT_FASTSIM']) / 'p9'))
    import worlds_v2
    d = json.loads(Path(os.environ['MASCOT_LAYOUTS']).read_text())
    w = worlds_v2.world_v2(next(l for l in d['layouts'] if l['seed'] == seed))
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(47_000 + seed)
    for r, c in w['robots'].items():
        res, ce = g.normal(0, 0.3, 3), c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    return w


def plan_sets_v2(ctx, timeout=V2_LIMIT + 600.0):
    """v2 P9: plan_sets on a v2 world (sets_world_v2) to the v2 time limit, the missions told the arena: B0, or the
    rule MASCOT_RULE (mission_node.rule_choose: P0, S1, H1none, H1split, H1apart, FIXsplit, named)."""
    return plan_sets(ctx, timeout, limit=V2_LIMIT, told_arena=True)


plan_sets_v2.world = sets_world_v2


def staged_sets_v2(ctx, timeout=V2_LIMIT + 600.0):
    """v2 P9: plan_sets_v2 with the v2 learned arm deciding in each set's mission node (research/fastsim_v2/p9/
    bridge_v2.py). The model: MASCOT_STAGED_V2_FILE (np_v2.py export). The nodes get only the layout's mission inputs
    (bridge_v2.OWN); every decision is saved under MASCOT_STAGED_LOG_DIR/<trial> (default research/v2_20261123/p9b/mj: a
    passed trial's folder is not kept)."""
    import json
    import tempfile
    from pathlib import Path
    d = json.loads(Path(os.environ['MASCOT_LAYOUTS']).read_text())
    lay = next(l for l in d['layouts'] if l['seed'] == ctx.seed)
    work = Path(ctx.workdir or tempfile.mkdtemp())
    p = work / 'staged_layout.json'
    p.write_text(json.dumps({k: lay[k] for k in ('seed', 'arena', 'robots', 'units', 'delivery_radius') if k in lay}))
    os.environ['MASCOT_LEARNED_LAYOUT'] = str(p)
    os.environ['MASCOT_STAGED_V2'] = os.environ['MASCOT_STAGED_V2_FILE']
    logs = os.environ.get('MASCOT_STAGED_LOG_DIR') or Path(os.environ['MASCOT_FASTSIM']).parent / 'v2_20261123/p9b/mj'
    os.environ['MASCOT_STAGED_LOG'] = str(Path(logs) / work.name)
    res = plan_sets(ctx, timeout, limit=V2_LIMIT, told_arena=True)
    if isinstance(res, dict):
        res.update(staged=os.environ['MASCOT_STAGED_V2'], staged_log=os.environ['MASCOT_STAGED_LOG'])
    return res


staged_sets_v2.world = sets_world_v2
