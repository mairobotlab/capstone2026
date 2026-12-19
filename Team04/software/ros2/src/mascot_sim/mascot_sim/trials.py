"""Many simulated trials in parallel, each in its own random world and its own ROS domain, judged on ground truth.

Each trial: simulation/source/worldgen.py makes a world from the seed, a sim_bridge runs it (plus any nodes under
test), and a trial function drives the robots through their ROS topics and actions only, as the real robots will be
driven. It judges the outcome on the simulator's ground truth, which the nodes under test never see.

    ros2 run mascot_sim trials drive --seeds 0:40 --workers 8 --out /tmp/drive.jsonl
    ros2 run mascot_sim trials my_pkg.my_trials:dock --seeds 0:200 --node "mascot_skills dock_server"

A trial is a function f(ctx) -> dict(ok=bool, ...) (see Ctx). Failed trials keep their world file and logs. Each trial
runs in a fresh process: a worker that had set rclpy up and down some 17 times died silently twice in about 1000
trials. A worker that dies never reports back to the pool: after --stall s without a result, the unfinished trials
are written as lost and their processes killed.
"""
import argparse, importlib, json, math, multiprocessing as mp, os, signal, subprocess, sys, tempfile, time
from pathlib import Path

DOMAIN0 = 60                       # ROS domains DOMAIN0+1.. for the workers; above 101 DDS ports fall in Linux's ephemeral range


class Ctx:
    """What a trial function gets: node (rclpy, on sim time), world (dict), seed, t (sim s), wait(), pose(), publisher(),
    launch() (start a node for this trial only, e.g. with this world's calibration)."""

    def __init__(self, node, world, seed, workdir=None):
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState
        self.node, self.world, self.seed, self.t = node, world, seed, 0.0
        self.truth, self.truth_joints, self._pubs = {}, {}, {}
        self.procs, self.workdir = [], workdir
        node.create_subscription(Clock, '/clock', lambda m: setattr(self, 't', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        for r in world.get('robots') or {}:
            node.create_subscription(Odometry, f'/{r}/ground_truth/odom', lambda m, r=r: self.truth.__setitem__(r, m), 10)
            node.create_subscription(JointState, f'/{r}/ground_truth/joint_states',
                                     lambda m, r=r: self.truth_joints.__setitem__(r, dict(zip(m.name, m.position))), 10)

    def spin(self, wall=0.01):
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=wall)

    def wait(self, seconds, until=None, every=None):
        """Spin for `seconds` of sim time, or until until() is true (returns True then). every(): called each spin."""
        end = self.t + seconds
        while self.t < end:
            self.spin()
            if every:
                every()
            if until and until():
                return True
        return False

    def pose(self, robot):
        """Ground-truth (x, y, heading rad) of a robot's base_link in the world."""
        p = self.truth[robot].pose.pose
        q = p.orientation
        return p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def launch(self, *args):
        """ros2 run <package> <executable> [args...] with use_sim_time, logged to the trial folder; stopped with the trial."""
        n = len(self.procs)
        log = open(Path(self.workdir or tempfile.gettempdir()) / f'node{n}.log', 'w')
        cmd = _run_cmd(list(args))                                     # (v3 MJ: ros2 run, or MASCOT_DIRECT_RUN)
        cmd += ['-p', 'use_sim_time:=true'] if '--ros-args' in args else ['--ros-args', '-p', 'use_sim_time:=true']
        fd = os.environ.get('MASCOT_DOMAIN_LOCK_FD')                   # the node holds the trial's domain too
        self.procs.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=dict(os.environ),
                                           pass_fds=(int(fd),) if fd else ()))
        _note_pid(self.workdir, self.procs[-1].pid)
        return self.procs[-1]

    def publisher(self, topic, msg_type):
        if topic not in self._pubs:
            self._pubs[topic] = self.node.create_publisher(msg_type, topic, 10)
        return self._pubs[topic]


def drive(ctx):
    """The docked train drives 0.45 m and then turns 90 deg on the spot, all three robots given the same cmd_vel,
    each move slowed and stopped on HEAD's own odometry (wheel distance, gyro heading) as a skill would. Passes when
    ground truth says it went 0.45 m +-2 %, turned 90 +-3 deg and every dock held (+-3 mm of the 150 mm pitch).
    Run it with --world '{"clear_ahead": 0.8}' so nothing stands in the way."""
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    robots = list(ctx.world['robots'])
    odom = {}
    ctx.node.create_subscription(Odometry, '/head/odom', lambda m: odom.update(m=m), 10)
    ctx.wait(1.0, until=lambda: all(r in ctx.truth for r in robots) and 'm' in odom)

    def est():                                   # HEAD's own estimate: x, y, yaw in its odom frame
        p = odom['m'].pose.pose
        return p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w)

    def send(v, w):
        tw = Twist()
        tw.linear.x, tw.angular.z = v, w
        for r in robots:
            ctx.publisher(f'/{r}/cmd_vel', Twist).publish(tw)
    g0, e0 = ctx.pose('head'), est()
    left = lambda: 0.45 - math.dist(est()[:2], e0[:2])           # slow down near the goal, as a skill does
    ctx.wait(10.0, until=lambda: left() <= 0, every=lambda: send(max(0.02, min(0.15, 1.5 * left())), 0.0))
    ctx.wait(0.5, every=lambda: send(0.0, 0.0))
    g1, e1 = ctx.pose('head'), est()
    turned = lambda: (est()[2] - e1[2] + math.pi) % (2 * math.pi) - math.pi
    ctx.wait(10.0, until=lambda: turned() >= math.radians(90), every=lambda: send(0.0, max(0.1, min(0.5, 2.0 * (math.radians(90) - turned())))))
    ctx.wait(1.0, every=lambda: send(0.0, 0.0))
    g2 = ctx.pose('head')
    gaps = [math.dist(ctx.pose(a)[:2], ctx.pose(b)[:2]) - 0.150 for a, b in zip(robots, robots[1:])]
    wrap = lambda x: (x + math.pi) % (2 * math.pi) - math.pi
    dist, turn = math.dist(g1[:2], g0[:2]), math.degrees(wrap(g2[2] - g1[2]))
    ok = abs(dist - 0.45) < 0.009 and abs(turn - 90) < 3 and all(abs(g) < 0.003 for g in gaps)
    return dict(ok=ok, straight_m=round(dist, 4), drift_deg=round(math.degrees(wrap(g1[2] - g0[2])), 2), turn_deg=round(turn, 2),
                odom_turn_deg=round(math.degrees(turned()), 2), dock_gaps_mm=[round(g * 1000, 1) for g in gaps])


def _run_cmd(args):
    """['ros2', 'run', package, executable, *rest]; v3 MJ: MASCOT_DIRECT_RUN=1 starts the executable as `ros2 run` would
    (ros2run.api: its path in the package's lib folder + the arguments, the same environment) without `ros2 run`'s own
    python in between: one process a node instead of two. Unset: as before."""
    if not os.environ.get('MASCOT_DIRECT_RUN'):
        return ['ros2', 'run', *args]
    from ros2run.api import get_executable_path
    path = get_executable_path(package_name=args[0], executable_name=args[1])
    if path is None:
        raise RuntimeError(f'no executable {args[1]} in package {args[0]}')
    return [path, *args[2:]]


def _sim_dir():
    here = Path(__file__).resolve()
    for p in [Path(os.environ.get('MASCOT_SIM_DIR', ''))] + list(here.parents) + list(Path.cwd().parents) + [Path.cwd()]:
        for c in (p, p / 'simulation', p / 'software/simulation'):
            if (c / 'source/worldgen.py').exists():
                return c.resolve()
    raise RuntimeError('software/simulation not found: set MASCOT_SIM_DIR')


def _note_pid(work, pid):
    """Each started process group, so a trial whose worker died can still be cleaned up (main)."""
    if work:
        with open(Path(work) / 'pids', 'a') as f:
            f.write(f'{pid}\n')


def _kill_noted(work):
    for pid in (Path(work) / 'pids').read_text().split() if (Path(work) / 'pids').exists() else []:
        try:
            os.killpg(int(pid), signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass


def _take_domain():
    """A free ROS domain (DOMAIN0+1..101), held by a lock that every process of the trial inherits: the OS drops it
    when the last of them ends, so a crashed trial's bridge left running keeps its domain until it is killed. The
    locks are shared by every runner on the machine (two runners at once had put trials in the same domain).
    MASCOT_DOMAIN_LOCKS: the lock folder (default $TMPDIR/mascot_domains) -- the same for every runner, whatever its
    TMPDIR (10-31: two TMPDIRs, two lock folders, two trials in domain 61)."""
    import fcntl
    locks = Path(os.environ.get('MASCOT_DOMAIN_LOCKS') or Path(tempfile.gettempdir()) / 'mascot_domains')
    locks.mkdir(exist_ok=True)
    for d in range(DOMAIN0 + 1, 102):
        f = open(locks / f'{d}.lock', 'w')
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            os.set_inheritable(f.fileno(), True)
            return d, f
        except OSError:
            f.close()
    raise RuntimeError('no free ROS domain')


def _run_one(job):
    """One trial in its own ROS domain: world -> bridge (+ nodes) -> trial function -> result dict."""
    seed, a = job
    domain, lock = _take_domain()
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['MASCOT_DOMAIN_LOCK_FD'] = str(lock.fileno())
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    import yaml
    work = Path(tempfile.mkdtemp(prefix=f'trial{seed}_', dir=a['tmp']))
    try:                                     # a world that cannot be made is a failed trial, not a stopped run
        world = a['fn'].world(seed) if hasattr(a['fn'], 'world') else worldgen.generate(seed, **{'stress': a['stress'], **a['world']})
        for x in filter(None, os.environ.get('MASCOT_DEAD', '').split(',')):   # the real robots' dead sensors: head:lidar,chest:imu
            r, s = x.split(':')
            world.setdefault('sensors', {}).setdefault('dead', {}).setdefault(r, []).append(s)
        (work / 'world.yaml').write_text(yaml.safe_dump(world, sort_keys=False))
    except Exception as e:
        return dict(seed=seed, ok=False, error=f'world: {type(e).__name__}: {e}', wall_s=0.0, kept=str(work))
    procs = []
    t_wall = time.monotonic()
    try:
        cmds = [['ros2', 'run', 'mascot_sim', 'sim_bridge', '--ros-args', '-p', f'world:={work / "world.yaml"}',
                 '-p', f'realtime_factor:={a["rtf"]}', '-p', f'camera.enabled:={str(a["camera"]).lower()}']]
        if os.environ.get('MASCOT_VIEW'):                                # watch it: MuJoCo's viewer on the trial's world
            cmds[0] += ['-p', 'viewer:=true']
        if os.environ.get('MASCOT_RECORD'):                              # a video: MASCOT_RECORD=<dir> -> <dir>/<trial>_<seed>.mp4
            cmds[0] += ['-p', f"record:={Path(os.environ['MASCOT_RECORD']) / f'{a["name"]}_{seed}.mp4'}",
                        '-p', f"record_distance:={float(os.environ.get('MASCOT_RECORD_DISTANCE', 1.5))}",   # m from the robots
                        '-p', f"record_top:={str(bool(os.environ.get('MASCOT_RECORD_TOP'))).lower()}"]      # the arena from above
        cmds += [n.split() + ['--ros-args', '-p', 'use_sim_time:=true'] for n in a['nodes']]
        for i, c in enumerate(cmds):
            with open(work / f'proc{i}.log', 'w') as log:
                procs.append(subprocess.Popen(_run_cmd(c[2:] if c[0] == 'ros2' else c), stdout=log, stderr=subprocess.STDOUT,   # (v3 MJ)
                                              start_new_session=True, env=dict(os.environ), pass_fds=(lock.fileno(),)))
            _note_pid(work, procs[-1].pid)
        import rclpy
        from rclpy.parameter import Parameter
        rclpy.init()
        node = rclpy.create_node('trial', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        ctx = None
        try:
            ctx = Ctx(node, world, seed, work)
            if not ctx.wait(1e9, until=lambda: ctx.t > 0.5 or time.monotonic() - t_wall > 60):
                raise RuntimeError('no /clock')
            if time.monotonic() - t_wall > 60:
                raise RuntimeError('the bridge did not start within 60 s')
            res = a['fn'](ctx)
        finally:
            if ctx is not None:
                procs += ctx.procs
            node.destroy_node()
            rclpy.shutdown()
    except Exception as e:                   # a crashed trial is a failed trial, kept for a look
        res = dict(ok=False, error=f'{type(e).__name__}: {e}')
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
    res = dict(seed=seed, **res, wall_s=round(time.monotonic() - t_wall, 1))
    if res['ok'] and not os.environ.get('MASCOT_KEEP_TRIALS'):          # set it to keep passed trials' logs too
        for f in work.iterdir():
            f.unlink()
        work.rmdir()
    else:
        res['kept'] = str(work)
    return res


def _load(spec):
    if ':' not in spec:
        return globals()[spec]
    mod, fn = spec.split(':')
    return getattr(importlib.import_module(mod), fn)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('trial', help="'drive' or module:function")
    ap.add_argument('--seeds', default='0:10', help='first:last (exclusive), or a list: 3,17,42')
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument('--node', action='append', default=[], help="'package executable' to run with the bridge (repeatable)")
    ap.add_argument('--camera', action='store_true', help='render the cameras (needed by camera skills)')
    ap.add_argument('--rtf', type=float, default=4.0, help='real-time factor the bridge may run at')
    ap.add_argument('--world', default='{}', help='worldgen.generate keywords as JSON, e.g. \'{"lying": 0.5}\'')
    ap.add_argument('--out', default='-')
    ap.add_argument('--stall', type=float, default=400.0, help='s without any result before the unfinished trials count as lost')
    ap.add_argument('--stress', default='nominal', choices=('off', 'nominal', 'worst') + tuple(
                    f'nominal+{f}' for f in ('battery', 'drive', 'sensors', 'seams', 'net')),
                    help="real robots' drives, batteries, gyros, servos and a hotspot network (worldgen); trials' worlds too")
    a = ap.parse_args(argv)
    if a.workers > 101 - DOMAIN0:
        raise SystemExit(f'at most {101 - DOMAIN0} workers: one ROS domain each, {DOMAIN0 + 1}..101')
    os.environ['MASCOT_STRESS'] = a.stress                           # the workers (spawned) and trial worlds read it
    seeds = [int(x) for x in a.seeds.split(',')] if ',' in a.seeds or ':' not in a.seeds else list(range(*(int(x) for x in a.seeds.split(':'))))
    tmp = tempfile.mkdtemp(prefix='mascot_trials_')
    common = dict(fn=_load(a.trial), world=json.loads(a.world), nodes=a.node, camera=a.camera, rtf=a.rtf, tmp=tmp, stress=a.stress,
                  name=a.trial.split(':')[-1])
    out = sys.stdout if a.out == '-' else open(a.out, 'w')
    n = ok = 0
    with mp.get_context('spawn').Pool(a.workers, maxtasksperchild=1) as pool:     # a fresh process per trial (see the doc)
        it, left = pool.imap_unordered(_run_one, [(s, common) for s in seeds]), list(seeds)
        while left:
            try:
                res = it.next(timeout=a.stall)
            except mp.TimeoutError:                    # a worker died (the pool never says) or hung: count the rest as lost
                for s in left:
                    for w in Path(tmp).glob(f'trial{s}_*'):
                        _kill_noted(w)
                res = None
            for r in [res] if res else [dict(seed=s, ok=False, error=f'lost: no result for {a.stall:.0f} s') for s in left]:
                left.remove(r['seed'])
                n, ok = n + 1, ok + bool(r['ok'])
                out.write(json.dumps(r) + '\n')
                out.flush()
                print(f'[{n}/{len(seeds)}] seed {r["seed"]}: {"ok" if r["ok"] else "FAIL"} ({f'{r["wall_s"]} s' if "wall_s" in r else r["error"]})', file=sys.stderr)
    print(f'{a.trial}: {ok}/{n} passed; failed worlds and logs under {tmp}', file=sys.stderr)


if __name__ == '__main__':
    main()
