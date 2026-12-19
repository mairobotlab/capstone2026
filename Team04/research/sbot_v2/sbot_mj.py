"""S6 of system B (research log 8.86, pre-registered): the s-bot in MuJoCo as the physical layer under the fast simulator.

The decisions and the sensing stay the fast simulator's (B's environment with the learned policy or a rule). Every second
of mission time the layer runs one second of MuJoCo: each robot drives to its place in its unit's planned pose (the fast
simulator's pose_at; the robots of a unit 0.15 m apart behind the front one, in their physical chain order); skills grip
objects and teammates inside the phases the fast simulator times. A unit whose robots are farther than TOL from their
places after the second (or whose skill is not done when its phase would end) has its remaining plan postponed by one
second, its coupling partner too: the mission time grows where the bodies cannot follow, and nothing else of the physics
reaches the decisions. Robots of different units pass through each other (the mission layer has no avoidance; counted as
overlaps); robots, objects, walls, obstacles and furniture legs collide. Physical values: P, each with its source row in
research_notes/MASCOT s-bot 구현 조사/2_sbot_parameters.md.

Run from research/fastsim_20261021 (FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES=""
MUJOCO_GL=egl):
  python -B ../sbot_20261119/sbot_mj.py calib                          E-M0 -> results/s6_calib.json
  python -B ../sbot_20261119/sbot_mj.py one FILE LI RADIO ARM [VIDEO]   one mission (seed 0, nominal): its record
  python -B ../sbot_20261119/sbot_mj.py test [procs]                   E-M1 -> results/s6_missions.json, video/
"""
import collections
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
P = dict(
    r_body=.058,          # A1: main body diameter 116 mm
    m_robot=.70,          # A3: about 700 g (T-RO 2006)
    grip=.092,            # gripper tip from the centre: the fast simulator's spacing 0.15 m minus the body radius
    v_track=.30,          # B1: hardware maximum 30 cm/s (each track)
    b_track=.1526,        # B3: 97.6 deg/s on the spot at 13 cm/s -> track spacing 2 * 0.13 / 1.7034 m
    force={1: 3.09, 2: 4.03, 3: 3.83},      # E1: pulling force of a chain of n / n, mean of the four grounds (N)
    mu_robot=.575,        # ICRA 2006 transport Table I: the robot on ground G0, 0.57 to 0.58
    mu_obj=.46,           # same table: the 813 g object on ground G0 (also used for 250 g and 2000 g: not measured)
    r_obj=.10,            # J3: the s-toy's diameter 20 cm
    h_obj=.10,            # (not reported; contacts are horizontal)
    m_obj={1: .25, 2: .813, 3: 2.0},        # E14 (simulation: one robot moves 250 g), E4, ICRA 2006 six pre-attached
    v_approach=.065,      # B5: at most 6.5 cm/s while approaching to connect
    close_s=.40,          # gripper closing travel (frame count, research_notes 3_gripper_timing_from_video.md)
    pitch=.15,            # the fast simulator's spacing of connected robots
    v_free=.155,          # B4: the transport controller's speed setting (the plan's speed)
)
TOL, STUCK_S, STEP, CHUNK = .05, 300., .004, .1          # place tolerance (half a planning cell), stuck, physics step, chunk
KP, KPSI, KV, KI, KLAT, KW, KIW, KT, DT_ = 2., 8., 100., 400., 200., 100., 2000., .05, .004   # gains (tuned on E-M0 and dev worlds)
G = 9.81
SET_RGBA = ['.85 .2 .2 1', '.15 .4 .9 1', '.1 .65 .3 1']
CLS_RGBA = {1: '.25 .75 .3 1', 2: '.9 .15 .15 1', 3: '.95 .8 .1 1'}     # sbot.json: class 2 red; 1 and 3 green, yellow


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def scene_xml(arena, segs, circles, goal, objs, robots, px=900):
    """objs [(x, y, cls)], robots [(x, y, th, set index)]; px: the top view's size (a square of the larger arena side)."""
    sx, sy = arena;E = max(sx, sy) + .2;st = []
    for x1, y1, x2, y2 in segs:
        L = math.hypot(x2 - x1, y2 - y1)
        if L > 1e-6:
            st.append(f'<geom class="static" type="box" pos="{(x1 + x2) / 2} {(y1 + y2) / 2} .15" size="{L / 2 + .01} .01 .15" '
                      f'euler="0 0 {math.degrees(math.atan2(y2 - y1, x2 - x1))}"/>')
    for x, y, r in circles:
        st.append(f'<geom class="static" type="cylinder" pos="{x} {y} .35" size="{r} .35" rgba=".45 .33 .22 1"/>')
    st.append(f'<geom class="static" type="cylinder" pos="{goal[0]} {goal[1]} .06" size=".1 .06" rgba=".2 .45 1 1"/>')
    ob = [f'<body name="o{i}" pos="{x} {y} {P["h_obj"] / 2 + .001}"><freejoint/><geom class="obj" type="cylinder" '
          f'size="{P["r_obj"]} {P["h_obj"] / 2}" mass="{P["m_obj"][c]}" rgba="{CLS_RGBA[c]}"/></body>' for i, (x, y, c) in enumerate(objs)]
    rb = []
    for k, (x, y, th, s) in enumerate(robots):
        rb.append(f'''<body name="r{k}" pos="{x} {y} 0">
  <joint name="r{k}x" type="slide" axis="1 0 0"/><joint name="r{k}y" type="slide" axis="0 1 0"/><joint name="r{k}z" type="hinge" axis="0 0 1"/>
  <geom class="robot" type="cylinder" size="{P['r_body']} .05" pos="0 0 .055" mass=".60"/>
  <geom class="vis" type="box" size=".05 .011 .02" pos="0 .047 .02" mass=".02" rgba=".15 .15 .15 1"/>
  <geom class="vis" type="box" size=".05 .011 .02" pos="0 -.047 .02" mass=".02" rgba=".15 .15 .15 1"/>
  <body name="t{k}"><joint name="t{k}h" type="hinge" axis="0 0 1" damping=".002"/>
    <geom class="vis" type="cylinder" size=".064 .006" pos="0 0 .075" mass=".03" rgba=".6 .6 .6 1"/>
    <geom class="vis" type="box" size=".017 .012 .008" pos=".075 0 .075" mass=".01" rgba=".1 .1 .1 1"/>
    <geom class="vis" type="cylinder" size=".035 .01" pos="0 0 .115" mass=".02" rgba="{SET_RGBA[s % 3]}"/>
    <geom class="vis" type="sphere" size=".012" pos=".03 0 .127" mass="0" rgba="1 1 1 1"/>
    <body name="g{k}" pos="{P['grip']} 0 .05" gravcomp="1"><joint name="g{k}z" type="slide" axis="0 0 1" range="-.04 .04"/>
      <joint name="g{k}x" type="hinge" axis="1 0 0" range="-30 30"/><joint name="g{k}y" type="hinge" axis="0 1 0" range="-30 30"/>
      <geom class="vis" type="sphere" size=".006" mass=".005"/></body>
  </body>
</body>''')
    n = len(robots);eq = [f'<weld name="rr{i}_{j}" body1="t{i}" body2="t{j}" active="false" solref=".01 1"/>' for i in range(n) for j in range(i + 1, n)]
    eq += [f'<weld name="ro{i}_{o}" body1="g{i}" body2="o{o}" active="false" solref=".01 1"/>' for i in range(n) for o in range(len(objs))]
    return f'''<mujoco model="sbot">
<option timestep="{STEP}" integrator="implicitfast" cone="elliptic"/>
<visual><global offwidth="{px}" offheight="{px}"/><quality shadowsize="0"/><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5"/></visual>
<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="16" height="16"/></asset>
<compiler angle="degree" autolimits="true"/>
<default><joint armature=".001"/><geom solref=".008 1" friction="{P['mu_obj']} .005 .0001"/>
  <default class="static"><geom contype="2" conaffinity="12" rgba=".55 .55 .6 1"/></default>
  <default class="obj"><geom contype="4" conaffinity="15" condim="3"/></default>
  <default class="robot"><geom contype="8" conaffinity="6" rgba=".88 .88 .88 1"/></default>
  <default class="vis"><geom contype="0" conaffinity="0"/></default>
</default>
<worldbody>
<camera name="top" pos="0 0 20" projection="orthographic" fovy="{sy + .2}"/>
<geom name="floor" type="plane" size="{sx / 2} {sy / 2} .1" contype="1" conaffinity="4" rgba=".94 .94 .91 1"/>
{chr(10).join(st)}
{chr(10).join(ob)}
{chr(10).join(rb)}
</worldbody>
<equality>{chr(10).join(eq)}</equality>
</mujoco>'''


class Phys:
    """The MuJoCo world and the robots' drive: each robot follows a target point (moving linearly from A to B over the
    current interval), with its track speed cap, its traction cap, a heading to hold when the target stands, and a turret
    aim (NaN: the turret turns freely)."""

    def __init__(self, arena, segs, circles, goal, objs, robots, px=900):
        self.m = m = mujoco.MjModel.from_xml_string(scene_xml(arena, segs, circles, goal, objs, robots, px));self.d = d = mujoco.MjData(m)
        sx, sy = arena;border = [(-sx / 2, -sy / 2, sx / 2, -sy / 2), (sx / 2, -sy / 2, sx / 2, sy / 2), (sx / 2, sy / 2, -sx / 2, sy / 2), (-sx / 2, sy / 2, -sx / 2, -sy / 2)]
        self.segs = np.array([sg for sg in list(segs) + border if math.hypot(sg[2] - sg[0], sg[3] - sg[1]) > 1e-6] or np.zeros((0, 4)), float).reshape(-1, 4)
        self.legs = np.array(list(circles) + [(goal[0], goal[1], .1)], float).reshape(-1, 3)
        self.obst = np.ones(len(objs), bool)          # floor objects the robots avoid (not one held, not one being gripped)
        self.gone = set()
        n = self.n = len(robots)
        self.rb = np.array([m.body(f'r{k}').id for k in range(n)]);self.tb = np.array([m.body(f't{k}').id for k in range(n)])
        self.gb = np.array([m.body(f'g{k}').id for k in range(n)])
        self.ob = np.array([m.body(f'o{i}').id for i in range(len(objs))], int)
        self.qa = np.array([m.jnt_qposadr[m.joint(f'r{k}x').id] for k in range(n)]);self.da = np.array([m.jnt_dofadr[m.joint(f'r{k}x').id] for k in range(n)])
        d.qpos[self.qa + 2] = [r[2] for r in robots]
        self.eq = {}
        for i in range(n):
            for j in range(i + 1, n):
                self.eq[('r', i, j)] = m.equality(f'rr{i}_{j}').id
            for o in range(len(objs)):
                self.eq[('o', i, o)] = m.equality(f'ro{i}_{o}').id
        mujoco.mj_forward(m, d)
        xy = self.xy();self.A, self.B = xy.copy(), xy.copy();self.t0 = 0.;self.T = 1.
        self.head = np.array([r[2] for r in robots], float);self.vcap = np.full(n, P['v_track']);self.F = np.full(n, P['force'][1])
        self.aim = np.full(n, np.nan);self.iu = np.zeros(n);self.iw = np.zeros(n);self.n_avoid = 0
        I = .5 * .60 * P['r_body'] ** 2 + 2 * .02 * .047 ** 2;self.I = I
        self.static = {g for g in range(m.ngeom) if m.geom_contype[g] == 2}
        self.robot_geom = {g: k for k in range(n) for g in range(m.ngeom) if m.geom_bodyid[g] == self.rb[k] and m.geom_contype[g] == 8}
        self.obj_geom = {g: i for i, b in enumerate(self.ob) for g in range(m.ngeom) if m.geom_bodyid[g] == b}

    def xy(self):
        return self.d.xpos[self.rb, :2].copy()

    def oxy(self, o):
        return self.d.xpos[self.ob[o], :2].copy()

    def heading(self):
        return self.d.qpos[self.qa + 2].copy()

    def speed(self):
        return np.hypot(self.d.qvel[self.da], self.d.qvel[self.da + 1]), np.abs(self.d.qvel[self.da + 2])

    def _key(self, a, b, obj):
        return ('o', a, b) if obj else ('r', min(a, b), max(a, b))

    def weld(self, a, b, obj=False):
        """Rigid connection at the current relative pose: robot a's turret to robot b's turret (or object b)."""
        k = self._key(a, b, obj);e = self.eq[k];m, d = self.m, self.d
        b1 = self.gb[a] if obj else self.tb[k[1]];b2 = self.ob[b] if obj else self.tb[k[2]]
        qi = np.zeros(4);mujoco.mju_negQuat(qi, d.xquat[b1]);dp = np.zeros(3);mujoco.mju_rotVecQuat(dp, d.xpos[b2] - d.xpos[b1], qi)
        qr = np.zeros(4);mujoco.mju_mulQuat(qr, qi, d.xquat[b2])
        m.eq_data[e, :] = 0;m.eq_data[e, 3:6] = dp;m.eq_data[e, 6:10] = qr;m.eq_data[e, 10] = 1.;d.eq_active[e] = 1

    def collect(self, o):
        """A delivered object leaves the arena (parked outside the camera's view, touching nothing)."""
        m, d = self.m, self.d;j = m.body_jntadr[self.ob[o]];a = m.jnt_qposadr[j];v = m.jnt_dofadr[j]
        d.qpos[a:a + 7] = [50. + o, 50., .05, 1., 0., 0., 0.];d.qvel[v:v + 6] = 0.
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == self.ob[o]:
                m.geom_contype[g] = m.geom_conaffinity[g] = 0
        self.gone.add(o)

    def unweld(self, a, b, obj=False):
        self.d.eq_active[self.eq[self._key(a, b, obj)]] = 0

    def welded(self, a, b, obj=False):
        return bool(self.d.eq_active[self.eq[self._key(a, b, obj)]])

    def control(self):
        d = self.d;q, v = d.qpos, d.qvel
        p = d.xpos[self.rb, :2];psi = q[self.qa + 2]
        f = min(1., max(0., (d.time - self.t0) / self.T))
        tgt = self.A + (self.B - self.A) * f;tv = (self.B - self.A) / self.T if f < 1. else np.zeros_like(self.A)
        vc = tv + KP * (tgt - p);sp = np.hypot(vc[:, 0], vc[:, 1])
        vc *= np.minimum(1., self.vcap / np.maximum(sp, 1e-9))[:, None];vc = self.avoid(p, vc, tgt);sp = np.hypot(vc[:, 0], vc[:, 1])
        vc *= np.minimum(1., self.vcap / np.maximum(sp, 1e-9))[:, None];sp = np.minimum(sp, self.vcap)
        mov = sp > .003
        hd = np.where(mov, np.arctan2(vc[:, 1], vc[:, 0]), np.where(np.isnan(self.head), psi, self.head))
        err = _wrap(hd - psi);back = mov & (np.abs(err) > np.pi / 2);err = np.where(back, _wrap(err + np.pi), err)
        u_c = np.where(mov, sp * np.cos(err) * np.where(back, -1., 1.), 0.)
        w_c = np.clip(KPSI * err, -2 * P['v_track'] / P['b_track'], 2 * P['v_track'] / P['b_track'])
        s = (np.abs(u_c) + np.abs(w_c) * P['b_track'] / 2) / self.vcap;sc = 1. / np.maximum(1., s);u_c *= sc;w_c *= sc
        c, sn = np.cos(psi), np.sin(psi);vx, vy, w = v[self.da], v[self.da + 1], v[self.da + 2]
        u, vl = vx * c + vy * sn, -vx * sn + vy * c;m = P['m_robot']
        tmax = self.F * P['b_track'] / 2       # (track speed PI control up to the traction cap: the motors' speed loop)
        self.iu = np.clip(self.iu + KI * (u_c - u) * STEP, -self.F / m, self.F / m);Fl = np.clip(m * (KV * (u_c - u) + self.iu), -self.F, self.F)
        self.iw = np.clip(self.iw + KIW * (w_c - w) * STEP, -tmax / self.I, tmax / self.I);tq = np.clip(self.I * (KW * (w_c - w) + self.iw), -tmax, tmax)
        Ft = np.clip(-m * KLAT * vl, -P['mu_robot'] * m * G, P['mu_robot'] * m * G)
        d.xfrc_applied[self.rb, 0] = Fl * c - Ft * sn;d.xfrc_applied[self.rb, 1] = Fl * sn + Ft * c;d.xfrc_applied[self.rb, 5] = tq
        aim = ~np.isnan(self.aim);ta = q[self.qa + 3]
        d.qfrc_applied[self.da + 3] = np.where(aim, KT * _wrap(np.nan_to_num(self.aim) - psi - ta) - DT_ * v[self.da + 3], 0.)

    def _obstacles(self, q):
        """(offset from the obstacle's nearest point, clearance of a robot body) for the points q against every leg (and
        the goal), wall or obstacle segment and floor object the robots avoid."""
        P2 = q[:, None, :];R = P['r_body'];out = []
        if len(self.legs):
            dv = P2 - self.legs[None, :, :2];out.append((dv, np.hypot(dv[..., 0], dv[..., 1]) - self.legs[None, :, 2] - R))
        if len(self.segs):
            a, b = self.segs[:, :2], self.segs[:, 2:];ab = b - a;L2 = np.maximum((ab ** 2).sum(1), 1e-12)
            t = np.clip(((P2 - a[None]) * ab[None]).sum(2) / L2[None], 0., 1.);dv = P2 - (a[None] + t[..., None] * ab[None])
            out.append((dv, np.hypot(dv[..., 0], dv[..., 1]) - .01 - R))
        if len(self.ob) and self.obst.any():
            o = self.d.xpos[self.ob[self.obst], :2];dv = P2 - o[None];out.append((dv, np.hypot(dv[..., 0], dv[..., 1]) - P['r_obj'] - R))
        return out

    @staticmethod
    def _unit(dv):
        n = np.hypot(dv[..., 0], dv[..., 1])[..., None];u = dv / np.maximum(n, 1e-9)
        return np.where(n > 1e-9, u, np.array([1., 0.]))

    def free(self, q, margin=.005):
        """The points q moved out of any obstacle to a body clearance of margin: a place of the plan inside an obstacle the
        planner's 0.1 m grid did not hold (a leg between cell centres) is reached at its edge (8.86 engineering smoke)."""
        q = np.array(q, float)
        for _ in range(3):
            sh = np.zeros_like(q)
            for dv, dist in self._obstacles(q):
                sh += (np.clip(margin - dist, 0., None)[..., None] * self._unit(dv)).sum(1)
            if not sh.any():
                break
            q += sh
        return q

    def avoid(self, p, vc, tgt, AV=.015):
        """The s-bot's reflex (infrared proximity, 15 cm, H6): within AV of a wall, obstacle, leg, the goal or a floor
        object, the part of the command into it is dropped; head-on, it goes round on the side of its target."""
        nv = np.zeros_like(p);dmin = np.full(len(p), np.inf)
        for dv, dist in self._obstacles(p):
            nv += (np.clip(AV - dist, 0., AV)[..., None] * self._unit(dv)).sum(1);dmin = np.minimum(dmin, dist.min(1) if dist.shape[1] else np.inf)
        nn = np.hypot(nv[:, 0], nv[:, 1]);has = nn > 1e-9;nh = nv / np.maximum(nn, 1e-9)[:, None]
        dot = (vc * nh).sum(1);into = has & (dot < 0);out = vc - np.where(into, dot, 0.)[:, None] * nh
        sp0 = np.hypot(vc[:, 0], vc[:, 1]);sp1 = np.hypot(out[:, 0], out[:, 1]);th = np.stack([-nh[:, 1], nh[:, 0]], 1)
        side = np.sign(((tgt - p) * th).sum(1));side[side == 0] = 1.
        head = into & (sp1 < .5 * sp0);out += np.where(head, .8 * sp0 * side, 0.)[:, None] * th
        out += np.where(has & (dmin < .005), .03, 0.)[:, None] * nh
        self.n_avoid += int(into.sum())
        return out

    def run(self, T):
        for _ in range(int(round(T / STEP))):
            self.control();mujoco.mj_step(self.m, self.d)

    def contacts(self):
        """(robot k, static) pairs, (object o, static) pairs and (robot k, object o) pairs in contact now."""
        rs, os_, ro = set(), set(), set();d = self.d
        for c in d.contact[:d.ncon]:
            g1, g2 = int(c.geom1), int(c.geom2)
            for a, b in ((g1, g2), (g2, g1)):
                if a in self.robot_geom and b in self.static:
                    rs.add(self.robot_geom[a])
                elif a in self.obj_geom and b in self.static:
                    os_.add(self.obj_geom[a])
                elif a in self.robot_geom and b in self.obj_geom:
                    ro.add((self.robot_geom[a], self.obj_geom[b]))
        return rs, os_, ro


class Video:
    """Top view of the whole arena (welds drawn as lines: robot to robot dark, robot to object orange) with a side panel:
    time, objects delivered, a close-up that follows the unit doing a skill (else one carrying, else the first), each
    robot moving / still with its still seconds, the physical delays. ffmpeg: 2 frames per mission second, 30 per second
    of video (15x)."""
    FPS_SIM, FPS, PW = 2., 30, 380

    def __init__(self, phys, path, names, arena):
        from PIL import Image, ImageDraw, ImageFont
        self.Image, self.Draw = Image, ImageDraw;self.font = ImageFont.load_default(15);self.small = ImageFont.load_default(12)
        self.ph = phys;self.names = names;ex, ey = arena[0] + .2, arena[1] + .2;self.s = 900. / max(ex, ey)
        self.W, self.H = int(round(ex * self.s / 2)) * 2, int(round(ey * self.s / 2)) * 2;self.CH = max(self.H, 720)
        self.r = mujoco.Renderer(phys.m, self.H, self.W);self.zr = mujoco.Renderer(phys.m, 300, self.PW - 20)
        self.cam = mujoco.MjvCamera();self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE;self.cam.distance, self.cam.elevation, self.cam.azimuth = 1.0, -50., 120.
        self.look = None
        self.p = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{self.W + self.PW}x{self.CH}',
                                   '-r', str(self.FPS), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22', str(path)], stdin=subprocess.PIPE)

    def frame(self, t, units_of, still, moving, delays, delivered, n_obj, focus, caption):
        ph = self.ph;self.r.update_scene(ph.d, camera='top');img = self.Image.fromarray(self.r.render());dr = self.Draw.Draw(img)
        px = lambda q: (self.W / 2 + q[0] * self.s, self.H / 2 - q[1] * self.s);xy = ph.xy()
        for (kind, a, b), e in ph.eq.items():
            if ph.d.eq_active[e]:
                dr.line([px(xy[a]), px(xy[b] if kind == 'r' else ph.oxy(b))], fill=(40, 40, 40) if kind == 'r' else (230, 120, 0), width=3)
        for k, nm in enumerate(self.names):
            X, Y = px(xy[k]);dr.ellipse((X - 6, Y - 6, X + 6, Y + 6), outline=(0, 0, 0), width=1)
            dr.text((X + 7, Y - 17), nm.replace('M', '').replace(':', ''), fill=(0, 0, 0), font=self.small)
        tgt = xy[focus];self.look = tgt if self.look is None else self.look + .3 * (tgt - self.look)
        self.cam.lookat[:] = [self.look[0], self.look[1], .05];self.zr.update_scene(ph.d, camera=self.cam);zoom = self.Image.fromarray(self.zr.render())
        canvas = self.Image.new('RGB', (self.W + self.PW, self.CH), (255, 255, 255));canvas.paste(img, (0, 0));dr = self.Draw.Draw(canvas)
        x0 = self.W + 10;y = 10
        dr.text((x0, y), f't = {t:7.1f} s   (video 15x)     delivered {delivered} / {n_obj}', fill=(0, 0, 0), font=self.font);y += 26
        dr.text((x0, y), f'close-up: {caption}', fill=(0, 0, 0), font=self.small);y += 18
        canvas.paste(zoom, (x0, y));dr.rectangle((x0, y, x0 + zoom.width - 1, y + zoom.height - 1), outline=(150, 150, 150));y += zoom.height + 12
        for k, nm in enumerate(self.names):
            dr.rectangle((x0, y + 2, x0 + 12, y + 14), fill=(20, 150, 50) if moving[k] else (200, 40, 40))
            dr.text((x0 + 20, y), f'{nm:6s} {units_of[k]:10s} still {still[k]:6.0f} s', fill=(0, 0, 0), font=self.font);y += 21
        y += 6;dr.text((x0, y), f'still, all robots {sum(still):7.0f} s', fill=(0, 0, 0), font=self.font);y += 21
        dr.text((x0, y), f'physical delay {sum(delays.values()):6.0f} s  ' + ' '.join(f'{k} {v:.0f}' for k, v in sorted(delays.items())), fill=(0, 0, 0), font=self.small)
        self.p.stdin.write(np.asarray(canvas).tobytes())

    def close(self):
        self.p.stdin.close();self.p.wait();self.r.close();self.zr.close()


class Layer:
    """The physical layer of one mission (env.tick_hook, after B's sensing)."""

    def __init__(self, env, video=None):
        self.env = env;L = env.L
        self.phys = {u.uid: sorted(u.members, key=lambda m: 'HAC'.index(m[-1])) for u in env.units.values()}   # H-A-C (8.86)
        self.names = sorted(m for u in env.units.values() for m in u.members);self.k = {m: i for i, m in enumerate(self.names)}
        rob = [None] * len(self.names)
        for uid, order in self.phys.items():
            u = env.units[uid];c, s = math.cos(u.th), math.sin(u.th)
            for j, m in enumerate(order):
                rob[self.k[m]] = (u.x - j * P['pitch'] * c, u.y - j * P['pitch'] * s, u.th, int(m.split(':')[0][1:]) - 1)
        self.ph = Phys(L['arena'], L['segments'], L['circles'], env.goal_xy, [(o['xy'][0], o['xy'][1], o['cls']) for o in env.objects], rob)
        for order in self.phys.values():
            for a, b in zip(order, order[1:]):
                self.ph.weld(self.k[a], self.k[b])
        self.seen = len(env.log);self.state = [o['state'] for o in env.objects];self.held = {}     # object -> robot index
        self.sk = {};self.late_prev = set();self.consec = collections.Counter();self.delay = collections.Counter();self.udelay = collections.Counter()
        self.anom = collections.Counter();self.fail = None;self.deliv = {};self.disp = {}
        self.still = np.zeros(len(self.names));self.n_ov = self.s_ov = 0;self.ov = set()
        self.c_rs = collections.Counter();self.c_os = collections.Counter();self.c_ro = collections.Counter()
        self.e_rs = self.e_os = self.e_ro = 0;self.s_rd = 0.;self.s_inside = 0.;self.prev_rs, self.prev_os, self.prev_ro = set(), set(), set()
        self.o0 = {o: self.ph.oxy(o) for o in range(len(env.objects))}
        self.video = Video(self.ph, video, self.names, L['arena']) if video else None;self._next_frame = 0.
        prev = env.tick_hook

        def hook(e):
            if prev:
                prev(e)
            self.tick(e)
        env.tick_hook = hook

    # ---- bookkeeping of the env's events
    def _sync(self, e):
        uid_of = {frozenset(u.members): u.uid for u in e.units.values()}
        for t, uid, what, arg in e.log[self.seen:]:
            if what == 'DECOUPLED':
                whole = self.phys.pop(uid);a, b = arg
                front, back = [m for m in whole if m[-1] in a], [m for m in whole if m[-1] in b]
                if self.ph.welded(self.k[front[-1]], self.k[back[0]]):
                    self.ph.unweld(self.k[front[-1]], self.k[back[0]])
                for part in (front, back):
                    self.phys[uid_of.get(frozenset(part), part[0])] = part
        self.seen = len(e.log)
        cur = {u.uid: set(u.members) for u in e.units.values()}
        for uid, v in cur.items():
            if uid not in self.phys or set(self.phys[uid]) != v:            # a coupling: the follower's chain goes behind
                lead = self.phys.pop(uid);fol = [self.phys.pop(j) for j in list(self.phys) if set(self.phys[j]) <= v and j != uid]
                assert len(fol) == 1, (uid, v, lead, fol)
                a, b = self.k[lead[-1]], self.k[fol[0][0]]
                if not self.ph.welded(a, b):
                    self.anom['couple_forced'] += 1;self.ph.weld(a, b)
                self.phys[uid] = lead + fol[0]
        for o, ob in enumerate(e.objects):
            if ob['state'] != self.state[o]:
                if ob['state'] == 'aboard' and o not in self.held:
                    self.anom['grab_forced'] += 1;self.held[o] = self.k[self.phys[ob['holder']][0]];self.ph.weld(self.held[o], o, True)
                if ob['state'] == 'delivered' and o in self.held:
                    self.ph.unweld(self.held.pop(o), o, True)
                    self.deliv[o] = float(np.hypot(*(self.ph.oxy(o) - np.array(e.goal_xy))))
                    self.ph.collect(o)        # the nest takes it (as the fast simulator: a delivered object leaves the map)
                self.state[o] = ob['state']

    # ---- targets
    def _carrying(self, u):
        ks = {self.k[m] for m in u.members}
        return bool(u.cargo) or any(r in ks for r in self.held.values())

    def _place(self, u, t):
        """Each robot's place at time t: the plan's pose for the front robot, the others keeping the group's present shape
        (s-bots move a connected group in any direction, their tracks turning under the turrets, so a turn in place of the
        plan needs no motion; a group cannot turn an object about its front robot, 8.86 engineering smoke). Only the
        approach to grip turns the group, so that the front robot's gripper faces the object (skill acq)."""
        x, y, th = u.pose_at(t) if u.motion else (u.x, u.y, u.th);order = self.phys[u.uid];xy = self.ph.xy();f = xy[self.k[order[0]]]
        return {m: (x + xy[self.k[m], 0] - f[0], y + xy[self.k[m], 1] - f[1]) for m in order}, th

    def _cap(self, e, u, cls=None):
        cs = [e.objects[o]['cls'] for o in u.cargo] + ([cls] if cls else [])
        return P['v_free'] * e.sys.s['transport']['frac'][str(max(cs))][str(u.n)] if cs else P['v_track']

    def _skill(self, e, u):
        """The skill this unit executes now (created on first sight), or None. kinds: acq (front robot grips the object and
        holds it there until the phase's draw; taken aboard, the plan's next places pull it along), cpl (the follower grips the leader's rear robot), dec (the cut is
        opened, the rear part backs to where the fast simulator puts it)."""
        o, ph = u.option, (u.phases[0] if u.phases else None)
        if not o or not ph:
            return None
        sk = self.sk.get(u.uid)
        if o['kind'] == 'ACQUIRE' and ph['kind'] == 'acquire':
            mine = sk and sk['kind'] == 'acq' and sk['obj'] == o['obj']
            if not mine and (e.objects[o['obj']]['state'] != 'floor' or o['obj'] in self.held):
                return None               # (gone, or carried by another unit that it did not hear of: the phase ends NOT_FOUND)
            if not mine:
                sk = self.sk[u.uid] = dict(kind='acq', obj=o['obj'], dir=(math.cos(u.th), math.sin(u.th)), stage='approach', tc=None)
            return sk
        if o['kind'] == 'COUPLING' and ph['kind'] == 'couple' and u.uid == o['fol'] and o['lead'] in e.units:
            if not (sk and sk['kind'] == 'cpl' and sk['lead'] == o['lead']):
                lead = e.units[o['lead']]
                sk = self.sk[u.uid] = dict(kind='cpl', lead=o['lead'], dir=(math.cos(lead.th), math.sin(lead.th)), stage='approach', tc=None)
            return sk
        if o['kind'] == 'DECOUPLE' and ph['kind'] == 'decouple':
            if not (sk and sk['kind'] == 'dec'):
                whole = self.phys[u.uid];a, b = o['into'];front = [m for m in whole if m[-1] in a];back = [m for m in whole if m[-1] in b]
                if whole[-len(back):] != back:
                    self.anom['split_not_tail'] += 1
                self.ph.unweld(self.k[front[-1]], self.k[back[0]]);c, s = math.cos(u.th), math.sin(u.th)
                sk = self.sk[u.uid] = dict(kind='dec', stage='open', back={m: (u.x - (len(front) + .7 + j) * P['pitch'] * c,
                                                                                 u.y - (len(front) + .7 + j) * P['pitch'] * s) for j, m in enumerate(back)})
            return sk
        return None

    def _end_skills(self, e):
        """Skills whose phase is over: an object gripped but not taken aboard (ACQUIRE_FAILED, NOT_FOUND) is let go; a
        follower welded to a leader that did not couple (COUPLE_FAILED) lets go."""
        for uid, sk in list(self.sk.items()):
            u = e.units.get(uid);live = u is not None and self._skill(e, u) is sk
            if live:
                continue
            if sk['kind'] == 'acq' and sk.get('robot') is not None and e.objects[sk['obj']]['state'] != 'aboard':
                self.ph.unweld(sk['robot'], sk['obj'], True);self.held.pop(sk['obj'], None)
            if sk['kind'] == 'cpl' and sk.get('pair') and (u is not None and uid in e.units and sk['lead'] in e.units and uid != sk['lead']):
                self.ph.unweld(*sk['pair'])
            del self.sk[uid]

    def _set_targets(self, e, now):
        """Targets for the coming chunk: per unit its places (A at the chunk's start, B at the second's end) or its skill's."""
        ph = self.ph;A, B = ph.A.copy(), ph.B.copy()
        for u in e.units.values():
            k = [self.k[m] for m in self.phys[u.uid]];F = P['force'][min(u.n, 3)];ph.F[k] = F
            pa, th = self._place(u, now);pb, _ = self._place(u, self.t_end)
            if u.uid in self.late_prev:       # (postponed last second: its plan now repeats that second; the places stay
                pa = pb                       #  where it is going, not back where the plan was a second before: run 2 defect)
            for m in self.phys[u.uid]:
                A[self.k[m]] = pa[m];B[self.k[m]] = pb[m]
            ph.head[k] = th;ph.vcap[k] = self._cap(e, u);ph.aim[k] = np.nan
            sk = self._skill(e, u)
            if sk is None:
                continue
            if sk['kind'] == 'dec':
                for m, xy in sk['back'].items():
                    A[self.k[m]] = B[self.k[m]] = xy
                continue
            xy = ph.xy()
            if sk['kind'] == 'acq':
                front = k[0];oxy = ph.oxy(sk['obj'])
                if sk['stage'] in ('approach', 'close') and np.hypot(*(oxy - np.array(e.objects[sk['obj']]['xy']))) > .3:
                    self.fail = self.fail or f'object {sk["obj"]} displaced {np.hypot(*(oxy - np.array(e.objects[sk["obj"]]["xy"]))):.2f} m before its grip'
                if sk['stage'] in ('approach', 'close'):
                    if 'pdir' not in sk:          # (the line from the front robot to the object, as it stands at the start)
                        v = oxy - xy[front];sk['pdir'] = tuple(v / max(np.hypot(*v), 1e-9))
                    dx, dy = sk['pdir'];g = oxy - (P['r_obj'] + P['grip']) * np.array([dx, dy])
                    if len(k) == 1:
                        A[front] = B[front] = g;ph.aim[front] = math.atan2(oxy[1] - xy[front, 1], oxy[0] - xy[front, 0])
                    else:                         # the group turns as one about its front robot until that gripper faces it
                        D = _wrap(math.atan2(dy, dx) - ph.d.qpos[ph.qa[front] + 2] - ph.d.qpos[ph.qa[front] + 3]);c, s_ = math.cos(D), math.sin(D)
                        for i in k:
                            r = xy[i] - xy[front];A[i] = B[i] = g + np.array([c * r[0] - s_ * r[1], s_ * r[0] + c * r[1]])
                    ph.vcap[k] = P['v_approach'];sk['goal'] = tuple(g);sk['front'] = front
                else:                             # held: stay at the grip until the phase ends
                    xy0 = xy[front];g = np.array(sk['goal'])
                    for i in k:
                        A[i] = B[i] = g + xy[i] - xy0
                    ph.vcap[k] = self._cap(e, u, e.objects[sk['obj']]['cls'])
            if sk['kind'] == 'cpl':
                lead = e.units[sk['lead']];lo = self.phys[lead.uid];rear = self.k[lo[-1]];f = k[0];rxy = xy[rear]
                if 'ang' not in sk:               # any free side of the rear robot's ring, the follower's own side first
                    a0 = math.atan2(*(xy[f] - rxy)[::-1]);others = [i for i in range(len(xy)) if i not in (f, rear)];sk['ang'] = a0
                    for da in [0.] + [sg * math.radians(15 * j) for j in range(1, 13) for sg in (1, -1)]:
                        g = rxy + P['pitch'] * np.array([math.cos(a0 + da), math.sin(a0 + da)])
                        if all(math.dist(g, xy[i]) >= .13 for i in others) and min(d.min() for _, d in ph._obstacles(g[None]) if d.size) >= .01:
                            sk['ang'] = a0 + da;break
                g = rxy + P['pitch'] * np.array([math.cos(sk['ang']), math.sin(sk['ang'])])
                A[f] = B[f] = g;sk['goal'] = tuple(g);sk['front'] = f;sk['rear'] = rear
                if sk['stage'] in ('approach', 'close'):
                    ph.vcap[f] = P['v_approach'];ph.aim[f] = math.atan2(rxy[1] - xy[f, 1], rxy[0] - xy[f, 0])
                    if len(lo) == 1:                  # a single leader turns its gripper away from the follower
                        ph.aim[rear] = sk['ang'] + math.pi
        tg = {sk['obj'] for sk in self.sk.values() if sk['kind'] == 'acq' and sk['stage'] in ('approach', 'close')}
        ph.obst[:] = [ob['state'] == 'floor' and o not in self.held and o not in tg for o, ob in enumerate(e.objects)]
        ph.A, ph.B = ph.free(A), ph.free(B);self.s_inside += CHUNK * bool((np.hypot(*(ph.B - B).T) > .01).any())

    def _advance_skills(self, e):
        ph = self.ph;xy = ph.xy();now = ph.d.time
        for uid, sk in self.sk.items():
            if sk['kind'] not in ('acq', 'cpl') or 'goal' not in sk:
                continue
            f = sk['front']
            if sk['stage'] == 'approach' and math.dist(xy[f], sk['goal']) < .01:
                sk['stage'] = 'close';sk['tc'] = now
            if sk['stage'] == 'close' and now - sk['tc'] >= P['close_s'] - 1e-9:
                if sk['kind'] == 'acq':
                    ph.weld(f, sk['obj'], True);self.held[sk['obj']] = f;sk['robot'] = f
                    self.disp[sk['obj']] = float(np.hypot(*(ph.oxy(sk['obj']) - self.o0[sk['obj']])))
                    sk['stage'] = 'held'      # (it waits there: the fast simulator draws the outcome at the phase end;
                    #                           taken aboard, the group then pulls it to the plan's pose; failed, it lets go
                    #                           where it lies. S6 run 1 defect: it pulled it back before the draw)
                else:
                    ph.weld(f, sk['rear']);sk['pair'] = (f, sk['rear']);sk['stage'] = 'done'

    def _skill_done(self, e, u, sk):
        if sk['kind'] == 'dec':
            return all(math.dist(self.ph.xy()[self.k[m]], xy) <= TOL for m, xy in sk['back'].items())
        if sk['kind'] == 'cpl':
            return sk['stage'] == 'done'
        return sk['stage'] == 'held'

    def _lag(self, e, u):
        pb, _ = self._place(u, self.t_end);xy = self.ph.xy();ms = self.phys[u.uid]
        q = self.ph.free(np.array([pb[m] for m in ms]))
        return max(math.dist(xy[self.k[m]], q[j]) for j, m in enumerate(ms))

    def _postpone(self, u, dt):
        u.motion = [(a + dt, b + dt, p, q) for a, b, p, q in u.motion]
        for ph in u.phases:
            if 'end' in ph:
                ph['end'] += dt

    def _cause(self, u):
        ph = u.phases[0]['kind'] if u.phases else '-'
        if ph == 'travel' and u.motion:
            seg = next((s for s in u.motion if s[0] <= self.env.t <= s[1]), u.motion[0])
            return 'turn' if seg[2][:2] == seg[3][:2] else 'run'
        return ph

    # ---- one second
    def tick(self, e):
        if self.fail:
            e.done = True;return
        self._sync(e);self._end_skills(e);t = e.t;self.t_end = t + e.dt;ph = self.ph
        ph.t0, ph.T = ph.d.time, e.dt
        units_of = [''] * len(self.names)
        for u in e.units.values():
            for m in u.members:
                units_of[self.k[m]] = u.ut + ('+' if u.cargo else '')
        for c in range(int(round(e.dt / CHUNK))):
            now = t + c * CHUNK
            self._set_targets(e, now);ph.t0, ph.T = ph.d.time, max(self.t_end - now, CHUNK)
            ph.run(CHUNK);self._advance_skills(e);self._observe(e, units_of)
        # the gate: places not reached, or a skill not done when its phase would end -> the unit's plan waits a second
        late = set()
        for u in e.units.values():
            sk = self.sk.get(u.uid)
            sk = sk if sk is not None and self._skill(e, u) is sk else None
            if sk is not None:
                ends = u.phases[0].get('end', math.inf) <= self.t_end + 1e-9
                if ends and not self._skill_done(e, u, sk):
                    late.add(u.uid)
            elif self._lag(e, u) > TOL:
                late.add(u.uid)
        for uid in list(late):
            o = e.units[uid].option
            if o and o.get('kind') == 'COUPLING':
                late |= {w for w in (o.get('lead'), o.get('fol')) if w in e.units}
        for uid, u in e.units.items():
            if uid in late:
                self.delay[self._cause(u)] += e.dt;self.udelay[uid] += e.dt;self._postpone(u, e.dt);self.consec[uid] += e.dt
                if self.consec[uid] >= STUCK_S:
                    rs, os_, ro = ph.contacts()
                    self.fail = f'unit {uid} ({u.ut}, {u.option["kind"] if u.option else "-"}) late {STUCK_S:.0f} s; touching static: ' \
                                f'{[self.names[k] for k in rs]}, object-static {sorted(os_)}'
            else:
                self.consec[uid] = 0.
        self.late_prev = late
        if self.fail:
            e.done = True

    def _observe(self, e, units_of):
        ph = self.ph;v, w = ph.speed();mov = (v > .01) | (w > .2);self.still += np.where(mov, 0., CHUNK)
        rs, os_, ro = ph.contacts();held = set(self.held)
        os_ = {o for o in os_ if o in held};rd = {(k, o) for k, o in ro if e.objects[o]['state'] == 'delivered'}
        ro = {(k, o) for k, o in ro if o not in held and e.objects[o]['state'] == 'floor'}
        for k in rs:
            self.c_rs[self.names[k]] += CHUNK
        for o in os_:
            self.c_os[o] += CHUNK
        for k, o in ro:
            self.c_ro[o] += CHUNK
        self.s_rd += CHUNK * bool(rd)
        self.e_rs += len(rs - self.prev_rs);self.e_os += len(os_ - self.prev_os);self.e_ro += len(ro - self.prev_ro)
        self.prev_rs, self.prev_os, self.prev_ro = rs, os_, ro
        xy = ph.xy();ov = set()              # (robots pass through each other: any two bodies overlapping)
        for i in range(len(xy)):
            for j in range(i + 1, len(xy)):
                if math.dist(xy[i], xy[j]) < 2 * P['r_body']:
                    ov.add((i, j))
        self.n_ov += len(ov - self.ov);self.s_ov += CHUNK * bool(ov);self.ov = ov
        if self.video and ph.d.time + 1e-9 >= self._next_frame:
            self._next_frame += 1. / Video.FPS_SIM
            busy = [(uid, sk) for uid, sk in self.sk.items() if uid in e.units and sk.get('stage') != 'done']
            carry = [u for u in e.units.values() if self._carrying(u)]
            u = e.units[busy[0][0]] if busy else (carry[0] if carry else next(iter(e.units.values())))
            what = {'acq': 'gripping an object', 'cpl': 'connecting', 'dec': 'splitting'}.get(busy[0][1]['kind'], '') if busy else ('pulling an object' if carry else '')
            self.video.frame(ph.d.time, units_of, self.still, mov, self.delay, sum(o['state'] == 'delivered' for o in e.objects), len(e.objects),
                             self.k[self.phys[u.uid][0]], f'{u.uid} ({u.ut}) {what}')

    def record(self):
        e = self.env;far = {o: d for o, d in self.deliv.items() if d > .6}
        never = {o: float(np.hypot(*(self.ph.oxy(o) - self.o0[o]))) for o in range(len(e.objects)) if o not in self.disp}
        return dict(ok=bool(e.success) and not self.fail and not far, env_ok=bool(e.success), fail=self.fail, t=float(e.t),
                    delay=dict(self.delay), delay_total=float(sum(self.delay.values())), anomalies=dict(self.anom),
                    deliver_dist_max=max(self.deliv.values(), default=None), deliver_far=far,
                    grip_displacement_max=max(self.disp.values(), default=0.), unheld_displacement_max=max(never.values(), default=0.),
                    contact_robot_static_s=round(sum(self.c_rs.values()), 1), contact_robot_static_events=self.e_rs,
                    contact_held_static_s=round(sum(self.c_os.values()), 1), contact_held_static_events=self.e_os,
                    contact_robot_object_s=round(sum(self.c_ro.values()), 1), contact_robot_object_events=self.e_ro,


                    overlaps=self.n_ov, overlap_s=round(self.s_ov, 1), avoid_steps=self.ph.n_avoid, plan_inside_obstacle_s=round(self.s_inside, 1), still_s={m: round(float(s), 1) for m, s in zip(self.names, self.still)})


# ------------------------------------------------------------------ missions
CODE = hashlib.sha1(Path(__file__).read_bytes()).hexdigest()[:8]      # (at import: the code this process runs)


def code_digest():
    return CODE


def mission(f, li, radio, arm, video=None, seed=0, mix='nominal'):
    sys.path.insert(0, str(HERE / 'diag/d83'))
    import learned_dev as D  # noqa: E402  (B's environment and the learned arms, as in S4)
    import head_train
    import joint_rpi as J
    import planned
    from sim import load_layouts
    lay = load_layouts(f)[li];sets = len({m.split(':')[0] for m in lay['robots']});A = D.arms()
    b = J.base(*A[arm], sets) if arm in A else J.base(arm, '', '', sets)
    env = head_train.make_env(lay, head_train.env_seed(lay, seed), radio, None, mix)
    layer = Layer(env, video);w0 = time.time()
    t = head_train.play(env, planned.Planned(b['chooser'], b['explorer'], None, b['allocator']))
    if layer.video:
        layer.video.close()
    return dict(file=f, sets=sets, li=li, s=seed, r=radio, mix=mix, arm=arm, play_t=t, wall_s=round(time.time() - w0, 1),
                code=code_digest(), env_stats=dict(D.sbot_dev.LAST), **layer.record())


# ------------------------------------------------------------------ E-M0
def calib():
    """(a) free drive, (b) the pull table, (c) the skills, on a flat floor (8.86)."""
    out = {}
    ph = Phys((6., 6.), [], [], (2.8, 2.8), [], [(0., 0., 0., 0)])
    x0 = ph.xy()[0].copy();ph.A = x0[None].copy()
    for s in range(15):
        ph.t0, ph.T = ph.d.time, 1.;ph.A = np.array([[x0[0] + P['v_free'] * s, 0.]]);ph.B = ph.A + [[P['v_free'], 0.]];ph.run(1.)
    out['a_free_15s_m'] = float(ph.xy()[0, 0] - x0[0])
    frac = json.loads((HERE / 'systems/sbot.json').read_text())['transport']['frac']
    table = {}
    for n in (1, 2, 3):
        for c in (1, 2, 3):
            # the chain along -x behind the leader at the origin, the object gripped in front (+x); the unit pulls it backwards
            rob = [(-j * P['pitch'], 0., 0., 0) for j in range(n)]
            ph = Phys((8., 4.), [], [], (3.8, 1.8), [(P['r_obj'] + P['grip'], 0., c)], rob);ph.F[:] = P['force'][n]
            for j in range(n - 1):
                ph.weld(j, j + 1)
            ph.weld(0, 0, True);v = P['v_free'] * float(frac.get(str(c), {}).get(str(n), .5));ph.vcap[:] = v * 1.25 + 1e-3
            o0 = ph.oxy(0);start = ph.xy().copy()
            for s in range(15):
                ph.t0, ph.T = ph.d.time, 1.;ph.A = start - [[v * s, 0.]];ph.B = start - [[v * (s + 1), 0.]];ph.run(1.)
            moved = float(np.hypot(*(ph.oxy(0) - o0)));got = moved / 15.
            table[f'n{n}_c{c}'] = dict(cmd=round(v, 4), mean_speed=round(got, 4), moved_m=round(moved, 3),
                                       verdict='pulls' if got >= .9 * v else ('cannot' if moved < .05 else 'between'))
    out['b_pull'] = table
    # (c) coupling from the staging pose (0.5 m behind the rear robot) and gripping from 0.5 m, then back with the object
    ph = Phys((6., 4.), [], [], (2.8, 1.8), [], [(0., 0., 0., 0), (-.5, 0., 0., 0)])
    ph.A = ph.B = np.array([[0., 0.], [-P['pitch'], 0.]]);ph.vcap[1] = P['v_approach'];t = 0.;tc = None
    while t < 30.:
        ph.aim[1] = 0.;ph.run(CHUNK);t += CHUNK
        if tc is None and math.dist(ph.xy()[1], (-P['pitch'], 0.)) < .01:
            tc = t
        if tc is not None and t - tc >= P['close_s'] - 1e-9:
            ph.weld(0, 1);break
    out['c_couple_s'] = round(t, 1) if ph.welded(0, 1) else None
    res = {}
    for n, c in ((1, 1), (2, 2), (3, 3)):
        rob = [(-.5 - j * P['pitch'], 0., 0., 0) for j in range(n)]
        ph = Phys((8., 4.), [], [], (3.8, 1.8), [(0., 0., c)], rob);ph.F[:] = P['force'][n]
        for j in range(n - 1):
            ph.weld(j, j + 1)
        g = -(P['r_obj'] + P['grip']);home = np.array([[-.5 - j * P['pitch'], 0.] for j in range(n)])
        ph.A = ph.B = np.array([[g - j * P['pitch'], 0.] for j in range(n)]);ph.vcap[:] = P['v_approach'];t = 0.;tc = None;stage = 'approach'
        while t < 60.:
            if stage == 'approach':
                ph.aim[0] = 0.
            ph.run(CHUNK);t += CHUNK
            if stage == 'approach' and math.dist(ph.xy()[0], (g, 0.)) < .01:
                stage, tc = 'close', t
            if stage == 'close' and t - tc >= P['close_s'] - 1e-9:
                ph.weld(0, 0, True);stage = 'back';ph.aim[0] = np.nan;ph.A = ph.B = home;ph.t0 = ph.d.time
                ph.vcap[:] = P['v_free'] * float(frac[str(c)][str(n)])
            if stage == 'back' and np.max(np.hypot(*(ph.xy() - home).T)) <= TOL:
                break
        res[f'n{n}_c{c}'] = round(t, 1) if stage == 'back' else None
    out['c_acquire_s'] = res
    ok_a = abs(out['a_free_15s_m'] - 2.32) <= .03 * 2.32
    ok_b = all(v['verdict'] == ('pulls' if int(k[1]) >= int(k[4]) else 'cannot') for k, v in table.items())
    ok_c = out['c_couple_s'] is not None and out['c_couple_s'] <= 20.7 and all(v is not None and v <= 34.9 for v in res.values())
    out['verdict'] = dict(a=ok_a, b=ok_b, c=ok_c, H_M0='pass' if ok_a and ok_b and ok_c else 'FAIL')
    out['code'] = code_digest()
    return out


TEST = [('layouts/test2_w1set_6to9.json', float('inf')), ('layouts/test2_w2set_9to12.json', 1.)]


def _one(a):
    f, li, r, arm, vid = a
    return mission(f, li, r, arm, vid)


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'calib':
        out = calib();print(json.dumps(out, indent=1));(HERE / 'results/s6_calib.json').write_text(json.dumps(out, indent=1))
    elif cmd == 'one':
        f, li, r, arm = sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
        print(json.dumps(mission(f, li, r, arm, sys.argv[6] if len(sys.argv) > 6 else None)))
    elif cmd == 'dev':                    # engineering smoke on dev worlds (8.86: tuning only here and in E-M0)
        from multiprocessing import Pool
        procs = int(sys.argv[2]) if len(sys.argv) > 2 else 6;ws = [int(x) for x in sys.argv[3].split(',')] if len(sys.argv) > 3 else [0, 1, 2]
        D = [(f.replace('test2_', 'dev_'), r) for f, r in TEST];jobs = [(f, li, r, arm, None) for f, r in D for li in ws for arm in (f'learned_{li % 3}', 'P0')]
        out = HERE / 'diag/s6/dev_smoke.jsonl';print('s6 dev smoke', code_digest(), len(jobs), flush=True)
        with Pool(procs, maxtasksperchild=1) as p, open(out, 'a') as fo:
            for x in p.imap_unordered(_one, jobs):
                fo.write(json.dumps(x) + '\n');fo.flush()
                print(x['sets'], x['li'], x['arm'], 'ok', x['ok'], 't', x['t'], 'delay', x['delay_total'], x['delay'], 'fail', x['fail'], 'wall', x['wall_s'], flush=True)
    elif cmd == 'test':
        from multiprocessing import Pool
        procs = int(sys.argv[2]) if len(sys.argv) > 2 else 4;out = HERE / 'results/s6_missions.json';assert not out.exists(), out
        (HERE / 'video').mkdir(exist_ok=True)
        jobs = [(f, li, r, arm, str(HERE / f'video/s6_{"1set" if "w1set" in f else "2set"}_w{li}_{arm}.mp4'))
                for f, r in TEST for li in (0, 1, 2) for arm in (f'learned_{li % 3}', 'P0')]
        print('s6 code', code_digest(), len(jobs), 'missions', flush=True);R = []
        with Pool(procs, maxtasksperchild=1) as p:
            for x in p.imap_unordered(_one, jobs):
                R.append(x);print(json.dumps(x), flush=True)
        out.write_text(json.dumps(R, indent=1))
