"""Annotated MuJoCo video of a recorded trial, MASCOT or s-bot (11-27, finished 11-29). An offline post-process of a
state log: every frame puts a logged qpos back into the run's own model, with the Fig. 1 light of
research/figures/fig1/stage.py (shadows on). No physics is run. The CPU by default (the script sets MUJOCO_GL=osmesa
and hides the GPU itself); --gl egl renders on the GPU, only while the user has it free.

Inputs (the system is told apart by the files)
  MASCOT  the sim_bridge state log (MASCOT_STATE_LOG=<dir>: <dir>/state_<seed>.json = the world and nq, .f32 = rows
          [t, qpos] at MASCOT_STATE_LOG_HZ, 20) -> the same model (research/fastsim_v2/diag/mj_frame.model). 1, 2 or 3
          sets: robots head chest abdomen, set k > 1 with suffix k (head2, ..., abdomen3).
  s-bot   sbot_mj_state_log/1 (v3/mj/sbot/STATE_LOG.md: <stem>.npz the motion, <stem>.json the MJCF, robots, objects,
          timeline, events and the result row), 1 or 2 sets.

What is drawn
  arena      the whole arena straight from above (--view top; --view tilt: 55 deg). The goal zone (the delivery radius)
             is a light green disk with a green ring. Only the goal is green: robots are painted by set (1 slate, 2
             purple, 3 brown), furniture grey (seats and table tops see-through), and the boxes / objects keep red,
             yellow, blue for tier / class 1, 2, 3 (s-bot's S6 colours are repainted to this rule).
  labels     every box by tier, "Box T1 (short)" 110 mm, "Box T2 (medium)" 215 mm, "Box T3 (long)" 320 mm (s-bot: "Object
             C1 (light)", C2 (medium), C3 (heavy), the robots it needs: R, R-R, R-R-R). A box not yet found by the
             mission is dimmed (MASCOT with mission node logs only). A box aboard a unit is named in that unit's label; a
             delivered one gets a short chip ("T1"); an s-bot object taken by the nest leaves the arena. Obstacles by
             kind (Chair, Table, Bag, Post; s-bot's kinds are read back from its leg and wall geometry, chairs and tables
             also get their outline), the goal ("Goal tower", s-bot "Goal light") with the delivered count, and every
             unit by its modules as docked now: "H-C-A docked", "H-A docked", "C"; sets 2 and 3 are H2 C2 A2 and H3 C3 A3
             (s-bot: robots R1-R3 in set 1, R4-R6 in set 2, e.g. "R1-R2 docked").
             MASCOT docked = the logged geometry: the rear module's origin PITCH behind the front one's, within 12 mm
             along, 5 mm across and 3 deg (docked trains in the 11-22 logs: at most 9 mm, 1 mm, 1.8 deg). It reads docked
             once the modules touch, about 6 s before the DOCK event, and apart once they move, about 5 s before UNDOCK.
             s-bot docked = the logged welds (the physical connection; STATE_LOG.md: up to 20 s before COUPLED, 1.75 s
             before DECOUPLED).
             MASCOT delivered = the trial judge's rule (mascot_mission.judge.Judge) on the logged poses; s-bot = the
             object's timeline state.
  panel      the mission clock (sim time, which the events also use), the playback speed, delivered / found counts, each
             module moving or still now with its totals (still = under 1 cm/s and 0.02 rad/s between log rows, as the
             bridge's record_top counts), each set's composition timeline up to now, and the last events.
             Found: MASCOT = the boxes the mission's inspect / load events named (node logs only); s-bot = the log's
             first 'found' row per object (logs from 11-29 on; 'heard' rows are not used), or for older logs s-bot's
             camera rule replayed on the logged poses (SbotLog._sight). Either is checked against the named count the
             log keeps at each composition decision ("found check"); the panel says which source it is.
  subtitles  the mission's events: MASCOT box found, loaded or refused, unloaded at the goal, split (UNDOCK), dock
             (DOCK), composition decisions (a compose event that wants a change), the learned arm's carry decisions
             (staged_<head>.npz in the trial folder), mission end, and the judge's "All N boxes delivered"; s-bot
             found, grip, grip failed, delivered, split (DECOUPLED), dock (COUPLED), composition decisions (an answer
             that changes it), mission end (all delivered / time limit). Bursts: events within 1.5 s of video share
             the strip (three lines at most, each with its sim time); a group comes on once its last event has
             happened and stays at least 2.5 s of video, so bursts queue (shown late) and nothing is dropped; the
             video holds its last state until the last group has been shown (Video._schedule).

MASCOT event logs (--events, any number; s-bot needs none):
  - a kept trial folder (run the trials with MASCOT_KEEP_TRIALS=1, or only failed trials keep it): its node*.log files
    with "[mission]: {json}" lines (set 2: "[m2.mission]", set 3: "[m3.mission]"), where the mission node logs every
    event;
  - one such log file;
  - a trial result .jsonl (plan_sets / staged_sets): only its docks, compose decisions, unload times and last events
    carry times (no box found times, so nothing is dimmed and Found is not shown).
  A log's set is read from the module names in its DOCK / UNDOCK events. Otherwise it comes from a NAME= prefix
  (head=FILE, head2=FILE), and otherwise from the order of the arguments.

Usage (from the repo root; the mascot conda env; one extra python at a time through the lock of v3/mj/py1.sh):
  bash research/v2_20261123/v3/mj/py1.sh /home/leesg17/miniconda3/envs/mascot/bin/python \
      research/v2_20261123/v3/mj/mj_video.py LOG [--events DIR|FILE ...] [--out OUT.mp4] [--speed 10] [--t0 S] [--t1 S]
      [--view top|tilt] [--lang en|ko] [--png T OUT.png]... [--title TEXT]
  LOG: MASCOT .../state_<seed> (no suffix), s-bot .../<stem> (no suffix); a .json / .f32 / .npz suffix is dropped.
  e.g. runs/mj_eval_2set_1122/state/s2_nominal_split_w0/state_320000 \
         --events runs/tmp/mascot_trials_sq330ato/trial320000_j2m8p1ay --t0 0 --t1 260 --out research/.../out/split_w0.mp4
       research/v2_20261123/v3/mj/sbot/runs/smoke/v2_dev_2set_w0_Gcomp1_rinf_s0 --title 's-bot · learned policy'
  --png T OUT.png renders only the frame at sim time T (repeat it for more frames; no video is written then).
  --selftest checks the chain, composition, naming, obstacle-kind and label-placement logic (no log, no rendering).
Output: 1920 x 1080, 30 fps, H.264 (libx264 crf 18, yuv420p). The arena takes 1360 x 1080 and the panel 560 x 1080.
Default --speed 10: a 2000 s mission is a 200 s (3:20) video."""
import argparse
import bisect
import collections
import functools
import itertools
import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

os.environ['MUJOCO_GL'] = os.environ['PYOPENGL_PLATFORM'] = 'osmesa'   # the CPU by default (~/.bashrc sets egl);
os.environ['CUDA_VISIBLE_DEVICES'] = ''                                 # main() --gl egl switches (mujoco loads later)
sys.dont_write_bytecode = True                      # (imports from folders whose code is hashed by running jobs)
ROOT = Path(__file__).resolve().parents[4]
for _p in ('research/fastsim_v2/diag', 'software/simulation/source', 'software/ros2/src/mascot_mission'):
    sys.path.insert(0, str(ROOT / _p))

W, H, VW, FPS = 1920, 1080, 1360, 30                 # frame, arena viewport width (the panel takes the rest), fps
DOCK_U, DOCK_V, DOCK_DEG = 0.012, 0.005, 3.0         # docked: rear origin PITCH behind the front's, within these
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-{}.ttc'   # Noto Sans CJK KR (face 1): Latin and Hangul
LETTER = {'head': 'H', 'chest': 'C', 'abdomen': 'A'}
GREEN = (26, 140, 51)                               # mascot_sim.PALETTE tower; the goal's colour only
TIER = {1: (204, 20, 20), 2: (242, 204, 20), 3: (20, 64, 204)}   # PALETTE tier1-3 (s-bot: object class 1-3)
SET_RGB = [(46, 52, 64), (84, 56, 120), (112, 72, 36)]          # unit chips per set: slate, purple, brown
SET_PAINT = [(0.30, 0.33, 0.38), (0.40, 0.29, 0.52), (0.50, 0.33, 0.17)]   # the robots' paint, the same per set
COMP_RGB = {'H-C-A': (96, 102, 120), 'H-A + C': (160, 128, 222), 'H + C + A': (226, 138, 48), 'H-C + A': (196, 86, 156),
            'H + C-A': (156, 110, 72), 'R-R-R': (96, 102, 120), 'R-R + R': (160, 128, 222), 'R + R + R': (226, 138, 48)}
FURNITURE = dict(chair=(0.56, 0.54, 0.52), table=(0.62, 0.58, 0.53), bag=(0.48, 0.48, 0.50), post=(0.45, 0.45, 0.47))
VISUAL = ('<visual><global offwidth="{w}" offheight="{h}" fovy="30"/><quality shadowsize="8192" offsamples="8"/>'   # mj_frame's
          '<headlight ambient=".44 .44 .44" diffuse=".26 .26 .26" specular=".05 .05 .05"/></visual>')            # fig1 light
LIGHTS = ('<light directional="true" pos="-2 -3 6" dir=".15 .30 -.94" diffuse=".40 .40 .40" specular=".10 .10 .10" castshadow="true"/>'
          '<light directional="true" pos="3 2 5" dir="-.4 -.3 -.86" diffuse=".12 .12 .13" castshadow="false"/>')

TXT = dict(
    en=dict(box='Box T{k} ({size})', size={1: 'short', 2: 'medium', 3: 'long'}, chip='T{k}', tower='Goal tower',
            tower_n='Goal tower · {n} delivered', docked='{u} docked', carrying=' · carrying {b}',
            obstacle=dict(chair='Chair', table='Table', bag='Bag', post='Post'), clock='Mission clock (sim time)',
            speed='{s:g}x playback', delivered='Delivered {a} / {n}', found='Found {a} / {n}',
            found_src=dict(log='found times: logged', replay='found times: camera replay'),
            modules='Modules', moving='moving', still='still {s:.0f} s', totals='moved {m:.0f} s · still {s:.0f} s',
            timeline='Composition', set='Set {k}', events='Events', none='(no event log)', title='MASCOT · MuJoCo',
            ev_found='{u} found Box T{k} ({size})', ev_load='{u} loaded Box T{k} ({size})',
            ev_refused='{u}: load of Box T{k} refused', ev_unload='{u} unloaded {n} box{es} at the goal',
            ev_unload_any='Unloaded {n} box{es} at the goal', ev_split='Split: {a} | {b}', ev_dock='Docked: {u}',
            ev_decide='Decision: {a} → {b}', ev_decide_set='Set {k} decision: {a} → {b}',
            ev_end='Set {k} mission ended: {why}', ev_end_all='Mission ended: {why}', all_delivered='all delivered',
            ev_grip='{u} gripped {o}', ev_grip_failed='{u}: grip of {o} failed', ev_deliver='{u} delivered {o}',
            ev_found_obj='{u} found {o}', ev_all='All {n} boxes delivered', time_limit='time limit',
            ev_carry='Carry decision: {a}', ev_carry_set='Set {k} carry decision: {a}', carry_on='look on for boxes',
            carry_go='deliver now', by_rule=' (rule: beyond the data range)', world='world {seed} · {n} set{s}',
            ev_trial='Trial ended: {a} / {n} boxes delivered (trial judge)'),
    ko=dict(box='T{k} 상자 ({size})', size={1: '11 cm', 2: '21.5 cm', 3: '32 cm'}, chip='T{k}', tower='목표 타워',
            tower_n='목표 타워 · {n}개 배달', docked='{u} 도킹', carrying=' · {b} 운반 중',
            obstacle=dict(chair='의자', table='테이블', bag='가방', post='기둥'), clock='임무 시간 (sim time)',
            speed='{s:g}배속', delivered='배달 {a} / {n}', found='발견 {a} / {n}',
            found_src=dict(log='발견 시각: 기록', replay='발견 시각: 카메라 재현'),
            modules='모듈', moving='이동 중', still='정지 {s:.0f} s', totals='이동 {m:.0f} s · 정지 {s:.0f} s',
            timeline='구성 (composition)', set='세트 {k}', events='이벤트', none='(이벤트 로그 없음)', title='MASCOT · MuJoCo',
            ev_found='{u}: T{k} 상자 발견', ev_load='{u}: T{k} 상자 적재', ev_refused='{u}: T{k} 상자 적재 거부',
            ev_unload='{u}: 목표에 상자 {n}개 하역', ev_unload_any='목표에 상자 {n}개 하역', ev_split='분리: {a} | {b}',
            ev_dock='도킹: {u}', ev_decide='결정: {a} → {b}', ev_decide_set='세트 {k} 결정: {a} → {b}',
            ev_end='세트 {k} 임무 종료: {why}', ev_end_all='임무 종료: {why}', all_delivered='모두 배달',
            ev_grip='{u}: {o} 잡음', ev_grip_failed='{u}: {o} 잡기 실패', ev_deliver='{u}: {o} 배달',
            ev_found_obj='{u}: {o} 발견', ev_all='상자 {n}개 모두 배달', time_limit='제한 시간',
            ev_carry='운반 결정: {a}', ev_carry_set='세트 {k} 운반 결정: {a}', carry_on='상자 더 찾기',
            carry_go='지금 배달', by_rule=' (규칙: 자료 범위 밖)', world='world {seed} · 세트 {n}개',
            ev_trial='시행 종료: 상자 {n}개 중 {a}개 배달 (시행 판정)'))
TXT_SBOT = dict(                                    # s-bot: what differs from MASCOT
    en=dict(box='Object C{k} ({size})', size={1: 'light', 2: 'medium', 3: 'heavy'}, chip='C{k}', tower='Goal light',
            tower_n='Goal light · {n} delivered', title='s-bot · MuJoCo', all_delivered='all objects delivered'),
    ko=dict(box='C{k} 물체 ({size})', size={1: '가벼움', 2: '중간', 3: '무거움'}, chip='C{k}', tower='목표 (빛)',
            tower_n='목표 (빛) · {n}개 배달', title='s-bot · MuJoCo', all_delivered='물체 모두 배달'))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def base(r):
    return next(b for b in LETTER if r.startswith(b))


def robot_order(r):
    """head < chest < abdomen within a set, set 1 (no suffix) < 2 < 3."""
    s = r[len(base(r)):]
    return int(s or 1), list(LETTER).index(base(r))


def chains(members, pairs):
    """Docked chains front to rear from docked (front, rear) pairs, each member once, in the members' order."""
    nxt = dict(pairs)
    behind = set(nxt.values())
    out = []
    for a in members:
        if a not in behind:
            c = [a]
            while c[-1] in nxt and nxt[c[-1]] not in c:
                c.append(nxt[c[-1]])
            out.append(c)
    return out


def comp_name(chs, name):
    return ' + '.join('-'.join(name[r] for r in c) for c in chs)


def unit_name(letters, suffix):
    """A mission unit ('HA', 'HCA', 'C') -> 'H-A' (set 2: 'H2-A2')."""
    return '-'.join(x + suffix for x in letters)


def sbot_comp(sizes):
    """s-bot unit sizes -> the composition's name, largest first: (1, 2) or '2+1' -> 'R-R + R'."""
    if isinstance(sizes, str):
        sizes = [int(x) for x in sizes.split('+')]
    return ' + '.join('-'.join('R' * n) for n in sorted(sizes, reverse=True))


def sbot_obstacles(walls, legs):
    """s-bot's obstacles by kind, read back from what the log keeps (fastsim_v2 layouts <- mascot_mission.sim2d.World2D):
    four legs on a rectangle are a chair (half diagonal under 0.4 m, legs at the 40 cm seat's corners) or a table, a
    single leg is a post; an outline (one tag) of 4 wall segments is a bag, more (four square legs) a table."""
    out, used = [], set()
    for i, (x, y, r) in enumerate(legs):
        if i in used:
            continue
        near = sorted((j for j in range(len(legs)) if j != i and j not in used and abs(legs[j][2] - r) < 1e-4),
                      key=lambda j: math.dist(legs[i][:2], legs[j][:2]))[:6]
        for g in itertools.combinations(near, 3):
            P = np.array([legs[j][:2] for j in (i, *g)])
            c = P.mean(0)
            d = np.hypot(*(P - c).T)
            if d.max() - d.min() < 0.01 and d.max() < 1.0:
                used |= {i, *g}
                out.append(dict(kind='chair' if d.max() < 0.4 else 'table', x=float(c[0]), y=float(c[1]), z=0.7,
                                outline=P[np.argsort(np.arctan2(*(P - c).T[::-1]))].tolist()))
                break
        else:
            out.append(dict(kind='post', x=x, y=y, z=0.7))
    segs = collections.defaultdict(list)
    for x1, y1, x2, y2, tag in walls:
        if tag != 'wall':
            segs[tag].append((x1, y1, x2, y2))
    for tag, s in segs.items():
        P = np.array(s).reshape(-1, 2)
        out.append(dict(kind='bag' if len(s) <= 4 else 'table', x=float(P[:, 0].mean()), y=float(P[:, 1].mean()), z=0.3))
    return out


def crosses(p, q, S):
    """Does the segment p-q cross any of the segments S (n, 4: x1, y1, x2, y2)?"""
    d, a, e = np.subtract(q, p), S[:, :2] - p, S[:, 2:] - S[:, :2]
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    den = np.where(den == 0, np.nan, den)            # (parallel: no crossing)
    u, v = (a[:, 0] * e[:, 1] - a[:, 1] * e[:, 0]) / den, (a[:, 0] * d[1] - a[:, 1] * d[0]) / den
    return bool(np.any((u >= 0) & (u <= 1) & (v >= 0) & (v <= 1)))


# ---------------------------------------------------------------------------------------------------------- the logs
class Base:
    """What a frame needs from a state log, either system: t (N,), q (N, nq), w (arena, tower, boxes' tiers, obstacles),
    radius, sets (robot names per set), name, set_of, pose (N, 3: x, y, heading), comp (per set, per row), boxes,
    bq (N, nb, 7), delivered (N, nb), found_t, subs [(t, set, text)], and the motion totals (_motion)."""
    ring_r, has_found, has_events, found_src = 0.11, False, False, None

    def index(self, t):
        return int(np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1))

    def found_n(self, t):
        return int((self.found_t <= t).sum()) if self.has_found else None

    def _motion(self):
        dt = np.diff(self.t, prepend=self.t[0])
        self.still_tot, self.move_tot, self.still_since, self.still = {}, {}, {}, {}
        for r in self.robots:
            p = self.pose[r]
            ds = np.hypot(np.diff(p[:, 0], prepend=p[0, 0]), np.diff(p[:, 1], prepend=p[0, 1]))
            st = (ds < 0.01 * dt) & (abs(wrap(np.diff(p[:, 2], prepend=p[0, 2]))) < 0.02 * dt) & (dt > 0)
            self.still[r] = st
            self.still_tot[r], self.move_tot[r] = np.cumsum(dt * st), np.cumsum(dt * ~st)
            self.still_since[r] = self.t - np.maximum.accumulate(np.where(st, self.t[0], self.t))


class Log(Base):
    """A MASCOT state log and everything a frame needs from it, computed once for all rows."""

    def __init__(self, h, rows, m, events=(), lang='en'):
        import mujoco
        import mascot_sim as S
        from mascot_mission.judge import Judge
        assert m.nq == h['nq'], f"the model has {m.nq} positions, the log {h['nq']}: not the world it was recorded in"
        self.h, self.w, self.tx = h, h['world'], TXT[lang]
        self.t, self.q = rows[:, 0].astype(np.float64), rows[:, 1:]
        w, N = self.w, len(rows)
        adr = {m.body(m.jnt_bodyid[j]).name: int(m.jnt_qposadr[j]) for j in range(m.njnt)
               if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE}
        self.robots = sorted(w.get('robots') or {}, key=robot_order)
        sfx = sorted({r[len(base(r)):] for r in self.robots}, key=lambda s: (len(s), s))
        self.sets = [[r for r in self.robots if r[len(base(r)):] == s] for s in sfx]
        self.suffix = {r: (r[len(base(r)):] if len(self.sets) > 1 else '') for r in self.robots}
        self.name = {r: LETTER[base(r)] + self.suffix[r] for r in self.robots}
        self.set_of = {r: k for k, mem in enumerate(self.sets) for r in mem}
        self.org, self.pose = {}, {}                 # module origin (N, 2) and yaw; base_link (N, 3): x, y, heading
        for r in self.robots:
            a = rows[:, 1 + adr[r.upper()]:8 + adr[r.upper()]].astype(np.float64)
            qw, qx, qy, qz = a[:, 3], a[:, 4], a[:, 5], a[:, 6]
            yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            self.org[r] = (a[:, :2], yaw)
            b = a[:, :2] + S.AXLE_X * np.stack([np.cos(yaw), np.sin(yaw)], 1)
            self.pose[r] = np.column_stack([b, wrap(yaw + np.pi)])     # the module frame faces -x
        self.docked = {}
        for mem in self.sets:
            for a in mem:
                for b in mem:
                    if a != b:
                        (pa, ya), (pb, yb) = self.org[a], self.org[b]
                        d = pb - pa
                        u, v = np.cos(ya) * d[:, 0] + np.sin(ya) * d[:, 1], -np.sin(ya) * d[:, 0] + np.cos(ya) * d[:, 1]
                        self.docked[a, b] = ((abs(u - S.PITCH) < DOCK_U) & (abs(v) < DOCK_V)
                                             & (abs(wrap(yb - ya)) < math.radians(DOCK_DEG)))
        self.comp = []                               # per set: the composition name at each row
        for mem in self.sets:
            keys = np.stack([self.docked[a, b] for a in mem for b in mem if a != b], 1)
            pairs = [(a, b) for a in mem for b in mem if a != b]
            cache = {}
            name0 = {r: LETTER[base(r)] for r in mem}
            self.comp.append([cache.setdefault(k.tobytes(), comp_name(chains(mem, [p for p, on in zip(pairs, k) if on]), name0))
                              for k in keys])
        self._motion()
        self.boxes = w.get('boxes', [])
        nb = len(self.boxes)
        self.bq = np.stack([rows[:, 1 + adr[f'box{i}']:8 + adr[f'box{i}']] for i in range(nb)], 1) if nb else np.zeros((N, 0, 7))
        T = w.get('tower')
        self.radius = w.get('delivery_radius', 0.5)
        self.delivered = np.zeros((N, nb), bool)
        if T:                                        # the trial judge, row by row (its dwell: 3 s still)
            j = Judge((T['x'], T['y']), nb, radius=self.radius)
            for i in range(N):
                j.update(self.t[i], {b: (float(self.bq[i, b, 0]), float(self.bq[i, b, 1])) for b in range(nb)},
                         {r: tuple(self.pose[r][i]) for r in self.robots})
                self.delivered[i] = [j.delivered.get(b, False) for b in range(nb)]
        self.found_t = np.full(nb, np.inf)
        self.subs, self.match = [], []               # (t, set, text); (box, distance) of each found event matched
        if events:
            self._events(events)
        done = np.flatnonzero(self.delivered.all(1)) if nb else []
        if len(done):                                # the judge's success, with or without event logs
            self.subs.append((float(self.t[done[0]]), 0, self.tx['ev_all'].format(n=nb)))
        self.subs.sort(key=lambda s: s[0])
        self.has_events = bool(self.subs)

    def chains_at(self, i, k):
        mem = self.sets[k]
        return chains(mem, [(a, b) for a in mem for b in mem if a != b and self.docked[a, b][i]])

    def aboard(self, i, b):
        from mascot_mission.judge import aboard
        p = self.bq[i, b, :2]
        return next((r for r in self.robots if aboard(p, self.pose[r][i])), None)

    def paint(self, m):
        """Robots by set, gates light grey, hooks grey (they were green), furniture grey, seats and table tops see-through."""
        roots = {r.upper(): self.set_of[r] for r in self.robots}
        for g in range(m.ngeom):
            root = m.body(m.body_rootid[m.geom_bodyid[g]]).name
            name = m.geom(g).name or ''
            c = m.geom_rgba[g][:3]
            if root in roots and m.geom_group[g] == 1:
                if np.allclose(c, (0.62, 0.70, 0.78), atol=0.01):
                    m.geom_rgba[g][:3] = SET_PAINT[roots[root]]
                elif np.allclose(c, (0.85, 0.55, 0.20), atol=0.01):
                    m.geom_rgba[g][:3] = (0.70, 0.71, 0.74)
                elif c[1] > c[0] + 0.1 and c[1] > c[2] + 0.1:
                    m.geom_rgba[g][:3] = (0.55, 0.55, 0.58)
            elif name.startswith('obs'):
                i = int(name[3:].split('_')[0])
                kind = self.w['obstacles'][i]['kind']
                m.geom_rgba[g] = (*FURNITURE.get(kind, (0.5, 0.5, 0.5)), 0.3 if name.endswith(('_seat', '_top')) else 1.0)
        m.geom_rgba[m.geom('floor').id] = (0.86, 0.86, 0.86, 1)

    # ------------------------------------------------------------------------------------------------- events
    def _events(self, paths):
        files, staged = [], []
        for a in paths:
            tag, path = (a.split('=', 1) if '=' in a and not Path(a).exists() else (None, a))
            P = Path(path)
            if P.is_dir():
                files += [(tag, f) for f in sorted(P.glob('node*.log')) if 'mission]: {' in f.read_text(errors='ignore')]
                staged += sorted(P.glob('staged_*.npz'))   # the learned arm's decisions (bridge_v2.Staged.save)
            else:
                files.append((tag, P))
        per_set = {}
        for n, (tag, f) in enumerate(files):
            groups = {None: []}
            for line in f.read_text(errors='ignore').splitlines():
                i = line.find('{')
                if i < 0:
                    continue
                try:
                    e = json.loads(line[i:])
                except ValueError:
                    continue
                if isinstance(e, dict) and 'docks' in e and 'compose' in e:      # a trial result: per head
                    for hd in e['docks']:
                        seen, evs = set(), []
                        for x in e['docks'][hd] + [dict(c, what='compose') for c in e['compose'][hd]] + e.get('last', {}).get(hd, []):
                            key = json.dumps(x, sort_keys=True)
                            if key not in seen and 't' in x:
                                seen.add(key)
                                evs.append(x)
                        groups[hd] = evs
                    told = [x['t'] for evs in groups.values() for x in evs if x.get('what') == 'unload']
                    for tu, nu in collections.Counter(e.get('unloads', [])).items():   # times only: no unit
                        if all(abs(tu - x) > 10.0 for x in told):         # (the list's time is up to ~4 s before the event's)
                            groups[None].append(dict(t=tu, what='unload', code='OK', boxes=[None] * nu))
                    for hd, why in (e.get('end') or {}).items():                    # reasons only: at the log's end
                        if why and not any(x.get('what') == 'end' for x in groups.get(hd, [])):
                            groups.setdefault(hd, []).append(dict(t=float(self.t[-1]), what='end', why=why))
                elif isinstance(e, dict) and 't' in e and 'what' in e:
                    groups[None].append(e)
                    self.has_found, self.found_src = True, 'log'   # the full event stream: inspect / load name boxes
            for hd, evs in groups.items():
                if not evs:
                    continue
                names = {r for e in evs if e['what'] in ('DOCK', 'UNDOCK', 'DOCKING') for r in e['lead'] + e['fol']}
                head = hd or tag or next((m[0] for m in self.sets if names & set(m)), None)
                k = next((s for s, m in enumerate(self.sets) if head in m), None)
                if k is None:
                    k = n if n < len(self.sets) else 0
                per_set.setdefault(k, []).extend(evs)
        self.has_events = bool(per_set)
        tx = self.tx
        for k, evs in per_set.items():
            suf = self.suffix[self.sets[k][0]]
            x0, y0, h0 = self.pose[self.sets[k][0]][0]    # the set's map: its HEAD where it starts (trials.team)
            to_world = lambda p: (x0 + math.cos(h0) * p[0] - math.sin(h0) * p[1], y0 + math.sin(h0) * p[0] + math.cos(h0) * p[1])
            told = set()
            for e in sorted(evs, key=lambda e: e['t']):
                t, what, u = e['t'], e['what'], unit_name(e.get('unit', ''), suf)
                kt = e.get('tier')
                size = tx['size'].get(kt, '')
                if what in ('inspect', 'load') and e.get('xy') and kt in (1, 2, 3) and (what == 'load' or e.get('kind') == 'box'):
                    self._found(t, to_world(e['xy']), kt)
                txt = None
                if what == 'inspect' and e.get('kind') == 'box' and e.get('ok') and (k, e.get('obj')) not in told:
                    told.add((k, e.get('obj')))
                    txt = tx['ev_found'].format(u=u, k=kt, size=size)
                elif what == 'load':
                    txt = tx['ev_load' if e.get('code') == 'OK' else 'ev_refused'].format(u=u, k=kt, size=size)
                elif what == 'unload' and e.get('code') == 'OK':
                    n = len(e.get('boxes') or [])
                    txt = tx['ev_unload' if u else 'ev_unload_any'].format(u=u, n=n, es='es' if n != 1 else '')
                elif what == 'UNDOCK' and e.get('code') == 'OK':
                    txt = tx['ev_split'].format(a='-'.join(self.name[r] for r in e['lead']), b='-'.join(self.name[r] for r in e['fol']))
                elif what == 'DOCK' and e.get('code') == 'OK':
                    txt = tx['ev_dock'].format(u='-'.join(self.name[r] for r in e['lead'] + e['fol']))
                elif what == 'compose' and e.get('want') and e.get('want') != e.get('now'):
                    f = lambda c: ' + '.join(unit_name(p, suf) for p in c.split('+'))
                    txt = tx['ev_decide'].format(a=f(e['now']), b=f(e['want']))
                elif what == 'end':
                    why = str(e.get('why', ''))
                    txt = tx['ev_end'].format(k=k + 1, why=why if len(why) < 40 else why[:38] + '…')
                if txt:
                    self.subs.append((t, k, txt))
        first = {k: min(e['t'] for e in evs if e['what'] == 'compose') for k, evs in per_set.items()
                 if any(e['what'] == 'compose' for e in evs)}      # the staged mirror's t = 0: the set's first decision
        for f in staged:
            k = self.set_of.get(f.stem[len('staged_'):])
            if k is None:
                continue
            for x in json.loads(str(np.load(f, allow_pickle=False)['meta']))['decisions']:
                c = x.get('carry')                   # v3 D1, asked of the learned head (j = 1); go = look on
                if x['kind'] == 'alloc' and c and x.get('j'):
                    a = tx['carry_on' if c['go'] else 'carry_go'] + (tx['by_rule'] if c.get('beyond') else '')
                    self.subs.append((first.get(k, 0.0) + x['t'], k,
                                      tx['ev_carry_set' if len(self.sets) > 1 else 'ev_carry'].format(k=k + 1, a=a)))

    def _found(self, t, xy, tier):
        """A box the mission named (its map position, now in the world) -> the nearest world box of that tier."""
        i0 = self.index(t)
        c = [(math.dist(xy, self.bq[i0, b, :2]), b) for b in range(len(self.boxes)) if self.boxes[b]['tier'] == tier]
        if c and min(c)[0] < 0.4:
            d, b = min(c)
            self.found_t[b] = min(self.found_t[b], t)
            self.match.append((b, d))


class SbotLog(Base):
    """An s-bot state log (sbot_mj_state_log/1) in Log's terms. Robots are named R1.. over all sets (they are
    identical; set 2 is R4-R6), chains come from the timeline's welds (physical), carried objects from its holders."""
    ring_r = 0.13                                    # (objects are 0.20 m across)
    SIGHT_TOL = 0.015      # m added to the class ranges (_sight): the sim looks from its own unit position, at times
    #                        ~1.5 cm off the logged pose. Six v3 smoke logs (193 decisions): 0 -> 15 named counts late
    #                        (up to 498 s), 0.015 -> all equal, 0.0175 -> 5 early (up to 76 s). "found check" re-tests it.

    def __init__(self, stem, lang='en'):
        h = json.loads(Path(f'{stem}.json').read_text())
        assert h.get('format') == 'sbot_mj_state_log/1', f'{stem}.json: not an s-bot state log'
        z = np.load(f'{stem}.npz')
        self.h, self.t, self.q = h, np.round(z['t'].astype(np.float64), 6), z['qpos']   # (physics time: 1699.9999...)
        assert self.q.shape[1] == h['nq']
        self.tx = {**TXT[lang], **TXT_SBOT[lang]}
        g = h['goal']
        self.radius = g.get('delivery_radius') or 0.5
        self.w = dict(seed=h.get('layout_seed', '?'), arena=dict(size=h['arena']), tower=dict(x=g['xy'][0], y=g['xy'][1]),
                      boxes=[dict(tier=o['cls']) for o in h['objects']], obstacles=sbot_obstacles(h['walls'], h['legs']))
        R = sorted(h['robots'], key=lambda r: r['k'])
        self.robots = [r['name'] for r in R]
        self.sets = [[r['name'] for r in R if r['set'] == s] for s in sorted({r['set'] for r in R})]
        self.set_of = {r: k for k, mem in enumerate(self.sets) for r in mem}
        self.name = {r['name']: f'R{n + 1}' for n, r in enumerate(R)}
        by_k = {r['k']: r['name'] for r in R}
        self.pose = {r['name']: np.column_stack([r['xy0'][0] + self.q[:, r['qadr']], r['xy0'][1] + self.q[:, r['qadr'] + 1],
                                                 self.q[:, r['qadr'] + 2]]).astype(np.float64) for r in R}
        self.boxes = self.w['boxes']
        self.bq = np.stack([self.q[:, o['qadr']:o['qadr'] + 7] for o in h['objects']], 1)
        tl = h['timeline']
        self.tl, self.tl_t = tl, [e['t'] for e in tl]
        ent = np.clip(np.searchsorted(self.tl_t, self.t, 'right') - 1, 0, len(tl) - 1)   # each row's timeline entry
        self._ch, comp, dlv, hold = [], [], [], []
        for e in tl:
            parent = {r: r for r in self.robots}

            def root(a):
                while parent[a] != a:
                    a = parent[a]
                return a
            for kind, a, b in e['welds']:
                if kind == 'r':
                    parent[root(by_k[a])] = root(by_k[b])
            pos = {m: (n, j) for n, u in enumerate(e['units']) for j, m in enumerate(u['members'])}   # front first
            grp = collections.defaultdict(list)
            for r in self.robots:
                grp[root(r)].append(r)
            per = [[] for _ in self.sets]
            for c in sorted(grp.values(), key=lambda c: min(R[self.robots.index(r)]['k'] for r in c)):
                per[self.set_of[c[0]]].append(sorted(c, key=lambda r: pos.get(r, (99, self.robots.index(r)))))
            self._ch.append(per)
            comp.append([sbot_comp([len(c) for c in p]) for p in per])
            dlv.append([s == 'delivered' for s, _ in e['objects']])
            hold.append([hd if s == 'aboard' else None for s, hd in e['objects']])
        self.ent = ent
        self.comp = [[comp[n][k] for n in ent] for k in range(len(self.sets))]
        self.delivered = np.array(dlv, bool)[ent]
        self._hold = hold
        self._motion()
        if self._found_rows():
            self.found_src = 'log'
        else:                                        # (logs before 11-29: no 'found' rows)
            self._sight()
            self.found_src = 'replay'
        self.has_found = True
        self.check = [(d[0], d[5][0], int((self.found_t <= d[0]).sum())) for d in self.h['row'].get('decisions') or [] if d[5]]
        self._subs()

    def _found_rows(self):
        """The log's own 'found' rows (STATE_LOG.md, logs from 11-29 on: [t, uid, 'found', object id or 'goal'], a
        unit's camera naming it first in that unit's knowledge): the first row of an object is when the team found it,
        by that unit (its members at t). 'heard' rows (learned by contact) only spread what is known: not used.
        False for an older log without such rows."""
        rows = sorted((e for e in self.h['events'] if e[2] == 'found'), key=lambda e: e[0])
        if not rows:
            return False
        self.found_t, self.found_by, self.goal_found = np.full(len(self.boxes), np.inf), {}, None
        for t, uid, _, o in rows:
            e = self.tl[max(bisect.bisect_right(self.tl_t, t) - 1, 0)]
            mem = next((u['members'] for u in e['units'] if u['uid'] == uid), [uid])
            if o == 'goal':
                self.goal_found = self.goal_found or (t, mem)
            elif t < self.found_t[o]:
                self.found_t[o], self.found_by[o] = t, mem
        return True

    def _sight(self):
        """When each object was first named, and by which unit (the log keeps no such time): s-bot's camera
        (sbot_env._sees) from each unit's position (its front robot) at every mission second, within the object's class
        range (research/sbot_v2/systems/sbot.json) and in line of sight past the obstacle walls (always within 0.15 m).
        An object targeted, aboard or delivered before that counts as named then. self.check: (t, the named count the
        log keeps at each composition decision, this count at t)."""
        rng = json.loads((ROOT / 'research/sbot_v2/systems/sbot.json').read_text())['sensing']['class_range_m']
        seg = np.array([w[:4] for w in self.h['walls'] if w[4] != 'wall'], float).reshape(-1, 4)
        nb = len(self.boxes)
        R = [rng[str(b['tier'])] for b in self.boxes]
        self.found_t, self.found_by = np.full(nb, np.inf), {}
        for i in np.unique(np.searchsorted(self.t, np.arange(0.0, self.t[-1] + 1.0))):
            if i >= len(self.t):
                break
            e = self.tl[self.ent[i]]
            left = [b for b in range(nb) if self.found_t[b] == np.inf and e['objects'][b][0] == 'floor']
            for u in e['units']:
                p = self.pose[u['members'][0]][i, :2]
                for b in left:
                    q = self.bq[i, b, :2]
                    d = math.dist(p, q)
                    if self.found_t[b] == np.inf and d <= R[b] + self.SIGHT_TOL and (d <= 0.15 or not crosses(p, q, seg)):
                        self.found_t[b], self.found_by[b] = self.t[i], u['members']
        for e in self.tl:
            for b in [u['obj'] for u in e['units'] if u.get('obj') is not None] + [b for b, (s, _) in enumerate(e['objects']) if s != 'floor']:
                if e['t'] < self.found_t[b]:
                    self.found_t[b] = e['t']
                    self.found_by.pop(b, None)

    def chains_at(self, i, k):
        return self._ch[self.ent[i]][k]

    def aboard(self, i, b):
        return self._hold[self.ent[i]][b]

    def model(self):
        """The run's MJCF with the Fig. 1 light, sized for the viewport, in the v3 colours (only the goal green)."""
        import mujoco
        x, n = re.subn(r'<visual>.*?</visual>', VISUAL.format(w=VW, h=H), self.h['mjcf'], count=1, flags=re.S)
        assert n == 1 and '<worldbody>' in x, 'the s-bot MJCF changed: its <visual> or <worldbody> is written differently now'
        m = mujoco.MjModel.from_xml_string(x.replace('<worldbody>', '<worldbody>' + LIGHTS, 1))
        return m, mujoco.MjData(m)

    def paint(self, m):
        """S6 colours -> v3: robot bodies and turret caps by set; objects red / yellow / blue by class; the goal green;
        furniture legs grey; the floor as MASCOT's."""
        import mujoco
        cyl = mujoco.mjtGeom.mjGEOM_CYLINDER
        gx, gy = self.w['tower']['x'], self.w['tower']['y']
        sets = {f"r{r['k']}": self.set_of[r['name']] for r in self.h['robots']}
        cls = {f"o{o['id']}": o['cls'] for o in self.h['objects']}
        painted = collections.Counter()
        for g in range(m.ngeom):
            body, root = m.body(m.geom_bodyid[g]).name, m.body(m.body_rootid[m.geom_bodyid[g]]).name
            size, typ = m.geom_size[g], m.geom_type[g]
            if root in sets and typ == cyl and (body == root and abs(size[0] - 0.058) < 1e-3 or abs(size[0] - 0.035) < 1e-3):
                m.geom_rgba[g][:3] = SET_PAINT[sets[root]]          # body and turret cap
                painted['robot'] += 1
            elif root in cls:
                m.geom_rgba[g][:3] = np.array(TIER[cls[root]]) / 255
                painted['object'] += 1
            elif root == 'world' and typ == cyl and math.dist(m.geom_pos[g][:2], (gx, gy)) < 1e-3:
                m.geom_rgba[g][:3] = np.array(GREEN) / 255
                painted['goal'] += 1
            elif root == 'world' and typ == cyl:
                m.geom_rgba[g][:3] = FURNITURE['chair']
        m.geom_rgba[m.geom('floor').id] = (0.86, 0.86, 0.86, 1)
        assert painted['goal'] == 1 and painted['robot'] == 2 * len(sets) and painted['object'] == len(cls), painted

    def _subs(self):
        tx, tl, nm = self.tx, self.tl, lambda mem: '-'.join(self.name[r] for r in mem)
        unit = lambda e, uid: next((u for u in e['units'] if u['uid'] == uid), None)
        obj = lambda b: tx['box'].format(k=self.boxes[b]['tier'], size=tx['size'][self.boxes[b]['tier']])
        out = [(float(self.found_t[b]), self.set_of[mem[0]], tx['ev_found_obj'].format(u=nm(mem), o=obj(b)))
               for b, mem in self.found_by.items()]
        if getattr(self, 'goal_found', None):
            t, mem = self.goal_found
            out.append((float(t), self.set_of[mem[0]], tx['ev_found_obj'].format(u=nm(mem), o=tx['tower'])))
        for t, uid, what, arg in self.h['events']:
            k = self.set_of.get(uid, 0)
            before = unit(tl[max(bisect.bisect_left(self.tl_t, t) - 1, 0)], uid)            # the last entry before t
            after = unit(tl[min(bisect.bisect_left(self.tl_t, t), len(tl) - 1)], uid)      # the first at or after t
            txt = None
            if what == 'COUPLED' and after:
                txt = tx['ev_dock'].format(u=nm(after['members']))
            elif what == 'DECOUPLED' and before:
                n = len(arg[0])
                txt = tx['ev_split'].format(a=nm(before['members'][:n]), b=nm(before['members'][n:]))
            elif what == 'ACQUIRE' and before and before.get('obj') is not None and arg in ('OK', 'ACQUIRE_FAILED'):
                txt = tx['ev_grip' if arg == 'OK' else 'ev_grip_failed'].format(u=nm(before['members']), o=obj(before['obj']))
            elif what == 'DELIVER' and arg == 'OK' and before and before['cargo']:
                txt = tx['ev_deliver'].format(u=nm(before['members']), o=obj(before['cargo'][0]))
            if txt:
                out.append((t, k, txt))
        for d in self.h['row'].get('decisions') or []:
            t, uid, now, ans = d[0], d[1], d[2], d[4]
            if ans != now:
                k = self.set_of.get(uid, 0)
                f = tx['ev_decide_set' if len(self.sets) > 1 else 'ev_decide']
                out.append((t, k, f.format(k=k + 1, a=sbot_comp(now), b=sbot_comp(ans))))
        row = self.h['row']
        why = tx['all_delivered'] if row.get('ok') else tx['time_limit'] if row.get('why') == 'horizon' else str(row.get('why') or '')
        end = (float(row.get('end') or self.t[-1]), 0, tx['ev_end_all'].format(why=why if len(why) < 40 else why[:38] + '…'))
        self.subs = sorted(set(out + [end]), key=lambda s: (s[0], s == end, s[1], s[2]))     # (the end last in its second)
        self.has_events = True


# ------------------------------------------------------------------------------------------------- the camera
def project(P, cam, w, h, fovy):
    """World points (n, 3) -> pixels (n, 2) of a MuJoCo free camera (research/figures/fig1/stage.project)."""
    az, el = math.radians(cam[4]), math.radians(cam[5])
    f = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam[:3]) - cam[3] * f
    right = np.cross(f, (0, 0, 1))
    right /= np.linalg.norm(right)
    up = np.cross(right, f)
    k = (h / 2) / math.tan(math.radians(fovy) / 2)
    v = np.atleast_2d(np.asarray(P, float)) - pos
    zc = v @ f
    return np.stack([w / 2 + (v @ right) / zc * k, h / 2 - (v @ up) / zc * k], 1)


STRIP = 120                                         # the subtitle strip under the arena (px): three lines


def fit_camera(world, view, fovy, box=(40, 14, VW - 40, H - STRIP - 10)):
    """(lookat x, y, z, distance, azimuth, elevation): the whole arena, walls included, as large as fits in box and
    centred in it; top = straight down (x right, y up), tilt = 55 deg down from the -y side."""
    sx, sy = world.get('arena', {}).get('size', (6.0, 6.0))
    corners = np.array([(x * (sx / 2 + 0.04), y * (sy / 2 + 0.04), z) for x in (-1, 1) for y in (-1, 1) for z in (0.0, 0.3)])
    cam = [0.0, 0.0, 0.0, 20.0, 90.0, -89.9 if view == 'top' else -55.0]
    for _ in range(4):                               # the distance that fits, then centre the picture; four times over
        lo, hi = 1.0, 80.0
        for _ in range(40):
            cam[3] = (lo + hi) / 2
            p = project(corners, cam, VW, H, fovy)
            ok = p[:, 0].min() >= box[0] and p[:, 0].max() <= box[2] and p[:, 1].min() >= box[1] and p[:, 1].max() <= box[3]
            lo, hi = (lo, cam[3]) if ok else (cam[3], hi)
        cam[3] = hi
        p = project(corners, cam, VW, H, fovy)
        cy = (p[:, 1].min() + p[:, 1].max()) / 2 - (box[1] + box[3]) / 2   # px too low: move the look-at point back
        q = project(np.array([[cam[0], cam[1], 0.0], [cam[0], cam[1] + 1.0, 0.0]]), cam, VW, H, fovy)
        cam[1] -= cy / (q[0, 1] - q[1, 1])
    return tuple(cam)


# -------------------------------------------------------------------------------------------------- labels
CANDS = [(dx, dy, g) for g in (0, 1, 2) for dx, dy in ((1, 0), (-1, 0), (0, -1), (0, 1), (1, -1), (-1, -1), (1, 1), (-1, 1))]
GAPS = (8, 46, 92)


def _rect(ax, ay, r, w, h, c):
    dx, dy, g = CANDS[c]
    d = r + GAPS[g]
    if dx and dy:
        d *= 0.72
    x = ax + d * dx if dx > 0 else ax - d - w if dx < 0 else ax - w / 2
    y = ay + d * dy if dy > 0 else ay - d - h if dy < 0 else ay - h / 2
    return (x, y, x + w, y + h)


def _overlap(a, b):
    return max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))


def place(items, prev, box=(0, 0, VW, H - STRIP)):
    """Greedy label placement, most important first: each label takes the first of 24 spots around its anchor (8
    directions x 3 distances) that covers no placed label and no marked object and stays in the viewport, keeping last
    frame's spot while that one is still free (no jumping). A droppable label that finds no free spot is left out.
    items: dicts with key, at (x, y), r (object radius, px), size (w, h), prio, drop. Returns {key: (rect, cand)}."""
    marks = [(it['at'][0] - it['r'], it['at'][1] - it['r'], it['at'][0] + it['r'], it['at'][1] + it['r']) for it in items]
    done, out = [], {}
    for it in sorted(items, key=lambda it: it['prio']):
        ax, ay = it['at']
        w, h = it['size']
        best = None
        order = ([prev[it['key']]] if it['key'] in prev else []) + list(range(len(CANDS)))
        for c in order:
            rc = _rect(ax, ay, it['r'], w, h, c)
            out_of = w * h - _overlap(rc, box)
            cost = 3 * sum(_overlap(rc, q) for q in done) + sum(_overlap(rc, q) for q in marks) + 10 * out_of
            if best is None or cost < best[0]:
                best = (cost, rc, c)
            if cost == 0:
                break
        if best[0] > 0 and it.get('drop'):
            continue
        done.append(best[1])
        out[it['key']] = (best[1], best[2])
    return out


@functools.lru_cache(None)
def font(px, bold=False):
    from PIL import ImageFont
    return ImageFont.truetype(FONT.format('Bold' if bold else 'Regular'), px, index=1)


# ------------------------------------------------------------------------------------------------- the video
class Video:
    def __init__(self, log, m, d, view='top', speed=10.0, title=''):
        import mujoco
        self.log, self.m, self.d, self.view, self.speed, self.tx = log, m, d, view, speed, log.tx
        self.title = title or log.tx['title']
        w = log.w
        sx, sy = w.get('arena', {}).get('size', (6.0, 6.0))
        m.vis.quality.shadowsize, m.vis.quality.offsamples = 8192, 8      # (mj_frame: 16384 = 1 GB of GPU memory)
        m.vis.map.shadowclip = 0.75 * max(sx, sy) / m.stat.extent          # directional shadows over the whole arena
        log.paint(m)
        self.fovy = float(m.vis.global_.fovy)
        self.cam = fit_camera(w, view, self.fovy)
        self.mjcam = mujoco.MjvCamera()
        self.mjcam.lookat[:] = self.cam[:3]
        self.mjcam.distance, self.mjcam.azimuth, self.mjcam.elevation = self.cam[3:]
        self.r = mujoco.Renderer(m, H, VW)
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = (1, 1, 1, 0, 0, 0)          # visuals and decorations, no collision hulls
        self.prev = {}
        self.outside = None
        if view == 'top':                            # outside the walls' outer top edge: white, as the sky
            from PIL import Image, ImageDraw
            a, b = sx / 2 + 0.04, sy / 2 + 0.04
            self.outside = Image.new('L', (VW, H), 255)
            ImageDraw.Draw(self.outside).polygon([tuple(p) for p in self.px([[-a, -b, 0.3], [a, -b, 0.3], [a, b, 0.3], [-a, b, 0.3]])], fill=0)
        self.groups = self._schedule()
        self.on = [g[0] for g in self.groups]
        self.timeline = [self._timeline(k) for k in range(len(log.sets))]
        self.first = [{} for _ in log.comp]          # each set's compositions: the row each is first seen
        for f, comp in zip(self.first, log.comp):
            for idx, c in enumerate(comp):
                f.setdefault(c, idx)

    def px(self, P):
        return project(P, self.cam, VW, H, self.fovy)

    def scale(self, x, y, z=0.0):
        """Pixels per metre on the floor at (x, y)."""
        p = self.px([[x, y, z], [x + 0.5, y, z]])
        return 2 * float(np.hypot(*(p[1] - p[0])))

    def inside(self, x, y):
        sx, sy = self.log.w.get('arena', {}).get('size', (6.0, 6.0))
        return abs(x) <= sx / 2 and abs(y) <= sy / 2

    # --------------------------------------------------------------------------------------------- one frame
    def frame(self, tv):
        """The frame at sim time tv (past the log's end: its last state, while queued subtitles finish)."""
        import mujoco
        from PIL import Image, ImageDraw
        log, m, d = self.log, self.m, self.d
        i = log.index(tv)
        t = float(log.t[i])
        d.qpos[:] = log.q[i]
        mujoco.mj_forward(m, d)
        self.r.update_scene(d, self.mjcam, self.opt)
        T = log.w.get('tower')
        if T:                                        # the goal zone: the delivery radius on the floor, light green
            scn = self.r.scene
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([log.radius, 0.001, 0.0]),
                                np.array([T['x'], T['y'], 0.0016]), np.eye(3).ravel(), np.array([0.10, 0.55, 0.20, 0.16], np.float32))
            scn.ngeom += 1
        img = Image.fromarray(self.r.render()).convert('RGBA')
        if self.outside is not None:                 # (the goal zone stops at the walls)
            img.paste((255, 255, 255, 255), mask=self.outside)
        ov = Image.new('RGBA', img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        if T:
            a = np.linspace(0, 2 * math.pi, 361)
            x, y = T['x'] + log.radius * np.cos(a), T['y'] + log.radius * np.sin(a)
            P, ins = self.px(np.stack([x, y, np.full_like(x, 0.002)], 1)), [self.inside(*p) for p in zip(x, y)]
            for k, run in itertools.groupby(range(len(a)), key=lambda n: ins[n]):     # the parts inside the arena
                run = list(run)
                if k and len(run) > 1:
                    dr.line([tuple(P[n]) for n in run], fill=(*GREEN, 190), width=3)
        self._labels(dr, i, t)
        self._subtitle(dr, max(tv, t))
        img.alpha_composite(ov)
        out = Image.new('RGB', (W, H))
        out.paste(img.convert('RGB'), (0, 0))
        out.paste(self._panel(i, t, max(tv, t)), (VW, 0))
        return out

    def _labels(self, dr, i, t):
        log, tx = self.log, self.tx
        items, aboard = [], {}
        for b in range(len(log.boxes)):
            r = log.aboard(i, b)
            if r:
                aboard.setdefault(r, []).append(b)
        for k in range(len(log.sets)):                # units: their modules as docked now, what they carry
            for ch in log.chains_at(i, k):
                xy = np.mean([log.pose[r][i][:2] for r in ch], 0)
                u = '-'.join(log.name[r] for r in ch)
                txt = tx['docked'].format(u=u) if len(ch) > 1 else u
                carried = sorted(log.boxes[b]['tier'] for r in ch for b in aboard.get(r, []))
                if carried:
                    txt += tx['carrying'].format(b=' + '.join(tx['chip'].format(k=x) for x in carried))
                s = self.scale(*xy)
                items.append(dict(key=('u', tuple(ch)), at=tuple(self.px([[*xy, 0.06]])[0]), r=max(8, (0.10 + 0.075 * (len(ch) - 1)) * s),
                                  text=txt, style=('unit', k), prio=0))
        T = log.w.get('tower')
        n_del = int(log.delivered[i].sum())
        if T:
            items.append(dict(key=('tower',), at=tuple(self.px([[T['x'], T['y'], 0.15]])[0]), r=10, prio=1,
                              text=tx['tower_n'].format(n=n_del) if n_del else tx['tower'], style=('tower',)))
        rr = log.ring_r
        for b, bx in enumerate(log.boxes):
            x, y = log.bq[i, b, :2]
            if log.aboard(i, b) or not self.inside(x, y):            # (s-bot: a delivered object leaves the arena)
                continue
            tier, s = bx['tier'], self.scale(x, y)
            at = tuple(self.px([[x, y, 0.03]])[0])
            ring = np.array([(x + rr * math.cos(a), y + rr * math.sin(a), 0.003) for a in np.linspace(0, 2 * math.pi, 33)])
            fresh = 0 <= t - log.found_t[b] < 4 * self.speed       # just found: a wider ring for 4 s of video
            dr.line([tuple(p) for p in self.px(ring)], fill=(*TIER[tier], 235), width=6 if fresh else 3)
            if log.delivered[i, b]:
                items.append(dict(key=('b', b), at=at, r=rr * s, text=tx['chip'].format(k=tier), style=('done', tier), prio=4, drop=True))
            else:
                dim = log.has_found and not t >= log.found_t[b]
                items.append(dict(key=('b', b), at=at, r=rr * s, text=tx['box'].format(k=tier, size=tx['size'][tier]),
                                  style=('box', tier, dim), prio=2))
        for j, o in enumerate(log.w.get('obstacles', [])):
            z = o.get('z') or {'chair': 0.46, 'table': 0.73}.get(o['kind'], (o.get('size') or (0, 0, 0.3))[-1])
            if o.get('outline'):                     # s-bot furniture: legs only in MuJoCo, the outline shows the piece
                P = self.px([[x, y, 0.0] for x, y in o['outline']])
                dr.line([tuple(p) for p in P] + [tuple(P[0])], fill=(120, 120, 126, 150), width=2)
            items.append(dict(key=('o', j), at=tuple(self.px([[o['x'], o['y'], z]])[0]), r=0.18 * self.scale(o['x'], o['y'], z),
                              text=tx['obstacle'].get(o['kind'], o['kind'].capitalize()), style=('obs',), prio=3, drop=True))
        for it in items:
            f = self._font(it['style'])
            l, tp, rt, bt = f.getbbox(it['text'])
            sw = 22 if it['style'][0] in ('box', 'done', 'tower') else 0
            it['size'] = (rt - l + 20 + sw, f.size + 14)
        got = place(items, self.prev)
        self.prev = {k: c for k, (_, c) in got.items()}
        for it in items:
            if it['key'] in got:
                self._chip(dr, it, *got[it['key']])

    def _font(self, style):
        return font({'unit': 24, 'tower': 24, 'box': 21, 'done': 18, 'obs': 19}[style[0]], style[0] in ('unit', 'tower'))

    def _chip(self, dr, it, rc, c):
        st, f = it['style'], self._font(it['style'])
        x0, y0, x1, y1 = rc
        ax, ay = it['at']
        if CANDS[c][2] > 0:                          # away from its object: a leader line to it
            qx, qy = min(max(ax, x0), x1), min(max(ay, y0), y1)
            v = np.array([qx - ax, qy - ay])
            n = np.linalg.norm(v)
            if n > it['r']:
                sx, sy = np.array([ax, ay]) + v / n * it['r']
                dr.line([(sx, sy), (qx, qy)], fill=(30, 30, 34, 210), width=2)
        if st[0] == 'unit':
            fill, ink, edge = (*SET_RGB[st[1] % len(SET_RGB)], 238), (255, 255, 255, 255), None
        elif st[0] == 'tower':
            fill, ink, edge = (255, 255, 255, 240), (20, 20, 24, 255), (*GREEN, 255)
        elif st[0] == 'obs':
            fill, ink, edge = (236, 236, 236, 175), (60, 60, 64, 255), None
        elif st[0] == 'box' and st[2]:               # not found yet by the mission
            fill, ink, edge = (255, 255, 255, 120), (90, 90, 96, 200), None
        else:
            fill, ink, edge = (255, 255, 255, 232), (20, 20, 24, 255), None
        dr.rounded_rectangle(rc, radius=7, fill=fill, outline=edge, width=3 if edge else 0)
        x = x0 + 10
        if st[0] in ('box', 'done', 'tower'):
            col = GREEN if st[0] == 'tower' else TIER[st[1]]
            a = 120 if st[0] == 'box' and st[2] else 255
            dr.rounded_rectangle((x, y0 + (y1 - y0) / 2 - 7, x + 14, y0 + (y1 - y0) / 2 + 7), radius=3, fill=(*col, a))
            x += 22
        dr.text((x, (y0 + y1) / 2), it['text'], font=f, fill=ink, anchor='lm')

    READ, HOLD, GAP = 2.5, 4.0, 1.5                 # s of video: shown at least, at most, merged when this close

    def _schedule(self):
        """Subtitle groups: events within GAP s of video of a group's first, three at most, share the strip (one line
        each). A group comes on when its last event has happened (never early) and is shown READ s of video at least,
        so a burst is queued (shown late, each line with its own sim time) and never dropped; it stays HOLD s unless
        the next one comes. [(on, off, subs)] in sim seconds."""
        gs, v = [], self.speed
        for s in self.log.subs:
            if gs and len(gs[-1]) < 3 and s[0] - gs[-1][0][0] <= self.GAP * v:
                gs[-1].append(s)
            else:
                gs.append([s])
        out, on = [], -math.inf
        for g in gs:
            on = max(g[-1][0], on + self.READ * v)
            out.append([on, on + self.HOLD * v, g])
        for a, b in zip(out, out[1:]):
            a[1] = min(a[1], b[0])
        self.lag = max((on - g[0][0] for on, _, g in out), default=0.0)    # sim s the most delayed group waits
        return out

    def _current(self, t):
        k = bisect.bisect_right(self.on, t) - 1
        return self.groups[k][2] if k >= 0 and t < self.groups[k][1] else []

    def _subtitle(self, dr, t):
        """The strip under the arena: the current group, each event on its own line with its sim time."""
        dr.rectangle((0, H - STRIP, VW, H), fill=(30, 32, 38, 255))
        cur = self._current(t)
        ys = {1: [H - STRIP / 2], 2: [H - STRIP / 2 - 22, H - STRIP / 2 + 22], 3: [H - STRIP + 22, H - STRIP / 2, H - 22]}.get(len(cur), [])
        for y, s in zip(ys, cur):
            px = {1: 30, 2: 28}.get(len(cur), 25)
            while px > 20 and font(px, True).getbbox(s[2])[2] > VW - 160:     # (a long line: smaller, never cut)
                px -= 1
            dr.text((40, y), f'{s[0]:.0f} s', font=font(22), fill=(170, 172, 180, 255), anchor='lm')
            dr.text((130, y), s[2], font=font(px, True), fill=(255, 255, 255, 255), anchor='lm')

    # --------------------------------------------------------------------------------------------- the panel
    def _timeline(self, k):
        """A set's composition over the whole log, 500 px wide (revealed up to now in each frame)."""
        from PIL import Image, ImageDraw
        log, w = self.log, 500
        img = Image.new('RGB', (w, 22), (60, 62, 70))
        dr = ImageDraw.Draw(img)
        t0, t1 = log.t[0], log.t[-1]
        comp, i = log.comp[k], 0
        while i < len(comp):
            j = i
            while j + 1 < len(comp) and comp[j + 1] == comp[i]:
                j += 1
            x0, x1 = (log.t[i] - t0) / (t1 - t0) * w, (log.t[j] - t0) / (t1 - t0) * w
            dr.rectangle((x0, 0, max(x1, x0 + 1), 21), fill=COMP_RGB.get(comp[i], (150, 150, 150)))
            i = j + 1
        return img

    def _panel(self, i, t, tv):
        from PIL import Image, ImageDraw
        log, tx = self.log, self.tx
        pw = W - VW
        img = Image.new('RGB', (pw, H), (30, 32, 38))
        dr = ImageDraw.Draw(img)
        grey, white, dim = (170, 172, 180), (245, 245, 248), (110, 112, 120)
        dr.text((28, 22), self.title, font=font(28, True), fill=white)
        ns = len(log.sets)
        dr.text((28, 62), tx['world'].format(seed=log.w.get('seed', '?'), n=ns, s='s' if ns > 1 else ''), font=font(19), fill=grey)
        dr.text((28, 104), tx['clock'], font=font(19), fill=grey)
        mm, ss = divmod(t, 60)
        dr.text((28, 128), f'{t:7.1f} s', font=font(46, True), fill=white)
        dr.text((pw - 28, 150), f'{int(mm):02d}:{ss:04.1f}', font=font(22), fill=grey, anchor='rm')
        dr.text((pw - 28, 120), tx['speed'].format(s=self.speed), font=font(19), fill=grey, anchor='rm')
        nb = len(log.boxes)
        line = tx['delivered'].format(a=int(log.delivered[i].sum()), n=nb)
        fn = log.found_n(t)
        if fn is not None and log.found_src:         # where the found times come from (log rows or camera replay)
            dr.text((pw - 28, 264), tx['found_src'][log.found_src], font=font(15), fill=dim, anchor='rm')
        if fn is not None:
            line += '     ' + tx['found'].format(a=fn, n=nb)
        dr.text((28, 204), line, font=font(24, True), fill=white)
        y = 252
        dr.text((28, y), tx['modules'], font=font(21, True), fill=grey)
        y += 34
        rh = 38 if len(log.robots) <= 6 else 32       # (three sets: nine rows)
        for k, mem in enumerate(log.sets):
            for r in mem:
                st, mv, sl = log.still[r][i], log.move_tot[r][i], log.still_tot[r][i]
                dr.rounded_rectangle((28, y, 76, y + rh - 8), radius=6, fill=SET_RGB[k % len(SET_RGB)])
                dr.text((52, y + (rh - 8) / 2), log.name[r], font=font(20, True), fill=white, anchor='mm')
                dr.text((90, y + (rh - 8) / 2), tx['still'].format(s=log.still_since[r][i]) if st else tx['moving'],
                        font=font(20, not st), fill=dim if st else white, anchor='lm')
                bx, bw = 226, 100                    # moved (light) and still (dark) so far
                frac = mv / max(mv + sl, 1e-9)
                dr.rectangle((bx, y + rh / 2 - 11, bx + bw, y + rh / 2 + 3), fill=(78, 80, 88))
                dr.rectangle((bx, y + rh / 2 - 11, bx + bw * frac, y + rh / 2 + 3), fill=(222, 222, 228))
                dr.text((pw - 24, y + (rh - 8) / 2), tx['totals'].format(m=mv, s=sl), font=font(16), fill=grey, anchor='rm')
                y += rh
            y += 6
        y += 10
        dr.text((28, y), tx['timeline'], font=font(21, True), fill=grey)
        y += 34
        t0, t1 = log.t[0], log.t[-1]
        xnow = int((t - t0) / (t1 - t0) * 500)
        for k in range(ns):
            if ns > 1:
                dr.text((28, y + 11), tx['set'].format(k=k + 1), font=font(17), fill=grey, anchor='lm')
            x = 28 + (62 if ns > 1 else 0)
            tl = self.timeline[k].resize((500 - (62 if ns > 1 else 0), 22)) if ns > 1 else self.timeline[k]
            xn = int(xnow * tl.width / 500)
            dr.rectangle((x, y, x + tl.width, y + 21), fill=(52, 54, 62))
            if xn > 0:
                img.paste(tl.crop((0, 0, xn, 22)), (x, y))
            dr.line((x + xn, y - 4, x + xn, y + 25), fill=white, width=2)
            cur = ' + '.join('-'.join(log.name[r] for r in ch) for ch in log.chains_at(i, k))
            dr.text((x, y + 28), cur, font=font(18, True), fill=white)
            y += 58 if ns > 2 else 62
        x = 28
        used = sorted({c: min(f[c] for f in self.first if c in f) for f in self.first for c in f}.items(), key=lambda c: c[1])
        for c in [c for c, idx in used if idx <= i]:          # the legend: the compositions seen so far
            w_ = font(16).getbbox(c)[2] + 34
            if x + w_ > pw - 20:
                x, y = 28, y + 26
            dr.rectangle((x, y + 4, x + 16, y + 20), fill=COMP_RGB.get(c, (150, 150, 150)))
            dr.text((x + 22, y + 12), c, font=font(16), fill=grey, anchor='lm')
            x += w_ + 10
        y += 44
        dr.text((28, y), tx['events'], font=font(21, True), fill=grey)
        y += 34
        if not log.has_events:
            dr.text((28, y), tx['none'], font=font(18), fill=dim)
            return img
        past = [s for s in log.subs if s[0] <= t]
        rec = set(self._current(tv))
        rows = max(1, (H - 20 - y) // 30)
        for s in past[-rows:]:
            col = white if s in rec else grey
            dr.text((28, y), f'{s[0]:5.0f} s', font=font(17), fill=dim)
            txt, f = s[2], font(18, s in rec)
            while f.getbbox(txt)[2] > pw - 120 and len(txt) > 4:
                txt = txt[:-2] + '…' if not txt.endswith('…') else txt[:-3] + '…'
            dr.text((100, y), txt, font=f, fill=col)
            y += 30
        return img


# ---------------------------------------------------------------------------------------------------- main
def selftest():
    """The logic a wrong frame would hide: chains, composition and robot names, s-bot obstacle kinds, label placement."""
    mem = ['head', 'chest', 'abdomen']
    nm = {'head': 'H', 'chest': 'C', 'abdomen': 'A'}
    assert comp_name(chains(mem, []), nm) == 'H + C + A'
    assert comp_name(chains(mem, [('head', 'chest'), ('chest', 'abdomen')]), nm) == 'H-C-A'
    assert comp_name(chains(mem, [('head', 'abdomen')]), nm) == 'H-A + C'
    assert comp_name(chains(mem, [('chest', 'abdomen')]), nm) == 'H + C-A'
    assert unit_name('HA', '2') == 'H2-A2' and unit_name('C', '') == 'C'
    nine = ['abdomen3', 'head2', 'chest', 'head3', 'abdomen', 'chest3', 'head', 'abdomen2', 'chest2']
    assert sorted(nine, key=robot_order) == ['head', 'chest', 'abdomen', 'head2', 'chest2', 'abdomen2', 'head3', 'chest3', 'abdomen3']
    assert sbot_comp('2+1') == sbot_comp([1, 2]) == 'R-R + R' and sbot_comp('3') == 'R-R-R' and sbot_comp('1+1+1') == 'R + R + R'
    chair = [(1 + u * 0.18, 2 + v * 0.18, 0.012) for u in (1, -1) for v in (1, -1)]               # (sim2d.World2D)
    table = [(-1 + u * 0.555, 0.5 + v * 0.255, 0.0225) for u in (1, -1) for v in (1, -1)]
    bag = [[0.1, 0.0, 0.1, 0.2, 'obs7'], [0.1, 0.2, 0.4, 0.2, 'obs7'], [0.4, 0.2, 0.4, 0.0, 'obs7'], [0.4, 0.0, 0.1, 0.0, 'obs7']]
    got = sbot_obstacles([[0, 0, 1, 0, 'wall']] + bag, chair + [(3, 3, 0.025)] + table)
    assert sorted(o['kind'] for o in got) == ['bag', 'chair', 'post', 'table'], got
    assert all(abs(o['x'] - x) < 1e-9 and abs(o['y'] - y) < 1e-9 for o in got for k, x, y in
               (('chair', 1, 2), ('table', -1, 0.5), ('post', 3, 3), ('bag', 0.25, 0.1)) if o['kind'] == k)
    S = np.array([[0.0, -1.0, 0.0, 1.0]])
    assert crosses((-1, 0), (1, 0), S) and not crosses((0.5, 0), (1, 0), S) and not crosses((-1, 2), (1, 2), S)
    from types import SimpleNamespace as NS
    burst = [(100.0 + 0.5 * n, 0, f'e{n}') for n in range(7)] + [(500.0, 0, 'late')]
    v = NS(speed=10.0, log=NS(subs=burst), READ=Video.READ, HOLD=Video.HOLD, GAP=Video.GAP)
    gs = Video._schedule(v)
    assert [s for g in gs for s in g[2]] == burst and all(len(g[2]) <= 3 for g in gs)        # all kept, in order
    assert all(b[0] - a[0] >= 25.0 - 1e-9 and a[1] <= b[0] for a, b in zip(gs, gs[1:]))      # each 2.5 s of video
    assert all(g[0] >= g[2][-1][0] for g in gs)                                               # never before its events
    assert [g[0] for g in gs] == [101.0, 126.0, 151.0, 500.0] and v.lag == 48.0               # (e6 at 103 s shown at 151 s)
    items = [dict(key=k, at=(400 + 3 * k, 300), r=10, size=(160, 30), prio=k) for k in range(6)]
    got = place(items, {})
    rects = [rc for rc, _ in got.values()]
    assert len(rects) == 6 and all(_overlap(a, b) == 0 for n, a in enumerate(rects) for b in rects[n + 1:])
    assert all(_overlap(rc, (400 - 10, 290, 415 + 10, 310)) == 0 for rc in rects)       # none on the objects
    assert place(items, {k: c for k, (_, c) in got.items()}) == got                          # stable frame to frame
    p = project([[0, 0, 0], [1, 0, 0], [0, 1, 0]], (0, 0, 0, 20, 90, -89.9), VW, H, 30)
    assert abs(p[0, 0] - VW / 2) < 1e-6 and p[1, 0] > p[0, 0] and p[2, 1] < p[0, 1]           # top view: x right, y up
    print('selftest ok')


def load(prefix, events, lang):
    """(log, model, data) for a MASCOT or an s-bot state log."""
    prefix = re.sub(r'\.(json|f32|npz)$', '', str(prefix))
    if Path(prefix + '.npz').exists():
        log = SbotLog(prefix, lang)
        return (log, *log.model())
    import mj_frame as F
    h, rows = F.load(prefix)
    m, d = F.model(h['world'], VW, H, fig1=True)
    log = Log(h, rows, m, events, lang)
    r = Path(prefix).parent.parent / 'result.jsonl'      # (v3 MJ 11-30, V2_LOG 50: the run's own verdict, next to its state log)
    x = json.loads(r.read_text().splitlines()[0]) if r.exists() else {}
    if x.get('seed') == log.w.get('seed') and 'delivered' in x:   # the trial's judge on its own poses; the panel's count
        log.subs.append((float(log.t[-1]), 0, log.tx['ev_trial'].format(a=x['delivered'], n=x.get('boxes'))))   # replays
        log.has_events = True                         # it on the 20 Hz log and can lag it by the last box (2-set 720001)
    return log, m, d


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prefix', nargs='?', help='state log: MASCOT …/state_<seed>, s-bot …/<stem> (no suffix)')
    ap.add_argument('--events', nargs='*', default=[], help='MASCOT: trial folder, mission node log or result .jsonl (NAME=PATH)')
    ap.add_argument('--out', help='MP4 to write (default: out/<log name>_<view>.mp4 next to this script)')
    ap.add_argument('--view', choices=('top', 'tilt'), default='top')
    ap.add_argument('--speed', type=float, default=10.0, help='sim seconds per video second (10: 2000 s -> 3:20)')
    ap.add_argument('--t0', type=float)
    ap.add_argument('--t1', type=float)
    ap.add_argument('--lang', choices=('en', 'ko'), default='en')
    ap.add_argument('--png', nargs=2, action='append', metavar=('T', 'OUT'), help='only the frame at sim time T')
    ap.add_argument('--title', default='')
    ap.add_argument('--gl', choices=('osmesa', 'egl'), default='osmesa',
                    help='osmesa = the CPU (default); egl = the GPU, only while the user has it free (< 2 GB used by others)')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.gl == 'egl':
        os.environ['MUJOCO_GL'] = os.environ['PYOPENGL_PLATFORM'] = 'egl'
        del os.environ['CUDA_VISIBLE_DEVICES']
    if not a.prefix:
        ap.error('a state log prefix is needed')
    tic = time.time()
    log, m, d = load(a.prefix, a.events, a.lang)
    print(f'log: {len(log.t)} rows, t {log.t[0]:.1f}-{log.t[-1]:.1f} s, sets {log.sets}, {len(log.boxes)} boxes, '
          f'{len(log.subs)} subtitles' + (f', {len(log.match)} found events matched (worst {max([x[1] for x in log.match], default=0):.3f} m)'
                                          if hasattr(log, 'match') else '') + f'; load and analysis {time.time() - tic:.1f} s', flush=True)
    v = Video(log, m, d, a.view, a.speed, a.title)
    print(f'subtitles: {len(log.subs)} events in {len(v.groups)} groups ({sum(len(g[2]) > 1 for g in v.groups)} of 2-3), the most delayed '
          f'{v.lag:.0f} s of sim time ({v.lag / a.speed:.1f} s of video) behind its event', flush=True)
    if hasattr(log, 'check'):
        dif = [ours - logged for _, logged, ours in log.check]
        src = "the log's found rows" if log.found_src == 'log' else 'camera replay (no found rows in this log)'
        print(f'found times from {src}; found check: at {len(dif)} composition decisions, this named count minus the log\'s: '
              f'min {min(dif, default=0)}, max {max(dif, default=0)}, {sum(x != 0 for x in dif)} differ', flush=True)
    if a.png:
        for t, out in a.png:
            tic = time.time()
            v.frame(float(t)).save(out)
            print(f'{out}: t = {log.t[log.index(float(t))]:.2f} s ({time.time() - tic:.2f} s)')
        v.r.close()
        return
    stem = re.sub(r'\.(json|f32|npz)$', '', a.prefix)
    name = Path(stem).name if isinstance(log, SbotLog) else Path(stem).parent.name
    out = Path(a.out or Path(__file__).parent / 'out' / f'{name}_{a.view}.mp4')
    out.parent.mkdir(parents=True, exist_ok=True)
    t0 = log.t[0] if a.t0 is None else max(a.t0, log.t[0])
    t1 = log.t[-1] if a.t1 is None else min(a.t1, log.t[-1])
    if a.t1 is None and v.groups:                    # the whole log: hold its end until the last subtitle has been read
        t1 = max(t1, v.groups[-1][0] + v.READ * a.speed)
    ts = np.arange(t0, t1 + 1e-9, a.speed / FPS)
    ff = subprocess.Popen(['/usr/bin/ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
                           '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p',
                           '-threads', '4', '-movflags', '+faststart', str(out)], stdin=subprocess.PIPE)
    tic, spent = time.time(), 0.0
    for n, t in enumerate(ts):
        f0 = time.time()
        fr = v.frame(t)
        spent += time.time() - f0
        ff.stdin.write(fr.tobytes())
        if n % 150 == 0:
            print(f'  {n}/{len(ts)} frames, t = {t:.0f} s, {spent / (n + 1):.3f} s per frame (render + labels)', flush=True)
    ff.stdin.close()
    ff.wait()
    v.r.close()
    wall = time.time() - tic
    print(f'{out}: {len(ts)} frames ({len(ts) / FPS:.1f} s of video, sim {t0:.0f}-{t1:.0f} s at {a.speed:g}x); '
          f'{spent / max(len(ts), 1):.3f} s per frame to draw, {wall / max(len(ts), 1):.3f} s with encoding '
          f'({len(ts) / max(wall, 1e-9):.2f} frames per wall second)')


if __name__ == '__main__':
    main()
