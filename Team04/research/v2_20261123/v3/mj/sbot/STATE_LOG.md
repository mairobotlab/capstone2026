# s-bot MuJoCo state log (`sbot_mj_state_log/1`)

Written by `sbot_mjrun.py` (this folder), one pair of files per mission, in `--out DIR` (default `runs/`):
`<stem>.npz` (the motion) and `<stem>.json` (everything else). Every mission also appends its result row to
`DIR/rows.jsonl`.

`<stem>` = `<layouts file stem>_w<world index>_<arm>_r<radio>_s<seed>`, e.g. `v2_dev_2set_w0_H1split_rinf_s0`.

Units are SI throughout: metres, seconds, radians, kilograms. The frame is MuJoCo's world frame. The arena is a
rectangle centred on the origin, x points right and y points up (top view). The JSON is Python's `json`, so an
unlimited radio is written `Infinity`.

## `<stem>.npz`

| key | shape, type | meaning |
|---|---|---|
| `t` | (N,) float64 | Physics time in s. This is also the mission clock. The first frame is t = 0 (the start pose), then one frame every 0.1 s (`frame_dt`) to the mission's end. |
| `qpos` | (N, nq) float32 | MuJoCo `qpos` of the model in `mjcf` at each `t`. |

## `<stem>.json`

| field | meaning |
|---|---|
| `format` | `"sbot_mj_state_log/1"` |
| `row` | The mission's result row, the same as in `rows.jsonl` (see below). |
| `layout_seed` | The world's seed in its layouts file. |
| `arena` | `[sx, sy]`, the arena's width and height (walls at x = ±sx/2 and y = ±sy/2). |
| `walls` | `[[x1, y1, x2, y2, tag], ...]`, line segments. `tag` `"wall"` is the arena border. `"obs<N>"` is obstacle N, whose outline is several segments with the same tag. In MuJoCo each segment is a box 0.02 m thick and 0.30 m high, and it blocks sight. |
| `legs` | `[[x, y, r], ...]`, furniture legs (cylinders 0.70 m high). The table tops are not modelled: robots drive under them. |
| `goal` | `{xy, radius: 0.1, delivery_radius}`. The goal (nest or tower) is a static cylinder of radius 0.1 m. An object counts as delivered when a unit releases it near the goal (the mission layer's rule). |
| `robots` | One entry per robot, in qpos order. See "Robots" below. |
| `objects` | One entry per object, indexed by `id`. See "Objects" below. |
| `nq` | The length of qpos. |
| `frame_dt` | 0.1 s, the spacing of the frames in the npz. |
| `mjcf` | The MuJoCo model XML of this run. `MjModel.from_xml_string(mjcf)`, then `d.qpos[:] = qpos[i]` and `mj_kinematics` give exactly the run's body poses. The model's colours are S6's: set colours on the turret caps, objects class 1 green, 2 red, 3 yellow, goal blue. Restyle them to the v3 rule (only the goal green; objects red, yellow, blue). |
| `timeline` | The discrete state. See "Timeline" below. |
| `events` | The mission layer's log, `[t, uid, what, arg]`. See "Events" below. |

### Robots

Each entry is `{k, name, set, xy0, qadr, radius: 0.058, grip: 0.092}`.

- `name` is `M<set>:R<i>`. `i` is the robot's place in its set's starting chain, front first. The robots are
  identical; the number is only a label.
- The pose at frame `n` is read from qpos with `a = qadr`:
  - x = `xy0[0] + qpos[n, a]`
  - y = `xy0[1] + qpos[n, a+1]`. The two slide joints are relative to the body origin `xy0`.
  - chassis heading = `qpos[n, a+2]` (absolute, rad; the tracks drive along it).
  - turret angle = `qpos[n, a+3]`, relative to the chassis. The gripper points along chassis heading + turret angle.
    The gripper tip is `grip` = 0.092 m from the centre in that direction.
  - `qpos[a+4 .. a+6]` are the gripper's small slide and tilt joints. Ignore them.
- The body is a cylinder of radius 0.058 m. Connected robots are 0.15 m apart.

### Objects

Each entry is `{id, cls, robots_needed, qadr, radius: 0.10, height: 0.10, mass, xy0}`.

- The objects are s-toys: cylinders 0.20 m across.
- `cls` (1, 2, 3) is the object's kind. `robots_needed` = `cls` is the smallest unit that can pull it: R, RR or RRR.
- Position = `qpos[n, qadr : qadr+3]` (a free joint, world frame). The quaternion (w, x, y, z) is at
  `qpos[n, qadr+3 : qadr+7]`.
- A delivered object is taken by the nest. It is parked out of the arena at (50 + id, 50). Hide it once its timeline
  state is `"delivered"`.

### Timeline

`timeline` is a list of `{t, units, objects, welds}`. Each entry holds from its `t` until the next entry's `t`. A new
entry is written at a mission second (integer `t`) only when something in it changed; the first entry is t = 0.

- `units`: the units now. Each is `{uid, members, ut, option, obj, phase, cargo}`.
  - `members` are robot names in chain order, front first. The physical chain is this order: `members[0]` is the front
    robot, and each next robot's gripper holds the turret of the one before it.
  - `ut` is the unit's size: `"R"`, `"RR"` or `"RRR"`.
  - `option` is what the unit is doing: `EXPLORE`, `INSPECT`, `ACQUIRE`, `DELIVER`, `COUPLE`, `COUPLING`,
    `COUPLE_WAIT`, `DECOUPLE`, `WAIT`, `RALLY`, `MERGE`, `RENDEZVOUS`, or `null` while it decides. While a decision
    takes its time (option `PLAN`), the option it will start is shown.
  - `obj` is the option's object id (ACQUIRE, INSPECT), or `null`.
  - `phase` is the step of that option now: `travel`, `acquire`, `couple`, `decouple`, `release`, `wait`, `look`,
    `plan`, or `null`.
  - `cargo` is the list of object ids aboard (at most one for s-bot).
  - A unit's `uid` is its front robot's name. A unit made by a split or a coupling gets a new entry.
- `objects`: `[[state, holder], ...]`, indexed by object id. `state` is `"floor"`, `"aboard"` or `"delivered"`.
  `holder` is the carrying unit's uid, or `null`.
- `welds`: the active physical connections, `[kind, a, b]`.
  - `["r", a, b]`: robots `k = a` and `k = b` are coupled (a < b; the rear one's gripper holds the front one's turret).
  - `["o", a, b]`: robot `k = a`'s gripper holds object `b`.
  - A grip on an object starts when the gripper closes. The object counts as aboard only when the grip phase ends
    (s-bot's measured 34.9 s), so for a while a weld exists before `cargo` shows the object.
  - Welds are the physical truth; `units` is the mission layer's bookkeeping. They disagree for a few seconds at
    reconfigurations. A split opens its weld when the decouple phase starts (1.75 s before `DECOUPLED`). A join's weld
    closes during the couple phase, up to about 20 s before `COUPLED` (s-bot's measured join time). A renderer that
    draws chains from `welds` and labels units from `units` shows both correctly. In the smoke logs every other
    timeline entry agrees: each unit's chain is welded in order, and no weld runs between units outside these phases.

### Events

`events` is the mission layer's log, `[t, uid, what, arg]` (t in s, one decimal place). Use it for captions.

- `"COUPLED"`: unit `uid` was joined by its partner. `arg` is the new unit's size (e.g. `"RRR"`).
- `"DECOUPLED"`: unit `uid` split. `arg` is `[front size, back size]`, e.g. `["RR", "R"]`. The front robots keep the
  uid; the back part's uid is its own front robot.
- Otherwise `what` is an option that ended and `arg` its end code. Examples: `"OK"`, `"NOT_FOUND"`,
  `"ACQUIRE_FAILED"`, `"COUPLE_FAILED"`, `"NO_WAY"`, `"CONTACT"`, `"NEW_OBJECT"`, `"ARRIVED"`.
- Delivery has no event of its own. It is an object's timeline state turning `"delivered"`.
- `"found"` (logs from 11-29 on): unit `uid`'s own camera named `arg` for the first time in that unit's knowledge.
  `arg` is an object id (int) or `"goal"`. The first `"found"` row of an object is when the team first found it.
- `"heard"` (logs from 11-29 on): unit `uid` first got a named record of `arg` from another unit, in a contact's
  knowledge merge (radio or meeting range). Contacts run after sensing in the same mission second. So with an
  unlimited radio a `"heard"` row has the same `t` as the finder's `"found"`.
- A unit made by a split or a coupling inherits its parts' knowledge without new rows. A `"found"` row's `t` is the
  mission second of that look (sensing runs after the physics of the second). The first look at t = 0 is included.
- `"found"` and `"heard"` are written only to the state log. They are kept apart from the mission layer's log
  (env.log), so decisions, missions and rows are unchanged. They are merged into `events` by `t`, and each source keeps
  its own order. They are not mission-layer events and have no end code.

## The result row (`rows.jsonl`, and `row` in the JSON)

| field | meaning |
|---|---|
| `system`, `sim` | `"sbot"`, and `"mujoco"` or `"fast"` (`--fast`: the fast simulator's prediction of the same mission; no state log). |
| `world`, `li`, `sets`, `stratum` | The layouts file, the world index, the number of sets, and the v2 stratum. |
| `r`, `s`, `env_seed` | Radio range (m, `Infinity` = unlimited), the seed index, and the env seed (`head_train.env_seed`). |
| `arm`, `rule`, `par`, `v3`, `comp_head`, `explore`, `alloc`, `carry_beyond` | The arm's name (`L<R>` for `--v3 R`, `named` for the v3 selected rule), the rule it ran and its parameters (null for a learned arm), the v3 replicate (`--v3`; null otherwise), or the learned heads' files; `carry_beyond`: with `--v3`, how often the carry limit (v3/support.py CarrySupport) gave the rule's answer (null otherwise). |
| `horizon` | The time limit in s (4800). |
| `ok`, `t`, `end`, `why` | All objects delivered; the mission time (a failure counts horizon + 600 s, as `head_train.play`); the clock at the end; the cause of a failure (`team idle (objects left)`, `goal not reachable ...`, a MuJoCo `travel stuck 600 s`, `horizon`, `other`). |
| `decisions`, `n_decisions` | The composition decisions (checks/test_v2.Rec): `[t, uid, now, options, answer, events, seen share]`. Compositions are `"3"`, `"2+1"`, `"1+1+1"` for one set. `events` is (objects named, objects gone, goal known, redock). |
| `wall_s`, `code`, `mj_code` | Wall time of the mission in s, the hash of `sbot_mjrun.py`, the hash of `sbot_mj.py`. |
| `fail`, `mj`, `deliver_dist_max`, `deliver_far`, `env_fails`, `couples`, `decouples` | MuJoCo only, as S7's record. `mj` holds counts and seconds of physical events: grips ok or failed and why, couplings, `arrive_near`, robot-to-static and robot-to-floor-object contact seconds, overlaps between robots of different units (they pass through each other), and `chain_order_mismatch` (expected 0). |
| `log`, `log_check_m` | The state log's stem, and `[a, b]`. `a` is the largest error between `xy0 + qpos` and the MJCF's kinematics (float32 rounding). `b` is the largest error against the run's last robot positions (one 4 ms physics step as well). |
