# MASCOT simulation (MuJoCo 3.14)

A MuJoCo model of the three robots (CAD revision R36J), built directly from the CAD. It is used to check the mechanisms before the robots are built:
- tipping a standing box with the head gate open
- guiding a fallen box in through the funnel
- loading, carrying and spinning with boxes on board
- docking by contact and holding the dock while moving
- unloading through the rear gate
- driving over small floor steps
- lining up on a turned box with the camera, then loading it

**This is a mechanism check, not a physical test.** Box/floor friction has never been measured, so it is swept over a range. Most scripted sequences use ground-truth positions; `vision_dock`, `box_pose` and `align_load` use only the robot's own camera image (with ideal box segmentation for the box).

## Setup

Use the repository's conda environment (see the [top-level README](../../README.md#setup)):

```bash
conda env create -f environment.yml      # from the repository root, once
conda activate mascot
```

The model files are already in `model/assets/`. You do not need the CAD tools to simulate.

Camera images render on the GPU: the environment sets `MUJOCO_GL=egl`. On a machine without EGL, use `conda env config vars set MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa -n mascot` (CPU, needs `libosmesa6`).

## Minimal example

Run this from `software/simulation/`:

```python
import sys
sys.path.insert(0, 'source')
import mascot_sim as S

# three robots docked in a row (pitch 150 mm) and one lying 1-tier box ahead
box = S.box_xml('box0', 1, (-0.20, 0.0, 0.025))
m, d = S.build([('HEAD', 0.0), ('CHEST', S.PITCH), ('ABDOMEN', 2 * S.PITCH)], [box])

dr = S.Driver(m, d)
dr.servo('HEAD_gate', 90)            # open the head gate (0 = closed)
for mod in ('HEAD', 'CHEST', 'ABDOMEN'):
    dr.drive(mod, -0.5, -0.5)        # front is -x, so negative duty drives forward
dr.run(2.0)
print('HEAD at', S.pose(m, d, 'HEAD'))   # (position m, yaw, pitch, roll)
```

To look at it interactively, replace the last lines with:

```python
import mujoco.viewer
mujoco.viewer.launch(m, d)
```

On macOS, run `mujoco.viewer` scripts with `mjpython` instead of `python`.

### Model API (`source/mascot_sim.py`)

| Call | Meaning |
|---|---|
| `S.build(modules, boxes=(), params=None, weld_docked=True)` | Returns `(model, data)`. `modules` is a list of `(name, x[, y, yaw])` in metres/radians |
| `weld_docked=True` | Neighbours exactly 150 mm apart are welded together (used for loading/carrying). Pass `False` to dock by contact |
| `S.box_xml(name, tier, pos, euler=(0,0,0), mass=0.05, upright=False, rgba=None)` | Box of tier 1/2/3: 50 × 50 × 110/215/320 mm, in its tier colour (`S.PALETTE`) unless `rgba` is given |
| `S.build_world(world)` | `(model, data, spawn)` for a world dict (a world YAML, see `worldgen.py`): robots, boxes, tower, clutter, arena, light, floor colour and camera mounting errors |
| `S.camera_model(img, rng, params)` | A clean render as the camera delivers it: blur, gain, white balance, read and shot noise |
| `params` | Overrides of `S.DEFAULT`: `mu_wheel` 0.7, `mu_skid` 0.15, `mu_box_floor` 0.4, `mu_robot_box` 0.35, `timestep` 0.0005 s |
| `S.Driver(m, d)` | `drive(mod, left, right)` sets motor duty −1..1; `servo(name, deg)` moves a servo at the real slew rate; `run(seconds)` steps the simulation |

Sensors in the model (all visual/sensing only; they do not change the dynamics):
- `<MOD>_camera`: Arducam B0176 at the CAD datum (8, 34, 80) mm. It is pitched 17° down (`S.CAMERA['down_deg']`, CAD `camera_down_deg`), with a 54° horizontal field of view.
- `<MOD>_lidar`: site at the C1 scan centre (86, 0, 104.8) mm. Scans are ray-cast from here (`mujoco.mj_multiRay`).
- `<MOD>_imu`: the GY-521 board centre (CAD `*_IMU_GY521`), with `<MOD>_gyro` and `<MOD>_accel` sensors.
- Docking tags: AprilTag36h11 ID 10 (HEAD) and ID 20 (CHEST) on the rear inset face, made from `print/markers` by `source/make_tag_textures.py`.

For ROS 2 topics (cmd_vel, scan, camera images, odometry, …) run the bridge in [`../ros2`](../ros2/README.md).

Actuators:
- HEAD: `HEAD_drive_L`, `HEAD_drive_R`, `HEAD_gate` (0 closed … 90 open), `HEAD_hook` (0 locked … −75 open).
- CHEST: `CHEST_drive_L`, `CHEST_drive_R`, `CHEST_hook`.
- ABDOMEN: `ABDOMEN_drive_L`, `ABDOMEN_drive_R`, `ABDOMEN_gate` (0 … −90).

## Scenarios

```bash
python source/run_scenarios.py <scenario> [option] [--quick]
```

| Scenario | What it does | Output | Time |
|---|---|---|---|
| `static` | Each robot settles; wheel vs skid load | `results/static.json` | 1 s |
| `drive` | Straight speed; spin in place, single robot and 3-robot train | `results/drive.json` | 10 s |
| `tip` | HEAD drives into a standing box, gate open and closed. Sweeps box tier, mass, floor friction, speed (192 runs) | `results/tip.json` | a few min |
| `tipload` | Full sequence: open gate → tip a standing box → drive over it → load → close gate → carry 0.3 m → spin 90°. Also runs the front-camera load check | `results/tipload.json` | 4 min |
| `funnel` | Lying box 0–45 mm off-centre and 0–60° turned; does the funnel guide it in. Also runs the front-camera load check | `results/funnel-cad.json` | 4 min |
| `load` | 2- and 3-robot trains collect lying boxes, carry and spin; then unload through the rear gate, close it, turn round and look back at the boxes with the HEAD camera | `results/load.json` | 3 min |
| `dock` | Follower starts up to 8 mm / 6° off and docks by contact; the hook closes. Then carry, spin 360°, pull apart, push together | `results/dock-cad.json` | 3 min |
| `floor_step` | Single HEAD and the 3-robot train drive over a 20 mm wide strip 1–5 mm high with rounded top edges, forwards and back, at six strip positions per height. Passes when it gets over and back with the docks closed. Logs every robot part other than wheels and skids that touches the floor or the strip | `results/floor-step.json` | 4 min |
| `box_pose` | Box axis from one HEAD camera image (lowest box pixel per column projected to the floor): 1–3 tier boxes 0.2–0.7 m ahead, 0/±60 mm off, 0–90° turned (180 cases) | `results/box-pose.json` | 3 min |
| `align_load` | Camera-only line-up and loading: the train looks at a turned, off-centre box, drives onto its axis 0.4 m short of it, looks again, corrects, then drives over it (24 cases) | `results/align-load.json` | 10 min |
| `vision_dock [deg]` | The follower docks using only its camera (1280×960) and the leader's AprilTag: pose from solvePnP, pure pursuit onto the leader's axis, then the same push and hook close. `deg` = camera tilt (CAD 17) | `results/vision-dock-<deg>.json` | 3 min (GPU), ~1 h (CPU rendering) |

- `dock round` reruns docking with the earlier round socket, for comparison (`results/dock-round.json`).
- `funnel ext40` adds a trial funnel extension of +40 mm.
- `--quick` runs a reduced sweep. `--trace-only` records only the replay traces.

Random worlds and labelled images:

```bash
python source/worldgen.py --seed 7 --boxes 4 --out /tmp/world.yaml          # a random world for the ROS bridge
python source/worldgen.py --selftest                                          # 500 worlds: inside the arena, apart, reproducible
python source/perception_data.py boxes --worlds 0:200 --per-world 10 --out ~/mascot_data/boxes
python source/perception_data.py dock --worlds 0:100 --per-world 12 --out ~/mascot_data/dock
```

`worldgen.py` draws the arena (3–6 m a side), a docked train, boxes of random tiers in their tier colours (`mascot_sim.PALETTE`: tier 1 red, tier 2 yellow, tier 3 blue, one colour per box; the tower green, 5 × 5 × 15 cm; `--palette` in `perception_data.py` tries others), the unload tower, chairs and bags (half in box-like colours), light, floor colour, friction, box mass, motor strength, sensor mounting errors, camera image quality and network latency. `mascot_sim.build_world` builds any world file; the ROS bridge and `perception_data.py` use it. `lidar_data.py --worlds N --spots K --repeats R` scans random worlds with every robot's lidar (the bridge's model) and labels every return with what it hit; `--report` says what each kind of thing gets by range and by the unit's scan flatness. `eval_lidar.py <lidar set>` scores `mascot_perception.scan` (lidar box candidates) on such a set. `eval_calibration.py <data set>` runs the camera calibration (floor sheet, then docked) for every world of a set and writes its `calib.json`; `eval_tags.py <dock set> [--calib calib.json]` scores the docking tag pose; `eval_hook.py` checks in MuJoCo that the camera's pull test tells a latched hook from an unlatched one. `eval_boxes.py <data set> [--calibrated | --calib calib.json]` scores `mascot_perception.boxes` on a `boxes` set (recall by distance, wrong tier, false detections, position and axis errors; candidates and confirmed detections apart). `perception_data.py` renders what a robot's camera delivers (`mascot_sim.camera_model`) at random poses and writes the ground truth for every box, the tower and the clutter (class, visible pixels, image box, floor position and heading in the robot's frame, and a per-pixel label image `*_seg.png`), or for docking the leader's pose and how much of its tag is in view (`tag_px` against `tag_px_full`, the tag's area if nothing hid it). Keep the data sets out of git.

Other scripts:

```bash
python source/export_replay.py              # docs/Sim-Replay.html from results/ and model/traces/
python source/check_collision_fidelity.py   # contact shapes vs CAD sections -> results/collision-fidelity.json
python source/export_sim_assets.py          # rebuild model/assets from the CAD (needs cad/cache, about 6 min)
```

`export_sim_assets.py` reads `../cad/cache`, so run `python ../cad/source/unpack_step.py` first.

## Results (R36J baseline)

| Check | Result |
|---|---|
| Static load | Wheels carry 93–96 % of the weight (mass budget 94–98 %); each robot rests on 2 wheels and its front skid pair (0.82° tilt). No other part touches the floor |
| Speed | 0.58 m/s straight, and straight without the gyro (within ±0.2° over 0.75 m; the R36F diagonal skids turned it 3.8° left). Spin in place 300°/s alone, 42°/s as a 3-robot train |
| Tipping, gate open | At duty 0.5 no box falls back onto the robot. At full speed 3 of 96 do: 3-tier boxes on a slippery floor (μ 0.2). A 1-tier box needs box/floor friction ≈ 0.6 to tip rather than slide (192 runs, gate open and closed) |
| Tip → load → carry | 32/40. All 8 failures are 1-tier boxes on a μ 0.4 floor (below the 0.6 rule): pushed, not tipped. That case is on the tip/slide boundary (R36I tipped 4 of those 8, R36J none). 20/20 at μ 0.6; 2- and 3-tier boxes 12/12 at μ 0.4 |
| Funnel alone (48 cases, no camera alignment) | 13/48 guided in (R36I 12/48, R36F 15/48, R36E 32/48). The funnel faces a box touches (z 7–50) are the same as R36E; with the R36E contact pieces of the HEAD rails and everything else R36F it is 31/48. So this test swings with how CoACD splits the funnel wall (the pieces stand up to 1.3 mm off the CAD at box height). Use camera alignment first (next rows) |
| Camera box pose | The box axis from one HEAD image, 180/180 found. p90 error 0.7–1.2° and 3.0–8.8 mm at 0.5–0.7 m; 13–16° at 0.2–0.35 m. At 640×480 one pixel row is about 9 mm of depth at 0.7 m, so a box lying across the path lands 1.6 or 8.6 mm off depending on the robot's exact resting pitch; so estimate from about 0.4 m |
| Camera line-up → load | **24/24 loaded** (boxes 20–90° turned, 0/60 mm off, 1–3 tier). Before entering, the box is within 0.9° and 13 mm of the axis. 9 close-range estimates that jumped from the last one were rejected |
| Load, carry, spin, unload | 28/28 collected, carried and spun; 28/28 unloaded through the rear gate (0.65–1.55 s), gate closed again, boxes lying flat, seen by the HEAD camera after turning round (4,181–5,532 px) |
| Docking (blind push) | **24/27** docked, no hook retries, and all 24 held through carry, 360° spin, pull apart and push together (joint fold ≤ 2.5°). Every start within ±6 mm of the leader's axis docks; the 3 failures start 8 mm off and square. The R36H entry is 20 mm wide (was 13.5); R36G caught only ±4 mm (18/27). R36F's 27/27 came from the diagonal skids steering the follower towards the axis |
| Vision docking | Camera only, 1280×960, starts 100–250 mm behind, ≤ 10 mm off, ≤ 8° turned. CAD tilt 17°: 36/36 (R36F 35/36: one run lost the tag at close range and pushed on a stale estimate 8.5 mm off); every run brings the follower in by camera and pushes from ≤ 0.4 mm and ≤ 2.0°. 15°: 32/36 (R36E, not rerun). Needs coarse alignment within ±10 mm first; at 250 mm keep the start within ±5 mm or ±5° |
| Floor steps (20 mm strip, rounded edges, 6 positions) | 3-robot train: 1, 2 and 3 mm forwards and back, docks held (joint fold ≤ 9°); at 5 mm it stops with the docks closed. Single HEAD: 1 mm. **At 1.5–2 mm a single robot high-centres**: the front skids climb the strip, the rear skids take the floor and both wheels hang 0.5 mm up, so it can move neither way. From 2.5 mm it stops and backs off. Raising the rear skids only moves this band up (1.5 mm rear skids: crosses 2 mm, high-centres at 2.5–3 mm). A square strip edge is not used: parallel to the axle it makes the cylinder-box contact flip normals and launch the robot (18.8 kN), which also produced the earlier invalid 5 mm result |
| Camera views | The HEAD camera sees a lying box 0.1–0.8 m ahead of the funnel (47/48 cases at 15, 17 and 20°; the whole box is in the image from about 0.4 m). Boxes inside the passage are not visible (0 px at 17°) (R36E run; roof and camera unchanged) |
| Load check (front camera) | After driving over a box: close the head gate, back up 0.2 m, look ahead. No box in the HEAD camera = loaded. Right in 87 of 88 funnel and tip-load runs (45 loaded, 43 not; ideal box detection). The wrong one is a funnel-alone miss where the train pushed the box out of the camera's view, so 'the box has left the image' alone does not prove loading: also check that the box was last seen entering the funnel mouth |

Operating rules from these results:
- Approach standing boxes at duty ≤ 0.5: at full speed a tall box on a slippery floor can fall back onto the robot.
- Use anti-slip tape under boxes (friction ≥ 0.6).
- If the hook stops on the catch, retry: open to −30°, nudge, close.
- Line up on a turned box with the camera from about 0.4 m, and ignore an estimate that jumps from the last one.
- When unloading, drive on until the boxes are 50 mm clear of the rear end before closing the rear gate.
- A single robot takes floor steps up to 1 mm and high-centres on 1.5–2 mm; a docked train takes 3 mm. Check the demo floor.

The scenarios write `results/` and `model/traces/`; `python source/export_replay.py` then builds `docs/Sim-Replay.html`, a 3D replay of the runs in a browser. These outputs, and the result write-ups, are kept locally (git-ignored).

## How the model is built

- **Contact shapes.** Lower plates, upper base, gates, hooks, lidar and catch are split into convex pieces (CoACD) directly from the CAD. Where boxes pass (z 3–58 mm), they stick out from the CAD by at most 2.0 mm (`results/collision-fidelity.json`). The gate joint screw holes are filled in the contact mesh, as the screws fill them: left open, CoACD sliced the 3 mm flap into sub-mm pieces that a box corner could push through. The docking rod and slot socket are exact primitives.
- **Display shapes.** Printed parts use the exact CAD tessellation; purchased parts use convex hulls.
- **Skids.** Each skid is an R15 sphere with its lowest point at the CAD rocker tip (z 0.5): its section through the skid centre is the rocker's arc. MuJoCo's cylinder-to-box contact put contact points outside a flat 6 mm cylinder and made it catch on a floor strip, so a sphere is used. There are four (R36G: x 40 and 110 on both sides). The rockers are also part of the lower plates, so contact pieces hold them a second time. Those pieces do not touch the floor or floor strips (the spheres stand for them there), only boxes, walls and robots (`mascot_sim.build`). Before this fix they dragged on the floor with the box/floor friction, which slowed the robots and made the ROS wheel-speed loop oscillate on a μ 0.6 floor (wheel odometry 20 % over the true distance).
- **Mass, centre of gravity and inertia** come from `cad/verification/mass-budget.json`.
- **Drive motor:** N20 12 V at 11.1 V. Stall torque 0.109 N·m, no-load speed 19.4 rad/s, linear torque-speed model.
- **Servo:** M5Stack A076-B, 0.162 N·m, 60° in 0.1 s.
- **Solver:** timestep 0.5 ms, implicitfast, elliptic friction cones.
- **Docking.** In loading/carrying scenarios the docked robots are welded, and contact between welded neighbours is excluded. In `dock` they are joined only by the rod, socket, hook and catch, and the lead robot holds position on its wheel encoders.

## Layout

```
source/         mascot_sim.py (model + Driver), run_scenarios.py, export_*.py, replay template
model/assets/   meshes (visual + convex contact pieces) and bodies.json
model/traces/   recorded runs shown on the replay page
results/        JSON results of every scenario, collision-fidelity plots
docs/           Sim-Replay.html, results / inputs / box spec (Korean)
```
