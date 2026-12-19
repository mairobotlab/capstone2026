# MASCOT ROS 2 (Humble, Ubuntu 22.04)

Every motor, servo, encoder, IMU, lidar and camera of the three robots is on ROS 2. The same topics come from the MuJoCo simulator and from the real robots, so code written against the simulator runs on the hardware unchanged.

| Package | What it is |
|---|---|
| `mascot_base` | Shared by sim and robot: frames and dimensions, wheel kinematics, wheel-speed PI loop, wheel odometry, and the per-robot ROS interface (`ros_io.py`) |
| `mascot_sim` | MuJoCo bridge: runs the physics for all robots in a world file and publishes their sensors |
| `mascot_robot` | Raspberry Pi 4 driver (MDD3A motors, Hall encoders, A076-B servos and RGB LED over GPIO, GY-521 IMU over I2C), launched together with the RPLIDAR C1 and camera drivers |
| `mascot_perception` | Camera geometry and calibration, box and tower detection, the docking tag, lidar box candidates (numpy + OpenCV: runs on the Pis); `scan_candidates` node |
| `mascot_interfaces` | Skill actions (`Dock`, `Undock`); what a robot has found (`Object`, `Objects`); a docked train's motion plan and its members' status (`TrainPlan`, `TrainStatus`) |
| `mascot_skills` | Skills as ROS 2 action servers, using only the robots' sensors (`dock_server`); the docked train's agent (`train_agent`); their trials |

## Interface

Each robot has its own namespace: `/head`, `/chest`, `/abdomen`.

### Commands

| Topic | Type | Meaning |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | `linear.x` m/s (+ forward), `angular.z` rad/s (+ left). Wheel speeds closed on the encoders; the yaw rate closed on the IMU gyro, so a docked train turns at the commanded rate although its wheels scrub (`mascot_base.control.YawRateLoop`). Zero holds the wheels where they stop (pushed, they push back). Stops driving 0.5 s after the last message |
| `wheel_duty` | `std_msgs/Float64MultiArray` | `[left, right]` raw motor duty −1..1, bypassing the speed loop (for bring-up and tests) |
| `gate/command` | `std_msgs/Float64` | Degrees. 0 = closed, 90 = open. HEAD and ABDOMEN only |
| `hook/command` | `std_msgs/Float64` | Degrees. 0 = locked, 75 = open. HEAD and CHEST only |
| `status_led` | `std_msgs/ColorRGBA` | LED colour, r/g/b 0..1 |

### Sensors and state

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `scan` | `sensor_msgs/LaserScan` | 10 Hz | RPLIDAR C1. Sim: 500 rays, 0.05–12 m, σ 1 cm noise |
| `camera/image_raw`, `camera/camera_info` | `sensor_msgs/Image` (rgb8), `CameraInfo` | 10 Hz | Arducam B0176, frame `<robot>/camera_optical_frame`. Default 1280×960 (sim and robot), the resolution vision docking needs |
| `joint_states` | `sensor_msgs/JointState` | 50 Hz | `wheel_left_joint` and `wheel_right_joint` (encoder angle rad, speed rad/s, forward positive); `gate_joint` (rad, the last command); `hook_joint` (rad, measured: below) |
| `hook/measured` | `sensor_msgs/JointState` | 50 Hz | HEAD and CHEST: the hook's angle from its servo's own potentiometer (`hook_joint`, rad, open +), stamped when read. Other robots read it over the network (the dock skill) |
| `hook/pot_raw` | `std_msgs/Float64` | 50 Hz | Robot only: the potentiometer's raw reading (wiper over supply), for its bring-up calibration |
| `odom` | `nav_msgs/Odometry` | 50 Hz | Wheel odometry with the heading from the gyro, plus TF `<robot>/odom → <robot>/base_link`. The wheels' sizes and the gyro's scale from bring-up; the gyro's bias re-estimated whenever the robot stands still |
| `imu` | `sensor_msgs/Imu` | 100 Hz | GY-521 (MPU-6050): angular velocity and acceleration in `<robot>/imu_link` (same axes as base_link), no orientation (`orientation_covariance[0] = -1`). The gyro bias is removed at start-up |
| `ground_truth/odom` | `nav_msgs/Odometry` | 50 Hz | Simulator only: true pose in the `world` frame |

- `gate_joint` reports the last command, because the gate servo has no feedback. The hook's angle is measured: a wire from its servo's potentiometer wiper to an ADC (`mascot_robot/adc.py`), read against the servo's supply. The simulator does the same, with that sensor's errors (below), so no skill leans on an angle the robot will not have; it puts the true angles, and the wheels' true angles, on `ground_truth/joint_states` (simulation only, for judging trials).
- The simulator also provides `/clock` (use `use_sim_time:=true` in your nodes), `/sim/markers` (robots and boxes for RViz) and `/sim/reset` (`std_srvs/Empty`).

### Frames

Frames follow REP-103/105, all prefixed with the robot name.

| Frame | Where (in base_link) |
|---|---|
| `<robot>/base_link` | Middle of the drive axle, on the floor. x forward, y left |
| `<robot>/laser` | (−0.011, 0, 0.1048), tilted 0.82° nose-up. RPLIDAR C1 scan centre. The C1 sits on a wedge plate (R36I) so that its scan plane is level while the robot rests on its front skids (0.82° nose-down) |
| `<robot>/camera_link` | (0.067, −0.034, 0.080), pitched 17° down; `camera_optical_frame` below it |
| `<robot>/imu_link` | GY-521 board centre: head/chest (−0.056, −0.052, 0.070), abdomen (0.028, −0.024, 0.070) |

In the simulator, `world → <robot>/odom` is the spawn pose.

**Left and right.** The wiring guide and the CAD call the +y side "L", but the robot drives towards CAD −x, so +y is its right-hand side. The wiring guide's "motor L" (MDD3A M1, encoder pins 29/31) is therefore the robot's **right** wheel. ROS always uses the robot's own sides: `wheel_left` = wiring "motor R" (M2, pins 36/37).

## Setup (development PC)

Use the repository's conda environment: ROS 2 Humble from RoboStack, MuJoCo and OpenCV (see the [top-level README](../../README.md#setup)).

```bash
conda activate mascot
cd software/ros2
colcon build --symlink-install
source install/setup.bash
```

The robots use apt ROS 2 Humble instead (see [Real robot](#real-robot-raspberry-pi-4-ubuntu-2204-server)).

Build inside `software/ros2`: the simulator finds the model in `software/simulation` from there. Otherwise, set `MASCOT_SIM_DIR` or the `sim_dir` launch argument.

## Simulation

```bash
ros2 launch mascot_sim sim.launch.py rviz:=true                  # worlds/search.yaml: three robots apart, boxes
ros2 launch mascot_sim sim.launch.py world:=docked               # robots docked in a train
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/head/cmd_vel
ros2 topic pub --once /head/gate/command std_msgs/Float64 "{data: 90.0}"
ros2 service call /sim/reset std_srvs/srv/Empty
```

| Launch argument | Default | |
|---|---|---|
| `world` | `search` | A name in `mascot_sim/worlds/` or a path to your own `.yaml` (robots, boxes, tower, clutter, friction, arena, light, sensor quality). `python software/simulation/source/worldgen.py --seed N --out w.yaml` makes a random one |
| `camera`, `camera_width`, `camera_height`, `camera_rate` | `true`, 1280, 960, 10 | Only cameras with a subscriber are rendered. Use 640×480 to save CPU when you do not need docking |
| `camera_down_deg` | 17 | Camera tilt; the CAD value is 17. Change it to try another mount (see below) |
| `imu` | `true` | Simulated GY-521 (with sensor noise) |
| `realtime_factor` | 1.0 | |
| `rviz` | `false` | RViz with robots, scans and the chest camera |
| `viewer` | `false` | MuJoCo's own viewer on the live simulation (drag with Ctrl + right mouse to push a box or robot) |

Speed on a 4-core CPU:
- Without cameras: three robots in real time.
- One 320×240 camera through CPU rendering (`MUJOCO_GL=osmesa`): about 0.8× real time.
- With a GPU, set `MUJOCO_GL=egl` for fast rendering. Simulation time always stays consistent through `/clock`.

### Random worlds and sensor realism

A world made by `simulation/source/worldgen.py` also sets how far the simulated robots fall short of ideal, so that a skill tuned here does not lean on anything the real robots lack (ranges in `simulation/docs/Sim-Inputs-KO.md`):
- camera: blur, gain, white balance, noise, 50–150 ms latency (images are stamped at capture), mounting error;
- lidar (`mascot_sim.lidar_dirs` / `lidar_ranges`, from the C1 datasheet): range noise (accuracy ±30 mm) in 15 mm steps, dropped returns, a residual zero error, each unit's scan-field flatness (the beams leave up to 1.5° above or below the plane: `lidar_cone_deg`, drawn per robot), and the scan skew of a turning robot (each 10 ms step casts the next slice of the turn);
- encoders give whole counts (1050 per turn) and the speed from their change, with the robot's own code;
- the gyro gives the mean rate over each sample, like the MPU-6050's 44 Hz filter, and every sample goes into the heading;
- motors differ in strength; commands arrive with network delay, jitter and loss;
- **the stress profile** (`--stress` of the trial runner, worldgen `stress`: `nominal` by default, `worst` with every value at its bad end, `off`). Per robot (`sim_bridge.robot_stress`, drawn from the world seed and logged by the bridge):
  - gearbox friction per wheel, 8–25 % of stall torque: a dead band at low duty, and it also holds a robot that is being pushed (MuJoCo's joint friction is set as stiff as its contacts: at its default softness a parked train crept 1–3 mm off a floor seam in 12 s, even with its wheels jammed);
  - gearbox backlash per wheel, 0.5–2° (the encoder is on the motor side, so it reads the play when the drive reverses);
  - torque ripple, 2–8 % on each command;
  - battery 10.5–12.6 V (a 3S pack from nearly empty to full; stall torque scales with it), sagging 0.2–0.5 V at full load;
  - each wheel's size off nominal, σ 1 %, and the gyro's scale error up to ±3 % (the MPU-6050's own); the robot applies its bring-up calibration of both (`mascot_skills.calibrate`, below), which leaves up to ±0.2 % (the measured residual, plus what temperature and wear add). The model's wheels also roll 0.48 % further per turn than their 30 mm radius (MuJoCo's soft contact, measured cruising: `sim_bridge.ROLLING`); the calibration finds that too, as it would a real tyre's;
  - the gyro bias left after the start-up estimate, σ 0.05 °/s, drifting 0.002 °/s per √s, plus a warm-up drift up to ±0.2 °/s (reached with a 120 s time constant after power-on); the robot re-estimates the bias whenever it stands still;
  - the hook potentiometer: its two-point calibration's residual (±0.3° at locked, ±1 % gain), the track's nonlinearity between the points (up to 1°), a shift while the servo pushes at stall (±0.3°), noise 0.2–0.5° per reading plus 0.1° slow (0.1 s), the ADC's 0.02° steps; its readings cross the hotspot to the robot that reads them;
  - the lens's radial distortion (k1 −0.2…0, k2 ±0.05), with the intrinsic calibration's estimate of it (residual σ 0.01) in `CameraInfo`;
  - servo speed 0.7–1.2×;
  - a tiled floor: tiles 0.3–0.6 m, their lips up to 0.5 mm.

  `nominal+battery`, `+drive`, `+sensors`, `+seams`, `+net` put one group at its worst and leave the rest nominal (`sim_bridge.FACTORS`): the realistic corners, where nominal results are expected.

  `worst` puts every value at its bad end, after calibration: 25 % gearbox friction, 3° backlash, 8 % ripple, 10.5 V sagging 0.6 V, wheels 2 % and the gyro's scale 3 % off with their calibration off by ±0.5 % (five times what the procedures left in 96 worst-case trials: temperature and wear), gyro bias 0.1 °/s warming up by ±0.5 °/s, the hook potentiometer ±0.6° at locked, ±2 % gain, 2.5° nonlinear, ±1° at stall, noise 1° plus 0.3° slow, 1 mm tile lips, and the hotspot below at its worst.

  And a phone hotspot: 1–5 % of commands 0.1–0.3 s late, and 0.2–0.8 s outages every 20–60 s, during which reliable DDS holds what is sent and delivers it when the link is back. Commands a robot's own node sends it (`sensors.net.local`) do not cross the network. Fault injection: `robots.<r>.faults`: `hook_stuck` (the hook servo ignores commands), `drive_jam` (the wheels are locked).
- `joint_states` reports the gate's command and the hook's potentiometer, as on the robot; the true angles are on `ground_truth/joint_states` (simulation only).
- The bridge lets the world settle for `settle_s` (1 s) before its clock and the odometry start, and each odometry starts where its robot then stands. Docked modules spawn interlocked, and in 15 of 100 worlds their contacts pushed the train 5–36 mm and up to 8° in the first moments, which no encoder measures; the real robots start at rest.
- Clutter: chairs (24 mm legs), bags, and tables (30–50 mm legs, square or round: as wide as a box) in a lecture room's colours. Draws added later (tables, the lidar flatness) come from a second random stream, so every world drawn before stays as it was.

### Trials in parallel

```bash
ros2 run mascot_sim trials mascot_skills.trials:dock --seeds 0:48 --workers 12 --camera --stress nominal --out dock.jsonl
```

`MASCOT_VIEW=1` opens MuJoCo's viewer on each trial's world (best with `--workers 1 --rtf 1.0`). `MASCOT_RECORD=<dir>` records each trial as `<dir>/<trial>_<seed>.mp4`: a camera `MASCOT_RECORD_DISTANCE` m (1.5) from the robots follows their middle, a frame every 1/20 s of sim time, so the video plays at real speed whatever the PC's load. The frames go straight to `ffmpeg` (needed on the path): written as JPEG files at 80 a second by four trials at once, they held up the disk and with it every node writing its log (train agents stopped 20 s).

```bash
MASCOT_RECORD=~/videos MASCOT_RECORD_DISTANCE=0.6 ros2 run mascot_sim trials mascot_skills.trials:dock --seeds 101 --workers 1 --camera
```

Each trial gets its own random world, its own process, its own bridge in its own ROS domain (61–101, held by a lock every process of the trial inherits, in `/tmp/mascot_domains` so that runners started side by side do not share one; above 101 DDS ports fall in Linux's ephemeral range and binding fails now and then) and a trial function that drives the robots through their topics and actions and is judged on ground truth. Failed trials keep their world file and logs; a trial whose worker died is reported as lost after `--stall` s (400) without a result, and its processes are killed. (Workers that set rclpy up and down some 17 times died silently twice in about 1000 trials, hence a fresh process per trial.) Skills bring their own trial functions (`--node` starts the nodes under test). `drive` (the three robots of a docked train given the same `cmd_vel` over the network) is kept as the baseline the train agent replaces: 2 of 12 under the nominal hotspot.

### Docking tags

- The HEAD and CHEST rears carry the printed AprilTag36h11 markers (ID 10 and ID 20, 11.25 mm; `hardware/print/markers`).
- They are textured in the simulator, so the camera images contain the real tags.
- Projecting the tag through TF and `camera_info` lands within 1 px of where OpenCV detects it.

**Camera tilt finding.** With the earlier CAD tilt of 20° (R36C and before), the tag sits at the top edge of the follower's image (18–52 px from the top at 640×480). Once the robots rest on their skids (0.82° nose-down), it leaves the image, and no tag is detected at any gap from 0 to 250 mm. At 15–17° it is detected at every gap, so the CAD camera mount is now 17° (R36D).

| Tilt | Robots level | Resting on skids |
|---|---|---|
| 20° (before R36D) | detected, tag y 22–52 px | **not detected** |
| 17° (CAD) | detected, y 58–88 | detected, y 47–72 |
| 15° | detected, y 82–110 | detected, y 71–95 |

**Vision docking (simulated).** `simulation/source/run_scenarios.py vision_dock <tilt>`: the follower docks using only its camera.

- **Method:**
    1. It finds the tag at 1280×960 and solves the tag pose (solvePnP). This gives the follower's offset and heading relative to the leader.
    2. It follows the leader's axis through the same wheel-speed loop as `cmd_vel`.
    3. It pushes in and the hook closes.
- **Starts:** 100 or 250 mm behind, 0/±10 mm off-centre, 0/±8° turned. Two pairs: HEAD→CHEST and CHEST→ABDOMEN.

| Tilt | Docked | Docked when the tag was in view at the start | Just before the push | Pose error (p90) |
|---|---|---|---|---|
| 15° | 32/36 | 32/35 | offset ≤ 0.2 mm, twist ≤ 1.2° | heading 1.9–10.7° |
| 17° (CAD) | 36/36 | 36/36 | offset ≤ 0.4 mm, twist ≤ 2.0° | heading 2.1–6.5° |

- **Resolution matters.** At 640×480 the 9 mm tag's heading estimate is too noisy (p90 18°); the B0176 is 5 MP, so use at least 1280×960 for docking. On the Pi, 1280×960 comes from the OV5647's full-view 2×2 binned mode (1296×972, up to about 46 fps), so the view angle stays 54° × 41°. The 1920×1080 mode is cropped and narrower.
- **Failures:**
    - At 17°, none since R36G. With R36F (2026-09-27) there was one: HEAD→CHEST from 100 mm, +10 mm, +8°. The follower lost the tag within 30 mm and pushed on its last estimate, which was 8.5 mm off. The docking skill must back off and look again instead of pushing on an old estimate. Runs differ slightly (34–36/36); 17° is better than 15° every time.
    - At 15°, CHEST→ABDOMEN at 100 mm with −10 mm and −8° (offset and turn on opposite sides) never sees the tag, two runs lose it on the way, and once the hook stayed at −8.5° after two retries.
    - The tag is seen only through a narrow gap in the leader's roof, and at a 20 mm offset it is hidden. So the follower must first come within about ±10 mm of the leader's axis using the lidar or odometry.
- **Applied:** the CAD camera mount is 17° since R36D (`cad/source/tilt_camera.py`); `camera_down_deg` defaults to 17.

## Perception (`mascot_perception`, in progress)

Numpy and OpenCV only, so the same code runs on the Pis.

- `camera.FloorCamera`: the camera as a floor measuring device. The camera is 80 mm above the floor and tilted 17° down, so a floor pixel has one floor position (x forward, y left from the axle middle). Past about 1 m one pixel row spans centimetres of floor (4 cm at 2 m) and a 1° tilt error moves a point by tens of centimetres, so ranges from the floor are trusted only near; sideways sizes (from the image width) hold at any range.
- `boxes.detect`: boxes and the tower by colour (tier 1 red, tier 2 yellow, tier 3 blue, tower green; hue windows with saturation and brightness floors), then checked against their sizes on the floor: 50 mm wide; lying 50 mm high and 110 / 215 / 320 mm long; standing 110 / 215 / 320 mm high; the tower 150 mm. Every detection is a candidate; it is **confirmed** only near (< 1 m), whole in view and with every size agreeing. Skills act on confirmed detections only.
- `tags`: AprilTags. `find(gray, want=id)` looks again with a low threshold constant when it misses the wanted tag (a dim tag, lit only by the room's ambient light: found in 19/20 noisy frames of such a view, 0/20 without the second pass). `leader_pose` gives the docking leader's base_link on the follower's floor frame from its 9 mm tag. The calibration: `floor_tilt` takes the camera's roll and pitch from a 100 mm tag (125 mm sheet) laid flat anywhere 0.3–0.4 m ahead in line with the camera (its face is the floor), `docked_yaw` the yaw from the docked leader's tag (the rod and slot hold it within 0.4 mm).
- **Calibration is required.** Every camera's mount is off by up to 2° (σ 0.8° in the simulated worlds). Checked in MuJoCo on 110 robots (`simulation/source/eval_calibration.py`): all calibrated, residual p90 roll 0.55°, pitch 0.08°, yaw 0.15°.
- Boxes, 600 generated images (`eval_boxes.py`: random light, camera noise, clutter half in box colours), each camera self-calibrated as above: confirmed detections 0 wrong tiers and 0 false; lying box axis p50 0.6° / p90 4.0° / worst 8.5°; standing box centre p50 11–27 mm within 2 m; candidates find 80–100 % of boxes out to 3.5 m. Without calibration one false confirmation appears and positions beyond 0.5 m go badly wrong.
- **Shaded faces** (2026-10-01). In a dim room (ambient light 0.1) a face turned from the light is darker than the floor: a blue box's V 17–34, and at values that small its hue is mostly noise. Half its pixels fell out of the mask and the opening broke the rest into specks: a box 0.7 m ahead went unseen (a load trial: "never saw the box"), and seen end on, its lit top alone made a blob whose near edge, 50 mm up, passed for the floor line: the box confirmed 0.25–0.6 m too far, and a train lining up with it drove over it. The mask now grows from the pixels that pass (or pass `DARK`: darker, but that saturated) into the pixels around them of the class's hue with `WEAK` saturation and brightness, judged on the image blurred over 5 px (the noise averaged out; a pixel mixing floor and box is not saturated enough). Two more found in the trials: a blob's side column reaching only part way down (its lowest pixel up a vertical edge) made a standing box's footprint 2.3 m long, so floor points over 0.35 m from their median are dropped; and a lying box seen by its end alone is no longer confirmed (a table leg's foot cut off by its shading looked the same). On 1000 generated images (the true mount): no confirmed false detection (before: one), confirmed towers within 0.5 m 12/17 (before 9/17), lying box centre p90 at 0.5–1 m 59 mm (82), confirmed axis worst 2.0°. The colour step takes 123 ms a frame instead of 99 on the development PC.
- Docking tag, 600 generated images (`eval_tags.py`, self-calibrated): a wholly visible tag is found in 283/284 frames (partly hidden 108/287), never a false one; sideways error p50 0.2–0.4 mm, p90 ≤ 1.2 mm within 200 mm (docking guides take ±6 mm). The tag is wholly visible only near the leader's axis (about ±10 mm, ±5°; outside it the robots' own posts hide part of it), so the follower lines up roughly first. Which way its face points is poorly defined on a 9 mm code: the two IPPE solutions straddle the line of sight, and the one picked is often the wrong one (p90 15°, max 20° at 200–310 mm). But a found tag is always seen nearly face on (within 4.2°), so the line of sight bounds the yaw, and far away it is the better guess: `leader_pose` lets the face move the yaw off the line of sight by at most `cone_deg` (5° within 150 mm of the tag, down to 1° from 300 mm). Yaw error p90 2.6–4.0°, max 6.3° at any gap (the face alone: p90 15°, max 20° at 200–310 mm).
- **Lidar box candidates** (`scan`, node `scan_candidates`). A standing box or the tower is a 50 mm square section at the scan height (104.8 mm): a short run of returns, 27–69 mm wide within 2 m and 1–3 returns beyond, standing in front of what is beside it. `candidates()` keeps runs up to 80 mm wide with background behind them on at least one side (both sides for a single return: otherwise a wall seen edge-on breaks into single returns that look like posts), drops thin legs seen well (under 30 mm with 3 returns or more), and puts the centre 25 mm behind the face. `Tracks` gathers them in the odometry frame; a candidate counts once seen in two scans. The camera decides what they are: chair and table legs look the same to a lidar (30–50 mm table legs are box-wide).
  - **The lidar cannot be counted on for standing tier-1 boxes.** The scan plane is 104.8 mm above the floor and a standing tier-1 box is 110 mm tall. The C1's datasheet allows a scan field up to 1.5° off flat per unit. In 21,600 simulated scans (`simulation/source/lidar_data.py`, flatness drawn uniformly within ±1.5°), a unit tilted up by 0.3° or more sees standing tier-1 boxes only within 0.5 m (19 %, then 0 %). A near-flat unit sees them 98 % within 1 m, 80 % at 1.5–2 m and 63 % at 2–3 m. A unit tilted down by 0.8° or more also sees lying boxes and the floor at 3–7 m. Tier 2/3 and the tower are unaffected within 2 m, except that the tower (150 mm) is lost beyond about 1.7 m on a unit tilted up by more than 0.8°. So the camera searches for tier-1 boxes itself (it also finds lying ones); the options for the robot (a lower lidar, or measuring each C1 at bring-up) are a design decision.
  - Per scan, scored on the ground truth (`eval_lidar.py`), held-out worlds 1000–1299 (thresholds were set on worlds 0–299; the same numbers there): standing tier 2/3 found 98.8–99.0 % within 1 m, 98.5 % at 1–1.5 m, 97.6–98.0 % at 1.5–2 m, 94.4–94.8 % at 2–3 m; the tower 99.2 / 98.1 / 96.5 / 84.0 %. Position error p50 13 mm, p90 31 mm. False candidates 4.5 per scan: chair legs 3.0, table legs 1.4, the rest 0.2. Confirmed from one spot (two of three scans): 98.8 % of tier 2/3 and towers within 2 m.
  - Under the stress profiles (48 worlds each, 2026-09-29): the train standing still 48/48 (nominal and calibrated worst); HEAD's sweep 48/48 and 48/48 (29/48 under the worst profile before its gyro's scale was calibrated: the same box 60–100 mm apart from scan to scan).
  - Live through ROS (`mascot_perception.trials`), every tier 2/3 box and tower within 1.5 m. **The docked train standing still with all three lidars** (`still`, one lidar cannot see through its train-mates): 100/100 worlds, 114/114 found, error p50 6.6 mm, p90 11.2 mm, max 22.4 mm. **HEAD alone turning once on the spot** (`sweep`): 100/100 worlds, 126/126, p50 9.2 mm, p90 17.8 mm, max 27.5 mm. Other confirmed candidates per world: chair legs 4.5–5.6, table legs 1.6–2.0, wall 1.0–1.2, bags 0.3, nothing known 0.07–0.18. Each candidate is placed with the odometry of the moment its beams were taken, because the C1 takes 100 ms to turn once.
  - **A docked train turning on the spot slides its wheels sideways, which no encoder measures.** Each module's odometry position is then off by up to 0.3 m (HEAD and ABDOMEN; 53–80 mm for CHEST in the middle), while the gyro heading stays right. So `scan_candidates` ignores scans taken while docked and turning. A skill that moves the docked train needs a train pose that does not come from one module's wheels (still to do).
- **Hook latched?** The follower's camera cannot see the hook (it is beside and above the lens when docked), so it is judged by what it does (`eval_hook.py`, 200 MuJoCo trials): after the first close the hook always opens fully, the follower pushes in and the hook closes while it pushes (a claw resting on the catch sleeve, held there by friction, is freed; it would survive a pull test), then the follower pulls back hard (duty 0.5, 0.6 s) while the leader holds: the leader's tag drew away ≤ 4 mm when latched and ≥ 105 mm when not (a hook that did not close). Verdict at 10 mm: 200/200 right. A hook closed 8–16 mm short (fully closed in front of the catch, holding nothing: a servo angle would say "closed") is caught the same way.
- **What is it?** (`objects`, node `objects`, `mascot_interfaces/Objects` on `/<robot>/objects` in `<robot>/odom`)
  - **Finding:** the lidar finds things (`scan.candidates`) and tracks them.
  - **Deciding:** close up, the camera decides what each thing is.
    - A confirmed box or tower detection where a thing stands gives its kind, its tier (the box's colour) and whether it stands or lies.
    - A thing looked at closely three times without any box colour on it is an **obstacle** (a chair or table leg, a post, a robot). "Closely" means 0.25–1.0 m away, in the image, with nothing nearer in front of it.
    - A thing looked at closely with a box's colour on it but never a box's sizes (a chair painted like a box: the worlds have them) counts those looks as **tinted**; four of them (one more than empty ones) make it an obstacle too. A box that close confirms in a look or two, and a confirmed look later makes it a box again. In the MuJoCo missions 44 % of the looks at things framed for an inspection had been turned down for such colour, and those things stayed unnamed after two trips each.
    - Until then it is `unknown`.
  - **Camera only:** what the lidar cannot see (lying boxes, standing tier-1 boxes on a lidar that tilts up) comes from confirmed camera detections alone.
  - **Docked turns.** A docked train turning on the spot slides this robot's wheels sideways, and its odometry moves by what no encoder measures (MuJoCo M1: median 65 mm, p90 154 mm, max 258 mm a turn). Things found before the turn would then sit off where the lidar finds them after it, come back as new things with their looks begun again, and stand in front of themselves in the camera's view. After a turn of more than 3° while docked, every thing moves by the shift that brings the established ones onto the scan (each scan point and its nearest thing within 0.3 m, each the other's nearest; two or more agreeing within 3 cm).
  - **Matching camera to lidar:** a detection belongs to a lidar thing by bearing (within 40 mm sideways), and loosely by range (0.03 + 0.12 r² m). The camera sits 80 mm up, so the 0.3° pitch a calibration leaves moves a floor point 65 mm at 1 m. The lidar's position is kept.
  - **Only steady looks.** A robot turning over a tile's seams rocks by up to ±2° (a skid rides the seam), and at 1 m one degree of pitch moves a floor point 0.2–0.3 m: under the worst profile the same box was reported a second time 0.26–0.40 m away in 9 of 48 worlds (the tier right, the place wrong). So an image is used only when the robot is steady (its gyro's roll and pitch rates under 1°/s within 0.15 s of the capture: rocking, the accelerometer's jolts swamp gravity, 5–8° wrong), with the tilt the accelerometer then reads (within 0.1° of the truth), less its reading at rest on a flat floor (`imu_rest_deg`, from bring-up).
  - **For whoever moves the robot while it looks:** turn or drive in steps and stand still about 1 s between them. Turning on without stopping over a seamed floor leaves few steady images (18 % under the worst profile) and things go unidentified. The `identify` trial turns 20° at a time and stands 1 s.
  - **Identification trials** (`identify`: HEAD 0.5–0.9 m from a random box, tower, leg or bag, looking round once; every report within 1 m judged on the truth; 48 worlds each, 2026-09-30): nominal 46/48, calibrated worst 47/48, **none dangerous** (no wrong tier or kind, no box or tower where there is none). The misses are safe: a tower at 0.97 m (the edge of the 1 m look) called an obstacle, a lying tier-2 box not found. Again with the final detector (2026-10-02): 46/48 and 46/48, none dangerous. Traced: a lying box wholly in view from one 20° stop only got two looks there, and a table needs two confirmed votes (seen head on in the same world, it is confirmed every frame, 3 mm off); and the tower at 0.97 m. So whoever decides on a thing should look at it from within 0.8 m and stand 1.5 s or more. Positions p50 14 mm / 33 mm, p90 37 / 91 mm. Before the steady-looks rule, the worst profile gave 38/48 with 9 dangerous (a box reported twice, 0.3 m apart).
  - **Messages:** each `Object` carries id, position, kind, tier, standing, confidence, how often the lidar and camera saw it, and when. It is the unit stage 4 will share between robots.
  - **Not here:** where to go, a map, and sharing belong to stage 4 (learnt).
  - **Speed:** the box detector took 0.37 s a frame at 1280×960 on the development PC with 12 trials sharing its CPU (before a hue lookup table that cut its colour step from 150 to 100 ms with identical masks). So the node looks `camera_hz` = 3 times a second. For the Pi, `detect_scale` 0.5 detects on a half-size image: 28 ms against 110 ms a frame on one PC core, and in MuJoCo as good as full size (2026-10-12: identify 11/11, no wrong kind, positions p50 10.7 mm; LoadBox 44/44 with 3 and 2 robots, nominal and worst). `robot_mission.launch.py` uses 0.5 (`detect_scale:=1.0`: full size).

## Skills (`mascot_skills`)

### Dock

```bash
ros2 run mascot_skills dock_server --ros-args -p robot:=chest -p "mount_rpy_deg:=[0.3,-0.1,0.4]"   # on the follower
ros2 action send_goal /chest/dock mascot_interfaces/action/Dock "{leader: head, follower: chest}" --feedback
```

The follower docks behind its leader from its own camera and latches the leader's hook, then checks the latch with its camera and the hook's own potentiometer together. Start it 0.1–0.3 m behind the leader and roughly in line (the leader's tag is wholly visible only within about ±10 mm and ±5° of its axis).
1. The leader opens its hook and holds still. Before the push the hook must read open beyond doubt (below): a hook, or its sensor, stuck closed would later pass for closed.
2. Every sighting of the leader's tag (`leader_pose`) is put into the follower's odometry frame at its capture time and averaged, weighted to near sightings (the leader stands still); the yaw is then kept within 5° of every line of sight. Once it has an estimate, it looks for the tag only in a window around where the estimate puts it (the whole image every 5th frame while it is missing): 2.8 ms instead of 41 ms a frame, which matters on a Pi and under load (12 trials on 8 cores starved the full-image search down to about one sighting a second).
   The follower steers on its fresh odometry against that estimate: pure pursuit of its front (not its axle) onto the leader's axis at 15–40 mm/s, looking 40 mm ahead along it while more than 50 mm away and up to 80 mm at the leader. It meets the axis at 20° at most, so the tag stays in view. The leader's docking entry stops a follower that is more than a few mm off about 20 mm short, and its wheels then slip while odometry keeps counting. Out of sight, it creeps at 15 mm/s. Not seen yet, or out of sight for 80 mm of travel, it looks around: it turns ±12° in place, creeps in up to 40 mm, then backs off 100 mm, looking at each stop (the whole tag shows only near the leader's axis). It pushes without the tag in sight only within 4 mm / 4° of the axis; otherwise it backs off 120 mm and approaches again.
   **Slip.** The sightings are placed with the follower's odometry, so wheels that turn while the robot does not move walk the estimate in: a skid riding a 1 mm floor seam lifts a drive wheel clear of the floor (MuJoCo: 0 N on it), and followers said "at the leader" 9–190 mm short. Every 0.1 s the odometry's travel over the last second is set against how much nearer the camera saw the leader come; wheels that went 15 mm while it came less than 40 % of that nearer are slipping: it stops and places the leader afresh from new sightings, and before a push the camera must not see the leader more than 8 mm farther than the estimate. Three slips without coming 10 mm nearer: "stuck on the floor" (`BLOCKED`), back off and try again.
3. Push until the wheels stop, close the hook while pushing; then re-seat once (open fully, push in, close while pushing). It waits until its wheels have turned 0.1 rad before it takes "not turning" for "stopped against the leader": a gearbox that sticks takes the speed loop 0.5–1 s to free (a follower judged stopped 0.1 s into its push closed the hook on the catch sleeve 4 mm short), and from rest the encoders, on the motors, first turn through the gearbox's play (up to 0.05 rad) with the wheels still: a docked pair then read "stopped" 3.7 mm short. So nothing makes it stop before the push: the hook's open reading comes from its readings during the approach.
4. Pull test: the follower pulls back hard (duty 0.5, 0.6 s) with the leader holding; held when the leader's tag draws away less than 10 mm.
5. **Latched only when all agree, the last two at the same time:** the camera read the follower pushed fully in (step 3: within 3.5 mm, 2.2 mm across, 6°), the pull test held, and then, standing still for 1 s, the camera still sees the follower within the play (under 10 mm: a docked pair on a seam broke away only after its pull test, 3.7 mm in it and 45 mm after, with the hook closed on nothing) while the hook reads **closed beyond doubt**. For that the follower reads the leader's `hook/measured` over that second, and takes the top of the one-sided 99.9 % interval of the mean (from the means of ten 0.1 s slices, since readings close in time are not independent) plus `hook_bound_deg` (2.6°). That bound covers what the scatter cannot show near closed: the two-point calibration's residual, the track's nonlinearity, the shift while the servo pushes at stall, and noise slower than a slice. Each robot's pot must be checked against it at bring-up. The top must be within `hook_closed_max_deg` (5°). Neither check alone is enough: a hook that closed on nothing reads closed (a follower stalled 76 mm short: the camera and the pull test caught it), and a claw stopped on the catch's edge 6–8° open holds the pull test (the pot catches it).
6. Otherwise open the hook, back off 120 mm, try again with fresh sightings (3 attempts; the push slips the wheels, so the sightings are dropped after it).

**Trains.** Only HEAD and CHEST carry a hook and a tag, so the leader is HEAD or CHEST and the follower CHEST or ABDOMEN.
- `leader_train` lists the robots docked to the leader. They hold still with it.
- `follower_train` lists the robots docked behind the follower. They drive, push and pull with it.

This covers ABDOMEN joining a docked HEAD–CHEST (`{leader: chest, follower: abdomen, leader_train: [head]}`) and a docked CHEST–ABDOMEN joining HEAD (`{leader: head, follower: chest, follower_train: [abdomen]}`), as well as the plain pairs H←C, C←A and H←A.

A docked pair turning on the spot turns about a point near its middle. In MuJoCo it measured 68 mm behind the front module's axle, not 75, because friction decides it. Its front therefore slides sideways, which no encoder measures. The skill adds that slide to the odometry it steers on, using `train_turn_centre_x` (−0.068 m). Calibrate it on the robots.

All thresholds and speeds are parameters (`ros2 param set` works while it runs). `mount_rpy_deg` is the follower camera's calibration (see Perception).

### Undock

```bash
ros2 action send_goal /abdomen/undock mascot_interfaces/action/Undock "{leader: chest, follower: abdomen, leader_train: [head]}" --feedback
```

This action runs on the same `dock_server` node, on the follower. The leader's side holds still, and the leader's hook opens.
0. **The hook must read open** before anything pulls: the bottom of its interval, less `hook_bound_deg`, at least `hook_open_min_deg` (45°; the claw clears the catch well before). A claw loaded by a pair held stretched stays shut (the servo cannot lift it): the follower then pushes in for 0.6 s to take the load off and the hook is told to open again. Still shut, it leaves them latched and reports "the hook did not open", having pulled on nothing: a stuck hook no longer drags the leader at all.
1. **Release check.** The follower's side pulls gently (duty 0.3, up to 0.6 s). Its camera measures the gap to the leader's tag before and after, both times standing still. Latched, the gap grows ≤ 4 mm. Released, it grows well beyond `undock_release_mm` (10 mm).
2. **If released:** it backs straight away to the clearance (100 mm, measured by the camera), and the leader's hook closes again.
3. **If not released** (a stuck servo, or an open command lost in a network outage):
   - The hook is told to open again, and the release check runs once more.
   - Then it leaves the two latched and closes the hook, and reports it.
   - It does not push back in, because with the hook holding, a pushing pair shoves a single leader along.
4. **Drag stop.** The pull is slow (0.012 m/s) and stops as soon as the leader comes along: its own odometry moved 2 mm, or the follower has backed off 3 mm more than its camera saw the gap grow and the gap grew less than half as far (the median of the last 0.4 s of frames, each against the follower's odometry when it was taken, on two checks in a row). A leader held still by a gearbox that sticks slides along rather than rolls, so its own wheels often do not see it drawn: the camera does, with a ~0.3 s lag. At 0.02 m/s a stuck hook drew a leader up to 12 mm; at 0.012 m/s, at most 4.8–7.7 mm. Without any stop, a CHEST–ABDOMEN pair pulling HEAD with a stuck hook drew it 12.5 mm.

The dangerous failures are reporting "separated" while still latched, and dragging the leader.

```bash
ros2 run mascot_sim trials mascot_skills.trials:undock_h_ca --seeds 0:200 --workers 12 --camera --out undock.jsonl
```

This runs one combination (`undock_hc`, `_ca`, `_ha`, `_hc_a`: ABDOMEN leaves HEAD–CHEST, `_h_ca`: CHEST–ABDOMEN leave HEAD). In a fifth of the worlds the leader's hook servo is stuck.

```bash
ros2 run mascot_sim trials mascot_skills.trials:dock --seeds 0:200 --workers 12 --camera --out dock.jsonl
```

runs it in random worlds (camera noise, 50–150 ms latency, mounting error with a calibration residual of σ 0.3°, network delay, uneven motors, clutter), both pairs, starting 100–250 mm behind, up to 8 mm and 5° off. Each trial then pulls hard itself (duty 0.6, 1 s) and judges on ground truth; the dangerous failure is the skill saying latched when it is not.

Results (2026-09-28, seeds 100–299, 12 trials at a time on 8 cores at 4× real time):
- **199/200 docked and latched**, 194 on the first attempt. **None said latched when it was not** (in about 1000 trials over the development runs, none did). Dock time p50 15.6 s, p90 18.9 s, max 39 s. Latched pairs moved at most 0.46 mm under the trial's own hard pull; the skill's pull test read at most 3.4 mm when latched.
- The failure: a world where the tag is rarely in view (start 197 mm behind, the camera about 9 mm off the tag's line). The docking entry stopped the follower 7 mm off, then it pushed blind on 12 sightings (the pull test said not latched: 56 mm), then ran out of its third attempt's 20 s looking around. Safe, but `timeout_s` / 3 is short for an attempt that has to look around.
- Runs of 200 as the skill grew: 194, 197, 198, 198, 199. Each fix came from a failing seed:
  - The tag hidden at the start: look around instead of giving up.
  - The tag's face pointing the wrong way (up to 20°): keep the yaw near the line of sight.
  - A retry that repeated the same approach: line up early, back off 120 mm.
  - A tag lit only by ambient light: a second, low-threshold pass.
  - Sightings starved under load: search a window.
  - A push that slips the wheels: drop the odometry-based sightings after it.
  - The trial runner hanging on a crashed worker: `--stall`.

Under the stress profiles (2026-09-29/30, 48 worlds per combination, 12 trials at a time on 16 cores; `worst` is the calibrated worst, see Random worlds; truth at the dock points in 3D, as a module tilted on a seam moves its floor-level origin):

| | nominal | calibrated worst |
|---|---|---|
| Dock H←C / C←A | 48/48 | 43/48 |
| Dock H←A | 48/48 | 46/48 |
| Dock A joining H–C (2→3) | 48/48 | 47/48 |
| Dock C–A joining H (1+2→3) | 48/48 | 44/48 |
| Undock, five combinations (3→2 splits among them) | 240/240 | 233/240 |
| Undock with the hook servo stuck | 120/120 | 120/120 |

(2026-10-03, the final code; before the front-point steering below: 185/192 and 175/192 docks, 240/240 and 229/240 undocks.)

- **No dangerous failure:** no dock said latched when it was not, no undock said separated when it was not, and no stuck hook was pulled on (the leader moved at most 0.4 mm under worst, 3.9 mm under nominal where the push that unloads the claw shoves it).
- **The hook's pot:** latched hooks read at most 3.5° (nominal) / 4.4° (worst) at the top of their interval, against 5°; the pot read within 0.45° / 1.4° of the true angle. It turned away four hooks stopped 8–11° short that the camera and the pull test passed.
- **Dock failures are safe** (not latched, backed off, a result code), all under worst: 6 stuck on a seam (`BLOCKED`), 2 hooks the pot read not closed beyond doubt (6.5° and 10.1°: turned away), 2 held at the entry, 1 out of time, 1 pair that drew away in its pull test.
- **Undock failures under worst:** 4 backed off to the clearance but lost the tag before seeing it; 3 hooks that did not release (a stuck pull: left latched, reported). An undock now reads the hook closed before it says separated (a slow servo and a hotspot outage had it still closing at 17–51°).

Found on the way (each a failing trial traced to its cause):
- **The axle onto the axis.** The tag's place is seen to 0.4 mm but its yaw only to 3–4° (a 9 mm code), and steering the follower's axle onto the leader's axis turned that yaw into 5–9 mm across at the entry (the tag is 75 mm + the gap ahead of the axle; the guides take ±6 mm): followers arrived 14–25 mm off, were held there, backed off and came the same way (5 of the 7 nominal failures). Steering the front leaves only the yaw times the gap, nothing at the entry. The other two were seats the camera read 4–5.3° twisted while the true yaw was under 0.4°: the seat's yaw limit is now 6° (the gap, the offset across and the pot still decide).
- **Stuck on a seam.** Under worst (1 mm seams), a robot whose skids ride a seam along its path stands on one wheel and the skids: the other drive wheel is lifted clear (MuJoCo: 0 N). Its wheels then turn while it does not move, and followers said "at the leader" 9–190 mm short. The slip watch (step 2) now catches it; the mechanical fix (skids that cannot take a wheel's load: sprung, or higher tips) is a design decision.
- **A push from rest.** Standing still before the push (to read the hook), the encoders turned through the gearbox's play first and the skill read "stopped" 3.7 mm short: the C–A pair fell from 46/48 to 38/48 under nominal until the push waited for 0.1 rad.
- **Camera and pot at the same time.** A pair on a seam broke away only after its pull test (3.7 mm in it, 45 mm after) with the hook closed on nothing: the camera now watches the gap while the pot is read.
- **The simulator** stamped one message a second a whole second early (a rounding carry), which put some sightings and train statuses in the wrong place; fixed, with a test.

### Train: docked robots moving as one

```bash
ros2 run mascot_skills train_agent --ros-args -p robot:=chest -p "mount_rpy_deg:=[0.3,-0.1,0.4]"   # on every robot
```

```python
from mascot_skills.train import run_plan
run_plan(node, ['head', 'chest', 'abdomen'], distance_m=0.30)              # a straight run (m, + forward)
run_plan(node, ['head', 'chest', 'abdomen'], angle_rad=math.radians(90))   # a turn on the spot (+ left)
```

Docked robots are held together only by their hooks; each still has its own Pi, motors and sensors. Sending each one its velocity over the hotspot made them disagree whenever a message was late: after a 0.2–0.8 s outage some modules were still turning while the others had stopped (the old `drive` trial, which does that, passed 2 of 12 under the nominal hotspot).

- **A plan, sent once.** A motion is a `TrainPlan`: a straight run or a turn on the spot, its speed limits and a start time ahead. Every member's `train_agent` drives it from the start time. The first try's start is as far ahead as recent plans took to have every member ready (`adaptive_lead`: their 90th percentile + 0.15 s, 0.5–1.5 s; a missed start counts as its lead + 0.2 s); a plan sent again starts 1.5 s ahead (longer than an outage). Before, the first try waited 0.5 s, or 1.5 s for every plan while a third of recent starts failed: in MuJoCo with four trials on the machine every member was ready after 0.22–0.48 s and 35–87 % of the plans waited 1.5 s. `STARTS` counts the plans, the long leads, the missed starts and the ready times (the mission reports them). The network only has to carry the plan; each member says how it is doing 20 times a second (`TrainStatus`: state, progress, what is left, dock gap).
- **All or nobody.** A member says it is ready once it has heard every other member about the plan. It starts only if every other member has said it is ready by the start time; otherwise the plan stops before anyone moves. A one-phase start let two members start while the third, whose link was holding their messages, stood still. A member that hears a plan after its start refuses it. `run_plan` sends a plan that stopped before anyone moved again, up to 3 times in all; so too, for what is left of it, a plan that stopped at its start (a delay one way only let a member that heard everyone ready set off a few mm before it heard the others stop, and such a plan used not to be resent) and one nobody answered (a new publisher now waits for the members' subscriptions: under load the plan went out before discovery).
- **One measure, no fights.** The members are one rigid body with a motor at each wheel. A member that insists on its own idea of where the train is fights the others through the hooks:
  - Wheels a percent off their size make each member's odometry differ by millimetres per metre.
  - Gyros differ by their scale error: up to 3 % uncalibrated, 5° between two members after a 90° turn, which drew a dock 5.8 mm.

  So every member steers by the same measure: the mean of the members' progress. Each is taken as that member last said it, plus what this member has moved since the moment it was measured (its status stamp), so an outage costs nothing (paired with when it arrived instead, a status held 0.8 s made the train's progress lag 64 mm). It is the mean, not one member's: wheels of different sizes still pull at each other, and the member that slips reads long while the one dragged reads short. Steering by the first member alone, two-robot trains with worst-case wheels (2 % off) ended runs 6–8 % short. The gyros' scale errors, of either sign, partly cancel as well.
- **By what is left, not by the clock.** Each member drives the planned speed, capped so the train can still brake to a stop at the end (it reckons with what the drives run on for 0.3 s). Within 1 mm (or the plan's `stop_tol_m`: the mission's own runs use 5 mm, as it plans every leg again from where the scans place it, and the last mm at creep speed cost ~0.3 s a run) or 0.2° it holds, and a hold brakes at once. It does not re-correct after that: a gyro's bias makes a train standing still look as if it is turning. Clock-driven plans ended turns 2° early or late and runs 5 % short whenever the train could not keep to the clock.
- **Watching.** A member stops the plan for everyone (it eases off over 0.3 s, then holds) when:
  - the train has not moved 5 mm or 1° for 1.5 s (runs) or 4 s (turns: a docked train takes up to 2 s to break free),
  - the member has moved 30 mm or 15° other than the train, the members' mean (it is dragged, or jammed),
  - the plan has taken three times as long as planned and 10 s more,
  - its camera sees its leader's tag 8 mm further than before the start (a dock coming apart),
  - another member stops,
  - or a member has said nothing for 1.5 s (its computer or battery gone).
- **The drive never waits for the camera.** Finding the leader's tag in a 1280×960 frame runs in its own thread: a callback that held up the 50 Hz tick past 0.5 s would let the driver time out, and that member would go limp in the middle of a move.

**What the simulation shows about docked trains** (MuJoCo; for the robot's design):
- **Turning on the spot is torque-limited.** The end members slide sideways. Three robots with worst-case motors (25 % gearbox friction, a 10.5 V battery) turn at 0.06–0.13 rad/s at full duty and take 1.2–2 s to break free. With nominal motors they manage 0.15 rad/s at 60–95 % duty. `run_plan` asks for 0.15 rad/s and gets whatever the train can do.
- **The docks carry turning loads.** Peak contact force at a dock:

  | Motion | Peak force |
  |---|---|
  | The dock skill's hard pull (duty 0.6, 1 s) | 13–16 N |
  | Straight runs | 1–12 N |
  | +90° turns | 23–48 N |
  | −90° turns (the chest–abdomen hook most) | 40–77 N |

  The hooks stay shut (≤ 0.7° open). Crossing a 1 mm tile lip gives single-step spikes (up to 2 kN in MuJoCo; the real value depends on the parts' stiffness).
- **Stick-slip.** On a floor with 1 mm lips a turning train sticks and then breaks free. Before the base fix below, it lurched at 1.4 rad/s for 0.2 s (commanded 0.07), bending 2.4° at a dock and drawing it 15.7 mm.
- **A turn is only as right as the gyros.** The members' mean scale error times the angle, plus their mean bias times the turn's time:
  - calibrated (a turn table leaves ±0.5 %, bias σ 0.05°/s): about 1° per 90°;
  - uncalibrated (the MPU-6050's ±3 %, 0.1°/s): up to 4–5°.

  Calibrate the gyro scale at bring-up. Re-estimating the bias whenever the robot stands still would cut the rest (not done yet).

Found on the way, in `mascot_base` (every skill runs on it) and the simulator:
- **Yaw-rate integral.** It outlived a stop (0.5–1 rad/s after a train's turn, different on each robot), so the next straight run started with each robot steering its own way: 27–31 mm short over 0.2 m with no stress at all. It is now reset when the robot holds still, and it no longer grows while the motors are saturated.
- **Wheel-speed integral.** It carried a move's effort into the hold after it: a train stopped against a jammed member kept pushing and crept on up to 5 mm. A hold now starts afresh. A moving wheel that runs well past its target (it has just broken free) drops the effort it built up. That is what ended the stick-slip lurch: 15.7 mm drawn became 3.3 mm.
- **Joint friction in MuJoCo.** Its default softness let a parked train creep 1–3 mm off a 1 mm floor seam in 12 s, even with its wheels jammed. It is now as stiff as the contacts (≤ 0.25 mm), so gearbox friction holds like a real gearbox.

```bash
ros2 run mascot_sim trials mascot_skills.train_trials:train3 --seeds 0:100 --workers 8 --camera --stall 1800 --out train3.jsonl
```

`train3` (HEAD–CHEST–ABDOMEN) and `train2` (HEAD–ABDOMEN) run +0.30 m, +90°, −0.20 m and −90° in random worlds with the path kept clear. They are judged on ground truth:
- each move done,
- runs within 3 % + 5 mm,
- turns within 2° beyond what the gyros explain (the members' mean scale error times the angle, their mean bias times the turn's time),
- at every moment no dock drawn beyond 5 mm and no hook forced open beyond 5°. A latched hook under the dock skill's hard pull stays within 5 mm; a turn takes up the latch's 3.3 mm play.

  The draw is measured at the dock itself: the dock points, 88 mm up, through each module's whole pose. A module tilting on a tile lip moves its floor-level origin against its neighbour's while the dock stays put: the bases' distance read 4.5 mm for a 3° tilt.

The fault trials each make one member (drawn per seed) fail in the first move:
- `deaf`: it hears nothing from the others.
- `late`: it hears everything 1.5 s late.
- `crash`: its agent dies 2 s into the move.
- `jam`: its wheels are locked.

They pass when the train stops as one and unharmed.

Results (2026-09-29, the final code; seeds 0–23 with three robots, 0–15 with two):
- **Nominal: 24/24 and 16/16.**

  | Measure | Median | Max |
  |---|---|---|
  | Run error | 1.2 mm | 4.2 mm |
  | Turn error | 0.4° | 1.2° |
  | Dock drawn | – | 1.0 mm |
  | Hook opening | – | 0.6° |

  A 90° turn takes about 14 s from the call, 1.5 s of it waiting for the start.
- **Worst: 18/24 and 12/16.** Every failure is a clean stop.
  - 8 are turns that stall on a 1 mm tile lip with worst-case motors. The stall watch stops them after 4 s; one stopped within 0.9° of its goal.
  - 2 are two-robot reverse runs that ended 16–30 mm short while both robots said they had arrived: most likely a skid caught on a lip and the wheels spun on (the rear skids' height is still open).
  - Docks drawn ≤ 1.1 mm, hooks ≤ 0.8°.
  - Runs within 9.4 mm, turns within 4.3° (the gyros' 3 % and 0.1°/s account for most of it).
- **Faults: 6/6 of each under nominal, 4/4 of each under worst.**
- **The final code (2026-10-02):** nominal 24/24 and 16/16 (runs within 4.6 mm, turns within 0.8°), worst 20/24 and 12/16 (every failure a turn stalled on a seam or creeping too slowly: a clean stop), faults 4/4 of each under both.
- **Again with the calibrated robots (2026-09-29):** nominal 24/24 and 16/16 (runs within 4.2 mm, turns within 0.8°), worst 18/24 and 13/16 (turns within 1.6°: the gyro's scale calibrated, its bias re-estimated at every standstill), faults 4/4 of each under both. The worst failures are the same physical ones: six three-robot turns stalled on seams, three two-robot runs 12–30 mm short with their wheels slipping (a skid on a seam lifting a wheel: see Dock).
  - `deaf`, `late`: nobody moved (≤ 0.2 mm); the plan was tried three times and given up in 4.6–10.6 s.
  - `crash`: the others stop 1.5 s after the silence.
  - `jam`: found by the divergence watch after about 33 mm of the train's travel.
  - Docks ≤ 1.1 mm, and all robots standing still a second later.

Not done yet:
- **Pushing into something.** A train that pushes into something slips its wheels while its odometry counts on: a train backing into a chair ended 25 mm short and every member said done, and so did the two-robot runs above. The path must be checked before a plan is sent, which belongs to sharing what the robots see (item 3); a slip detector (the floor seen by the camera, or the lidar) would catch the rest.
- **Lips and worst-case motors.** With worst-case motors, a three-robot train cannot always turn on the spot over a 1 mm lip. Stronger drives, lower lateral friction at the end robots' wheels, or turning before docking.
- **Only followers see their dock.** The first member cannot tell a stretched dock ahead of it.

### Load and unload

```bash
ros2 run mascot_skills load_server --ros-args -p robot:=head -p "mount_rpy_deg:=[0.3,-0.1,0.4]"   # on the front module
ros2 run mascot_skills unload_server --ros-args -p robot:=abdomen                                  # on the rear module
```

`LoadBox` (`/<front>/load_box`) takes one box into the train's passage; `Unload` (`/<rear>/unload`) leaves every box in it on the floor. Both move the train only by train plans. Nothing sees inside the passage, so both trust their moves (the user's decision: no sensor on the gates), and the moves are proven against the ground truth in the trials below.

**Load** (the train stands facing the box within about 1 m):
1. Rear gate closed, front gate open (90°: its edge meets a standing box 60 mm up, and the camera sees past it).
2. Look, standing still (the camera's tilt from the accelerometer), at the boxes of the goal's tier within 1.2 m, and keep to the one near the goal's position (the group nearest it when none is: after a turn the front module's odometry misses the swing). Line up `standoff_m` (0.35 m) in front of the box's near end: along its axis when it lies, straight at it when it stands. After every move the train stands and looks again: it turns about its middle, and the front module's odometry misses that swing (0.3 m after a three-robot turn). Within 12 mm across and 6° of its axis, or line up again. A correction that would take over 90° of turning, or a shift sideways at the standoff, backs up 0.25 m first (twice at most, and only while the box is near: further off it would leave the camera's range): from further back the same shift takes smaller turns (a box tipped 0.3 m ahead and lying 36° askew: 190° of turning on the spot, 113° from 0.35 m further back).
3. A standing box is tipped first: the train drives at it until the gate's edge is 80 mm past its face, backs off and looks. The box now lies, often askew, and the train lines up with it as it lies. A box that slid instead is lined up with again before the next push. Driven straight at a box standing 50° to the train, it fell diagonally and jammed in the passage's mouth under a gate that could not close.
4. Drive over it: its near end's distance + its length + 0.12 m, so the near end is behind the front gate, and close the gate. Loaded. `passage_used_mm` is this box's length: the caller adds its loads up.

A move that stalls or creeps too slowly short of its end (worst-case drives pushing a box or turning the train on the spot) is sent once more for what is left; a line-up stopped by the train's own watch is looked at and planned again, once. A run over 1.2 m is refused: the box is within about 1 m, so such a run comes from a wrong estimate. A run backwards first asks the rear module's lidar what stands behind; a run forwards while lining up (it ends `standoff_m` short of the box, so it should meet nothing) asks the front module's lidar the same (`nearest_ahead`, `ahead_m` 0.10): with less than the run + 0.10 m clear straight ahead it is refused and the skill ends `BLOCKED`. In 2D a box tipped over as a last resort had fallen askew by a table, the line-up took ten shuffles, each turned a little more, and one run met a table leg; with the look ahead it was refused three times and the mission went on without that box.

**Unload**:
1. With `gap_m` > 0, the rear lidar measures what stands straight behind the rear gate (the nearest return within 0.15 m of the train's axis and 1.2 m of the gate: the tower's face, also when it stands against a wall), and the train runs straight until the gate is `gap_m` from it (±20 mm). With the gates closed the boxes ride along, pushed by a gate. Nothing behind: it unloads where it stands and says so.
2. Both gates open; the train drives forward the passage + the longest box + 0.10 m (806 mm with three robots, 550 mm with two). The boxes stay where they lay and are left behind, clear of the rear gate's sweep.
3. Both gates close. `ejected` = the `count` the caller gave.

The boxes lie between `gap_m` and `gap_m` + the passage from the tower: after the train backs towards the tower they sit at the front gate (from `gap_m` + the passage − their lengths), after it drives forward at the rear gate.

```bash
ros2 run mascot_sim trials mascot_skills.load_trials:load3 --seeds 0:48 --workers 5 --camera --out load3.jsonl
ros2 run mascot_sim trials mascot_skills.load_trials:unload3 --seeds 0:48 --workers 6 --out unload3.jsonl
```

- `load3` / `load2`: a docked train and one box of a tier it can carry, 0.55–0.85 m ahead, up to 0.12 m aside, standing half the time, turned up to 60° from the train's way; the goal's position off by σ 50 mm. Passed: the box lies wholly inside the passage (between the gates' inner faces and its walls), both gates closed, docks ≤ 5 mm. Dangerous: loaded said when it is not.
- `unload3` / `unload2`: the boxes of a combination the train carries (1+1+1, 1+2, 3; two robots: 1+1, 2) at random places along the passage, the tower 0.3–0.9 m behind (inside the arena, nothing between), `gap_m` 0.3. Passed: every box lies wholly behind the rear gate, none dragged by the drive off (≤ 30 mm), both gates closed, docks ≤ 5 mm. Dangerous: unloaded said with a box still in the passage.

Results (2026-10-02, 48 worlds each, the final code):

| | nominal | calibrated worst |
|---|---|---|
| Load, three robots | 48/48 | 47/48 |
| Load, two robots | 48/48 | 48/48 |
| Unload, three robots | 48/48 | 48/48 |
| Unload, two robots | 48/48 | 46/48 |

- **No dangerous failure.** Every load on the first attempt under nominal, p50 58 s (max 120 s); the loaded box's far end at least 67 mm (three robots) and 35 mm (two) behind the front gate's inner face. Unloads p50 25–28 s; the boxes dragged at most 1.3 mm by the drive off and left 0.33–0.75 m from the tower; the tower read up to 24 mm nearer than it stands and never more than 2 mm further (the train stops a little further off).
- **The worst failures are clean stops:** a three-robot train with worst-case drives that could not turn even 1–5° on a seamed floor (the box then out of view: "never saw the box"), and two two-robot unloads stopped backing towards the tower when a member slipped on a seam (the divergence watch).

Found on the way (each a failing trial traced to its cause):
- **Dark faces** (see Perception): a box unseen, or one end on confirmed 0.25–0.6 m too far.
- **A far box taken for the near one.** After a push the tipped box was not in view, the look fell back to every sighting of that colour, and a box standing 3 m off became the target: a 3.87 m push (the divergence watch stopped it at 2.9 m). Looks now keep to 1.2 m and to the group nearest where the box was; every push starts lined up; runs over 1.2 m are refused.
- **A plan nobody had** and **a plan stopped at its start** (see Train): resent.
- **Big turns stall** with worst-case drives (a tipped box lying askew close ahead needed 80–113° turns): back up first, resend what is left of a stalled move, plan again after a clean stop.
- **The trial's tower** had been placed outside the arena (behind the wall the lidar saw), and `scan.candidates` could not see a tower standing against a wall; the skill now takes the nearest return straight behind.

## Real robot (Raspberry Pi 4, Ubuntu 22.04 Server)

### Provisioning (`software/ros2/pi`)

Fill in `pi/fleet.env` (the laptop's and the robots' addresses, the Wi-Fi networks) and `pi/wifi.env` (`WIFI1_PSK=...`,
`WIFI2_PSK=...`: git-ignored, never commit the passwords), then on each robot's Pi, from a
checkout of this repository:

```bash
software/ros2/pi/setup_pi.sh head          # chest, abdomen likewise; then reboot
software/ros2/pi/setup_pi.sh head --net    # only the network again (fleet.env changed: other addresses)
```

It installs apt ROS 2 Humble, `camera_ros`, CycloneDDS, `lgpio`, chrony and OpenCV with `cv2.aruco.ArucoDetector` (pip,
4.8-4.10: apt's 4.5.4 lacks it and the train agents' dock watch would stop at its first image). It builds the robot's
packages and `sllidar_ros2` in `~/mascot_ws`, and enables `mascot-robot.service`, which starts
`mascot_skills robot_mission.launch.py` at power-up. Three network settings matter:
- **Clock:** HEAD keeps the train's time with chrony; CHEST, ABDOMEN and the laptop follow it. A plan starts at one time
  on every robot's own clock, 0.5 s ahead, and the mission drops scans whose stamps look stale. The robots need no laptop.
- **DDS:** discovery goes by unicast among the four addresses (`pi/cyclonedds.xml.in`); phone hotspots often drop
  multicast between their clients.
- **Wi-Fi:** DHCP on the hotspot or the router, plus each machine's fixed address from `fleet.env` as a second address
  (172.20.10.10-13/28: an iPhone hotspot's own subnet, which cannot be changed; on a router or any other Wi-Fi the
  machines reach each other at these too). `setup_pi.sh` also sets the Wi-Fi country (`WIFI_COUNTRY`: 5 GHz channels)
  and turns the Pi's Wi-Fi power saving off (it holds replies back 100-300 ms). iPhone: name it in plain ASCII (the
  name is the network's), join the laptop first and keep the Personal Hotspot screen open while the robots join (an
  iPhone stops offering the hotspot to new devices when nothing is joined); "Maximize Compatibility" on = 2.4 GHz.

The mission runs on the robots: the map, the localization, the planner and every decision run on one robot's Pi
(`MISSION_ON`, HEAD by default, for every unit), never on the laptop. The laptop only watches and sends the operator's
Start and Stop. On the laptop, in the repository's conda environment: `software/ros2/pi/laptop.sh` once (chrony follows
HEAD's clock). Then `source software/ros2/pi/laptop.env` in every shell that runs preflight, RViz or the Start/Stop commands.

By hand (a single robot on the bench):

```bash
ros2 launch mascot_robot robot.launch.py robot:=head        # the hardware only: driver, C1 (through scan_adapter), camera
ros2 launch mascot_skills robot_mission.launch.py robot:=head   # the hardware and the robot's mission nodes
ls -l /dev/gpiochip0 /dev/ttyUSB0 /dev/i2c-1   # join the groups shown (usually dialout, i2c): sudo usermod -aG <group> $USER, log in again
# no /dev/i2c-1? add dtparam=i2c_arm=on to /boot/firmware/config.txt and reboot; `sudo i2cdetect -y 1` must show 68
```

- The namespaces keep the three robots apart.
- `robot.launch.py` starts `robot_driver`, `sllidar_node` (C1, 460800 baud, `lidar_port:=/dev/ttyUSB0`, publishing `scan_raw`), `scan_adapter` and `camera_ros` (`camera:=false` to skip), all in the robot's namespace.
- `scan_adapter` gives `/<robot>/scan` the simulator's layout: 500 ranges from −π, counter-clockwise from `base_link` x, the C1's zero turned by the calibrated `laser_yaw_deg`. The mission reads ranges by index; sllidar's own layout (from π−359°, the device's 0° at +180°) would misplace every return.
- `robot_mission.launch.py` adds the nodes the simulated missions start for that robot: every robot's `train_agent`, HEAD's `objects` and `load_server`, and ABDOMEN's `unload_server` (`m2:=true`: `objects` and `dock_server` on CHEST and ABDOMEN too). On the mission robot (`mission_on:=head`, with `boxes:=<n>`) it also starts the mission. They get the robot's calibration from `mascot_robot/config/calibration/<robot>.yaml`.
- `gpio:=fake lidar:=false camera:=false` runs either launch on a PC without hardware.
- Each robot says **READY** (latched `/<robot>/ready`, LED green) once its gyro's bias is taken (stand still 1 s). At READY it drives its gate and hook closed and holds them, as the simulator does from the start: a docked train's hooks must hold while it turns. Keep hands clear. Nothing moves until a plan comes.

### Bring-up calibration (`mascot_robot/config/robot.yaml`)

Do this once per robot, with the wheels off the ground.

1. **Wheel direction.** Run `ros2 topic pub -r 10 /head/wheel_duty std_msgs/Float64MultiArray "{data: [0.3, 0.0]}"`. The left wheel must roll forward, and `wheel_left_joint` in `joint_states` must increase. If the wheel turns backwards, set `left.motor_invert`. If the angle decreases, set `left.encoder_invert`. Repeat for the right wheel.
2. **Encoder counts.** Turn a wheel exactly 10 times by hand. `wheel_*_joint` must change by 20π: 1050 counts a turn (Waveshare: 7 PPR × 150:1); set `encoder_counts_per_rev` if not. The kernel decodes the encoders (`config.txt`: one `rotary-encoder` overlay per wheel, written by `setup_pi.sh`; the driver stops with a message when it finds none). Then at full speed: tape a mark on the tyre and run `ros2 run mascot_robot encoder_check --ros-args -p robot:=head -p wheel:=left` (then `right`). It drives the wheel 20 turns by its count and back, the last turn slowly; after each run the mark must point where it started, give or take the overshoot it prints. A mark further on means counts lost at speed.
3. **Servos.** The pulses come from the PWM hardware on GPIO 12 and 13 (`pwm-2chan`; `mascot-pwm.service` exports the channels at boot; the analogue audio, which shares the block, is off). Before mounting the horn, find the pulse widths for gate closed/open and hook locked/open. Enter them as `gate.pulse_*_us` and `hook.pulse_*_us`. Servos get no pulse until their first command, so start-up never moves them.
4. **IMU.** Leave the robot still for the first second after start-up (gyro bias). Turn it by hand to the left: `angular_velocity.z` in `/head/imu` must be positive. If it is negative, the board is mounted rotated; fix the mount so the X arrow points forward.
5. **Lidar zero.** Put an object straight ahead. Set `laser_yaw_deg` in `config/calibration/<robot>.yaml` so that it appears at angle 0 in `/head/scan` (`scan_adapter` turns the scan; the driver's own `laser_yaw_deg` and Unload's stay 0).

6. **Hook potentiometer** (HEAD and CHEST). A wire from the hook servo's pot wiper, and the servo's supply at its connector, each through a 10k/10k divider to an ADS1115 (I2C bus 1, 0x48, beside the IMU; AIN0 wiper, AIN1 supply). The angle is the wiper over the supply: a servo pushing at stall pulls its supply down, and read against the ADC's own reference that would move the angle by degrees. With nothing docked, command the hook to 0 and read `hook/pot_raw`; enter it as `hook.pot_at_locked`. Command 75 and enter `hook.pot_at_open`. Then check it against the dock skill's bound (`hook_bound_deg`, 2.6°): at 0°, and with the claw held at a known angle (a printed 5° and 10° wedge under it, the servo commanded to 0 so it pushes at stall), `hook/measured` must read within 2.6° of the truth. A robot outside it cannot be trusted to say latched: fix its wiring first.

Then, with the robot on its wheels and its robot.yaml still without calibration values:

7. **Gyro scale** (`ros2 run mascot_skills calibrate --ros-args -p robot:=head -p what:=gyro`). Stand the robot in a room with some shape within the lidar's reach, nothing moving. It stands still, takes a scan, turns twice round by the gyro, stands still and takes another. Matching the scans gives how far it really turned, and it does the same the other way round, which cancels the bias. It refuses when gyro readings went missing, the robot was not still, a match was poor, or the two ways disagree by more than 0.5 %. Enter the `gyro_scale` it prints. The MPU-6050 is up to ±3 % off: 2.7° per 90° turn. It also prints `imu_rest_deg`, the accelerometer's pitch and roll standing still, which the `objects` node takes as a parameter: the camera's tilt is measured against it, so calibrate on a flat floor (simulated: 0.821° against the true 0.818°).
8. **Wheel size** (`... -p what:=wheels`) on a flat floor without seams. It creeps 20 mm forward to take up the gearbox play and stops. Mark the floor at a point of the robot within 10 s. It then runs 1 m by the wheels' nominal size, speeding up and braking gently: wheels that spin or skid do not measure the floor. Measure how far the mark point went and publish it: `ros2 topic pub --once /head/calibrate/measured_m std_msgs/msg/Float64 "{data: 0.987}"`. The two wheels' ratio comes from the run itself (both covered the same ground, less the little it turned). Enter `wheel_radius_left` and `wheel_radius_right`.

   Simulated (`mascot_skills.trials:calibrate_gyro`, `calibrate_wheels`, 48 worlds each, uncalibrated robots, 12 at once): gyro scale off by p50 0.02 %, at most 0.10 % (worst) / 0.06 % (nominal); wheel size off by p50 0.12 %, at most 0.34 % (worst) / 0.36 % (nominal), mostly the ±2 mm of a tape read by hand. The calibrated worst profile allows ±0.5 % for both: temperature, wear and load come on top.

The gyro's bias is re-estimated whenever the robot stands still (`RobotIO`: after 0.5 s, each 1 s window whose halves agree moves it by at most 0.1 °/s). An MPU-6050's bias drifts as it warms up after power-on, and a heading that drifts while the robot stands still would carry into every turn.

Put the values from steps 5 and 7–10 into the robot's own `mascot_robot/config/calibration/<robot>.yaml`: `gyro_scale`, `wheel_radius_*`, `imu_rest_deg`, `laser_yaw_deg`, `mount_rpy_deg` and `camera_info_url`. The launches pass each node the values it uses.

9. **Camera intrinsics.** With a printed checkerboard, on the laptop:
   `ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 image:=/head/camera/image_raw camera:=/head/camera`.
   Save the result. Copy its `ost.yaml` onto the robot and set `camera_info_url: file:///home/<user>/calibration/head_camera.yaml`.
   The box detector, the dock and the mount below all need it.
10. **Camera mount** (`... calibrate ... -p what:=camera`). Stand the robot on a flat floor. Lay an AprilTag 36h11 flat 0.3–0.6 m ahead in view (`floor_tag`: its id, `floor_tag_m`: its black square's side). It gives the roll and pitch. For CHEST and ABDOMEN, then dock it behind its leader and run again with `-p leader:=head` (or `chest`) and the roll and pitch from the first run (`-p roll_deg:=... -p pitch_deg:=...`). The leader's rear tag 150 mm ahead gives the yaw; HEAD's yaw stays 0. Enter `mount_rpy_deg`. The simulated missions assume a mount known to 0.3°. The arithmetic (`tags.floor_tilt`, `tags.docked_yaw`) recovers a known mount to 0.05° from projected tags (`mascot_perception/test/test_mount_calibration.py`); it has not run on a camera yet.

### A mission on the robots

1. Once per room, in every robot's `/etc/mascot/robot.env`: `BOXES=<n>` (the boxes in the room, known in advance), `M2=false` (or `true` for M2), `MISSION_ON=head`.
2. Each robot powered on the floor where the mission starts, docked HEAD-CHEST-ABDOMEN: its service starts its nodes and it says READY. The mission robot's mission node waits for the operator's Start.
3. On the laptop: `ros2 run mascot_mission preflight`. It only reads, and must say OK. Robot by robot, it checks:
   - scan at 10 Hz in the simulator's layout
   - camera at 10 Hz in rgb8 or bgr8, with intrinsics
   - odometry, IMU, READY and the hook
   - each robot's clock against the laptop's, within 0.1 s
   - the train agents, the LoadBox and Unload actions, and the mission node
4. **Start:** `ros2 topic pub --once /mission/start std_msgs/msg/Empty {}`. The mission runs on the robots from here; the laptop may go. Its end state goes to `~/mascot_missions` on the mission robot.
5. **Stop:** `ros2 topic pub --once /train/stop std_msgs/msg/Empty {}`. It halts the train at once and ends the mission (no decision after it). The train agents abort the running plan and refuse every plan until `ros2 topic pub --once /train/resume std_msgs/msg/Empty {}`. A new mission is a restart of the mission robot's service. A LoadBox or Unload under way ends when its next motion is refused; Dock (M2) drives its own approach and is not stopped by this. Stopping `mascot-robot.service` stops everything on a robot: the driver's 0.5 s command timeout stops the wheels.

Images may be rgb8 (the simulator) or bgr8 (`camera_ros`'s `RGB888`): `mascot_base.ros_io.rgb_of` reads both, and rows padded to `step`.

Not built yet: the laptop's operator view (each camera live, the map and the robots' poses, self-check, auto/manual), manual driving, resuming a mission after a stop (a mission ledger), and decisions split across units (today one robot decides for every unit, M2 included). Today a mission starts afresh from where the robots stand.

## What has been verified

2026-09-27, in the repository's conda environment (RoboStack ROS 2 Humble, Python 3.12, numpy 2.5, MuJoCo 3.14, RTX 4090 with `MUJOCO_GL=egl`):
- Build, launch and the topics above. Camera 1280×960 at 10 Hz (1.0 ms per rendered frame), lidar 10 Hz.
- `cmd_vel` 0.2 m/s → wheel odometry within 0.6 % of ground truth (after the rocker contact fix in `simulation/README.md`; before it, 20 % over on the μ 0.6 `search` world). Gate to 90°.
- Unit tests: `python -m pytest src/mascot_base/test src/mascot_robot/test` (13 passed, including the MPU-6050 register scaling, the gyro yaw-rate loop, and the check that the geometry here and in the simulator (camera, lidar position and tilt, IMU, wheels, the four skid tips) matches the CAD).
- The stored static, drive and dock results reproduce byte-identically in this environment (before the rocker fix).

2026-09-27, with Ubuntu 22.04's apt ROS 2 Humble and Python 3.10 (the robots' software):
- `mascot_base` and `mascot_robot` build; unit tests pass (the simulator geometry check is skipped: no MuJoCo there).
- The robot driver in `gpio:=fake` mode: all topics; commanded 1 rad/s reads 1.001 rad/s on the IMU.

`cmd_vel` tracking through the bridge (single robots, 3 s per command): speed and yaw rate within 1 % of the command, 90 % reached in 0.04–0.18 s, odometry heading within 0.8° of the truth. A docked train turns on the spot only as fast as its motors can drag its end members sideways: see Train below (with gearbox friction modelled as it holds on real gearboxes, 2026-09-29; the earlier "0.49 of 0.5 rad/s" came from MuJoCo's soft default joint friction).

Fixed in the CAD (R36G): the R36F skids were diagonal (front right, rear left) and a single robot pulled to the left on its wheel encoders alone (9° over 1.2 m at 0.4 m/s). With four symmetric skids it drives straight without the gyro (within ±0.2° over 0.75 m). The gyro loop stays: a docked train's wheels slide sideways when it turns.

Fixed: the bridge samples the IMU between control steps, so `imu` is 100 Hz as on the robot (measured 99.99 Hz; scan 10 Hz, odometry 50 Hz).

Earlier (RoboStack Humble, Python 3.11): 1 rad/s for 2 s → 113° (odometry 111°); lidar sees a box 1 m ahead at 0.97 m; tag IDs decoded from the camera image; `/sim/reset`; adding the sensors does not change the physics.

2026-10-11, on a PC: `robot_mission.launch.py` for HEAD and ABDOMEN with `gpio:=fake lidar:=false camera:=false` starts every node. The drivers say READY with gate and hook held, and preflight reads their odometry (53 Hz), IMU (100 Hz), READY and clock. Unit tests cover `scan_adapter` on sllidar's layout, `rgb_of` on rgb8, bgr8 and padded rows, the operator's stop, READY, and the camera-mount arithmetic.

2026-10-12, on a PC: with `boxes:=2`, HEAD's launch also starts the mission, which waits for `/mission/start`, says "started by the operator" on it, and exits within 0.3 s of a SIGTERM (systemd's stop) before and after the start. A unit test ends a 2D mission at the operator's Stop before its next decision.

Not verified:
- Real hardware:
    - `lgpio` timing and the MPU-6050 over I2C.
    - The encoders at 0.25 m/s: the B level is read when the callback runs, not at the edge.
    - `sllidar_ros2` with the C1: check `/head/scan_raw`'s angle_min and increment against `scan_adapter`'s assumption.
    - `camera_ros` with the B0176 (libcamera on Ubuntu may need the Raspberry Pi fork), its `FrameDurationLimits` and `camera_info_url` parameters, and that `RGB888` arrives as bgr8.
    - `pi/setup_pi.sh` on a Pi, chrony, and CycloneDDS's unicast discovery over the hotspot.
    - The box detector's speed on a Pi 4 (at `detect_scale` 0.5, estimated 0.14-0.22 s a frame).
    - The mission's compute on HEAD's Pi 4, next to HEAD's `objects` and `load_server`: a decision takes 1.2-1.4 s on one Ryzen 7 5800X core (2D world, 85 % of it `plan.search`); a Pi 4 core is roughly 5-8x slower, which would make missions 17-36 % longer (49 decisions a mission in MuJoCo). Measure it first with the 2D mission on a Pi (no robot needed). Contention: `MISSION_ON=chest` (CHEST runs the fewest nodes in M1).
