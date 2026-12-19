# CAD (revision R36J)

**Current assembly review (R4, 2026-11-07):** [R4 = R3 made easy to assemble and robust](prototypes/easy-assembly-r4/README.md) (no nut pushed into a narrow gap: motor caps bolted from below, columns hung from the roof, one press-fit M2.5 nut pocket; LEGO-peg servo seats; two-piece gates held by the roof; bed-face lead-ins), with its [14-piece fit-trial pack](../print/assembly-trials-r4/README.md) and [six print plates](../print/r4-plates/). `source/build_assembly_r4.py` builds and checks all 24 prints (about 20 min). Earlier: [R3](prototypes/easy-assembly-r3/README.md), [R2](prototypes/easy-assembly-r2/README.md), [remaining hardware and supplied servo accessories](../parts/Assembly-Next-Actions-KO.md). Physical fit, clamping, strength and operation are not yet qualified. The production R36J master below remains unchanged.

**Earlier camera-tape candidate:** [24 printed solids](prototypes/arrival-fit-tape-camera/README.md) and [six matching print plates](../print/arrival-fit-tape-camera/README.md). These precede the current column direction and integrated gates. [Lightweight cargo and landmark candidates](prototypes/lightweight-scene-props/README.md) keep the existing software dimensions and colours. The earlier full hardware assembly below is a pinned context; its camera screw references do not apply to the tape choice.

**2026-11-05 physical-fit hold:** the user reports that the motor bracket cannot be fastened on HEAD/CHEST/ABDOMEN. The printed-cap CAD bores align, but the bundled bracket, actual motor envelope and clamping remain unqualified. See the [arrival fit review and measurement requests](../parts/Arrival-Fit-Review-KO.md) and [six-mount nominal audit](verification/motor-mount-interface.json). The current STEP and print files are unchanged and are not a final manufacturing release.

**2026-11-06 supplier review:** the white part is confirmed as the bundled OEM motor bracket. FIT0064 is confirmed male–female by supplier images and the user’s received parts, while this CAD assumes female–female. The user also reports mixed Pi 4/Pi 5 boards; this CAD contains only Pi 4 references. The exact KS0170 board also differs from the generic GY-521 envelope. See [verified dimensions, bundled contents and missing inputs](../parts/Supplier-Fit-Review-KO.md) before revising the geometry.

**Arrival-fit candidate:** [18 revised printed parts and combined assembly](prototypes/arrival-fit-candidate/README.md), [24-part print layouts](../print/arrival-fit-candidate/README.md), and a [six-part fit-trial pack](../print/arrival-fit-trials/README.md) are available separately from this baseline. Changes cover the motor can clamps/rails, male–female column joints, C1 screw mounts, and Pi4/Pi5 layout references. Nominal geometry checks do not qualify physical fit or operation. Printer/cooler identification is not a prerequisite for these CAD revisions.

R36J = R36B + a GY-521 IMU on each robot's roof (R36C) + the docking camera tilted 17° down instead of 20° (R36D) + changes so the parts print without supports (R36E): each folding gate is split into a flat flap and a hinge joined by four M3×8 countersunk screws, the rails no longer stand proud of their passage walls, and the roof has no lip below its underside + fixes from the fit and clearance checks (R36F): walls, funnel and gate flaps end 7 mm above the floor, rocker skids, a wider docking slot, a hook claw with more clearance and a lead-in, looser gate journals, and an ABDOMEN gate cross bolt that can be fitted + symmetric skids (R36G): each rocker skid is mirrored to the other rail, so every robot stands on four (x 40 and 110 on both sides) and no longer pulls to one side + a wider docking entry (R36H): 20 mm ahead of each docking slot, so a follower up to 6 mm off the axis still docks + a level lidar (R36I): the C1 sits on a wedge plate tilted back 0.82°, so its scan plane is level while the robot leans on its front skids + the fewest kinds of fastener (R36J): 16 kinds instead of 24 (no washers except where they space a turning part, printed roof bosses instead of the Pi spacers and lidar standoffs, every M3 nut thin, one M2.5×12 bolt everywhere). 24 printed parts.

| File | What it is |
|---|---|
| `MASCOT.step.gz` | The full assembly of all three robots, docked, as one STEP (gzip). 371 named parts. The revision and SHA-256 are in `model-index.json`. Unzip it or run `source/unpack_step.py` |
| `model-index.json` | Every part in the STEP: `kind`, `role`, `module`, bounds, volume and a note. Also records the STEP SHA-256 |
| `print-manifest.json` | The 24 printed parts, their STL files and hashes |
| `stl/` | One STL per printed part, in mm, placed at the origin. Print orientation is set in the 3MF plates in [`../print`](../print/README.md) |
| `viewer/index.html` | Browser 3D viewer: hide or show parts, sweep the gates and hooks, 2-robot view. Open the file directly |
| `verification/` | Audit results, each tied to the STEP hash |
| `source/` | Scripts (see below) |

## Frame and naming

- Units are mm. The robots are docked along x: HEAD at x 0, CHEST at x 150, ABDOMEN at x 300. The front of the train is −x, and +z is up.
- Part names start with the module: `HEAD_`, `CHEST_`, `ABDOMEN_`.
- `kind` in `model-index.json`:
    - `PRINT`: a printed part.
    - `OEM_CAD`, `SUPPLIER_CAD`: the manufacturer's geometry.
    - `SUPPLIER_ENVELOPE`, `REFERENCE`: a measured or datasheet outer envelope.
    - `HARDWARE_REF`: screws, nuts, washers and standoffs.
    - `RESERVE`: space kept free for cables and connectors.

## Checks (`verification/`)

| File | Check |
|---|---|
| `static-interference.json` | No two solids overlap in the 3-robot assembly (102,378 pairs) |
| `two-module-interference.json` | HEAD + ABDOMEN docked directly (the 2-robot train) |
| `hook-motion.json`, `gate-motion.json` | Hooks and gates swept in 1° steps without collision |
| `connector-keepouts.json` | Reserved connector and cable spaces stay empty |
| `service-paths.json`, `tool-access.json`, `structure-tool-access.json`, `roof-lift.json` (+ `roof-lift-progress.json`) | Battery, boards and C1 can be removed; screwdrivers and hex keys reach every fastener; the roof lifts off with its columns |
| `flat-gate-stop.json` | Head gate stops at 90° |
| `cargo-passage.json` | 72 box cases through the passage. The 23 failures are intended counter-examples |
| `camera-docking.json`, `camera-cargo.json`, `lidar-rays.json` | Docking tag visible to the camera at every gap, camera view of a box top, lidar field of view in 1° rays (measured) |
| `floor-clearance.json`, `wall-bearing-and-keys.json` | Ground clearance (walls, funnel and flaps end at z 7; only the rocker skids go lower, to z 0.5), wall contacts and locating keys |
| `clearance.json` | Smallest gap between parts that must not touch: gates and hooks over their range, the docked train, and every close pair in each robot (under 0.3 mm is listed, since a print can close it). Also how far short of home the follower can stop and still be caught by the closing hook |
| `stl-integrity.json` | Every STL is closed, consistently oriented and one part |
| `mass-budget.json` | Mass, centre of gravity and wheel/skid loads per robot. Also the simulation's mass input |
| `requirements.json` | Key numbers: part and servo counts, overall size, box height the lidar needs, push height and the friction needed to tip a box |

These are nominal geometry checks. They do not cover strength, print tolerance or electrical tests.

## Scripts (`source/`)

Run them from the repository root, in this order. Every script checks the STEP hash first.

| Script | Does |
|---|---|
| `unpack_step.py` | Unzips the STEP and writes one BREP per part to `cache/` (git-ignored). Checks each part's volume and bounds against `model-index.json`. **Run this first** |
| `audit_r36.py` | Static interference, hook/gate motion, keep-outs, service paths, cargo, camera and lidar rays (about 12 min) |
| `audit_split_chassis.py` | Column tool paths, roof lift, gate stop, wall contacts |
| `audit_tools.py`, `audit_dock2.py`, `audit_stl.py` | Tool access, 2-robot interference, STL integrity |
| `audit_clearance.py` | Clearances a print can close (`verification/clearance.json`) |
| `mass_budget.py` | Writes `verification/mass-budget.json` |
| `export_prints.py` | Re-exports the 24 STLs from the cache and rewrites `print-manifest.json`. See the note below |
| `tessellate_step_mesh.py`, `build_viewer.py` | Rebuild `viewer/` (settings in `viewer_config.json`) |
| `add_imu.py` | Adds (or re-places) the IMU board and header reserve on each robot and writes a new STEP and index. This is how R36C was made from R36B |
| `tilt_camera.py` | Turns the camera plate of each `upper_base` and the camera with its screws 3° about the optical datum (8, 34, 80), from 20° to 17° down. This is how R36D was made from R36C |
| `support_free.py` | Splits each gate into flap + hinge (with a full-width spine that is also the closed-side stop against the roof), cuts the rails back to their passage walls and the roof lip back to the roof underside, and opens the assembly paths the part-by-part check in `print/source/build_assembly.py` found closed (pivot bore, horn-bolt heads, HEAD stop-arm slot, HEAD cross-bolt heads, motor-driver nut slots). This is how R36E was made from R36D |
| `fastener_set.py` | Cuts the fastener kinds from 24 to 16 (370 → 258 pieces): drops every washer that does not space a turning part (the bolt head or nut moves onto its seat; under the upper column bolts the roof counterbore floor rises 0.5 mm instead, and the gate-mount M4 holes are deepened), makes every M3 nut thin (DIN 439) and the catch bolt M3×12, prints bosses on the roof for the Pi (in place of the 6 mm spacers) and the lidar top plate (in place of the L5 standoffs, with hex nut pockets under the roof and the plate seats raised to z 76), and uses the Pi's M2.5×12 for the MDD3A and the lidar plate. This is how R36J was made from R36I |
| `level_lidar.py` | Makes each lidar top plate a wedge (top falling 0.82° to the rear about the C1 centre, screw seats kept at z 75) and turns the C1 with it, so the scan plane is level while the robot stands on its front skids. Writes `lidar_datum` and `lidar_tilt_deg` to the index. This is how R36I was made from R36H |
| `socket_entry.py` | Adds a collar with a 20 × 17.7 mm entry in front of each docking slot (CHEST, ABDOMEN front); the 8.8 × 13 mm slot is unchanged. This is how R36H was made from R36G |
| `symmetric_skids.py` | Adds the mirror image of each rocker skid (x 40 on the R rail, x 110 on the L rail), so each robot has four. With the R36F diagonal pair a robot pulled to the left in simulation (9° over 1.2 m at 0.4 m/s); with four it goes straight. This is how R36G was made from R36F |
| `field_fit.py` | Fixes from the fit and clearance checks: cuts the rails, funnel and flaps back to z 7 and replaces the skid cones with R15 rockers, widens the docking slot to 8.8 mm, gives the hook claw R28.1 with a 1.2 mm lead-in and a Ø5.5 bore, loosens the gate journals and thrust collars, and turns the ABDOMEN gate cross bolts round so they go in from behind. This is how R36F was made from R36E |
| `cadlib.py`, `step_io.py` | Shared geometry helpers, STEP writer and reader |

**Note on `export_prints.py`:** OCP 8.0.1 sometimes writes a triangle with a repeated vertex, which leaves the STL open; the script drops those, and `audit_stl.py` checks that every STL is closed. Re-exporting parts that did not change can still give a slightly different mesh than the shipped STL; restore those with git to keep the hashes.

## Changing the design

To change the geometry, write a revision script like `add_imu.py`:
1. Read the parts from `cache/`.
2. Change or add shapes with `cadlib.py`.
3. Write the STEP with `cadlib.export_step` and update `model-index.json`.

Then run `unpack_step.py`, the audits, `mass_budget.py`, the viewer, the print layouts (if printed parts changed) and the simulation export (`simulation/source/export_sim_assets.py`). There is no Fusion 360 source file; the STEP is the master.
