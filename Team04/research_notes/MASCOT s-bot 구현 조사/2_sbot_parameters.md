# s-bot parameters from the primary literature

Date of this check: 2026-11-19. Every value below was read in a PDF that is saved in `sources/`. No value is from memory.

## 0. How to read this report

Verification tags

- **[PDF]** read in the text of the PDF saved in `sources/` (file named in section (d)).
- **[PDF, image]** the value sits in a table or equation that the publisher stored as an image. I rendered the page and read the image.
- **[PDF, plot]** read off a box plot or bar chart. Approximate, about ±5 % of the axis range.
- **[derived]** my own arithmetic on quoted values. Not a statement of the authors.
- **[NOT FOUND]** searched in the named papers and absent.

Page numbers are the printed journal or proceedings pages when the saved PDF carries them. Three saved PDFs are authors' copies without printed page numbers (Mondada 2003 IROS, Mondada 2004 IAS-8, Mondada 2005 ECAL). For these I give the PDF page and, in brackets, the proceedings page that follows from the published page range if the copy is paginated one to one. That bracketed page was not checked against the print.

How much of each paper was read

- Read from the first to the last page of the body: Gross et al. ICRA 2006 (object transport); Mondada et al. IROS 2003; Mondada et al. IAS-8 2004; Mondada et al. ECAL 2005; Mondada et al. RAM 2005 (authors' manuscript in full, then pp. 23-27 of the journal PDF for wording and pages).
- Read except the introduction and the survey of other robots: Gross et al. T-RO 2006 (p. 1117 to the end); Nouyan et al. TEVC 2009 (p. 696, then Sections III to VI; Section II not read); O'Grady et al. AURO 2010 (Sections 3 to 10.2); O'Grady et al. "Swarm-bots to the Rescue" (platform, controller and results).
- Read in the passages that carry hardware or results, and searched by keyword elsewhere: Gross, Mondada, Dorigo ICRA 2006 (six pre-attached; Sections III to VI); Mondada et al. AURO 2004 (opening of Section 2, the s-bot paragraphs of 2.1, 2.2.2, 2.3.2, Section 3, 5.1); Tuci et al. TAAS 2006 (Section 3, parts of 4.1 and 4.3); Baldassarre et al. SMC-B 2007 (robot model, controller, Section V-A to V-C, Tables I and II); Nouyan, Campo, Dorigo Swarm Intelligence 2008 (Section 3); Trianni, Nolfi, Dorigo RAS 2006 (Section 2.1); Dorigo et al. AURO 2004 (two passages on method); Gross and Dorigo Adaptive Behavior 2008 and IJBIC 2009 (task, robot model, scalability, discussion).
- Searched only (keyword and regular-expression search over the extracted text): Nouyan et al. IAS-9 2006; the PhD theses of Gross, Nouyan, O'Grady, Christensen, Trianni, Ampatzis, Labella; O'Grady et al. IROS 2007 and ECAL 2005; Gross et al. AMiRE 2005; Gross and Dorigo Proc. IEEE 2008; Dorigo et al. 2006 book chapter; Campo et al. 2006 report; three EPFL reports of 2002.

## 1. Corrections to the values found earlier

| Earlier value | Result of the check |
|---|---|
| Free driving 232 cm in 15 s, about 0.155 m/s, ICRA 2006 p. 2561 | **Confirmed, with one correction of meaning.** "The distance an s-bot can cover on ground G0 or G1 during the time period of 15 s is about 232 cm. In this case, the maximum speed of the traction system is chosen as for the transport controller (Mmax)." (p. 2561) [PDF]. So 15.5 cm/s is the speed at the setting the transport controller uses, **not** the hardware maximum. The hardware maximum is 30 cm/s (row B1). |
| 813 g object, one s-bot "nearly incapable of moving" it, 2 to 3 move it | **Confirmed, with a condition.** It holds on ground G0 only (object friction 0.46, robot 0.57 to 0.58). On ground G1 (robot friction 1.30 to 1.80): "Due to the better grip the traction system has on ground G1, a single s-bot itself is already capable of transporting the object." (p. 2561) [PDF]. |
| "Six pre-attached robots transport at about 55 % of free speed" | **Wrong attribution, corrected.** The 55 % belongs to six s-bots that **self-assembled** around a **2310 g** object: "the average transport speed was 8.20 cm s−1, which is about 55% of the maximum speed of a single s-bot moving without any load." Gross, Tuci, Dorigo, Bonani, Mondada, ICRA 2006, p. 2563 [PDF]; the same sentence is in Tuci et al., TAAS 2006, p. 132 [PDF]. The paper on six **pre-attached** robots (ICRA 2006, pp. 1317-1323) gives no such sentence; its numbers are in rows F5 to F8. |
| One s-bot gripping the prey: 160/160, 22.6 s from 25 cm, 34.9 s from 50 cm, T-RO p. 1122 | **Confirmed** (p. 1122) [PDF]. Distances are centre to centre; the prey ring has a diameter of 20 cm. |
| In groups 199 connections succeeded, 5 failed (pp. 1124, 1126) | **Confirmed on p. 1124** [PDF]. Page 1126 holds a different result (16 s-bots, 190 of 192). |
| Retry after a failed grasp after 18 control cycles, about 3 s (Sec. IV-C) | **Confirmed**, p. 1121, Section IV-C.3 [PDF]. It is a lock-out, not a measured reopening time (row D2). |
| Red prey perceived at 70 to 90 cm, Nouyan 2009 p. 699 | **Confirmed** (p. 699) [PDF]. It is an upper limit ("up to"), and other colours reach only 35 to 60 cm. |
| Prey 800 g needs two or more s-bots (C1) | **Confirmed.** Mass on p. 699, constraint C1 on p. 696 [PDF]. |

## (a) Master table

### A. Body and hardware

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| A1 | Diameter | 116 mm main body (design); 120 mm; 12 cm | "The diameter of the main body is 116 mm." / "The diameter of the robot is 120 mm." / "the s-bot fits into a cylinder of diameter 12 cm and of height 12 cm" (arms and pillar unmounted) | Mondada 2004 AURO p. 195 (Fig. 1) / Mondada 2005 RAM p. 23 (Fig. 3) / Gross 2006 T-RO p. 1118 | [PDF] |
| A2 | Height | 19 cm total; 12 cm without arms and camera pillar; body 100 mm | "The total height is 19 cm." / "Diameter of the main body 116mm, 100mm in height" | T-RO p. 1118 / Tuci 2006 TAAS p. 124 (Fig. 4 list) | [PDF] |
| A3 | Mass | 660 g (prototype, also RAM 2005); about 700 g (2006 onward) | "The prototype, which includes most of the electronics, weights only 660 grams. ... We should therefore not exceed 750 grams" / "relatively light robots (660 g) that can be lifted by other robots" / "The weight of an s-bot is approximately 700 g." | Mondada 2003 IROS PDF p. 5 [p. 1630] / RAM p. 23 / T-RO p. 1118 | [PDF] |
| A4 | Degrees of freedom | 9, all rotational: 2 treels, 1 turret, 1 rigid gripper grasp, 1 rigid gripper elevation, 3 flexible arm, 1 flexible gripper | "The s-bot has nine DOFs, all of which are rotational" (list follows) | T-RO p. 1118; also RAM p. 23 | [PDF] |
| A5 | Flexible arm in experiments | Not used, often not mounted | "three DOFs for controlling the position of the flexible arm (not exploited in this experiment)" / "the arm was not mounted when running the experiments presented in this paper" / Nouyan 2009 lists "five degrees of freedom" | T-RO p. 1118 / Gross, Mondada, Dorigo ICRA 2006 p. 1318 / TEVC p. 698 | [PDF] |
| A6 | Drive | Differential "treels": each side one track plus one wheel on one motor | "Wheel and track on the same side are driven by the same motor, building a differential drive system controlled by two motors." | Mondada 2004 AURO p. 197 | [PDF] |
| A7 | Motors | Ø15 x 16 mm, 0.5 W | "high-efficiency miniature motors (Ø15x16mm, 0.5W)" | IROS 2003 PDF p. 5 [p. 1630] | [PDF] |
| A8 | Turret rotation range | ±180° | "the turret can only rotate ±180◦ with respect to the chassis, as in the real s-bot" | Baldassarre 2007 SMC-B p. 226 | [PDF] |
| A9 | Turret rotation speed | Real robot: [NOT FOUND]. Simulation model: 2 rad/s | "The angular speed is 2 rad/s." (simulated s-bot) | T-RO p. 1119 | [PDF] |
| A10 | Rigid gripper closing force | 15 N (14.72 N) | "The force available to close the rigid gripper of our prototype is 15N." / "The force of the rigid gripper is 14.72 N" | Mondada 2004 IAS-8 PDF p. 3 [p. 55]; T-RO p. 1118 / TAAS p. 124 | [PDF] |
| A11 | Rigid gripper mechanism | Cable pulled by a worm-gear "tractor"; opening by a spring | "The tractor is composed of a slider pulling the cable and slipping over a worm gear with a path of 0.3mm. The worm gear is driven by a motor and three gears with a total reduction of 16. That makes an advance of 0.01875mm/rev for the slider. ... The opening of the gripper is ensured by a helicoidal spring" | IAS-8 PDF pp. 3-4 [pp. 55-56] | [PDF] |
| A12 | Gripper elevation | Range +90°/−45°; elevation force 6.87 N; lifts one s-bot, not more | "can rotate in a range of +90 o /-45o around a horizontal axis and has sufficient torque to lift another s-bot" / "The elevation force of the rigid gripper is 6.87 N" / "lifting with the rigid gripper more than one s-bot is not possible" | IAS-8 PDF p. 4 [p. 56] / TAAS p. 124 / Mondada 2004 AURO p. 200 | [PDF] |
| A13 | Flexible gripper force | about 1 N, self-locking gear | "the gripper can exert a force of approximately 1N. However, once the gripper is closed, a non-reversible gear ensures a reliable connection even if the robot is pulling." | IAS-8 PDF p. 4 [p. 56] | [PDF] |
| A14 | Where a gripper can attach | Ring around the turret, more than two thirds of the perimeter; not in the robot's own front | "This makes it possible for the s-bot to receive connections on more than two-thirds of its perimeter." / "in its front, the s-bot is unable to passively receive connections from other s-bots due to the location of its own gripper mechanism" | T-RO p. 1118 / p. 1126 footnote 6 | [PDF] |
| A15 | Grasp confirmation | Optical barrier before closing; aperture plus optical barrier after closing | "To test whether an object for grasping is present, two measurements are taken. One with only the external LED being active, and one with no LED being active (ambient light)." / "Once the s-bot has closed the rigid gripper, it can validate the existence of a connection by monitoring the gripper's aperture and the optical barriers." | T-RO p. 1119 | [PDF] |
| A16 | Sensors | 4 ground IR, 15 turret IR, 4 optical barriers in the two grippers, 2-D traction (force) sensor between turret and chassis, torque sensor on the gripper elevation, 2 humidity and temperature, 3-axis inclinometer, 8 light sensors, 4 microphones, VGA omnidirectional camera, motor encoders and torque | "The s-bot is equipped with a variety of sensors:" (list) | T-RO p. 1118 | [PDF] |
| A17 | Signalling devices | 8 RGB LEDs on the ring, 2 loudspeakers | "the s-bot is equipped with eight RGB LEDs distributed around the module, and two loudspeakers" | T-RO p. 1118 | [PDF] |
| A18 | Processors | Intel XScale 400 MHz with Linux, 64 MB RAM, 32 MB flash, plus 13 PIC | "The motors and sensors are controlled by 13 PIC processors communicating with the main XScale board via an I2C bus. This board runs a Linux operating system at 400 MHz." | T-RO p. 1119; RAM p. 24 | [PDF] |
| A19 | Battery | 10 Wh Li-ion; more than 2 h; about 3 h; about 1 h | "a 10 Wh lithium-ion battery which provides more than 2 h of autonomy" / "autonomy for approximately three hours in normal activity (this duration is decreased if the robot lifts other robots several times)" / "Battery life: ∼ 1 h" | T-RO p. 1119 / RAM p. 24 / O'Grady PhD thesis PDF p. 36 (Fig. 3.1) | [PDF] |
| A20 | Power draw | 3 to 5 W | "a power consumption of one s-bot between 3 and 5 W, which ensure continuous operation for at least two hours" | Mondada 2004 AURO p. 206 | [PDF] |
| A21 | Number built | 35 | "A total of 35 s-bots were produced [Figure 9(a)] in three batches of about 12 robots each." | RAM p. 26 | [PDF] |
| A22 | Terrain limits of one s-bot | step 23 mm forward and 15 mm backward; gap about 45 mm; real robot stuck at 55 to 57 mm | "Both the detailed model and the real s-bot were able to carry out a successful traversal up to a maximum gap of about 45 mm, to climb slopes up to about 60º, and to overcome steps up to 23 mm." | RAM p. 25; Mondada 2004 AURO pp. 213, 215 | [PDF] |

### B. Speed

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| B1 | Hardware maximum speed | 30 cm/s | "The s-bot is capable of a maximum speed of 30 cm/s." | Nouyan, Campo, Dorigo, Swarm Intell. 2 (2008), p. 4 | [PDF] |
| B2 | Speed command unit | −127 to 127, 2.8 mm/s per unit | "Set the speed of the tracks. left: Left motor speed. [-127;127]. right: Right motor speed. [-127;127]. One unit corresponds to 2.8 mm/s." (comment of `setSpeed` in `sbot.h`) | Christensen PhD thesis (ULB 2008), PDF p. 105 | [PDF] |
| B3 | Speed during chain exploration (path formation) | 13 cm/s, 97.6 deg/s on the spot | "For the chaining mechanism, we used a maximum speed of 13 cm/s on the real robot. This speed corresponds to a maximum angular velocity of 97.6 deg/s when turning on the spot." | Nouyan et al. 2008, p. 4 | [PDF] |
| B4 | Speed with the transport controller, no load | 232 cm in 15 s = 15.5 cm/s; 387 cm in 25 s = 15.5 cm/s | "The distance an s-bot can cover on ground G0 or G1 during the time period of 15 s is about 232 cm." / "the distance a single robot without any load can cover in the same time period (25 s) by moving straight. The upper bound is 387 cm" (footnote "The speed Mmax is applied to both wheels.") | ICRA 2006 object transport p. 2561 / ICRA 2006 six pre-attached p. 1320 | [PDF], speed [derived] |
| B5 | Speed during the approach for self-assembly | at most 6.5 cm/s; lower near the target | "we have chosen the values M1 = 8, M2 = 5, M3 = 10, and M4 = 20. A value of 20 corresponds approximately to a speed of 6.5 cm/s of the s-bot." (M4 applies beyond 20 cm from the red object, M3 between grasp distance and 20 cm, M2 at grasp distance, M1 when no red object is seen) | T-RO p. 1122 (text) and IRIDIA TR 2005-002 PDF p. 16 (the symbols M1 to M4 are an image in the journal; the journal text on p. 1125 repeats "(8, 5, 10, 20)") | [PDF] |
| B6 | Speed during directional self-assembly (SWARMORPH) | 5.6 mm/s at the grip point, rising with the distance d (27.4 mm/s at d = 130 mm with f = 1 [derived]) | Eq. 7.1, put together from the extracted fragments: "sl = 5.6 mm/s + 21.8 mm/s · d / 130 mm · f(θ)" | O'Grady PhD thesis (ULB 2010), PDF p. 92 | [PDF] |
| B7 | Simulation settings in the controller-design papers | 10 rad/s = 0.15 m/s; [−6.5, 6.5] rad/s; [−8, 8] rad/s | "The maximum angular speed has been set to 10 rad/s, which corresponds to a maximum speed of the s-bot of 0.15 m/s." | Trianni, Nolfi, Dorigo, RAS 54 (2006), p. 99 (simulation) | [PDF] |
| B8 | Control cycle | about 0.1 s to 0.17 s | "The time step has a length of approximately 0.120 s." / "18 control steps (i.e., approximately 3 s)" / "150 cycles, each corresponding to 100 ms" | TEVC p. 701 fn 4 / T-RO p. 1121 / SMC-B p. 227 | [PDF] |

Note on B2 and B5: 20 units × 2.8 mm/s = 5.6 cm/s [derived], while the T-RO text says 20 corresponds to "approximately" 6.5 cm/s. The two sources do not agree exactly. I cannot tell from the text which is right.

### C. Connection (self-assembly): time and success

| # | Situation | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| C1 | One s-bot, static prey, start 25 or 50 cm (centre to centre), 8 orientations, 4 robots, time limit 300 s | 160 of 160; mean 22.6 s (25 cm), 34.9 s (50 cm) | "In all 160 trials, the s-bots succeeded in approaching and connecting with the prey." / "The average completion time for the 80 trials with distance 25 cm (50 cm) is 22.6 s (34.9 s)." | T-RO p. 1122 | [PDF] |
| C2 | Same, robot 13 only, medians | flat: 18.0 s (25 cm), 28.7 s (50 cm), 100 %; moderately rough: 29.7 s, 36.9 s, 100 %; very rough: 24.9 s, 71.3 s, 95 % | Table III | T-RO p. 1125 | [PDF, image] |
| C3 | One s-bot, static teammate with red ring, start 50 cm, approach angle 0°, 60°, 120° | 60 of 60; mean 17.9 s, 26.4 s, 17.9 s | "In all 60 trials, the s-bot successfully connected." / "The average completion times ... are 17.9, 26.4, and 17.9 s, respectively." | T-RO pp. 1123-1124 | [PDF] |
| C4 | Recovery moves in C1 | 14 in 160 trials | "in 14 cases during this experiment, an s-bot monitored high torque reading values for its traction system, and launched the recovery move" | T-RO p. 1122 | [PDF] |
| C5 | Six s-bots and a prey, start inside a 90° sector of radius 70 cm, limit 600 s, 34 trials | 199 connections succeeded, 5 failed (97.55 %); all seven objects connected in 30 of 34 trials, mean 96.4 s, median 86.7 s | "In total, 199 times an s-bot succeeded in establishing a connection, while an s-bot failed only five times. At the end of 30 out of 34 trials, all seven objects were physically connected; on average, this took 96.4 s." | T-RO p. 1124; Table III p. 1125 | [PDF], table [PDF, image] |
| C6 | Six s-bots, rough terrain, 20 trials each | moderately rough: 118 of 120, median 121.2 s; very rough (modified controller): 109 of 120, median 115.4 s, all six in 12 of 20 trials | "In 118 cases, the s-bot successfully connected." / "in 109 cases, it succeeded" | T-RO p. 1125 | [PDF] |
| C7 | 16 s-bots, one acts as seed, circle of radius 50 cm, 12 trials | 190 of 192; all 16 in 11 of 12 trials | "in total, 190 out of 192 times an s-bot succeeded in task completion" | T-RO p. 1126 | [PDF] |
| C8 | Six s-bots self-assemble around the 2310 g object before transport, 30 trials, limit 300 s | 175 of 180 connections; all six in 26 of 30 trials; done within 83 s in 20 of 26 trials, within 167 s in all 26 | "Out of the 180 connections required by the 30 trials ... we recorded only 5 failures." / "In 20 out of the 26 trials, the whole group could successfully self-assemble within 83 s, in the other trials self-assembly was successfully completed within 167 s." | ICRA 2006 object transport p. 2563; TAAS p. 128 | [PDF] |
| C9 | Consequence of an unconnected robot | group never starts the transport (4 of 30 trials) | "connected s-bots start transporting the object only if they do not perceive any unconnected teammate" | ICRA 2006 object transport p. 2563 | [PDF] |
| C10 | Two or three s-bots on a hill (aggregate, then self-assemble) | 2 s-bots: assembled in 60 of 60 trials; 3 s-bots: 98.3 % assembled | "Both s-bots successfully self-assembled into a two s-bot swarm-bot in every trial." / Table 1 | O'Grady 2010 AURO pp. 444, 449 | [PDF] |
| C11 | Time cost of aggregation plus self-assembly for two s-bots | about 35 s of a 54.1 s mean total; independent driving of the same course 22.9 s | "The mean task completion times for the two s-bots were respectively 22.9 s and 54.1 s." / "s-bots using the preemptive self-assembly strategy spent over half of their time on actions that were not necessary to complete the task (i.e., aggregation and self-assembly)" | O'Grady 2010 p. 446; split read off Fig. 9 right | [PDF], split [PDF, plot] |
| C12 | Directional self-assembly onto a marked slot, start on a circle of radius 35 cm, 96 trials | 96 of 96; mean 54.3 s; 2 first grips failed | "The mean time from the start of an experiment until the s-bot attached was 54.3 s. In all 96 experiments, the free s-bot successfully connected ... In 2 of the 96 experiments the grip failed on the first attempt" | O'Grady PhD thesis PDF p. 95 | [PDF] |
| C13 | Assembly time-out in the full mission | 90 s, then return to the nest and rest 30 s | "Assemble → Recovery: if Tassembly = 90 s has elapsed" / "Recovery → Search Chain: if Trecovery = 30 s has elapsed" | TEVC pp. 702, 701 | [PDF] |
| C14 | Camera range assumed by the self-assembly controller | 60 cm in simulation; no explicit limit on the robot | "the camera can detect the presence of colored objects (i.e., other s-bots or the prey) up to a distance of 60 cm" | T-RO p. 1120 | [PDF] |

### D. Disconnection and release

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| D1 | **Time to open the gripper, to disconnect from an s-bot, or to release an object** | **Not reported** in any paper or thesis listed in section 0. | Search over all extracted texts for "gripper" within three lines of open/close/release/disconnect/detach/grasp and of a duration (s, ms, cycles, steps) returned only row D2. | all papers of section (b) and the seven theses | **[NOT FOUND]** |
| D2 | Lock-out after a failed grasp | 18 control steps, about 3 s | Gripper is closed only if "no connection attempt failed within the last 18 control steps (i.e., approximately 3 s)". On failure: "the gripper is opened again." | T-RO pp. 1121-1122 | [PDF] |
| D3 | Gripper closing time | Not reported. Closing is not instantaneous: "While closing, the gripper is slightly moved up and down several times to facilitate a tight connection." | T-RO p. 1122 | [PDF] for the quote, time **[NOT FOUND]** |
| D4 | How the gripper opens | By a helicoidal spring when the cable is slackened (row A11). The cable slider advances 0.01875 mm per motor revolution; motor speed and jaw travel are not given, so no time can be derived. | IAS-8 PDF p. 4 [p. 56] | [PDF] |
| D5 | Disconnection as a programmed step on real s-bots | exists, untimed | "the two s-bots (now called swarm-bot) pass over the gap and disconnect when the second s-bot detects the end of the gap" / "When a successful connection has been made, the s-bot waits for 10 seconds, disconnects, moves back, and tries to connect again." / "Disconnect and Retreat respectively allow a robot connected to a morphology to disconnect (by opening its gripper) and to move backwards" (example: "disconnect, reverse for 5 s") | IAS-8 PDF p. 5 [p. 57] / Christensen thesis PDF p. 51 / O'Grady thesis PDF p. 120 | [PDF] |
| D6 | Unwanted opening | happens | "the gripper of one of the s-bots in the pulling structure opened during the transport phase (e.g., this happened when the corresponding s-bot stopped due to empty batteries). In this way, the transport was blocked." (4 of 33 trials) | TEVC p. 705 | [PDF] |
| D7 | Detach after delivery, rescue task | exists, untimed; 1 hardware failure in 5 trials of one condition | "Rescuing robots also detach if they no longer detect any red LEDs" / "In a single trial, the rescue s-bot failed to detach correctly due to a hardware failure." | O'Grady et al., IRIDIA TR 2009-011, PDF pp. 7 and 9 | [PDF] |

### E. Pulling force and capability by group size

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| E1 | Pulling force of a chain of n s-bots on a dynamometer (mean of 3 tests, robots remote controlled), four grounds | n = 1: 2.65, 2, 3, 4.7 N. n = 2: 6.75, 8, 7.5, 10 N. n = 3: 11.4, 11, 12, 11.6 N. n = 4: 15.1, 12, 13.5, 19.2 N. n = 5: 18.5, 17.5, 15, 23.5 N | Table 1 "Pulling force" | Mondada et al., ECAL 2005 (LNAI 3630), PDF p. 3 [p. 284] | [PDF] |
| E2 | Scaling | Super-linear from 1 to 2 (mean factor 1.4 per robot), weaker beyond 2; not tested above 5 because the chain or the first gripper breaks | "In average two robots together perform 1.4 times better than the sum of their individual performances. The collective speedup shows superlinear performances up to five robots, but for n > 2 the speedup is less important." / "For a larger number of robots (n > 5) forces are sufficiently strong to break the chain or even break the gripper of the first robot of the chain." | ECAL 2005 PDF pp. 3-4 [pp. 284-285] | [PDF] |
| E3 | Reason for the weak single robot | geometry | "an s-bot alone cannot generate an optimal pulling force because of the position of the gripper in respect to the tracks and the center of mass, resulting in the s-bot pulling only with the front part of the tracks" | ECAL 2005 PDF p. 4 [p. 285] | [PDF] |
| E4 | 813 g object, ground G0 (object friction 0.46) | 1 s-bot: about 8 cm in 15 s. 2 s-bots in a chain: about 210 cm in 15 s | "On ground G0 an s-bot can move the object within 15 s for about 8 cm by pulling it backwards with maximum speed. However, a chain of two s-bots can pull the object for about 210 cm." | ICRA 2006 object transport p. 2561; friction Table I p. 2560 | [PDF] |
| E5 | 800 g prey | needs 2 or more | "The prey weighs 800 g and requires the cooperative effort of two or more s-bots to be moved." / "This s-bot alone is not strong enough to pull the prey." | TEVC pp. 699, 703 | [PDF] |
| E6 | 1000 g object | 1 s-bot pulling: nearly incapable; 1 s-bot pushing: 87 cm in 25 s (median); 2 s-bots: 59 to 70 % of 387 cm | "one s-bot alone was nearly incapable of moving the 1000 g object when put in one of the spatial arrangements A0, A1, or A3. However, when put in the spatial arrangement A2 the s-bot moved the object for about 87 cm (median value)." | ICRA 2006 six pre-attached pp. 1319-1320 | [PDF] |
| E7 | 2000 g and 3000 g objects | 3 and 4 robots move them efficiently | "the 2000 g and 3000 g objects can be moved efficiently by 3 and 4 robots, respectively" | ICRA 2006 six pre-attached p. 1321 | [PDF] |
| E8 | 2310 g object | fewer than 4 cannot move it; 4 in a star: about 1 cm/s; 6: always | "The prey weighs 2310g and cannot be moved by fewer than four s-bots." / "Four s-bots, connected in a 'star-like' formation around the object can move it with an average speed of about 1 cm s−1. Regardless the particular arrangement, a group of six s-bots pulling and/or pushing the object is always capable of moving the object." | TAAS p. 127 / ICRA 2006 object transport p. 2562 | [PDF] |
| E9 | Small object surface | pushing by more than 2 is ineffective | "Due to the limited surface of the transported object (20-cm diameter), pushing behaviors with more than two s-bots were ineffective. Due to frictional forces, the object required the cooperative effort of four or more s-bots to be moved." | T-RO p. 1128 fn 10 | [PDF] |
| E10 | A broken s-bot (about 700 g, immobile) | 1 rescuer moves 1 broken s-bot; 2 connected broken s-bots need 2 rescuers | "a single rescuing s-bot is able to transport a 1-s-bot broken robot" / "the rescuing s-bots must team up in order to collectively transport a 2-s-bot broken robot" | O'Grady et al., TR 2009-011, PDF p. 6 | [PDF] |
| E11 | Limit of the structure | a gripper broke with 19 s-bots pulling 20 kg | "with 19 s-bots of approximately 700 g each, pulling a nine-year-old child of 20 kg towards a light source, it happened that the connection mechanism of an s-bot broke" (RAM 2005 p. 27 says "20 s-bots self-assemble into four swarm-bots", in "semiautonomous mode") | T-RO p. 1128 / RAM p. 27 | [PDF] |
| E12 | Lifting instead of dragging | six s-bots carry 700 g | "six s-bots could transport a relatively light object (700 g, that is, the weight of an s-bot) reliably by lifting it with their elevation arms" | ICRA 2006 six pre-attached p. 1322 | [PDF] |
| E13 | Best shape for pulling | linear chain | "s-bots organized in a linear chain formation seemed to exhibit the highest pulling force" | T-RO p. 1128 | [PDF] |
| E14 | Simulation studies (not hardware) | 250 g for one robot, 500 g needs two; 500 to 1000 g needs two or three | "The 500-g prey cannot be moved by a single robot." / "Depending on its mass, the prey requires the cooperative behaviour of either two or three robots to be moved." / "the mass per capita that can be transported by our system decreases with group size" | Gross and Dorigo, Adaptive Behavior 16 (2008), p. 287 / IJBIC 1 (2009), pp. 3, 12 | [PDF] |

Consistency check [derived]: friction force on the 813 g object on G0 is 0.813 kg × 9.81 × 0.46 = 3.7 N. One s-bot pulls 2 to 4.7 N (E1), two pull 6.75 to 10 N. This agrees with "nearly incapable" for one and near-free speed for two. The grounds of E1 are not described, so this is a plausibility check only.

### F. Transport speed by group size and load

| # | Robots, load | Value | Verbatim quote or basis | Source, page | Tag |
|---|---|---|---|---|---|
| F1 | 1 s-bot, no load, transport setting | 15.5 cm/s | row B4 | | [derived] |
| F2 | 1 s-bot, 813 g, G0 | about 8 cm in 15 s = 0.5 cm/s; whiskers 2 to 13 cm | row E4; "The whiskers of the plot cover observations in the intervals [2, 13], [75, 193] and [71,190]" | ICRA 2006 object transport p. 2561 | [PDF], speed [derived] |
| F3 | 2 s-bots in a chain, 813 g, G0 | about 210 cm in 15 s = 14 cm/s = 91 % of the bound | "a chain of two s-bots is sufficient for reaching near optimal performance (i.e., 91% of the theoretical upper bound)" | same, p. 2561 | [PDF] |
| F4 | 3 s-bots, 813 g | no gain over 2; worst arrangement still 67 % (G0) or 54 % (G1) of the unloaded distance | "There seems to be no gain in performance by adding the third s-bot. On the other hand, the third s-bot does not disrupt the performance either." / "the lowest transport distance observed over all trials on ground G0 (G1) is still 67% (54%)" | same, pp. 2561-2562 | [PDF] |
| F5 | 2 s-bots, 1000 g, four arrangements | median 64 %, 70 %, 59 %, 69 % of 387 cm in 25 s, i.e. about 9.1 to 10.8 cm/s | "The median performance of a group of two robots is 64%, 70%, 59%, and 69% of this theoretical value" | ICRA 2006 six pre-attached p. 1320 | [PDF], cm/s [derived] |
| F6 | 6 pre-attached s-bots, 2000 g, flat | median about 275 cm in 25 s, about 11 cm/s, about 70 % | Fig. 9, white box at "2000 g object" | same, p. 1322 | [PDF, plot] |
| F7 | 6 pre-attached s-bots, 3000 g, flat | median about 272 cm in 25 s, about 11 cm/s, about 70 % | Fig. 9, white box at "3000 g object" | same, p. 1322 | [PDF, plot] |
| F8 | 6 pre-attached s-bots, moderately rough terrain | about 225 cm (2000 g), about 160 cm (3000 g) in 25 s | Fig. 9, grey boxes | same, p. 1322 | [PDF, plot] |
| F9 | 4 s-bots in a star, 2310 g | about 1 cm/s | row E8 | ICRA 2006 object transport p. 2562 | [PDF] |
| F10 | 6 self-assembled s-bots, 2310 g | 8.20 cm/s, about 55 % | "the average transport speed was 8.20 cm s−1, which is about 55% of the maximum speed of a single s-bot moving without any load. Note that the average transport speed is eight times faster than the speed observed for the group of four s-bots" | same, p. 2563; TAAS p. 132 | [PDF] |
| F11 | Loss when robots are blind or dead (6 robots, 2000 g) | relative performance 1.01, 0.92, 0.66, 0.19 for 1, 2, 3, 4 blind robots; one breakdown is tolerated | "The group can compensate for a single robot break-down ... However, if two or more robots break down or do not operate properly, the object can no longer be moved." | ICRA 2006 six pre-attached pp. 1321-1322 | [PDF] |
| F12 | Guided transport along a robot chain, 800 g prey, 2 to 3 pullers | retrieval time 32.6 s, 51.8 s, 90.6 s for nest-prey distance 30, 60, 120 cm | "The time spent during retrieval Tt grows approximately linearly with the distance between nest and prey: 32.6, 51.8, and 90.6 s" | TEVC p. 704 | [PDF] |
| F13 | Effective speed of F12 | about 1.5 cm/s (60 cm more in 38.8 s; 30 cm more in 19.2 s) | includes the stops of 30 s that each leaving chain member causes (row H4) | from F12 | [derived] |
| F14 | More pullers in F12 | no benefit | "for the transport it is not beneficial to increase the number of s-bots. Indeed, we observed that a pulling structure of 2–3 s-bots seems to be the optimal configuration for this particular transport task." | TEVC p. 704 | [PDF] |

### G. Motion of a connected swarm-bot without load

| # | Situation | Value | Verbatim quote or basis | Source, page | Tag |
|---|---|---|---|---|---|
| G1 | 4 real s-bots in a line, rigid links, flat, start with random chassis orientations, 25 s | 120.85 cm (sd 29.53), ratio to the theoretical maximum 0.65 (simulation 156.96 cm, 0.85) | Table I and Table II | Baldassarre et al., SMC-B 37 (2007), pp. 231-232 | [PDF, image] |
| G2 | 6 real s-bots in a line | 111.65 cm (sd 26.05), ratio 0.60 | Table II; "The performance of the experiments performed with the six real s-bots is 21% lower than the corresponding simulated experiments" | same, p. 232 | [PDF, image] |
| G3 | Other shapes, real | square of 4: 18 % lower than the line of 4; star of 8: 35 % lower | "present a performance drop of 18% and 35% with respect to the real swarm-bots having a linear structure" | same, p. 232 | [PDF] |
| G4 | Rough terrain, line of 4, real | 87.75 cm (brown), 81.25 cm (white), ratios 0.47 and 0.44 | Table I | same, p. 231 | [PDF, image] |
| G5 | Meaning of the maximum | one s-bot at full speed in a fixed direction; the measure includes the time to agree on a direction | "the theoretical maximum (corresponding to 1.0) that can be achieved only by a single s-bot moving at full speed in a fixed direction ... assembled s-bots can move at maximum speed only once they have achieved coordination" | same, p. 228 | [PDF] |
| G6 | Speed setting in G1 to G4 | wheel speed limit 3.5 rad/s on the real robot; implied maximum 156.96/0.85 = 185 cm in 25 s = 7.4 cm/s | "ωM ≈ 3.375 rad/s in simulated s-bots and ωM ≈ 3.5 rad/s in the real s-bots" | same, p. 227 | [PDF], cm/s [derived] |
| G7 | Steady-state speed of a connected group relative to one robot | not reported separately from the coordination phase | | Baldassarre 2007; Trianni 2006 RAS (simulation only); Dorigo 2004 AURO (simulation only: "we stop at the validation of the evolved controllers with the detailed simulations, since there were not enough real s-bots available", p. 226) | **[NOT FOUND]** |
| G8 | Interference in larger connected groups | observed with 6 | "the larger numbers of constituent robots meant that it was more probable for the tracks of one robot to impede the tracks of another robot during collective motion" | O'Grady 2010 p. 451 | [PDF] |

The best direct evidence for G7 is row F3: two connected s-bots with an 813 g load reach 91 % of the single-robot unloaded distance.

### H. Sensing ranges and communication

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| H1 | Camera, red LEDs (prey, connected robots) | up to 70 to 90 cm, robot dependent | "recognize red (blue) objects up to a distance of 70–90 cm (35–50 cm), depending on which s-bot is used" / "the recognition of the red colored prey for distances up to 70–90 cm, and of objects colored blue, green, or yellow for distances up to 35–60 cm (depending on the light conditions and on which s-bot is used)" | T-RO p. 1121 / TEVC p. 699 | [PDF] |
| H2 | Camera, blue, green, yellow LEDs | up to 35 to 50 cm (T-RO), 35 to 60 cm (TEVC); about 40 cm and 50 cm in later papers | "can detect other s-bots' LEDs up to about 40 cm away or an external light source up to about 400 cm away" / "the camera can detect illuminated LEDs on other s-bots up to 50 cm away. A strong external light source can be seen up to 4 m away." | O'Grady 2010 pp. 441-442 / TR 2009-011 PDF p. 6 | [PDF] |
| H3 | Camera distance estimate | good only up to 30 cm; bearing is precise | "only distances to close objects (up to 30 cm) can be approximated with good precision" / "The direction to other objects is perceived quite precisely" | TEVC p. 699 / Nouyan et al. 2008 p. 5 | [PDF] |
| H4 | Number of colours | 4 at most | "our vision software cannot discriminate between more than four colors reliably" | TEVC p. 700 fn 3 | [PDF] |
| H5 | Occlusion | robots do not block the view, obstacles do | "Given that the spherical mirror is mounted at 10 cm on top of a robot, another robot does not entirely block the view of the camera. However, obstacles ... do block the view." | Nouyan et al. 2008 p. 5 | [PDF] |
| H6 | IR proximity | 15 cm | "The proximity sensors around the turret can perceive other objects up to a distance of 15 cm." | T-RO p. 1119 | [PDF] |
| H7 | Gripper optical barrier | contact range (object between the jaws) | row A15 | T-RO p. 1119 | [PDF] |
| H8 | Force and torque | 2-D traction sensor between turret and chassis; motor torque for stagnation | "The 2-D traction sensor ... measures the mismatch between the direction in which the chassis is trying to move and the direction in which the modular robot as a whole is trying to move." / stagnation after "high track torque measured consistently for 5 seconds" | TEVC p. 699 / TR 2009-011 PDF p. 7 | [PDF] |
| H9 | LED signalling in self-assembly | blue = not connected (repels), red = connected or prey (attracts) | "each s-bot uses its ring color to signal whether an object is gripped (red) or not gripped (blue)" | T-RO p. 1120 | [PDF] |
| H10 | LED signalling in chains | three colours in a cyclic pattern (blue, green, yellow) give the chain a direction; nest blue, prey red; chain spacing about 27 cm | "Each s-bot emits one out of three signals (using its LED colors) depending on its position in the chain." / "The nest is blue, and the prey is red." | TEVC p. 700 | [PDF] |
| H11 | Sound | one binary tone; used in the mission as a 30 s "pause transport" signal; range not quantified | "An s-bot leaving the path to rest at the nest emits a sound signal for a period of 30 s. Transporting s-bots respond to this signal by temporarily suspending the transport." / "In principle, sound can be considered to be a global signal." / "a single frequency signal that is recognised by the s-bots in a binary way" | TEVC p. 700 and fn 3 / Trianni and Dorigo, Biol. Cybern. 95 (2006), p. 219 | [PDF] |
| H12 | Sound range in metres | "much longer" than IR, no number | "infrared proximity (active) sensors mainly have a very short range. Sound has instead a much longer range span." | Mondada 2004 AURO p. 198 | [PDF], number **[NOT FOUND]** |
| H13 | Radio | WiFi on board, used only to start programs and to monitor, never between robots | "Despite the availability on the robot of a wireless LAN, images and sound will be the only communication channels between s-bots used in our experiments. Radio LAN will be used exclusively for debugging and monitoring of experiments." / "S-bots are also equipped with a radio link to a base station just for monitoring purposes (not for control)." / "The s-bot can be accessed wirelessly to launch programs and for the purpose of monitoring." | IROS 2003 PDF p. 3 [p. 1628] / Mondada 2004 AURO p. 198 / T-RO p. 1119 | [PDF] |
| H14 | Communication in the experiments | local only | "No explicit communication or synchronization is present. The environment is the only resource that is shared by the s-bots." / "communication (when used) is visual and strictly local" / constraint C4: "communication among robots is unreliable and limited to a small set of simple signals that are locally broadcast" | T-RO p. 1119 / O'Grady 2010 p. 442 / TEVC p. 696 | [PDF] |

### I. Localisation and maps

| # | Parameter | Value | Verbatim quote | Source, page | Tag |
|---|---|---|---|---|---|
| I1 | Map or global position | none | Constraint C3: "no robot has any (explicit) knowledge about the environment beyond its perceptual range" / "They make little use of memory and take actions purely on the basis of local information." / "The robots do not require any explicit knowledge of the environment beyond their local perceptual range." | TEVC pp. 696, 695 (abstract), 708 | [PDF] |
| I2 | Knowledge of own start pose | none | "each s-bot has no a priori knowledge of its environment or of its initial position and orientation" / "The s-bots do not have any knowledge about their starting positions." | O'Grady 2010 p. 442 / ICRA 2006 object transport p. 2562 | [PDF] |
| I3 | What replaces a map | a chain of robots that see each other | "Our solution to the problem is to have some robots establish a path between the nest and the prey, along which the transport is guided toward the nest." | TEVC p. 696 | [PDF] |
| I4 | Any paper that builds a map or uses odometry for navigation with s-bots | none in the papers of section 0. One short-term memory use: the lead robot of a connected pair remembers the hill orientation. | "They rotate until the orientation of the swarm-bot is appropriate with respect to the remembered hill orientation" | O'Grady 2010 p. 449 | [PDF]; map **[NOT FOUND]** |

### J. The search, recruit and retrieve mission (Nouyan et al. 2009)

| # | Parameter | Value | Verbatim quote | Page | Tag |
|---|---|---|---|---|---|
| J1 | Arena | 500 cm × 300 cm, bounded; nest in the centre; prey at distance D toward a corner | "The experiments take place in a bounded arena of size 500 cm × 300 cm. The nest is positioned in the center of the arena. The prey is put at distance D away from the nest toward one of the four corners." | 702 | [PDF] |
| J2 | Start | N s-bots on random points of a 60-point grid, random heading out of 12 | same paragraph | 702 | [PDF] |
| J3 | Nest and prey | "s-toy", diameter 20 cm, RGB LEDs; nest immobile and blue; prey red, 800 g | "It has a diameter of 20 cm ... The nest is immobile. The prey weighs 800 g" | 699 | [PDF] |
| J4 | Set 1 | (N, D) = (2, 30), (4, 60), (8, 120); 10 trials each | 702 | | [PDF] |
| J5 | Set 2 | N in {1, 2, 3, 4, 5, 6, 7, 8, 10, 12} × D in {60, 90, 120, 150, 180, 210, 240} cm; one trial per setup (70 trials) | 702 | | [PDF] |
| J6 | Search | random walk until the nest or a chain is seen; a robot ignores the prey while searching | "perform a random walk by moving straight until an obstacle is detected ahead. Then turn on the spot for a random angle. LEDs are off." / "s-bots in state search chain do not respond to the perception of the prey" | 701 | [PDF] |
| J7 | Chain growth | a robot at the tail joins with probability Pin = 0.14 per time step and leaves with Pout = 0.007 per time step; time step about 0.120 s; chain members stay if they see the prey | "we have chosen Pin = 0.14 and Pout = 0.007" | 701 | [PDF] |
| J8 | Chain geometry | 27 cm between members, 30.5 cm nest to first member, at most 38.5 cm last member to prey | "The average distance observed between neighboring chain members (i.e., s-bots) is 27 cm. The average distance observed between the first chain member and the nest is 30.5 cm, and the distance between the last chain member and the prey is at most 38.5 cm." | 702 | [PDF] |
| J9 | Robots needed for the path, Np (Table I) | D = 30: 0; 60: 1; 90: 2; 120: 3; 150: 4; 180: 6; 210: 7; 240: 8. Whole mission: Np + 2 | "For the accomplishment of the overall foraging task, two additional s-bots are required to transport the prey." | 702 | [PDF] |
| J10 | Switch to assembly | prey seen closer than 30 cm | "Explore Chain → Assemble: if the prey is detected at a distance < 30 cm." | 701 | [PDF] |
| J11 | Success levels | 1 path formed; 2 two or more s-bots gripping the prey; 3 prey or a transporting s-bot touches the nest | 703 | | [PDF] |
| J12 | Set 1 success | 29 of 30 complete; the one failure was in (8, 120) | "In 29 trials the overall task was successfully completed" | 703 | [PDF] |
| J13 | Set 1 mean times (s), path / recruitment / retrieval / total | (2, 30): 0 / 211.9 / 32.6 / 244.5 (sd of total 118.8). (4, 60): 24.5 / 133.3 / 51.8 / 209.6 (sd 89.3). (8, 120): 92.0 / 85.1 / 90.6 / 274.6 (sd 61.7) | Table II | 704 | [PDF, image] |
| J14 | Time until enough robots found the nest | 109 s (N = 2), 103 s (N = 4), 56 s (N = 8) | "the time until a sufficient number of s-bots have found the nest drops from 109 s (103 s) for group size two (four) to 56 s for group size eight" | 704 | [PDF] |
| J15 | Set 2 success | path formed in 44 of 46 feasible setups; whole mission in 27 of 33 feasible setups | "In 44 out of the corresponding 46 trials, the s-bots succeeded in forming a path." / "In 27 out of these 33 setups, the s-bot group was able to do so" | 704-705 | [PDF] |
| J16 | Set 2 total time, examples | (3, 60) 317 s; (12, 60) 245 s; (10, 120) 276 s; (12, 150) 315 s; (10, 240) 1314 s; (12, 240) 915 s; (12, 180) 2606 s | Table V (full transcription in section (b)) | 705 | [PDF, image] |
| J17 | Number of pullers at arrival | 2 to 5 in all but one trial (one trial 9) | Table VII | 706 | [PDF, image] |
| J18 | Late joiners | often fail | "During the transport, additional s-bots try to assemble with the pulling structure. Two of them succeed, whereas others fail because the pulling structure is in motion." | 706 | [PDF] |
| J19 | Long pulling lines | fail | "the trial was stopped when seven s-bots were part of a linear structure that pulled the prey. In such a long structure most members cannot perceive the path" | 705-706 | [PDF] |
| J20 | Battery limit met | yes | "The trial was stopped at time t = 2204 s because of empty batteries of some s-bots." | 705 | [PDF] |
| J21 | After delivery | The trial ends on contact with the nest. No release, no second prey. Chain members return to the nest and rest 30 s as the prey passes them. | "the prey, or an s-bot transporting it, is in physical contact with the nest" / "Note that using a purely local signaling method could be of advantage, for example, if multiple objects were retrieved at a same time." | 703, 700 fn 3 | [PDF] |
| J22 | Manual intervention | toppled robots are removed | "The only exception to this is when an s-bot topples over. ... we then remove the s-bot manually from the arena, and do not replace it until the end of the trial." | 702-703 | [PDF] |
| J23 | Driving speed in this mission | not stated in the paper | The 13 cm/s of row B3 is from the companion simulation paper on the same chain controller. | | **[NOT FOUND]** in TEVC 2009 |

## (b) Notes per paper

**Mondada, Pettinaro, Guignard, Kwee, Floreano, Deneubourg, Nolfi, Gambardella, Dorigo, "Swarm-Bot: A New Distributed Robotic Concept", Autonomous Robots 17:193-221, 2004.** Journal PDF. Written when two s-bots existed ("At the time of writing, two s-bots have been fully assembled and tested", p. 203). It gives the concept, the diameter of 116 mm, "about 50 sensors and 9 actuators" (p. 199), the battery and processor, and comparisons of simulation and robot for gaps and steps. It gives **no** mass, **no** maximum speed, **no** motor torque, **no** pulling force and **no** gripper timing. Speeds that appear are test settings: "medium speed (15.24 cm/s)" (p. 212) and "a low speed of 2.8 cm/s" (p. 213). The single-robot terrain limit is in an endnote: "Obstacles no more than 3–4 cm high, 30% slope, and gaps not larger than 3–4 cm." The gripper cannot hold a leg-like structure: "The gripper used for the interconnection between two robots does not have sufficient torque to support this type of structure." (p. 202).

**Mondada, Gambardella, Floreano, Nolfi, Deneubourg, Dorigo, "The Cooperation of Swarm-Bots: Physical Interactions in Collective Robotics", IEEE RAM 12(2):21-28, 2005.** Journal PDF. Mass 660 g, diameter 120 mm, 9 DOF, 50 sensors, 14 processors, WiFi to an external PC, about three hours of autonomy, 35 robots built. Results section: a chain of five passes a 14 cm step under tele-operation; "20 s-bots self-assemble into four swarm-bots to pull a child on the floor ... The experiment was carried out in semiautonomous mode." (p. 27). No speed, force or timing values.

**Mondada, Guignard, Bonani, Bär, Lauria, Floreano, "SWARM-BOT: From Concept to Implementation", IROS 2003, pp. 1626-1631.** Authors' copy. Source of 660 g, the motor size, the power draw of "between 2.5 and 5 Watts", "an minimal autonomy of two hours", and the clearest statement that radio is not used between robots (row H13). Sensor counts here are those of the prototype (16 lateral IR, 3 microphones, one speaker, eleven processors) and differ from the final robot (15 IR, 4 microphones, two loudspeakers, 14 processors).

**Mondada, Bonani, Magnenat, Guignard, Floreano, "Physical connections and cooperation in swarm robotics", IAS-8, 2004, pp. 53-60.** Authors' copy. The only paper that describes the gripper mechanics (rows A10 to A13, D4). It shows a finite state machine with "Close gripper" and "Open Gripper" states for passing a gap, without durations. It says the first autonomous connection worked "only on almost flat terrain".

**Mondada, Bonani, Guignard, Magnenat, Studer, Floreano, "Superlinear Physical Performances in a SWARM-BOT", ECAL 2005, LNAI 3630, pp. 282-291.** Authors' copy. Source of the pulling forces (row E1). Also gap passing (4, 9, 18, 22, 22 cm for 1 to 5 s-bots) and step passing (1.5, 4.5, 10, 14, 16 cm). Conclusion: "superlinear ones for small swarm-bots (n < 10)" and "sublinear performances for high numbers of robots (n > 10)"; "chains of four robots exploit in an optimal way this capability". The pulling test used an operator ("The robots are remotely controlled by an operator."). The four grounds are numbered, not described.

**Gross, Bonani, Mondada, Dorigo, "Autonomous Self-Assembly in Swarm-Bots", IEEE T-RO 22(6):1115-1130, 2006.** Journal PDF, read in full. Equations and Table III are images in the journal PDF; I read Table III from the rendered page and took the symbols M1 to M4 from the report version (IRIDIA TR 2005-002, same text). Rows C1 to C7, D2, D3, H1, H6. The controller: blue robots repel, red objects attract, a robot turns red once it grips. The simulated wheel speed limit is "M = 8" rad/s (TR 2005-002 PDF p. 11). After the recovery move the robot "moves about 5 cm backwards with a small lateral displacement" (p. 1121). Main failure cause: "visual misperceptions of the presence and/or angular positions of other objects" (p. 1125).

**Gross, Tuci, Dorigo, Bonani, Mondada, "Object Transport by Modular Robots that Self-assemble", ICRA 2006, pp. 2558-2564.** Proceedings PDF, read in full. Part 1: 1 to 3 pre-attached s-bots, 813 g object, 250 cm course, 15 s trials, more than 500 trials, 16 arrangements, two grounds (Table I: object, lateral and longitudinal robot friction 0.46, 0.57, 0.58 on G0 and 0.41, 1.30, 1.80 on G1). High friction hurts a connected group: "High friction coefficients (> 1), however, may cause a significant decrease in the performance." Part 2: six s-bots self-assemble around a 2310 g object, 225 cm from the light, 125 cm to the target zone, limit 300 s, 30 trials (rows C8, C9, F9, F10). In Part 1 the camera was not yet in use and proximity sensors found the light (footnote 2).

**Gross, Mondada, Dorigo, "Transport of an Object by Six Pre-attached Robots Interacting via Physical Links", ICRA 2006, pp. 1317-1323.** Proceedings PDF. Subject: robots that cannot see the target ("blind") still help through the force sensor. Arena 500 cm long, trials of 25 s, 750 trials. Rows E6, E7, E12, F5 to F8, F11. The six-robot distances exist only as box plots.

**Tuci, Gross, Trianni, Mondada, Bonani, Dorigo, "Cooperation through self-assembly in multi-robot systems", ACM TAAS 1(2):115-150, 2006.** Journal PDF. Repeats the six-robot experiment of the ICRA paper with more detail and gives the specification list of Fig. 4 (p. 124), the only place with 14.72 N and 6.87 N. Its second experiment (functional self-assembly) is simulation.

**Nouyan, Gross, Bonani, Mondada, Dorigo, "Teamwork in Self-Organized Robot Colonies", IEEE TEVC 13(4):695-711, 2009.** Journal PDF. Section J. Tables II to VII are images. Table V (total time in s, blank = mission not completed), transcribed from the rendered page; in all 27 completed setups the entry equals Tp + Tr + Tt of Table IV, which checks the transcription:

| D \ N | 3 | 4 | 5 | 6 | 7 | 8 | 10 | 12 |
|---|---|---|---|---|---|---|---|---|
| 60 | 317 | 247 | 327 | 395 | 301 | 194 | 113 | 245 |
| 90 | | 123 | 394 | 255 | 271 | 223 | 616 | 178 |
| 120 | | | 411 | 766 | | 791 | 276 | |
| 150 | | | | | 302 | | 948 | 315 |
| 180 | | | | | | 1219 | 465 | 2606 |
| 210 | | | | | | | | |
| 240 | | | | | | | 1314 | 915 |

Table IV, the three parts (s), same layout, as "Tp / Tr / Tt":

| D \ N | 3 | 4 | 5 | 6 | 7 | 8 | 10 | 12 |
|---|---|---|---|---|---|---|---|---|
| 60 | 14/286/17 | 64/62/121 | 14/67/246 | 15/104/276 | 11/257/33 | 12/135/47 | 19/75/19 | 1/61/183 |
| 90 | 45/-/- | 23/59/41 | 99/272/23 | 28/69/158 | 32/159/80 | 35/168/20 | 14/64/538 | 8/41/129 |
| 120 | 192/-/- | 88/-/- | 174/181/56 | 493/193/80 | 160/281/- | 88/458/245 | 97/35/144 | 65/94/- |
| 150 | | 662/-/- | 337/-/- | 486/-/- | 32/69/201 | 379/635/- | 511/314/123 | 78/72/165 |
| 180 | | | 317/-/- | 1975/-/- | 902/-/- | 562/594/63 | 222/97/146 | 1649/787/170 |
| 210 | | | | 2135/-/- | 988/-/- | | 2370/176/- | 810/170/- |
| 240 | | | | | | | 827/229/258 | 335/133/447 |

(Path formation alone also succeeded for N = 1 at D = 60 in 82 s and for N = 2 at D = 60 and 90 in 144 s and 76 s.) Table VII, pullers at arrival: D = 60: 2, 4, 4, 5, 2, 3, 3, 3 for N = 3 to 12; D = 90: 2, 2, 3, 2, 2, 9, 4 for N = 4 to 12; D = 120: 2, 3, 3, 5 for N = 5, 6, 8, 10; D = 150: 4, 4, 4 for N = 7, 10, 12; D = 180: 2, 3, 2 for N = 8, 10, 12; D = 240: 3, 4 for N = 10, 12. The earlier conference version (Nouyan et al., IAS-9 2006, pp. 433-442) reports the first set with slightly different retrieval means (23.9, 51.8, 95.6 s, p. 441); the journal values supersede them.

**Nouyan, Campo, Dorigo, "Path formation in a robot swarm: Self-organized strategies to find your way home", Swarm Intelligence 2:1-23, 2008.** Journal PDF. All experiments are simulation, but Section 3 describes the real robot and is the only source of the 30 cm/s maximum and of the 13 cm/s used for chains (rows B1, B3). The same sentences are in Nouyan's PhD thesis (PDF p. 45).

**O'Grady, Gross, Christensen, Dorigo, "Self-assembly strategies in a group of autonomous mobile robots", Autonomous Robots 28:439-455, 2010.** Journal PDF. Hill crossing in a 210 cm × 105 cm arena with 1 to 3 s-bots (6 in demonstrations). Rows C10, C11, G8, H2. Completion rates on the difficult hill (Table 1, p. 449): one robot 0 %; two with the basic strategy 100 % assembled and 35 % completed; three 98.3 % and 81.7 %; two with connected coordination 100 % and 100 %. Mean completion for two s-bots 22.9 s (no hill, independent), 29.0 s (moderate hill), 80.4 s (difficult hill, with self-assembly), 54.1 s (no hill, self-assembly forced). **No disassembly time and no release time.** Disassembly appears only as behaviour: "individual attached s-bots probabilistically detach and revert to individual action" (p. 452). One unwanted detachment: "an s-bot that was part of the three s-bot swarm-bot detached on the hill due to a faulty grip" (p. 444).

**O'Grady, Pinciroli, Gross, Christensen, Mondada, Bonani, Dorigo, "Swarm-bots to the Rescue", IRIDIA TR 2009-011 (ECAL 2009).** Report PDF, 10 pages, read in full. The closest s-bot analogue of "carry, deliver, release": rescuers find red (broken) robots, grip, pull toward a light, test for 5 s whether the load moves, call help by turning red, and detach when the broken robot switches its LEDs off in the repair zone. No durations of the detach step. Rows D7, E10, H2, H8.

**Baldassarre, Trianni, Bonani, Mondada, Dorigo, Nolfi, "Self-Organized Coordinated Motion in Groups of Physically Connected Robots", IEEE SMC-B 37(1):224-239, 2007.** Journal PDF. Rows A8, G1 to G6. Tables are images.

**Trianni, Nolfi, Dorigo, "Cooperative hole avoidance in a swarm-bot", RAS 54:97-103, 2006.** Journal PDF. Simulation only; "connections are established at the beginning of the simulation and are never released" (p. 99). Gives the simulation speed of row B7. No real-robot speed of connected groups.

**Dorigo et al., "Evolving Self-Organizing Behaviors for a Swarm-bot", Autonomous Robots 17:223-245, 2004.** Journal PDF. Simulation only (quote in row G7).

**Gross and Dorigo, Adaptive Behavior 16(5):285-305, 2008, and IJBIC 1(1/2):1-13, 2009.** Journal PDFs. Simulation only; the robot model has "a total mass of 660 g". Row E14. The IJBIC discussion restates the hardware result: "the force per capita was found first to increase and then to decrease with the length of the chains (depending on the ground condition, the highest per capita performances were achieved by groups of two or three robots)" (p. 12).

**Dorigo et al., "SWARM-BOT: Design and Implementation of Colonies of Self-assembling Robots", in Computational Intelligence: Principles and Practice, 2006, pp. 103-135.** Chapter PDF, searched. "The overall weight of the s-toy can easily be changed in the range of 700 to 3000 grams." (p. 119). "we let nineteen s-bots self-assemble to a prone child and pull her for a couple of meters" (p. 130).

**PhD theses (ULB): Gross 2007, Nouyan 2008, O'Grady 2010, Christensen 2008, Trianni, Ampatzis, Labella.** Searched, not read. Rows B2, B6, C12, D5, A19 come from them. Page numbers are PDF pages.

## (c) What remains unknown, and where it might be found

1. **Gripper opening time, disconnection time, object release time.** Not in any text read. Candidate sources: the video recordings named in the papers (http://swarm-bots.org/selfassembly/, the online supplements of O'Grady 2010 and of TEVC 2009 at http://iridia.ulb.ac.be/supp/IridiaSupp2008-015); a frame count would give a measured value. The s-bot API header `sbot.h` and the EPFL hardware documentation; the project deliverables in the "private area" of swarm-bots.org. A direct question to F. Mondada or M. Bonani (EPFL) or R. Gross (Sheffield).
2. **Gripper closing time** as a separate number. Only whole approach-plus-grasp times exist (C1 to C3).
3. **Motor torque and maximum traction force from a data sheet.** Only the measured chain pulling forces (E1) and the motor size (A7).
4. **Turret rotation speed on the real robot.**
5. **Steady-state speed of a connected group without load**, separated from the time to align.
6. **Transport speed of six pre-attached s-bots as numbers.** Only plots (F6 to F8).
7. **Sound range in metres** and the microphone direction accuracy.
8. **Driving speed used in the TEVC 2009 mission.**
9. **Description of the four grounds** of the pulling-force table, and the friction of the 800 g, 1000 g, 2000 g, 2310 g and 3000 g objects (only the 813 g object has friction coefficients).
10. **Why B2 and B5 disagree** (5.6 cm/s against "approximately" 6.5 cm/s for a command of 20).
11. **Multi-object missions.** No s-bot hardware paper read here retrieves more than one object in one run except the rescue study with two broken robots.

URLs that failed or were closed:
- `https://www.swarm-bots.org/dllink.php@id=…&type=documents` (publication links on the live site): HTTP 404 for every id. The same links worked through `https://web.archive.org/web/2012id_/http://www.swarm-bots.org/dllink.php?id=…&type=documents`, except id 475 (Dorigo 2004), which returned an HTML error page; that paper was then taken from the IRIDIA archive.
- `https://iridia.ulb.ac.be/wiki/Robots` (said to link the s-bot API download): HTTP 504; the Wayback copy of 2026-01-17 is a login page (read access restricted).
- `https://www.swarm-bots.org/private/index.html`: the private area, not entered.
- `https://iridia.ulb.ac.be/~mdorigo/Published_papers/All_Dorigo_papers/OgrGroChrDor2010autrob.pdf` and three other "Ogr…" links on Dorigo's publication page: HTTP 404 because of a spelling difference; the files exist as "OGr…".

## (d) Saved PDFs (`sources/`)

Journal and proceedings versions (prefix `J_`), from `https://iridia.ulb.ac.be/~mdorigo/Published_papers/All_Dorigo_papers/`:
- `J_Mondada2004_SwarmBot_AURO17_193-221_journal.pdf`
- `J_Mondada2005_CooperationOfSwarmBots_RAM12_21-28_journal.pdf`
- `J_Dorigo2004_EvolvingSelfOrganizingBehaviors_AURO17_223-245_journal.pdf`
- `J_Gross2006_AutonomousSelfAssembly_TRO22_1115-1130_journal.pdf`
- `J_Gross2006_ObjectTransportModularRobots_ICRA_2558-2564_proc.pdf`
- `J_Gross2006_SixPreattachedRobots_ICRA_1317-1323_proc.pdf`
- `J_Tuci2006_CooperationThroughSelfAssembly_TAAS1_115-150_journal.pdf`
- `J_Nouyan2009_Teamwork_TEVC13_695-711_journal.pdf`
- `J_Nouyan2008_PathFormationRobotSwarm_SwarmIntell2_1-23_journal.pdf`
- `J_Nouyan2006_GroupTransportAlongRobotChain_IAS9_433-442_proc.pdf`
- `J_OGrady2010_SelfAssemblyStrategies_AURO28_439-455_journal.pdf`
- `J_OGrady2007_PerformanceBenefitsSelfAssembly_IROS_proc.pdf` (searched only)
- `J_OGrady2005_SelfAssemblyOnDemand_ECAL_272-281_proc.pdf` (searched only)
- `J_Baldassarre2007_SelfOrganizedCoordinatedMotion_SMCB37_224-239_journal.pdf`
- `J_Trianni2006_CooperativeHoleAvoidance_RAS54_97-103_journal.pdf`
- `J_TrianniDorigo2006_SelfOrganisationCommunication_BiolCyb95_213-231_journal.pdf`
- `J_GrossDorigo2008_SolitaryGroupTransport_AdaptBehav16_285-305_journal.pdf`
- `J_GrossDorigo2009_TowardsGroupTransport_IJBIC1_journal.pdf`
- `J_GrossDorigo2008_SelfAssemblyMacroscopicScale_ProcIEEE96_journal.pdf` (searched only)
- `J_GrossDorigo2004_CoopTransportShapesSizes_ANTS_106-117_proc.pdf`, `J_GrossDorigo2004_GroupTransportSomeSense_PPSN_852-861_proc.pdf` (simulation, searched only)
- `J_Gross2005_AutonomousSelfAssemblyInASwarmBot_AMiRE_314-322_proc.pdf` (searched only)
- `J_Dorigo2006_SwarmBotDesignImplementation_CIbook_103-135.pdf` (searched only)

Authors' copies without printed page numbers (prefix `P_`), from the Wayback copy of swarm-bots.org:
- `P_Mondada2003_SwarmBotFromConceptToImplementation_IROS_1626-1631.pdf`
- `P_Mondada2004_PhysicalConnectionsCooperation_IAS8_53-60.pdf`
- `P_Mondada2005_SuperlinearPhysicalPerformances_ECAL_LNAI3630_282-291.pdf`
- `P_Dorigo2005_SwarmBotExperimentSwarmRobotics_SIS_TRversion.pdf` (searched only)
- `P_Mondada2002_SearchForRescue_TR_swarmbotsorg.pdf`, `P_Mondada2002_SwarmBotRobustAllTerrain_TR_swarmbotsorg.pdf`, `P_Mondada2002_SwarmBotSelfAssemblingCapabilities_swarmbotsorg.pdf` (design-phase reports, searched only, no numbers used)

IRIDIA technical reports (prefix `TR`), from `https://iridia.ulb.ac.be/IridiaTrSeries/link/`:
- `TR2005-002_Gross2006_AutonomousSelfAssembly_TRO_TRversion.pdf` (used for the symbols that are images in the journal)
- `TR2009-011_OGrady2009_SwarmBotsToTheRescue.pdf`
- `TR2009-022_OGrady2009_DistributedControlHillCrossing_supplement.pdf` (searched only)
- `TR2006-014_Campo2006_NegotiationGoalDirectionTransport.pdf` (searched only)

PhD theses (prefix `PhD_`), from `https://iridia.ulb.ac.be/~mdorigo/HomePageDorigo/thesis/phd/`:
- `PhD_GrossPhDThesis.pdf`, `PhD_NouyanPhDThesis.pdf`, `PhD_OGradyPhDThesis.pdf`, `PhD_ChristensenPhDThesis.pdf` (values used), `PhD_TrianniPhDThesis.pdf`, `PhD_AmpatzisPhDThesis.pdf`, `PhD_LabellaPhDThesis.pdf` (searched for gripper timing, nothing found)
