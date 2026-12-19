# MASCOT hardware concept: prior art on robots that carry as one docked body and explore as separate units

Survey date 2026-11-03. Target: IROS 2027 related-work and claim hygiene for the **hardware concept**. Earlier notes cover the decision layer
(learned split/merge, coalition MRTA, exploration): `research_notes/MASCOT 비교군 선행연구 조사/03_physical_coupling_split_merge.md` and
`research_notes/MASCOT 직접 선행연구 추가 조사/B_learned_reconfiguration_exploring.md`. This note does not repeat them except where a
hardware fact matters. It upgrades one earlier gap: Swarmanoid was META-only before and is now read in full.

## 0. Bottom line

- **(a) The belief is false as stated and true only in a narrow form.** Robots whose independently mobile units couple into one body to move
  objects and then separate again have existed since the swarm-bot work of 2004–2009. Examples are s-bots that explore, self-assemble onto
  a prey and drag it home (Nouyan et al. 2009), Swarmanoid's foot-hand-bot that retrieves a book (Dorigo et al. 2013), and NASA's Tri-ATHLETE,
  whose two halves "can act individually or physically connect together through a structural pallet to transport and manipulate cargo"
  (Heverly et al. 2010). Other cases are a delivery-robot patent (Ford, US 11,724,897 B2) and an exploration concept with a 2-unit prototype
  (Shapeshifter, 2020).
  No verified system has the whole MASCOT combination, which has four parts:
  1. Every module drives *and* senses alone and is used as an explorer.
  2. Carrying capacity is zero for every single module and for H-C / C-A. It exists only in trains that contain both H and A, and its size
     class grows when C is inserted.
  3. The bay is formed by the modules themselves, with no pallet or payload interface, and loads several small boxes or one large one.
  4. All of this is used in an autonomous find–load–deliver mission with unknown boxes of several size classes and short-range radio.
- **(b) Narrowest defensible statement** (section 5): claim the *conjunction*. Do not claim "first self-assembling transporter", "first
  split-to-explore / merge-to-carry robot", or "first coupling that creates capability". Each of these is pre-empted, with citations in section 5.
- **(c) Comparison class** (section 6): homogeneous coalition transport, ST-MR-TA in Gerkey & Matarić's taxonomy, whose own example is
  package delivery where "the size of each package … determines the number of robots required to carry it". Instantiate it with:
  - occlusion-based pushing (Chen et al. T-RO 2015);
  - attachment-based force amplification (Wang & Schwager IJRR 2016);
  - the s-bot explore-and-retrieve system (Nouyan et al. 2009) as the end-to-end analogue.

  Model at **equal module count** with identical per-module sensing, drive, compute and radio. Per-module BOM cost differs by under 5 %, so
  equal count is equal cost to within −1.7 %…+3.5 % per set (section 6.3).

## 1. Scope, method, verification levels

- Sources: Crossref API (metadata for every DOI below), OpenAlex / arXiv / publisher abstract pages, and primary PDFs read with `pdftotext`.
  PDFs read: Nouyan 2009, Groß 2006 (both papers), O'Grady 2010, the Swarmanoid TR, Daudelin 2018, Jing 2018, the three ModQuad papers,
  Heverly 2010 (Tri-ATHLETE), Shapeshifter 2020, Ozkan-Aydin 2021, Rubenstein 2013, Gerkey & Matarić 2004 and Butler 2008. Also read: the JPL
  DuAxel news page and the Google Patents page for US 11,724,897 B2.
- Verification levels used in every row:
  - **FULL** — the relevant sections of the primary text were read this session.
  - **ABS** — the abstract was read this session (publisher, arXiv or OpenAlex).
  - **SNIP** — only a search-engine summary was seen; the content is unverified.
  - **META** — the citation was verified in Crossref, but the content was not checked this session.
  - **PRIOR** — the content was verified in an earlier session's note; the metadata was re-checked now.
- Not done or blocked:
  - MDPI (the STORM paper) returned 403 to WebFetch, and a browser-header retry was refused by the permission system; the attempt was dropped.
  - Springer article pages redirect to a login flow.
  - IEEE Xplore and ScienceDirect were not used.
  - No systematic patent search was made; one patent was found by web search.
  - Japanese- and Chinese-language literature was not searched (relevant at least for SMC Rover).
  - Semantic Scholar was rate-limited (429).

  Absence of a hit is therefore evidence from about 40 targeted queries plus citation reading, not proof.

## 2. MASCOT properties used for the comparison (from `research/fastsim_20261021/systems/mascot.json` and the BOM)

| Code | MASCOT property |
|---|---|
| P1 | Every module (H, C, A) drives alone (two N20 motors, 60 mm wheels) |
| P2 | Every module senses alone (RPLIDAR C1 3 m, camera 1 m / 48°, Pi 4) and is used as an independent explorer in the task |
| P3 | Coupling *creates* carrying capacity: passage 0 for H, C, A, HC, CA; **0.2355 m for HA; 0.3855 m for HCA** |
| P4 | Capacity is graded by composition and formed by the modules themselves (drive-over loading into the bay, no pallet). Capacity is the sum of box lengths: tier 1 = 0.11 m, tier 2 = 0.215 m, tier 3 = 0.32 m. HA takes {1,1} or {2}; HCA takes {1,1,1}, {2,1} or {3} |
| P5 | Heterogeneous, complementary modules: both H and A are needed for any capacity, and C multiplies it |
| P6 | Autonomous on-board split/dock decisions during the mission (B0 rules now, learned head under study) |
| P7 | Mission: find unknown boxes of three size/weight classes in an unknown field with radio range ≈ 1 m, and deliver them to a drop zone (tower) |
| P8 | 1–3 sets deciding when to split and dock (multi-set in MuJoCo/fast sim only; one physical set) |
| P9 | Physical hardware of the coupled transport (one set; real-robot mission not yet run as of 11-02) |

**Capacity superadditivity levels used in the tables:**
- **S0 — none.** Each unit carries alone and coupled capacity is the sum.
- **S1 — force/thrust threshold.** Any unit moves light objects. Heavy objects need several units, and force is roughly additive.
- **S2 — structural.** Coupling forms a holding structure (gripper, platform, joint compartment) that no unit has, but units may still
  carry something alone.
- **S3 — strict structural.** Single units carry nothing; capacity exists only in specific couplings. MASCOT is S3 *and* composition-graded.

In coalition-game terms, MASCOT's value function is v(H)=v(C)=v(A)=v(HC)=v(CA)=0, v(HA)=0.2355, v(HCA)=0.3855 > v(HA)+v(C). H and A are
strict complements, and C has value only together with both. Superadditive coalition values as such are classical (Shehory & Kraus 1998;
Vig & Adams 2006 discuss "super additive" environments). Gerkey & Matarić 2004 (§5.3) note that group utilities "are in general not sums
over individual utilities". The *concept* is therefore not new. Only its embodiment in a docking cargo bay is examined here.

## 3. Survey tables (one row per system; the fields requested)

Columns: **Coupling** = physical coupling type. **Cap.** = superadditivity level (S0–S3) with evidence. **Split units** = do they sense and
explore independently? **H/H** = heterogeneous or homogeneous. **Decision** = how split/merge is decided. **Task** = exploration / unknown
objects / limited communication. **HW** = hardware or simulation. **N** = team size.

### 3.1 Self-assembling swarms used for transport or retrieval

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **SWARM-BOT concept.** Mondada, Pettinaro, Guignard, Kwee, Floreano, Deneubourg, Nolfi, Gambardella, Dorigo, "Swarm-Bot: A New Distributed Robotic Concept," *Autonomous Robots* 17(2–3):193–221, 2004, [doi:10.1023/B:AURO.0000033972.50769.1c](https://doi.org/10.1023/B:AURO.0000033972.50769.1c) [META; concept summary SNIP]. Also Mondada et al., "The cooperation of swarm-bots," *IEEE RAM* 12(2):21–28, 2005, [doi:10.1109/MRA.2005.1458313](https://doi.org/10.1109/MRA.2005.1458313) [ABS] | Gripper grasps another s-bot's ring or an object | S1 (concept) | Yes. s-bots are autonomous; the concept is "10 to 30" connected s-bots [SNIP] | Hom. | n/a | n/a | HW | 10–30 (concept) |
| **Groß, Bonani, Mondada, Dorigo**, "Autonomous Self-Assembly in Swarm-Bots," *IEEE T-RO* 22(6):1115–1130, 2006, [doi:10.1109/TRO.2006.882919](https://doi.org/10.1109/TRO.2006.882919) [FULL abstract/intro] | "S-bots can either act independently or self-assemble into a swarm-bot by using their grippers" | n/a (assembly only) | Yes | Hom. | Engineered/evolved self-assembly controller | Self-assembly on varied terrain | HW | up to 16 |
| **Groß, Tuci, Dorigo, Bonani, Mondada**, "Object transport by modular robots that self-assemble," *ICRA 2006*, pp. 2558–2564, [doi:10.1109/ROBOT.2006.1642087](https://doi.org/10.1109/ROBOT.2006.1642087) [FULL] | s-bots grasp each other and/or the object | **S1.** "The task is such that it cannot be solved by a 1-module robot alone." The object is 813 g; "one s-bot alone was nearly incapable of moving the object", while 2–3 s-bots moved it | Yes. Modules are "autonomous in perception, control, action, and power" | Hom. | Self-organised grasping. The assembly NN was evolved in simulation; transport was hand-coded | Transport to a light-marked target; no exploration | HW | 1–3 per object; 6 modules |
| **Groß & Dorigo**, "Towards group transport by swarms of robots," *Int. J. Bio-Inspired Computation* 1(1/2), 2009, [doi:10.1504/IJBIC.2009.022770](https://doi.org/10.1504/IJBIC.2009.022770) [ABS] | Robots connect to each other and to the object | S1: "larger groups … make possible the transport of heavier objects" | Yes | Hom. | **Evolved** NN controllers | Transport only | Sim | up to 16 |
| **Nouyan, Groß, Bonani, Mondada, Dorigo**, "Teamwork in Self-Organized Robot Colonies," *IEEE Trans. Evol. Comput.* 13(4):695–711, 2009, [doi:10.1109/TEVC.2008.2011746](https://doi.org/10.1109/TEVC.2008.2011746) [FULL] | s-bots grasp the prey or s-bots already attached to it, forming "physically connected pulling structures" | **S1.** "The prey weighs 800 g and requires the cooperative effort of two or more s-bots to be moved" (constraint C1) | **Yes.** Each s-bot has an omnidirectional camera, IR and other sensors. Exploration is collective: robots random-walk, join and leave visual chains, and new chains form "in unexplored areas" | Hom. ("identical in hardware and control") | **Engineered**: a behaviour-based FSM with probabilistic chain joining. The Assemble and Transport sub-behaviours are NNs "synthesized by an evolutionary algorithm" | **Prey position unknown**; perception range small; communication "limited to a small set of simple signals that are locally broadcast" (LED colours, sound). One prey, known nest | HW, 5 m × 3 m arena | up to 12 |
| **Swarmanoid.** Dorigo et al. (37 authors), "Swarmanoid: A Novel Concept for the Study of Heterogeneous Robotic Swarms," *IEEE RAM* 20(4):60–71, 2013, [doi:10.1109/MRA.2013.2252996](https://doi.org/10.1109/MRA.2013.2252996) [FULL via the preprint [TR/IRIDIA/2011-014](https://iridia.ulb.ac.be/IridiaTrSeries/link/IridiaTr2011-014.pdf)] | Foot-bot gripper on a docking ring. Foot-bots self-assemble with each other or around a hand-bot, giving a "foot-hand-bot" | **S2/S3 for shelf retrieval.** The hand-bot "has no autonomous mobility on the ground" and can lift about 2 N ("the weight of a book"); foot-bots cannot climb. Only the composite retrieves shelf objects. Foot-bots can themselves transport floor objects | **Partly.** Eye-bots fly and explore; foot-bots form a "foot-bot chain" network and have two cameras plus range-and-bearing. The hand-bot cannot move alone. After return "the foot-hand-bot disassembles and its constituent robots wait" | **Het.** (3 types) | **Engineered** behavioural components (search → assemble → navigate → disassemble → climb → re-assemble) | **Search and retrieval in an unknown building.** Range-and-bearing comm 10 cm–5 m (foot/hand-bots) and up to 12 m (eye-bots). Demo: "a single shelf and book" | HW | multi-robot; per-type counts not stated in the TR; 3 foot-bots shown around one hand-bot |
| **Mergeable nervous systems.** Mathews, Christensen, O'Grady, Mondada, Dorigo, *Nature Communications* 8:439, 2017, [doi:10.1038/s41467-017-00109-2](https://doi.org/10.1038/s41467-017-00109-2) [PRIOR FULL] | Physical merge with a single "brain unit"; can split and self-heal | n/a (morphology and control, not cargo) | Yes. Each split root "already has all the knowledge it needs" | Hom. | Engineered rules | No cargo task | HW | 8 units in the Y-shape demo (PRIOR) |

### 3.2 Ground modular robots that reconfigure into carriers

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **SMORES-EP perception-driven autonomy.** Daudelin, Jing, Tosun, Yim, Kress-Gazit, Campbell, "An integrated system for perception-driven autonomy with modular robots," *Science Robotics* 3(23):eaat4983, 2018, [doi:10.1126/scirobotics.aat4983](https://doi.org/10.1126/scirobotics.aat4983), [arXiv:1709.05435](https://arxiv.org/abs/1709.05435) [FULL] | Electro-permanent magnets (90 N) | S2: capability by configuration ("Car", "Proboscis", …). Objects are grasped magnetically | **No.** "SMORES-EP modules have no sensors that allow them to gather information about their environment." "Modules can only drive independently in the vicinity of the sensor module, preventing the robot from operating as multiple disparate clusters" | Hom. modules + 1 sensor module | **Planned**: the high-level planner (from a task spec) "decides when and how to reconfigure". Reconfiguration plans "are created manually" | **Explore an unknown environment; find, retrieve and deliver objects to a drop-off zone** (Demo I). Central computer over WiFi | HW | one cluster (a few modules + sensor module) |
| **Jing, Tosun, Yim, Kress-Gazit**, "Accomplishing high-level tasks with modular robots," *Autonomous Robots* 42(7):1337–1354, 2018, [doi:10.1007/s10514-018-9738-1](https://doi.org/10.1007/s10514-018-9738-1), [arXiv:1712.02299](https://arxiv.org/abs/1712.02299) [FULL] | Same | **S2.** The "swerveLifter" uses four modules "as powered caster wheels" and can "lift and carry objects by driving underneath them": a waste bin moved from Pickup to Dropoff | No. An overhead camera tracks AprilTags | Hom. | **Planned**: LTL synthesis (LTLMoP) over a design library | Multi-part tasks; no team exploration | HW + sim | one robot |
| **STORM.** Feng, Liu, Pressgrove, Ben-Tzvi, "Autonomous Alignment and Docking Control for a Self-Reconfigurable Modular Mobile Robotic System," *Robotics* 13(5):81, 2024, [doi:10.3390/robotics13050081](https://doi.org/10.3390/robotics13050081) [ABS; load-carrier role SNIP] | Active docking between locomotion, manipulation and "load carrier" modules | S2? A search snippet says the load carrier is for "carrying and transporting packages" and locomotion modules dock to it [SNIP, unverified] | Not verified | Het. | Docking control (Lyapunov + optimisation path planning); task-level decision not described | Docking only | HW + sim | few modules |
| **SMC Rover / Super-Mechano Colony.** Kawakami, Torii, Motomura, Hirose, "SMC rover: planetary rover with transformable wheels," *SICE 2002*, pp. 157–162, [doi:10.1109/SICE.2002.1195203](https://doi.org/10.1109/SICE.2002.1195203) [ABS]. Damoto, Kawakami, Hirose, "Study of Super-Mechano Colony: concept and basic experimental set-up," *Advanced Robotics* 15(4):391–408, 2001, [doi:10.1163/156855301750398329](https://doi.org/10.1163/156855301750398329) [ABS] | Wheel units dock to a main body; colony child-machines grasp a stud on the mother-ship | Not cargo. The main body's mobility comes from the detachable wheel units ("Uni-Rovers") | **Yes (child rovers)**: wheel units "are detachable and able to work as child rovers"; they have arms for sampling | **Het.** (main body + Uni-Rovers) | Not stated in abstracts | Planetary rover concept; basic experiments | HW trial models | 1 body + several wheels; colony test-bed 12 + 1 |
| **LIMMS.** Zhu, Fernandez, Togashi, Liu, Hong, "Feasibility Study of LIMMS, A Multi-Agent Modular Robotic Delivery System with Various Locomotion and Manipulation Modes," *UR 2022*, pp. 30–37, [doi:10.1109/UR55393.2022.9826272](https://doi.org/10.1109/UR55393.2022.9826272), [arXiv:2208.11252](https://arxiv.org/abs/2208.11252) [ABS] | Latches on both ends of each unit; "multiple LIMMS can latch onto a single box and behave like a legged robotic system where the package is the body" | S2 (the payload becomes the chassis) | Units have wheels; sensing not described | Hom. | Not described | Last-mile delivery | HW prototype + sim | multiple units per box |
| **Ozkan-Aydin & Goldman**, "Self-reconfigurable multilegged robot swarms collectively accomplish challenging terradynamic tasks," *Science Robotics* 6(56):eabf1628, 2021, [doi:10.1126/scirobotics.abf1628](https://doi.org/10.1126/scirobotics.abf1628) [FULL] | Passive magnetic connectors; chains of quadrupeds | **S1.** "A single robot could easily carry objects (up to m = 250 g …) … As the mass of the object was increased, a single robot began to struggle"; chains also cross obstacles | Partly. Each robot has "two touch and one light sensors" (light seeking) | Hom. | **Engineered**: a stuck robot turns on an aid light, and a helper finds it and links | Terrain traversal + object transport; no exploration of unknowns | HW | 2–3 per task |
| **MobiDock.** Nguyen, Nguyen, Tran, Mac, Nguyen, Ly, Ta, [arXiv:2510.27178](https://arxiv.org/abs/2510.27178) (2025, IROS 2026 submission) [ABS] | AprilTag-guided docking + threaded screw lock of two mobile manipulators | S2 (one bimanual platform). The docked form beats two independently cooperating robots on RMS acceleration, jerk, angular precision and task time | Each robot independent (sensing not described) | Hom. | Commanded/planned | Cooperative object transport, manipulation | HW | 2 |
| **Fischer, Flögel, Hohmann**, "Rendezvous and Docking of Mobile Ground Robots for Efficient Transportation Systems," [arXiv:2602.19862](https://arxiv.org/abs/2602.19862) (2026) [ABS] | In-motion docking of two omnidirectional robots | S0/S2 (in-motion transfer of goods). "19.75 % more time- and 21.04 % energy-efficient compared to a non-coupling approach in a logistic scenario" | Yes (independent robots) | Hom. | **Planned**: central MPC | Logistics, known goods | HW + sim | 2 |
| **Wang, Su, Li, Li, Liang, Liu**, "Aggregating Single-wheeled Mobile Robots for Omnidirectional Movements," *IROS 2023*, [arXiv:2308.03328](https://arxiv.org/abs/2308.03328) [ABS] | Magnets; modules aggregate and encage an object | S2 (caging) | Single modules navigate | Hom. | Optimisation-based wheel headings | Collaborative transport | HW + sim | 6 |
| **Morphogenetic Assembly.** Meng, Zhao, Zhao, Zeng, Zhou, Wang, He, *ICRA 2026*, [arXiv:2602.10561](https://arxiv.org/abs/2602.10561) [ABS] | An external mobile manipulator assembles structural, joint and wheeled modules | n/a (morphology, not cargo) | — | Het. | **Planned** (bidirectional heuristic search + A*) | Assembly + control | Sim (abstract) | — |
| **MoonBot.** Uno et al., "MoonBot: Modular and On-Demand Reconfigurable Robot Toward Moon Base Construction," IEEE T-FR (accepted), [arXiv:2512.21853](https://arxiv.org/abs/2512.21853) [ABS]. Mishra et al., "Distributed Multi Robot Lunar Cargo Transportation via Phase Decomposed Reinforcement Learning," IROS 2026 (accepted), [arXiv:2607.00160](https://arxiv.org/abs/2607.00160) [ABS] | Reconfigurable modules (limbs, wheels) with connectors | S1/S2 ("infrastructural component transportation"; cooperative cargo transport with "strong payload-induced coupling") | Not verified | Het. modules | Learned **control** of lift/transport/place phases. Reconfiguration decisions are not learned | Construction and cargo; no exploration of unknowns | HW (JAXA facility) + sim | few units |

### 3.3 Independent vehicles that couple through the payload (closest "carry only together" hardware)

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **Tri-ATHLETE.** Heverly, Matthews, Frost, McQuin, "Development of the Tri-ATHLETE Lunar Vehicle Prototype," *Proc. 40th Aerospace Mechanisms Symposium*, 2010, [JPL PDF](https://www-robotics.jpl.nasa.gov/media/documents/Heverly_2010_AMS_Tri-ATHLETE.pdf) [FULL]. Background: Wilcox et al., "Athlete: A cargo handling and manipulation robot for the moon," *J. Field Robotics* 24(5):421–434, 2007, [doi:10.1002/rob.20193](https://doi.org/10.1002/rob.20193) [META] | Two three-legged vehicles "combine on either side of a structural pallet, using a generic hook and pin interface, to form a single six legged system" (master/slave) | **S3 via an external pallet.** "These vehicles can function independently to traverse without cargo." The pair carries 500 kg (each vehicle 720 kg), then undocks, "leaving the pallet and payload behind" | **Yes for mobility and sensing** (12 stereo camera pairs, IMU, GPS per vehicle). Exploration is not part of the task | Hom. (identical halves) | **Human/ground-commanded** ("communicating with ground systems"); autonomy level not stated | Cargo offloading from a mock lander and transport; known cargo | HW, 3-week field test (2009) | 2 |
| **Axel / DuAxel (JPL).** Nesnas et al., "Axel and DuAxel rovers for the sustainable exploration of extreme terrains," *J. Field Robotics* 29(4):663–685, 2012, [doi:10.1002/rob.21407](https://doi.org/10.1002/rob.21407) [META]. [JPL news 2020-10-13](https://www.jpl.nasa.gov/news/this-transforming-rover-can-explore-the-toughest-terrain) [FULL quotes] | Two Axels dock to a central module. Concept: "three Axels could dock to two payloads … creating a 'train' of Axels capable of transporting many payloads" | S2 (concept). Docking gives untethered 4-wheel mobility. Payload trains are a concept statement only | **Partly.** After anchoring, "the forward half undocks" and rappels on a tether; "Axel then autonomously maneuvered down steep and rocky slopes" | Hom. Axels + central module | Split triggered at a hazard (operator role not stated) | Extreme-terrain science access | HW field test (Mojave, 2019) | 2 + module |
| **Krawciw et al.**, "Sharing the Load: Autonomous Multi-Rover Cargo Transport," [arXiv:2510.18766](https://arxiv.org/abs/2510.18766) (2025; submitted to IEEE T-FR) [ABS] | "A custom cargo coupling decouples the kinematics of each vehicle while fully supporting the cargo's mass" | S1/S2: "using two, smaller LUVs to carry cargo together would provide high capacity" | Yes (each rover lidar teach-and-repeat) | Hom. | **Planned**: distributed MPC; known routes | Lunar logistics; no exploration | HW (two 800 kg rovers, 475 kg cargo) | 2 |
| **Ford modular delivery robots.** J. Galin (Ford Global Technologies LLC), US 11,724,897 B2, "Systems and methods for self-loading a modular robot into a delivery vehicle," filed 2021-03-15, granted 2023-08-15, [Google Patents](https://patents.google.com/patent/US11724897B2/en) [FULL relevant passages] | Claim 1: "two or more robots configured to be releasably coupled to one another", each with modular containers and a base; a locking system couples them | **S2.** Two coupled robots "may work together to receive a fourth package … having a size up to the maximum size of the sum of the compartments". Each robot also carries alone | Yes. The base has "sensors and/or cameras for self-driving"; no exploration | Hom. | n/a (patent) | Warehouse-to-van loading, known packages | Patent only (no evaluation) | 2+ |

### 3.4 Aerial modular robots

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **ModQuad.** Saldaña, Gabrich, Li, Yim, Kumar, "ModQuad: The Flying Modular Structure that Self-Assembles in Midair," *ICRA 2018*, pp. 691–698, [doi:10.1109/ICRA.2018.8461014](https://doi.org/10.1109/ICRA.2018.8461014) [FULL] | NdFeB magnets on cuboid frames; face-to-face docking in flight | S1 (thrust additive). Each module is a 27 g Crazyflie with a 15 g payload and a 7 g frame. The paper motivates bridges and platforms | Modules fly alone; pose from **VICON** (no onboard exteroception) | Hom. | Docking commanded; decentralised attitude control | Assembly demo | HW | a few |
| **Flying Gripper.** Gabrich, Saldaña, Kumar, Yim, "A Flying Gripper Based on Cuboid Modular Robots," *ICRA 2018*, pp. 7024–7030, [doi:10.1109/ICRA.2018.8460682](https://doi.org/10.1109/ICRA.2018.8460682) [FULL abstract] | Edge-to-edge magnetic hinges; "four one degree of freedom (DOF) connections results in a one DOF four-bar linkage that can be used to grasp external objects" | **S2** (the gripper exists only in the assembly) | "Pairs of modules are able to fly independently" | Hom. | Commanded | Grasp and hover with an object | HW | 4 |
| **ModQuad-Vi.** Li, Gabrich, Saldaña, Das, Kumar, Yim, *ICRA 2019*, pp. 346–352, [doi:10.1109/ICRA.2019.8794056](https://doi.org/10.1109/ICRA.2019.8794056) [FULL intro]. Also ModQuad-DoF (Gabrich, Li, Yim, *ICRA 2020*, pp. 8267–8273, [doi:10.1109/ICRA40945.2020.9196735](https://doi.org/10.1109/ICRA40945.2020.9196735)) [META]; in-flight disassembly (Saldaña, Gupta, Kumar, *RA-L* 4(4):3410–3417, 2019, [doi:10.1109/LRA.2019.2926680](https://doi.org/10.1109/LRA.2019.2926680)) [META]; H-ModQuad (Xu, D'Antonio, Saldaña, *ICRA 2021*, pp. 190–196, [doi:10.1109/ICRA48506.2021.9561016](https://doi.org/10.1109/ICRA48506.2021.9561016)) [META] | Vision-based docking | S1 | **Yes.** Onboard camera, GPS, Odroid. Modules "rapidly move in cluttered environments, flying as individual modules. When at a desired location, they coordinate to form temporary structures" | Hom. (H-ModQuad: heterogeneous rotor tilts) | Commanded | Docking demo; cargo lifting cited as an application | HW | 2 |
| **Distributed Flight Array.** Oung, Bourgault, Donovan, D'Andrea, *ICRA 2010*, pp. 601–607, [doi:10.1109/ROBOT.2010.5509882](https://doi.org/10.1109/ROBOT.2010.5509882) [ABS]; Oung & D'Andrea, *Mechatronics* 21(6):908–917, 2011, [doi:10.1016/j.mechatronics.2010.08.003](https://doi.org/10.1016/j.mechatronics.2010.08.003) [META] | Single-propeller hexagonal modules "able to drive, dock with their peers, and fly in a coordinated fashion" | **S3 for flight** (a module "is not able to fly by itself", per ModQuad's related work, secondary). Payload capability scales with docked modules (same source) | Drive alone, "minimal sensory input"; no exploration | Hom. | Engineered | Flight demo | HW | array |
| **LEGION.** Sugihara, Kitagawa, Li, Li, Nishio, Okada, Zhao, "Self-assembling Modular Aerial Robot for Versatile Aerial Tasks," [arXiv:2605.19431](https://arxiv.org/abs/2605.19431) (2026) [ABS] | Joint-equipped docking at both ends; in-flight self-assembly | S2. "Morphological switching between nimble individual flight and collective articulated manipulation", including "grasping, and carrying" | Units fly alone | Hom. | Not learned | Aerial manipulation | HW (incl. outdoor) | several |
| **Shapeshifter.** Tagliabue, Schneider, Pavone, Agha-mohammadi, "Shapeshifter: A Multi-Agent, Multi-Modal Robotic Platform for Exploration of Titan," *IEEE Aerospace Conf. 2020*, pp. 1–13, [doi:10.1109/AERO47225.2020.9172739](https://doi.org/10.1109/AERO47225.2020.9172739), [arXiv:2002.00515](https://arxiv.org/abs/2002.00515) [FULL] | Magnetic docking of palm-size "Cobots" into a rolling sphere, a flight array or a torpedo | S1. A flight array can "lift and carry heavy objects, such as the portable Home-base", which "is not equipped with any means of locomotion". But "a single Cobot could carry more than 20 kg of samples" | **Yes.** "Each Cobot can autonomously fly … for exploration, mapping and sample collecting"; camera + IMU (VIO), mesh radio | Hom. Cobots + passive Home-base | Not specified (mission concept) | **Exploration of Titan** (caves, cryovolcano); comm mesh | **Concept**; 2-Cobot prototype (flying, docking, rolling). Transport not demonstrated | 12 envisioned |
| **UESTC reconfigurable UAV.** Zhao, Li, Lu, Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent reinforcement learning," *Mechatronics* 101:103206, 2024, [doi:10.1016/j.mechatronics.2024.103206](https://doi.org/10.1016/j.mechatronics.2024.103206) [PRIOR SNIP]. Lu, Wu, Zhao, Li, DMADDPG, *ICRA 2024*, pp. 10574–10580, [doi:10.1109/ICRA57147.2024.10611422](https://doi.org/10.1109/ICRA57147.2024.10611422) [PRIOR ABS] | In-air self-assembly/disassembly of UAV modules | Likely S1 (cooperative transportation; unverified) | Modules fly alone | Hom. | **Learned** navigation/transport (MADDPG variants). Whether the split decision is learned is unverified | Transport, navigation | HW + sim | few |

### 3.5 Modular vehicles, pods and boats (couple and decouple en route)

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **NEXT modular pods** (Next Future Transportation / Next Modular Vehicles). [electrive.com, 2018-02-12](https://www.electrive.com/2018/02/12/dubai-tests-driverless-electric-pods-can-coupled) [news, fetched] | Pods "can couple or detach to form a longer vehicle, even while in motion using an array of cameras and electromechanical features" | **S0.** "Each pod can carry up to ten passengers" | Each pod drives alone; no exploration | Hom. | Not published | Urban transit | HW prototypes (Dubai test, Feb 2018) | fleet |
| **Liu, Chen, Wang**, "Alleviating bus bunching via modular vehicles," *Transportation Research Part B* 189:103051, 2024, [doi:10.1016/j.trb.2024.103051](https://doi.org/10.1016/j.trb.2024.103051) [ABS] | Modular autonomous vehicles "split and merge en route" | S0 (capacity constraints per vehicle) | n/a | Hom. | **Learned**: a customised DQN optimises the split/merge strategy (per vehicle) | Transit on a known line | Sim | fleet |
| **Chen, Li, Zhou**, "Operational design for shuttle systems with modular vehicles under oversaturated traffic: Discrete modeling method," *TR-B* 122:1–19, 2019, [doi:10.1016/j.trb.2019.01.015](https://doi.org/10.1016/j.trb.2019.01.015) [META]. **Zhou, Li, Ma, Long, Li**, "Modular vehicle routing problem: Applications in logistics," *TR-E* 197:104022, 2025, [doi:10.1016/j.tre.2025.104022](https://doi.org/10.1016/j.tre.2025.104022) [PRIOR ABS] | Dock/split during a trip ("MVs can either serve customers independently or dock with other MVs to form a platoon") | S0 (cost per unit falls, capacity additive) | n/a | Hom. | **Planned** (optimisation; MILP + Tabu search) | Known demand | Sim | fleet |
| **TEMP robotic boats.** Paulos, Eckenstein, Tosun, Seo, Davey, Greco, Kumar, Yim, "Automated Self-Assembly of Large Maritime Structures by a Team of Robotic Boats," *IEEE T-ASE* 12(3):958–968, 2015, [doi:10.1109/TASE.2015.2416678](https://doi.org/10.1109/TASE.2015.2416678) [ABS] | "Identical self-propelled robotic boats autonomously dock together and form connected structures" (active connectors) | S2 (floating platform) | Boats move alone; exploration none | Hom. | **Planned**: assembly plans for "operator-specified target configurations" | Structure building | HW (0.5 m boats) | fleet |
| **Roboat.** Mateos, Wang, Gheneti, Duarte, Ratti, Rus, "Autonomous Latching System for Robotic Boats," *ICRA 2019*, pp. 7933–7939, [doi:10.1109/ICRA.2019.8793525](https://doi.org/10.1109/ICRA.2019.8793525) [ABS]; Wang et al., "Roboat III," *J. Field Robotics* 40(8):1996–2009, 2023, [doi:10.1002/rob.22237](https://doi.org/10.1002/rob.22237) [ABS] | Ball-and-socket latch; boats "link and join multiple boats into one unit … as well as autonomously self-detach to perform individual tasks" | **S0** for cargo (each boat transports people and goods; Roboat III up to 1000 kg). Coupling builds bridges and stages | Yes (LiDAR, camera, IMU per boat) | Hom. | Vision-based latching control; when to couple not addressed | Urban waterways | HW | 2 in latching tests |

### 3.6 Marsupial teams (a carrier ferries scouts)

| System, citation [verif.] | Coupling | Cap. | Split units | H/H | Decision | Task | HW | N |
|---|---|---|---|---|---|---|---|---|
| **Murphy et al.**, "Marsupial-like mobile robot societies," *Agents '99*, pp. 364–365, [doi:10.1145/301136.301236](https://doi.org/10.1145/301136.301236) [ABS] | Dispensing agent carries passenger agents | S0 for cargo (coupling transports robots) | Yes (passengers) | Het. | Heuristics from "environmental and task constraints"; human in the loop | USAR | not checked | 1 + passengers |
| **Scout/Ranger.** Hougen et al., "A miniature robotic system for reconnaissance and surveillance," *ICRA 2000*, vol. 1, pp. 501–507, [doi:10.1109/ROBOT.2000.844104](https://doi.org/10.1109/ROBOT.2000.844104) [ABS]; Stoeter et al., *RAS* 40(2–3):173–183, 2002, [doi:10.1016/S0921-8890(02)00242-7](https://doi.org/10.1016/S0921-8890(02)00242-7) [META] | Rangers launch scouts ("by tossing or launching") | S0 | Yes. Scouts have "multiple sensing capabilities" | Het. | Humans and/or rangers | Reconnaissance | HW | many scouts |
| **De Petris et al.**, "Marsupial Walking-and-Flying Robotic Deployment for Collaborative Exploration of Unknown Environments," *SSRR 2022*, pp. 188–194, [doi:10.1109/SSRR56537.2022.10018768](https://doi.org/10.1109/SSRR56537.2022.10018768) [PRIOR ABS] | ANYmal carries a drone | S0 | Yes | Het. | **Planned**: graph search for where and when to deploy | Exploration of unknown space | HW | 2 |
| **Lee, Best, Hollinger**, "Optimal Sequential Stochastic Deployment of Multiple Passenger Robots," *ICRA 2021*, pp. 8934–8940, [doi:10.1109/ICRA48506.2021.9561059](https://doi.org/10.1109/ICRA48506.2021.9561059); "Stochastic Assignment for Deploying Multiple Marsupial Robots," *MRS 2021*, pp. 75–82, [doi:10.1109/MRS50823.2021.9620693](https://doi.org/10.1109/MRS50823.2021.9620693) [PRIOR ABS] | Carrier deploys passengers (one-way) | S0 | Yes | Het. | **Planned** (SSAP thresholds; MCTS) | Exploration (SubT data) | Sim / data | 1–several carriers |
| **RIMRES.** Roehr, Cordes, Kirchner, "Reconfigurable Integrated Multirobot Exploration System (RIMRES)…," *J. Field Robotics* 31(1):3–34, 2014 (online 2013), [doi:10.1002/rob.21477](https://doi.org/10.1002/rob.21477) [ABS] | Common electromechanical interface; a legged scout docks onto a wheeled rover; immobile payload items | S0 (the rover carries payload items itself) | Yes (scout) | Het. | "Semiautonomous cooperative actions as well as full manual control by a mission operator" | Lunar crater exploration | HW | rover + scout + payloads |

### 3.7 Coupling for mobility only (no cargo capability from coupling)

| System, citation [verif.] | What coupling gives | Split units | H/H | HW |
|---|---|---|---|---|
| **Millibots.** Navarro-Serment, Grabowski, Paredis, Khosla, "Millibots," *IEEE RAM* 9(4):31–40, 2002, [doi:10.1109/MRA.2002.1160069](https://doi.org/10.1109/MRA.2002.1160069) [ABS]; Grabowski et al., "Heterogeneous Teams of Modular Robots for Mapping and Exploration," *Autonomous Robots* 8(3):293–308, 2000, [doi:10.1023/A:1008933826411](https://doi.org/10.1023/A:1008933826411) [META]; Brown, Vande Weghe, Bererton, Khosla, "Millibot trains for enhanced mobility," *IEEE/ASME T-Mech* 7(4):452–461, 2002, [doi:10.1109/TMECH.2002.806226](https://doi.org/10.1109/TMECH.2002.806226) [ABS] | The train climbs stairs and crosses large obstacles (prototype; six modules under construction) | **Yes.** Heterogeneous sensing robots map and explore as a team | Het. (sensing) | HW |
| **Gunryu.** Hirose, Shirasu, Fukushima, *RAS* 17(1–2):107–118, 1996, [doi:10.1016/0921-8890(95)00066-6](https://doi.org/10.1016/0921-8890(95)00066-6) [META] | A cooperative robot "composed of autonomous segments" (mobility) | Yes (autonomous segments) | Hom. | not checked |
| **JL-2.** Wang, Yu, Zhang, *IJARS* 7(1), 2010, [doi:10.5772/7256](https://doi.org/10.5772/7256) [ABS] | Docked robots form a motorised spherical joint "to enhance the locomotion capability"; each robot also moves and grasps alone | Yes (sonar docking guidance) | Hom. | HW |
| **REPLICATOR / SYMBRION.** Kernbach et al., "Symbiotic robot organisms" (REPLICATOR and SYMBRION projects), *PerMIS '08*, pp. 62–69, [doi:10.1145/1774674.1774685](https://doi.org/10.1145/1774674.1774685) [ABS]; module roles [SNIP] | Organisms of docked robots; per the snippet, the Active Wheel "carry[ies] and transport[s] an organism" | Swarm mode explores (random walk), organism mode cooperates [SNIP] | Het. (Backbone, Scout, Active Wheel) [SNIP] | HW |
| **O'Grady, Groß, Christensen, Dorigo**, "Self-assembly strategies in a group of autonomous mobile robots," *Autonomous Robots* 28(4):439–455, 2010, [doi:10.1007/s10514-010-9177-0](https://doi.org/10.1007/s10514-010-9177-0) [FULL]; O'Grady et al., ECAL 2005, LNCS pp. 272–281, [doi:10.1007/11553090_28](https://doi.org/10.1007/11553090_28) [META] | Hill/hole crossing. "Letting the system choose when and if to self-assemble": the response strategy beats pre-emptive assembly unless difficult hills are common (break-even α ≈ 0.457) | Yes | Hom. | HW |
| **PuzzleBots.** Yi, Sycara, Temel, "Reconfigurable Robot Control Using Flexible Coupling Mechanisms," *RSS 2023*, [arXiv:2306.16265](https://arxiv.org/abs/2306.16265) [ABS] | Soft-anchor couple/decouple with MPC; structures, no cargo | Yes | Hom. | HW + sim |

### 3.8 Decision-level analogues without physical cargo coupling (details in the earlier notes)

- **Butler & Fabricant**, "Reconfigurable Teams: Cooperative Goal Seeking with Self-Reconfigurable Robots," *DARS 8*, Springer 2009, pp. 417–428, [doi:10.1007/978-3-642-00644-9_37](https://doi.org/10.1007/978-3-642-00644-9_37) [FULL].
  - Abstract "blobs" split for parallel exploration and merge to gain capability. Step height st_max = q/3 and sensing radius both grow with module count q.
  - "We assume that all blobs can communicate with each other throughout the environment through wireless means."
  - Simulation only; reactive, engineered rules.
  - Follow-up: Butler & Hays, "Task allocation for reconfigurable teams," *RAS* 68:59–71, 2015, [doi:10.1016/j.robot.2015.02.001](https://doi.org/10.1016/j.robot.2015.02.001) [META; PRIOR SNIP].
- **Boehme & Hollinger**, "Teamformer: Scalable Heterogeneous Multi-Robot Team Formation," *ICRA 2026*, pp. 495–502, [doi:10.1109/ICRA57385.2026.11696548](https://doi.org/10.1109/ICRA57385.2026.11696548) [PRIOR FULL + code].
  - A PPO policy chooses which capability composition each team should have, by splitting chains or joining teams.
  - Teams are logical (co-located, one shared position). Hardware is Robotarium robots that do not dock; targets are globally known.
- **Pathak et al.**, NeurIPS 2019, [arXiv:1902.05546](https://arxiv.org/abs/1902.05546) [PRIOR ABS]. A learned link-up action for simulated limb morphologies; no cargo.

### 3.9 Homogeneous cooperative transport and coalition models (comparison class)

| Work, citation [verif.] | Mechanism | Coalition requirement | Exploration / comm | HW | N |
|---|---|---|---|---|---|
| **Gerkey & Matarić**, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems," *IJRR* 23(9):939–954, 2004, [doi:10.1177/0278364904045564](https://doi.org/10.1177/0278364904045564) [FULL §5.3–5.4] | Taxonomy. ST-MR-IA = coalition formation; ST-MR-TA = "coalition formation and scheduling" | Example: package delivery where "the size of each package … determines the number of robots required to carry it" | — | — | — |
| **Chen, Gauci, Li, Kolling, Groß**, "Occlusion-Based Cooperative Transport with a Swarm of Miniature Mobile Robots," *IEEE T-RO* 31(2):307–321, 2015, [doi:10.1109/TRO.2015.2400731](https://doi.org/10.1109/TRO.2015.2400731) [ABS] | Robots "only push the object at positions where the direct line of sight to the goal is occluded"; "neither explicit communication nor specific manipulation mechanisms"; proven for convex objects | Many small robots per large object | No exploration; goal must be visible | HW (e-puck) | 20; 43/45 trials succeeded |
| **Rubenstein, Cabrera, Werfel, Habibi, McLurkin, Nagpal**, "Collective transport of complex objects by simple robots: theory and experiments," *AAMAS 2013*, pp. 47–54, [IFAAMAS PDF](https://www.ifaamas.org/Proceedings/aamas2013/docs/p47.pdf) [FULL abstract] | Each agent "acts independently without explicit coordination"; it knows only the target direction | Team size free | Partially observable goals | HW (two platforms incl. Kilobots) | up to 100 |
| **Wang & Schwager**, "Force-Amplifying N-robot Transport System (Force-ANTS) for cooperative planar manipulation without communication," *IJRR* 35(13):1564–1586, 2016, [doi:10.1177/0278364916667473](https://doi.org/10.1177/0278364916667473) [ABS] | Robots attach to the object; followers amplify the leader's force from local motion measurements | Heavy objects | No comm | HW (4 custom robots) + sim (1000) | 4 / 1000 |
| **Kube & Bonabeau**, "Cooperative transport by ants and robots," *RAS* 30(1–2):85–101, 2000, [doi:10.1016/S0921-8890(99)00066-4](https://doi.org/10.1016/S0921-8890(99)00066-4) [SNIP] | Box pushing with ant-like recruitment and realignment | Large prey/box | Local | HW | not checked |
| **Ijspeert, Martinoli, Billard, Gambardella**, "Collaboration Through the Exploitation of Local Interactions in Autonomous Collective Robotics: The Stick Pulling Experiment," *Autonomous Robots* 11(2):149–171, 2001, [doi:10.1023/A:1011227210047](https://doi.org/10.1023/A:1011227210047) [SNIP] | Pulling a stick "requires the collaboration of two robots" | k = 2 | Robots search the arena | HW (Khepera) + sim | 2–6 |
| **Nouyan et al. 2009** (row in 3.1) [FULL] | Self-assembled pulling | ≥ 2 s-bots per 800 g prey | Unknown prey position, LED signals | HW | ≤ 12 |
| **Abou-Samah, Tang, Bhatt, Krovi**, "A kinematically compatible framework for cooperative payload transport by nonholonomic mobile manipulators," *Autonomous Robots* 21(3):227–242, 2006, [doi:10.1007/s10514-005-9717-9](https://doi.org/10.1007/s10514-005-9717-9) [META] | Several mobile manipulators carry a common payload (no robot-to-robot docking) | Common payload | — | — | — |
| **Vig & Adams**, "Multi-robot coalition formation," *IEEE T-RO* 22(4):637–649, 2006, [doi:10.1109/TRO.2006.878948](https://doi.org/10.1109/TRO.2006.878948) [ABS]; **Shehory & Kraus**, "Methods for task allocation via agent coalition formation," *Artificial Intelligence* 101(1–2):165–200, 1998, [doi:10.1016/S0004-3702(98)00045-9](https://doi.org/10.1016/S0004-3702(98)00045-9) [META]; **Korsah, Stentz, Dias**, *IJRR* 32(12):1495–1512, 2013, [doi:10.1177/0278364913496484](https://doi.org/10.1177/0278364913496484) [META] | Coalition-formation algorithms (auction / negotiation) for ST-MR tasks | Generic | — | HW + sim (Vig & Adams) | — |
| **Tuci, Alkilabi, Akanyeti**, "Cooperative Object Transport in Multi-Robot Systems: A Review of the State-of-the-Art," *Frontiers in Robotics and AI* 5:59, 2018, [doi:10.3389/frobt.2018.00059](https://doi.org/10.3389/frobt.2018.00059) [ABS] | Review: pushing-only, grasping, caging | — | — | — | — |
| **Learned coalition decision layer** [PRIOR]: Bezerra, dos Santos, Park, [arXiv:2412.20397](https://arxiv.org/abs/2412.20397) (MAPPO, tasks needing L robots, online tasks, view and comm ranges); Shibata et al., [arXiv:2212.02692](https://arxiv.org/abs/2212.02692) (MARL task allocation for cooperative transport; objects heavier than one robot need a coalition) | Virtual coalitions (co-location) | k-robot tasks | Online tasks, range-limited comm (Bezerra) | Sim | — |

## 4. (a) Is the user's belief true?

**Verdict.** As worded ("robots which can both carry/load as one unit AND split into independent explorers barely exist"), the belief is
**not supported**. Coupled transport by robots that also act individually is an established line of work:
- swarm-bots (2004–2009, hardware, up to 12–16 robots);
- Swarmanoid (2011–2013, hardware, heterogeneous);
- Tri-ATHLETE (2009–2010, hardware field test);
- chainable quadrupeds (2021);
- LIMMS, MobiDock, Krawciw et al. and the Ford patent (2021–2026).

Split units *exploring* is present in s-bots (chain-based search for an unknown prey), Swarmanoid (eye-bots and foot-bot chains), DuAxel (a
tethered Axel explores a slope) and Shapeshifter (Cobots map and sample, but only as a concept).

The belief **is true in a precise, narrower form**. No verified system has all of P1–P7 at once. The gap matrix lists the closest systems
(Y = yes, N = no, ~ = partly or only in concept; definitions in section 2):

| Closest system | P1 all drive | P2 all sense/explore | P3 zero single capacity | P4 composition-graded bay of the units themselves, multi-object | P5 heterogeneous complements | P6 autonomous split/dock | P7 find-load-deliver unknown classes, short radio | P9 HW |
|---|---|---|---|---|---|---|---|---|
| Swarmanoid (2013) | ~ (hand-bot cannot drive) | ~ (hand-bot cannot explore) | ~ (composite needed for shelf retrieval only; foot-bots transport floor objects) | N (one ≤2 N object in the hand-bot's gripper) | Y | Y (engineered) | ~ (unknown building, short-range comm; single shelf and book, no size classes) | Y |
| s-bots: Nouyan 2009, Groß 2006 | Y | Y | ~ (S1: heavy prey needs ≥2) | N (pull or push one object) | N | Y (engineered + evolved sub-controllers) | ~ (unknown prey position, local signals; one prey) | Y |
| Tri-ATHLETE (2010) | Y | ~ (cameras, but no exploration task) | Y (via an external pallet) | N (one pairing; the pallet is the "bay") | N | N (ground-commanded) | N | Y |
| SMORES-EP (2018) | Y | N ("no sensors"; cannot run "as multiple disparate clusters") | ~ (swerveLifter) | ~ (configuration library; one object) | N | Y (planned/synthesised) | ~ (explore, find, deliver objects; one robot, WiFi to a central PC) | Y |
| Shapeshifter (2020) | Y | Y | N (one Cobot carries > 20 kg samples) | N | N | ~ (concept) | ~ (exploration concept) | N (transport not built) |
| Ford US 11,724,897 B2 | Y | ~ (self-driving sensors; no exploration) | ~ (only large packages need two) | ~ (joint compartment of the robots' own containers) | N | N | N | N (patent) |
| DuAxel (2012/2020) | ~ (split Axel tethered) | ~ | N (coupling gives mobility; payload "train" is a concept) | N | N | ~ | N | Y |
| Krawciw et al. (2025) | Y | Y (lidar) | ~ | N (cargo coupling) | N | N (known routes) | N | Y |
| Marsupial (Scout/Ranger, De Petris, RIMRES) | ~ | Y | N (carrier carries alone) | N | Y | ~ (human / planned) | ~ (exploration, no carrying by coupling) | Y |
| Modular pods/buses (NEXT, Liu 2024, MVRP) | Y | N | N (S0) | N | N | ~ (Liu: learned DQN, sim) | N | ~ |

**What each closest system lacks, in one line:**
- **Swarmanoid**: no cargo bay and no composition-graded capacity. The object is held by the gripper of a robot that cannot move on the ground.
- **s-bots**: force-additive dragging of a single prey by identical robots, with no loading.
- **Tri-ATHLETE**: identical halves, an external pallet as the bay, operator commanding, and no exploration or unknown objects.
- **SMORES-EP**: modules cannot sense, so the robot cannot split into explorers.
- **Shapeshifter**: identical units with standalone carrying capacity, and transport never built.
- **Ford patent**: identical units that each carry; no exploration and no evaluation.

## 5. (b) Narrowest defensible novelty statement, and claims to avoid

**One-sentence statement (recommended):**

> To our knowledge, MASCOT is the first modular robot set in which every module drives and senses on its own and serves as an independent
> explorer, while cargo can be carried only by docked trains that contain both end modules, in a bay formed by the modules themselves whose
> size class is set by the composition (H–A 0.2355 m, H–C–A 0.3855 m), and which uses this to autonomously find, load and deliver unknown
> boxes of several size classes under short-range radio.

Keep the evidence qualifier next to it: hardware is one physical set, and results for two to three sets come from MuJoCo and the
calibrated fast simulator. If a reviewer-safe variant without "first" is preferred, use: "We are not aware of a prior system that
combines …".

**Claims we must NOT make (and the work that blocks each):**
1. *"First self-assembling / reconfigurable robots for object transport."* Blocked by:
   - Groß et al. ICRA 2006;
   - Nouyan et al. 2009;
   - Swarmanoid 2013;
   - Jing et al. 2018 (swerveLifter);
   - Gabrich et al. ICRA 2018 (flying gripper);
   - LEGION 2026.
2. *"First robots that split to explore and merge to carry/transport."* Blocked by:
   - Nouyan et al. 2009;
   - Swarmanoid 2013;
   - Tri-ATHLETE 2010 ("act individually or physically connect … to transport");
   - Shapeshifter 2020 (concept);
   - Roboat 2019 ("join … into one unit … self-detach to perform individual tasks").
3. *"First coupling that creates a capability no single unit has" / "emergent carrying capacity is new."* Blocked by:
   - Groß 2006 ("cannot be solved by a 1-module robot alone");
   - Nouyan 2009 (C1);
   - Tri-ATHLETE (single vehicles "traverse without cargo");
   - the Distributed Flight Array (single modules cannot fly);
   - the Flying Gripper (gripper only in the assembly);
   - the Ford patent (package larger than one compartment);
   - superadditive coalition values in theory (Shehory & Kraus 1998; Vig & Adams 2006; Gerkey & Matarić 2004).
4. *"First heterogeneous modular robots that dock for transport/retrieval."* Blocked by Swarmanoid, the Super-Mechano Colony / SMC Rover,
   RIMRES and probably STORM (SNIP).
5. *"First vehicles that dock/split during a mission or en route."* Blocked by NEXT pods (2018), Liu et al. TR-B 2024 (learned DQN
   split/merge), the MVRP (TR-E 2025) and Tri-ATHLETE.
6. *"Docked carrying is more efficient than cooperative transport by separate robots"* as a general statement. Measure it for MASCOT
   (section 6). MobiDock and Fischer et al. 2026 report such gains (19.75 % time, 21.04 % energy) for *their* systems only, so they support the
   hypothesis but do not prove it for MASCOT.
7. *"First learned split/merge decision"* (decision layer). Blocked by Liu 2024, Pathak 2019 and Teamformer 2026 (see the earlier notes).
8. Hardware over-claims:
   - "validated on real robots" for anything beyond what the single physical set actually runs; as of 11-02 the real demo is planned with
     rule-based B0 and parts are still being fitted;
   - any multi-set hardware result;
   - "scales to N sets" in hardware.
9. *"General framework for any modular robot"* without a second embodiment. Keep it as "descriptor-generated" with the evidence available.
10. *"Low-cost"* or *"simple"* without a comparator. If cost is mentioned, give the BOM number (730,808 KRW of priced parts for three
    modules, excluding the Pi 4 and small parts).

## 6. (c) Comparison class and fair modeling

### 6.1 Which homogeneous works form the comparison class

The cleanest class is **homogeneous robots that cannot dock to each other and must form ST-MR-TA coalitions whose size depends on the
object**. Gerkey & Matarić (2004, §5.4) use exactly this example. Representative instantiations, in priority order:
1. **Chen et al., T-RO 2015 (occlusion-based pushing).** A provably correct, communication-free, hardware-validated transport primitive for
   robots without manipulators. It is the fair "no extra hardware" comparator for MASCOT-sized robots.
2. **Wang & Schwager, IJRR 2016 (Force-ANTS).** Attachment-based transport of heavy objects without communication. It is the comparator
   for "robots with a simple attachment, no bay". The leader–follower structure also matches a team with one informed robot.
3. **Nouyan et al., TEC 2009 (s-bots).** The only hardware system that does **exploration + coalition recruitment + coupled transport**
   end to end with homogeneous robots and local signals. It is the closest homogeneous mission analogue.
4. *(decision layer, for learned comparisons)* **Bezerra et al., arXiv 2412.20397.** MAPPO coalition formation where tasks need L robots,
   appear online, are seen within a view range, and robots share intentions within a comm range. Use it if a learned homogeneous team is
   needed.

Rubenstein et al. 2013 (independent pushing, up to 100 robots) and Ijspeert et al. 2001 (k = 2 stick pulling with search) are backups.
Krawciw et al. 2025 and Tri-ATHLETE are the "shared-payload carrying without robot-to-robot docking" variant (S2 via a cargo coupling).

### 6.2 How to model them on MASCOT's tasks

Keep everything equal except the transport mechanism:
- **Units.** 3N identical robots for N MASCOT sets (equal module count). Each has one module's drive (2 × N20 200 rpm, 60 mm wheels,
  0.5 m/s cap), sensing (RPLIDAR C1 3 m, camera 1 m / 48°), compute (Pi 4) and radio (range ≈ 1 m, no wired link, because there is no
  docking). Exploration capacity is then identical to fully split MASCOT, and the comparison isolates *how* boxes are moved.
- **Transport variants**, all calibrated in MuJoCo with the same rigour as MASCOT's skills (time and success per attempt, failure taxonomy,
  dangerous failures counted):
  - **H-push:** no bay; tier-k boxes need k_push(tier) robots pushing at once (occlusion-based or Force-ANTS style). Derive k from a measured
    single-robot push force against box mass and friction; do not assume k = tier. One box per coalition per trip; push speed and
    heading error are measured, not assumed.
  - **H-bay:** each robot gets its own small bay (one gate servo, longer chassis) for one tier-1 box. Tier-2/3 boxes need joint carrying by
    2–3 robots (shared-payload formation as in Abou-Samah et al. 2006, Krawciw et al. 2025 or the Ford patent), without robot-to-robot
    docking.
  - **Ablation H-dock (not a prior-work baseline, but needed):** the same MASCOT hardware with identical modules, where any two docked
    modules form a bay. This separates "docking" from "heterogeneity".
  - **Non-homogeneous control, recommended because reviewers will ask:** per set, one dedicated hauler with an HCA-size bay plus two scouts
    that cannot carry. This is the fixed-role, no-docking design and shows whether reconfiguration beats specialisation.
- **Decision layer.** Give the comparators an established ST-MR-TA allocator under the same information model: knowledge spreads only by
  radio within 1 m or by meeting. Options are market/auction coalition formation (Vig & Adams 2006) or B0-style greedy rules with
  recruitment, plus the learned variant (Bezerra-style) if MASCOT's learned head is compared. Tune their parameters on the same dev layouts.
- **Same worlds and metrics.** Same layouts (box classes 0.11 / 0.215 / 0.32 m with the same masses), tower, horizon, start and mission
  objective (time, delivered boxes, idle time, dangerous failures). Report the paired per-world difference. Also report an "instant
  coalition" upper bound for the comparators (free recruitment), so that a MASCOT win cannot be blamed on a weak recruitment rule.
- **Bay advantage must be shown, not assumed.** HCA loads {1,1,1} or {2,1} per trip, HA loads {1,1}. Pushing coalitions move one box per trip.
  MASCOT pays docking costs (join 18.3 s, split 11 s and acquire 29.5 s at success 0.87 in the current descriptor; these are MuJoCo-timed
  B0 values, and the descriptor still flags `calibrated: false`). The comparison
  should show where the bay's multi-box trips outweigh docking overhead and lost explorers, and where they do not (e.g., tier-1-only
  layouts).

### 6.3 Equal module count or equal cost?

Use **equal module count as the primary condition and report equal cost alongside it.** From `hardware/parts/BOM.csv` (priced items only;
the Pi 4, small parts, fasteners and prints excluded):
- Per module: HEAD 252,036 KRW; CHEST and ABDOMEN 239,386 KRW each. HEAD's extra 12,650 KRW is one servo.
- Per set: 730,808 KRW.
- Homogeneous trios built from the same electronics:
  - one servo each (H-bay-like): 718,158 KRW, −1.7 %;
  - two servos each (H-dock, all modules like HEAD): 756,108 KRW, +3.5 %;
  - no servo (H-push): 680,208 KRW, −6.9 %. Equal cost still buys only 3 whole robots per set.

So equal count is equal cost within a few percent, and there is no need to trade robots for money. State this explicitly so a reviewer
cannot argue that MASCOT got more hardware. If H-bay robots need a longer chassis, add the print cost from the print list, which is not
priced in the BOM.

## 7. Unverified items and suggested follow-ups

- **STORM load-carrier role** (Feng et al. 2024) is known only from a search snippet. Read the full text (MDPI blocked WebFetch here).
- **SMC Rover full papers** (SICE 2002; STAR 2003; Motomura et al., *Autonomous Robots* 18(2):215–229, 2005,
  [doi:10.1007/s10514-005-0727-9](https://doi.org/10.1007/s10514-005-0727-9) [META]): it is unknown whether the docked rover carries cargo
  and whether the child rovers sense autonomously.
- **Tri-ATHLETE autonomy level.** Ground-commanded per the paper read; check Wilcox 2007/2011 for any autonomous dock/undock.
- **Swarmanoid final RAM text vs the TR.** Robot counts in the demo were not stated in the TR.
- **Patents.** One relevant patent was found incidentally (Ford). A deliberate patent search (Google Patents: "modular robot" + "releasably
  coupled" + "cargo/compartment" + "explore") is advisable before any "first" wording.
- **Unverified leads, not cited:**
  - a Princeton (Fisac) 2023 news item on a "squad of modular robots" combining units to carry large items (page returned 403);
  - Astrolab FLEX multi-rover payload moving (marketing material);
  - Seriani et al. 2025, a modular planetary rover pulling payloads (no DOI seen).
- **Language coverage.** Japanese (Hirose lab, Tohoku MoonBot) and Chinese (UESTC, NWPU) reconfigurable-robot literature was searched only
  in English.
