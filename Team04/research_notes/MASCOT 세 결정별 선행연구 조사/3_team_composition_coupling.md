# Strand 3: team composition decisions (physical docking and splitting, self-assembly, coalition or team formation) and the hardware lineage

Survey date 2026-11-14. Scope: decision (3) "when to dock or split" and the hardware lineage of robots that act alone and connect to gain a
capability. Exploration, allocation, works that combine decisions and the learning-method lineage belong to the other four strands; such works
get one line here. Status: complete. The search stopped after two consecutive rounds without relevant additions; more than 60 works are
recorded (counting companion papers), 19 of them read beyond the abstract (list in Section 7.7).

Verification labels used in every record: VERIFIED = metadata copied from a DOI resolver, Crossref, the publisher, the proceedings or arXiv page
opened this session. UNVERIFIED = the source could not be opened; what is missing is stated. "Read" says what was read this session
(full text sections, abstract, code).

## 1 Summary in ten lines

1. "Search alone, connect to carry" is hardware-proven since the s-bots: robots random-walk and form probabilistic chains, assemble to a prey
   that one robot cannot move, and pull it home with local LED signals (Groß et al. ICRA 2006; Nouyan et al. TEC 2009); Swarmanoid (2013) did
   it with heterogeneous robots and discovered shelves; O'Grady et al. (AAMAS 2010) assembled and disassembled for obstacles met in unknown order.
2. In every hardware system whose decision mechanism could be checked (s-bots, Swarmanoid, MNS, SMORES-EP, SnailBot, PuzzleBots, Fischer et
   al., Krawciw et al.; ModQuad and Ozkan-Aydin per the earlier note) the connect or separate decision is engineered, planned, commanded or
   teleoperated; evolution in the s-bot line shaped only low-level assembly and transport controllers. For the newest systems (fish swarms and
   Vine-roller teams 2026, LEGION 2026, Tri-ATHLETE) the texts read do not say who decides.
3. Three sources name learning that decision as open: O'Grady et al. 2010 ("we have not considered learning"), Mathews et al. 2017 (autonomous
   morphology choice as future work) and Zhao et al. 2024 (SnailBot: "autonomous decision-making ... on the horizon").
4. Engineered decision layers for split-to-explore and merge-for-capability (Butler and Fabricant 2009) assume global wireless, predefined goal
   locations and free merges; the auction versions (Butler 2012; Butler and Hays 2015) could not be read.
5. Learned composition decisions exist, but each lacks a pillar: Teamformer (ICRA 2026) learns logical co-located teams against a global, known
   target list with instant split and join; Pathak et al. (2019) learn physical linking for locomotion; Liu et al. (2024) learn bus split and
   merge on a fixed line; STAF (CoRL 2025) learns subteaming for formation navigation with known goals.
6. Bezerra et al. (RA-L 2025) learn decentralised coalition formation with tasks discovered within a view range and range-limited communication,
   but coalitions are logical co-locations; IAOM (RA-L 2026) learns allocation and coalitions under "unknown and evolving task demands"
   (abstract only).
7. Classical coalition formation (Shehory and Kraus 1998; Vig and Adams 2006; Parker and Tang 2006) assumes known tasks; Gerkey and Matarić
   (2004, p. 947) already state that a group lacking a needed device has zero utility, so "a capability that exists only in a coalition" is
   textbook.
8. Negative result: about 30 targeted queries (web, arXiv API, OpenAlex search, forward citations of 11 seed papers) found no work that learns
   when physical units dock or split while tasks must be discovered under limited communication. The protected sentence survives only if it
   says "physical" (dock or split) and keeps "to our knowledge".
9. Teamformer's full text is not accessible (no arXiv version, no PDF on the lab page, IEEE Xplore returned no content); its assumptions are
   recorded from the abstract and the released code, and its future work cannot be reported.
10. Section 4 gives sourced parameters for an s-bot type second system: 700 g robots, about 15 cm/s, two or more robots for an 800 g prey (2-3
    best), up to six for 2310 g, 22-35 s to connect one robot, 83-167 s for six, LED signalling over tens of centimetres, chain exploration
    with Pin 0.14 and Pout 0.007, and engineered assembly triggers.

## 2 Table of the most important works

Abbreviations: VER = VERIFIED, UNV = UNVERIFIED, Eng = engineered, Evo = evolved, Pln = planned, Lrn = learned, Dec = decentralised,
Cen = centralised, hom/het = homogeneous/heterogeneous, n.s. = not stated in what was read, HW = hardware.

| # | Citation | Verification | Read | Decides | How | Tasks | Communication | Reconfiguration | Execution | Team | Evidence | Difference from MASCOT | Threat |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Nouyan et al., IEEE TEC 13(4):695-711, 2009 | Crossref + author PDF, VER | Full III-V | Join or leave chain, assemble to prey, transport | Eng FSM, 2 Evo sub-controllers | Discovered (prey unknown) | Local LED, sound | Physical, recruitment 85-212 s | Dec | hom, up to 12 | HW | Identical robots, one prey, rules | Low |
| 2 | Groß et al., ICRA 2006, 2558-2564 | Crossref + PDF, VER | Full | Approach, grasp, start transport | Evo assembly, Eng transport | Object and target known | Local LED | Physical, 6 robots in 83-167 s | Dec | hom, 1-6 | HW | Known object, no search | None |
| 3 | Groß et al., IEEE T-RO 22(6):1115-1130, 2006 | Crossref + PDF, VER | Full IV-VII | Grasp a seed or a robot | Evo perceptron mapping | Seed given | Local LED | Physical, 22.6-34.9 s per robot | Dec | hom, up to 16 | HW + sim | Assembly reliability only | None |
| 4 | Mondada et al., ECAL 2005, LNCS 282-291 | Crossref + PDF, VER | Full | Nothing (teleoperated) | None | Test tasks | Operator | Physical chains | Operator | hom, 1-5 | HW | Superlinear pulling (1.4 times) measured | None |
| 5 | O'Grady et al., Auton. Robots 28(4):439-455, 2010 | Crossref + PDF, VER | Full 3-10 | Whether and when to assemble, detach on failure | Eng (learning named future work) | Terrain unknown, target visible | Local LED, up to 40 cm | Physical, cost measured (α ≈ 0.457) | Dec | hom, 1-3 (6) | HW | Rule, one target | Low |
| 6 | O'Grady et al., AAMAS 2010, 1517-1518 | Crossref + IFAAMAS PDF, VER | Full | Morphology to grow, disassembly | Eng ("preprogrammed") | Discovered (obstacle order unknown) | LED, up to 50 cm | Physical | Dec | hom, 2-4 | HW | Rule, no cargo | Low |
| 7 | Ampatzis et al., Artif. Life 15(4):465-484, 2009 | Crossref + OpenAlex abstract, VER | Abstract | Roles in a two-robot assembly | Evo | Assembly only | None | Physical | Dec | hom, 2 | Sim + HW | How, not whether | None |
| 8 | Dorigo et al., IEEE RAM 20(4):60-71, 2013 (Swarmanoid) | Crossref + TR, VER | TR Section V | Foot-bots assemble to hand-bot when a shelf is reported | Eng | Discovered (shelf) | Range and bearing 5 m / 12 m, relay | Physical | Dec | het, 3 types | HW demo | Fixed rule, hand-bot cannot move | Low |
| 9 | Mathews et al., Nat. Commun. 8:439, 2017 | Crossref + article, VER | Decision passages | Merge, split, self-heal | Eng rules | None | Wi-Fi in body | Physical | Cen in body | hom, 8 | HW | No cargo, no learning | None |
| 10 | Daudelin et al., Sci. Robot. 3(23):eaat4983, 2018 | arXiv + DOI, VER | Full | When and how to reconfigure | Pln (manual reconfiguration plans) | Environment explored | Central | Physical | Cen | hom + sensor module, 1 robot | HW | Modules cannot search alone | Low |
| 11 | Heverly et al., Aerospace Mech. Symp. 2010 (Tri-ATHLETE) | JPL PDF, VER (no DOI) | Searched | Dock two vehicles to a pallet (decider n.s.) | n.s. | Known cargo | Ground systems | Physical | n.s. | hom, 2 | HW | No exploration | None |
| 12 | Butler and Fabricant, DARS 8, 417-428, 2009 | Crossref + PDF, VER | Full 2-4 | Goal, split, merge per blob | Eng reactive | Terrain unknown, goals predefined | Unlimited (global wireless) | Abstracted, merge time ignored | Dec | hom modules | Sim | Global radio, known goals, no learning | Low |
| 13 | Butler, ISIC 2012; Butler and Hays, RAS 68:59-71, 2015 | Crossref VER, content UNV | Snippets | Allocation with split and merge bids | Eng (behaviour, auction) | UNV | UNV | UNV | UNV | Modules | UNV | Rules or markets | Low (UNV) |
| 14 | Boehme and Hollinger, ICRA 2026, 495-502 (Teamformer) | Crossref + code, VER; paper text inaccessible | Abstract + code | Team composition (split chain, join team) | Lrn PPO | Known global target list (optional dynamic targets visible to all) | Teams seen within sensing radius, no comm model | Logical, free, instant | Dec per team head | het, 4 (code), 20 (Robotarium) | Sim + HW | Logical teams, known tasks, free reconfiguration | Medium |
| 15 | Pathak et al., NeurIPS 2019 | arXiv, VER | Full 1-3 | Link or unlink per limb | Lrn RL | Known (stand, locomote) | Messages between linked limbs | Physical (sim) | Dec | hom limbs, 6 | Sim | Locomotion only | Low |
| 16 | Liu, Chen, Wang, TR-B 189:103051, 2024 | Crossref + IDEAS abstract, VER | Abstract | En-route split and merge of buses | Lrn DQN | Fixed line | n.s. | Physical | Per-vehicle strategy | hom | Sim | Known route, no exploration | Low |
| 17 | Bezerra et al., RA-L 10(9):9216-9223, 2025 | Crossref + arXiv, VER | Full I, III, VI | Task commitment, coalitions emerge | Lrn MAPPO | Discovered (view range, spawns) | Range-limited (Rcomm) | Logical | Dec | hom, up to 1000 | Sim | No physical coupling | Medium |
| 18 | Deng et al., CoRL 2025, PMLR 305:2665-2677 (STAF) | mlanthology + arXiv, VER | Full 3-4 | Split into subteams, regroup | Lrn (graph cut, RL) | Known goals | Not limited | Logical | High level Cen | hom | Sim + HW | Formation navigation | Low |
| 19 | Zhao et al., Mechatronics 101:103206, 2024 (IM-RMARL) | Crossref VER, content UNV | Nothing accessible | UNV | Lrn MARL | UNV | UNV | Physical | UNV | Modules | UNV | Pending | Low to medium (UNV) |
| 20 | Lu (Xin) et al., ICRA 2024, 10574-10580 (DMADDPG) | Crossref + abstract, VER | Abstract | Navigation through reconfiguration | Lrn MADDPG | Navigation | n.s. | Physical, triggered outside the policy | CTDE | hom | Sim + HW | Reconfiguration not chosen by the policy | Low |
| 21 | Long and Liang, RA-L 11(8):9120-9127, 2026 (IAOM) | Crossref + abstract, VER | Abstract | Allocation and coalition formation | Lrn GAT-PPO | "Unknown and evolving" demands | n.s. | Logical | n.s. | n.s. | Sim | Allocation-level coalitions | Low to medium |
| 22 | Gerkey and Matarić, IJRR 23(9):939-954, 2004 | Crossref + PDF, VER | 5.3-5.4 | Taxonomy | n/a | Known (canonical example) | n/a | n/a | n/a | n/a | n/a | Names capability-only-in-coalition | None |
| 23 | Vig and Adams, IEEE T-RO 22(4):637-649, 2006 | Crossref + abstract, VER | Abstract | Coalitions for assigned missions | Pln | Known | n.s. | Logical | n.s. | n.s. | Sim + HW | Known tasks | None |
| 24 | Song, Bai, Wakamiya, arXiv:2602.19070, 2026 (preprint) | arXiv, VER | Abstract | Team size around discovered cargo | Eng | Discovered | Local | Logical | Dec | hom | Sim | No docking, no learning | Low |

## 3 Full records

The protected sentence is: "no prior work learns exploration, allocation and physical team composition together under limited communication
when the tasks still have to be discovered". "Threat" rates how much a work endangers that sentence. Records are grouped A (s-bot line and its
descendants), B (other hardware that connects to gain a capability), C (engineered or planned composition decisions), D (learned composition
or coalition decisions), E (classical coalition formation). Metadata in every VERIFIED record was copied from the Crossref API
(api.crossref.org/works/DOI), the arXiv API, the PMLR or ICLR listing, or the publisher page named in the record, on 2026-11-14. Compact
entries (B5, C3, D13, E1, E2, E6 and the companion papers inside other records) list only the fields their source states; every field they
omit is "not stated" in what was read.

### A. The s-bot (Swarm-bots) line and its descendants

**A1. Mondada, Pettinaro, Guignard, Kwee, Floreano, Deneubourg, Nolfi, Gambardella, Dorigo, "Swarm-Bot: A New Distributed Robotic Concept",
Autonomous Robots 17(2-3):193-221, 2004.**
- Verification: Crossref, [doi:10.1023/B:AURO.0000033972.50769.1c](https://doi.org/10.1023/B:AURO.0000033972.50769.1c). VERIFIED (metadata).
- Read: not read this session (Springer redirects to a login page; the EPFL copy returns an HTML application page, and WebFetch got HTTP 405).
  Concept facts below are taken from the later papers that cite it (A3-A7).
- Decides: concept paper; the decision mechanism is described in the later papers.
- Learned, evolved, planned or engineered: not checked in this paper.
- Tasks: not checked. Communication: not checked. Reconfiguration: physical (gripper on ring). Execution: not checked.
- Team: homogeneous s-bots. Evidence: hardware and the swarmbot3d simulator (per the EPFL record seen in search results; not opened).
- Difference from MASCOT: concept of identical robots that connect, with no heterogeneous cargo bay and no learning reported.
- Threat: none (no learned decision).

**A2. Mondada, Bonani, Guignard, Magnenat, Studer, Floreano, "Superlinear Physical Performances in a SWARM-BOT", ECAL 2005, LNCS (LNAI) 3630,
pp. 282-291, Springer 2005.**
- Verification: Crossref, [doi:10.1007/11553090_29](https://doi.org/10.1007/11553090_29); author PDF
  [EPFL](https://infoscience.epfl.ch/record/97596/files/ECAL-swarmbots.pdf?version=1). VERIFIED.
- Read: full text, Sections 1-2 (object pulling) and the gap and step tables.
- Decides: nothing autonomous; "The robots are remotely controlled by an operator" in the pulling test (Section 2.1); the step test is also
  "remotely controlled".
- Learned, evolved, planned or engineered: none (teleoperated measurement study).
- Tasks: known (pulling, gap, step tests). Communication: not applicable. Reconfiguration: physical chains, connection time not reported.
- Execution: operator. Team: homogeneous, n = 1-5. Evidence: hardware.
- Key facts: mean pulling force of one s-bot 2-4.7 N depending on ground (Table 1); "In average two robots together perform 1.4 times better
  than the sum of their individual performances. The collective speedup shows superlinear performances up to five robots". Gap size passable
  grows with the chain length (Table 2).
- Difference from MASCOT: a capability-from-coupling measurement for identical robots; no decision is studied.
- Threat: none. It is the citation for "coupling creates more capability than the sum", together with A4 and A6.

**A3. Groß, Bonani, Mondada, Dorigo, "Autonomous Self-Assembly in Swarm-Bots", IEEE Transactions on Robotics 22(6):1115-1130, 2006.**
- Verification: Crossref, [doi:10.1109/TRO.2006.882919](https://doi.org/10.1109/TRO.2006.882919); author PDF
  [Sheffield](https://sheffield.ac.uk/media/22904/download). VERIFIED.
- Read: full text, abstract and Sections IV-VII (controller, experiments, rough terrain, scalability).
- Decides: how an s-bot approaches and grasps a red seed or an already connected s-bot (the assembly process), not whether to assemble.
- Learned, evolved, planned or engineered: evolved low-level mapping inside an engineered module. Section IV designs a rule-based mapping and,
  "As an alternative ... an artificial neural network" (a perceptron with 15 weights) whose weights are evolved in simulation; Section V:
  "We employ the evolved solution for the mapping function" on the physical s-bots. The abstract: "S-bots can either act independently or
  self-assemble into a swarm-bot by using their grippers".
- Tasks: the seed (prey) is placed by the experimenter. Communication: LED colour, local. Reconfiguration: physical; single s-bot connects in
  22.6 s (25 cm) or 34.9 s (50 cm) on average over 80 trials each (p. 1122); six s-bots plus prey: "199 times an s-bot succeeded in
  establishing a connection, while an s-bot failed only five times", all seven objects connected in 30 of 34 trials, "on average, this took
  96.4 s" (p. 1124); 16 s-bots: "190 out of 192 times an s-bot succeeded" (p. 1126).
- Execution: decentralised. Team: homogeneous, up to 16 physical s-bots (up to 100 in simulation). Evidence: hardware and simulation.
- Difference from MASCOT: assembly reliability for identical robots around a given seed; no decision of when or with whom to connect.
- Threat: none.

**A4. Groß, Tuci, Dorigo, Bonani, Mondada, "Object transport by modular robots that self-assemble", Proc. IEEE ICRA 2006, pp. 2558-2564.**
- Verification: Crossref, [doi:10.1109/ROBOT.2006.1642087](https://doi.org/10.1109/ROBOT.2006.1642087); author PDF
  [Sheffield](https://sheffield.ac.uk/media/23029/download). VERIFIED.
- Read: full text (Sections II-IV).
- Decides: approach-and-grasp and pulling direction; transport starts when no unconnected teammate is perceived.
- Learned, evolved, planned or engineered: evolved networks plus hand-coded transport ("The weights of both neural networks ... were shaped in
  a single artificial evolution ... in simulation"; hardware used the evolved assembly module and a "simple, handcoded transport module").
- Tasks: object and light target given; "The task is such that it cannot be solved by a 1-module robot alone". Communication: LED colour
  (red = connected, blue = unconnected), local. Reconfiguration: physical; see Section 4.5 for times.
- Execution: decentralised. Team: homogeneous, 1-3 pre-attached, 6 self-assembling. Evidence: hardware (more than 500 trials of 15 s; 30
  self-assembly trials).
- Difference from MASCOT: one object, known position, no exploration, identical robots, no choice to stay apart.
- Threat: none.

**A5. Groß and Dorigo, "Towards group transport by swarms of robots", International Journal of Bio-Inspired Computation 1(1/2):1-13, 2009.**
- Verification: Crossref, [doi:10.1504/IJBIC.2009.022770](https://doi.org/10.1504/IJBIC.2009.022770) (Crossref lists page "1" only; the
  pages 1-13 are printed on the article and in its "Reference to this paper" line); author PDF
  [Sheffield](https://sheffield.ac.uk/media/22896/download). VERIFIED.
- Read: abstract, Section 2 (simulation model and task).
- Decides: self-assembly and transport motor control.
- Learned, evolved, planned or engineered: evolved ("Controllers – artificial neural networks – are synthesised by an evolutionary algorithm").
- Tasks: one prey and target per trial. Communication: none beyond perception. Reconfiguration: physical (simulated Vortex model).
- Execution: decentralised. Team: homogeneous, up to 16 simulated robots ("larger groups, which are made of up to 16 robots, make possible the
  transport of heavier objects"). Evidence: simulation only.
- Companion: Groß and Dorigo, "Evolution of Solitary and Group Transport Behaviors for Autonomous Robots Capable of Self-Assembling", Adaptive
  Behavior 16(5):285-305, 2008, [doi:10.1177/1059712308090537](https://doi.org/10.1177/1059712308090537) (VERIFIED metadata, not read).
- Difference from MASCOT: evolved low-level control; the group is fixed per trial.
- Threat: none.

**A6. Nouyan, Groß, Bonani, Mondada, Dorigo, "Teamwork in Self-Organized Robot Colonies", IEEE Transactions on Evolutionary Computation
13(4):695-711, 2009.**
- Verification: Crossref, [doi:10.1109/TEVC.2008.2011746](https://doi.org/10.1109/TEVC.2008.2011746); author PDF
  [Sheffield](https://sheffield.ac.uk/media/22891/download). VERIFIED.
- Read: full text, Sections III-V and part of VI.
- Decides: each s-bot decides by a finite state machine whether to search, follow, join or leave a chain, assemble to the prey, transport or
  rest. Joining and leaving chains are probabilistic (Pin = 0.14, Pout = 0.007).
- Learned, evolved, planned or engineered: engineered behaviour-based controller; two sub-behaviours (Assemble, Transport Blind) have
  evolved weights; Pin and Pout tuned in simulation.
- Tasks: discovered. Constraint C3: "no robot has any (explicit) knowledge about the environment beyond its perceptual range"; constraint C2:
  "each robot's perceptual range is small when compared to the distance between the nest and the prey" (p. 696); one prey, one nest.
- Communication: range-limited and minimal; constraint C4: "communication among robots is unreliable and limited to a small set of simple
  signals that are locally broadcast" (p. 696): LED colours, plus a 30 s sound signal used only to pause transporters.
- Reconfiguration: physical with time cost (recruitment dominated the trial time; Section 4.5).
- Execution: decentralised. Team: homogeneous (abstract: the robots are "“identical” in hardware and control"; p. 708: the s-bots "are
  indeed interchangeable"), up to 12 robots. Evidence: hardware, 500 cm × 300 cm arena, 30 + 70 trials.
- Difference from MASCOT: identical robots; capability is pulling force; one prey; no decision to keep apart once the prey is seen; no
  learning of the composition decision.
- Threat: low. It is the closest end-to-end precedent for "search alone, connect to carry" with discovered tasks and local signals, but every
  composition decision is hand-designed.

**A7. O'Grady, Groß, Christensen, Dorigo, "Self-assembly strategies in a group of autonomous mobile robots", Autonomous Robots 28(4):439-455,
2010.**
- Verification: Crossref, [doi:10.1007/s10514-010-9177-0](https://doi.org/10.1007/s10514-010-9177-0); author PDF
  [Sheffield](https://sheffield.ac.uk/media/22889/download). VERIFIED.
- Read: full text, Sections 3-10.
- Decides: whether and when to self-assemble (hill crossing) and when to detach and retry (robot rescue). The strategies compared are
  independent execution only, preemptive self-assembly, the basic self-assembly response strategy and connected coordination.
- Learned, evolved, planned or engineered: engineered. "In this study, we have not considered learning" and "Learning in particular is an
  important avenue for future research in self-assembling systems" (p. 452-453).
- Tasks: terrain unknown to the robots ("a priori unknown terrain"); the target light is visible from far away (up to about 400 cm).
- Communication: "communication (when used) is visual and strictly local" (LED colours, up to about 40 cm).
- Reconfiguration: physical with time cost; the response strategy costs time on difficult hills (80.4 s versus a faster preemptive
  assembly) and saves time elsewhere (22.9 s versus 54.1 s); break-even α ≈ 0.457.
- Execution: decentralised; the seed is chosen at random among aggregating robots. Team: homogeneous, 1-3 s-bots (6 in a proof of concept).
  Evidence: hardware, 260 classification trials plus hole crossing and robot rescue.
- Companions: O'Grady, Groß, Mondada, Bonani, Dorigo, "Self-assembly on Demand in a Group of Physical Autonomous Mobile Robots Navigating Rough
  Terrain", ECAL 2005, LNCS pp. 272-281, [doi:10.1007/11553090_28](https://doi.org/10.1007/11553090_28); O'Grady, Groß, Christensen, Mondada,
  Bonani, Dorigo, "Performance benefits of self-assembly in a swarm-bot", IROS 2007, pp. 2381-2387,
  [doi:10.1109/IROS.2007.4399424](https://doi.org/10.1109/IROS.2007.4399424). Both VERIFIED metadata, not read.
- Difference from MASCOT: the decision is a fixed rule (assemble when an individual fails); no learning; single target known by light.
- Threat: low. It is the origin of "let the system choose when and if to self-assemble" as an engineered rule, and in 2010 it names learning
  as "an important avenue for future research in self-assembling systems".

**A8. Ampatzis, Tuci, Trianni, Christensen, Dorigo, "Evolving Self-Assembly in Autonomous Homogeneous Robots: Experiments with Two Physical
Robots", Artificial Life 15(4):465-484, 2009.**
- Verification: Crossref, [doi:10.1162/artl.2009.ampatzis.013](https://doi.org/10.1162/artl.2009.ampatzis.013); abstract via OpenAlex.
  VERIFIED.
- Read: abstract only.
- Decides: role allocation (who grips whom) between two robots, "initiated and regulated by perceptual cues".
- Learned, evolved, planned or engineered: evolved ("dynamic neural networks evolved in simulation that directly control all the actuators").
- Tasks: assembly only. Communication: none ("Our robots coordinate without direct or explicit communication"). Reconfiguration: physical.
- Execution: decentralised. Team: homogeneous, 2. Evidence: simulation and hardware (swarm-bot).
- Difference from MASCOT: evolves how two robots assemble, not whether a team should split or merge during a mission.
- Threat: none.

**A9. Dorigo et al. (37 authors), "Swarmanoid: A Novel Concept for the Study of Heterogeneous Robotic Swarms", IEEE Robotics & Automation
Magazine 20(4):60-71, 2013.**
- Verification: Crossref, [doi:10.1109/MRA.2013.2252996](https://doi.org/10.1109/MRA.2013.2252996); preprint
  [TR/IRIDIA/2011-014](https://iridia.ulb.ac.be/IridiaTrSeries/link/IridiaTr2011-014.pdf). VERIFIED (metadata from Crossref; content from the
  technical report, which may differ in wording from the magazine version).
- Read: technical report, robot sections and Section V (search and retrieval).
- Decides: the foot-bots self-assemble to a hand-bot when an eye-bot has found a shelf and the discovery has been relayed back ("Whenever an
  exploring eye-bot finds a shelf containing objects, it communicates knowledge of its discovery back to the deployment area ... foot-bots thus
  assemble to hand-bots"); they disassemble at the shelf and after return.
- Learned, evolved, planned or engineered: engineered behaviour sequence (search, chain, assemble, navigate, disassemble, climb, re-assemble).
- Tasks: discovered (shelf location unknown; the robots "must first find the shelves containing relevant objects").
- Communication: range-limited range-and-bearing system, "from 10 cm up to 5 m for the foot-bots and hand-bots and up to 12 m for the eye-bots";
  eye-bots and foot-bots build a relay network.
- Reconfiguration: physical with time cost (docking ring and gripper). Execution: decentralised. Team: heterogeneous (eye-, foot-, hand-bots);
  "The hand-bot has no autonomous mobility on the ground". Evidence: hardware demonstration (one shelf and book).
- Difference from MASCOT: the composition rule is fixed (assemble when a shelf is reported); the hand-bot cannot move or search alone.
- Threat: low. It shows discovered tasks plus heterogeneous physical composition plus range-limited communication in hardware, but nothing is
  learned.

**A10. Mathews, Christensen, O'Grady, Mondada, Dorigo, "Mergeable nervous systems for robots", Nature Communications 8:439, 2017.**
- Verification: Crossref, [doi:10.1038/s41467-017-00109-2](https://doi.org/10.1038/s41467-017-00109-2); open-access article page. VERIFIED.
- Read: article text searched for the decision passages (Results on self-healing, Discussion).
- Decides: merging into one body with one "brain unit" and splitting; "we design behavioral rules for eight robotic units so that they
  self-assemble into an MNS robot with an Y-shape"; faulty units are detected by a heartbeat protocol and excised.
- Learned, evolved, planned or engineered: engineered rules. Future work: "robots of the future will display a new type of adaptivity by
  autonomously choosing appropriate morphologies for the tasks and environments they encounter".
- Tasks: no task discovery (morphology and fault demonstrations). Communication: Wi-Fi inside a merged body; units pass abstractions to their
  parent. Reconfiguration: physical. Execution: centralised within a merged body ("a single centralized controller"), independent after a
  split ("each root unit of the uncoupling body segments already has all the knowledge it needs to become the brain unit").
- Team: homogeneous units, 8 in the Y-shape demo. Evidence: hardware.
- Difference from MASCOT: control architecture for merged bodies; when to merge is designed, not learned; no cargo.
- Threat: none.

**A11. O'Grady, Christensen, Pinciroli, Dorigo, "Robots autonomously self-assemble into dedicated morphologies to solve different tasks"
(Extended Abstract), Proc. AAMAS 2010, pp. 1517-1518.**
- Verification: Crossref title search (DOI [10.65109/dewy7535](https://doi.org/10.65109/dewy7535), registered for the IFAAMAS proceedings);
  full text [IFAAMAS PDF](https://www.ifaamas.org/Proceedings/aamas2010/pdf/02%20Extended%20Abstracts/Blue/B-13.pdf). VERIFIED.
- Read: full text (two pages).
- Decides: which morphology to grow and when to disassemble: "Morphology growth starts when a single s-bot encounters an obstacle and invites the
  first connection"; after the obstacle "the line morphology is disassembled ... and all the s-bots continue individually until the next obstacle".
- Learned, evolved, planned or engineered: engineered: "the response to the different types of obstacles – namely the formation of dedicated
  morphologies – was preprogrammed" (SWARMORPH-script).
- Tasks: discovered: obstacles "can appear in any order"; "the s-bots had no a priori knowledge of which obstacles they would encounter or the
  order in which they would appear". Reflective markers were placed so robots could tell the bridge from the gap.
- Communication: LED signals, camera range "up to 50 cm". Reconfiguration: physical (assembly and disassembly; 2 of 5 gap trials had a failed
  disassembly). Execution: decentralised. Team: homogeneous, 2-4 s-bots. Evidence: hardware, 5 + 5 trials plus one sequence.
- Difference from MASCOT: discovered obstacles trigger preprogrammed assembly; no learning, no cargo, no allocation.
- Threat: low. Together with A6 and A9 it blocks "first robots that assemble and split in response to tasks discovered during the mission".

**A12. Surveys of this line (cite instead of re-deriving):**
- Groß and Dorigo, "Self-Assembly at the Macroscopic Scale", Proceedings of the IEEE 96(9):1490-1508, 2008,
  [doi:10.1109/JPROC.2008.927352](https://doi.org/10.1109/JPROC.2008.927352) (Crossref VERIFIED; not read).
- Bray and Groß, "Recent Developments in Self-Assembling Multi-Robot Systems", Current Robotics Reports 4(4):101-116, 2023,
  [doi:10.1007/s43154-023-00106-y](https://doi.org/10.1007/s43154-023-00106-y) (Crossref; open-access PDF
  [White Rose](https://eprints.whiterose.ac.uk/id/eprint/206495/1/s43154-023-00106-y.pdf) read: Sections on control algorithms). It splits
  algorithms into shape-driven and task-driven: "While task-driven algorithms have increased in popularity recently, the majority of recent
  algorithms continue to be shape-driven"; the task-driven examples it lists (Million Module March style collective motion, hill crossing,
  force-aware bridge building, traffic-controlled bridges) are rule-based; the words "reinforcement" and "learning" do not occur in the text
  (checked by search of the extracted text). Useful as evidence that, up to 2023, task-driven self-assembly decisions were engineered.
- Liang, Wu, Tu, Lam, "Decoding modular reconfigurable robots: A survey on mechanisms and design", IJRR 44(5):740-767, 2025 (print issue),
  [doi:10.1177/02783649241283847](https://doi.org/10.1177/02783649241283847) (Crossref VERIFIED; not read).
- Tuci, Alkilabi, Akanyeti, "Cooperative Object Transport in Multi-Robot Systems: A Review of the State-of-the-Art", Frontiers in Robotics and
  AI 5:59, 2018, [doi:10.3389/frobt.2018.00059](https://doi.org/10.3389/frobt.2018.00059) (Crossref VERIFIED; not read).
- O'Grady, Christensen, Dorigo, "SWARMORPH: Multirobot Morphogenesis Using Directional Self-Assembly", IEEE T-RO 25(3):738-743, 2009,
  [doi:10.1109/TRO.2008.2012341](https://doi.org/10.1109/TRO.2008.2012341) (Crossref VERIFIED; not read): the morphology-growth language used
  by A11.

### B. Other hardware whose units act alone and connect to gain a capability

**B1. Daudelin, Jing, Tosun, Yim, Kress-Gazit, Campbell, "An integrated system for perception-driven autonomy with modular robots", Science
Robotics 3(23):eaat4983, 2018.**
- Verification: arXiv API journal_ref and DOI, [arXiv:1709.05435](https://arxiv.org/abs/1709.05435),
  [doi:10.1126/scirobotics.aat4983](https://doi.org/10.1126/scirobotics.aat4983). VERIFIED.
- Read: arXiv full text, abstract, introduction, results and discussion.
- Decides: "decides when and how to reconfigure" from a high-level task specification and the characterised environment; the planner
  "reactively selects appropriate behaviors from a design library".
- Learned, evolved, planned or engineered: planned (a high-level planner executes the task specification and selects behaviours and
  configurations from a library); "Currently, reconfiguration plans from one configuration to another are created manually".
- Tasks: environment unknown ("explores an unknown environment"); objects and drop-off zone found by exploration.
- Communication: centralised sensing and planning; "modules can only drive independently in the vicinity of the sensor module, preventing the
  robot from operating as multiple disparate clusters".
- Reconfiguration: physical with time cost. Execution: centralised. Team: homogeneous SMORES-EP modules plus one sensor module, one robot.
  Evidence: hardware (three demonstrations).
- Difference from MASCOT: one robot that changes shape; modules cannot search alone.
- Threat: low (engineered and centralised; no team).

**B2. Heverly, Matthews, Frost, McQuin, "Development of the Tri-ATHLETE Lunar Vehicle Prototype", Proc. 40th Aerospace Mechanisms Symposium,
NASA KSC, 2010.**
- Verification: JPL-hosted PDF [Heverly_2010_AMS_Tri-ATHLETE.pdf](https://www-robotics.jpl.nasa.gov/media/documents/Heverly_2010_AMS_Tri-ATHLETE.pdf).
  No DOI. Title and authors VERIFIED from the PDF; the proceedings name is from the PDF header seen by the earlier note, not re-checked.
  Background: Wilcox et al., "Athlete: A cargo handling and manipulation robot for the moon", Journal of Field Robotics 24(5):421-434, 2007,
  [doi:10.1002/rob.20193](https://doi.org/10.1002/rob.20193) (VERIFIED metadata, not read).
- Read: full text searched for coupling and control passages.
- Decides: not stated who decides to dock; the vehicles "can act individually or physically connect together through a structural pallet to
  transport and manipulate cargo"; "one Tri-ATHELTE vehicle acting as the master and the second vehicle as the slave".
- Learned, evolved, planned or engineered: not stated (the paper is a mechanism and system description).
- Tasks: known cargo. Communication: not stated beyond "communicating with ground systems". Reconfiguration: physical (hook and pin, pallet).
- Execution: not stated. Team: homogeneous, 2 vehicles of 720 kg, "payload capacity of 500" kg together; nominal speed 3 km/h.
  Evidence: hardware.
- Difference from MASCOT: no exploration, no autonomous decision reported; the pallet is an external bay.
- Threat: none.

**B3. Saldaña, Gabrich, Li, Yim, Kumar, "ModQuad: The Flying Modular Structure that Self-Assembles in Midair", ICRA 2018, pp. 691-698;
Gabrich, Saldaña, Kumar, Yim, "A Flying Gripper Based on Cuboid Modular Robots", ICRA 2018, pp. 7024-7030.**
- Verification: Crossref, [doi:10.1109/ICRA.2018.8461014](https://doi.org/10.1109/ICRA.2018.8461014),
  [doi:10.1109/ICRA.2018.8460682](https://doi.org/10.1109/ICRA.2018.8460682). VERIFIED (metadata).
- Read: not re-read this session (the earlier hardware note read both in full; its facts are carried, not re-checked).
- Decides: docking is commanded; per the earlier note, a single gripper exists only in the assembly (four modules form a four-bar linkage).
- Learned, evolved, planned or engineered: not learned (earlier note). Tasks: known. Communication: motion capture and central commands
  (earlier note). Reconfiguration: physical, in flight. Execution: centralised assembly commands. Team: homogeneous, a few modules.
  Evidence: hardware.
- Difference from MASCOT: no autonomous composition decision. Threat: none.

**B4. Ozkan-Aydin and Goldman, "Self-reconfigurable multilegged robot swarms collectively accomplish challenging terradynamic tasks", Science
Robotics 6(56):eabf1628, 2021.**
- Verification: Crossref, [doi:10.1126/scirobotics.abf1628](https://doi.org/10.1126/scirobotics.abf1628). VERIFIED (metadata).
- Read: not re-read this session (the earlier hardware note read it in full: a stuck robot turns on an aid light and a helper finds it and
  links; passive magnetic connectors; 2-3 robots per task).
- Decides: link when a robot is stuck (engineered signal). Learned: no (earlier note). Tasks: terrain given. Communication: light signal.
  Reconfiguration: physical. Execution: decentralised. Team: homogeneous, 2-3. Evidence: hardware.
- Difference from MASCOT: no task discovery, no learning. Threat: none.

**B5. Coupling hardware, mostly 2022-2026 (one entry each; metadata VERIFIED from the arXiv API or Crossref as stated in each entry;
abstracts read, method sections not read unless stated):**
- Sugihara, Kitagawa, Li, Li, Nishio, Okada, Zhao, "Self-assembling Modular Aerial Robot for Versatile Aerial Tasks" (LEGION),
  [arXiv:2605.19431](https://arxiv.org/abs/2605.19431), preprint, May 2026. Decides: assembly and switching between individual flight and
  collective manipulation; how the decision is made is not stated in the abstract. Hardware. Threat: none.
- Nguyen et al., "MobiDock: Design and Control of A Modular Self Reconfigurable Bimanual Mobile Manipulator via Robotic Docking",
  [arXiv:2510.27178](https://arxiv.org/abs/2510.27178), preprint, comment "IROS2026 submited". Two mobile manipulators dock into one
  platform; docking is commanded. Hardware. Threat: none.
- Fischer, Flögel, Hohmann, "Rendezvous and Docking of Mobile Ground Robots for Efficient Transportation Systems",
  [arXiv:2602.19862](https://arxiv.org/abs/2602.19862), preprint, Feb 2026. Central MPC for in-motion docking of two robots. Threat: none.
- Meng, Zhao, Zhao, Zeng, Zhou, Wang, He, "Morphogenetic Assembly and Adaptive Control for Heterogeneous Modular Robots",
  [arXiv:2602.10561](https://arxiv.org/abs/2602.10561), "Accepted by ICRA 2026". Planned assembly sequences (search) with adaptive control.
  Threat: none.
- Uno et al., "MoonBot: Modular and On-Demand Reconfigurable Robot Toward Moon Base Construction", IEEE Transactions on Field Robotics
  2:847-874, 2025, [doi:10.1109/TFR.2025.3624346](https://doi.org/10.1109/TFR.2025.3624346) (Crossref). Companion learned-control papers by
  Mishra et al.: [arXiv:2510.20347](https://arxiv.org/abs/2510.20347) ("Accepted in IEEE iSpaRo 2025") and
  [arXiv:2607.00160](https://arxiv.org/abs/2607.00160) ("Accepted at IROS2026"): per-module RL for locomotion and cargo transport phases;
  the reconfiguration decision is not learned (abstracts). Threat: none.
- Krawciw et al., "Sharing the Load: Autonomous Multi-Rover Cargo Transport", [arXiv:2510.18766](https://arxiv.org/abs/2510.18766), preprint
  "submitted to IEEE Transactions on Field Robotics". Two rovers carry one cargo with distributed MPC on known routes. Threat: none.
- Wang, Su, Li, Li, Liang, Liu, "Aggregating Single-wheeled Mobile Robots for Omnidirectional Movements",
  [arXiv:2308.03328](https://arxiv.org/abs/2308.03328), journal_ref "IROS 2023". Optimisation-based control of aggregated modules. Threat: none.
- Zhu, Fernandez, Togashi, Liu, Hong, "Feasibility Study of LIMMS ...", UR 2022, pp. 30-37,
  [doi:10.1109/UR55393.2022.9826272](https://doi.org/10.1109/UR55393.2022.9826272). Threat: none.
- Yi, Sycara, Temel, "Reconfigurable Robot Control Using Flexible Coupling Mechanisms", RSS 2023 (arXiv journal_ref),
  [arXiv:2306.16265](https://arxiv.org/abs/2306.16265). Coupling control with MPC. Threat: none.
- Singh, Ferlazzo, Wang, Boateng, Orta Martinez, Blumenschein, Temel, "Physical Coupling for Collaboration in Heterogeneous Robot Teams", IEEE
  RA-L 11(3):2881-2888, 2026, [doi:10.1109/LRA.2026.3655268](https://doi.org/10.1109/LRA.2026.3655268) (Crossref; abstract via Semantic
  Scholar). A soft Vine robot and centimetre-scale RESCUE rollers couple by magnetic connectors: rollers "form chains for collaborative
  locomotion and load distribution"; the Vine robot recharges rollers and relays data. Heterogeneous physical coupling that changes power and
  communication, in hardware. Who decides to couple: not stated in the abstract. Threat: none (no learned decision, no task discovery).
- Zhao, Luo, Tu, Meng, Lam, "Snail-inspired robotic swarms: a hybrid connector drives collective adaptation in unstructured outdoor
  environments", Nature Communications 15:3647, 2024, [doi:10.1038/s41467-024-47788-2](https://doi.org/10.1038/s41467-024-47788-2) (Crossref;
  open-access article text searched). Decides: an operator. "We use a centralized control strategy to remote control multiple robots"; "The
  operator sends commands from the control terminal". Configurations for tasks were chosen offline "based on the final reward of many candidate
  configurations controlled by reinforcement learning in the simulation environment". Future work: "strategies for autonomous decision-making
  are also on the horizon". Threat: none.
- Si, Chang, Li, Ding, Xie, "Self-reconfigurable robotic fish swarms: Collective achievement of diverse locomotion and challenging aquatic
  tasks", Science Advances 12(2):eadz2458, 2026, [doi:10.1126/sciadv.adz2458](https://doi.org/10.1126/sciadv.adz2458) (Crossref; abstract via
  OpenAlex; the article page was blocked). "Each robotic fish unit features autonomous physical assembly and disassembly capabilities by
  electropermanent magnets, enabling both connection and intermodule communication"; swarms transport objects. Who decides when to assemble:
  not stated in the abstract. Threat: none on present evidence (content beyond the abstract UNVERIFIED).
- Yi, Singh, Seo, St. Pierre, Sycara, Temel, "Reconfigurable robot swarms for terrain traversal with passive coupling mechanisms", Autonomous
  Robots 49(3):20, 2025, [doi:10.1007/s10514-025-10205-8](https://doi.org/10.1007/s10514-025-10205-8) (Crossref; abstract via OpenAlex).
  PuzzleBots with passive couplings, distributed MPC; rigid structures "offer high load-bearing and transportation capabilities". Threat: none.
- Tu, Liang, Wu, Li, Lam, "Locomotion and self-reconfiguration autonomy for spherical freeform modular robots", IJRR 45(3):477-500, 2026,
  [doi:10.1177/02783649251360360](https://doi.org/10.1177/02783649251360360) (Crossref; abstract via OpenAlex). Library-driven
  reconfiguration to target configurations (planned). Threat: none.
- Huang et al., "TransforMARS: Fault-Tolerant Self-Reconfiguration for Arbitrarily Shaped Modular Aerial Robot Systems",
  [arXiv:2509.14025](https://arxiv.org/abs/2509.14025), comment "ICRA 2026". Planned disassembly-assembly sequences after faults. Threat: none.
- Satonaka et al., "CRAGE and GNN-based AI architecture for autonomous transitions in modular robots", Artificial Life and Robotics
  31(1):265-279, 2026, [doi:10.1007/s10015-025-01096-0](https://doi.org/10.1007/s10015-025-01096-0) (Crossref metadata VERIFIED). Content
  UNVERIFIED: closed access, no abstract in OpenAlex or Semantic Scholar, and a citing paper lists different first authors ("Sugiura S, ...").
  Check before citing.
- Tagliabue, Schneider, Pavone, Agha-mohammadi, "Shapeshifter ...", 2020 IEEE Aerospace Conference, pp. 1-13,
  [doi:10.1109/AERO47225.2020.9172739](https://doi.org/10.1109/AERO47225.2020.9172739). Exploration concept with a two-unit prototype.
  Threat: none.
- Mateos et al., "Autonomous Latching System for Robotic Boats" (Roboat), ICRA 2019, pp. 7933-7939,
  [doi:10.1109/ICRA.2019.8793525](https://doi.org/10.1109/ICRA.2019.8793525); Paulos et al., "Automated Self-Assembly of Large Maritime
  Structures by a Team of Robotic Boats", IEEE T-ASE 12(3):958-968, 2015,
  [doi:10.1109/TASE.2015.2416678](https://doi.org/10.1109/TASE.2015.2416678). Planned or commanded latching. Threat: none.

**B6. Lee, Best, Hollinger, "Optimal Sequential Stochastic Deployment of Multiple Passenger Robots", ICRA 2021, pp. 8934-8940 (marsupial line).**
- Verification: Crossref, [doi:10.1109/ICRA48506.2021.9561059](https://doi.org/10.1109/ICRA48506.2021.9561059). VERIFIED (metadata).
- Read: abstract (earlier note; not re-read). Decides: when a carrier releases passengers (one-way). Planned (sequential stochastic assignment
  thresholds). Tasks: features of interest observed stochastically during the carrier's traverse. Communication: not stated in the abstract.
  Reconfiguration: physical release, no re-docking. Execution: carrier-side. Team: heterogeneous (carrier and passengers). Evidence: DARPA SubT
  data. Difference: one-way deployment, planned. Threat: none. Same group as Teamformer (Hollinger).

### C. Engineered or planned composition decisions (no physical hardware, or hardware abstracted)

**C1. Butler and Fabricant, "Reconfigurable Teams: Cooperative Goal Seeking with Self-Reconfigurable Robots", Distributed Autonomous Robotic
Systems 8, Springer 2009, pp. 417-428 (presented at DARS 2008).**
- Verification: Crossref, [doi:10.1007/978-3-642-00644-9_37](https://doi.org/10.1007/978-3-642-00644-9_37); author PDF
  [RIT](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf). VERIFIED.
- Read: full text (Sections 2-4).
- Decides: per blob, "what goal to attempt to reach, as well as whether or not it should split (to achieve two goals in parallel) or merge with
  another blob (to form a blob with greater capability)". A blob splits after reaching a destination, or when a visible destination needs
  fewer modules, "such that one of the resulting blobs is just large enough".
- Learned, evolved, planned or engineered: engineered reactive state machine; four behaviours (generous, greedy, neutral, limited).
- Tasks: "an initially unknown environment with a set of predefined locations (goals) that need to be visited": terrain unknown, goals known.
- Communication: unlimited: "we assume that all blobs can communicate with each other throughout the environment through wireless means".
- Reconfiguration: physicality abstracted ("we have abstracted the physicality of the SR system"); merge time not modelled ("the time taken to
  merge is not explicitly considered in our algorithm", per the greedy-behaviour remark). Capability grows with size (step height q/3).
- Execution: decentralised per blob. Team: homogeneous modules. Evidence: simulation only.
- Difference from MASCOT: same split-to-explore and merge-for-capability idea, but global communication, known goals, free merges, no learning.
- Threat: low (engineered; not learned; known goals; global radio).

**C2. Butler, "Auction-based task allocation for teams of self-reconfigurable robots", 2012 IEEE International Symposium on Intelligent
Control, pp. 25-30; Butler and Hays, "Task allocation for reconfigurable teams", Robotics and Autonomous Systems 68:59-71, 2015.**
- Verification: Crossref, [doi:10.1109/ISIC.2012.6398262](https://doi.org/10.1109/ISIC.2012.6398262),
  [doi:10.1016/j.robot.2015.02.001](https://doi.org/10.1016/j.robot.2015.02.001). VERIFIED (metadata).
- Read: neither full text was accessible (no author PDF found; ScienceDirect and IEEE Xplore not reachable). Content from indexed abstract
  snippets only: a behaviour-based and an auction-based algorithm extended "with the ability to utilize dividing and merging operations",
  applied to exploration and placement of surveillance sensors; the 2012 paper adds "new types of bids that incorporate splitting and
  merging".
- Decides: task allocation with split and merge bids. Engineered (behaviour-based, auction). Tasks, communication, reconfiguration cost and
  evidence: not verified (full text needed). Team: reconfigurable modules.
- Difference from MASCOT: market-based and behaviour-based rules, not learned.
- Threat: low on present evidence; UNVERIFIED in content.

**C3. Dutta, Dasgupta, Nelson, "Distributed configuration formation with modular robots using (sub)graph isomorphism-based approach",
Autonomous Robots 43(4):837-857, 2019; Roehr, "Active Exploitation of Redundancies in Reconfigurable Multirobot Systems", IEEE Transactions on
Robotics 38(1):180-196, 2022.**
- Verification: Crossref, [doi:10.1007/s10514-018-9759-9](https://doi.org/10.1007/s10514-018-9759-9),
  [doi:10.1109/TRO.2021.3118284](https://doi.org/10.1109/TRO.2021.3118284). VERIFIED (metadata).
- Read: not read this session (abstract-level content from the earlier notes).
- Decides: which configuration or coalition of modules to form for given tasks. Planned (graph isomorphism, game-theoretic partitioning;
  constraint-based mission planning). Tasks: known. Threat: none.

### D. Learned composition, team formation or coalition decisions

**D1. Boehme and Hollinger, "Teamformer: Scalable Heterogeneous Multi-Robot Team Formation", 2026 IEEE International Conference on Robotics and
Automation (ICRA), pp. 495-502.**
- Verification: Crossref, [doi:10.1109/ICRA57385.2026.11696548](https://doi.org/10.1109/ICRA57385.2026.11696548); abstract via OpenAlex;
  code [github.com/njayboehme/Teamformer](https://github.com/njayboehme/Teamformer) (README cites ICRA 2026). VERIFIED (metadata).
- Read: the paper's full text is NOT accessible: no arXiv version (arXiv API searches "Teamformer" and author "Boehme" return nothing
  relevant), no PDF on the lab's publication page (the entry has no PDF link), IEEE Xplore not reachable. Section references cannot be given.
  Read instead: the abstract and the released code (Environment/TF_environment.py, Environment/Team.py, train_config.yaml, test_config.yaml,
  test.py).
- Decides: per team, the capability composition the team should have. In TF_environment.py the action is a desired capability vector: if it
  equals the team's current capabilities the team plans and moves ("Do planner"); if it exceeds them the team joins a team that supplies the
  missing capabilities ("Join Action"); otherwise it splits ("Split Action"). That the decoder emits this vector autoregressively is the earlier
  note 07's reading of teamformer.py, not re-checked here.
- Learned, evolved, planned or engineered: learned (PPO, stable-baselines3 fork; train_config: 1,000,000 environment steps, γ 0.99, GAE λ
  0.95, lr 5e-5, entropy 0.4, clip 0.2). Task allocation inside a team uses a planner (`task_allocation_method: 'mod_tsp'`).
- Tasks (code): known in advance. The target observation is built from the full target list (`self.target_obs`, ordered by the task
  allocator) with no sensing-radius filter; completion status is global. An optional `do_dynamic_targets` mode adds extra targets at a random
  step `np.random.randint(10, 25)`, and they become visible to all teams at once. It is absent from train_config.yaml and set to
  `do_dynamic_targets: False # True` in test_config.yaml (with `base_num_targets: null # 20`), so the code supports a dynamic-target test,
  but whether the paper reports one cannot be checked without the paper.
- Communication (code): no explicit communication model. Other teams are visible only within `sensing_radius` (released config:
  `sensing_radius: 1` grid cell); target knowledge is global. The abstract says "decentralized transformer policy" and "Hardware experiments
  using Georgia Tech's Robotarium show Teamformer decentrally coordinating up to 20 heterogeneous robots"; the hardware communication model is
  not stated in the abstract.
- Reconfiguration (code): logical and free. A join happens when the partner team is within `min_join_dist` (0.0 in the environment default
  and in test.py; released configs set `join_radius: 0`, the radius within which joinable teams are offered); otherwise the team moves one A*
  step toward the partner. The join itself moves the team to the partner's cell and
  combines them in the same step; a split (`Team.remove(index)`) removes the agent "and all agents behind this agent" in the same step. No
  docking duration, failure or capability side effect is modelled. A per-step penalty (`timestep_penalty: 2`) applies to all steps.
- Execution: decentralised per team head ("if the agent is not the head ... don't do anything" in the code). Team: heterogeneous capabilities;
  released config 4 agents, 4 capabilities, 4 targets on a 10 × 10 grid; abstract: "combinations of 100 different types of robots and tasks"
  in simulation, up to 20 robots on the Robotarium.
- Future work named by the paper: not available (full text not accessible).
- Evidence: simulation and hardware on the Robotarium. The abstract describes no physical coupling, and in the code a team is a list of agents
  sharing one position; that the Robotarium robots have no docking hardware is the earlier note's statement, not re-checked here.
- Difference from MASCOT: learns the composition of co-located logical teams against globally known task requirements with free, instant
  reconfiguration; MASCOT learns physical docking and splitting with time cost while boxes are undiscovered and knowledge moves only by contact
  or short-range radio.
- Threat: high for any claim of "first learned decentralised team composition" or "first learned split and merge decision"; medium for the
  protected sentence as a whole, because Teamformer lacks discovered tasks, limited communication about tasks and physical reconfiguration
  cost, and does not learn exploration.

**D2. Pathak, Lu, Darrell, Isola, Efros, "Learning to Control Self-Assembling Morphologies: A Study of Generalization via Modularity",
NeurIPS 2019 (arXiv comment "NeurIPS 2019 (Spotlight)").**
- Verification: arXiv API, [arXiv:1902.05546](https://arxiv.org/abs/1902.05546). VERIFIED (venue from the arXiv comment; the NeurIPS
  proceedings page was not opened, so give pages only after checking it).
- Read: full text, Sections 1-3 (environment, agent structure, action space).
- Decides: each limb decides at every step whether to link (parent end) or unlink (child end): "each limb can decide to attach another link at
  its parent-end or decide to unlink its child-end if already connected"; "Linking and unlinking are treated as dynamic actions".
- Learned, evolved, planned or engineered: learned (RL with a modular, message-passing policy).
- Tasks: known (standing up, locomotion). Communication: messages pass only between physically linked limbs. Reconfiguration: physical in
  simulation; linking attaches "the closest limb within a small radius"; the magnetic range is "approximately 1.33 times the length of a
  limb"; no time cost beyond the motion.
- Execution: decentralised across limbs. Team: homogeneous limbs (six at the start of training). Evidence: simulation (Unity ML).
- Difference from MASCOT: learned coupling for locomotion morphology, with no search for tasks, no allocation and no team mission.
- Threat: medium for "first learned physical coupling decision"; low for the protected sentence (no exploration, no discovered tasks).

**D3. Wu, Guo, Zhang, Sun, Zhang, Yu, "Learning to Self-Reconfigure for Freeform Modular Robots via Altruism Proximal Policy Optimization", IJCAI
2023, pp. 5494-5502.**
- Verification: Crossref, [doi:10.24963/ijcai.2023/610](https://doi.org/10.24963/ijcai.2023/610); abstract via OpenAlex. VERIFIED.
- Read: abstract only.
- Decides: module motions that reach a given target configuration (the self-reconfiguration problem). Learned (MARL, PPO variant). Tasks:
  target shape given. Communication: "limited communication and local observability" for distributed termination. Reconfiguration: physical
  (simulated freeform modules). Execution: distributed. Team: homogeneous modules. Evidence: simulation.
- Difference from MASCOT: learns how to reach a given shape, not whether or when to split or merge. Threat: none.

**D4. Zhao, Li, Lu, Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent
reinforcement learning", Mechatronics 101:103206, 2024 (IM-RMARL).**
- Verification: Crossref, [doi:10.1016/j.mechatronics.2024.103206](https://doi.org/10.1016/j.mechatronics.2024.103206). VERIFIED (metadata).
- Read: nothing new this session (no abstract in OpenAlex or Semantic Scholar; ScienceDirect not reachable). The earlier note had only search
  snippets: MADDPG-based "agent mapping" and "isomorphic experience sharing" to model "agent split and reorganization ... in the process of
  transportation". UNVERIFIED in content.
- Decides: not verified whether split or merge is a policy action. Learned (MARL). Tasks, communication, execution: not verified.
- Threat: low to medium, pending the full text.

**D5. Lu (Xin Lu; Crossref lists "Lu Xin"), Wu, Zhao, Li, "Dynamic Multi-Agent Deep Deterministic Policy Gradient for Autonomous Navigation of
Reconfigurable Unmanned Aerial Vehicle", ICRA 2024, pp. 10574-10580 (DMADDPG).**
- Verification: Crossref, [doi:10.1109/ICRA57147.2024.10611422](https://doi.org/10.1109/ICRA57147.2024.10611422); abstract via OpenAlex.
  VERIFIED.
- Read: abstract.
- Decides: navigation of modules and of the assembled vehicle; assembly happens "For the changes in task or environment"; the method handles
  "the action conflict problem caused by the disappearance of the UAV agent when multiple UAV modules are assembled". The abstract does not say
  the policy chooses when to assemble.
- Learned (MADDPG variant). Tasks: navigation with obstacles. Communication: not stated. Reconfiguration: physical, in midair. Execution:
  CTDE. Team: homogeneous UAV modules. Evidence: simulation and hardware.
- Difference from MASCOT: learns navigation through a reconfiguration triggered outside the policy. Threat: low.

**D6. Liu, Chen, Wang, "Alleviating bus bunching via modular vehicles", Transportation Research Part B: Methodological 189:103051, 2024.**
- Verification: Crossref, [doi:10.1016/j.trb.2024.103051](https://doi.org/10.1016/j.trb.2024.103051); abstract via
  [RePEc IDEAS](https://ideas.repec.org/a/eee/transb/v189y2024ics0191261524001759.html). VERIFIED.
- Read: abstract (passages): "infinite-horizon stochastic optimization model to determine the optimal splitting and merging strategy"; "we
  develop a customized deep Q-network (DQN) algorithm with multiple relay buffers" "to optimize the strategy for each MAV".
- Decides: when modular buses split and merge en route. Learned (DQN). Tasks: transit service on a fixed line (demand treatment not stated in
  the abstract). Communication: not stated. Reconfiguration: physical with operational cost. Execution: not stated (per-vehicle strategy).
  Team: homogeneous modular buses. Evidence: simulation.
- Difference from MASCOT: learned physical split and merge, but on a known route with no exploration and no task discovery.
- Threat: medium for "first learned physical split and merge"; low for the protected sentence.

**D7. Bezerra, dos Santos, Park, "Learning Policies for Dynamic Coalition Formation in Multi-Robot Task Allocation", IEEE Robotics and
Automation Letters 10(9):9216-9223, 2025.**
- Verification: Crossref title search, [doi:10.1109/LRA.2025.3592080](https://doi.org/10.1109/LRA.2025.3592080); preprint
  [arXiv:2412.20397](https://arxiv.org/abs/2412.20397) v3. VERIFIED.
- Read: arXiv v3 full text, Sections I, III (problem formulation) and VI.
- Decides: which task each robot commits to, so that coalitions of the required size form ("coalitions emerge" when enough robots commit);
  allocation is revised every step.
- Learned (MAPPO with spatial action maps, intention sharing and task-allocation revision).
- Tasks: discovered. "Robots observe the cells within their view range, defined by Rview cells"; "new tasks can appear at any time step"
  (Bernoulli spawn or instant respawn); each task has a level, "the number of robots required to execute it".
- Communication: range-limited: robots "communicate with others within a communication range of Rcomm cells".
- Reconfiguration: logical only (co-location at a task). Execution: decentralised (Dec-POMDP, CTDE). Team: homogeneous, scalability up to 1000
  robots. Evidence: simulation (grid world). Future work: "conducting experiments with physical multi-robot systems, such as multiple mobile
  manipulators collaboratively transporting heavy objects".
- Difference from MASCOT: learns allocation and coalition formation with discovered tasks and range-limited communication, but coalitions are
  momentary co-locations, robots are identical, and exploration is not a learned decision of its own.
- Threat: medium. It is the closest learned work on the "discovered tasks plus limited communication plus coalitions" side; it lacks physical
  composition and learned exploration.

**D8. Long and Liang, "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for Dynamic Multi-Robot Cooperative Task
Allocation", IEEE Robotics and Automation Letters 11(8):9120-9127, 2026.**
- Verification: Crossref, [doi:10.1109/LRA.2026.3703220](https://doi.org/10.1109/LRA.2026.3703220); abstract via OpenAlex. VERIFIED.
- Read: abstract only (closed access).
- Decides: "allocation, coalition formation, and congestion handling ... within a single framework" for "multi-stage scout-rescue missions with
  unknown and evolving task demands". Learned (GAT-PPO) with a hybrid A* motion layer.
- Tasks: demands unknown and evolving (whether scouts discover them is not stated in the abstract). Communication: not stated.
  Reconfiguration: logical (coalitions as co-assignment). Execution: not stated. Team: not stated. Evidence: simulation (grid urban rescue
  benchmarks).
- Difference from MASCOT: allocation-level coalitions, no physical composition. Threat: low to medium, pending the full text (allocation strand).

**D9. Deng, Gao, Jose, Wigness, Rogers, Reily, Reardon, Zhang, "Subteaming and Adaptive Formation Control for Coordinated Multi-Robot
Navigation" (STAF), Proceedings of the 9th Conference on Robot Learning, PMLR 305:2665-2677, 2025.**
- Verification: [mlanthology record](https://mlanthology.org/corl/2025/deng2025corl-subteaming) giving
  [PMLR v305 deng25b](https://proceedings.mlr.press/v305/deng25b.html); [arXiv:2509.16412](https://arxiv.org/abs/2509.16412). VERIFIED.
- Read: arXiv full text, Sections 3-4 and Limitations.
- Decides: when and how a formation team splits into subteams to pass a narrow corridor, and merges back afterwards (deep graph cut).
- Learned (hierarchical: learned graph cut, graph learning, RL low-level control). Tasks: goal positions known. Communication: not limited
  (graph over the team). Reconfiguration: logical (formation subteams), no docking. Execution: "STAF's high level for team division is executed
  in a centralized fashion"; "the number of subteams, as a hyperparameter, is decided manually" (Limitations).
- Team: homogeneous. Evidence: simulation and physical robots.
- Difference from MASCOT: learned split and regroup of a formation for navigation, not physical composition for carrying, with known goals.
- Threat: low.

**D10. Learned coalition structure generation outside robotics: Fenoy, Bistaffa, Farinelli, "An attention model for the formation of
collectives in real-world domains", Artificial Intelligence 328:104064, 2024; Shi, Tran, Liang, Mandal, Tran-Thanh, Du, "BRIDGE: Bi-Level
Reinforcement Learning for Dynamic Group Structure in Coalition Formation Games", ICLR 2026.**
- Verification: Crossref, [doi:10.1016/j.artint.2023.104064](https://doi.org/10.1016/j.artint.2023.104064);
  [mlanthology ICLR 2026](https://mlanthology.org/iclr/2026/shi2026iclr-bridge/). VERIFIED.
- Read: BRIDGE abstract (excerpts: "a novel scalable and sample-efficient approximation method based on deep reinforcement learning";
  evaluated "in both normal-form and sequential mixed-motive games"). Fenoy et al.: title and metadata only, plus a search-engine summary
  (attention encoder-decoder trained with deep RL to propose collectives), content UNVERIFIED.
- Decides: coalition structures. Learned. Tasks: known game or instance. Communication: not applicable. Reconfiguration: abstract (no cost).
  Execution: centralised solver. Evidence: simulation or benchmark instances.
- Difference from MASCOT: learned partitioning in abstract games, no robots, no discovery. Threat: none for the protected sentence; they show
  that "learning coalition structures" in itself is not new.

**D11. Song, Bai, Wakamiya, "Cooperative Transportation Without Prior Object Knowledge via Adaptive Self-Allocation and Coordination",
[arXiv:2602.19070](https://arxiv.org/abs/2602.19070), preprint, v2 Feb 2026.**
- Verification: arXiv API. VERIFIED (metadata; preprint, no venue).
- Read: abstract.
- Decides: how many agents gather at each detected cargo ("recruit nearby agents, and autonomously form a transportation team with an appropriate
  size"). Engineered (attraction density field, centroidal Voronoi tessellation, control barrier functions).
- Tasks: discovered ("does not require any prior knowledge of cargo locations or sizes"; local sensing). Communication: local (neighbours).
  Reconfiguration: logical (agents surround the cargo; no robot-to-robot docking). Execution: decentralised. Team: homogeneous. Evidence:
  simulation.
- Difference from MASCOT: rule-based team sizing around discovered objects, no docking, no learning. Threat: low.

**D12. Yu and Kriegman, "Robots that redesign themselves through kinematic self-destruction", [arXiv:2603.12505](https://arxiv.org/abs/2603.12505),
preprint, Mar 2026.**
- Verification: arXiv API. VERIFIED (metadata; preprint).
- Read: abstract. Decides: which links to break off ("learns in simulation when and how to simplify a robot's body through self-destruction").
  Learned (autoregressive sequence model). Tasks: locomotion. Reconfiguration: physical, irreversible. Team: one robot. Evidence: simulation and
  hardware transfer.
- Difference from MASCOT: a single body learns to shed parts for locomotion; no team, no tasks to find. Threat: none (but it blocks "first
  learned decision to separate parts of a robot" if anyone were tempted to write it).

**D13. Learned teaming with exogenous team changes (one line each; learning strand):** Li et al., "Multi-Robot Open Adaptive Teaming Across
Unseen Environments, Partners, and Scales" (HOLA), [arXiv:2607.04972](https://arxiv.org/abs/2607.04972), preprint 2026: "team composition changes
dynamically within episodes", but the changes are given, not decided. Kato et al., "Design of a Multi-robot Coordination System based on
Functional Expressions using Large Language Models", IROS 2024, pp. 3447-3454,
[doi:10.1109/IROS58592.2024.10802571](https://doi.org/10.1109/IROS58592.2024.10802571): GPT-4 coordinates machines by their "functional
expressions" in unforeseen situations; not learned in the RL sense, no physical composition. Threat: none.

### E. Classical coalition formation and how robotics treats a capability that exists only in a coalition

**E1. Shehory and Kraus, "Methods for task allocation via agent coalition formation", Artificial Intelligence 101(1-2):165-200, 1998.**
- Verification: Crossref, [doi:10.1016/S0004-3702(98)00045-9](https://doi.org/10.1016/S0004-3702(98)00045-9). VERIFIED (metadata).
- Read: not read this session. Content as summarised by Vig and Adams 2006 (E3 abstract): coalition formation algorithms "in both super additive
  and non-super additive environments", negotiation-based and distributed-problem-solving techniques. Decides: which agents form which
  coalition for which task. Planned (distributed greedy algorithms). Tasks: known. Threat: none.

**E2. Sandholm, Larson, Andersson, Shehory, Tohmé, "Coalition structure generation with worst case guarantees", Artificial Intelligence
111(1-2):209-238, 1999; Rahwan, Michalak, Wooldridge, Jennings, "Coalition structure generation: A survey", Artificial Intelligence 229:139-174,
2015.**
- Verification: Crossref, [doi:10.1016/S0004-3702(99)00036-3](https://doi.org/10.1016/S0004-3702(99)00036-3),
  [doi:10.1016/j.artint.2015.08.004](https://doi.org/10.1016/j.artint.2015.08.004). VERIFIED (metadata).
- Read: not read. Decides: the partition of agents into coalitions (CSG). Planned/optimised. Tasks: known values. Threat: none.

**E3. Vig and Adams, "Multi-robot coalition formation", IEEE Transactions on Robotics 22(4):637-649, 2006.**
- Verification: Crossref, [doi:10.1109/TRO.2006.878948](https://doi.org/10.1109/TRO.2006.878948); abstract via OpenAlex. VERIFIED.
- Read: abstract. "A well-known multi-agent coalition formation algorithm has been studied in order to identify the necessary modifications to
  facilitate its application to the multi-robot domain"; "simulation and actual robot experiments".
- Decides: coalitions for "assigned missions". Planned (adapted Shehory-Kraus style algorithm). Tasks: assigned (known). Communication: not
  stated in the abstract. Reconfiguration: logical. Execution: not stated. Evidence: simulation and hardware. Threat: none.

**E4. Gerkey and Matarić, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems", International Journal of Robotics
Research 23(9):939-954, 2004.**
- Verification: Crossref, [doi:10.1177/0278364904045564](https://doi.org/10.1177/0278364904045564); full text from a course copy
  ([TAMU PDF](https://cse-robotics.engr.tamu.edu/dshell/cs689/papers/gerkey04formal.pdf)) whose pagination matches the journal. VERIFIED.
- Read: Sections 5.3-5.4.
- Content: §5.3 (p. 947): "Many MRTA problems involve tasks that require the combined effort of multiple robots. In such cases, we must consider
  combined utilities of groups of robots, which are in general not sums over individual utilities ... if a task requires a particular skill or
  device, then any group of robots without that skill or device has zero utility with respect to that task"; "In the multi-agent community, the
  ST-MR-IA problem is referred to as coalition formation". §5.4 (p. 948): "The ST-MR-TA class of problems includes both coalition formation and
  scheduling", with the package example: "The number of packages and their destinations are known in advance, as is the size of each package,
  which determines the number of robots required to carry it".
- Decides: taxonomy (ST/MT, SR/MR, IA/TA). Tasks: known in advance in the canonical ST-MR-TA example. Threat: none. It is the standard name for
  MASCOT's carrying requirement and states that a capability may exist only in a group.

**E5. Parker and Tang, "Building Multirobot Coalitions Through Automated Task Solution Synthesis", Proceedings of the IEEE 94(7):1289-1305, 2006
(ASyMTRe).**
- Verification: Crossref, [doi:10.1109/JPROC.2006.876933](https://doi.org/10.1109/JPROC.2006.876933). VERIFIED (metadata).
- Read: not read. Decides: which robots combine sensing and computing capabilities (information sharing) into a coalition for a task.
  Planned. Threat: none. Follow-up: Zhang and Parker, "IQ-ASyMTRe: Forming Executable Coalitions for Tightly Coupled Multirobot Tasks", IEEE
  T-RO 29(2):400-416, 2013, [doi:10.1109/TRO.2012.2228135](https://doi.org/10.1109/TRO.2012.2228135) (Crossref title search VERIFIED; not
  read). Note: the DOI 10.1109/TRO.2013.2238075 that one might guess does not exist (Crossref 404).

**E6. Service and Adams, "Coalition formation for task allocation: theory and algorithms", Autonomous Agents and Multi-Agent Systems
22(2):225-248, 2011; Korsah, Stentz, Dias, "A comprehensive taxonomy for multi-robot task allocation", IJRR 32(12):1495-1512, 2013; Jang, Shin,
Tsourdos, "Anonymous Hedonic Game for Task Allocation in a Large-Scale Multiple Agent System" (GRAPE), IEEE T-RO 34(6):1534-1548, 2018.**
- Verification: Crossref, [doi:10.1007/s10458-010-9123-8](https://doi.org/10.1007/s10458-010-9123-8),
  [doi:10.1177/0278364913496484](https://doi.org/10.1177/0278364913496484),
  [doi:10.1109/TRO.2018.2858292](https://doi.org/10.1109/TRO.2018.2858292). VERIFIED (metadata).
- Read: not read. All planned or game-theoretic, known tasks. Threat: none. These belong mainly to the allocation strand.
- Recent survey: Meng, Li, Hong, Chen, "A Survey on Optimal Coalition Structures Among Autonomous Agents", IEEE/CAA Journal of Automatica
  Sinica 13(10):2193-2209, 2026, [doi:10.1109/JAS.2026.125921](https://doi.org/10.1109/JAS.2026.125921) (Crossref; abstract via OpenAlex):
  coalition structure generation "through the lens of three scenarios: the grand coalition, multiple coalitions and graph-restricted
  coalitions". Threat: none.

## 4 Facts for modelling an s-bot type system

Every fact below was read this session in the primary PDF (author copies hosted by the University of Sheffield, Groß's group, and by EPFL for
Mondada et al. ECAL 2005; the IEEE and Springer page numbers on the PDFs match Crossref). Page numbers are the journal or proceedings pages
printed on the PDF, located by the page breaks of the extracted text.

### 4.1 The robot (s-bot)
- Size and mass: "a total height of 19 cm, a diameter of 12 cm, and weighs approximately 700 g" (Nouyan et al. 2009, p. 698; Groß et al.
  ICRA 2006, p. 2559 gives the same 19 cm and 700 g). Source: [Nouyan 2009 PDF](https://sheffield.ac.uk/media/22891/download),
  [Groß ICRA 2006 PDF](https://sheffield.ac.uk/media/23029/download).
- Drive: "differential treels system—a combination of tracks and two external wheels"; the turret rotates relative to the chassis, so
  connected s-bots can move in a common direction (Nouyan 2009, p. 698).
- Connection: a gripper grasps another s-bot's ring; an s-bot "can receive connections on more than two-thirds of its perimeter"
  (Nouyan 2009, p. 699). The gripper has optical barriers that detect an object between the jaws (O'Grady 2010, p. 441).
- Speed (derived, state as derived): "The distance an s-bot can cover on ground G0 or G1 during the time period of 15 s is about 232 cm" at
  the transport controller's maximum speed (Groß ICRA 2006, p. 2561), i.e. about 15.5 cm/s. The same paper gives the six-s-bot transport speed
  "8.20 cm s−1, which is about 55% of the maximum speed of a single s-bot moving without any load" (p. 2563), i.e. about 14.9 cm/s. In the
  assembly controller of Groß et al. T-RO 2006 the traction command is scaled so that "A value of 20 corresponds approximately to a speed of
  6.5 cm/s" (Section IV-C, p. 1122); the paper's maximum-speed rule (its Eq. 1) did not survive text extraction, so the approach speed used is
  not recorded here.
- Pulling force of one s-bot (teleoperated measurement): 2-4.7 N depending on the ground; two connected s-bots pull on average 1.4 times the
  sum of their single forces, and the gain stays above 1 up to five s-bots (Mondada et al. ECAL 2005, Table 1).
- Sensing and signalling: omnidirectional camera; red prey seen at "up to 70–90 cm", blue, green or yellow objects at "35–60 cm", distances
  precise only "up to 30 cm" (Nouyan 2009, p. 699). In O'Grady 2010 the camera "can detect other s-bots' LEDs up to about 40 cm away or an
  external light source up to about 400 cm away" (p. 441-442). Eight RGB LED sets and loudspeakers are the only communication channel; the
  vision software "cannot discriminate between more than four colors reliably" (Nouyan 2009, p. 700, footnote 3). Constraint C4 of the task:
  "communication among robots is unreliable and limited to a small set of simple signals that are locally broadcast" (Nouyan 2009, p. 696).
- Hill sensing: a 3-axis accelerometer/inclinometer detects slopes a single s-bot cannot climb (O'Grady 2010, p. 442-443).

### 4.2 How many s-bots an object needs (capability created by coupling)
- 800 g prey: "The prey weighs 800 g and requires the cooperative effort of two or more s-bots to be moved" (Nouyan 2009, p. 699). In a
  hardware trial "This s-bot alone is not strong enough to pull the prey. However, shortly after, another s-bot becomes part of the pulling
  structure ... The so-formed group of two s-bots starts moving the prey" (p. 703). "a pulling structure of 2–3 s-bots seems to be the optimal
  configuration for this particular transport task" (p. 704). A seven-s-bot linear pulling structure failed because "most members cannot
  perceive the path" (p. 705): more is not better.
- 813 g object, pre-attached: on ground G0 "one s-bot alone was nearly incapable of moving the object"; two and three s-bots moved it more than
  60 cm in all 90 trials of 15 s; "a chain of two s-bots is sufficient for reaching near optimal performance (i.e., 91% of the theoretical upper
  bound)"; "There seems to be no gain in performance by adding the third s-bot" (Groß ICRA 2006, p. 2561). On a high-grip ground G1 "a
  single s-bot itself is already capable of transporting the object" (p. 2561): the threshold depends on ground friction.
- 2310 g object: "a group of four s-bots may not always be sufficient"; four s-bots in a star formation move it at "about 1 cm s−1"; "a group
  of six s-bots pulling and/or pushing the object is always capable of moving the object" (Groß ICRA 2006, p. 2562).
- Rule for a model: the number needed is a threshold on total pulling force that depends on object mass, ground friction and the connection
  pattern, not a fixed integer per object (Groß ICRA 2006, Figs. 3-4: the arrangement changes performance).

### 4.3 How s-bots search (Nouyan 2009, Section IV, p. 699-702)
- "If an s-bot does neither perceive a chain nor the nest, it performs a random walk (state search chain)". A robot that finds a chain or the
  nest follows its perimeter; at the tail it joins with probability Pin per time step; only the tail member leaves, with probability Pout per
  time step; "The process of probabilistically joining/leaving a chain is at the basis of the exploration of the environment, as it allows the
  formation of new chains in unexplored areas."
- Chosen values "Pin = 0.14 and Pout = 0.007", chosen in simulation; "A more elaborate strategy would be to let the robots themselves adapt
  their parameters" (p. 701). Chains encode direction with three LED colours in a cyclic pattern (CDP chains).
- Chain geometry: mean spacing between chain members 27 cm; first member to nest 30.5 cm; last member to prey at most 38.5 cm (p. 702). Robots
  needed for a path grow with nest-prey distance D: Table I gives Np = 0, 1, 2, 3, 4, 6, 7, 8 path robots for D = 30 to 240 cm, plus two
  transporters.

### 4.4 Who decides to assemble, and on what signal
- Prey retrieval (Nouyan 2009, pp. 700-702): no robot decides centrally. A chain that reaches the prey stays, which "automatically recruits
  other s-bots to assemble to the prey" (p. 700). Assembly is triggered by perceiving red (p. 702): "Initially, the prey is the only object with red LEDs. Upon
  connection, an s-bot activates its own LEDs in red. Therefore, it becomes itself an object with which to establish a connection." Transitions:
  "Assemble → Recovery: if Tassembly = 90 s has elapsed; Assemble → Transport Target: if connected to an object". Transport starts when enough
  s-bots are attached; in the companion ICRA paper, connected s-bots wait until no unconnected (blue) teammate is visible (Groß ICRA 2006,
  p. 2562-2563).
- Hill crossing (O'Grady 2010, Section 5.1, p. 443-444): each s-bot first navigates alone. "If the s-bot finds itself on a hill too difficult
  for it to pass alone (detected using its 3D accelerometers), or if it sees ... a green s-bot or a red s-bot, it illuminates its green LEDs
  and retreats". Near another green s-bot, an s-bot "can become, with a given probability, the seed that triggers the process of
  self-assembly"; the seed lights red and waits for a timeout. So the trigger is individual failure detected by on-board sensing, spread by
  LED colour; the seed is chosen at random.
- Robot rescue (O'Grady 2010, p. 451-452): a rescuer that cannot move a broken robot lights red "to attract help"; on group failure "individual
  attached s-bots probabilistically detach and revert to individual action", so the group tries other configurations at random.
- "the choice between modifying group behaviour and reverting to independent execution is task specific and is therefore decided in advance
  when implementing the strategy" (O'Grady 2010, Fig. 10 caption, p. 447).

### 4.5 Connection and assembly times, success rates
- Six s-bots around a 2310 g object: "In 26 out of 30 trials, all six s-bots connected. Out of the 180 connections required ... we recorded
  only 5 failures"; "In 20 out of the 26 trials, the whole group could successfully self-assemble within 83 s, in the other trials
  self-assembly was successfully completed within 167 s" (Groß ICRA 2006, p. 2563). Success criterion: object in the target zone within 300 s.
- One s-bot connecting to a prey: "In all 160 trials, the s-bots succeeded"; mean completion 22.6 s from 25 cm and 34.9 s from 50 cm (Groß et
  al. T-RO 2006, p. 1122). Six s-bots plus prey: 199 connections succeeded, 5 failed, all seven objects connected in 30 of 34 trials, on average
  in 96.4 s (p. 1124). Sixteen s-bots: "190 out of 192 times an s-bot succeeded" (p. 1126).
- Prey retrieval, first set (N, D) = (2, 30), (4, 60), (8, 120), 10 trials each: 29 of 30 trials completed all three sub-tasks. Recruitment
  dominated: "on average 211.9 and 133.3 s for setups (2, 30) and (4, 60)", 85.1 s with 8 s-bots (Nouyan 2009, p. 703-704). Example trial
  N = 8, D = 120 cm: path formed within 96 s, first robot gripped at 144 s, task complete at 307 s (p. 703).
- Prey retrieval, second set (70 setups, one trial each, N = 1-12, D = 60-240 cm, 25 min trials): a path was formed in 44 of the 46 setups
  where it was possible; the whole task was completed in 27 of the 33 setups where enough robots existed (p. 704-705). Failure causes: a
  gripper opened during transport (for example on empty batteries), a non-linear path used one robot too many, a seven-robot pulling line lost
  sight of the path.
- Hill crossing: in all 260 trials "the group-level response mechanism correctly classified the environment and provoked the appropriate
  system response (self-assembly or no self-assembly)" (O'Grady 2010, p. 445). Two s-bots: preemptive assembly 54.1 s in the no-hill arena
  versus 22.9 s for the response strategy; 80.4 s for the response strategy on the difficult hill (p. 446); break-even fraction of no-hill
  environments "α ≈ 0.457" (p. 447). Arena 210 cm × 105 cm; moderate hill 2.8 cm, difficult hill 6.5 cm (p. 442).

### 4.6 What is learned, evolved or engineered in the s-bot line
- Nouyan 2009: behaviour-based finite state machine designed by hand; Pin and Pout tuned in simulation; the Assemble perceptron and the
  Transport-Blind recurrent network have "connection strength parameters ... synthesized by an evolutionary algorithm" (p. 702). The decision
  to join a chain, to assemble and to start transport is hand-designed.
- Groß ICRA 2006: the self-assembly network and the transport network "were shaped in a single artificial evolution in the context of a
  cooperative transport task in simulation"; the hardware experiments used the evolved assembly module and a "simple, handcoded transport
  module" (p. 2559).
- O'Grady 2010: all strategies are hand-designed; "In this study, we have not considered learning" and "Learning in particular is an important
  avenue for future research in self-assembling systems" (p. 452-453).
- No paper in this line learns when to assemble or split from experience at run time; evolution shapes low-level assembly and transport
  controllers offline.

### 4.7 What an honest s-bot type instance in MASCOT's framework would contain (inference from 4.1-4.6, not a source statement)
- Identical units, each able to search alone; a capability threshold k(object) that depends on mass and friction (2 for about 800 g on
  moderate friction, up to 6 for 2310 g); local signalling within tens of centimetres (LED colour) rather than radio; assembly time of the order
  of 1-3 min for six robots with a few per cent connection failures; transport about half of the free speed; a cost for too many units in one
  line (perception loss). The engineered reference decision rules are: search alone; assemble when a red (attached) robot or the object is seen
  (Nouyan 2009); assemble on failure detected by sensors (O'Grady 2010); detach at random on group failure (O'Grady 2010).

## 5 Errors found in the earlier notes

Files checked: `research_notes/hardware_prior_art_20261103.md` (HW), `research_notes/MASCOT 비교군 선행연구 조사/03_physical_coupling_split_merge.md`
(N03), `research_notes/MASCOT 직접 선행연구 추가 조사/B_learned_reconfiguration_exploring.md` (NB), `reports/MASCOT 비교군 선행연구 조사.md` (RPT).

| # | Where | What the earlier note says | What the source says | Fix |
|---|---|---|---|---|
| 1 | HW §3.8 | Teamformer marked "[PRIOR FULL + code]" | N03/RPT and note 07 say the paper text was never read (AB + CODE); this session found no accessible full text | Change the label to "abstract + code"; do not cite section numbers or future work |
| 2 | RPT, range matrix, row "Butler & Fabricant 2008" | "과업·환경 미지 ●" (tasks and environment unknown) | "an initially unknown environment with a set of predefined locations (goals) that need to be visited" (Butler and Fabricant, Section 2) | Terrain unknown, goals known: change to ◐ |
| 3 | RPT, Teamformer paragraph | All target positions and requirements are global "and do not change during the episode" | True for the released configs; the code also has an optional `do_dynamic_targets` mode (targets added at a random step 10-25, visible to all), set `False # True` in test_config.yaml with `base_num_targets: null # 20` | Say "in the released configuration"; the paper may report a dynamic-target test |
| 4 | NB #1 and HW §3.9 | Bezerra et al. cited as arXiv 2412.20397, "no journal ref on arXiv" | Published: IEEE RA-L 10(9):9216-9223, 2025, doi:10.1109/LRA.2025.3592080 (Crossref) | Cite the RA-L version (RPT says "RA-L 2025" without volume and pages) |
| 5 | HW §3.2 | MoonBot "IEEE T-FR (accepted)" | IEEE Transactions on Field Robotics 2:847-874, 2025, doi:10.1109/TFR.2025.3624346 (Crossref) | Cite the published version |
| 6 | RPT survey list | "Liang et al. IJRR 2024" | IJRR 44(5):740-767, print issue 2025, doi:10.1177/02783649241283847 (Crossref) | Cite volume, issue and year of the issue |
| 7 | N03 Q2 and RPT | O'Grady et al. 2010 content at snippet level; "the exact decision mechanism (timeout-based? failure-triggered?) is unverified" | Failure-triggered: a robot that detects a hill too steep (accelerometer) or sees a green or red robot lights green and retreats; a nearby aggregating robot becomes the seed with a given probability and waits for a timeout; "we have not considered learning" (pp. 443-444, 453) | Use these verified facts; the D3p/P2 provenance statement in N03 stands |
| 8 | HW §1 | Mondada et al. 2004 concept "10 to 30" s-bots [SNIP] | Not verifiable this session (full text inaccessible) | Do not cite the number unless the paper is read |
| 9 | HW §3.1, Groß et al. ICRA 2006 row | Only the 813 g object; implies one s-bot cannot move it | On high-grip ground G1 "a single s-bot itself is already capable of transporting the object" (p. 2561); a 2310 g object needed up to six (p. 2562) | Not an error but an omission: the number of robots needed depends on ground friction and object mass |
| 10 | HW §3.1, Nouyan row | Quotes the robots as "identical in hardware and control" | The abstract writes the word in quotation marks ("“identical” in hardware and control") | Keep the inner quotation marks if quoted |

Apart from the publication-status and year labels in rows 4-6, no metadata error was found: the 39 works of this strand cited in the earlier
notes whose DOIs were re-resolved on Crossref this session match the cited titles, authors, venues and pages (Section 7.4 lists them).

## 6 Works the earlier notes missed

Relevant to decision (3) or to the hardware lineage, not found in HW, N03, NB or RPT (search by title in those files):

| Work | Why it matters | Record |
|---|---|---|
| Mondada, Bonani, Guignard, Magnenat, Studer, Floreano, "Superlinear Physical Performances in a SWARM-BOT", ECAL 2005, LNCS 3630:282-291 | Measured capability from coupling (two s-bots pull 1.4 times the sum of singles); robots teleoperated | A2 |
| O'Grady, Christensen, Pinciroli, Dorigo, AAMAS 2010 extended abstract (known to N03 at abstract level, now read in full) | Assembly and disassembly in response to obstacles met in unknown order, "preprogrammed" | A11 |
| Bray and Groß, "Recent Developments in Self-Assembling Multi-Robot Systems", Current Robotics Reports 4(4):101-116, 2023 | Survey: task-driven self-assembly algorithms listed are all rule-based | A12 |
| Singh et al., "Physical Coupling for Collaboration in Heterogeneous Robot Teams", IEEE RA-L 11(3):2881-2888, 2026 | Heterogeneous physical coupling that shares power and data, hardware | B5 |
| Zhao et al., "Snail-inspired robotic swarms ...", Nature Communications 15:3647, 2024 | Coupling swarm outdoors; operator commands; autonomous decisions named as future work | B5 |
| Si et al., "Self-reconfigurable robotic fish swarms ...", Science Advances 12(2):eadz2458, 2026 | Autonomous assembly and disassembly with communication through connectors; transports objects | B5 |
| Yi et al., "Reconfigurable robot swarms for terrain traversal with passive coupling mechanisms", Autonomous Robots 49(3):20, 2025 | Journal version of PuzzleBots (HW cites only RSS 2023) | B5 |
| Tu et al., "Locomotion and self-reconfiguration autonomy for spherical freeform modular robots", IJRR 45(3):477-500, 2026 | Library-driven (planned) reconfiguration | B5 |
| Huang et al., "TransforMARS", arXiv:2509.14025 (ICRA 2026) | Planned fault-tolerant reassembly of aerial modules | B5 |
| Satonaka et al., "CRAGE and GNN-based AI architecture for autonomous transitions in modular robots", Artif. Life Robot. 31(1):265-279, 2026 | Possibly a learned transition decision; content UNVERIFIED | B5 |
| Song, Bai, Wakamiya, arXiv:2602.19070, 2026 | Engineered team sizing around cargo discovered by local sensing | D11 |
| Yu and Kriegman, arXiv:2603.12505, 2026 | A single robot learns when to shed links | D12 |
| Fenoy, Bistaffa, Farinelli, Artificial Intelligence 328:104064, 2024; Shi et al., BRIDGE, ICLR 2026 | Learned coalition structure generation (abstract settings) | D10 |
| Sandholm et al., AI 111:209-238, 1999; Rahwan et al., AI 229:139-174, 2015; Meng et al., IEEE/CAA JAS 13(10):2193-2209, 2026 | Coalition structure generation classics and a 2026 survey | E2, E6 |
| Parker and Tang, Proc. IEEE 94(7):1289-1305, 2006 (ASyMTRe) | Coalitions that combine capabilities by information sharing (RPT names only the 2013 follow-up IQ-ASyMTRe, without a DOI; now verified) | E5 |
| Kato et al., IROS 2024, pp. 3447-3454 | LLM coordination by functional expressions (low relevance) | D13 |

Known to RPT but not to the three notes, confirmed here: STAF (CoRL 2025) and HOLA (2026).

## 7 Search log

All searches on 2026-11-14. "Relevant" means relevant to decision (3) or to the hardware lineage.

### 7.1 Web search (search engine, standard mode)

| # | Query | Returned |
|---|---|---|
| 1 | Nouyan Groß Bonani Mondada Dorigo "Teamwork in self-organized robot colonies" pdf iridia | Sheffield-hosted PDF (used) |
| 2 | O'Grady Groß Christensen Dorigo "Self-assembly strategies ..." pdf | Sheffield PDF (used) |
| 3 | Groß Tuci Dorigo Bonani Mondada "Object transport by modular robots that self-assemble" pdf | Sheffield PDF (used) |
| 4 | Boehme Hollinger Teamformer heterogeneous multi-robot team formation ICRA 2026 pdf | No Teamformer hit; unrelated team-formation papers |
| 5 | reinforcement learning when to dock modular robots self-assembly decision 2025 | Pivoting-cube RL self-assembly (shape), MoonBot RL, satellite RL; nothing on when to dock |
| 6 | multi-agent reinforcement learning physically connected robots merge split team composition 2026 arXiv | STAF; coupled-transport MARL; no learned physical split or merge |
| 7 | learned coalition formation multi-robot task allocation reinforcement learning RA-L 2025 coalition | Bezerra et al., RA-L 10(9) (venue confirmed later on Crossref) |
| 8 | self-reconfigurable modular robot swarm exploration split merge decision unknown environment 2024 | Fabricant 2009 thesis (same line as Butler); nothing new |
| 9 | STAF swarm split subteams regroup hierarchical learning bottleneck formation CoRL | STAF, CoRL 2025 (D9) |
| 10 | modular autonomous vehicles reinforcement learning docking undocking en-route decision 2025 transportation research | Docking control (MPC, TD3), optimisation of MAV hubs, a review; no new learned en-route decision |
| 11 | coalition structure generation deep reinforcement learning graph neural network 2024 | Fenoy et al. AI 2024; BRIDGE ICLR 2026 (D10) |
| 12-15 | PDFs for Groß T-RO 2006, Groß and Dorigo 2009, Mondada 2004, "Superlinear physical performances" | Sheffield and EPFL PDFs; Mondada 2004 inaccessible |
| 16 | Butler Hays "Task allocation for reconfigurable teams" 2015 pdf | No PDF |
| 17 | Bray Groß "Recent Developments in Self-Assembling Multi-Robot Systems" pdf | White Rose open-access PDF (used) |
| 18 | Gerkey Matarić "A formal analysis and taxonomy ..." pdf | TAMU course copy (used) |
| 19 | robots learn when to physically connect or disconnect deep reinforcement learning swarm self-assembly task 2025 2026 | Pathak 2019; Yu and Kriegman 2026 (D12); a Princeton thesis on RL self-assembly (not opened); swarm separation (not coupling) |
| 20 | reconfigurable UAV swarm assembly disassembly decision reinforcement learning task-driven 2025 | TransforMARS (planned); QMIX redeployment without physical coupling; a review |
| 21 | heterogeneous robot team composition learning unknown tasks discovered online physical docking AAMAS 2026 | CASH, HOLA, STEAM; none with docking |
| 22 | "CRAGE" GNN "autonomous transitions in modular robots" | Metadata only |
| 23 | O'Grady Christensen Pinciroli Dorigo "... dedicated morphologies ..." AAMAS 2010 pdf | IFAAMAS PDF (used) |

### 7.2 arXiv API (export.arxiv.org), hits since 2023 screened by title and abstract

| Query | Hits (since 2023) | Relevant |
|---|---|---|
| all:Teamformer; au:"Boehme N"; ti:"team formation" AND au:Hollinger | 3, 0, 0 | None (no Teamformer preprint) |
| abs:"self-assembly" AND abs:"reinforcement learning" AND (cat:cs.RO OR cat:cs.MA) | 1 (0) | None |
| abs:docking AND abs:"multi-agent reinforcement learning" | 0 | None |
| abs:"modular robots" AND abs:"reinforcement learning" AND abs:exploration | 2 (2) | None |
| abs:split AND abs:merge AND abs:"reinforcement learning" AND cat:cs.RO | 3 (3) | None |
| abs:"team formation" AND abs:"reinforcement learning" AND (cat:cs.RO OR cat:cs.MA) | 5 (2) | None new (bilateral team formation, known; STAF ICRA precursor) |
| abs:"coalition formation" AND abs:"reinforcement learning" AND cat:cs.RO | 2 (2) | Allocation-strand only |
| all:reconfigurable AND all:"reinforcement learning" AND all:"multi-robot" | 3 (2) | Mishra IROS 2026 (known) |
| all:"self-reconfigurable" AND all:learning AND cat:cs.RO | 4 (3) | None (environment exploitation, satellites) |
| all:marsupial AND cat:cs.RO | 17 (11) | None learned (tether planning, map compression) |
| all:"physically connect" AND cat:cs.RO | 16 (7) | MobiDock (known), connective legged robots (known) |
| all:coalition AND all:"multi-robot" AND all:learning | 5 (5) | Bezerra (known); AssemblyGrid, SADCHER (allocation strand) |
| all:"cooperative transport" AND all:recruit | 2 (2) | Song et al. 2026 (D11) |
| all:"heterogeneous" AND all:"team formation" AND cat:cs.RO | 1 (1) | Ginting et al. 2024 (planned MDP; allocation strand) |
| id_list checks for 25 arXiv records (Section 3) | | Metadata verified |

### 7.3 OpenAlex

- Forward citations since 2023: Teamformer 0; Butler and Hays 2015, 1 (map fusion, irrelevant); Butler and Fabricant 0; O'Grady 2010, 13 (Bray
  and Groß survey new; others irrelevant); Bezerra 2025, 18 (allocation works, no physical coupling); Liu 2024, 25 (transit operations
  research, one DRL skip-stop paper, no exploration).
- Forward citations since 2024 filtered by title keywords (assembl, dock, modular, reconfig, coalition, team, split, merge, connect, morpholog,
  transport, chain, link): Nouyan 2009, 16 citing / 1 keyword hit (occlusion-based transport, not composition); Groß T-RO 2006, 36 / 21 (Singh
  RA-L 2026, PuzzleBots AuRo 2025, Tu IJRR 2026, CRAGE 2026 new); Mathews 2017, 31 / 11 (SnailBot 2024, fish swarms 2026 new); Pathak 2019,
  15 / 7 (none relevant); Bray and Groß 2023, 19 / 10 (none new).
- Relevance search since 2024 (round 6): "learning when robots dock or split team composition exploration"; "self-assembling robots
  reinforcement learning cooperative transport decision"; "modular robots physical connection multi-agent reinforcement learning task
  allocation"; "split and merge robot team reinforcement learning physical coupling"; "learned self-assembly on demand swarm robots". Nothing
  relevant beyond known items (two titles checked by abstract: "Facultative Swarming" 2026, a position paper on switching between central and
  swarm control; "Modular Reinforcement Learning For Cooperative Swarms" 2026, foraging without coupling).
- Round 7: "marsupial robots reinforcement learning deploy retrieve passenger" (0 results); "robots physically connect to carry objects explore
  unknown environment autonomous decision" (nothing relevant in the top 12); "coalition formation physically coupled robots docking" (nothing
  relevant). Rounds 6 and 7 added no relevant work, which meets the stop rule.

### 7.4 Crossref

- DOI resolution (api.crossref.org/works/DOI) for every DOI in Section 3. Works cited in the earlier notes whose DOIs matched: Mondada
  2004; Mondada 2005 RAM; Groß T-RO 2006; Groß ICRA 2006; Groß and Dorigo 2009; Nouyan 2009; O'Grady 2010; O'Grady ECAL 2005; Ampatzis 2009;
  Swarmanoid 2013; MNS 2017; Gerkey and Matarić 2004; Vig and Adams 2006; Shehory and Kraus 1998; Korsah 2013; Service and Adams 2011; Jang
  2018; Butler and Fabricant 2009; Butler and Hays 2015; Butler 2012; Teamformer 2026; IAOM 2026; Liu 2024; ModQuad 2018; Flying Gripper 2018;
  Ozkan-Aydin 2021; Roboat 2019; Wilcox 2007; Shapeshifter 2020; Dutta 2019; Roehr 2022; Lee ICRA 2021; IM-RMARL 2024; DMADDPG 2024; Wu
  IJCAI 2023; TEMP boats 2015; Liang IJRR; Tuci 2018; LIMMS UR 2022 (via arXiv). 39 in total.
- Title searches (query.bibliographic): Bezerra et al. (found RA-L 10(9)); Fenoy et al.; STAF (found only an earlier paper by the same group,
  "Coordinated Multi-Robot Navigation with Formation Adaptation", ICRA 2025, pp. 11384-11391, doi:10.1109/ICRA55743.2025.11128457; the CoRL
  paper is in PMLR, not Crossref); IQ-ASyMTRe (T-RO 29(2):400-416); O'Grady AAMAS 2010.
- One guessed DOI failed and is not used: 10.1145/1186778.1186782 (it is a survey of autonomic communications, not Tuci et al.); 10.1109/
  TRO.2013.2238075 (404).

### 7.5 Sources that could not be opened

IEEE Xplore document pages (no content returned, so no Teamformer, DMADDPG or Butler 2012 text); Springer article pages (redirect to a login
flow: Mondada 2004, Mondada ECAL 2005 abstract page); EPFL Infoscience bitstreams (HTML application, HTTP 405 through WebFetch); science.org
(Science Advances fish swarm page blocked); ScienceDirect not tried (earlier notes record a captcha; IM-RMARL and Butler and Hays remain
unread). Semantic Scholar and OpenAlex returned no abstract for IM-RMARL, Butler and Hays 2015, Mondada 2004, Mondada ECAL 2005 and CRAGE.
Not searched: Chinese- and Japanese-language literature, patents.

### 7.6 Direct search for the decisive case (negative result)

Question: is there a work in which the decision to combine or separate is learned while the tasks still have to be found and communication is
limited? Queries aimed at it: web 5, 6, 8, 19, 20, 21; every arXiv query in 7.2 except the Teamformer lookup and the id_list checks; OpenAlex
round 6 (all five) and round 7 (all three); forward
citations of Teamformer, Pathak, Butler and Fabricant, Butler and Hays, O'Grady 2010, Nouyan 2009, Groß 2006, Mathews 2017, Bezerra 2025, Liu
2024 and Bray and Groß 2023. Result: none found. The nearest works each miss one of the three conditions (learned, physical composition,
discovered tasks with limited communication): Bezerra et al. 2025 (learned, discovered, range-limited, but logical coalitions); Teamformer
2026 (learned composition, but known tasks and free logical reconfiguration); Pathak et al. 2019 and Liu et al. 2024 (learned physical
coupling, but no tasks to discover); Nouyan et al. 2009, O'Grady et al. AAMAS 2010 and Swarmanoid 2013 (physical, discovered, local
communication, but engineered). This is absence of evidence from the searches listed, not proof.

### 7.7 Works read beyond the abstract this session (19)

Nouyan et al. 2009 (Sections III-V, part of VI); O'Grady et al. 2010 (Sections 3-10); Groß et al. ICRA 2006 (all); Groß et al. T-RO 2006
(Sections IV-VII); Groß and Dorigo 2009 (Section 2); Mondada et al. ECAL 2005 (Sections 1-2 and tables); O'Grady et al. AAMAS 2010 (all);
Swarmanoid technical report (robot sections and Section V); Mathews et al. 2017 (decision passages found by keyword search); Daudelin et al.
2018 (arXiv text: introduction, results, discussion); Heverly et al. 2010 (searched for coupling and control passages); Butler and Fabricant
2009 (Sections 2-4); Pathak et al. 2019 (Sections 1-3); Bezerra et al. 2025 (arXiv v3 Sections I, III, VI); Deng et al. 2025 STAF (Sections
3-4 and Limitations); Gerkey and Matarić 2004 (Sections 5.3-5.4); Bray and Groß 2023 (control-algorithm sections); Teamformer (released code,
not the paper); Zhao et al. 2024 SnailBot (article searched for control passages). All other records rest on abstracts or metadata, as
stated in each record.

## 8 Phrases the paper must not use, and sentences it can write

### 8.1 About the robot (hardware lineage)

| Do not write | Because |
|---|---|
| "the first robots that split to search and dock to carry" or "a new concept of robots that explore alone and connect to transport" | s-bots search alone and self-assemble to pull a prey home (Nouyan et al. 2009); Swarmanoid assembles after a discovered shelf (Dorigo et al. 2013); Tri-ATHLETE halves "can act individually or physically connect together ... to transport ... cargo" (Heverly et al. 2010) |
| "the first self-assembling (or docking) robots for object transport" | Groß et al. ICRA 2006; Groß and Dorigo 2009; Ozkan-Aydin and Goldman 2021; Si et al. 2026 |
| "docking creates a capability that no single module has" presented as a contribution | "cannot be solved by a 1-module robot alone" (Groß et al. ICRA 2006, p. 2558); superlinear pulling (Mondada et al. ECAL 2005); zero utility for a group lacking a needed device (Gerkey and Matarić 2004, p. 947). State it as a property of MASCOT, with these citations |
| "the first heterogeneous modules that dock" | Swarmanoid (foot-bots and hand-bots); Singh et al. RA-L 2026 (Vine robot and rollers) |
| "docking changes sensing and communication" as a novelty | MNS (one brain unit fuses sensing over Wi-Fi inside a merged body, Mathews et al. 2017); fish swarms with "connection and intermodule communication" (Si et al. 2026); power and data through connectors (Singh et al. 2026) |
| "the robots decide on their own when to dock" as a contribution in itself | O'Grady et al. 2010; O'Grady et al. AAMAS 2010; Nouyan et al. 2009; Butler and Fabricant 2009; Daudelin et al. 2018 |
| "the first to dock and split in response to tasks discovered during the mission" | O'Grady et al. AAMAS 2010 (obstacles in unknown order); Swarmanoid 2013 (discovered shelf); Nouyan et al. 2009 (unknown prey position) |
| Calling the second system "s-bots" | It is a simulated system modelled on s-bot parameters; write "an s-bot type system" and cite Section 4 sources for every parameter |

### 8.2 About team composition (decision 3)

| Do not write | Because |
|---|---|
| "the first learned team formation (or composition) policy" or "the first decentralised learned team formation" | Teamformer (Boehme and Hollinger, ICRA 2026) |
| "the first learned split and merge" | Liu et al. TR-B 2024 (physical buses); STAF, CoRL 2025 (subteams); Pathak et al. 2019 (link and unlink) |
| "the first learned coalition formation with partial observability, dynamic tasks and limited communication" | Bezerra et al. RA-L 2025, which itself states that decentralized dynamic coalition formation under partial observability "has not been previously addressed" |
| "split-and-merge teams for exploration are new" | Butler and Fabricant 2009; Butler and Hays 2015 |
| "the first multi-agent RL for robots that physically assemble" | DMADDPG (ICRA 2024); IM-RMARL (Mechatronics 2024) |
| "learning coalition structures" as new | BRIDGE (ICLR 2026); Fenoy et al. (AI 2024) |
| "assembly decisions have never been learned or evolved" | Ampatzis et al. 2009 (evolved role allocation for assembly); Pathak et al. 2019; Yu and Kriegman 2026 (learned shedding of links) |
| "first" anything about MASCOT's composition decision without the qualifier "physical" and "while tasks must be discovered" | Each weaker version is pre-empted by one of the rows above |

### 8.3 Sentences the paper can write

Written without em dashes, colons or semicolons (project style rule). Citations in brackets.

1. "Robots that search alone and physically connect when a task exceeds one robot date back to the s-bots of the Swarm-bots project, which
   explored with chains of robots, self-assembled to a prey that one robot could not move and pulled it to a nest [Groß et al. ICRA 2006,
   Nouyan et al. TEC 2009], and to heterogeneous systems such as Swarmanoid [Dorigo et al. RAM 2013]."
2. "In these systems the decision to connect or to separate is designed by hand and is triggered by a perceived cue or by a detected
   individual failure [Nouyan et al. 2009, O'Grady et al. AuRo 2010, O'Grady et al. AAMAS 2010], and learning was named as an important
   avenue for future research in self-assembling systems [O'Grady et al. AuRo 2010]."
3. "Split and merge decisions for exploration have been studied with reactive rules under global communication and known goal locations
   [Butler and Fabricant 2009] and with behaviour-based and auction-based allocation [Butler and Hays 2015], and learned policies choose the
   composition of co-located teams whose task requirements are known and whose reconfiguration is instantaneous [Boehme and Hollinger 2026]."
4. "Learning has also reached the physical link itself, for simulated limbs that link to locomote [Pathak et al. 2019] and for modular buses
   that split and merge on a fixed route [Liu et al. 2024], and coalition formation has been learned for tasks discovered within a view range
   under range-limited communication but without physical coupling [Bezerra et al. 2025]."
5. "To our knowledge no prior work learns when physical units should dock or split while the tasks still have to be found and knowledge moves
   only by short-range radio or contact, and this is the setting MASCOT addresses."

For the second system: "We also instantiate the framework on an s-bot type system in which identical units search alone and must connect, in a
number set by the object's mass and the ground, to pull it [Groß et al. ICRA 2006, Nouyan et al. 2009]." Use Section 4 for every parameter and
say which ones are taken from s-bot experiments and which are chosen.

### 8.4 Verdict on the protected sentence

"No prior work learns exploration, allocation and physical team composition together under limited communication when the tasks still have to
be discovered." In this strand it holds as worded, provided "physical" stays in it: without "physical", Bezerra et al. 2025 (learned
coalitions with discovered tasks and range-limited communication) and Teamformer 2026 (learned composition) come close enough for a reviewer to
object. Safer form: "To our knowledge, no prior work learns where to search, which tasks to serve and when to physically dock or split, under
range-limited communication and with tasks that must first be discovered." Remaining risks: Teamformer's paper text (not read; it might report
a dynamic-target or limited-sensing experiment, still with logical teams), IM-RMARL (not read), Butler and Hays 2015 (not read), IAOM (abstract
only), CRAGE 2026 (content unknown), and non-English literature (not searched).
