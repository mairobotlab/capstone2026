# Strand 1: Multi-robot exploration and search under limited communication (decision 1, "where to look next")

Survey date 2026-11-14. Scope: decision (1) only. Allocation, team composition, works that combine decisions, and the learning-method lineage belong to the other four strands; such works get one line here (section 3.5).

How to read the records:
- Verification. VERIFIED means title, authors, venue, year and pages were copied in this session from the Crossref record of the DOI (api.crossref.org/works/DOI) or, for preprints, from the arXiv API record or the PDF title page. The source is named. UNVERIFIED names the field that could not be confirmed.
- Read. "FT" means the method and experiment sections were read in this session from the PDF text (arXiv PDF or Europe PMC full text), by locating and reading the passages on problem setting, communication model, training, execution and experiments. Short quotes in the records are copied from those PDFs. "AB" means abstract only. When the abstract came from OpenAlex (an aggregator) because the publisher page could not be opened, the record says so. "Title only" means only the bibliographic record was seen.
- Assumptions are recorded only when the source states them. Otherwise the field says "not stated" (for FT records) or "not read" (for AB records).
- Protected sentence: "no prior work learns exploration, allocation and physical team composition together under limited communication when the tasks still have to be discovered."

## 1 Summary in ten lines

1. Canonical citations, all VERIFIED: frontier exploration is Yamauchi 1997 (single robot) and Yamauchi 1998 (multi-robot, separate maps, independent decisions); gain per cost is Gonzalez-Banos & Latombe IJRR 2002; utility coordination is Burgard et al. T-RO 2005; market/auction coordination is Zlot et al. ICRA 2002; the communication-restricted taxonomy is Amigoni, Banfi & Basilico IEEE Intell. Syst. 2017.
2. The engineered limited-communication literature covers every mechanism in MASCOT's rule model: rendezvous (Roy & Dudek 2001, Meghjani & Dudek 2012, Bramblett et al. 2022), role-based relay (de Hoog et al. 2009/2010), periodic or recurrent connectivity (Hollinger & Singh 2012, Banfi et al. 2018), planned meetings (Gao et al. 2022, da Silva et al. 2024, MACE 2026, SLEI3D 2026), data mules (MOCHA 2024, DORA 2026) and belief or position sharing on contact (Bramblett & Bezzo 2023, WiSER-X 2026, Bayer & Faigl 2026).
3. Learned exploration under genuinely limited communication is small: IR2 (learns implicit rendezvous, merge on contact, 3.0 m radio on hardware), Calzolari et al. ICRA 2025 (map sharing as an action, proximity network), MADE-Net (Bernoulli dropouts within sensing range), Vashisth et al. RA-L 2026 (range-limited waypoint sharing), Zhang et al. 2024 (intermittent communication, abstract only) and the communication-learning works of Ma et al. (bandwidth, global broadcast) and Puc et al. T-RO 2026 (learned messages, abstract only).
4. Many well-cited learned works assume perfect communication or a shared map, which the full text states: MAANS, MARVEL, PCDP; CQLite assumes a connected graph throughout; CATMiP trains always-connected and only tests with dropouts; Zhu et al. 2025 feeds the role policy a map merged over all robots.
5. Execution is decentralized on each robot's own belief in IR2, Calzolari, MADE-Net, Vashisth, 4CNet and WiSER-X; CATMiP runs one policy per communication group on an elected coordinator; MAANS and Banfi et al. plan centrally.
6. Search for objects or tasks that are then acted on is learned in CATMiP (a rescuer must reach the found target), Zhu et al. 2025 (explore or cover roles over discovered targets), HMA-SAR 2024 and Vashisth et al. 2026 (target discovery), but none of them carries, orders deliveries or changes team composition.
7. The closest engineered analogues of MASCOT's explore-identify-serve loop are Bramblett & Bezzo 2023 (discovered tasks that need several robots, gossip by travelling to a teammate's believed position, makespan) and SLEI3D 2026 (explorers detect areas of interest online, inspectors serve them, intermittent and proactive meetings).
8. Heterogeneous searchers appear in Howard et al. 2006, CATMiP, SLEI3D, MOCHA and DORA; a changing number of searchers appears only as robot loss or team-size generalization (Zlot 2002, Yamauchi 1998, ACE's N1 to N2 test, Ren et al. IROS 2025, MAANS, Vashisth), never as robots that deliberately join or separate, except Perera et al. T-Mech 2026, an engineered frontier-based rendezvous followed by physical docking of reconfigurable modules.
9. Within this strand the protected sentence holds: no verified work learns where to look next together with allocation and physical composition; the risks are the word "first" for learned exploration under limited communication (IR2 has it) and for exploration-driven docking rendezvous (Perera et al. 2026 has it, engineered).
10. Earlier notes needed corrections: da Silva et al. is IROS 2024 with four authors (no Vijay Kumar), Calzolari et al. is ICRA 2025, Zhu et al. is T-ASE 2025, MAANS, MARVEL and PCDP assume perfect or global communication, IR2 now has its IEEE DOI, and the "static time rendezvous" quote belongs to Bramblett ICRA 2023, not IROS 2022 (section 4).

## 2 Table of the most important works

Abbreviations: E = engineered, L = learned, FT/AB as above, sim = simulation, hw = hardware.

| # | Work | Verification | Read | Decides | L or E | Tasks or targets | Communication | Execution | Team | Evidence | Difference from MASCOT | Threat |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | IR2, Tan et al., IROS 2024 | VERIFIED Crossref 10.1109/IROS58592.2024.10801761 | FT | next viewpoint on own graph, implicitly when to reconnect | L (SAC, curriculum) | none, 99% coverage | range-limited, merge on contact; privileged combined map only in training reward | decentralized, own belief | homogeneous, 2-6 | sim + hw (3 robots, 3.0 m radio) | coverage only, no tasks, no composition | low |
| 2 | CATMiP, Farjadnasab & Sirouspour, RAS 2025 | VERIFIED Crossref 10.1016/j.robot.2025.105131 | FT | macro-action goal per agent | L (PPO, transformer) | one target, location unknown, rescuer must reach it | training always connected with shared map; test distance-decayed links | coordinator per communication group | heterogeneous classes, up to 6 | sim (Minigrid) | fixed classes, single target, no carrying, no docking | medium |
| 3 | Calzolari et al., ICRA 2025 | VERIFIED Crossref 10.1109/ICRA55743.2025.11128566 | FT | next move and whether to share map | L (HAPPO) | none (coverage) | proximity network among agents that chose to communicate, multi-hop | decentralized | not stated (HAPPO per-agent policies) | sim + TurtleBot3 | no tasks, no composition | low |
| 4 | MADE-Net, A. H. Tan et al., RA-L 2023 | VERIFIED Crossref 10.1109/LRA.2022.3224667 | FT | one of 4 frontier macro-actions | L (CTDE, value-based) | none | within sensing range and line of sight, Bernoulli success probability | decentralized | up to 6 | sim (grid, Gazebo) | dropout not geometry, no tasks | low |
| 5 | Ma et al., DARS 2024 (pub. 2026) | VERIFIED Crossref 10.1007/978-3-032-04584-3_23 | FT | next viewpoint + learned message | L (privileged critic) | none | bandwidth-limited, broadcast to all robots each step | decentralized | 4-8, one policy | sim | no range limit, no tasks | none |
| 6 | Vashisth et al., RA-L 2026 | VERIFIED Crossref 10.1109/LRA.2026.3655204 | FT | next waypoint | L (CTDE) | stationary targets, discovered | range rho, exchange visited waypoints | decentralized | one policy, up to 64 | sim + 4 Tello drones | finds targets but never acts on them | low |
| 7 | Zhu et al., T-ASE 2025 | VERIFIED Crossref 10.1109/TASE.2025.3579736 | FT | role (explore or cover), then move | L (hierarchical MAPPO) | targets inside explored area | neighbour positions within 10 cells, role actor uses map merged over all robots | decentralized actors | shared policies | sim (grid) | logical roles only, effectively global map | low-medium |
| 8 | Puc et al., T-RO 2026 | VERIFIED Crossref 10.1109/TRO.2026.3677944 | AB (OpenAlex) | navigation + learned messages | L (actor-critic, DIABL) | objects to find | learned communication channel; range not read | decentralized | variable size, >100 | sim (Century Maze) | search only, no carrying or composition | low |
| 9 | Bramblett & Bezzo, Frontiers 2023 (+ ICRA 2023) | VERIFIED Crossref 10.3389/frobt.2023.1149439 | FT | coverage target, whom to tell, task allocation | E (epistemic planning, auction) | discovered, may need several robots | disk, 1 m on hw | decentralized | 2, 3, 5, 8 robots | sim + 2-3 ROSbots | not learned, no physical coupling | low (medium conceptually) |
| 10 | Bramblett, Peddi, Bezzo, IROS 2022 | VERIFIED Crossref 10.1109/IROS47612.2022.9981898 | AB + Frontiers description | explore, rendezvous, allocate | E | discovered tasks | limited; rendezvous at known locations | decentralized (not stated in AB) | UGVs | sim + hw | not learned; rendezvous points preset | low |
| 11 | Cao et al., Sci. Robot. 2023 (Pursuit) | VERIFIED Crossref 10.1126/scirobotics.adf0970 | AB (Crossref) | route + whether to pursue a teammate | E | none | limited, low bandwidth coarse map | decentralized (per IR2) | up to 20 in sim | sim + DARPA SubT | not learned, coverage | none |
| 12 | de Hoog, Cameron, Visser 2009/2010 | VERIFIED Crossref 10.1109/ComputationWorld.2009.14; 10.1109/SSRR.2010.5981573 | AB | explorer or relay role, rendezvous | E | none (report to command centre) | range-limited | decentralized roles in a tree | not stated | sim | base station sink, no learning | none |
| 13 | Banfi et al., AuRo 2018 | VERIFIED Crossref 10.1007/s10514-017-9652-y | FT | goal locations under recurrent connectivity | E (ILP) | none | must reach base station at each new observation | centralized at base station | 6-12 | sim + TurtleBot 2 | base station, central planning | none |
| 14 | da Silva et al., IROS 2024 | VERIFIED Crossref 10.1109/IROS58592.2024.10802343 | FT | follow a rendezvous plan (JSSP) | E | none | intermittent, meet at scheduled points | decentralized controllers | 4 robots | sim + ROS | schedule, no tasks | none |
| 15 | SLEI3D, Chen et al., T-ASE 2026 | VERIFIED Crossref 10.1109/TASE.2025.3643166 | FT | explore, detect, meet, inspect | E | areas of interest found online | range + line of sight, intermittent and proactive meetings | hierarchical (ground station + subgroups) | heterogeneous, up to 48 | sim + 7 UAV/UGV | engineered, logical subgroups | low |
| 16 | MOCHA, Cladera et al., ICRA 2024 | VERIFIED Crossref 10.1109/ICRA57147.2024.10611469 | FT | when to exchange (gossip) | E | none | opportunistic, UAV data mule | decentralized | heterogeneous UAV + 3 UGV | hw | communication layer, not a decision policy | none |
| 17 | WiSER-X, Jadhav et al., RA-L 2026 | VERIFIED Crossref 10.1109/LRA.2026.3711857 | FT | next frontier | E | none | no explicit exchange, wireless pings | decentralized | not stated | sim + hw | no map sharing at all | none |
| 18 | MACE, Rossano, Lim, How, arXiv 2026 | VERIFIED arXiv 2609.12502 (preprint) | FT | whether a scheduled meeting is worth it (orienteering) | E | none | line of sight, scheduled windows | decentralized | 3 robots | sim | coverage, engineered | none |
| 19 | ACE, Yu et al., AAMAS 2023 | VERIFIED Crossref 10.65109/MSWT8766 | FT | asynchronous macro-action goals | L (async MAPPO) | none | shared features on request, no range model | decentralized | shared policy; robots dropped mid-mission | sim + 2 robots | full communication | none |
| 20 | Perera et al., T-Mech 2026 | VERIFIED Crossref 10.1109/TMECH.2025.3605585 | AB (OpenAlex) | frontier exploration for rendezvous, then docking | E | none | not read | not read | reconfigurable modules | experiments | engineered, no tasks, no learning | low (medium for "exploration-driven docking") |
| 21 | Burgard et al., T-RO 2005 | VERIFIED Crossref 10.1109/TRO.2004.839232 | AB (OpenAlex) | target point per robot by utility minus cost | E | none | extension to limited range | coordinated assignment | not stated | sim + hw | canonical baseline | none |
| 22 | Yamauchi, Agents 1998 | VERIFIED Crossref 10.1145/280765.280773 | AB (OpenAlex) | nearest frontier per robot | E | none | robots share perception, keep separate maps | decentralized | not stated | hw | canonical baseline | none |

## 3 Full records

### 3.1 Canonical exploration methods and surveys

#### R1. Yamauchi 1997, frontier-based exploration
- Citation: B. Yamauchi, "A frontier-based approach for autonomous exploration," Proc. IEEE Int. Symp. Computational Intelligence in Robotics and Automation (CIRA'97), pp. 146-151, 1997.
- Verification: Crossref record of doi:10.1109/CIRA.1997.613851. VERIFIED.
- Read: AB (OpenAlex).
- Decides: which frontier (boundary of open and unexplored space) to move to next.
- Learned or engineered: engineered.
- Tasks or targets: none; map the whole environment.
- Communication: not applicable (single robot).
- Execution: single robot.
- Team: one robot.
- Evidence: real mobile robot in office environments (abstract).
- Difference from MASCOT: single robot, coverage only; it is the root of MASCOT's frontier rule.
- Threat to the protected sentence: none (single robot, engineered).

#### R2. Yamauchi 1998, multi-robot frontier exploration
- Citation: B. Yamauchi, "Frontier-based exploration using multiple robots," Proc. 2nd Int. Conf. Autonomous Agents (Agents '98), ACM, pp. 47-53, 1998.
- Verification: Crossref record of doi:10.1145/280765.280773. VERIFIED.
- Read: AB (OpenAlex).
- Decides: where each robot explores next (frontier), independently.
- Learned or engineered: engineered.
- Tasks or targets: none (mapping).
- Communication: "robots share perceptual information, but maintain separate global maps, and make independent decisions" (abstract). Range limits not stated in the abstract.
- Execution: decentralized.
- Team: not stated in the abstract; the team is "robust to the loss of individual robots".
- Evidence: real robots in office environments.
- Difference from MASCOT: no coordination beyond sharing, no tasks, no composition.
- Threat: none.

#### R3. Burgard et al. 2005, coordinated multi-robot exploration (utility minus cost)
- Citation: W. Burgard, M. Moors, C. Stachniss, F. E. Schneider, "Coordinated multi-robot exploration," IEEE Trans. Robotics 21(3):376-386, 2005. Precursor: W. Burgard, M. Moors, D. Fox, R. Simmons, S. Thrun, "Collaborative multi-robot exploration," ICRA 2000, vol. 1, pp. 476-481, doi:10.1109/ROBOT.2000.844100.
- Verification: Crossref records of doi:10.1109/TRO.2004.839232 and doi:10.1109/ROBOT.2000.844100. VERIFIED.
- Read: AB (OpenAlex).
- Decides: target point per robot, trading the cost of reaching it against its utility; utility of the area visible from an assigned target is reduced for the others.
- Learned or engineered: engineered.
- Tasks or targets: none (minimize exploration time).
- Communication: the abstract states an extension "to situations in which the communication range of the robots is limited".
- Execution: coordinated target assignment; where it is computed is not stated in the abstract.
- Team: not stated in the abstract.
- Evidence: real-world experiments and simulation.
- Difference from MASCOT: coverage objective, no discovered tasks, no composition.
- Threat: none.

#### R4. Zlot et al. 2002, market-based exploration
- Citation: R. Zlot, A. Stentz, M. B. Dias, S. Thayer, "Multi-robot exploration controlled by a market economy," ICRA 2002, vol. 3, pp. 3016-3023.
- Verification: Crossref record of doi:10.1109/ROBOT.2002.1013690. VERIFIED.
- Read: AB (OpenAlex).
- Decides: which exploration goals each robot buys or sells (information gain minus cost).
- Learned or engineered: engineered (auctions).
- Tasks or targets: none (mapping).
- Communication: the abstract says the system can "withstand communication interruptions and failures".
- Execution: distributed market.
- Team: not stated in the abstract; "dynamic introduction and loss of team members" is accommodated.
- Evidence: a team of real exploring robots.
- Difference from MASCOT: auction over exploration goals, no tasks or composition.
- Threat: none.

#### R5. Gonzalez-Banos & Latombe 2002, next-best-view with gain and cost
- Citation: H. H. Gonzalez-Banos, J.-C. Latombe, "Navigation Strategies for Exploring Indoor Environments," Int. J. Robotics Research 21(10-11):829-848, 2002.
- Verification: Crossref record of doi:10.1177/0278364902021010834. VERIFIED.
- Read: AB (Crossref).
- Decides: the next sensing position, chosen by the expected amount and quality of information revealed there (the abstract poses "where should the robot go next?").
- Learned or engineered: engineered.
- Tasks or targets: none (map building).
- Communication: not applicable.
- Execution: single robot.
- Team: one robot.
- Evidence: implementation on a robot with a range sensor (abstract).
- Difference from MASCOT: single robot; it is the standard citation for scoring candidate views by information gain against travel cost, i.e. MASCOT's "gain per cost".
- Threat: none.

#### R6. Amigoni, Banfi, Basilico 2017, survey of communication-restricted exploration
- Citation: F. Amigoni, J. Banfi, N. Basilico, "Multirobot Exploration of Communication-Restricted Environments: A Survey," IEEE Intelligent Systems 32(6):48-57, 2017.
- Verification: Crossref record of doi:10.1109/MIS.2017.4531226. VERIFIED.
- Read: AB (OpenAlex).
- Decides: survey; provides a taxonomy of communication-restricted multirobot exploration.
- Learned or engineered: survey.
- Tasks or targets: not applicable.
- Communication: the subject of the survey.
- Execution: not applicable.
- Team: not applicable.
- Evidence: not applicable.
- Difference from MASCOT: predates learned methods; citation for the field's framing.
- Threat: none.

#### R7. Gielis, Shankar, Prorok 2022, review of communication in multi-robot systems
- Citation: J. Gielis, A. Shankar, A. Prorok, "A Critical Review of Communications in Multi-robot Systems," Current Robotics Reports 3(4):213-225, 2022.
- Verification: Crossref record of doi:10.1007/s43154-022-00090-9. VERIFIED.
- Read: AB (Crossref).
- Decides: review; it notes the role of data-driven and learned communication and the sim-to-real gap.
- Learned or engineered: review.
- Tasks or targets, Communication, Execution, Team, Evidence: not applicable.
- Difference from MASCOT: general review, cited for the claim that communication models in robotics are often idealized.
- Threat: none.

### 3.2 Engineered exploration under limited or intermittent communication

#### R8. Meghjani & Dudek 2012, exploration and rendezvous on graphs (root: Roy & Dudek 2001)
- Citation: M. Meghjani, G. Dudek, "Multi-robot exploration and rendezvous on graphs," IROS 2012, pp. 5270-5276. Root work: N. Roy, G. Dudek, "Collaborative Robot Exploration and Rendezvous: Algorithms, Performance Bounds and Observations," Autonomous Robots 11(2):117-136, 2001, doi:10.1023/A:1011219024159 (bibliographic record only). Also Meghjani & Dudek, "Combining Multi-robot Exploration and Rendezvous," CRV 2011, pp. 80-85, doi:10.1109/CRV.2011.18.
- Verification: Crossref records of doi:10.1109/IROS.2012.6386049, 10.1023/A:1011219024159, 10.1109/CRV.2011.18. VERIFIED.
- Read: AB (OpenAlex) for IROS 2012; Roy & Dudek title only.
- Decides: explore for a set time, then choose and order candidate rendezvous locations by cost and expected reward of finding others.
- Learned or engineered: engineered.
- Tasks or targets: a global exploration task.
- Communication: none until robots meet ("without any communication").
- Execution: each robot acts on its own until a meeting.
- Team: two or more robots starting at unknown locations.
- Evidence: simulation.
- Difference from MASCOT: rendezvous is the goal, not a means to carry; no tasks or composition.
- Threat: none.

#### R9. de Hoog, Cameron, Visser 2009 and 2010, role-based exploration with relays
- Citation: J. de Hoog, S. Cameron, A. Visser, "Role-Based Autonomous Multi-robot Exploration," 2009 Computation World (COGNITIVE 2009), pp. 482-487; and "Dynamic team hierarchies in communication-limited multi-robot exploration," IEEE SSRR 2010, pp. 1-7.
- Verification: Crossref records of doi:10.1109/ComputationWorld.2009.14 and doi:10.1109/SSRR.2010.5981573. VERIFIED.
- Read: AB (OpenAlex) for both.
- Decides: whether a robot acts as explorer or relay, and where to meet; in 2010 roles are swapped inside a tree hierarchy.
- Learned or engineered: engineered.
- Tasks or targets: none; information must reach "a central command centre".
- Communication: range-limited, "navigation and exploration beyond range limits is explicitly planned for" (2010 abstract).
- Execution: decentralized roles in a tree hierarchy.
- Team: not stated in the abstracts; robots swap roles.
- Evidence: simulation (the abstracts do not mention hardware).
- Difference from MASCOT: knowledge is ferried to a fixed sink; MASCOT has no base station and ferries knowledge between peers and by docking.
- Threat: none; it is the standard citation for MASCOT's role-based relay.

#### R10. Hollinger & Singh 2012, periodic connectivity
- Citation: G. A. Hollinger, S. Singh, "Multirobot Coordination With Periodic Connectivity: Theory and Experiments," IEEE Trans. Robotics 28(4):967-973, 2012.
- Verification: Crossref record of doi:10.1109/TRO.2012.2190178. VERIFIED.
- Read: AB (OpenAlex).
- Decides: paths for search, survey or coverage so that the network regains connectivity at a fixed interval.
- Learned or engineered: engineered (online algorithm linear in the number of robots, with inapproximability results).
- Tasks or targets: coordinated search domain.
- Communication: restricted by relative location, periodic connectivity constraint.
- Execution: online algorithm; centralization not stated in the abstract.
- Team: not stated in the abstract.
- Evidence: simulation and real-world experiments.
- Difference from MASCOT: connectivity is a hard constraint, not a learned trade-off.
- Threat: none.

#### R11. Banfi et al. 2018, recurrent connectivity to a base station
- Citation: J. Banfi, A. Quattrini Li, I. Rekleitis, F. Amigoni, N. Basilico, "Strategies for coordinated multirobot exploration with recurrent connectivity constraints," Autonomous Robots 42(4):875-894, 2018.
- Verification: Crossref record of doi:10.1007/s10514-017-9652-y. VERIFIED.
- Read: FT (author PDF, cs.dartmouth.edu).
- Decides: which robots go to which frontier locations so that data reach the base station whenever new observations are made.
- Learned or engineered: engineered (ILP single-stage and two-stage strategies).
- Tasks or targets: none (exploration with situation awareness at the base station).
- Communication: recurrent connectivity with the base station; disk and line-of-sight models in simulation.
- Execution: centralized, "new plans are computed at the BS"; asynchronous re-planning for subgroups.
- Team: 6 and 12 TurtleBot-like robots in simulation.
- Evidence: MRESim simulation and a real TurtleBot 2 team.
- Difference from MASCOT: central planning at a base station.
- Threat: none.

#### R12. Best et al. 2019, Dec-MCTS
- Citation: G. Best, O. M. Cliff, T. Patten, R. R. Mettu, R. Fitch, "Dec-MCTS: Decentralized planning for multi-robot active perception," Int. J. Robotics Research 38(2-3):316-337, 2019.
- Verification: Crossref record of doi:10.1177/0278364918755924. VERIFIED.
- Read: AB (Crossref).
- Decides: each robot's action sequence, by MCTS over a distribution of joint plans.
- Learned or engineered: engineered online planning.
- Tasks or targets: generalized team orienteering and online active object recognition.
- Communication: "assumes intermittent communication"; robots periodically send compressed search trees; favourable "even with severely degraded" communication.
- Execution: decentralized.
- Team: not stated in the abstract.
- Evidence: real data for object recognition (abstract).
- Difference from MASCOT: online planning, no learned policy, no composition. A frontier-guided Dec-MCTS with limited range exists (Jeannin et al. MRS 2025, section 3.5).
- Threat: none.

#### R13. Gao et al. 2022, Meeting-Merging-Mission
- Citation: Y. Gao, Y. Wang, X. Zhong, T. Yang, M. Wang, Z. Xu, Y. Wang, Y. Lin, C. Xu, F. Gao, "Meeting-Merging-Mission: A Multi-robot Coordinate Framework for Large-Scale Communication-Limited Exploration," IROS 2022, pp. 13700-13707.
- Verification: Crossref record of doi:10.1109/IROS47612.2022.9981544. VERIFIED.
- Read: AB (OpenAlex).
- Decides: exploration targets from compact "Super Frontier Information", and a mission-based protocol that drives robots to share at stable rendezvous.
- Learned or engineered: engineered.
- Tasks or targets: none.
- Communication: limited "in both bandwidth and range".
- Execution: both centralized and decentralized planning cases.
- Team: multi-UGV and multi-UAV platforms.
- Evidence: benchmark and hardware deployment.
- Difference from MASCOT: robots merge maps when they meet; MASCOT robots can also merge bodies.
- Threat: none.

#### R14. Bramblett, Peddi, Bezzo 2022, exploration, rendezvous and task allocation ("Preplanned")
- Citation: L. Bramblett, R. Peddi, N. Bezzo, "Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in Unknown Environments with Limited Connectivity," IROS 2022, pp. 12706-12712.
- Verification: Crossref record of doi:10.1109/IROS47612.2022.9981898. VERIFIED.
- Read: AB (OpenAlex) plus the description in Bramblett & Bezzo 2023 (Europe PMC full text). Primary text not openly available.
- Decides: three behaviours, exploration that promotes separation, rendezvous to reconnect, and task allocation by multi-objective weighted sum.
- Learned or engineered: engineered (Sobel edge frontier detection, weighted-sum allocation).
- Tasks or targets: tasks discovered during exploration ("Once a task is discovered").
- Communication: limited; the 2023 paper says "we defined rendezvous points at known locations to coordinate roles".
- Execution: not stated in the abstract.
- Team: unmanned ground vehicles.
- Evidence: simulations and UGV experiments.
- Difference from MASCOT: preset rendezvous points, engineered allocation, no composition. IR2 used it without its task states as the "Preplanned" baseline.
- Threat: low.

#### R15. Bramblett, Gao, Bezzo 2023, epistemic prediction and planning
- Citation: L. Bramblett, S. Gao, N. Bezzo, "Epistemic Prediction and Planning with Implicit Coordination for Multi-Robot Teams in Communication Restricted Environments," ICRA 2023, pp. 5744-5750.
- Verification: Crossref record of doi:10.1109/ICRA48891.2023.10161553; arXiv 2302.10393. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: frontier assignment and control using belief particles of where disconnected teammates are and empathy particles of what they believe.
- Learned or engineered: engineered.
- Tasks or targets: "Nt tasks ... the number of tasks Nt is initially unknown", stationary, found during search.
- Communication: connectivity graph, robots within communication range; disconnection expected.
- Execution: decentralized.
- Team: two-robot team in MATLAB simulation (15 random maps); UGV experiments (ROSbot).
- Evidence: simulation and hardware.
- Difference from MASCOT: engineered, single-robot tasks (per the 2023 Frontiers paper), no composition.
- Threat: low.

#### R16. Bramblett & Bezzo 2023, epistemic planning with gossip
- Citation: L. Bramblett, N. Bezzo, "Epistemic planning for multi-robot systems in communication-restricted environments," Frontiers in Robotics and AI 10:1149439, 2023.
- Verification: Crossref record of doi:10.3389/frobt.2023.1149439. VERIFIED.
- Read: FT (Europe PMC full-text XML of PMC10243298).
- Decides: coverage partition from common beliefs, which discovered task each robot does, and whom to tell by "traveling to the believed location of another agent".
- Learned or engineered: engineered (dynamic epistemic logic, particle beliefs, task bundling, makespan minimization, gossip protocol).
- Tasks or targets: "N_t tasks ... located in unknown positions"; "N_t may be known or unknown"; a task can require several robots.
- Communication: "we abstract communication range as a disk"; hardware uses "a sensing and communication range for each robot of 1 m".
- Execution: decentralized.
- Team: "two, three, five, and eight robot teams in 15 varying environments" (50 m x 50 m) in simulation; two to three ROSbot 2.0 with Vicon in hardware; homogeneity not stated.
- Evidence: simulation and laboratory hardware.
- Difference from MASCOT: hand-designed beliefs and allocation, no learning, no docking.
- Threat: low for a learned claim, medium conceptually; it is the closest engineered precedent for knowledge carried by travel and multi-robot tasks found while exploring.

#### R17. Cao et al. 2023, dual-resolution exploration with "pursuit"
- Citation: C. Cao, H. Zhu, Z. Ren, H. Choset, J. Zhang, "Representation granularity enables time-efficient autonomous exploration in large, complex worlds," Science Robotics 8(80):eadf0970, 2023.
- Verification: Crossref record of doi:10.1126/scirobotics.adf0970. VERIFIED.
- Read: AB (Crossref) plus IR2's description; primary text not openly available.
- Decides: exploration route on a dual-resolution map; for teams, a "pursuit" strategy that "directs the robots to opportunistically approach each other".
- Learned or engineered: engineered.
- Tasks or targets: none (exploration).
- Communication: limited; the low-resolution global map "only requires lightweight computation and low bandwidth to communicate".
- Execution: decentralized per IR2's description (not stated in the abstract).
- Team: up to 20 robots in more than 3400 simulation runs.
- Evidence: simulation, real-world experiments, DARPA Subterranean Challenge deployment.
- Difference from MASCOT: engineered pursuit, coverage objective.
- Threat: none.

#### R18. da Silva et al. 2024, intermittent rendezvous via job-shop scheduling
- Citation: A. R. da Silva, L. Chaimowicz, T. C. Silva, M. A. Hsieh, "Communication-Constrained Multi-Robot Exploration with Intermittent Rendezvous," IROS 2024, pp. 3490-3497. Follow-up: A. R. da Silva, L. Chaimowicz, "Intermittent Rendezvous Plans with Mixed Integer Linear Program for Large-Scale Multi-Robot Exploration," ICAR 2025, pp. 147-154, doi:10.1109/ICAR65334.2025.11338679.
- Verification: Crossref records of doi:10.1109/IROS58592.2024.10802343 and the ICAR DOI; arXiv 2309.13494 and 2511.12237. VERIFIED.
- Read: FT (arXiv PDF of 2309.13494).
- Decides: each robot's finite-state controller explores and keeps scheduled rendezvous; the rendezvous plan is built as a Job Shop Scheduling instance.
- Learned or engineered: engineered (problem posed as a DEC-POMDP, solved with a scheduled plan).
- Tasks or targets: none (exploration).
- Communication: maps shared opportunistically or at rendezvous locations; in the grid simulator robots have "5 cells as visibility range and 4 cells of communication diameter"; baselines use a static base station or relays with 12-cell range.
- Execution: decentralized.
- Team: 4 robots in the authors' grid simulator.
- Evidence: own simulator on urban maps, Gazebo/ROS proof of concept.
- Difference from MASCOT: schedules meetings for maps only.
- Threat: none.

#### R19. Song, Chen, Liu, Xiong 2024, rendezvous in unknown environments
- Citation: K. Song, G. Chen, W. Liu, Z. Xiong, "Multi-Robot Rendezvous in Unknown Environment With Limited Communication," IEEE RA-L 9(11):9478-9485, 2024.
- Verification: Crossref record of doi:10.1109/LRA.2024.3460420; arXiv 2405.08345. VERIFIED.
- Read: FT (arXiv PDF, problem and method passages).
- Decides: partitioned, incomplete exploration for rendezvous (PIER), relative-pose estimation from shared topological maps, and rendezvous point selection.
- Learned or engineered: engineered.
- Tasks or targets: none; gathering all robots is the goal.
- Communication: limited; maps exchanged with "very few communications".
- Execution: distributed.
- Team: not stated in the passages read.
- Evidence: simulation and real-world experiments.
- Difference from MASCOT: rendezvous is the end goal; MASCOT rendezvous serves docking and delivery. Related: Tellaroli et al. IROS 2024 and Luperto et al. RAS 2025 (section 3.5).
- Threat: none.

#### R20. Cladera et al. 2024, MOCHA (opportunistic communication, data mule)
- Citation: F. Cladera, Z. Ravichandran, I. D. Miller, M. A. Hsieh, C. J. Taylor, V. Kumar, "Enabling Large-scale Heterogeneous Collaboration with Opportunistic Communications," ICRA 2024, pp. 2610-2616.
- Verification: Crossref record of doi:10.1109/ICRA57147.2024.10611469; arXiv 2309.15975. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: a gossip protocol for when and what to exchange whenever links exist; the exploration planner itself is separate.
- Learned or engineered: engineered.
- Tasks or targets: none specific (large-scale exploration).
- Communication: opportunistic; the UAV "acts as a data mule" carrying one robot's information to another.
- Execution: decentralized.
- Team: heterogeneous, a UAV and three Clearpath Jackal UGVs.
- Evidence: real-world experiments.
- Difference from MASCOT: a communication layer, not an exploration policy; the data mule is a fixed UAV role.
- Threat: none.

#### R21. Chen et al. 2026, SLEI3D (simultaneous exploration and inspection)
- Citation: J. Chen, Y. Zhu, X. Zhang, B. Luo, M. Guo, "SLEI3D: Simultaneous Exploration and Inspection via Heterogeneous Fleets Under Limited Communication," IEEE T-ASE 23:2339-2360, 2026. The paper and arXiv list "Bing Luo"; the Crossref record lists "Bin Luo".
- Verification: Crossref record of doi:10.1109/TASE.2025.3643166; arXiv 2601.00163. VERIFIED (author spelling discrepancy noted).
- Read: FT (arXiv PDF).
- Decides: explorers explore and detect areas of interest online; inspectors are allocated to them; the explorer "dynamically determines the time and location to communicate with the inspectors"; a mobile ground station meets subgroups intermittently.
- Learned or engineered: engineered.
- Tasks or targets: areas of interest "unknown and should be identified online during exploration".
- Communication: ad hoc links limited in range and line of sight; intermittent and proactive protocols.
- Execution: hierarchical, a ground station forms and reassigns subgroups, coordination inside subgroups.
- Team: heterogeneous (long-range lidar explorers, close-range camera inspectors), up to 48 robots in simulation.
- Evidence: large-scale simulation and hardware with 7 UAVs and UGVs.
- Difference from MASCOT: engineered and logical subgroups; MASCOT learns and docks physically.
- Threat: low; it is the closest engineered explore-identify-serve analogue.

#### R22. Jadhav, Behari, Wood, Gil 2026, WiSER-X
- Citation: N. Jadhav, M. Behari, R. J. Wood, S. Gil, "WiSER-X: Wireless Signal-Based Decentralized Multi-Robot Exploration Without Explicit Information Exchange," IEEE RA-L 11(9):10983-10990, 2026.
- Verification: Crossref record of doi:10.1109/LRA.2026.3711857; arXiv 2412.19876. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next frontier, biased by teammates' relative positions estimated from wireless signal pings.
- Learned or engineered: engineered.
- Tasks or targets: none.
- Communication: no explicit information exchange, only ping packets; asynchronous termination without a shared map.
- Execution: fully decentralized.
- Team: not stated in the passages read.
- Evidence: simulation (58% less overlap than zero sharing, 23% more than full sharing) and hardware.
- Difference from MASCOT: no map sharing at all.
- Threat: none.

#### R23. Bayer & Faigl 2026, low-bandwidth decentralized exploration
- Citation: J. Bayer, J. Faigl, "Decentralized multi-robot exploration under low-bandwidth communications," Autonomous Robots 50(1): article 7, 2026 (online 2025).
- Verification: Crossref record of doi:10.1007/s10514-025-10234-3. VERIFIED.
- Read: AB (Crossref; Springer page not reachable).
- Decides: how robots distribute at intersections (Cross-rank) and the order of exploration waypoints (TSP).
- Learned or engineered: engineered.
- Tasks or targets: none (underground exploration).
- Communication: low bandwidth, robots share only positions.
- Execution: fully decentralized.
- Team: three quadruped robots in the real deployment.
- Evidence: five large simulated subterranean environments and a real-world deployment.
- Difference from MASCOT: no map exchange, no tasks.
- Threat: none.

#### R24. Bi et al. 2026, URGE
- Citation: Q. Bi, X. Zhang, S. Zhang, Q. Dong, J. Yuan, "URGE: Efficient Decentralized Multirobot Exploration Guided by Unknown Regions Under Limited Communication," IEEE T-RO 42:3028-3047, 2026.
- Verification: Crossref record of doi:10.1109/TRO.2026.3714659. VERIFIED.
- Read: AB (OpenAlex; IEEE page not renderable). No arXiv version found.
- Decides: allocation of subregions to robots by joint cost and load optimization on a regionalized exploration information map.
- Learned or engineered: engineered.
- Tasks or targets: none (exploration).
- Communication: limited, lightweight subregion sharing.
- Execution: decentralized (title).
- Team: not read.
- Evidence: comparisons, ablations and real-world experiments.
- Difference from MASCOT: engineered region allocation, coverage objective.
- Threat: none.

#### R25. Rossano, Lim, How 2026, MACE (preprint)
- Citation: B. Rossano, J. Lim, J. P. How, "Communication-Constrained Multi-Robot Exploration With Adaptive Communication Windows," arXiv 2609.12502, Sept. 2026. Preprint.
- Verification: arXiv API record and PDF. VERIFIED as preprint; no venue.
- Read: FT (arXiv PDF).
- Decides: at scheduled communication windows, whether a meeting is worth its detour, by a budgeted Vehicle Orienteering Problem; frontier utility otherwise.
- Learned or engineered: engineered.
- Tasks or targets: none; trials end at 99% shared coverage.
- Communication: line-of-sight constrained, scheduled windows.
- Execution: decentralized.
- Team: three robots with 200 m lidar.
- Evidence: simulation on four maps from 250 m x 250 m to 600 m x 500 m; up to 23% faster than opportunistic and fixed-rendezvous strategies.
- Difference from MASCOT: engineered meeting value, coverage objective.
- Threat: none.

#### R26. Diller, Cladera, Taylor, Kumar 2026, DORA (preprint)
- Citation: J. Diller, F. Cladera, C. J. Taylor, V. Kumar, "DORA: Divergence-Oriented Data-Relay Algorithm for Partially Connected Robot Teams," arXiv 2609.36395, Sept. 2026, "Under review". Preprint.
- Verification: PDF title page and arXiv identifier. VERIFIED as preprint.
- Read: FT (arXiv PDF).
- Decides: when a UAV interrupts exploration to relay, based on the mission-relevant information divergence between teammates.
- Learned or engineered: engineered.
- Tasks or targets: mission-relevant targets discovered during search; robots differ in which targets they can evaluate.
- Communication: partially connected network.
- Execution: decentralized online planner.
- Team: heterogeneous detection capabilities, up to 5 UAVs.
- Evidence: simulation in four environments and field experiments.
- Difference from MASCOT: relays information, not bodies; engineered.
- Threat: low.

### 3.3 Learned exploration and search

#### R27. Tan et al. 2024, IR2 (implicit rendezvous)
- Citation: D. M. S. Tan, Y. Ma, J. Liang, Y. C. Chng, Y. Cao, G. Sartoretti, "IR2: Implicit Rendezvous for Robotic Exploration Teams under Sparse Intermittent Connectivity," IROS 2024, pp. 13245-13252.
- Verification: Crossref record of doi:10.1109/IROS58592.2024.10801761; arXiv 2409.04730 (v3, Oct. 2025). VERIFIED.
- Read: FT (arXiv v3 PDF).
- Decides: next viewpoint on a hierarchical sparse-dense graph (attention encoder, pointer decoder); the "map-surplus utility" lets a robot weigh pursuing teammates.
- Learned or engineered: learned (SAC, two-stage curriculum, 32 parallel simulations with 3-5 and 4-6 robots, about 18 h per run on the first set).
- Tasks or targets: none; success when every robot's belief reaches 99% of ground-truth free space.
- Communication: range-limited (30 m disk or log-distance signal model); beliefs merged "whenever they are within communication range"; the reward term on the combined map is "only used as privileged information during training".
- Execution: decentralized; "each robot maintains its own belief"; relative positions known "at the beginning of each exploration mission".
- Team: identical robots ("Each robot is equipped with a 360° lidar"); tests with 2-4 (Indoor) and 2-6 (Forest) robots.
- Evidence: Gazebo; hardware with three differential-drive robots, 25 m x 10 m, lidar up to 3.5 m, mesh radio "(up to 3.0m)", "robots executes their own decentralized policy".
- Difference from MASCOT: coverage only, homogeneous, no discovered objects, no carrying or composition.
- Threat: low. It owns "first learned rendezvous under intermittent connectivity".

#### R28. Farjadnasab & Sirouspour 2025, CATMiP
- Citation: M. Farjadnasab, S. Sirouspour, "Cooperative and Asynchronous Transformer-Based Mission Planning for heterogeneous teams of mobile robots," Robotics and Autonomous Systems 194:105131, 2025.
- Verification: Crossref record of doi:10.1016/j.robot.2025.105131; arXiv 2410.06372. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: per-agent macro-action (goal cell in a local window), chosen autoregressively by an asynchronous multi-agent transformer.
- Learned or engineered: learned (class-based MacDec-POMDP, PPO).
- Tasks or targets: one target "with an initially unknown location"; success when a rescuer reaches it.
- Communication: "During our centralized training process, all robots are assumed to be always connected and having access to the same shared map"; execution uses an ad hoc mesh with link probability decaying with distance, multi-hop relay and C-SLAM with eventual consistency.
- Execution: distributed, the coordinator of each communication neighbourhood runs the policy for its group.
- Team: heterogeneous classes (fast explorers, slow rescuers); Task 1 one of each in 15x15, Task 3 two rescuers and four explorers in 32x32.
- Evidence: Minigrid simulation only.
- Difference from MASCOT: fixed classes, one target, no carrying, no allocation over several objects, no composition change, trained always connected.
- Threat: medium. It is the closest learned work: learned exploration for a discovered target with heterogeneous roles and dropouts at execution. It lacks allocation over several objects and any physical composition.

#### R29. A. H. Tan et al. 2023, MADE-Net
- Citation: A. H. Tan, F. Pizarro Bejarano, Y. Zhu, R. Ren, G. Nejat, "Deep Reinforcement Learning for Decentralized Multi-Robot Exploration With Macro Actions," IEEE RA-L 8(1):272-279, 2023.
- Verification: Crossref record of doi:10.1109/LRA.2022.3224667; arXiv 2110.02181. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: one of four clustered-frontier macro-actions.
- Learned or engineered: learned (CTDE, more than 350 h of training).
- Tasks or targets: none.
- Communication: robots exchange map, position and goal "if within: 1) communication range (defined by the sensing range ...), and 2) line of sight"; dropouts by a communication success probability sampled in training, tested at 0/50/80/100%.
- Execution: decentralized.
- Team: identical robots, up to 6 (4-6 in the Gazebo scalability study).
- Evidence: grid simulation and Gazebo/ROS 3D environments up to 60 m x 60 m; no hardware reported.
- Difference from MASCOT: dropout is random, so robots never decide to travel in order to meet.
- Threat: low.

#### R30. Yu et al. 2023, ACE (asynchronous MARL exploration)
- Citation: C. Yu, X. Yang, J. Gao, J. Chen, Y. Li, J. Liu, Y. Xiang, R. Huang, H. Yang, Y. Wu, Y. Wang, "Asynchronous Multi-Agent Reinforcement Learning for Efficient Real-Time Multi-Robot Cooperative Exploration," AAMAS 2023, pp. 1107-1115.
- Verification: Crossref record of doi:10.65109/MSWT8766 (the Crossref container title is garbled, the DOI prefix is IFAAMAS); arXiv 2301.03398. VERIFIED with that caveat.
- Read: FT (arXiv PDF).
- Decides: asynchronous macro-action goals, with action-delay randomization.
- Learned or engineered: learned (asynchronous MAPPO).
- Tasks or targets: none.
- Communication: each agent "can request data from other agents"; ablation over feature size (No Comm., 0.25x, 0.5x, Perf. Comm.); no range model.
- Execution: decentralized, asynchronous.
- Team: agents share one policy; tested with robots going offline ("N1 agents at the beginning and only N2 agents alive after 50% coverage").
- Evidence: grid simulation, Habitat, two real Mecanum robots tracked by OptiTrack.
- Difference from MASCOT: no range limit, coverage only.
- Threat: none.

#### R31. Yu et al. 2022, MAANS
- Citation: C. Yu, X. Yang, J. Gao, H. Yang, Y. Wang, Y. Wu, "Learning Efficient Multi-agent Cooperative Visual Exploration," ECCV 2022, LNCS, pp. 497-515.
- Verification: Crossref record of doi:10.1007/978-3-031-19842-7_29; arXiv 2110.05734. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: long-term goal per agent from a Spatial-TeamFormer planner.
- Learned or engineered: learned.
- Tasks or targets: none (explored area).
- Communication: "We consider a decision-making setting by assuming perfect communication between agents"; "MAANS utilizes a centralized global planner MSP, which assumes perfect communication".
- Execution: centralized global planner.
- Team: varying team sizes, with zero-shot transfer to new sizes.
- Evidence: Habitat simulation.
- Difference from MASCOT: perfect communication, central planner.
- Threat: none.

#### R32. Chiun et al. 2025, MARVEL
- Citation: J. Chiun, S. Zhang, Y. Wang, Y. Cao, G. Sartoretti, "MARVEL: Multi-Agent Reinforcement Learning for Constrained Field-of-View Multi-Robot Exploration in Large-Scale Environments," ICRA 2025, pp. 11392-11398.
- Verification: Crossref record of doi:10.1109/ICRA55743.2025.11127700; arXiv 2502.20217. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next viewpoint and heading under a constrained field of view, with information-driven action pruning.
- Learned or engineered: learned (CTDE, attentive critic).
- Tasks or targets: none.
- Communication: "We also assume perfect communication ... maintain a shared map throughout the task".
- Execution: decentralized policy on a shared map.
- Team: 4 agents in simulation.
- Evidence: simulation; Crazyflie 2.1 nano drones with virtual mapping.
- Difference from MASCOT: perfect communication.
- Threat: none.

#### R33. Ma et al. 2024, privileged RL and communication learning for bandwidth-limited exploration
- Citation: Y. Ma, J. Liang, Y. Cao, D. M. S. Tan, G. Sartoretti, "Privileged Reinforcement and Communication Learning for Distributed, Bandwidth-Limited Multi-Robot Exploration," Distributed Autonomous Robotic Systems (DARS 2024), Springer Proceedings in Advanced Robotics, pp. 337-350, published 2026.
- Verification: Crossref record of doi:10.1007/978-3-032-04584-3_23; arXiv 2407.20203 ("Accepted by DARS2024"). VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next viewpoint and a learned fixed-size message.
- Learned or engineered: learned (critic with ground-truth map during training).
- Tasks or targets: none.
- Communication: bandwidth-limited; the message "is broadcast to all other robots ... for this decision step", so no range limit.
- Execution: decentralized.
- Team: 4 and 8 robots sharing one policy.
- Evidence: simulation (100 m x 100 m maps).
- Difference from MASCOT: global broadcast every step.
- Threat: none.

#### R34. Calzolari et al. 2025, RL exploration with explicit communication
- Citation: G. Calzolari, V. Sumathy, C. Kanellakis, G. Nikolakopoulos, "Reinforcement Learning Driven Multi-Robot Exploration via Explicit Communication and Density-Based Frontier Search," ICRA 2025, pp. 11406-11412.
- Verification: Crossref record of doi:10.1109/ICRA55743.2025.11128566; arXiv 2412.20049. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next action in a field-of-view grid, including whether to share the reconstructed map.
- Learned or engineered: learned (HAPPO with shared critic, CTDE).
- Tasks or targets: none (search and rescue motivation, coverage objective).
- Communication: a pair exchanges only if both chose to communicate and are in proximity, including through a chain of agents.
- Execution: decentralized.
- Team: four robots in the illustrated scenario; HAPPO trains per-agent policies; robot types are not stated to differ.
- Evidence: Gymnasium grid simulation and TurtleBot3 experiments.
- Difference from MASCOT: communication decided, but no rendezvous travel, no tasks.
- Threat: low.

#### R35. Latif & Parasuraman 2024, CQLite
- Citation: E. Latif, R. Parasuraman, "Communication-Efficient Multi-Robot Exploration Using Coverage-Biased Distributed Q-Learning," IEEE RA-L 9(3):2622-2629, 2024.
- Verification: Crossref record of doi:10.1109/LRA.2024.3358095; arXiv 2307.00500. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next frontier via online distributed Q-learning with a coverage-biased reward.
- Learned or engineered: learned online (Q-values), not a pretrained policy.
- Tasks or targets: none.
- Communication: shares map and updated Q-values only with neighbours, but assumes "The connectivity graph G is connected throughout exploration" and communication range much larger than sensing range.
- Execution: distributed.
- Team: 3 and 6 robots in Gazebo.
- Evidence: Gazebo and two TurtleBot3 robots.
- Difference from MASCOT: always connected.
- Threat: none.

#### R36. A. H. Tan, Narasimhan, Nejat 2026, 4CNet
- Citation: A. H. Tan, S. Narasimhan, G. Nejat, "4CNet: A Diffusion Approach to Map Prediction for Decentralized Multirobot Exploration," IEEE T-RO 42:1371-1388, 2026.
- Verification: Crossref record of doi:10.1109/TRO.2026.3666133; arXiv 2402.17904. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: frontier by an engineered utility on a learned predicted map and its uncertainty.
- Learned or engineered: learned map prediction (diffusion model, confidence network), engineered frontier selection.
- Tasks or targets: none.
- Communication: robots share only trajectories "when within" sensing range, with a success-probability dropout; energy budgets.
- Execution: decentralized.
- Team: number of robots varied in simulation (abstract); three robots in hardware.
- Evidence: simulation and three Clearpath Jackal robots outdoors.
- Difference from MASCOT: learns perception of unseen space, not decisions.
- Threat: none.

#### R37. Zhu et al. 2025, adaptive role selection for area search
- Citation: L. Zhu, J. Cheng, H. Zhang, Z. Cui, W. Zhang, Y. Liu, "Autonomous and Adaptive Role Selection for Multi-Robot Collaborative Area Search Based on Deep Reinforcement Learning," IEEE T-ASE 22:16728-16740, 2025.
- Verification: Crossref record of doi:10.1109/TASE.2025.3579736; arXiv 2312.01747. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: a role per robot (explore or cover), then a primitive action.
- Learned or engineered: learned (hierarchical MAPPO, CTDE).
- Tasks or targets: target cells located only inside explored area; maximize rescued targets in time.
- Communication: neighbour positions within r_comm (10 cells), but the role actor's merged explored map is "a union of the historical explored area of all robots".
- Execution: decentralized actors.
- Team: shared role and primitive policies; more robots deployed in harder maps.
- Evidence: 25x25 gym grids with 100 target cells; no hardware.
- Difference from MASCOT: logical roles, effectively global map, targets are covered not carried.
- Threat: low-medium. It learns the switch between searching and serving over discovered targets, but without real communication limits or physical composition.

#### R38. Vashisth, Kulshrestha, Conover, Bera 2026, scalable target mapping
- Citation: A. Vashisth, M. Kulshrestha, D. Conover, A. Bera, "Scalable Multi-Robot Informative Path Planning for Target Mapping via Deep Reinforcement Learning," IEEE RA-L 11(3):3414-3421, 2026.
- Verification: Crossref record of doi:10.1109/LRA.2026.3655204; arXiv 2409.16967 v3 title page lists the same four authors. VERIFIED.
- Read: FT (arXiv PDF).
- Decides: next waypoint from a disjoint candidate set, using a coordination graph that favours regions others have not visited.
- Learned or engineered: learned (single policy, CTDE), copied to any number of robots.
- Tasks or targets: stationary targets in an unknown 3D environment, discovered.
- Communication: robots within communication range rho exchange previously visited waypoints; the paper argues global-communication planners do not apply.
- Execution: decentralized.
- Team: one policy copied to every robot, up to 64 robots in simulation.
- Evidence: simulation and 4 Ryze Tello drones with Aruco targets.
- Difference from MASCOT: finds targets but does not act on them.
- Threat: low.

#### R39. Puc et al. 2026, interagent beliefs for multirobot visual object search
- Citation: J. Puc, G. Skulj, J. Pleterski, P. Podrzaj, R. Vrabic, "Interagent Beliefs for Learning to Communicate in Large-Scale Multirobot Visual Object Search," IEEE T-RO 42:1729-1748, 2026.
- Verification: Crossref record of doi:10.1109/TRO.2026.3677944. VERIFIED. No arXiv version found.
- Read: AB (OpenAlex; the IEEE page did not render).
- Decides: navigation and learned messages (Differentiable Inter-Agent Belief Learning, Informative Event Replay).
- Learned or engineered: learned (actor-critic).
- Tasks or targets: objects to be found in large mazes (Century Maze).
- Communication: a differentiable learned channel; range and bandwidth not read.
- Execution: decentralized ("a decentralized multi-agent system of variable size").
- Team: more than 100 robots, variable size.
- Evidence: simulation (Century Maze).
- Difference from MASCOT: search only, no carrying, no composition.
- Threat: low.

#### R40. Zhang, Wang, Ge, Huang 2024, MACSL (search learning with intermittent communication)
- Citation: R. Zhang, J. Wang, J. Ge, Q. Huang, "Multiagent Cooperative Search Learning With Intermittent Communication," IEEE Intelligent Systems 39(2):11-20, 2024.
- Verification: Crossref record of doi:10.1109/MIS.2024.3350530. VERIFIED.
- Read: AB (OpenAlex).
- Decides: cooperative search moves guided by an environment-aware map, plus RNN prediction of target information during communication loss.
- Learned or engineered: learned (RL from the perspective of teammate strategy learning).
- Tasks or targets: search and tracking of targets via a target probability map.
- Communication: intermittent, "when global communication links are unreachable".
- Execution: distributed (abstract).
- Team: not read.
- Evidence: experiments (type not read).
- Difference from MASCOT: search and track only.
- Threat: low.

#### R41. Ren et al. 2025, MARL exploration with dynamic robot populations
- Citation: X. Ren, G. Du, Z. Wang, D. Xu, X. Wang, Q. Guan, X. Qiu, "Scalable MARL for Cooperative Exploration with Dynamic Robot Populations via Graph-Based Information Aggregation," IROS 2025, pp. 14148-14155.
- Verification: Crossref record of doi:10.1109/IROS60139.2025.11246080. VERIFIED. No arXiv version found.
- Read: AB (OpenAlex).
- Decides: exploration goals via a GNN neighbourhood aggregator and a spatial transformer (Multi-Robot Informative Planner).
- Learned or engineered: learned.
- Tasks or targets: none (area coverage in limited time).
- Communication: "limited local observations"; neighbourhood information; range not read.
- Execution: not read.
- Team: "dynamic robot populations", varying robot numbers.
- Evidence: Habitat simulation.
- Difference from MASCOT: population changes are exogenous; robots do not decide to join or split.
- Threat: low.

#### R42. Cao, Li, Tao, Lu 2024, HMA-SAR
- Citation: X. Cao, M. Li, Y. Tao, P. Lu, "HMA-SAR: Multi-Agent Search and Rescue for Unknown Located Dynamic Targets in Completely Unknown Environments," IEEE RA-L 9(6):5567-5574, 2024.
- Verification: Crossref record of doi:10.1109/LRA.2024.3396097. VERIFIED.
- Read: AB (OpenAlex).
- Decides: search actions for moving targets with a hybrid decision mechanism.
- Learned or engineered: learned (MARL with a heterogeneous curriculum training algorithm).
- Tasks or targets: unknown, moving targets; metric includes "the number of targets fetched".
- Communication: not read.
- Execution: not read.
- Team: scalability tests with more agents.
- Evidence: grid simulation, Gazebo and real-world tests.
- Difference from MASCOT: moving targets, no carrying or composition.
- Threat: low.

### 3.4 Search for objects, heterogeneous teams and changing team size

#### R43. Bakshi, Gupta, Ghods, Schneider 2023, GUTS (multi-agent active search)
- Citation: N. A. Bakshi, T. Gupta, R. Ghods, J. Schneider, "GUTS: Generalized Uncertainty-Aware Thompson Sampling for Multi-Agent Active Search," ICRA 2023, pp. 7735-7741. Earlier: R. Ghods, A. Banerjee, J. Schneider, SPATS/LATSI, UAI 2021 (PMLR 161), not re-verified in this session.
- Verification: Crossref record of doi:10.1109/ICRA48891.2023.10160597. VERIFIED (GUTS only).
- Read: AB (OpenAlex).
- Decides: where each agent searches next by Thompson sampling over object locations.
- Learned or engineered: engineered (Bayesian decision making, no trained policy).
- Tasks or targets: objects of interest found as quickly as possible, "rather than full coverage".
- Communication: robustness "to hardware and communication failures"; asynchronous.
- Execution: decentralized, asynchronous.
- Team: suitable for heterogeneous teams.
- Evidence: simulation (and field deployment per the earlier note, not re-checked).
- Difference from MASCOT: finds objects, does not carry them, no composition.
- Threat: none.

#### R44. Howard, Parker, Sukhatme 2006, large heterogeneous team
- Citation: A. Howard, L. E. Parker, G. S. Sukhatme, "Experiments with a Large Heterogeneous Mobile Robot Team: Exploration, Mapping, Deployment and Detection," IJRR 25(5-6):431-447, 2006.
- Verification: Crossref record of doi:10.1177/0278364906065378. VERIFIED.
- Read: AB (Crossref).
- Decides: deployment of about 80 robots into an unexplored building to map it, detect and track intruders and report to an operator.
- Learned or engineered: engineered.
- Tasks or targets: intruders to detect and track.
- Communication: information transmitted to a remote operator; limits not read.
- Execution: not read.
- Team: heterogeneous, about 80 robots.
- Evidence: supervised experiments in a 600 m^2 indoor environment.
- Difference from MASCOT: engineered system demonstration.
- Threat: none.

#### R45. Perera et al. 2026, rendezvous for docking of reconfigurable modular robots
- Citation: R. A. Perera, H. D. S. Himaruwan, S. M. B. P. Samarakoon, M. A. V. J. Muthugala, M. R. Elara, "Energy-Efficient Rendezvous for Docking of Inter-Reconfigurable Modular Robots in Unknown Environments," IEEE/ASME Trans. Mechatronics 31(2):1687-1698, 2026.
- Verification: Crossref record of doi:10.1109/TMECH.2025.3605585. VERIFIED. Full text not openly available (SUTD repository lists it).
- Read: AB (OpenAlex).
- Decides: a coordinated rendezvous of several robots using frontier exploration, minimizing the maximum steps of any robot and energy, followed by docking.
- Learned or engineered: engineered algorithm plus a docking mechanism.
- Tasks or targets: none beyond meeting and docking.
- Communication: not read; docking happens "upon establishing a line of sight".
- Execution: not read.
- Team: reconfigurable modular robots that assemble and disassemble.
- Evidence: experiments.
- Difference from MASCOT: engineered and task-free; MASCOT learns when to dock or split for discovered loads.
- Threat: low for the learned sentence, medium for any claim that exploration-driven rendezvous followed by physical docking is new.

### 3.5 One-line mentions (verified in this session unless marked)

Canonical and classic, engineered:
- Stachniss, Grisetti, Burgard, "Information Gain-based Exploration Using Rao-Blackwellized Particle Filters," RSS 2005, doi:10.15607/RSS.2005.I.009. Information-gain exploration, single robot.
- Julian, Karaman, Rus, "On mutual information-based control of range sensing robots for mapping applications," IJRR 33(10):1375-1392, 2014, doi:10.1177/0278364914526288. Mutual-information control of robot teams.
- Corah, Michael, "Distributed matroid-constrained submodular maximization for multi-robot exploration: theory and practice," Autonomous Robots 43(2):485-501, 2019, doi:10.1007/s10514-018-9778-6. Title only; distributed information-gain planning.
- Colares, Chaimowicz, "The next frontier: combining information gain and distance cost for decentralized multi-robot exploration," ACM SAC 2016, pp. 268-274, doi:10.1145/2851613.2851706. MADE-Net's utility baseline.
- Quattrini Li, "Exploration and Mapping with Groups of Robots: Recent Trends," Current Robotics Reports 1(4):227-237, 2020, doi:10.1007/s43154-020-00030-5. Survey.
- Rooker, Birk, "Multi-robot exploration under the constraints of wireless networking," Control Engineering Practice 15(4):435-445, 2007, doi:10.1016/j.conengprac.2006.08.007. Title only; continuous-connectivity exploration.
- Cesare, Skeele, Yoo, Zhang, Hollinger, "Multi-UAV exploration with limited communication and battery," ICRA 2015, pp. 2230-2235, doi:10.1109/ICRA.2015.7139494. Four states explore, meet, sacrifice, relay (abstract).
- Kantaros, Guo, Zavlanos, "Temporal Logic Task Planning and Intermittent Connectivity Control of Mobile Robot Networks," IEEE TAC 64(10):4105-4120, 2019, doi:10.1109/TAC.2019.2893161. Robots communicate only when they meet at chosen locations (abstract).
- Matignon, Jeanpierre, Mouaddib, "Coordinated Multi-Robot Exploration Under Communication Constraints Using Decentralized Markov Decision Processes," AAAI 2012, pp. 2017-2023, doi:10.1609/aaai.v26i1.8380. Distributed value functions with communication breaks.
- Saboia et al., "ACHORD: Communication-Aware Multi-Robot Coordination With Intermittent Connectivity," IEEE RA-L 7(4):10184-10191, 2022, doi:10.1109/LRA.2022.3193240. Droppable radios, robot-to-base comms (SubT).
- Masaba, Quattrini Li, "GVGExp: Communication-Constrained Multi-Robot Exploration System based on Generalized Voronoi Graphs," MRS 2021, pp. 146-154, doi:10.1109/MRS50823.2021.9620554.
- Schack, Rogers, Dantam, "The Sound of Silence: Exploiting Information From the Lack of Communication," IEEE RA-L 9(7):6736-6743, 2024, doi:10.1109/LRA.2024.3410158. Uses absence of messages to predict where disconnected teammates are, up to 87% better (abstract).
- Tellaroli, Luperto, Antonazzi, Basilico, "Frontier-Based Exploration for Multi-Robot Rendezvous in Communication-Restricted Unknown Environments," IROS 2024, pp. 5807-5812, doi:10.1109/IROS58592.2024.10801321 (FT: communication only after rendezvous, ROS 3D simulation); journal version Luperto, Tellaroli, Antonazzi, Basilico, RAS 194:105137, 2025, doi:10.1016/j.robot.2025.105137 (AB: backtracking and semantic frontiers).
- Pongsirijinda, Cao, Lau, Liu, Yuen, Tan, "MEF-Explore: Communication-Constrained Multi-Robot Entropy-Field-Based Exploration," IEEE T-ASE 22:16062-16078, 2025, doi:10.1109/TASE.2025.3575237. Entropy fields trigger implicit rendezvous; real robots.
- Zhang, Chen, Zhu, Luo, Guo, "CoCoPlan," IEEE RA-L 11(3):3270-3277, 2026, doi:10.1109/LRA.2026.3656769. Branch and bound over task assignment and team-wise communication events (abstract); allocation strand.
- Tian, Zhang, Wei, Guo, "iHERO: Interactive Human-oriented Exploration and Supervision Under Scarce Communication," RSS 2024, doi:10.15607/RSS.2024.XX.115. Operator-centred.
- Kim, Baek, Corah, Best, Moon, Scherer, "PRoID: Predicted Rate of Information Delivery in Multi-Robot Exploration and Relaying," arXiv 2604.10433, Apr. 2026, preprint. FT: relay-to-base criterion using learned map prediction, floor-plan simulation.
- Achey, Crockett, Heckman, Hayes, "RF-Modulated Adaptive Communication Improves Multi-Agent Robotic Exploration," arXiv 2602.12074, Feb. 2026, preprint. Signal- and payload-aware transmission for a heterogeneous Scout-Specialist team, simulated caves.
- Yan, Zhang, Fang, Sun, Ma, Gong, Zhou, Mei, "C2-Explorer: Contiguity-Driven Task Allocation with Connectivity-Aware Task Representation for Decentralized Multi-UAV Exploration," arXiv 2603.07699, Mar. 2026, preprint (no Crossref record). Real 3-UAV flights.
- Hui et al., "PC-Explorer," IEEE RA-L 10(9):9200-9207, 2025, doi:10.1109/LRA.2025.3592139; T. Zhang et al., "LECES," IEEE RA-L 9(9):7795-7802, 2024, doi:10.1109/LRA.2024.3433200. Bandwidth-limited multi-UAV exploration.
- Zheng et al., "AAGE: Air-Assisted Ground Robotic Autonomous Exploration," IEEE T-RO 41:1918-1937, 2025, doi:10.1109/TRO.2025.3543275. A UAV's bird's-eye view guides a UGV (heterogeneous).
- Mox, Garg, Ribeiro, Kumar, "Opportunistic Communication in Robot Teams," ICRA 2024, pp. 12090-12096, doi:10.1109/ICRA57147.2024.10610971. Support robots placed to maximize packet delivery for a task team.
- W. Tang, C. Li, J. Wu, Q. Zhu, "Decentralized Communication-Maintained Coordination for Multi-Robot Exploration," IROS 2024, pp. 3417-3424, doi:10.1109/IROS58592.2024.10802832. Continuous connectivity (title).
- Jeannin, Filliat, Goubault, Putot, "Communication Strategies for Environment Exploration Using a Frontier-Guided Decentralised MCTS," MRS 2025, pp. 1-7, doi:10.1109/MRS66243.2025.11357245.
- Y. Liu, Z. Ren, "Multi-Robot Ergodic Trajectory Optimization with Relaxed Periodic Connectivity," IROS 2025, pp. 8652-8659, doi:10.1109/IROS60139.2025.11245891.
- T. C. Silva, X. Yu, M. A. Hsieh, "Probabilistic multi-robot planning with temporal tasks and communication constraints," Autonomous Robots 50(1): article 2, 2026, doi:10.1007/s10514-025-10231-6. Title only.
- S. Nayak, G. Lim, F. Rossi, M. Otte, J.-P. de la Croix, "Multi-robot exploration for the CADRE mission," Autonomous Robots 49(2): article 17, 2025, doi:10.1007/s10514-025-10199-3. Title only.
- Bramblett, Miloradovic, Sherman, Papadopoulos, Bezzo, "Robust Online Epistemic Replanning of Multi-Robot Missions," IROS 2024, pp. 13229-13236, doi:10.1109/IROS58592.2024.10802214. FT: known tasks, centralized plan that rewards rendezvous plus decentralized MCTS replanning; allocation strand.
- Reasoner, Bramblett, Bezzo, "Attention-Based Higher-Order Reasoning for Implicit Coordination of Multi-Robot Systems," IROS 2025, pp. 12428-12434, doi:10.1109/IROS60139.2025.11246158. No communication, theory of mind.

Learned, lower relevance:
- Tolstaya, Paulos, Kumar, Ribeiro, "Multi-Robot Coverage and Exploration using Spatial Graph Neural Networks," IROS 2021, pp. 8944-8950, doi:10.1109/IROS51168.2021.9636675. FT (partial): GNN trained by behaviour cloning from a centralized VRP expert on one spatial graph; no communication limit in the method.
- H. Zhang, J. Cheng, L. Zhang, Y. Li, W. Zhang, "H2GNN," IEEE RA-L 7(2):3435-3442, 2022, doi:10.1109/LRA.2022.3146912. Hops are map-graph hops, not radio hops (abstract).
- Cheng, Fan, Li, Rosin, Li, Zhang, "AIM-Mapping," IEEE T-RO 41:6250-6266, 2025, doi:10.1109/TRO.2025.3619045. Privileged asymmetric actor-critic; communication not stated in the abstract.
- S. Zhu et al., "TaskExp," ICRA 2025, pp. 6559-6565, doi:10.1109/ICRA55743.2025.11128456. Multi-task pre-training for exploration.
- Cao, Hou, Wang, Yi, Sartoretti, "ARiADNE," ICRA 2023, pp. 10219-10225, doi:10.1109/ICRA48891.2023.10160565. Single-robot ancestor of IR2.
- Teo, Lew, Duhan, Sartoretti, "PCDP," arXiv 2608.16229, 2026 (DARS 2026 per the lab page, venue UNVERIFIED). FT (partial): "Agents operate under global communication and plan from a shared map".
- Rajasekar, Ratnoo, "Latent Space Reinforcement Learning for Multi-Robot Exploration," arXiv 2601.01139, 2026, preprint.
- Kouzeghar, Song, Meghjani, Bouffanais, ICRA 2023, pp. 3289-3295, doi:10.1109/ICRA48891.2023.10160919. Role-based MADDPG with fixed explorer and tracker roles, Crazyflie demo.
- K. M. B. Lee et al., "An Upper Confidence Bound for Simultaneous Exploration and Exploitation in Heterogeneous Multi-Robot Systems," ICRA 2021, pp. 8685-8691, doi:10.1109/ICRA48506.2021.9560822. Scouts and task robots, planning.
- Peng, Guo, Wen, Rus, "MA-APD," IEEE T-RO 42:2952-2971, 2026, doi:10.1109/TRO.2026.3710426; Peng et al., "STAGE," ICRA 2026, pp. 17454-17461, doi:10.1109/ICRA57385.2026.11697463. Learned asynchronous moving-target search; communication not stated in the abstracts.
- Dolan, Nayak, Aloor, Balakrishnan, "Asynchronous Cooperative Multi-Agent Reinforcement Learning with Limited Communication," AAMAS 2025 extended abstract, pp. 2496-2498, doi:10.65109/SZCU2748. Navigation in communication-constrained environments, not exploration.
- Fu, Wang, Luo, "Multi-agent reinforcement learning for cooperative search under aperiodically intermittent communication," Expert Systems with Applications 280:127526, 2025, doi:10.1016/j.eswa.2025.127526. Title only; outside the target venues.
- Y. Liu et al., "Two Heads Are Better Than One: Collaboration-Oriented Multiagent Exploration System," IEEE TCDS 17(5):1098-1109, 2025, doi:10.1109/TCDS.2025.3530945. Title only.

Other strands (one line each, not assessed here): Teamformer (ICRA 2026), CASH, HetMRTA, Fluid-Agent RL (AAMAS 2026) and the logical split/merge works MoRoCo (arXiv 2508.07657, submitted to T-RO; topology-adaptive team resizing under restricted communication) and SoNS belong to the composition and allocation strands.

## 4 Errors found in the earlier notes

Sources checked: `MASCOT 비교군 선행연구 조사/01_exploration_intermittent_comm.md` (note 01), the exploration parts of `reports/MASCOT 비교군 선행연구 조사.md` (report), `MASCOT 비교군 엄격 재검토/missed_works.md` (missed), and, where relevant, `MASCOT 직접 선행연구 추가 조사/A_learned_explore_and_allocate.md` (note A).

1. da Silva et al. (note 01, P4): listed as "Venue unverified" with an "author-list conflict" naming Vijay Kumar. Correct record: IROS 2024, pp. 3490-3497, doi:10.1109/IROS58592.2024.10802343, four authors (A. R. da Silva, L. Chaimowicz, T. C. Silva, M. A. Hsieh). Crossref and arXiv agree; Vijay Kumar is not an author.
2. da Silva & Chaimowicz MILP (note 01, P4): "International Conference on Advanced Robotics (per arXiv)". Now verified as ICAR 2025, pp. 147-154, doi:10.1109/ICAR65334.2025.11338679.
3. Calzolari et al. (note 01, L8): listed as an arXiv preprint. Published at ICRA 2025, pp. 11406-11412, doi:10.1109/ICRA55743.2025.11128566.
4. Zhu et al. role selection (note A): "arXiv 2312.01747 (2023; no formal venue found)". Published in IEEE T-ASE 22:16728-16740, 2025, doi:10.1109/TASE.2025.3579736. Also, note A's "communication radius" is true only for neighbour positions; the role policy uses a map merged over all robots.
5. Frontiers description of Bramblett IROS 2022 (note 01, P2): "describes the IROS 2022 work as using 'static time rendezvous at predefined locations'". The Frontiers full text says of Bramblett et al. 2022 "we defined rendezvous points at known locations to coordinate roles", and it attributes "static time rendezvous" (and single-robot tasks) to Bramblett et al. 2023, the ICRA paper. The quote merged two papers.
6. MAANS (note 01, table row 11): "communication not modelled (unverified)". The paper states "we consider a decision-making setting by assuming perfect communication" and uses "a centralized global planner".
7. MARVEL and PCDP (note 01, Gaps): "I believe they assume a shared map, but this is unverified". Verified: MARVEL "assume[s] perfect communication ... maintain a shared map throughout the task"; PCDP "Agents operate under global communication and plan from a shared map".
8. Note 01 Q1 Takeaway: "The only learned works that model sparse, intermittent connectivity and explicitly reason about when to disconnect and reconnect are IR2 ... and ... CATMiP". CATMiP does not reason about reconnecting; it is trained always connected and only evaluated with dropouts. Calzolari et al. (ICRA 2025) learn when to share, and Zhang et al. (2024) learn search under intermittent communication. IR2 remains the only verified learned work that learns to seek teammates.
9. IR2 DOI (note 01, Gaps; report line 264): "IEEE DOI only not secured". The DOI is 10.1109/IROS58592.2024.10801761.
10. Ma et al. (note 01, L6): "DARS 2024". The conference is DARS 2024 but the Springer proceedings chapter is dated 2026 (pp. 337-350, doi:10.1007/978-3-032-04584-3_23); cite both years to avoid a reviewer flag.
11. Yamauchi 1998 (note 01, P10): "My recollection is Agents '98, pp. 47-53, which is unverified". Correct, now verified (doi:10.1145/280765.280773).
12. de Hoog et al. 2009 (note 01, P6): "COGNITIVE 2009, Athens". The citable proceedings record is "2009 Computation World: Future Computing, Service Computation, Cognitive, Adaptive, Content, Patterns", pp. 482-487, doi:10.1109/ComputationWorld.2009.14.
13. SLEI3D (missed R4): author written "Bing Luo" (matches the paper); the Crossref T-ASE record spells "Bin Luo". Missed also said "OpenAlex lists 2025 early access; the lab page lists 2026". Crossref: T-ASE vol. 23, pp. 2339-2360, 2026.
14. Report (exploration section) and note 01 describe the field as "IR2 and CATMiP only" for learned communication-aware exploration. With the works in section 5 this is too narrow; see section 7 for wording that survives.

No wrong claim was found about IR2's setting, Banfi et al. (centralized at the base station), Bramblett & Bezzo's 1 m hardware range, or CATMiP's always-connected training; these were re-confirmed from the full texts.

## 5 Works the earlier notes missed

Verified in this session and absent from note 01, the report and missed (checked by title):
- Learned, limited communication: Vashisth et al. RA-L 2026 (R38); Puc et al. T-RO 2026 (R39); Zhang et al. IEEE Intell. Syst. 2024 (R40); Ren et al. IROS 2025 (R41); 4CNet T-RO 2026 (R36); CQLite RA-L 2024 (R35); HMA-SAR RA-L 2024 (R42, in no exploration note); Fu et al. ESWA 2025; MA-APD T-RO 2026 and STAGE ICRA 2026.
- Engineered, limited communication, 2024-2026: URGE T-RO 2026 (R24); WiSER-X RA-L 2026 (R22); Bayer & Faigl AuRo 2026 (R23); Song et al. RA-L 2024 (R19); Tellaroli et al. IROS 2024; Bramblett et al. IROS 2024 (title known before, not assessed); Reasoner et al. IROS 2025; Jeannin et al. MRS 2025; Liu & Ren IROS 2025; Tang et al. IROS 2024; PC-Explorer RA-L 2025; LECES RA-L 2024; AAGE T-RO 2025; Mox et al. ICRA 2024; DORA arXiv 2026 (R26); ART arXiv 2026; C2-Explorer arXiv 2026.
- Physical rendezvous for docking: Perera et al. T-Mech 2026 (R45). Missed by all earlier notes and the most relevant new item for MASCOT's composition claim; pass it to the composition strand as well.
- Canonical works never verified before: Gonzalez-Banos & Latombe IJRR 2002 (gain per cost), Zlot et al. ICRA 2002 (market), Roy & Dudek AuRo 2001 and Meghjani & Dudek IROS 2012 (rendezvous), Kantaros et al. TAC 2019 (intermittent connectivity with meetings), Cesare et al. ICRA 2015 (relay role), Howard et al. IJRR 2006 (heterogeneous team), Rooker & Birk 2007, Corah & Michael 2019, Julian et al. 2014, Stachniss et al. 2005, Amigoni et al. 2017 and Gielis et al. 2022 (surveys), Tolstaya et al. IROS 2021, H2GNN RA-L 2022.

## 6 Search log

Tools: Crossref REST API (bibliographic search and DOI records), arXiv export API and arXiv PDFs, OpenAlex API (forward citations, abstract fallback), Europe PMC full-text XML, web search, author PDFs. IEEE Xplore pages did not render in the fetch tool, so IEEE abstracts came from Crossref deposits or OpenAlex. Springer article pages redirected to a login, so Springer abstracts came from Crossref. Semantic Scholar and Google Scholar were not used.

| Round | Query or method | Where | Returned |
|---|---|---|---|
| A | Title searches for the canonical and earlier-note works (about 45 queries) | Crossref | All found except Simmons et al. AAAI 2000 (no DOI). Corrections 1-3, 9-12 in section 4 |
| A | arXiv IDs 2309.13494, 2511.12237, 2405.12571, 2609.12502, 2604.10433, 2508.07657, 2110.05734, 2412.20049, 2601.01139, 2601.00163, 2601.10116 | arXiv API | Authors, dates, comments; MAANS ECCV DOI from the arXiv comment |
| B1 | Forward citations since 2024 of IR2, CATMiP, MADE-Net, Bramblett 2022, da Silva 2024, Bramblett & Bezzo 2023, Bramblett ICRA 2023 | OpenAlex | About 120 citers; new relevant: URGE, WiSER-X, 4CNet, Puc et al., AIM-Mapping, Bayer & Faigl, Jeannin, Reasoner, Bramblett IROS 2024, HMA-SAR, TaskExp, Perera et al., T. C. Silva, da Silva ICAR |
| B2 | Forward citations since 2024 of MAANS, M3, ACHORD, Banfi 2018, Schack 2024, Cao 2023, MARVEL, de Hoog 2009, Roy & Dudek 2001, Amigoni 2017, Dec-MCTS, Burgard 2005 | OpenAlex | About 250 citers; new relevant: Zhang et al. MACSL, AsynCoMARL, Ren et al., Song et al., Tellaroli et al., Mox et al., Cladera MOCHA, Zhu T-ASE, AAGE, PC-Explorer, LECES, CQLite, Tang et al., CADRE, Liu TCDS |
| C | `abs:"multi-robot exploration" AND communication AND learning`; `rendezvous AND exploration AND robot`; `"intermittent communication" AND robot AND exploration`; `"multi-agent" AND search AND "limited communication" AND reinforcement` | arXiv API | New: ART (2602.12074), DORA (2609.36395), CQLite and 4CNet arXiv IDs. Three further queries hit arXiv rate limits (HTTP 429) and were stopped |
| C | "learning when to rendezvous multi-robot exploration"; "multi-robot object search RL limited communication"; "CoRL multi-robot exploration communication"; "message ferrying data mule multi-robot exploration"; "MARL exploration robots join or leave"; "heterogeneous UAV UGV exploration DRL limited communication" | Web search | New: Vashisth et al. (target mapping), MOCHA data-mule detail, C2-Explorer. No CoRL paper on this topic surfaced. No learned rendezvous work other than IR2 surfaced; DORA's "learning to rendezvous" citation is IR2 |
| C | Title searches for Puc et al., URGE, Ren et al., WiSER-X, HMA-SAR, Bramblett IROS 2022, Cao 2023 | Web search | WiSER-X and C2-Explorer on arXiv; no open versions of Puc et al., URGE, Ren et al., HMA-SAR, Bramblett IROS 2022 or Cao 2023 |
| D | Forward citations since 2025 of Calzolari, 4CNet, Vashisth, Zhu, HMA-SAR, SLEI3D, Song, MEF-Explore, Ma DARS, MOCHA | OpenAlex | About 75 citers; new in target venues: MA-APD (T-RO 2026), STAGE (ICRA 2026), Liu & Ren (IROS 2025); the rest were outside scope or venue |
| Stop | Record count reached about 45 full records plus one-liners | | Stopped by the 40-record rule; round D still added in-venue works, so the two-empty-rounds rule was not met |

Full-text reading: arXiv PDFs of IR2, CATMiP, MADE-Net, Ma et al., Calzolari, 4CNet, CQLite, MAANS, ACE, MARVEL, da Silva, MACE, PRoID, Song, Tellaroli, WiSER-X, SLEI3D, Bramblett ICRA 2023 and IROS 2024, MEF-Explore, C2-Explorer, Zhu, MOCHA, DORA, ART, PCDP, Kouzeghar, MoRoCo, Vashisth, LIVE, Tolstaya; Banfi 2018 from the author PDF; Bramblett & Bezzo 2023 from Europe PMC. LIVE (arXiv 2310.04572) was excluded after reading because a central server plans for all robots.

Gaps: no open text for Bramblett IROS 2022, Cao et al. 2023, Perera et al. 2026, Puc et al. 2026, URGE, Ren et al., HMA-SAR, Zhang et al. 2024; their records rest on abstracts. Simmons et al. AAAI 2000 is UNVERIFIED (no DOI found, page not opened) and is not needed. SPATS (UAI 2021) and the CMU active-search follow-ups were not re-verified. The IROS 2026 and CoRL 2026 programs were not searched directly.

## 7 Sentences the paper could write

(Written without em dashes, colons or semicolons, per the paper style rules. Semicolons inside the square brackets only separate citations and become \cite keys.)

1. Frontier exploration directs each robot to the boundary between known free space and unknown space, and multi-robot versions score candidate goals by expected information gain against travel cost or trade them in auctions [Yamauchi 1997; Yamauchi 1998; Gonzalez-Banos & Latombe 2002; Burgard et al. 2005; Zlot et al. 2002].
2. When radios reach only a few metres, teams must decide when to separate and when to meet again, and engineered answers include rendezvous at chosen points, explorer and relay roles, periodic or recurrent connectivity, scheduled meetings and robots that carry data between teammates [Roy & Dudek 2001; de Hoog et al. 2009; Hollinger & Singh 2012; Banfi et al. 2018; da Silva et al. 2024; Cladera et al. 2024; Amigoni et al. 2017].
3. Learned exploration policies usually assume perfect communication or a shared map [Yu et al. 2022 (MAANS); Chiun et al. 2025 (MARVEL)], and the few that limit communication model random dropouts, bandwidth or range-limited sharing [Tan et al. 2023 (MADE-Net); Ma et al. 2024; Calzolari et al. 2025; Vashisth et al. 2026], with IR2 the only one that learns to seek teammates under intermittent connectivity [Tan et al. 2024].
4. Search that must be followed by action has been studied with discovered tasks that need several robots and with explorers that hand found targets to slower or better equipped teammates, but these works either fix the roles in advance or plan them by hand [Bramblett & Bezzo 2023; Chen et al. 2026 (SLEI3D); Farjadnasab & Sirouspour 2025 (CATMiP); Zhu et al. 2025].
5. To our knowledge no prior work learns where to search together with which discovered objects to carry and when to dock or split, while knowledge moves only by short-range radio or through a docked body, and the closest physical precedent plans an exploration-based rendezvous for docking without learning or tasks [Perera et al. 2026; Tan et al. 2024; Farjadnasab & Sirouspour 2025].

Note for the author: sentence 5 is the protected sentence rewritten so that "together" carries the claim. Within this strand it survives. Do not write "first learned exploration under limited communication" (IR2, MADE-Net, Calzolari et al.), "first to explore for discovered tasks under limited communication" (Bramblett & Bezzo, SLEI3D, CATMiP), or "first exploration-driven rendezvous for physical docking" (Perera et al. 2026). The hardware radio ranges of IR2 (3.0 m) and Bramblett & Bezzo (1 m) support MASCOT's 1-3 m model as realistic.
