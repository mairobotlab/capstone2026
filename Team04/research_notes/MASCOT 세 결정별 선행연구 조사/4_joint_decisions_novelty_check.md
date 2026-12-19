# Strand 4 (adversarial): prior work that treats two or all three of exploration, allocation/transport and team composition together

Survey date 2026-11-14 (coverage through mid-November 2026). Sentence under attack: "No prior work learns exploration, allocation and physical team composition together, under limited communication, when the tasks still have to be discovered."

Test per work: (a) exploration/search decided, and learned? (b) allocation or transport order decided, and learned? (c) team composition decided, physical with a cost, and learned? (d) tasks unknown at the start? (e) communication limited? A work falsifies the sentence only if (a), (b), (c) are learned and (d), (e) hold.

Verification codes: FT = full text opened this session (PDF text extracted locally, or HTML); AB = abstract from publisher, arXiv or an indexer this session; MD = metadata only (Crossref/DOI/proceedings listing); CODE = authors' released code read. Every citation below was resolved this session through Crossref (api.crossref.org/works/DOI), the arXiv API or abs page, or the proceedings page, unless marked UNVERIFIED.

## 1 Verdict in ten lines

1. Not falsified. No work found (2026-11-14) learns all three decisions with physical composition, discovered tasks and limited communication. Each close work fails at least one of (a), (b), (c) as "learned", or fails (c) as "physical", or fails (a) as "exploring an unknown environment".
2. Closest learned work: Bezerra, dos Santos, Park (RA-L 2025). MAPPO learns task choice and dynamic coalitions, robots may pick any cell within communication range when no task is visible (implicit search), tasks spawn and are seen only in view range, communication is range-limited. It fails only on physical composition (coalitions are logical, no coupling, no cost) and on explicit exploration.
3. Closest joint-decision precedent: Omidshafiei et al. (ICRA 2015, IJRR 2017). One decentralised policy decides which base to check, which package to take and when two quadrotors jointly pick up and carry a large package, with packages revealed only on site and only a co-location signal. It fails on learning (Monte Carlo policy search, which the authors call planning), on unknown-map exploration (bases are known) and on persistent docking (the joint carry is transient).
4. Oldest learned search plus carry under limited communication: Liu et al. (IROS 2017), iSEM-learned macro-actions decide which known site to search and which discovered victims to carry home, range-limited lossy radio, hardware with Raspberry Pi 2 ground robots. It fails (c).
5. All three are already DECIDED without learning: Proactive Collaboration (Nature Communications 2026, LLM, logical teams, central LAN), Nouyan et al. (2009) and Swarmanoid (2013) (engineered, physical self-assembly), SMORES-EP (2018, one modular robot, centralised), HARP (2026 preprint, engineered physical assembly for transport).
6. Learned physical coupling exists without exploration or discovery: evolved self-assembly (Gross and Dorigo 2008), RL link-up (Pathak et al. 2019), learned UAV release from UGV carriers (GARL 2023), learned modular-bus split/merge (TR-B 2024). Learned logical split/join exists with known tasks (Teamformer 2026).
7. Generic MARL already learns implicit search, item choice and co-location coalitions with no communication (partially observable cooperative Level-Based Foraging, NeurIPS 2021 benchmark), so "physical", "persistent docking" and "transport" carry the novelty, not "coalition".
8. Strongest surviving wording (no colon, semicolon or em dash) "To our knowledge, no prior work learns all three of these decisions, where to search an unknown environment, which discovered objects to carry and when, and when robots physically dock or split, for decentralised robots that share knowledge only within a short radio range or while docked."
9. Add the honest contrast "Prior work learns at most two of these decisions, or decides all three by planning, by a language model or by hand-designed rules." Do not lean on "learning versus planning" against the MacDec-POMDP line, because MASCOT's rollout-based policy improvement is also simulation-based policy improvement.
10. Residual risk: IAOM (RA-L 2026) and Teamformer could not be read in full (closed or bot-blocked), Google Scholar and OpenReview were not reachable, IROS 2026 was covered only through arXiv acceptance comments. Watch Agraz Vallejo (AAMAS 2026 DC, Oregon State), who announces learned dock/undock decisions for salp chains.

## 2 Matrix of the closest works

Key questions, answered in short (details and passages in Section 3).
- Learned exploration + allocation: Liu et al. IROS 2017 (known sites, range-limited radio, hardware), NCADRL4TEA (TNSM 2025, intermittent multi-hop), HIG-SAR (AINIT 2026), DA-HGNN (preprint, centralised, reliable comm), DISPATCH (preprint, exploration only through a discovery bonus, comm radius + relay), Zhu et al. (T-ASE 2025, learned explore/cover role, targets by nearest-cell rules, comm radius 10), DynaHMRC (T-RO 2026, supervised-fine-tuned LLM, prompted allocation). All assume homogeneous or fixed teams, single-robot tasks (except Liu, where one UGV carries one victim), and none decides team composition.
- Learned exploration + team/coalition formation: none with tasks. Inoue/Kunii (SII 2026) learns thresholds for logical branching/integration during exploration (no tasks). Bezerra et al. learn search only implicitly.
- Learned allocation + coalition formation: Bezerra et al. (RA-L 2025, limited comm, tasks seen locally), IAOM (RA-L 2026, abstract only), Teamformer (ICRA 2026, composition learned, allocation by TSP planner, tasks known), Karam et al. (2026 preprint, robot transfers between teams, no exploration), Fluid-Agent RL (AAMAS 2026, team size by spawning).
- All three in one system: engineered (Nouyan 2009, Swarmanoid 2013, SMORES-EP 2018, HARP 2026), planned by policy search in a known-base world (Omidshafiei 2015/2017, Amato 2015), LLM-decided with logical teams over a central network (Proactive Collaboration 2026). None learned.
- Hierarchical/macro-action MARL for search and rescue or transport: learned levels are search-site choice and victim transport (Liu 2017), explore/cover role (Zhu 2025), explore-vs-serve goal choice (HIG-SAR), team macro-strategy with LLM cues (LG-HRL, Nov 2026 preprint). No composition level.
- LLM multi-robot planners: DEXTER-LLM (centralised, BnB/MILP assignment), Proactive Collaboration (OpenAI API, central TCP LAN), DynaHMRC (local Qwen3-4B on a host PC or Jetson plus GPT-4o API, periodic broadcast), LG-HRL (shared workspace). None models range-limited communication in its experiments, none runs fully onboard small robots, none couples robots physically.

| # | Work | Verification | Read | Exploration | Allocation | Team composition | Tasks | Communication | Execution | Evidence | Fails | Threat |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Bezerra, dos Santos, Park, RA-L 10(9) 2025 | Crossref, arXiv PDF, VERIFIED | FT | learned, implicit (any cell in comm range when no task seen) | learned (MAPPO task location) | learned, logical coalitions, no coupling or cost | spawn over time, seen in view range only | range-limited R_comm | decentralised (CTDE) | sim, up to 1000 robots | (c) not physical, (a) implicit | MEDIUM |
| 2 | Liu, Sivakumar, Omidshafiei, Amato, How, IROS 2017 | Crossref, arXiv PDF, VERIFIED | FT | learned over known sites (iSEM) | learned (pick up, deliver) | absent | victims unknown | 3/6-cell range, 5 % loss | decentralised | sim + hardware (Pi 2 UGVs, quadrotor) | (c); (a) known sites | MEDIUM (wording) |
| 3 | Omidshafiei et al., ICRA 2015 / IJRR 36(2) 2017 | Crossref, arXiv PDF (ICRA), VERIFIED | FT (ICRA) | search among known bases | policy search (MMCS) | transient joint pickup by 2 UAVs, policy search | packages appear, seen only at base | co-location signal only | decentralised controllers | sim | not learned (planning); (a) known bases; (c) transient | MEDIUM |
| 4 | Amato et al., ICRA 2015 (+ IJRR 35(14) 2016) | Crossref, arXiv PDF, VERIFIED | FT | known depots | planned (MBDP) | planned joint move of large boxes | box contents unknown | signals within ~1 m | decentralised | 3 iRobot Creates | not learned; (a); (c) transient | LOW-MEDIUM |
| 5 | Teamformer, ICRA 2026 | Crossref + code, VERIFIED (paper text unreadable) | AB + CODE | absent | engineered TSP allocator | learned split/join (PPO), logical, free | known, global | team sensing radius 1 | decentralised | sim + Robotarium (20 robots) | (a) (b) (c-physical) (d) (e) | LOW (HIGH for split/merge wording) |
| 6 | IAOM, RA-L 11(8) 2026 | Crossref + OpenAlex AB | AB | not stated | learned (GAT-PPO) | learned logical coalitions | "unknown and evolving" demands | not stated | not stated | grid rescue sim | (c-physical); (a) (e) unknown | LOW-MEDIUM |
| 7 | CATMiP, RAS 194 2025 | Crossref, PDF, VERIFIED | FT | learned goal cells | absent (one target) | fixed classes | target unknown | exp(-d^2/sigma^2) links at execution, always connected in training | decentralised neighbourhoods | 2D grid sim | (b) (c) | LOW |
| 8 | NCADRL4TEA, TNSM 22(2) 2025 | Crossref + OpenAlex AB | AB | learned (leaving policy) | learned + optimisation (stay policy) | not stated | unknown distribution | intermittent multi-hop | self-organised | experiments | (c) | LOW-MEDIUM |
| 9 | HIG-SAR, AINIT 2026 | Crossref + OpenAlex AB | AB | learned | learned | absent | discovered | not stated | CTDE | sim | (c); (e) unknown | LOW |
| 10 | Zhu et al., T-ASE 22 2025 | Crossref, arXiv HTML, VERIFIED | FT | learned role, nearest-frontier rule | learned role, nearest-target rule | absent | discovered | radius 10, but merged-map input | CTDE | sim, 4-15 robots | (c) | LOW |
| 11 | DISPATCH, arXiv 2511.17915 (preprint) | arXiv, VERIFIED | FT | discovery bonus only | implicit (EG-guided policy) | absent (one-to-one) | discovered | radius + multi-hop relay | decentralised | MPE sim, Webots PoC | (c) | LOW |
| 12 | DA-HGNN, arXiv 2601.03686 (preprint) | arXiv, VERIFIED | FT | learned goal choice | learned goal choice | absent | discovered | reliable, centralised | centralised | iGibson, 3-5 robots | (c) (e) | LOW |
| 13 | DynaHMRC, T-RO 2026 | Crossref, arXiv HTML, VERIFIED | FT | LLM (SFT or GPT-4o) | LLM bidding/voting | imposed by experimenter | object locations unknown | periodic broadcast | decentralised LLM agents | sim + 3 real robots | (a) (b) not RL; (c); (e) | LOW |
| 14 | Proactive collaboration, Nat. Commun. 17 2026 | Crossref, article HTML, VERIFIED | FT | LLM (prompted) | LLM negotiation | LLM recruit/release, logical | unknown type and number | central TCP LAN | dialogue, OpenAI API | 5 real robots + sim | not learned; (c) no coupling; (e) | MEDIUM (wording) |
| 15 | Fluid-Agent RL, AAMAS 2026 | Crossref, arXiv HTML, VERIFIED | FT | absent | implicit | learned spawning (team size), toy stacking | known (fully observed) | none | CTDE | grid toys | (a) (d) (e) | LOW |
| 16 | Partially observable cooperative LBF (Papoudakis et al., NeurIPS 2021 D&B) | arXiv PDF + repo README, VERIFIED | FT (env sections) | implicit (sight radius 2) | implicit (which food) | implicit co-location coalitions (summed levels) | food beyond sight unseen | none | decentralised policies | 8x8 grid, 2-3 agents | (c) not physical, no transport | MEDIUM (wording) |
| 17 | GARL, ICDE 2023 | Crossref, author PDF, VERIFIED | FT | absent | learned routing | learned UAV release, timer recall | known sensors | learned messages, local obs | decentralised | sim (campus maps) | (a) (d) | LOW |
| 18 | Gross and Dorigo, Adaptive Behavior 16(5) 2008 | Crossref + IRIDIA page | AB | not described | absent | evolved self-assembly for group transport | not described | none | decentralised | sim | (a) (b) (d) | LOW |
| 19 | Pathak et al., NeurIPS 2019 | arXiv, VERIFIED | AB | absent | absent | learned link-up of limbs (sim) | n/a (locomotion) | n/a | modular policy | sim | (a) (b) (d) (e) | LOW |
| 20 | Nouyan et al., IEEE TEC 13(4) 2009 | Crossref, Sheffield PDF, VERIFIED | FT | engineered chains | absent (one prey) | engineered self-assembly (evolved motor skills) | prey unknown | local simple signals | decentralised | 12 s-bots | not learned; (b) | LOW |
| 21 | Swarmanoid, IEEE RAM 20(4) 2013 | Crossref, IRIDIA TR, VERIFIED | FT (TR) | engineered | engineered | engineered foot-hand-bot assembly | shelves unknown | range-and-bearing, LEDs | decentralised | hardware + ARGoS | not learned | LOW |
| 22 | SMORES-EP, Sci. Robot. 3(23) 2018 | Crossref, arXiv PDF, VERIFIED | FT | engineered | engineered (synthesised) | engineered reconfiguration of one robot | objects unknown | central computer, WiFi | centralised | 3 hardware demos | not learned; one robot | LOW |
| 23 | HARP, arXiv 2609.28887 (preprint) | arXiv, VERIFIED | FT | engineered scouts | engineered DP planner | engineered physical assembly for transport | targets given | not modelled | planner-driven | field tests | not learned | LOW |
| 24 | Marsupial SubT (De Petris SSRR 2022; Zacharia RA-L 2025; CERBERUS 2022) | Crossref + arXiv AB | AB | engineered | n/a | engineered drone deployment | objects of interest | limited, map compression | onboard planner | hardware | not learned | LOW |
| 25 | Agraz Vallejo, AAMAS 2026 Doctoral Consortium | IFAAMAS PDF, VERIFIED | FT | absent | absent | learned chain control; dock/undock decision only proposed | n/a | n/a | n/a | sim | all | NONE (watch) |

## 3 Full records

### 3A Learned work covering one or two of the decisions

**R1. Bezerra, dos Santos, Park (learned dynamic coalitions)**
- Citation. Lucas C. D. Bezerra, Ataide M. G. dos Santos, Shinkyu Park, "Learning Policies for Dynamic Coalition Formation in Multi-Robot Task Allocation", IEEE Robotics and Automation Letters 10(9):9216-9223, 2025.
- Verification. Crossref, DOI 10.1109/LRA.2025.3592080; arXiv 2412.20397v3 PDF extracted locally (https://arxiv.org/abs/2412.20397). VERIFIED.
- Read. Full text (Secs. III-V).
- Exploration. Learned only implicitly inside the allocation action: "Robots can select task locations only if they are within its view range; if no tasks are within view range, all grid locations within communication range are available for action selection." The evaluation asks "whether the learned policy enables robots to form effective coalitions for task execution while efficiently locating tasks." Obstacles are an observation channel.
- Allocation. Learned (MAPPO, U-Net actor, parameter sharing): "a robot's action ... is defined as the location of its next task"; task revision is learned.
- Team composition. Learned, logical: tasks have levels equal to the robots required, coalitions emerge from co-selection helped by shared intention maps. No coupling and no formation cost: "Once the coalition requirement is met, we assume that the robots can complete each task within a single time step."
- Tasks. Discovered locally: "a new task can appear in any unoccupied cell with probability p"; robots identify tasks only within their sensor range.
- Communication. Range-limited: robots "communicate with others within a communication range of R_comm cells" (intention maps shared with neighbours). Per the arXiv HTML, defaults are view range 5 and communication range 8 on a 20x20 grid.
- Execution. Decentralised (CTDE); homogeneous team in the base setting.
- Evidence. Simulation only (GyMRTA on EPyMARL), 10 robots by default, scaling tests up to 1000 robots (HTML); physical experiments named future work.
- Fails. (c) not physical, no cost; (a) only implicit search, not exploration of an unknown map.
- Threat. MEDIUM. The clearest learned "search + allocation + coalition formation under limited communication with locally discovered tasks". It forbids any version of the sentence that says "coalition" or "team formation" instead of "physically dock or split".

**R2. Liu, Sivakumar, Omidshafiei, Amato, How (learned macro-action search and rescue)**
- Citation. Miao Liu, Kavinayan Sivakumar, Shayegan Omidshafiei, Christopher Amato, Jonathan P. How, "Learning for multi-robot cooperation in partially observable stochastic environments with macro-actions", 2017 IEEE/RSJ IROS, pp. 1853-1860, 2017.
- Verification. Crossref, DOI 10.1109/IROS.2017.8206001; arXiv 1707.07399v2 PDF extracted locally. VERIFIED.
- Read. Full text (Sec. V and hardware).
- Exploration. Learned, over KNOWN sites: "Robots must decide how to explore the environment and how to prioritize rescue operations for the various victims discovered"; "While the locations of the sites are known, the number of victims and their health at each site is unknown to the robots." Macro-actions: Go to Muster, Pick up Victim (UGV only), Go to Site i.
- Allocation. Learned transport: UGVs "can search the space or retrieve victims and deliver them to the muster site"; "One victim at a time may be transported by a UGV".
- Team composition. Absent (1 UAV + 3 UGVs, no joint tasks).
- Tasks. Discovered (victim count and health unknown).
- Communication. Range-limited and lossy: "a UGV can communicate its observation with any other UGV within 3 grid spaces"; the UAV "with any UGV within 6 grid spaces"; "a .05 probability of failing to occur even when robots are in range".
- Execution. Decentralised macro-controllers learned by iSEM, "to learn polices using only trajectory data containing observations, MAs, and rewards".
- Evidence. Simulation (20x10 grid, 5 victim sites, 6 victims) and hardware: DJI F330 quadrotor with Jetson TX1, Duckiebot UGVs "with onboard Raspberry Pi 2".
- Fails. (c); (a) is search over known sites, not exploration of an unknown map.
- Threat. MEDIUM for wording. A 2017 learned decentralised policy already chose where to search and which discovered victims to carry home under range-limited lossy communication, on Raspberry Pi robots.

**R3. NCADRL4TEA**
- Citation. Xingyu He, Xiankai Li, Guisong Yang, Shi Chang, Jiehan Zhou, "A Network Connectivity-Aware Reinforcement Learning Method for Task Exploration and Allocation", IEEE Transactions on Network and Service Management 22(2):1160-1173, 2025.
- Verification. Crossref, DOI 10.1109/TNSM.2024.3514894; abstract from OpenAlex. Closed access, no preprint found. VERIFIED (metadata + abstract).
- Read. Abstract.
- Exploration. Learned: "a leaving policy to guide global task exploration among regions".
- Allocation. Learned with an embedded optimiser: "a stay policy to guide local task allocation within each region", containing "a network connectivity-aware task allocation optimization model".
- Team composition. Not stated (agents in a region cooperate over multi-hop links).
- Tasks. "environments with unknown task distributions".
- Communication. "multi-hop intermittent network connectivity".
- Execution. "limited scale self-organized multi-agent system".
- Evidence. "experimental results" (setting not stated in the abstract).
- Fails. (c), as far as the abstract states.
- Threat. LOW-MEDIUM. Forbids "first to learn exploration and allocation together under limited communication".

**R4. HIG-SAR**
- Citation. Yiming Luo, Tao Yang, "HIG-SAR: A Hierarchical Information-Guided MARL Framework for Multi-UAV Search and Rescue in Unknown Environments", 2026 7th International Seminar on Artificial Intelligence, Networking and Information Technology (AINIT), pp. 391-396, 2026.
- Verification. Crossref, DOI 10.1109/AINIT70033.2026.11557759; abstract from OpenAlex. VERIFIED (metadata + abstract); IEEE full text not fetched.
- Read. Abstract.
- Exploration. Learned: "a high-level policy selects between exploration candidate nodes and detected rescue targets" (MAPPO, CTDE).
- Allocation. Learned: "a dynamic heterogeneous graph policy performs relation-aware task selection over UAVs, detected targets, and candidate nodes".
- Team composition. Absent.
- Tasks. Discovered ("discover sparse targets").
- Communication. Not stated.
- Execution. Decentralised execution (CTDE).
- Evidence. "simulated multi-UAV SAR scenarios".
- Fails. (c); (e) unknown.
- Threat. LOW. Its motivation ("Existing methods usually focus on either coverage-oriented search or task allocation with known target locations") shows the learned explore+allocate pair is an established problem.

**R5. Zhu et al. (role selection)**
- Citation. Lina Zhu, Jiyu Cheng, Hao Zhang, Zhichao Cui, Wei Zhang, Yuehu Liu, "Autonomous and Adaptive Role Selection for Multi-Robot Collaborative Area Search Based on Deep Reinforcement Learning", IEEE Transactions on Automation Science and Engineering 22:16728-16740, 2025.
- Verification. Crossref, DOI 10.1109/TASE.2025.3579736; arXiv 2312.01747 HTML. VERIFIED.
- Read. Full text.
- Exploration. Learned role only; the explore target is a rule: "move towards the nearest frontier cell within its field of view (FOV)". Motion is learned (hierarchical MAPPO).
- Allocation. Learned explore/cover role; the covered target is a rule: "the robot is expected to move toward the nearest target cell".
- Team composition. Absent (homogeneous robots).
- Tasks. Discovered: "Only the area that has been explored allows the robot to locate the targets randomly generated within it." A target is covered by one robot's visit, no carrying.
- Communication. "The field of the view is set to 4, and the communication radius is set to 10"; but the role input uses "a union of the historical explored area of all robots".
- Execution. CTDE, decentralised actors.
- Evidence. Gym grid simulation, 4, 8 and 15 robots; no hardware.
- Fails. (c); (b) only as a role.
- Threat. LOW.

**R6. DISPATCH / EG-MARL**
- Citation. Yao Liu, Sampad Mohanty, Elizabeth Ondula, Bhaskar Krishnamachari, "DISPATCH -- Decentralized Informed Spatial Planning and Assignment of Tasks for Cooperative Heterogeneous Agents", arXiv 2511.17915v4, 2025. PREPRINT ("submitted to the IEEE for possible publication").
- Verification. arXiv abs and HTML (https://arxiv.org/abs/2511.17915). VERIFIED (preprint).
- Read. Full text.
- Exploration. Encouraged only by reward: "Agents receive a time-decaying bonus when they newly discover a task within their sensing range." The policy outputs accelerations.
- Allocation. Learned implicitly; training is guided by a centralised Eisenberg-Gale assignment and "the Eisenberg-Gale program is never solved at runtime".
- Team composition. Absent: "We consider one-to-one assignments with no preemption".
- Tasks. "an undiscovered task becomes visible only when it enters an agent's sensing radius."
- Communication. "shares this information only with neighbors within a fixed communication radius"; "relay-based multi-hop propagation".
- Execution. Decentralised (EG-MARL); the online-optimisation variant "operates under full centralized communication".
- Evidence. MPE simulation (3-15 agents); a Webots proof of concept under centralised supervision.
- Fails. (c).
- Threat. LOW.

**R7. DA-HGNN**
- Citation. Lina Zhu, Jiyu Cheng, Yuehu Liu, Wei Zhang, "Dual-Attention Heterogeneous GNN for Multi-robot Collaborative Area Search via Deep Reinforcement Learning", arXiv 2601.03686v1, 2026. PREPRINT.
- Verification. arXiv API and HTML. VERIFIED (preprint).
- Read. Full text.
- Exploration. Learned as part of one goal choice: "A global policy selects a long-term goal for each robot from a set of candidate goals" (frontiers and target nodes; affinity + Sinkhorn).
- Allocation. Learned in the same goal choice.
- Team composition. Absent; robots homogeneous ("heterogeneous" refers to graph node types).
- Tasks. Discovered.
- Communication. "Considering the scene with reliable communication, the centralized decision-making policy is adopted."
- Execution. Centralised.
- Evidence. iGibson simulation, 3-5 robots.
- Fails. (c), (e).
- Threat. LOW.

**R8. IAOM**
- Citation. Qingyang Long, Liping Liang, "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for Dynamic Multi-Robot Cooperative Task Allocation", IEEE Robotics and Automation Letters 11(8):9120-9127, 2026.
- Verification. Crossref, DOI 10.1109/LRA.2026.3703220; abstract from OpenAlex (closed access, no preprint). Metadata + abstract VERIFIED; full text UNVERIFIED.
- Read. Abstract.
- Exploration. Not stated (missions are "multi-stage scout-rescue"; each robot carries a "role" in its intention vector).
- Allocation. Learned: "A GAT-PPO policy is learned on this graph ... so that allocation, coalition formation, and congestion handling are optimized within a single framework."
- Team composition. Learned coalitions, logical (co-assignment); nothing physical stated.
- Tasks. "unknown and evolving task demands".
- Communication. Not stated.
- Execution. Not stated.
- Evidence. "grid based urban rescue benchmarks"; up to about 20 % shorter makespan.
- Fails. (c-physical); (a), (e) not shown.
- Threat. LOW-MEDIUM; cannot be closed without the full text.

**R9. Teamformer**
- Citation. Noah Boehme, Geoffrey Hollinger, "Teamformer: Scalable Heterogeneous Multi-Robot Team Formation", 2026 IEEE ICRA, pp. 495-502, 2026.
- Verification. Crossref, DOI 10.1109/ICRA57385.2026.11696548. OpenAlex now marks it "hybrid" open access, but IEEE Xplore answered HTTP 418 to automated access, so the paper text was NOT read. Released code read: https://github.com/njayboehme/Teamformer (README cites the ICRA 2026 paper).
- Read. Abstract + code (Environment/TF_environment.py, Environment/Team.py, train_config.yaml, test_config.yaml).
- Exploration. Absent: code comment "the target information does not change throughout the episode, only on a reset"; targets and requirements are global observations.
- Allocation. Engineered: when the learned action equals the current capabilities the code runs "# Do planner" and `self.allocate_task(cur_team)` (TaskAllocator with a TSP target order).
- Team composition. Learned (PPO), logical: `take_action` documents "@param action - The new caps the team should have"; "Join Action" and "Split Action" branches; teams are ordered chains with one position; join may first move toward the partner, then is instantaneous; released configs `join_radius: 0`, `sensing_radius: 1`.
- Tasks. Known (optional dynamic targets, off in test_config.yaml, are visible to all).
- Communication. Teams observe other teams only within `sensing_radius`; no message model.
- Execution. Decentralised per-team policy ("a scalable, decentralized transformer policy").
- Evidence. Simulation (released config 10x10, 4 agents, 4 targets) and Robotarium hardware "up to 20 heterogeneous robots" (abstract).
- Fails. (a), (b) engineered, (c) not physical and free, (d), (e).
- Threat. LOW for the sentence; HIGH for "first learned decentralised split/merge".

**R10. CATMiP**
- Citation. Milad Farjadnasab, Shahin Sirouspour, "Cooperative and Asynchronous Transformer-Based Mission Planning for heterogeneous teams of mobile robots", Robotics and Autonomous Systems 194, 105131, 2025.
- Verification. Crossref, DOI 10.1016/j.robot.2025.105131; arXiv 2410.06372v3 PDF (the published RAS version) extracted locally. VERIFIED.
- Read. Full text.
- Exploration. Learned macro-actions (goal cells).
- Allocation. Absent as a multi-task decision: "the objective is for a rescuer type robot to reach a target with an initially unknown location".
- Team composition. Fixed classes (explorers, rescuers).
- Tasks. Discovered (one target).
- Communication. At execution "Pr(E_ij) = e^{-d_ij^2/sigma^2} (8)"; but "During our centralized training process, all robots are assumed to be always connected and having access to the same shared map."
- Execution. Distributed over time-varying communication neighbourhoods.
- Evidence. 2D grid-world simulation; physical robots future work.
- Fails. (b), (c).
- Threat. LOW.

**R11. Fluid-Agent Reinforcement Learning**
- Citation. Shishir Sharma, Doina Precup, Theodore J. Perkins, "Fluid-Agent Reinforcement Learning", Proceedings of the 25th International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2026).
- Verification. Crossref, DOI 10.65109/TAXB8518 (no pages in Crossref); arXiv 2602.14559 HTML. VERIFIED.
- Read. Full text.
- Exploration. Absent: LBF is run in "the fully observed setting".
- Allocation. Implicit (which food), learned.
- Team composition. Learned team size by spawning (no merge or death); PuddleBridge stacking happens when an agent moves into an occupied puddle cell ("the cell is then a 2-stack"); spawning has a team cost, stacking none.
- Tasks. Known.
- Communication. None.
- Execution. CTDE, agents "completely independent during execution".
- Evidence. Grid toys (Predator-Prey, LBF, PuddleBridge); IQL, VDN, PPO, MAPPO.
- Fails. (a), (d), (e); (c) spawn-only and abstract.
- Threat. LOW; forbids "first to learn changes in the number of decision makers".

**R12. Partially observable cooperative Level-Based Foraging (benchmarked MARL)**
- Citation. Georgios Papoudakis, Filippos Christianos, Lukas Schaefer, Stefano V. Albrecht, "Benchmarking Multi-Agent Deep Reinforcement Learning Algorithms in Cooperative Tasks", NeurIPS 2021 Datasets and Benchmarks Track (arXiv 2006.07869v4 comment). Environment: https://github.com/semitable/lb-foraging (README).
- Verification. arXiv API + PDF extracted locally; README fetched. VERIFIED.
- Read. Environment and results sections; README.
- Exploration. Implicit under partial observability: task names may carry "-2s", "a partially observable task with visibility radius of two fields".
- Allocation. Implicit (which food to approach).
- Team composition. Implicit co-location coalitions: "a group of one or more agents can collect an item if the sum of their levels is greater or equal to the item's level"; "-c" forces cooperation. No persistent coupling, no transport (food is collected in place).
- Tasks. Food beyond the sight radius is unseen.
- Communication. None.
- Execution. Decentralised learned policies (IL and CTDE algorithms), e.g. task 8x8-2p-2f-2s-c.
- Evidence. Toy grids (8x8 to 10x10, 2-3 agents).
- Fails. (c) not physical or persistent; no transport.
- Threat. MEDIUM for wording: generic MARL already "learns search, item choice and coalition formation under partial observability without communication" in toy form.

**R13. GARL (learned release of UAVs from UGV carriers)**
- Citation. Yu Wang, Jingfei Wu, Xingyuan Hua, Chi Harold Liu, Guozheng Li, Jianxin Zhao, Ye Yuan, Guoren Wang, "Air-Ground Spatial Crowdsourcing with UAV Carriers by Geometric Graph Convolutional Multi-Agent Deep Reinforcement Learning", 2023 IEEE 39th ICDE, pp. 1790-1802, 2023.
- Verification. Crossref, DOI 10.1109/ICDE55515.2023.00140; author PDF (https://guozhengli2021.github.io/homepage/assets/pdf/2023-UGVUAV-ICDE.pdf) extracted locally. VERIFIED.
- Read. Full text (problem and method sections).
- Exploration. Absent (sensors are pre-deployed).
- Allocation. Learned routing over road stops (IPPO-based).
- Team composition. Learned physical split: UGVs decide "next and when to release the UAVs to fly over the workzone to collect data from a variety of deployed sensors"; "The released UAVs will return to the designated UGV ... after t_rls timeslots".
- Tasks. Known sensors.
- Communication. Learned message passing ("E-Comm"); local observation range l.
- Execution. Decentralised.
- Evidence. Simulation on campus maps.
- Fails. (a), (d).
- Threat. LOW; forbids "first learned physical deploy/split decision". Related, not re-opened: HADRL-VCS, Q. Zhao et al., IEEE TMC 25(10):17406-17423, 2026, DOI 10.1109/TMC.2026.3693470 (Crossref metadata VERIFIED; content per earlier note).

**R14. Gross and Dorigo (evolved self-assembly for transport)**
- Citation. Roderich Gross, Marco Dorigo, "Evolution of Solitary and Group Transport Behaviors for Autonomous Robots Capable of Self-Assembling", Adaptive Behavior 16(5):285-305, 2008.
- Verification. Crossref, DOI 10.1177/1059712308090537; abstract from the IRIDIA supplementary page (https://iridia.ulb.ac.be/supp/IridiaSupp2007-007/index.html). Full text not obtained (EPFL copy returned HTTP 429). VERIFIED (abstract).
- Read. Abstract and supplementary page.
- Exploration. Not described.
- Allocation. Absent (one prey).
- Team composition. Evolved: "We use artificial evolution to produce solitary transport and group transport behaviors"; "The best group transport behaviors yielded by half of the evolutions let the robots organize into self-assembled structures."
- Tasks. Not described.
- Communication. None ("robots, even though not aware of each other").
- Execution. Decentralised neural controllers.
- Evidence. Simulation (heavy prey of 1250 g moved by 5 robots).
- Fails. (a), (b), (d).
- Threat. LOW; forbids "first learned decision to physically self-assemble".

**R15. Pathak et al. (learned self-assembling morphologies)**
- Citation. Deepak Pathak, Chris Lu, Trevor Darrell, Phillip Isola, Alexei A. Efros, "Learning to Control Self-Assembling Morphologies: A Study of Generalization via Modularity", NeurIPS 2019 (arXiv 1902.05546 comment).
- Verification. arXiv API. VERIFIED (abstract).
- Read. Abstract.
- Exploration. Absent. Allocation. Absent.
- Team composition. Learned in simulation: "Limbs may choose to link up to form collectives"; linking forms "a new single agent".
- Tasks. n/a (locomotion and standing).
- Communication. n/a. Execution. Modular policy matching the morphology.
- Evidence. Simulation.
- Fails. (a), (b), (d), (e).
- Threat. LOW; same phrase as R14.

**R16. DynaHMRC**
- Citation. Wenhao Yu, Yu'ang Xie, Yifan Duan, Jie Peng, Guanting Ye, Ka-Veng Yuen, Yanyong Zhang, Jianmin Ji, "DynaHMRC: Decentralized Heterogeneous Multi-Robot Collaboration for Dynamic Tasks with Large Language Models", IEEE Transactions on Robotics, pp. 1-20 (early access), 2026.
- Verification. Crossref, DOI 10.1109/TRO.2026.3740789; arXiv 2606.14882 HTML extracted locally. VERIFIED.
- Read. Full text.
- Exploration. LLM-decided: "robots must also explore the unknown environment to locate target objects"; "the robot first selects a navigation target from the scene graph"; A* for motion.
- Allocation. Prompted LLM stages (self-description, bidding, leader election by voting); the trained model is Qwen3-4B fine-tuned on 30,390 step-wise samples (supervised, not RL).
- Team composition. Imposed: "Addition of new collaborators (ANC)" and "Removal of existing collaborators (REC)" are benchmark perturbations.
- Tasks. Object locations unknown; "newly discovered objects" enter the scene graph.
- Communication. "periodic group discussion introduces only O(n) communication every Delta t steps"; limited bandwidth and intermittent cloud connectivity appear only as motivation, no range limit is modelled.
- Execution. Decentralised LLM agents; deployment table: local Qwen3-4B on an RTX 5060 Ti host PC (4.2 s) or a Jetson AGX Orin (12.4 s), and "GPT-4o API calls ... in the real-world system".
- Evidence. BestMan simulation (six team configurations) and real robots ("three robots collaborate in exploration and transportation tasks").
- Fails. (a), (b) not RL-learned; (c); (e).
- Threat. LOW.

### 3B Systems that decide all three, but by planning, language models or hand-designed rules

**R17. Omidshafiei, Agha-mohammadi, Amato, How (package delivery with joint pickup)**
- Citation. Shayegan Omidshafiei, Ali-akbar Agha-mohammadi, Christopher Amato, Jonathan P. How, "Decentralized control of Partially Observable Markov Decision Processes using belief space macro-actions", 2015 IEEE ICRA, pp. 5962-5969, 2015. Journal version: S. Omidshafiei, A.-A. Agha-Mohammadi, C. Amato, S.-Y. Liu, J. P. How, J. Vian, "Decentralized control of multi-robot partially observable Markov decision processes using belief space macro-actions", IJRR 36(2):231-258, 2017.
- Verification. Crossref, DOIs 10.1109/ICRA.2015.7140035 and 10.1177/0278364917692864; arXiv 1502.06030v1 PDF extracted locally (ICRA version). ICRA VERIFIED; IJRR metadata only.
- Read. Full text of the ICRA version (Sec. V).
- Exploration. Search among KNOWN bases (macro-action "Go to base Base_j").
- Allocation. Decided by the policy (which package, destination, hand-off to the truck at the rendezvous).
- Team composition. Decided by the policy, physical but transient: "large packages require cooperative pickup by two air vehicles"; macro-actions "Joint pick up package" and "Joint go to delivery destination" ("robots involved: 2 air robots").
- Tasks. Revealed on site: "a stochastic generative model is used for allocating packages to bases"; size and destination are observable only at the base.
- Communication. Only a co-location variable, "observable by robots at any base or at the rendezvous location", that signals "another robot is at the same milestone".
- Execution. Decentralised discrete policy controllers found by "MMCS" (masked Monte Carlo policy search over sampled policies in simulation); the authors call it "the decentralized planner".
- Evidence. Simulation (two quadrotors, one truck).
- Fails. Not learned in the RL sense; (a) known bases; (c) transient joint carry, not persistent docking.
- Threat. MEDIUM. Since 2015 one decentralised policy from simulation-based search decides where to look, what to carry and when two robots must carry together, with tasks revealed only on site and near-zero communication.

**R18. Amato, Konidaris, Cruz, Maynor, How, Kaelbling (warehouse)**
- Citation. Christopher Amato, George Konidaris, Gabriel Cruz, Christopher A. Maynor, Jonathan P. How, Leslie P. Kaelbling, "Planning for decentralized control of multiple robots under uncertainty", 2015 IEEE ICRA, pp. 1241-1248, 2015. Follow-up: C. Amato, G. Konidaris, A. S. Anders, G. Cruz, J. P. How, L. P. Kaelbling, "Policy search for multi-robot coordination under uncertainty", IJRR 35(14):1760-1778, 2016.
- Verification. Crossref, DOIs 10.1109/ICRA.2015.7139350 and 10.1177/0278364916679611; arXiv 1402.2871v1 PDF extracted locally; IJRR abstract from OpenAlex. VERIFIED.
- Read. ICRA full text; IJRR abstract.
- Exploration. Known depots: robots "can navigate to known depot locations (rooms) to retrieve boxes".
- Allocation. Planned.
- Team composition. Planned joint move: "The larger boxes require two robots to move".
- Tasks. "While the locations of the depots are known, the contents (the number and type of boxes) are unknown."
- Communication. Signal macro-actions observable by robots "within approximately a meter".
- Execution. Decentralised; "The solution for these problems is generated offline" by "option-based MBDP algorithm initialized with a hand coded heuristic policy". IJRR 2016: "A new MacDec-POMDP planning algorithm ... searches over policies represented as finite-state controllers".
- Evidence. iRobot Create hardware (3 robots); IJRR on a bartending domain.
- Fails. Not learned; (a); (c) transient.
- Threat. LOW-MEDIUM.

**R19. Proactive collaboration via autonomous interaction**
- Citation. Peiyan Li, Shuyuan Zhang, Wenju Yang, Yitong Hu, Yuhang Wang, Dunzheng Wang, Hang Li, Di Guo, Huaping Liu, "Proactive collaboration via autonomous interaction", Nature Communications 17, Article 6306, 2026.
- Verification. Crossref, DOI 10.1038/s41467-026-72797-8; open-access article HTML extracted locally. VERIFIED.
- Read. Full text (Methods, setup).
- Exploration. LLM-decided: the team acts "to explore, identify misplaced objects, infer their correct goal locations, and physically relocate them".
- Allocation. LLM negotiation (multi-round discussion).
- Team composition. Decided by the working team (Recruit/Release), logical with physical entry: "robots from the pool must physically enter the active workspace through a designated entrance".
- Tasks. "the robot team resolves a mixture of these tasks without prior knowledge of their type or number".
- Communication. "cross-robot coordination is implemented via a TCP-based centralized scheme over a fixed-IP LAN".
- Execution. Prompted LLM: "we utilize the gpt-4o-mini-2024-07-18 model ... at OpenAI API official default values"; only perception is trained ("a fine-tuned YOLOv8 model").
- Evidence. Real robots (LIMO, Go2, AlienGo, Stretch, Create3) and DynaTeamTHOR simulation.
- Fails. Nothing learned in the decisions; (c) not coupling; (e).
- Threat. MEDIUM for wording: all three are already DECIDED together with unknown tasks on hardware.

**R20. Nouyan, Gross, Bonani, Mondada, Dorigo (s-bots)**
- Citation. Shervin Nouyan, Roderich Gross, Michael Bonani, Francesco Mondada, Marco Dorigo, "Teamwork in Self-Organized Robot Colonies", IEEE Transactions on Evolutionary Computation 13(4):695-711, 2009.
- Verification. Crossref, DOI 10.1109/TEVC.2008.2011746; full text from https://sheffield.ac.uk/media/22891/download extracted locally. VERIFIED.
- Read. Full text.
- Exploration. Engineered: "path formation requires robots to explore the environment and form a path in between the nest and the prey" (chain join/leave probabilities).
- Allocation. Absent (one prey).
- Team composition. Physical, engineered decision: robots "self-assemble into physically connected pulling structures"; transitions follow a hand-designed behaviour-based finite-state machine; only the Assemble and Transport Blind networks' weights "have been synthesized by an evolutionary algorithm".
- Tasks. "no robot has any (explicit) knowledge about the environment beyond its perceptual range".
- Communication. "unreliable and limited to a small set of simple signals that are locally broadcast".
- Execution. Decentralised, identical robots.
- Evidence. Hardware, up to 12 s-bots.
- Fails. Decisions not learned; (b).
- Threat. LOW.

**R21. Swarmanoid search and retrieval**
- Citation. Marco Dorigo, Dario Floreano, Luca Maria Gambardella, Francesco Mondada, Stefano Nolfi, Tarek Baaboura, Mauro Birattari, Michael Bonani, Manuele Brambilla, Arne Brutschy, et al., "Swarmanoid: A Novel Concept for the Study of Heterogeneous Robotic Swarms", IEEE Robotics & Automation Magazine 20(4):60-71, 2013.
- Verification. Crossref, DOI 10.1109/MRA.2013.2252996; technical report TR/IRIDIA/2011-014 (https://iridia.ulb.ac.be/IridiaTrSeries/link/IridiaTr2011-014.pdf) extracted locally. VERIFIED (report version of the paper).
- Read. "Search and Retrieval" sections.
- Exploration. Engineered: "Eye-bots collectively explore the environment and search for the target location"; foot-bot chains extend the network.
- Allocation. Engineered; the demo integrated abilities "ranging from task allocation to collective search, from self-assembly to cooperative transport"; one shelf and one book.
- Team composition. Physical, engineered: foot-bots assemble with a hand-bot into a "foot-hand-bot" that later "disassembles".
- Tasks. The swarm "must first find the shelves containing relevant objects"; demo with "no a priori knowledge".
- Communication. Range-and-bearing IR/radio and LED signals.
- Execution. Decentralised behaviours.
- Evidence. Hardware (eye-bots, foot-bots, hand-bots) and ARGoS.
- Fails. Nothing learned.
- Threat. LOW.

**R22. SMORES-EP perception-driven autonomy**
- Citation. Jonathan Daudelin, Gangyuan Jing, Tarik Tosun, Mark Yim, Hadas Kress-Gazit, Mark Campbell, "An integrated system for perception-driven autonomy with modular robots", Science Robotics 3(23):eaat4983, 2018.
- Verification. Crossref, DOI 10.1126/scirobotics.aat4983; arXiv 1709.05435v2 PDF extracted locally. VERIFIED.
- Read. Full text.
- Exploration. Engineered: "a modular robot autonomously explores an unknown environment, decides when and how to reconfigure".
- Allocation. Engineered: in Demonstration I "the robot must find, retrieve, and deliver all pink- and green-colored metal garbage to a designated drop-off zone".
- Team composition. Physical reconfiguration of ONE robot, from a controller synthesised with LTLMoP; environment characterisation by "a discrete classifier" whose "classification function must be defined by the user".
- Tasks. Objects in an a priori unknown environment.
- Communication. "controlled by a central computer ... that sends WiFi commands".
- Execution. Centralised.
- Evidence. Three hardware demonstrations.
- Fails. Nothing learned; no independent units.
- Threat. LOW; closest engineered precedent of the MASCOT mission shape.

**R23. HARP (Fly, Drive, Reconfigure)**
- Citation. Li-Yu Lo, Yanbaihui Liu, Chengchuan Shu, Tyler Harris, Jonathan Ryan, Boyuan Chen, "Fly, Drive, Reconfigure: A Modular Reconfigurable Aerial-Ground Platform for Field Operations", arXiv 2609.28887v1, 2026. PREPRINT.
- Verification. arXiv API + PDF extracted locally. VERIFIED (preprint).
- Read. Full text (method, experiments).
- Exploration. Engineered: "Scouts map the environment and inform an energy-aware planner".
- Allocation. Engineered dynamic-programming planner ("DP planner") with modality-labelled paths.
- Team composition. Physical, engineered: modules "autonomously assemble into a cooperative ground vehicle for energy-efficient payload transport" (electromagnetic locks).
- Tasks. Sampling targets given.
- Communication. Not modelled as a constraint.
- Execution. Planner-driven autonomy stack.
- Evidence. Field experiments and module deployment tests on the Greenland Ice Sheet.
- Fails. Nothing learned; (d) not shown.
- Threat. LOW; newest engineered statement that teams can adapt "how their physical capabilities are composed during a mission".

**R24. Marsupial deployment in subterranean exploration (group record)**
- Citation. (i) Paolo De Petris, Shehryar Khattak, Mihir Dharmadhikari, Gabriel Waibel, Huan Nguyen, Markus Montenegro, Nikhil Khedekar, Kostas Alexis, Marco Hutter, "Marsupial Walking-and-Flying Robotic Deployment for Collaborative Exploration of Unknown Environments", IEEE SSRR 2022, pp. 188-194. (ii) Angelos Zacharia, Mihir Dharmadhikari, Kostas Alexis, "Collaborative Exploration With a Marsupial Ground-Aerial Robot Team Through Task-Driven Map Compression", IEEE RA-L 10(11):11148-11155, 2025. (iii) Marco Tranzatto et al., "CERBERUS in the DARPA Subterranean Challenge", Science Robotics 7(66):eabp9742, 2022. (iv) Muhammad Fadhil Ginting, Kyohei Otsu, Mykel J. Kochenderfer, Ali-akbar Agha-mohammadi, "Capability-aware Task Allocation and Team Formation Analysis for Cooperative Exploration of Complex Environments", arXiv 2411.00400, 2024 (PREPRINT).
- Verification. Crossref DOIs 10.1109/SSRR56537.2022.10018768, 10.1109/LRA.2025.3609040, 10.1126/scirobotics.abp9742; arXiv abstracts 2205.05477, 2509.07655, 2207.04914 (CERBERUS technical overview), 2411.00400. VERIFIED (abstracts).
- Read. Abstracts.
- Exploration. Engineered exploration planners.
- Allocation. n/a (artifact detection, no carrying).
- Team composition. Engineered deployment (physical split): "a tailored graph search onboard the legged robot allows it to identify where and when the ferried aerial platform should be deployed" (i); deploy "in areas where its expected gain significantly exceeds that of the ground robot" (ii); (iv) an MDP deployment policy compared with the human operator strategy in the SubT final.
- Tasks. Objects of interest found during exploration.
- Communication. Limited ("limited communication" with map compression in (ii); "denied communications" in (iii)).
- Execution. Onboard planners.
- Evidence. Hardware.
- Fails. Nothing learned.
- Threat. LOW. Search evidence: arXiv `ti:marsupial AND (abs:learning OR abs:reinforcement)` returned 0 records.

**R25. DEXTER-LLM**
- Citation. Yuxiao Zhu, Junfeng Chen, Xintong Zhang, Meng Guo, Zhongkui Li, "DEXTER-LLM: Dynamic and Explainable Coordination of Multi-Robot Systems in Unknown Environments via Large Language Models", 2025 IEEE/RSJ IROS, pp. 10182-10189, 2025.
- Verification. Crossref, DOI 10.1109/IROS60139.2025.11247301; arXiv 2508.14387 PDF extracted locally. VERIFIED.
- Read. Full text.
- Exploration. A generated subtask ("Fully explore the area. After inspection, ...").
- Allocation. "branch-and-bound (BnB) search with mixed integer optimization" over LLM-generated subtasks.
- Team composition. Absent.
- Tasks. Task types such as "suppression, rescue" "are unknown"; "New types of tasks detected" trigger updates.
- Communication. Updates run "in a centralized manner"; communication constraints and hardware named future work.
- Execution. Centralised; LLMs prompted (DeepSeek-V3, GPT-4o, Qwen-2.5-max).
- Evidence. Simulation.
- Fails. (a), (b) not learned; (c); (e).
- Threat. LOW.

**R26. Ravanbakhsh, Moradi (LG-HRL), November 2026**
- Citation. Sepideh Ravanbakhsh, Hamidreza Moradi, "Cognitive Multi-Agent Search and Rescue: Language-Grounded Hierarchical Reinforcement Learning for Collaborative Robotics", arXiv 2611.13161v1, 9 Nov 2026. PREPRINT.
- Verification. arXiv abs page + PDF extracted locally. VERIFIED (preprint).
- Read. Full text (framework, limitations).
- Exploration. Team macro-strategies such as "reconnaissance, victim search, or hazard avoidance" chosen by a high-level "semantic policy".
- Allocation. "Each agent executes a low-level sub-policy optimized through reinforcement learning"; agents "dynamically adjust their roles, allocate tasks cooperatively".
- Team composition. Absent (UAV + UGV team, roles only).
- Tasks. Victims in a partially observable disaster grid.
- Communication. "Agents continuously publish local observations ... to the workspace"; "communication constraints remains an important direction for future work".
- Execution. Shared cognitive workspace.
- Evidence. Simulation only.
- Fails. (c), (e).
- Threat. LOW.

### 3C Watch item and near-misses

**R27. Agraz Vallejo (AAMAS 2026 Doctoral Consortium)**
- Citation. Manuel Agraz Vallejo, "Learning to Control Reconfigurable Multiagent Systems: Doctoral Consortium", Proc. AAMAS 2026, pp. 4017-4019, DOI 10.65109/UPSM9650.
- Verification. IFAAMAS PDF (https://www.ifaamas.org/Proceedings/aamas2026/pdfs/UPSM9650.pdf) extracted locally. VERIFIED.
- Read. Full text.
- Exploration. Absent. Allocation. Absent.
- Team composition. PPO-trained graph controllers for salp-inspired chains whose units are "capable of docking and undocking together to form composite agents with new capabilities"; proposed next step: "focus on the higher-level decision-making of when to dock/undock, and which chain configuration to select based on the task" (target enclosure, multi-agent RL). Advisor: Kagan Tumer (AADI Lab, Oregon State).
- Tasks. n/a. Communication. n/a. Execution. n/a.
- Evidence. Simulation (Salp Chain Locomotion Domain).
- Fails. All, today.
- Threat. NONE now; most explicit announced plan to learn dock/undock decisions.

**R28. Near-misses (one line each, all fields)**
- Inoue, Sakamoto, Kunii, "Dynamic Swarm Reconfiguration via Multi-Level Adaptive Cooperative Architecture for Multi-Robot Exploration", IEEE/SICE SII 2026, pp. 1413-1418, DOI 10.1109/SII64115.2026.11404579 | Verification Crossref + OpenAlex AB | Read abstract | Exploration engineered architecture | Allocation absent | Composition logical branching/integration, thresholds "Learning-based optimization" | Tasks none | Communication not limited yet (future work) | Execution System/Swarm agents | Evidence simulation | Fails (b), (c-physical), (d), (e) | Threat LOW.
- Kawashima, Ikejima, Takai, Miyaguchi, Kunii, "LLM-Guided Decentralized Exploration with Self-Organizing Robot Teams", AROB-ISBC 2026, pp. 923-927 (arXiv 2603.04762) | arXiv AB | abstract | Exploration LLM target choice | Allocation absent | Composition algorithmic logical teams | Tasks none | Communication local map merging | Execution decentralised | simulation, tens to hundreds of robots | Fails (a)-(c) learned, (d) | Threat NONE.
- Karam, Lin, Butler, Egerstedt, "Learning Altruistic Collaboration in Heterogeneous Multi-Team Systems", arXiv 2605.21723v2, 2026, PREPRINT | arXiv AB | abstract | Exploration absent | Allocation learned (GNN, CTDE) | Composition learned robot transfers between teams with "transfer costs" (logical) | Tasks fires known | Communication not stated | Execution decentralised | 15 physical robots | Fails (a), (c-physical), (d) | Threat LOW.
- Hu, Li, Zhang, "Multi-Drone-Truck Collaborative Delivery with En Route Operations: A Hierarchical MARL-Based Approach", ICRA 2025, pp. 12993-12999, DOI 10.1109/ICRA55743.2025.11128479 | OpenAlex AB | abstract | Exploration absent | Allocation engineered upper solver | Composition launch/retrieve scheduled by the upper solver (not learned) | Tasks known | Communication n/a | MARL path planning only | simulation | Fails (a)-(e) | Threat NONE.
- Huo, Zhang, Wang, Huang, Yan, "A Self-Learning Approach to Heterogeneous Multi-Robot Coalition Formation Under Uncertainty", IEEE T-ASE 22:3445-3457, DOI 10.1109/TASE.2024.3395283 | OpenAlex AB | abstract | Exploration absent | Allocation game-theoretic | Composition coalition formation game with belief updating (not a trained policy) | Tasks types incompletely known | Communication strongly connected topology | real-world experiment | Fails (a), (c) not learned/physical | Threat NONE.
- Yu, Zhang, Sun, "Multi-UAV Dynamic Task Assignment Based on Event-Triggered Graph Reinforcement Learning Under Weak Communication", IEEE T-ASE 22:19106-19121, 2025, DOI 10.1109/TASE.2025.3593125 | OpenAlex AB | abstract | Exploration absent | Allocation learned | Composition absent | Tasks dynamic | Communication weak | simulation | Fails (a), (c) | Threat NONE.
- Ren et al., "Scalable MARL for Cooperative Exploration with Dynamic Robot Populations via Graph-Based Information Aggregation", IROS 2025, pp. 14148-14155, DOI 10.1109/IROS60139.2025.11246080 | OpenAlex AB | abstract | Exploration learned | Allocation absent | Composition exogenous population changes | Habitat simulation | Fails (b), (c) | Threat NONE.
- Zhang, Yu, Mao, Periaswamy, Patton, Xia, "IADRL: Imitation Augmented Deep Reinforcement Learning Enabled UGV-UAV Coalition for Tasking in Complex Environments", IEEE Access 8:102335-102347, 2020, DOI 10.1109/ACCESS.2020.2997304 | Crossref + Semantic Scholar AB | abstract | Exploration absent | Allocation learned within a fixed UGV-UAV pair | Composition fixed coalition | Tasks not discovered | game-based simulation | Fails (a), (c) not decided, (d) | Threat NONE.
- Mondal, Russo, Humann, Dotterweich, Bhounsule, "Towards Reliable Aerial Ground Vehicle Collaboration: An Integrated Planning and Autonomy Framework for Field Deployment", arXiv 2607.07350, 2026, PREPRINT; and Mondal, Ramasamy, Bhounsule, "Deep Reinforcement Learning Enabled Persistent Surveillance with Energy-Aware UAV-UGV Systems for Disaster Management Applications", arXiv 2502.02666, 2025, PREPRINT (a Crossref supplementary record 10.1109/TIV.2026.3696943/mm4 suggests IEEE T-IV publication, not verified) | arXiv AB | abstracts | Exploration absent | Allocation learned visit sequence | Composition learned UAV-UGV recharging rendezvous (physical landing) over known areas of interest | Tasks known | field experiments (2607.07350) | Fails (a), (d) | Threat LOW; forbids "first learned decision of when robots physically meet".
- QUEST (Verma, Gupta, Schneider, NeurIPS 2026 poster, https://neurips.cc/virtual/2026/poster/148917), SMART (NeurIPS 2026 oral, https://neurips.cc/virtual/2026/oral/149875), BRIDGE (Shi, Tran, Liang, Mandal, Tran-Thanh, Du, ICLR 2026, https://iclr.cc/virtual/2026/poster/10007801), RescueBench (K. Wu et al., arXiv 2606.01848) | listing pages + search snippets; RescueBench arXiv AB | Exploration QUEST learned active search, RescueBench single-agent | Allocation none relevant | Composition BRIDGE abstract coalition games, SMART LLM-agent topology | Fails (c) for all, robotics absent for SMART/BRIDGE | Threat NONE. QUEST and SMART content UNVERIFIED beyond the listing snippets.
- PhySwarm (Jin et al., project page https://physwarm.github.io/) | project page | RL-PINN control of swarm density fields across separate missions (foraging, formation reconfiguration, role-adaptive SAR) | no team composition | Threat NONE.
- Yuhao Liu, Zhibin Chen, Xiaolei Wang, "Alleviating bus bunching via modular vehicles", Transportation Research Part B 189:103051, 2024, DOI 10.1016/j.trb.2024.103051 | Crossref metadata VERIFIED this session; content NOT re-opened (per the earlier note 07, which read the IDEAS/RePEc abstract: a customised DQN learns en-route split/merge "for each MAV") | Exploration absent | Allocation absent | Composition learned physical split/merge of modular buses on fixed routes | Tasks known | Communication n/a | Fails (a), (b), (d) | Threat LOW; forbids "first learned physical split/merge".

## 4 Facts in the earlier notes that were wrong or could not be verified

- C_citation_venue_sweep (Zhu et al. T-ASE 2025): "communication is not limited" is WRONG. The paper sets "the communication radius is set to 10" (FOV 4); the caveat is that the role input uses a merged map ("a union of the historical explored area of all robots"). Its claim "Code: https://github.com/linaug/Role_selection (stated in the abstract)" could NOT be verified: the arXiv v1 abstract has no code link (the IEEE abstract was not reachable).
- Caller summary "six works learn exploration and allocation together": needs qualification. Zhu et al. learn only an explore/cover role (frontier and target are nearest-cell rules). DISPATCH's policy outputs accelerations; allocation is implicit (EG-guided training) and exploration is only a discovery bonus; it is an unrefereed preprint. DynaHMRC's allocation is prompted bidding and voting; its trained model is supervised fine-tuning of an LLM, not RL. DA-HGNN is a centralised preprint with reliable communication. NCADRL4TEA embeds an optimisation model in its stay policy. HIG-SAR states no communication model. The list also omits Liu et al. IROS 2017, the oldest learned explore+carry under range-limited communication.
- 06/07 Teamformer: "Semantic Scholar and OpenAlex mark it CLOSED" is OUTDATED: on 2026-11-14 OpenAlex lists oa_status "hybrid" (oa_url doi.org); the PDF still could not be fetched (IEEE HTTP 418). The code-level facts (PPO; action = desired capabilities; split/join; TSP planner when the action keeps the composition; join_radius 0; sensing_radius 1; global fixed targets) were re-confirmed.
- 04 (CATMiP): "exact communication model (Eq. 8) ... not extracted" is now resolved: Pr(E_ij) = exp(-d_ij^2/sigma^2) at execution, while "During our centralized training process, all robots are assumed to be always connected".
- 04 (CATMiP) verdict "(a) must-include baseline" rests on CATMiP being the closest learned explorer; this survey finds Bezerra et al. (RA-L 2025) closer in decision structure (learned allocation + coalitions + implicit search under range-limited communication).
- missed_works R4 (SLEI3D): fourth author is "Bin Luo" in Crossref, not "Bing Luo"; venue is IEEE T-ASE vol. 23, pp. 2339-2360, 2026.
- A_learned_explore_and_allocate (Q2) lists Liu et al. IROS 2017 only as "pre-2018 historically relevant". UNDERSTATED: it learns search-site choice and victim transport under range-limited lossy radio with hardware (Raspberry Pi 2 ground robots) and belongs among the closest works.
- A note (DynaHMRC): correct that discussions are periodic with no range limit; add that limited bandwidth and intermittent connectivity appear only as motivation, and that deployment uses local Qwen3-4B on a host PC or Jetson plus GPT-4o API calls. A web-search snippet seen this session claimed DynaHMRC "explicitly considers limited bandwidth and intermittent connectivity" in its method; that is not supported by the text.
- 04 (Amato 2015): "robots see other robots if within (approximately) one meter" VERIFIED ("within approximately a meter").
- 07 (IAOM): bibliographic data VERIFIED again; full text still UNVERIFIED (closed, no preprint, no code).
- 07 (IM-RMARL, DMADDPG) and HADRL-VCS: not re-opened in this session; their status remains as in the earlier notes (abstract/snippet level).
- missed_works R1 (Fluid-Agent RL): VERIFIED; note that its LBF experiments are fully observed, so it has no exploration at all.
- Earlier WebFetch artefact this session: a fetch of the CATMiP arXiv PDF was mislabelled by the fetch tool as an unrelated physics paper; local pdftotext showed the correct RAS text. Treat any fetch-tool summary of a PDF as unverified unless the text was extracted locally.

## 5 Works the earlier notes missed

- Omidshafiei et al., ICRA 2015 and IJRR 2017 (R17): joint pickup of large packages by two quadrotors, packages revealed only at bases, co-location signal only, policy-search controller. The closest pre-2020 precedent for deciding search, allocation and (transient) physical cooperation together.
- Amato et al., IJRR 35(14) 2016, "Policy search for multi-robot coordination under uncertainty" (R18), the journal version of the planned MacDec-POMDP line.
- Nouyan et al., IEEE TEC 2009 (R20): engineered exploration by chains + physical self-assembly + group transport under local signals, 12 real s-bots.
- SMORES-EP, Science Robotics 2018 (R22): engineered find-retrieve-deliver with physical reconfiguration in an unknown environment.
- HARP, arXiv 2609.28887 (2026) (R23): engineered scouting + physical assembly for transport, field tests.
- De Petris et al. SSRR 2022 and CERBERUS Science Robotics 2022 (R24): engineered marsupial deployment in exploration (only Zacharia RA-L 2025 was in the earlier notes).
- Ravanbakhsh and Moradi, arXiv 2611.13161 (Nov 2026) (R26): language-grounded hierarchical RL for UAV-UGV search and rescue.
- Agraz Vallejo, AAMAS 2026 Doctoral Consortium (R27): announced learned dock/undock decisions for salp chains (watch).
- Gross and Dorigo, Adaptive Behavior 2008 (R14): evolved decision to self-assemble for group transport.
- Partially observable cooperative LBF tasks in Papoudakis et al. (NeurIPS 2021 D&B) (R12): LBF was in the earlier notes as a test bed, but not as a counterexample to "learned search + allocation + coalition" wording.
- Learned UAV-UGV recharging rendezvous: Mondal et al. arXiv 2502.02666 (2025) and 2607.07350 (2026) (R28).
- IADRL, IEEE Access 2020 (R28): learned UGV-UAV coalition behaviour (fixed pair).
- Hu, Li, Zhang ICRA 2025; Huo et al. T-ASE 2024/25; Yu, Zhang, Sun T-ASE 2025; Ren et al. IROS 2025 (R28): near-misses from the venue title sweep.
- QUEST and SMART (NeurIPS 2026), BRIDGE (ICLR 2026), RescueBench (2026), PhySwarm (R28): ML-venue near-misses.
- Under-characterised rather than missed: Bezerra, dos Santos, Park (RA-L 2025) appeared in the earlier notes only as a citation seed; its decision structure (R1) makes it the closest learned work.

## 6 Search log

Run on 2026-11-14 from this machine. "Relevant" means it combines at least two of the three decisions with learning, or all three by any method.

A. Crossref full-venue title downloads (filter container-title or ISSN, 2025-01-01 to 2026-12-31), then regex title screening (team terms AND (search terms OR decision terms)) and reading every screened title.
- ICRA 2025 (1610 records), ICRA 2026 (1882), IROS 2025 (1988), IROS 2026 (0, not yet in Crossref), RA-L (3807), T-RO (637), IJRR (231), T-ASE (3355). Strict three-theme title filter: 17 hits, none relevant. Loose filter: 370 titles read. Abstract checks: IAOM, Bezerra (RA-L), Zhu (T-ASE), SLEI3D, CoCoPlan, Zacharia (RA-L), ICRA 2025 drone-truck MARL, T-ASE coalition game, T-ASE weak-communication assignment, IROS 2025 dynamic populations. Result: no learner of all three; nothing beyond Section 3.
B. Proceedings and accepted-paper listings, title screen with the same regex, then by hand.
- RSS 2025 (roboticsproceedings.org/rss21, 325 lines) and RSS 2026 (rss22, 418): 3 screened titles, none relevant. (roboticsconference.org 2026 papers page returned 404.)
- CoRL 2025 (PMLR v305, 791): 1 screened title (JaxRobotarium), not relevant. CoRL 2026: corl.org returned 404 and OpenReview required a bot challenge; covered through arXiv comments (E).
- AAMAS 2025 (1524 lines) and AAMAS 2026 (2016): 61 screened titles; read in full: "Learning to Control Reconfigurable Multiagent Systems" (R27). Others (coalition games, MAPD, ad hoc teams, CT-TAPF) not relevant.
- ICML 2025 (PMLR v267, 9939), ICLR 2025 (proceedings, 7352), NeurIPS 2025 (virtual site, 5878), ICLR 2026 (virtual site, 5484), ICML 2026 (virtual site, 6648), NeurIPS 2026 (virtual site, 9154): 115 screened titles; checked QUEST, SMART, RescueBench, BRIDGE, HYGMA, R3DM. None relevant.
- OpenReview API: HTTP 403 "Challenge verification required" for ICLR 2026, ICML 2026, NeurIPS 2025/2026, CoRL 2025/2026; not circumvented.
C. arXiv API, round 1 (60 phrase queries, max 200 each, newest first; 630 unique records, 409 since 2023; abstracts scored for theme co-occurrence; 26 all-theme hits read, plus two-theme lists). Hit counts:
- 0: deploy+aerial+"ground robot"+RL+exploration; docking+(MARL); evolutionary+self-assembl+transport; hierarchical+RL+transport+search+"multi-robot"; "intermittent communication"+"task allocation"; "language model"+"multi-robot"+"search and rescue"; morphology+"multi-robot"+(allocation or assignment); "object search"+"multi-robot"+(transport/retrieve/deliver/rearrangement); "pickup and delivery"+exploration+unknown; recruit+robots+RL+transport; split+team+exploration+RL; swarm+self-assembly+foraging. (All re-run once; still 0. Sanity query "task allocation" AND intermittent returned 5, so the tool works.)
- 1: carrier+UAV+RL+(exploration/search/release/deploy); "cooperative transport"+unknown+RL; Dec-POMDP+exploration+(allocation/transport); discovered+"task allocation"+RL+exploration; docking+"multi-robot"+(exploration/search); "dynamic coalition"+(partial observability); find+carry+"multi-robot"+RL; foraging+coalition; foraging+"cooperative transport"; heterogeneous+SAR+RL+(allocation/assignment/coalition); "heterogeneous multi-robot"+SAR+learning; "self-assembly"+RL+(robots/swarm).
- 2: "coalition formation"+exploration+(learning/RL); "collective transport"+(search/exploration)+(learning/evolved); foraging+"self-assembly"; "limited communication"+coalition; "physical coupling"+"multi-robot"+learning; rendezvous+"task allocation"; "role assignment"+exploration+RL; SAR+coalition; "team formation"+(exploration/search)+robots.
- 3-7: "dynamic team"+exploration (3); hierarchical+MARL+SAR (3); morphogenesis+robots+task (3); mothership+robot (3); "task discovery" (3); "exploration and task allocation" (4); heterogeneous+teaming+"unknown environment"+learning (4); reconfigurable+MARL+task (4); "language model"+"multi-robot"+exploration+(allocation/assignment) (5); "team composition"+(RL/learned)+robots (6); "vision-language"+"multi-robot"+exploration (6); heterogeneous+explore+transport+"multi-agent" (7); "self-reconfigurable"+(allocation/exploration) (7).
- 9-42: "modular robot"+exploration+task (9); scout+RL (10); "search and transport" (10); subteam+exploration (15); "merge and split" (17); "split and merge" (18); "level-based foraging" (22); "modular robots"+exploration (23); "macro-action"+(SAR/search) (25); marsupial (25); "physically connect" (33); "search and retrieval" (42).
- Loose matches: "explore and transport" family (150); "search and retrieve" (200).
- New candidate from round 1: arXiv 2611.13161 (R26). Everything else already known or not relevant.
D. arXiv API, round 2 (30 new phrasings; 293 unique, 258 new): salp+(multi-agent/RL) 0; modular+MARL+(docking/assembly/connect/attach) 1; "composite agent(s)" 7; "self-assembling"+RL 8; physically+"team formation" 2; "aerial-ground"+RL+(carry/carrier/deploy/launch) 0; "UAV-UGV"+RL+(exploration/search) 1; heterogeneous+"multi-robot"+exploration+"task allocation"+RL 1; "language model"+"multi-robot"+(team formation/coalition/subgroup/subteam) 3; "language model"+"multi-robot"+"unknown environment" 3; hierarchical+"multi-agent"+SAR+allocation 0; "macro-action"+heterogeneous+robots 3; "object rearrangement"+"multi-robot"+exploration 0; "cooperative transport"+MARL 5; "collective transport"+RL 4; foraging+MARL 22; "unknown locations"+"multi-robot"+task 1; "tasks are revealed"/"tasks are discovered"/"task discovery" 200 (loose); "modular robots"+RL+(allocation/assignment/task) 4; "reconfigurable robot"+"multi-agent" 1; chain+docking+RL 0; swarm+split+merge+learning 1; "Dec-POMDP"+SAR 2; MacDec-POMDP 4; embodied+"multi-agent"+transport+exploration 1; heterogeneous+"self-assembly"+robots 6; SAR+"multi-robot"+RL+heterogeneous 1; "multi-robot"+search+retrieve+learning 0; "team composition"+exploration 11; carrier+passenger+robots 3. Result: nothing new relevant (closest: 2502.02666 learned UAV-UGV recharging, 2505.00540 foraging roles).
E. arXiv API, round 3 (acceptance comments, to cover unindexed 2026 venues; 142 unique): co:"IROS 2026" 76; co:"IROS2026" 4; co:"CoRL 2026" 29; co:"Conference on Robot Learning" 17; co:"RSS 2026" 8; co:"ICRA 2027" 12; co:"RA-L" + exploration + allocation/coalition/docking/reconfiguration 0. Read abstracts of 2607.12861, 2603.07973, 2610.05677. Nothing new relevant.
F. arXiv targeted lookups: ti:marsupial AND (abs:learning OR abs:reinforcement) 0; ti:"Marsupial Walking-and-Flying" 1; ti:"CERBERUS in the DARPA Subterranean Challenge" 1 (technical overview); abs:"belief space macro-actions" 1; ti:"Learning to Control Reconfigurable Multiagent Systems" 0; ti:"Role-conditioned Teaming" 0; ti:"Uncertainty-Guided Efficient Search Teams" 0; ti:RescueBench 1; ti:"Dynamic Group Structure in Coalition Formation" 0; ti:IADRL 0; abs:"UGV-UAV coalition" 0.
G. OpenAlex title+abstract boolean searches from 2023: (exploration OR "search and rescue" OR foraging) AND ("task allocation" OR transport OR retrieval OR coalition) AND (docking OR "self-assembly" OR "self-reconfigurable" OR marsupial OR "split and merge" OR "physically connected" OR "modular robots") AND (RL terms) returned 3, all irrelevant; (exploration OR "unknown environment(s)") AND ("team formation" OR "coalition formation" OR "team composition" OR reconfiguration) AND RL AND robots AND (allocation OR transport OR retrieval OR rescue) returned 3, irrelevant; a third query (search and rescue/foraging + RL + coalition/self-assembly/docking/cooperative transport) hit HTTP 429 (daily budget exhausted). About 20 single-DOI abstract lookups succeeded before that.
H. Semantic Scholar forward citations (all years; 2024-2026 subset read): Teamformer 0; CATMiP not indexed (404); Bezerra 15 (15); Zhu T-ASE 8 (8); Liu 2017 35 (6); Nouyan 2009 169 (13); SMORES-EP 121 (47); Omidshafiei IJRR 2017 79 (15); DISPATCH 0; IR2 20 (20); Fluid-Agent RL 0; DynaHMRC 0. Abstracts checked: Drones 2026 rescue task-chain (A2C pointer network, no exploration or composition), RA-L 2026 A2C-Collab (LLM on RoCoBench), Science Robotics 2026 Mori3 resource sharing (one modular robot), TVT 2026 bi-level DRL (no abstract), EJOR 2026 wildfire DRL (no abstract), HARP (R23), tensegrity MRR 2026 (hardware). Nothing relevant beyond HARP.
I. Web searches (13): Nouyan 2009 PDF; SMORES-EP arXiv; Swarmanoid search-and-retrieval report; DEXTER-LLM arXiv; SMART/QUEST NeurIPS 2026; BRIDGE ICLR 2026; "multi-robot RL explore unknown environment discover objects form coalitions dock modules transport to depot limited communication 2026" (extended: no match, only Bezerra and cooperative-transport control); "learned marsupial deployment decision RL UGV carries UAV exploration SAR 2025 2026" (no learned deployment; IADRL 2020, Mondal 2026 rendezvous); "self-reconfigurable modular robots RL when to dock or split task allocation exploration multi-agent 2026" (none; 2023 freeform reconfiguration MARL, lunar Dec-RL); "hierarchical MARL SAR heterogeneous discover victims form teams carry victims coalition 2025 2026" (none; UAV-quadruped guidance, CATMiP, AdverSAR); "LLM multi-robot exploration task allocation team formation decentralized limited communication onboard 2026" (Kawashima, COMRES-VLM, DynaHMRC, MHRC only); "swarm foraging self-assembly collective transport evolved or learned search prey 2024-2026" (none; PhySwarm, LLM-Foraging, kilobot foraging); Gross and Dorigo 2008 abstract.
J. Primary code and data read: Teamformer repository files; LBF README; VMAS discovery.py (agents_per_target default 2, _comms_range = _lidar_range, targets_respawn default True).
K. Not reachable or not used: IEEE Xplore full text (HTTP 418), OpenReview API (bot challenge), Google Scholar (not used), EPFL Infoscience (HTTP 429), scispace/typeset (HTTP 403), OpenAlex after its daily budget, dblp (not attempted, blocked in earlier sessions).
L. Stop rule. Every requested venue is covered for 2025-2026 (IROS 2026 and CoRL 2026 only through arXiv acceptance comments). Rounds D and E (and the web round I) added no new relevant work after round C.

## 7 Phrases the paper must NOT use

- "first to decide exploration, allocation and team composition together" / "first to jointly address search, task allocation and team formation". Forbidden by Proactive collaboration (Nat. Commun. 2026, LLM decides all three with unknown tasks), Swarmanoid (2013) and Nouyan et al. (2009) (engineered, physical), Omidshafiei et al. (2015/2017) (policy search, joint carry).
- "first to learn exploration and allocation together" / "first learned search-and-retrieve under limited communication". Forbidden by Liu et al. (IROS 2017), NCADRL4TEA (TNSM 2025), HIG-SAR (AINIT 2026), DISPATCH (2025 preprint), DA-HGNN (2026 preprint).
- "first learned coalition formation for tasks discovered during the mission" or "under limited communication". Forbidden by Bezerra, dos Santos, Park (RA-L 2025); IAOM (RA-L 2026); partially observable cooperative LBF (Papoudakis et al., NeurIPS 2021).
- "first learned team split/merge" / "first decentralised learned team formation". Forbidden by Teamformer (ICRA 2026); Liu, Chen, Wang (TR-B 2024, physical modular buses).
- "first learned decision to physically connect, self-assemble or deploy". Forbidden by Gross and Dorigo (2008, evolved), Pathak et al. (NeurIPS 2019), GARL (ICDE 2023), Mondal et al. (2025/2026 preprints, learned recharging rendezvous).
- "first to learn when several robots must carry one object". Forbidden by Bezerra et al. (task levels), Omidshafiei et al. (joint pickup, policy search), Amato et al. (2015, planned), LBF.
- "first system that explores an unknown environment, finds objects and physically reconfigures to retrieve and deliver them". Forbidden by SMORES-EP (Science Robotics 2018), Swarmanoid (2013), Nouyan et al. (2009), HARP (2026 preprint).
- "first to learn changes in team size or the number of decision makers". Forbidden by Fluid-Agent RL (AAMAS 2026).
- "first learned multi-robot search and rescue on low-cost onboard computers with range-limited radio". Forbidden by Liu et al. (IROS 2017, Raspberry Pi 2 Duckiebots).
- "unlike planning approaches, we learn" as the main contrast to the MacDec-POMDP line (Omidshafiei 2015/2017, Amato 2015/2016). MASCOT's rollout-based policy improvement is also simulation-based policy improvement; contrast on unknown-map exploration, persistent docking and range-limited communication instead.
- "jointly learns the three decisions". MASCOT learns them one decision after another; write "learns all three decisions" or "learns the three decisions in sequence".
- "team composition" or "coalition" without the word "physical" and the docking definition. Logical learned teams are covered by Teamformer, IAOM, Bezerra et al., Karam et al. (2026).
- "first to learn when to dock or undock" without "to our knowledge" and a citation of Agraz Vallejo (AAMAS 2026 DC), who announces exactly this as ongoing work.
