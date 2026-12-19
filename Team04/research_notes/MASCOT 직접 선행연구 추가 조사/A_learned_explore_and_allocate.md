# Learned exploration + team-level decisions (allocation / coalition / roles / composition) with tasks discovered during the mission — targeted follow-up search (2018–2026)

Legend. C1 learning-based decisions (RL/MARL/imitation/learned planner; "C1-LLM" = pretrained LLM/VLM used by prompting only, counted as *partial* C1); C2 exploration of an unknown environment where targets/tasks are discovered during the mission; C3 team-level decision (allocation, coalition/team formation, roles, composition); C4 decentralised with limited/intermittent communication; C5 heterogeneous capabilities or tasks needing several robots/capabilities; C6 physical coupling / reconfiguration. DIRECT = C1+C2+C3; VERY DIRECT = DIRECT + (C4 or C5 or C6). "~" = partially met. Verification: FT = full text read (arXiv HTML via fetch), ABS = abstract, META = bibliographic metadata only.

Works on the caller's "already known" list are not re-reported. One identity note: arXiv 2509.26324 (on the known list as COMRES-VLM) carried the title "LLM-MCoX: Large Language Model-based Multi-robot Coordinated Exploration and Search" in its v1 HTML — same paper, two names — [arXiv 2509.26324v1](https://arxiv.org/html/2509.26324v1).

## Q1. Do more DIRECT / VERY DIRECT prior works exist beyond the known list? (ranked by closeness to MASCOT)

### Takeaway
Yes. There are about a dozen more, but none is closer than CATMiP. The three strongest new ones are DynaHMRC (T-RO 2026; LLM fine-tuned by imitation; heterogeneous; bidding/leader election; robots must explore to find objects), DISPATCH/EG-MARL (MARL; tasks discovered by sensing; communication radius with relay) and Zhu et al. 2023 (hierarchical MARL that selects explore-vs-cover roles; communication radius). No paper found has C6 (docking / physical coupling that changes capabilities), and none combines RL-trained decisions, heterogeneous multi-robot tasks and range-limited communication the way CATMiP does.

### Cited Findings

**Rank 1 — DynaHMRC (VERY DIRECT; C1 via imitation-tuned LLM, C2, C3, C4~, C5).** Wenhao Yu, Yu'ang Xie, Yifan Duan, Jie Peng, Guanting Ye, Ka-Veng Yuen, Yanyong Zhang, Jianmin Ji, "DynaHMRC: Decentralized Heterogeneous Multi-Robot Collaboration for Dynamic Tasks with Large Language Models", IEEE T-RO 2026, DOI 10.1109/TRO.2026.3740789 (Crossref lists pp. 1–20, early access), arXiv 2606.14882. Verification: FT (arXiv) + META (Crossref).
- Venue/DOI and authors from Crossref — [Crossref record](https://doi.org/10.1109/TRO.2026.3740789); preprint — [arXiv 2606.14882](https://arxiv.org/abs/2606.14882).
- C2: the paper states that "robots must also explore the unknown environment to locate target objects"; mobile robots, drones and mobile manipulators explore according to capability and role — [arXiv HTML](https://arxiv.org/html/2606.14882).
- C3: four stages — robots describe themselves, propose division-of-labour plans and bid, elect a leader by distributed voting, and the leader updates task plans in periodic group discussions. Tested dynamics include adding or removing collaborators (team composition changes) — [arXiv HTML](https://arxiv.org/html/2606.14882); [project page](https://dynahmrc.github.io/).
- C4~: decentralised, but discussions happen at fixed low frequency (every Δt steps) and delivery is assumed reliable, with no range limit — [arXiv HTML](https://arxiv.org/html/2606.14882).
- C5: four robot types (mobile manipulator, manipulator, mobile robot, drone) in six team configurations of 2–4 robots — [arXiv HTML](https://arxiv.org/html/2606.14882).
- C1: GPT-4o prompting, or Qwen3-4B fine-tuned on 30,390 samples using both reasoning traces and actions (imitation-style supervised fine-tuning). Baselines: MCTS, MCTS-NoINS, COHERENT, CoELA — [arXiv HTML](https://arxiv.org/html/2606.14882).
- Code: project page only; no repository link was found — [project page](https://dynahmrc.github.io/).
- Difference from MASCOT: LLM agents doing household/manipulation tasks with reliable global discussions; capabilities are fixed per robot and never change by coupling.

**Rank 2 — DISPATCH / EG-MARL (VERY DIRECT; C1, C2, C3, C4, C5~).** Yao Liu, Sampad Mohanty, Elizabeth Ondula, Bhaskar Krishnamachari, "DISPATCH — Decentralized Informed Spatial Planning and Assignment of Tasks for Cooperative Heterogeneous Agents", arXiv 2511.17915 (v4; "submitted to IEEE", venue unverified). Verification: FT.
- Two methods: (i) EG-MARL, a MARL policy whose training is guided by a centralised Eisenberg–Gale equilibrium assignment; (ii) a stochastic online optimisation that "performs guided exploration and subset-based fair assignment as tasks are discovered" — [arXiv 2511.17915](https://arxiv.org/abs/2511.17915).
- C2: tasks are discovered online within a sensing radius. EG-MARL gives agents a time-decaying bonus for newly discovering a task, so exploration is learned through reward shaping — [arXiv HTML](https://arxiv.org/html/2511.17915).
- C4: agents share observations only with neighbours inside a fixed communication radius, by relay-based multi-hop propagation. The online-optimisation variant assumes centralised communication — [arXiv HTML](https://arxiv.org/html/2511.17915).
- C3/C5~: one-to-one agent–task matching. Heterogeneity is a per-agent, per-task preference parameter. Tasks have workloads and priorities but are never multi-agent — [arXiv HTML](https://arxiv.org/html/2511.17915).
- Results with 7 agents: completion time 2.75 for EG-MARL vs 3.03 for centralised EG and 6.65 for Hungarian; Jain fairness index 0.755 vs 0.758 vs 0.64. Baselines: centralised EG, Hungarian, Min–Max distance. Platforms: MPE plus a Webots warehouse proof of concept. No code was found — [arXiv HTML](https://arxiv.org/html/2511.17915); [abstract](https://arxiv.org/abs/2511.17915).
- Difference from MASCOT: fairness-oriented, single-robot tasks in a particle environment; no coalitions, no carrying, no coupling.

**Rank 3 — Zhu et al. 2023, role selection (VERY DIRECT; C1, C2, C3, C4).** Lina Zhu, Jiyu Cheng, Hao Zhang, Zhichao Cui, Wei Zhang, Yuehu Liu, "Autonomous and Adaptive Role Selection for Multi-robot Collaborative Area Search Based on Deep Reinforcement Learning", arXiv 2312.01747 (2023; no formal venue found). Verification: FT.
- Hierarchical MARL: the upper level learns role selection, between exploring (map more area to sense targets) and covering (go to discovered targets), with a role-switching mechanism; the lower level executes the primitive actions — [arXiv 2312.01747](https://arxiv.org/abs/2312.01747).
- C2: the grid map is unknown and targets are found when cells enter a robot's perception range. C4: decentralised execution (CTDE), with information exchanged only inside a communication radius r_comm. Robots are homogeneous — [arXiv HTML](https://arxiv.org/html/2312.01747).
- Baselines: Random, Greedy, VRPC (OR-Tools VRP expert), GNN (Tolstaya et al. IROS 2021), H2GNN (RA-L 2022), and ECC (an end-to-end method adapted from Blumenkamp & Prorok, CoRL 2021). With 4 robots on the super-hard scene: 100% exploration / 69.5% coverage vs H2GNN 83.4/63.7 and ECC 79.1/64.1. No code — [arXiv HTML](https://arxiv.org/html/2312.01747).
- Difference from MASCOT: the only team decision is a per-robot binary role (explore vs cover). Covering a target is a single-robot visit, with no load or carry and no multi-robot task.

**Rank 4 — DA-HGNN (DIRECT; C1, C2, C3; centralised, homogeneous).** Lina Zhu, Jiyu Cheng, Yuehu Liu, Wei Zhang, "Dual-Attention Heterogeneous GNN for Multi-robot Collaborative Area Search via Deep Reinforcement Learning", arXiv 2601.03686 (2026; no venue stated). Verification: FT.
- Heterogeneous graph of robot, frontier and points-of-interest nodes. Type-aware attention separates exploring from covering targets that need rescue — [arXiv 2601.03686](https://arxiv.org/abs/2601.03686).
- C3: joint robot-to-goal matching learned as a similarity problem and solved with Sinkhorn. Centralised decisions with reliable communication assumed; homogeneous TurtleBot-like robots. iGibson with Gibson/MP3D scenes — [arXiv HTML](https://arxiv.org/html/2601.03686).
- Baselines: Utility, Greedy, Voronoi, Coscan, NCM. MP3D medium scenes, 3 robots: 99.61% exploration, 75.75% coverage and 2077 steps to 80% coverage, vs NCM's 99.30%, 64.38% and 2565. No code — [arXiv HTML](https://arxiv.org/html/2601.03686).
- Difference from MASCOT: centralised goal matching for homogeneous robots; "tasks" are coverage visits, not loads needing a capability.

**Rank 5 — Khanal, Paudel, Pham, Stein (DIRECT with partial C1 — learned estimator inside a model-based planner; C2, C3).** "Multi-Robot Learning-Informed Task Planning Under Uncertainty", arXiv 2603.20544 (arXiv page reports ICRA 2026). Verification: FT.
- A neural network (SBERT embeddings of object, container and room names) predicts the probability that a task-relevant object is in a container. It is trained on 500 ProcTHOR homes and feeds a centralised PO-UCT (MCTS) planner that decides which robot does which high-level action and when — [arXiv HTML](https://arxiv.org/html/2603.20544).
- C2: the occupancy map and container locations are known; object locations are not and must be found by search actions. Robots are homogeneous and centrally coordinated — [arXiv HTML](https://arxiv.org/html/2603.20544).
- Results (900 runs, 1–3 robots): 31.2% (1 robot) and 20.9% (3 robots) better than the non-learned myopic baseline; 15.7% and 1.6% better than the learned myopic baseline. Real 2-LoCoBot runs: 67.2% and 59.1% navigation-cost improvements. No code URL — [arXiv HTML](https://arxiv.org/html/2603.20544).
- Difference from MASCOT: the map is known (only object placement is uncertain), coordination is centralised and robots are homogeneous; learning gives priors, not the policy.

**Rank 6 — LIET (DIRECT-ish; C1 learned utility + LLM, C2, C3~ via communication, C4).** Xinran Li, Chenjia Bai, Zijian Li, Jiakun Zheng, Ting Xiao, Jun Zhang, "Learn as Individuals, Evolve as a Team: Multi-agent LLMs Adaptation in Embodied Environments", arXiv 2506.07232 (2025; venue unverified). Verification: ABS.
- Each agent learns a local utility function from exploratory datasets and queries it at test time. The team keeps a shared "cooperation knowledge list" that guides communication. Evaluated on C-WAH and TDW-MAT with LLaMA and GPT-4o — [arXiv 2506.07232](https://arxiv.org/abs/2506.07232).
- Difference from MASCOT: two household LLM agents; division of labour emerges from dialogue, with no explicit team-formation decision.

**Rank 7 — LLaMAR (C1-LLM, C2, C3, C5; centralised).** Siddharth Nayak et al., "Long-Horizon Planning for Multi-Agent Robots in Partially Observable Environments", NeurIPS 2024, arXiv 2407.10031. Verification: FT.
- Plan–act–correct–verify LM modules. The Actor picks each agent's high-level action; exploration uses a CLIP-guided heuristic. Centralised: agents share state with the central modules — [arXiv HTML](https://arxiv.org/html/2407.10031).
- Its search-and-rescue environment has people at unknown initial positions and spreading fires. Rescuing a person needs two agents at once, and each fire class needs a matching resource (water for class A, sand for class B), giving C5 — [arXiv HTML](https://arxiv.org/html/2407.10031).
- No parametric training; SentenceBERT is fine-tuned only for action parsing. Baselines: Act, CoT, ReAct, SmartLLM, CoELA. Reports a 30% higher success rate than other LM-based multi-agent planners. Code: github.com/nsidn98/LLaMAR — [arXiv HTML](https://arxiv.org/html/2407.10031); [NeurIPS proceedings](https://proceedings.neurips.cc/paper_files/paper/2024/hash/7d6e85e88495104442af94c98e899659-Abstract.html).
- Difference from MASCOT: a centralised, prompt-only LLM planner with no limit on communication.

**Rank 8 — Mosaic (C1-LLM, C2, C3).** Kunjal Panchal et al., "Mosaic: Runtime-Efficient Multi-Agent Embodied Planning", ICML 2026, arXiv 2607.09603. Verification: ABS.
- LLM planning under partial observability with agent-centric semantic memory. Integer Linear Programming allocates actions at every planning step under feasibility and coordination constraints. On AI2-THOR and search-and-rescue benchmarks: 27–32% faster execution and +4–10 points success — [arXiv 2607.09603](https://arxiv.org/abs/2607.09603).
- Difference from MASCOT: the allocation step is an ILP, not learned, and coordination is centralised.

**Rank 9 — CaPo (C1-LLM, C2, C3, C4).** Jie Liu, Pan Zhou, Yingjun Du, Ah-Hwee Tan, Cees G. M. Snoek, Jan-Jakob Sonke, Efstratios Gavves, "CaPo: Cooperative Plan Optimization for Efficient Embodied Multi-Agent Cooperation", ICLR 2025, arXiv 2411.04679. Verification: FT.
- A meta-plan explicitly assigns subtasks to agents and is revised "based on their latest progress (e.g., discovering a target object)" — [arXiv 2411.04679](https://arxiv.org/abs/2411.04679).
- C2: egocentric RGB-D with partial observations, so agents must explore. C4: decentralised message passing capped at 500 characters per frame and at most 3 discussion rounds per meta-plan update. 2 agents (up to 4 tested). Prompt-only (GPT-3.5/4, LLaMA-2). TDW-MAT transport rate 85% vs CoELA 80% (oracle perception, GPT-4). Code: github.com/jliu4ai/CaPo — [arXiv HTML](https://arxiv.org/html/2411.04679).
- Difference from MASCOT: TDW-MAT has containers that hold several objects (somewhat like carrying), but agents never couple and communication is not range-limited.

**Rank 10 — MHRC (C1-LLM, C2, C3, C4, C5).** Wenhao Yu, Jie Peng, Yueliang Ying, Sai Li, Jianmin Ji, Yanyong Zhang, "MHRC: Closed-loop Decentralized Multi-Heterogeneous Robot Collaboration with Large Language Models", arXiv 2409.16030 (2024). Venue unverified; the code repository is named "ICRA25". Verification: FT.
- Three robot types: a mobile robot that explores and maps object locations and reports them, a manipulator, and a mobile manipulator. Robots allocate and ask for help through LLM prompts in a decentralised partially observable MDP (Dec-POMDP) setting with asynchronous natural-language messages. Prompt-only. GPT-4o success: 92% (Pack Objects), 83% (Sort Solids), 75% (Make Sandwich). Code: github.com/WenhaoYu1998/ICRA25 — [arXiv HTML](https://arxiv.org/html/2409.16030); [abstract](https://arxiv.org/abs/2409.16030).
- Difference from MASCOT: the scout role is fixed by robot type and is never decided; tabletop and household tasks; no learning.

**Rank 11 — SayCoNav (C1-LLM, C2 search-only, C3, C4, C5).** Abhinav Rajvanshi, Pritish Sahu, Tixiao Shan, Karan Sikka, Han-Pang Chiu, "SayCoNav: Utilizing Large Language Models for Adaptive Collaboration in Decentralized Multi-Robot Navigation", arXiv 2505.13729 (2025). Verification: ABS.
- An LLM generates the team's collaboration strategy from each robot's skills and regenerates it when a robot's condition changes. Each robot then plans with the LLM in a decentralised way and shares information. Multi-Object Navigation in unknown environments; up to 44.28% better search efficiency with heterogeneous teams — [arXiv 2505.13729](https://arxiv.org/abs/2505.13729).
- Difference from MASCOT: the task ends when targets are found; there is no service, carrying or delivery phase.

**Rank 12 — CoELA and the TDW-MAT LLM family (C1-LLM, C2, C3~ implicit, C4).**
- CoELA: Hongxin Zhang, Weihua Du, Jiaming Shan, Qinhong Zhou, Yilun Du, Joshua B. Tenenbaum, Tianmin Shu, Chuang Gan, ICLR 2024. Decentralised control, raw sensory observations, costly communication. Also fine-tunes LLaMA-2 on data collected from its own agents — [arXiv 2307.02485](https://arxiv.org/abs/2307.02485). TDW-MAT episodes have 10 target objects and 2–5 containers — [TDW-MAT summary (aggregator)](https://www.emergentmind.com/topics/threedworld-multi-agent-transport-tdw-mat).
- CoBel-World (arXiv 2509.21981): a collaborative belief world built by LLM reasoning; 64–79% less communication and 4–28% better efficiency on TDW-MAT/C-WAH — [arXiv 2509.21981](https://arxiv.org/abs/2509.21981).
- PCE, ICLR 2026 (arXiv 2602.04326): turns LLM assumptions into a decision tree so agents need less communication — [arXiv 2602.04326](https://arxiv.org/abs/2602.04326).
- ELHPlan (arXiv 2509.24230): intention-bound action chains, evaluated on TDW-MAT/C-WAH — [arXiv 2509.24230](https://arxiv.org/abs/2509.24230).
- Difference from MASCOT: two to four household agents; division of labour is implicit in dialogue.

**Rank 13 — LLM workshop papers with dynamic grouping or leadership (C1-LLM, C2, C3).**
- HAS: Zhonghan Zhao et al., "Hierarchical Auto-Organizing System for Open-Ended Multi-Agent Navigation", ICLR 2024 Workshop on LLM Agents. Dynamic group adjustment under subtasks, with centralised planning and decentralised execution, on Minecraft search/explore navigation tasks — [arXiv 2403.08282](https://arxiv.org/abs/2403.08282).
- CAMON: Pengying Wu et al., RSS 2024 Workshop GROUND. Decentralised LLM multi-object navigation with communication-triggered dynamic leadership — [arXiv 2407.00632](https://arxiv.org/abs/2407.00632).

**Learned methods where C3 is only implicit (near-DIRECT).**
- Seraj et al., "Heterogeneous Policy Networks for Composite Robot Team Communication and Coordination", IEEE T-RO 40:3833–3849, 2024, DOI 10.1109/TRO.2024.3431829 — [Crossref/DOI](https://doi.org/10.1109/TRO.2024.3431829); AAMAS 2022 version — [arXiv 2108.09568](https://arxiv.org/abs/2108.09568). Verification: ABS + META.
  - HetNet learns per-class policies and binarised communication for composite teams (C1, C4) — [arXiv 2108.09568](https://arxiv.org/abs/2108.09568).
  - FireCommander, its testbed, has hidden targets that must be explored and discovered (C2), plus perception-only and action-only agents (C5) — [arXiv 2011.00165](https://arxiv.org/abs/2011.00165).
  - No explicit allocation or role decision was identified in the abstracts, so C3 is implicit.
  - Difference from MASCOT: roles are fixed by agent class.
- Zongyue Zhao, "Coordinating Heterogeneous Teams for Urban Search and Rescue", CMU MS thesis CMU-RI-TR-22-44, 2022 (chair K. Sycara). MARL with graph attention for heterogeneous USAR teams; reports 40–120% better victim evacuation than prior work; imitation learning from synthetic human-like trajectories — [CMU RI page](https://publications.ri.cmu.edu/coordinating-heterogeneous-teams-for-urban-search-and-rescue). Verification: ABS. C3 implicit; no peer-reviewed version was found.
- HMA-SAR: Xiao Cao, Mingyang Li, Yuting Tao, Peng Lu, IEEE RA-L 9(6):5567–5574, 2024, DOI 10.1109/LRA.2024.3396097 — [DOI](https://doi.org/10.1109/LRA.2024.3396097). Verification: META only.
  - Search snippets describe MARL for search and rescue of unknown, moving targets in completely unknown environments, with "Heterogeneous Curriculum Training" and a hybrid decision mechanism. They also report outperforming HAPPO, MAPPO, MASAC and frontier exploration, with TurtleBot tests — [ResearchGate listing](https://www.researchgate.net/publication/380287624_HMA-SAR_Multi-Agent_Search_and_Rescue_for_Unknown_Located_Dynamic_Targets_in_Completely_Unknown_Environments).
  - The full text could not be retrieved (IEEE page empty to the fetcher; workshop PDF link 404), so whether it has any allocation (C3) or heterogeneous robots is unverified.

### Inferences
- Since about 2024, LLM-agent work (DynaHMRC, MHRC, CaPo, LLaMAR, Mosaic, SayCoNav, the TDW-MAT family) has produced the largest number of "explore + allocate" papers. Only DynaHMRC (SFT) and, weakly, LIET and CoELA's fine-tuned variant actually train anything. Under a strict C1, the RL-trained DIRECT set is still small: DISPATCH, Zhu 2023, DA-HGNN, plus Khanal 2026 as a learning-informed planner.
- The RL-trained DIRECT works (Zhu 2023, DA-HGNN, DISPATCH) all reduce "tasks" to single-robot visits. None learns coalitions for tasks that need several capabilities after those tasks are discovered. Among those found, that combination still belongs only to CATMiP (and works already on the known list), so MASCOT's capability-changing docking remains uncovered.
- No paper found has C6. DynaHMRC's "adding/removing collaborators" is the nearest thing to a learned or handled change in team composition, but robots' capabilities stay fixed.

### Gaps
- IAOM (Long & Liang, RA-L 2026) was not re-read in this session, so the comparison "nothing closer than IAOM" rests on the caller's earlier characterisation of IAOM.
- HMA-SAR, Collignon et al. (Neurocomputing 2025) and Chen et al. (Discover Robotics 2026) could not be read past metadata (paywall/redirects); their C3/C5 status is unknown.
- MHRC's acceptance venue (ICRA 2025?) is unverified; DynaHMRC's arXiv HTML did not state T-RO, but Crossref lists a T-RO DOI.

## Q2. Near-misses (meet two of C1–C3), recorded so exclusions can be audited

### Takeaway
Most "MARL for search and rescue" papers learn search only (no allocation). Most "learned MRTA" papers assume tasks are known or simply appear (no exploration). Non-learned scout/task or POI-allocation systems exist but fail C1.

### Cited Findings
- **Rubio, Richter, Kolvenbach, Hutter (ETH), "Collaborative Task and Path Planning for Heterogeneous Robotic Teams using Multi-Agent PPO", arXiv 2604.01213 (2026).** Verification: FT.
  - Meets C1, C3, C5: MAPPO allocates and schedules heterogeneous robots, including AND-type targets that need combined skills.
  - C2 only ~: new targets are injected during the mission rather than discovered by exploring.
  - 99% success with 5 targets; 86% optimal in solve time vs exhaustive search. Code: github.com/leggedrobotics/multi_robot_global_planner — [arXiv HTML](https://arxiv.org/html/2604.01213).
- **Kouzeghar, Song, Meghjani, Bouffanais, ICRA 2023, DOI 10.1109/ICRA48891.2023.10160919.** C1, C2, C3~: role-based MADDPG with explorer and tracker roles fixed in advance (not chosen), plus a Voronoi exploration reward; Crazyflie demonstration — [arXiv 2303.01799](https://arxiv.org/abs/2303.01799).
- **Lee, Kong, Cannizzaro, Palmer, Johnson, Yoo, Fitch, ICRA 2021.** C2, C3~, C5, but no C1: a scout/task architecture with a mutual-information UCB and decentralised MCTS (planning, not learning) — [arXiv 2105.06118](https://arxiv.org/abs/2105.06118).
- **Tang et al. 2025 (UAV rescue).** Hungarian matching plus a diffusion-model-based MADDPG for "task assignment and exploration". The tasks are offloading/communication jobs, and from the abstract the targets appear predetermined — [arXiv 2504.13554](https://arxiv.org/abs/2504.13554).
- **PLATO (Abadi, Soh, Redder, Eck, Doshi, 2026).** Pointer-network MAPPO for task- and agent-open systems: C1, C3; tasks appear but are not explored for — [arXiv 2607.25082](https://arxiv.org/abs/2607.25082).
- **HIPPO-MAT (Ratnabala et al. 2025).** GraphSAGE+IPPO decentralised allocation for UAV/UGV teams with dynamically generated tasks; no exploration — [arXiv 2503.07662](https://arxiv.org/abs/2503.07662).
- **HECTA4ER (Lu et al. 2025).** CTDE MARL allocation for UAV/UGV/human crowdsensing under limited communication; sensing-task allocation, no target discovery — [arXiv 2505.06997](https://arxiv.org/abs/2505.06997).
- **Karam, Lin, Butler, Egerstedt 2026.** GNN (CTDE) that reallocates robots between teams (strong C3, C5) in fire fighting; no exploration — [arXiv 2605.21723](https://arxiv.org/abs/2605.21723).
- **Exploration-goal allocation only (C3 = which frontier):**
  - Co-NavGPT, VLM frontier assignment — [arXiv 2310.07937](https://arxiv.org/abs/2310.07937).
  - Cai, Guo, Chang 2024, mGNN affinities for frontier routing — [arXiv 2410.19373](https://arxiv.org/abs/2410.19373).
- **Fixed heterogeneous pairs, no allocation decision:**
  - Chen & Xiao, UAV+UGV target search, Machine Intelligence Research 2024 — [arXiv 2308.00331](https://arxiv.org/abs/2308.00331).
  - Mendoza et al., two UAV rescuer roles with PPO, GHTC 2025 — [arXiv 2510.23899](https://arxiv.org/abs/2510.23899).
- **Search only (C1+C2, no C3):**
  - PILOC — [arXiv 2507.07376](https://arxiv.org/abs/2507.07376).
  - AdverSAR — [arXiv 2212.10064](https://arxiv.org/abs/2212.10064).
  - Tan & Zhao, Complex & Intelligent Systems 2025, DOI 10.1007/s40747-025-02166-3 (Crossref abstract) — [DOI](https://doi.org/10.1007/s40747-025-02166-3).
- **Victim tagging with FDQN (Cardei & Doryab 2025).** Allocation by victim assignment; from the abstract it is unclear whether victims are discovered or known in advance — [arXiv 2503.00684](https://arxiv.org/abs/2503.00684).
- **Non-learned C2+C3+C5:**
  - MOSAIC (IEEE Trans. Field Robotics), POI-based allocation of exploration and measurement tasks across five heterogeneous robots in a lunar-analog field test — [arXiv 2601.23038](https://arxiv.org/abs/2601.23038).
  - Osooli et al., IROS 2023 workshop, multi-stage scouting + assignment — [arXiv 2309.12589](https://arxiv.org/abs/2309.12589).
- **Generic MARL team formation (C1, C3; exploration in the RL sense only).** Rochico, AAMAS 2021: learned adaptive grouping policy plus hierarchical consensus — [arXiv 2102.04775](https://arxiv.org/abs/2102.04775).
- **Benchmark of this type.** Level-Based Foraging was released with EPyMARL as an environment focused on "coordination under sparse rewards" — [Papoudakis et al., NeurIPS 2021 D&B](https://arxiv.org/abs/2006.07869). Its rules (items need summed agent levels, i.e. implicit coalitions) were not re-verified in this session.
- **Pre-2018 (outside the date window, historically relevant).**
  - Liu, Sivakumar, Omidshafiei, Amato, How, IROS 2017: learned macro-action Dec-POMDP policies for multi-robot search and rescue on hardware — [arXiv 1707.07399](https://arxiv.org/abs/1707.07399).
  - Liu & Nejat (with Vilela), SSRR 2013: hierarchical RL that learns to explore and to detect victims — [DOI](https://doi.org/10.1109/SSRR.2013.6719367).

### Inferences
- The gap MASCOT targets — learning when to search versus when to form a capable sub-team after discovery — is visible across this set: each near-miss drops either discovery or the team/coalition decision.

### Gaps
- Several 2025–2026 journal papers found only through citation lists (e.g. "Integrating Advantage Actor-Critic in Multi-Robot Collaboration", RA-L 2026; "A Rescue Task-Chain Construction Method for UAV-Assisted Heterogeneous Emergency Rescue Systems", Drones 2026) could not be screened past the title because of rate limits.

## Q3. Is anything closer than CATMiP / IAOM?

### Takeaway
No. Nothing strictly closer than CATMiP was found. DynaHMRC matches CATMiP on criteria count (C1 via SFT, C2, C3, C5, partial C4), but it is LLM-based with reliable periodic communication. DISPATCH and Zhu 2023 are RL-trained and decentralised with a communication radius, but their tasks are single-robot. None has C6.

### Cited Findings
- DynaHMRC: leader election, bidding, exploration to locate objects, heterogeneous teams, communication with no range limit — [arXiv HTML](https://arxiv.org/html/2606.14882).
- DISPATCH: no multi-agent tasks are modelled — [arXiv HTML](https://arxiv.org/html/2511.17915).
- Zhu 2023: homogeneous robots, roles limited to explore/cover — [arXiv HTML](https://arxiv.org/html/2312.01747).

### Inferences
- For MASCOT's related-work section, the three new additions worth citing next to CATMiP/IAOM are DynaHMRC (LLM, heterogeneous, composition changes), DISPATCH (MARL, discovery, limited-range relay) and Zhu 2023 / DA-HGNN (learned explore-vs-serve role or goal decisions). All three leave out capability-changing physical coupling and multi-robot tasks.

### Gaps
- A Semantic Scholar citation sweep of CATMiP returned HTTP 429 twice, so papers citing CATMiP were not enumerated. This is the most likely place for a closer 2026 work to sit unnoticed.

## Q4. Search coverage (audit trail)

### Takeaway
110 arXiv abstract-field queries (508 unique 2018+ records), about 37 web-search queries, one Semantic Scholar citation sweep (13 citing papers screened), and targeted abstract and full-text fetches of about 60 candidates. Several APIs were blocked: the arXiv export API, OpenAlex and DBLP; the CATMiP citation sweep hit Semantic Scholar's rate limit.

### Cited Findings
- **arXiv web search** (`searchtype=abstract`, up to 100 results per query, 2018+), via [arXiv search](https://arxiv.org/search/). Three batches of 40, 40 and 30 queries returned 630 hit rows, i.e. 508 unique records. They were keyword-scored (exploration terms × allocation terms × learning terms × multi-robot terms), and every record scoring ≥4 had its title reviewed by hand, about 200 titles. Query families:
  - exploration × task allocation/assignment × RL/MARL;
  - search and rescue × MARL/LLM/GNN/heterogeneous;
  - simultaneous exploration; coalition/team formation/role assignment/team composition × RL/LLM;
  - scout/explorer/heterogeneous; object search; search-and-retrieval; foraging (incl. level-based foraging); cooperative transport;
  - active search; target search/allocation; wildfire/fire; unknown-environment allocation; task discovery;
  - modular/self-reconfigurable; victims/triage; pickup/collect/deliver; inspection;
  - partially-observable MRTA; intermittent communication; macro-action/asynchronous MARL; multi-object navigation;
  - LLM/VLM multi-robot exploration/partially observable/SAR; division of labour; open task allocation; dynamic team/grouping.
- **Web searches (about 37).** Topics: joint exploration + allocation RL; explorer/collector heterogeneous MARL; SAR victim discovery + coalition; scout/carrier gridworld; LLM decentralised explore+allocate; SaveTheCity (no hits identifying such a benchmark); FireCommander; multi-UAV discover-and-assign; prospecting explorer/harvester; find-and-fetch / rearrangement; graph RL with tasks at unknown locations; TDW-MAT follow-ups; Co-NavGPT; DynaHMRC; searcher/rescuer; SayCoNav; EMOS; HAS; LLM SAR with limited communication; joint carrying of heavy items; search-and-collection to a home base; plus title verifications.
- **Bibliographic verification.**
  - The Crossref API confirmed DOIs and venues for DynaHMRC, HetNet (T-RO), HMA-SAR, Kouzeghar, Tan & Zhao, Collignon et al., Chen et al., Dong et al. (TITS 2024) and Rahman et al. (Risk Analysis 2025), via the [Crossref REST API](https://api.crossref.org/).
  - Semantic Scholar's citations of Bezerra et al. (arXiv 2412.20397) gave 13 citing papers; the only DIRECT-relevant one was Teamformer (already known) — [S2 API](https://api.semanticscholar.org/graph/v1/paper/arXiv:2412.20397/citations).
- **Blocked sources.**
  - arXiv export API: HTTP 429 throughout, a limit shared with parallel agents on the same IP.
  - OpenAlex: daily budget for unauthenticated requests exhausted.
  - DBLP: anti-bot challenge page.
  - Springer and IEEE Xplore pages: authentication redirect or empty page for the fetcher.

### Inferences
- Coverage of arXiv preprints and of LLM-agent venues (ICLR/NeurIPS/ICML) is good. Coverage of paywalled Elsevier/Springer/MDPI journals (EAAI, ESWA, Drones, Neurocomputing, CAIS) is thinner: these were reached only through web search and Crossref titles, and that is where further minor DIRECT works (mostly UAV search-and-rescue MARL) may still exist.

### Gaps
- Not covered: IFAAMAS proceedings listings directly, CoRL/PMLR listings directly, and Scopus/Web of Science. A CATMiP / IAOM forward-citation sweep, with an API key or later when rate limits reset, is the recommended next check.
