# Missed-works check for MASCOT's related work (strict re-review, 2026-11-05)

Scope. This is a gap check against what is already covered in `reports/MASCOT 비교군 선행연구 조사.md`, both folders under `research_notes/` ("MASCOT 비교군 선행연구 조사" 00–07 and "MASCOT 직접 선행연구 추가 조사" A–C), and `software/docs/comparison_candidate.md` §3/§5. Every candidate below was checked against a concatenation of those files: arXiv ID and first 50–60 title characters, plus author or keyword greps for borderline cases. Only works that do **not** appear there are listed. Window: 2023–2026, with emphasis on 2025–2026. Older works appear only where they are the root of a new 2025–2026 line.

Verification levels:
- **FT**: I read the full text (PDF text extraction).
- **FT\***: full-text HTML read through the fetch tool's summariser. It answered targeted questions from the paper body, so treat details as near-FT but not quoted.
- **AB**: abstract read from arXiv or OpenAlex.
- **MD**: metadata only (Crossref/OpenAlex).
- **SN**: search-engine snippet only.

Venue, DOI and author lists come from arXiv `citation_*` meta tags, Crossref, or OpenAlex. No reference here is from memory.

MASCOT criteria used in the verdicts:
- L-E: learns exploration.
- L-C: learns team composition, coalitions or allocation.
- PHYS: reconfiguration is physical. "costly" means it takes time, can fail, or costs reward.
- COMM: communication is limited or intermittent.
- HET: capabilities are heterogeneous.
- DISC: tasks are discovered by exploring.

Verdicts:
- (a) should be a baseline.
- (b) cite only.
- (c) irrelevant. Listed so the exclusion can be audited.

---

## 0. Bottom line

1. **Nothing found is a stronger or more direct competitor than Teamformer.** No paper learns *when to physically dock or split* in a heterogeneous team while *exploring to discover tasks* under *range-limited, intermittent communication*. Targeted keyword combinations returned **zero** hits on arXiv abstract search, for example:
   - "UAV UGV deployment" + "reinforcement learning" + exploration;
   - "docking" + "multi-agent reinforcement learning";
   - "reconfigurable heterogeneous team learning docking";
   - "modular" + "multi-agent reinforcement learning" + "reconfiguration" (only an unrelated battle simulator hit).

   OpenAlex relevance searches also surfaced nothing new. On forward citations:
   - Teamformer has **0** citers in OpenAlex as of today (DOI 10.1109/ICRA57385.2026.11696548).
   - CATMiP's RAS version has **3** citers, all irrelevant. They are a CMC 2026 MRTA survey, an XR digital-twin paper, and a RAS 2026 UAV-swarm RL evaluation.
   - Teamformer's repo has 0 forks. CATMiP's repo has 2 forks with no associated papers.
2. **Five new items weaken *parts* of the novelty wording.** None weakens the full conjunction. Ranked:
   - **Fluid-Agent RL (AAMAS 2026)**: MARL agents learn to *change the number of decision makers* (spawning, at a cost). It includes a toy "stacking" coupling that changes capability (PuddleBridge) and coalition foraging (fluid LBF).
   - **GARL (ICDE 2023) and HADRL-VCS (IEEE TMC 2026)**: MADRL learns *physical carrier–passenger* decisions. UGV carriers decide when to release, or dispatch and recall, UAVs. These are heterogeneous air-ground teams with learned inter-agent communication.
   - **MoRoCo (2025, submitted to T-RO)** and **SoNS (Science Robotics 2024)**: engineered *online team resizing and merge/split of decision structure during exploration* under restricted communication.
   - **EFLUX (2026)**: an LLM decides formation *split/merge* online.
   - **SLEI3D (T-ASE) and CoCoPlan (RA-L 2026)**: engineered heterogeneous explore-then-inspect, with intermittent or proactive meetings and online discovery of areas of interest. This is the closest engineered analogue of MASCOT's "scouts identify, carriers serve".
3. **Baseline consequences are small.** No new work is a must-implement learned baseline: none has released code that matches the problem. The two optional engineered candidates are:
   - SLEI3D or CoCoPlan, as a modern replacement or complement for the "BP Preplanned (Bramblett 2022)" engineered rendezvous baseline. SLEI3D's repo exists but its code is "coming soon". CoCoPlan code was not found.
   - Rossano–Lim–How (IROS 2026), an uncertainty-aware auction that pre-positions robots with possibly-needed capabilities next to uncertain tasks. It is a direct engineered analogue of MASCOT's "C prestages near unidentified boxes".

---

## 1. Ranked candidates (most relevant first)

### R1. Fluid-Agent Reinforcement Learning — (b) must-cite, novelty-wording risk
- **Ref.** Shishir Sharma, Doina Precup, Theodore J. Perkins, "Fluid-Agent Reinforcement Learning", *Proc. AAMAS 2026* (Paphos), DOI 10.65109/TAXB8518; arXiv [2602.14559](https://arxiv.org/abs/2602.14559); proceedings PDF [ifaamas TAXB8518](https://ifaamas.org/Proceedings/aamas2026/pdfs/TAXB8518.pdf). Verification: AB + FT\* (arXiv HTML v1).
- **Setting.** A MARL framework, the "fluid-agent environment", in which agents can create other agents during an episode, so the number of decision makers is endogenous. The authors give game-theoretic solution concepts and test IQL, VDN, PPO, MAPPO and MAPPO_state. Three environments:
  - fluid Predator–Prey;
  - fluid Level-Based Foraging: a spawned agent inherits its parent's level, and food needs the sum of surrounding levels ≥ ℓ, so coalitions are needed;
  - **PuddleBridge**, new in this paper: two agents can stack in a puddle cell. The bottom agent is immobilised and can only spawn, while the top agent gains puddle-to-puddle moves. Coupling therefore changes capability.

  Spawning costs a team spawn cost, there is a per-step cost per alive agent, and the population ceiling is randomised. Findings:
  - teams learn to grow when resources are plentiful and to stop spawning when they are scarce;
  - in LBF they learn to spawn exactly one level-2 agent;
  - VDN beats per-agent learners when payoff scales inversely with team size.
- **MASCOT criteria.**
  - L-C: yes. Team size and composition are learned. Only spawning is modelled: no merging, absorbing or termination ("future work").
  - L-E: no. There is no map exploration; "exploration" here is ε_spawn.
  - PHYS: abstract only. PuddleBridge stacking is a grid toy; spawning is costly.
  - COMM: none modelled (CTDE).
  - HET: weak (levels). DISC: no.
- **Code.** No repository link in the paper. The paper's licence is CC BY 4.0.
- **Verdict.** (b) must-cite. It is the clearest 2026 precedent for *learning decisions that change the set of decision makers*, and its toy includes coupling that changes capability. Do not claim "first to learn changes in team size or composition" or "first learned coupling that changes capability" in generic MARL terms. MASCOT's claim must be restricted to physical, heterogeneous robots that merge *and* split, with exploration and intermittent communication. Not a baseline: there is no code, the setting is abstract, and it is spawn-only. Fluid LBF or PuddleBridge would make a good generality testbed *if* code appears.

### R2. GARL and HADRL-VCS: learned UAV-carrier (marsupial) decisions — (b) must-cite in the "learned physical split/merge" paragraph
- **Refs.**
  - Yu Wang, Jingfei Wu, Xingyuan Hua, Chi Harold Liu, Guozheng Li, Jianxin Zhao, Ye Yuan, Guoren Wang, "Air-Ground Spatial Crowdsourcing with UAV Carriers by Geometric Graph Convolutional Multi-Agent Deep Reinforcement Learning", *IEEE ICDE 2023*, DOI [10.1109/ICDE55515.2023.00140](https://doi.org/10.1109/ICDE55515.2023.00140). Author PDF: [guozhengli2021.github.io](https://guozhengli2021.github.io/homepage/assets/pdf/2023-UGVUAV-ICDE.pdf). Verification: FT (PDF text, grepped).
  - Qiran Zhao, Chi Harold Liu, Jianxin Zhao, Guozheng Li, Guangpeng Qi, Xu Ji, Duo Xu, Jon Crowcroft, "UAV Carrier Enabled Vehicular Crowdsensing by Multi-Agent Reinforcement Learning With Mutual Policy Divergence and Attentive Memory Update" (HADRL-VCS), *IEEE Trans. Mobile Computing* 2026, DOI [10.1109/TMC.2026.3693470](https://doi.org/10.1109/TMC.2026.3693470). Verification: AB (OpenAlex).
- **Setting.**
  - **GARL.** UGVs drive a road "stop network" and carry UAVs. At each step every UGV decides, through a learned IPPO-based MADRL policy, where to go next and *whether to release* its UAVs. Released UAVs fly over the workzone to collect sensor data and return to their designated UGV after a fixed t_rls. UGVs exchange messages through a learned GNN mechanism (E-Comm). Tested on the KAIST and UCLA campus maps against eight baselines.
  - **HADRL-VCS.** UGVs "dynamically dispatch and recall" UAVs. Heterogeneous MADRL with attentive-memory information exchange (fusing newly received information with historical memory) and a "mutual policy divergence" exploration bonus (RL exploration). Sensing of points of interest on Guangzhou and Madrid maps, against five baselines.
- **MASCOT criteria.**
  - L-C: partial. Release/dispatch/recall is learned. The UAV–carrier pairing is fixed, and in GARL recall is a fixed timer.
  - PHYS: yes, a carrier–passenger coupling. Its cost appears as time and energy; there is no docking failure.
  - HET: yes. COMM: learned messaging. Range limits were not verified.
  - L-E: no map exploration, because PoIs or sensors are on known maps. DISC: no.
- **Code.** None found.
- **Verdict.** (b) must-cite, next to the already-covered truck–drone RL papers (Cui TR-E 2024, Peng TR-E 2025). Together they show that *learned physical carrier–passenger deploy/recover decisions* exist. MASCOT's distinction has three parts:
  - peer-to-peer docking among modules that changes *carrying capability, sensing, communication and the number of decision makers*;
  - tasks discovered by exploring an unknown room;
  - 1–3 m radio with merge-on-contact knowledge.

  Not a baseline: the domain is too specific and no code was found.

### R3. MoRoCo: online team resizing during exploration under restricted communication — (b) must-cite
- **Ref.** Zhuoli Tian, Yanze Bao, Yuyang Zhang, Meng Guo, "MoRoCo: An Online Topology-Adaptive Framework for Multi-Operator Multi-Robot Coordination under Restricted Communication", arXiv [2508.07657](https://arxiv.org/abs/2508.07657) (Aug 2025, "Submitted to IEEE T-RO"). Project page: [zl-tian.github.io/MoRoCo](https://zl-tian.github.io/MoRoCo/). Verification: AB.
- **Setting.** Fleets explore communication-restricted environments (subterranean, search and rescue) while serving human operators' time-critical requests. A latency-bounded intermittent-communication backbone guarantees a prescribed delay. A **detach-and-rejoin mechanism enables online team resizing and topology reconfiguration**. Request-consistent communication subgraphs jointly assign robot roles, positions and communication topology, and they can be decomposed and recomposed using only local communication. The framework extends to heterogeneous fleets, multiple teams and robot failures. Evaluated in human-in-the-loop simulation and hardware.
- **MASCOT criteria.**
  - Engineered (no learning).
  - L-C: no, though logical team split/merge is decided online by the planner.
  - COMM: yes (short-range ad-hoc). HET: extendable. PHYS: no. DISC: partial (exploration).
- **Code.** No repository found; the project page has a template placeholder.
- **Verdict.** (b) must-cite. It shows that *engineered online team split/merge during exploration under restricted communication* is a 2025 capability. MASCOT's novelty there is the *learning* and the *physical* coupling, not the split/merge as such.

### R4. SLEI3D and CoCoPlan (Meng Guo lab, PKU): engineered explore-identify-serve under limited communication — (b) must-cite; (a-optional) engineered baseline
- **Refs.**
  - Junfeng Chen, Yuxiao Zhu, Xintong Zhang, Bing Luo, Meng Guo, "SLEI3D: Simultaneous Exploration and Inspection via Heterogeneous Fleets under Limited Communication", *IEEE T-ASE* (OpenAlex lists 2025 early access; the lab page lists 2026), DOI [10.1109/TASE.2025.3643166](https://doi.org/10.1109/TASE.2025.3643166); arXiv [2601.00163](https://arxiv.org/abs/2601.00163). Verification: AB + FT\*.
  - Xintong Zhang, Junfeng Chen, Yuxiao Zhu, Bing Luo, Meng Guo, "CoCoPlan: Adaptive Coordination and Communication for Multi-robot Systems in Dynamic and Unknown Environments", *IEEE RA-L* 11(3):3270–3277, 2026, DOI [10.1109/LRA.2026.3656769](https://doi.org/10.1109/LRA.2026.3656769); arXiv [2601.10116](https://arxiv.org/abs/2601.10116). Verification: AB + arXiv journal-ref.
  - Same lab, weaker relevance: FlyKites (ICRA 2025, arXiv [2509.15807](https://arxiv.org/abs/2509.15807)) and BodyGuards (ICRA 2026, arXiv [2603.15108](https://arxiv.org/abs/2603.15108)), both on human-centric exploration or escort under limited communication. Verification: MD.
- **Setting.**
  - **SLEI3D.** Explorers (long-range lidar) map the environment and *detect areas of interest online*. Inspectors (close-range camera) inspect them. Communication only works through ad-hoc links within range r₀ and line of sight. Two protocols:
    - intermittent meetings between the ground station and subgroups, scheduled using predicted task-completion times;
    - proactive meetings inside a subgroup, where the explorer decides when and where to meet inspectors based on the features it has detected.

    The ground station forms subgroups and reassigns them as boxes of the map complete or robots fail. Multi-layer, multi-rate replanning. Up to 48 robots in simulation and 7 in hardware.
  - **CoCoPlan.** Branch-and-bound jointly encodes task assignments and team-wise communication events, deciding *when, where and how* to re-establish global connectivity. An adaptive objective trades task efficiency against communication latency. Reported +22.4 % task completion and −58.6 % communication overhead against the state of the art, scaling to 100 robots, with hardware tests in 2D and 3D.
- **MASCOT criteria.** Both are engineered, so no L-E or L-C. COMM: yes (range and line of sight). HET: yes in SLEI3D (explorer vs inspector). DISC: yes in SLEI3D, since areas of interest are found online. PHYS: no.
- **Code.**
  - SLEI3D: repo [JunfengChen-robotics/SLEI3D](https://github.com/JunfengChen-robotics/SLEI3D) exists, but its README says the code is "coming soon". No licence.
  - CoCoPlan: no code found.
- **Verdict.**
  - (b) must-cite. SLEI3D is the closest *engineered* structural analogue of MASCOT's explore-and-identify by scouts, serving by capable units, and meet-to-share under a short radio.
  - (a-optional) if a reviewer asks for a modern engineered intermittent-communication coordinator, CoCoPlan or SLEI3D's proactive-meeting rule could replace or complement **BP (Bramblett et al. 2022 Preplanned)** in guide §3.6. This is feasible only if code appears; otherwise it means reimplementing branch-and-bound, which is effortful.

### R5. Self-organizing nervous systems (SoNS) — (b) must-cite next to MNS
- **Ref.** Weixu Zhu, Sinan Oğuz, Mary Katherine Heinrich, Michael Allwright, Mostafa Wahby, Anders Lyhne Christensen, Emanuele Garone, Marco Dorigo, "Self-organizing nervous systems for robot swarms", *Science Robotics* 2024, DOI [10.1126/scirobotics.adl5161](https://doi.org/10.1126/scirobotics.adl5161); arXiv 2401.13103. Verification: AB.
- **Setting.** A swarm architecture based on a self-organised hierarchy. "A robot swarm consisting of n independent robots could transform into a single n-robot SoNS and then into several independent smaller SoNSs". The structure is logical, a temporary dynamic hierarchy. It was shown on a real heterogeneous aerial-ground swarm in missions that include binary decisions and search and rescue, with up to 250 robots in simulation and fault tolerance.
- **MASCOT criteria.** Engineered. The number of decision makers changes through merge and split, but the merging is logical rather than physical. HET: yes. COMM: local.
- **Verdict.** (b) must-cite. It is the logical successor of the already-covered Mergeable Nervous Systems (Nat. Commun. 2017). MNS and SoNS together are the engineered precedent for "merging changes the number of independent decision makers".

### R6. Butler & Hollinger: mothership–passenger coordination under communication constraints — (b)
- **Refs.**
  - Nathan L. Butler, Geoffrey A. Hollinger, "Hybrid Decentralization for Multi-Robot Orienteering with Mothership-Passenger Systems", *ICRA 2025*, DOI [10.1109/ICRA55743.2025.11127613](https://doi.org/10.1109/ICRA55743.2025.11127613). Verification: MD + SN.
  - Nathan L. Butler, Geoffrey A. Hollinger, Xi Yu, Prajjwal Dutta, Atsuhiro Muto, Jessica C. Garwood, "Multi-robot coordination for underwater Mothership–Passenger systems", *Frontiers in Robotics and AI* 13:1799672, 2026, DOI [10.3389/frobt.2026.1799672](https://doi.org/10.3389/frobt.2026.1799672). Verification: AB.
- **Setting.** A capable mothership deploys and coordinates many low-cost passenger robots over low-bandwidth acoustic links. The ICRA paper formulates a stochastic multi-agent orienteering problem and solves it with a hybrid of centralised planning and decentralised MCTS. The Frontiers paper adds "a learned policy on a Mothership vehicle that adaptively configures individual robot priorities". It was field-tested on an inland lake.
- **MASCOT criteria.**
  - Mostly engineered. The learned part is priority shaping, not composition.
  - PHYS: a marsupial deployment exists, but deploy/recover is not the decision being optimised (abstract level).
  - COMM: yes.
- **Verdict.** (b). It comes from Teamformer's own lab (OSU RDML), so cite it to show awareness of that group's marsupial line. It is not a baseline.

### R7. Sebok & Tanner: planned physical coupling that unlocks capabilities — (b) must-cite
- **Ref.** Michael A. Sebok, Herbert G. Tanner, "Cooperative planning for physically interacting heterogeneous robots", *Frontiers in Robotics and AI* 11, 2024, DOI [10.3389/frobt.2024.1172105](https://doi.org/10.3389/frobt.2024.1172105) ([PMC10966116](https://pmc.ncbi.nlm.nih.gov/articles/PMC10966116/)). Verification: FT\*.
- **Setting.** Small heterogeneous teams in which members act alone or *physically interact* to enable tasks that no single modality can do. Hybrid automata include a *join* operation that "exposes new behaviors" when robots couple. Planning uses a modified A* guided by continuous dynamics. Two case studies:
  - a ground robot and an aerial vehicle couple to overcome obstacles;
  - a wheeled UGV and a walking UGV join magnetically into a mobile manipulator.
- **MASCOT criteria.** Planned; no learning, exploration or allocation. PHYS: yes, and coupling changes capability. HET: yes.
- **Verdict.** (b) must-cite. It is the cleanest recent engineered statement of MASCOT's premise that physical coupling changes the team's capability set.

### R8. Rossano, Lim, How: allocation that pre-positions capabilities near uncertain tasks — (b); (a-optional) for the allocation layer
- **Ref.** Ben Rossano, Jaein Lim, Jonathan P. How, "Uncertainty-Aware Multi-Robot Task Allocation With Strongly Coupled Inter-Robot Rewards", arXiv [2509.22469](https://arxiv.org/abs/2509.22469) ("accepted to IROS 2026"). Verification: AB.
- **Setting.** Heterogeneous teams face tasks whose requirements are uncertain. An auction with a strongly coupled reward places robots that may be needed *near* uncertain tasks while they stay productive elsewhere. It also exploits the delay between encountering a condition and confirming the needed capability. Disaster-relief simulations report up to +15 % expected mission value over redundancy-based methods and +18 % over reactive ones.
- **MASCOT criteria.** Engineered. HET: yes. DISC: partial (requirements are revealed). COMM: not modelled at abstract level.
- **Verdict.** (b) cite. It is the closest engineered analogue to MASCOT's "C prestages near unidentified boxes" and to tier uncertainty (tier 1–2 needs {H,A}; tier 3 needs {H,C,A}). (a-optional): as an engineered allocation comparator it is cheaper than CoCoPlan, but no code was found.

### R9. LLM/VLM composition and subgroup decisions, 2025–2026 — (b)
- **EFLUX.** Jinyuan Zhang, Yuwei Wu, Guangyao Shi, Jonathan Diller, Gaurav S. Sukhatme, Vijay Kumar, "EFLUX: Elastic Multi-Robot Formation Navigation and Adaptation with Agentic LLMs", arXiv [2607.12050](https://arxiv.org/abs/2607.12050) (Jul 2026). AB.
  - An LLM reasons jointly over formation *deformation* (scaling, shearing) and *reconfiguration* (splitting into subgroups and merging back), with a closed-loop generate, verify and correct pipeline. Sim and hardware.
  - No training, tasks, exploration or capabilities. It is the LLM counterpart of the already-covered STAF (CoRL 2025).
- **CLiMRS.** Siqi Song, Xuanbing Xie, Zonglin Li, Yuqiang Li, Shijie Wang, Biqing Qi, "Leveraging Adaptive Group Negotiation for Heterogeneous Multi-Robot Collaboration with Large Language Models", arXiv [2602.06967](https://arxiv.org/abs/2602.06967) (v1 Dec 2025, under review). AB.
  - One LLM per robot. A proposal planner *dynamically forms subgroups*, and subgroup managers run perception-driven discussions.
  - Introduces the CLiMBench assembly benchmark and reports +40 % efficiency on complex tasks.
  - Code: [song-siqi/CLiMRS](https://github.com/song-siqi/CLiMRS) (no licence file).
- **Partial delegation orchestrator.** Maria G. Mendoza, Victoria M. Tuck, Zachary Ravichandran, Shankar Sastry, George J. Pappas, "Persistent LLM Orchestration of Heterogeneous Robot Teams via Partial Delegation to Multi-Agent Protocols", arXiv [2610.15224](https://arxiv.org/abs/2610.15224) (Oct 2026). AB.
  - The LLM orchestrator *chooses which subset of robots* runs an autonomous multi-agent exploration or coverage protocol and which get detailed subtasks.
  - Urban search and rescue with spreading fire: 98 % vs 89 % of civilians rescued, with six times fewer tokens.
- **Air-ground language missions.** Fernando Cladera, Zachary Ravichandran, Jason Hughes, Varun Murali, Carlos Nieto-Granda, M. Ani Hsieh, George J. Pappas, Camillo J. Taylor, Vijay Kumar, "Air-Ground Collaboration for Language-Specified Missions in Unknown Environments", *IEEE Trans. Field Robotics* 2025, DOI [10.1109/TFR.2025.3584019](https://doi.org/10.1109/TFR.2025.3584019); arXiv [2505.09108](https://arxiv.org/abs/2505.09108). AB.
  - An LLM planner works over semantic-metric maps that a UAV and a UGV build online and share opportunistically under intermittent communication. Navigation at up to kilometre scale.
- **Verdict.** (b) for all four. They are prompt-only or LLM-orchestrated, not trained, with no physical coupling. They extend the LLM row of the survey (DEXTER-LLM, COMRES-VLM/LLM-MCoX, DynaHMRC, SayCoNav and others, already covered).

### R10. CT-TAPF: team formation for items that need several agents — (b)
- **Ref.** Ning Zhou, Nikolai W. F. Bode, Edmund R. Hunt, "Multi-Agent Cooperative Transportation: Optimal and Efficient Task Allocation and Path Finding", *Proc. AAMAS 2026*, DOI 10.65109/WZSB2882; arXiv [2605.16097](https://arxiv.org/abs/2605.16097). AB.
- **Setting.** Formalises cooperative transportation TAPF, which combines *team formation*, task assignment and collision-free paths for items that need several agents. Contributions:
  - an optimal solver, CT-TCBS, using incremental expansion over team-formation combinations;
  - task-centric suboptimal solvers.

  Tasks are known; there is no learning.
- **Verdict.** (b) cite in the coalition-transport paragraph next to Shibata/Shida (covered). Optionally, it could serve as a known-world oracle reference for the "carry after discovery" sub-problem. It is not a baseline.

### R11. CommHG: learned allocation and communication under limited links — (b)
- **Ref.** Ziqin Yuan, Ruiqi Wang, Baijian Yang, Byung-Cheol Min, "Communication-Aware Heterogeneous Graph Learning for Decentralized Multi-Human Multi-Robot Task Allocation", arXiv [2609.32935](https://arxiv.org/abs/2609.32935) (Sep 2026). AB + FT\*.
- **Setting.**
  - Agents: UAVs and UGVs with type-exclusive tasks, plus human operators.
  - Learning: cooperative PPO (CTDE) learns allocation together with *communication actions*: whether and which operator to query, and a broadcast gate toward robot neighbours.
  - Links: robot–robot links have limited range and out-degree, terrain-dependent loss and delay. Graph features carry the age of evidence.
  - Tasks: released over time with public locations, so there is no exploration. Single-robot tasks.
  - Baselines: Greedy, MAPPO, IPPO, InforMARL, ATA-HRL; up to 16 robots. Benchmark site: [sites.google.com/view/commhg](https://sites.google.com/view/commhg/home).
- **Verdict.** (b) cite for "learned communication gating plus allocation". A related item is Xiong et al., "Communication-Aware Task Allocation for the UAV Swarm via Multiobjective Asynchronous Policy Learning" (CATA), *IEEE T-AES* 2025, DOI [10.1109/TAES.2025.3626306](https://doi.org/10.1109/TAES.2025.3626306) (AB). It learns transmission gating plus allocation, reports −48 % conflicts and −80 % overhead against ACBBA, and includes a 10-UAV search-and-rescue flight.

### R12. Benchmarks and environments not yet in the survey — (b)
| Benchmark | Ref (verified) | Relevance to MASCOT | Code / licence |
|---|---|---|---|
| VIKI-Bench / VIKI-R | Li Kang et al., NeurIPS 2025 D&B, arXiv [2506.09049](https://arxiv.org/abs/2506.09049) (AB) | Level 1 is **agent activation**, i.e. choosing which embodiments to use for a task; VLM + RL fine-tuning | [MARS-EAI/VIKI-R](https://github.com/MARS-EAI/VIKI-R), Apache-2.0 |
| CARIC | Muqing Cao et al., IEEE Robotics & Automation Magazine 2025, DOI [10.1109/MRA.2025.3584341](https://doi.org/10.1109/MRA.2025.3584341); arXiv [2501.06566](https://arxiv.org/abs/2501.06566) (AB) | Heterogeneous multi-UAV exploration, inspection and task allocation benchmark (CDC 2023, IROS 2024 competitions) | [ntu-aris/caric](https://github.com/ntu-aris/caric), MIT |
| MAexp | Shaohao Zhu et al., ICRA 2024, DOI [10.1109/ICRA57147.2024.10611573](https://doi.org/10.1109/ICRA57147.2024.10611573); arXiv [2404.12824](https://arxiv.org/abs/2404.12824) (AB) | RL multi-agent exploration platform; several MARL algorithms, arbitrary team sizes and robot types | [COAI-Lab/MAexp](https://github.com/COAI-Lab/MAexp), MIT |
| JaxRobotarium | Shalin Anand Jain, Jiazhen Liu, Siva Kailas, Harish Ravichandar, CoRL 2025 (per arXiv comment), arXiv [2505.06771](https://arxiv.org/abs/2505.06771) (MD) | JAX MARL training plus Robotarium deployment. Teamformer's hardware runs used the Robotarium | [GT-STAR-Lab/JaxRobotarium](https://github.com/GT-STAR-Lab/JaxRobotarium), MIT |
| SMACv2 | Benjamin Ellis, Jonathan Cook, Skander Moalla, Mikayel Samvelyan, Mingfei Sun, Anuj Mahajan, Jakob Foerster, Shimon Whiteson, NeurIPS 2023 D&B, arXiv 2212.07489 (MD via OpenAlex) | Randomised unit types and team compositions: a generic "variable composition" benchmark | [oxwhirl/smacv2](https://github.com/oxwhirl/smacv2), MIT |
| Fluid LBF / PuddleBridge | R1 | Endogenous team size, coalition foraging, stacking coupling | no code |
| CommHG benchmark, CLiMBench, MAT2-THOR (Scale-Plan, arXiv [2603.08814](https://arxiv.org/abs/2603.08814)) | R11, R9; Scale-Plan AB | Heterogeneous allocation or LLM planning benchmarks | site / GitHub (CLiMRS) |

None models docking or capability-changing coupling. MASCOT's environment, a fast simulator plus MuJoCo, remains the only test bed with that property.

### R13. Physical-reconfiguration systems and precedents, 2024–2026 (motivation / related hardware) — (b)
- **FloatForm.** Wei Wang, Niklas Hagemann, Alejandro González-García, Carlo Ratti, Daniela Rus, "Self-reconfiguring modular robotic boats", *Nature Communications* 17, 2026, DOI [10.1038/s41467-026-74527-6](https://doi.org/10.1038/s41467-026-74527-6). AB + Crossref MD.
  - Boats self-assemble, reconfigure and travel as larger assemblies using hybrid coordination (distributed controllers plus a minimalist central planner).
  - Engineered shape reconfiguration; no task-level decision on when to reconfigure.
- **Robotic fish swarms.** Bowen Si, Liyao Chang, Shuai Li, Zhenyu Ding, G. M. Xie, "Self-reconfigurable robotic fish swarms: Collective achievement of diverse locomotion and challenging aquatic tasks", *Science Advances* 2026, DOI [10.1126/sciadv.adz2458](https://doi.org/10.1126/sciadv.adz2458). AB.
  - Electropermanent-magnet assembly and disassembly gives both connection *and intermodule communication*. Assembled configurations beat individual units in stability, speed, efficiency and multimodal locomotion, and they also navigate, manipulate obstacles and transport objects.
  - A good citation for "docking changes locomotion and communication". Decisions are not learned at abstract level.
- **Marsupial ramp robot.** Christyan Cruz Ulloa, Javier Álvarez, Jaime del Cerro, Antonio Barrientos, "Vision-based collaborative robots for exploration in uneven terrains", *Mechatronics* 2024, DOI [10.1016/j.mechatronics.2024.103184](https://doi.org/10.1016/j.mechatronics.2024.103184). AB.
  - Two robots in a marsupial configuration: a ramp robot lets the explorer climb terrain it could not otherwise reach during search-and-rescue exploration. A state machine decides when.
  - An engineered precedent for "physical cooperation unlocks access while exploring".
- **Planetary heterogeneous DRL team.** Andrew L. Barth, Ou Ma, "Cooperative behavior of a heterogeneous robot team for planetary exploration using deep reinforcement learning", *Acta Astronautica* (2024, online 2023), DOI [10.1016/j.actaastro.2023.11.014](https://doi.org/10.1016/j.actaastro.2023.11.014). SN.
  - A grid-world exploration mission for a lander, a rover and small agile robots, trained with a common reward. No composition decision is visible in the abstract.
- **Recompositional robotics.** Steven Swanbeck, Jonathan Salfity, Corrie Van Sice, Robert Blake Anderson, Mitch Pryor, "Recompositional Robotics: Cross-Domain, Open-set, and Lifelong Modularity Beyond Morphology", arXiv [2609.37734](https://arxiv.org/abs/2609.37734) (IROS 2026 Workshop on Reconfigurable Modular Robots). AB.
  - Position paper: reconfiguration should change capability across kinodynamics, perception, compute and coordination. It names "integration span" and "integration inertia".
  - Useful framing for MASCOT's coupling of capability, sensing, communication and the number of decision makers.
- **Fallible coupling (transport domain).** Jiahui Yu, Yang Chen, Linbo Li, Xiaolei Wang, "Modeling Modular Vehicle-Based Bus Systems Considering Coupling Failure Risk", *J. Transportation Engineering Part A* 2026, DOI [10.1061/JTEPBS.TEENG-9816](https://doi.org/10.1061/JTEPBS.TEENG-9816). AB.
  - In-motion coupling of modular buses can fail, and this is modelled analytically.
  - The only verified 2026 item that models *failure-prone coupling* explicitly. Cite if MASCOT stresses "costly and fallible reconfiguration".

### R14. Smaller related items, cite optional — (b-weak)
- **Learned cooperative transport, Shibata/Matsubara family.** Yusei Naito, Takamitsu Jimbo, Tadashi Odashima, Takamitsu Matsubara, "Task-priority Intermediated Hierarchical Distributed Policies: Reinforcement Learning of Adaptive Multi-robot Cooperative Transport" (TIHDP), *IEEE/SICE SII 2025*, DOI [10.1109/SII59315.2025.10870944](https://doi.org/10.1109/SII59315.2025.10870944); arXiv 2404.02362. AB.
  - Hierarchical MARL that combines task allocation, dynamic task priority and control, for varying numbers of robots and objects.
- **Engineered rendezvous under restricted communication.**
  - Matthew A. Schack, John G. Rogers, Neil T. Dantam, "The Sound of Silence: Exploiting Information From the Lack of Communication", *IEEE RA-L* 2024, DOI [10.1109/LRA.2024.3410158](https://doi.org/10.1109/LRA.2024.3410158). AB. Uses the *absence* of messages to estimate where disconnected teammates are; up to +87 % on exploration tasks.
  - Matteo Luperto, Mauro Tellaroli, Michele Antonazzi, Nicola Basilico, "Multi-robot rendezvous in communication-restricted unknown environments via backtracking and semantic frontier-based exploration", *RAS* 2025, DOI [10.1016/j.robot.2025.105137](https://doi.org/10.1016/j.robot.2025.105137). AB.
  - Khattiya Pongsirijinda et al., "MEF-Explore: Communication-Constrained Multi-Robot Entropy-Field-Based Exploration", *IEEE T-ASE* 2025, DOI [10.1109/TASE.2025.3575237](https://doi.org/10.1109/TASE.2025.3575237); arXiv [2505.23376](https://arxiv.org/abs/2505.23376). AB. Entropy terms trigger implicit rendezvous for map merging.
- **Learned virtual dynamic grouping in MARL (category 4, no bodies).**
  - Chiqiang Liu, Dazi Li, "HYGMA: Hypergraph Coordination Networks with Dynamic Grouping for Multi-Agent Reinforcement Learning", *ICML 2025*, PMLR 267 ([proceedings](https://proceedings.mlr.press/v267/liu25af.html)) (MD + proceedings summary). Spectral clustering of agents' state histories gives the groups.
  - Qingxu Fu, Tenghai Qiu, Jianqiang Yi, Zhiqiang Pu, Xiaolin Ai, "Self-Clustering Hierarchical Multi-Agent Reinforcement Learning With Extensible Cooperation Graph" (HCGL), *IEEE TETCI* 2024, DOI [10.1109/TETCI.2024.3449873](https://doi.org/10.1109/TETCI.2024.3449873); arXiv 2403.18056 (AB). Learned graph operators re-cluster agents.
  - Farshid Nooshi, Suining He, "Multi-Agent Reinforcement Learning for Dynamic Mobility Resource Allocation with Hierarchical Adaptive Grouping" (HAG-PS), UrbComp 2025, arXiv [2507.20377](https://arxiv.org/abs/2507.20377) (MD + SN). Its groups split and merge for parameter sharing only.
- **RL-guided coalition formation, logistics.** Yuze Zhou, Jingliang Sun, Junzhi Li, Jianxin Zhong, Zihan Wang, Teng Long, "Heterogeneous AAV Logistics Task Allocation: A Reinforcement Learning Enhanced Overlapping Coalition Formation Game Approach", arXiv [2605.26471](https://arxiv.org/abs/2605.26471) (May 2026). AB.
  - A transformer SAC guides coalition updates in an overlapping coalition-formation potential game for stochastic orders. No exploration.
- **Onboard learned replanning on a Raspberry Pi.** Elim Kwan, Rehman Qureshi, Liam Fletcher, Colin Laganier, Victoria Nockles, Richard Walters, "Onboard Mission Replanning for Adaptive Cooperative Multi-Robot Systems", *IEEE RA-L* 10(12):13225–13232, 2025, arXiv [2506.06094](https://arxiv.org/abs/2506.06094). AB.
  - A GAT encoder-decoder for multi-TSP replanning, 85–370× faster than LKH3 on embedded hardware.
  - Relevant only to MASCOT's onboard-Pi constraint.

---

## 2. Category view (what each requested category yielded)

| # | Category | New and relevant (verdict) | Comment |
|---|---|---|---|
| 1 | Learned team/coalition formation with exploration or unknown tasks | R1 Fluid-Agent RL (b, risk); R8 Rossano et al. (b / a-opt); R14 Zhou 2605.26471 (b-weak) | No new learned *exploration + coalition* work beyond the covered set (CATMiP, IAOM, Bezerra, DISPATCH, Zhu, NCADRL4TEA, HIG-SAR, …) |
| 2 | Reconfigurable, modular, self-assembling or marsupial teams deciding split/merge/dock | R2 GARL/HADRL-VCS (b, risk); R3 MoRoCo (b); R5 SoNS (b); R6 Butler & Hollinger (b); R7 Sebok & Tanner (b); R13 hardware (b) | Learned + physical exists only in carrier–passenger form (R2, plus covered truck–drone RL), always with known maps |
| 3 | Heterogeneous exploration + allocation under limited communication, with learning | R11 CommHG and CATA (b) | The learned ones have no task discovery; the discovery ones (R4) are engineered |
| 4 | MARL with dynamic agent sets / merging | R1 Fluid-Agent RL (b); R14 HYGMA, HCGL, HAG-PS (b-weak) | Only R1 changes the *set of decision makers*, and only by spawning |
| 5 | Cooperative transport or foraging with coalitions and discovery | R10 CT-TAPF (b); R14 TIHDP (b-weak) | No new learned "discover-then-coalition-carry" work |
| 6 | Follow-ups or citations of Teamformer and CATMiP | none | OpenAlex: Teamformer 0 citers; CATMiP (RAS) 3, all irrelevant. Semantic Scholar was blocked (HTTP 429) |
| 7 | LLM/VLM team formation with exploration, 2025–2026 | R9 EFLUX, CLiMRS, Mendoza et al. 2610.15224, Cladera T-FR 2025 (b) | All prompt-based; none trains a composition policy or models physical coupling |
| 8 | Benchmarks and environments | R12 VIKI-Bench, CARIC, MAexp, JaxRobotarium, SMACv2 (+ CommHG, CLiMBench) (b) | None has capability-changing docking |

---

## 3. Implications for the paper

**Novelty wording.** The defensible claim stays a conjunction. The new items add four statements that should *not* be made:
- "First to learn decisions that change the number or composition of agents". Fluid-Agent RL (AAMAS 2026) does this by spawning. Teamformer, HOLA and PLATO do logical versions.
- "First learned physical split/merge or deploy/recover in a heterogeneous team". GARL (ICDE 2023), HADRL-VCS (TMC 2026), and the covered truck–drone RL papers do this on known maps.
- "First online team split/merge during exploration under restricted communication". MoRoCo (2025) and SoNS (2024) do this with engineered methods.
- "First to model that physical coupling changes capability". Sebok & Tanner (2024) plan it; Fluid-Agent RL's PuddleBridge is a toy version.

Suggested wording:
> To our knowledge, MASCOT is the first to *learn*, decentrally and asynchronously, when heterogeneous modules should physically dock or part, where docking simultaneously changes carrying capability, sensing, wired communication and the number of decision makers, while the team explores an unknown room to discover and identify its tasks under 1–3 m radio with knowledge merged on contact, and where reconfiguration takes time and can fail.

**Related-work paragraphs to add or extend.**
- **Learned physical structure change:** GARL and HADRL-VCS alongside Cui/Peng truck–drone, Liu TR-B modular buses, and the coupling-failure risk paper (Yu et al. 2026).
- **Endogenous team size in MARL:** Fluid-Agent RL, plus the covered HOLA, PLATO, CIAO and PC3D.
- **Engineered split/merge under communication limits:** MoRoCo, SoNS (with MNS), SLEI3D, CoCoPlan and Butler & Hollinger.
- **Coupling unlocks capability:** Sebok & Tanner, robotic fish swarms, FloatForm and Cruz Ulloa.
- **LLM composition:** EFLUX, CLiMRS, Mendoza et al. and Cladera et al.

**Baselines.**
- No change to the must set (T, C, M, PL).
- Optional additions, only if a reviewer asks and code exists:
  - an engineered intermittent-communication coordinator in place of or next to BP: SLEI3D (code "coming soon") or CoCoPlan (code not found);
  - an uncertainty-aware prestaging auction (Rossano et al.) for the allocation layer.
- Fluid-agent environments would be a cheap generality testbed if their code is released.

---

## 4. Search audit trail

- **arXiv search** (curl + parser, `searchtype=abstract`, newest first, plus a few `searchtype=all` and `searchtype=author` runs): about 105 queries. Each hit was flagged covered or new against the existing notes; hit lists are in the session scratchpad. Query families:
  - team or coalition formation × RL or robots;
  - dynamic coalition; team composition; role assignment; subteam;
  - self-reconfigurable / modular / marsupial / mothership / carrier–passenger / split-and-merge / physically connect / docking / self-assembly;
  - agent fusion / merging agents / variable or dynamic number of agents / open MAS / dynamic team;
  - cooperative transport / foraging / level-based foraging;
  - intermittent / limited / communication-constrained × exploration or allocation;
  - LLM, VLM or language-model team formation, coalition and subgroup;
  - benchmarks;
  - venue strings (IROS / CoRL / RSS / ICRA 2026);
  - authors: Farjadnasab, Sirouspour, Boehme, Bezerra, Sartoretti, Bezzo, Ravichandar.
- **Web search:** about 35 queries, standard and extended, over the eight categories and specific labs (OSU RDML, PKU Meng Guo, BIT Chi Harold Liu).
- **OpenAlex forward citations** (filter `cites:`, works from 2024-06 on), 20 seeds:
  - Teamformer (0 citers) and CATMiP (3);
  - Bezerra RA-L 2025 (17) and IR2 (16);
  - HetMRTA (64) and Dai ICRA 2024 (17);
  - Butler & Hays 2015 and two Butler variants;
  - Bramblett IROS 2022 (23) and Zhu T-ASE 2025 (8);
  - Lee/Best/Hollinger marsupial and Liu TR-B 2024 (18);
  - MNS (85) and SoNS (34);
  - CASH (0 in OpenAlex), IAOM (1), DynaHMRC (0), Sebok & Tanner (1);
  - Shibata IFAC 2023 (16), Proactive Collaboration (1), STAF (0).
- **OpenAlex keyword search** (title + abstract, 2024 on): 10 queries.
- **GitHub API:** checked repos and licences (Teamformer MIT; CATMiP no licence; SLEI3D, CLiMRS and VIKI-R as listed) and Teamformer/CATMiP forks.
- **Blocked or not used:**
  - Semantic Scholar API returned HTTP 429 on every try.
  - Google Scholar was not used (bot checks).
  - IEEE Xplore was reached only through DOIs and OpenAlex.
  - The IROS 2026 program page renders in JavaScript and could not be read.
  - Several paywalled journal abstracts (ScienceDirect 403) came only from snippets; Barth & Ma is marked SN.

## 5. Screened and excluded (c), one line each

| Work | Why excluded |
|---|---|
| Garces, Castro, Haimovich, Crowe, Gil, arXiv [2608.21554](https://arxiv.org/abs/2608.21554) | Rollout assignment for a hospital service fleet with fleet-composition selection; no exploration, coupling or communication limits |
| "Mothership" refuse collection, Wang et al., arXiv [2610.22461](https://arxiv.org/abs/2610.22461) | Engineered truck plus two re-docking carts; discrete-event study of stop radius vs fleet size |
| Mendoza, Su, Ferguson, Sastry, arXiv [2604.11954](https://arxiv.org/abs/2604.11954) | Game-theoretic dynamic MRTA (IBR) with hub-based sensing; drone delivery; not learned, no coupling |
| HGAM (Hu et al.), arXiv [2501.14488](https://arxiv.org/abs/2501.14488) | Mission and charging UAV MADDPG; no composition |
| LLM-HBT, arXiv [2510.09963](https://arxiv.org/abs/2510.09963); HEART, arXiv [2606.25404](https://arxiv.org/abs/2606.25404); LAN2CB, arXiv [2507.16068](https://arxiv.org/abs/2507.16068) | LLM task or behaviour-tree generation; no team formation under exploration |
| Shapley/Banzhaf Machines (Wang, Li, Kaski, Lawry; NeurIPS 2026), arXiv [2611.03301](https://arxiv.org/abs/2611.03301) | Open-MAS value learning (ad hoc teamwork); no robotics composition decision |
| Weiner & Korpan, arXiv [2610.27504](https://arxiv.org/abs/2610.27504) | Robot–task suitability scoring study (IROS 2026 FM-MRS workshop) |
| SMaRT-Tug (Sartoretti lab), arXiv [2609.07445](https://arxiv.org/abs/2609.07445) | MAPPO tugboat pushing control; fixed team |
| PAINT, arXiv [2604.12852](https://arxiv.org/abs/2604.12852); DeReCo, arXiv [2603.08111](https://arxiv.org/abs/2603.08111) | Learned cooperative transport or grasp control; no discovery or allocation |
| HAMSAR, IEEE T-AES 2026, DOI [10.1109/TAES.2026.3733919](https://doi.org/10.1109/TAES.2026.3733919) | Engineered multi-UAV radiation-source search with multihop communication and auction allocation; no heterogeneity stated, no coupling |
| Wróbel, Owczarek, Pęszor, Applied Sciences 2026, DOI [10.3390/app16157448](https://doi.org/10.3390/app16157448) | IPPO homogeneous vs heterogeneous team study for sequential SAR; no composition decision |
| Chen, Liu, Cai, RA-L 2026, DOI [10.1109/LRA.2026.3675926](https://doi.org/10.1109/LRA.2026.3675926) | DRL USV exploration fused with UAV priors; fixed roles |
| Wu & Wei, Drones 2026, DOI [10.3390/drones10060453](https://doi.org/10.3390/drones10060453) | Rule- or LLM-based formation split/merge for navigation; weaker than EFLUX |
| Kaminka & Douchan; Inoue et al. SII 2026; Mandal et al. RA-L 2026 (arXiv 2509.08242); Rubio et al. 2604.01213; LLM-Guided Self-Organizing Teams 2603.04762 | Already in the existing notes (re-confirmed, not re-listed) |
| Barth & Ma's DFKI sibling: Suresh et al., Eng. Proc. 2025, DOI [10.3390/engproc2025090112](https://doi.org/10.3390/engproc2025090112) | Software framework for planetary teaming; no learning or composition |
| Mix of UAV crowdsensing and MEC MARL (AGCo-MATA 2504.17409; HRL4AG 2602.12913) | Allocation or dispatch with known tasks; HRL4AG is truck–drone style delivery (cite under logistics only if needed) |
