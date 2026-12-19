# Multi-robot task allocation and coalition formation for heterogeneous teams: related work and candidate baselines for MASCOT's decision side

Scope note: this file covers the decision side (who does what, which coalitions form, when). It does not cover exploration, which another researcher handles. Verification levels used below:
- **FT**: full text read in this session.
- **FT\***: full text read through a summarising fetch, so treat the numbers as second-hand.
- **AB**: abstract or README only.
- **MD**: metadata (title, venue, year, DOI) checked against Crossref, OpenAlex or Semantic Scholar, but the content was not read.

When a claim about content comes from general knowledge and was not read here, it is marked "(unverified this session)".

How MASCOT's own fast simulator is set up: `research/fastsim_20261021/sim.py`. Its event-level `Env` already gives each unit a list of candidate options (`WAIT`, `EXPLORE`, `INSPECT`, `ACQUIRE`, `DELIVER`, `RENDEZVOUS`, `RALLY`, `FORM`, `MERGE`). It also has these switches: `comm_range`, `known` (privileged box knowledge), `share_plans` (sharing intentions on contact) and `reconfig='primitive'|'form'`. A rollout planner (`plan_baseline.py`) is the same-abstraction planning baseline. Every baseline below can be written as a chooser over that option list, so the adaptations proposed below plug into this interface.

## Q1. Learned coalition formation and heterogeneous MRTA: what exists, what each compared against, whether code is public

### Takeaway
The closest learned work is Dai et al.'s HetMRTA (RA-L 2025). It solves ST-MR-TA with element-wise-summed capability vectors, coalitions that form and disband, asynchronous decentralised task choice made whenever an agent finishes a task, and a makespan objective. Its code is open. However, it assumes a known task set and global broadcast, and its coalitions are logical (agents meet and wait at the task) rather than physically coupled bodies that travel together.

None of the learned works found combines all three of MASCOT's defining features: (i) tasks that have to be discovered, (ii) communication limited to contact, and (iii) coalitions that are physical, cost time to form, and persist across tasks.

The capability-conditioned MARL works (CASH, Howell et al., HetGPPO, HetNet) learn heterogeneous behaviour, but none of them decides coalitions explicitly.

### Cited Findings

#### HetMRTA (Dai, Rai, Chiun, Cao, Sartoretti), verified [FT]
- **Citation, verified.** W. Dai, U. Rai, J. Chiun, Y. Cao, G. Sartoretti, "Heterogeneous Multi-robot Task Allocation and Scheduling via Reinforcement Learning," *IEEE Robotics and Automation Letters* 10(3):2654–2661, March 2025, DOI 10.1109/LRA.2025.3534682 — [Crossref DOI](https://doi.org/10.1109/LRA.2025.3534682); [ADS](https://ui.adsabs.harvard.edu/abs/2025IRAL...10.2654D/abstract).
  - "HetMRTA" is the lab's file label, not the paper's name — [marmotlab PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
  - The GitHub README calls it "RAL 2024", but Crossref gives the issue as March 2025 — [GitHub HeteroMRTA](https://github.com/marmotlab/HeteroMRTA).
- **Code.** https://github.com/marmotlab/HeteroMRTA (Apache-2.0). It uses an attention network, REINFORCE and Ray — [GitHub](https://github.com/marmotlab/HeteroMRTA).
- **Capability model.** Agents belong to species. Each agent has an integer trait vector. A coalition's trait vector is the element-wise sum of its members' vectors. A task can start only when the coalition's sum is at least the task's requirement vector and all assigned agents are present; agents that arrive early must wait. Agents start at, and return to, species depots — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- **Information assumptions.** "decentralized sequential decision-making problem with global communication, allowing agents to broadcast their information." Each agent picks its next task when it finishes the current one, so decisions are naturally asynchronous. Task positions are known, on a normalised [0,1]² domain — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- **Objective and method.**
  - Reward R = −T − W, where T is makespan and W is waiting.
  - A "constrained flashforward" mechanism and a constrained action ordering stop agents opening too many tasks at once, which otherwise causes deadlocks where everyone waits at open tasks.
  - The training baseline reward is POMO-style.
  - Scales to 150 agents, 500 tasks and up to 5 skills — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- **Baselines they used.**
  - CTAS-D: the MILP of Fu et al. T-RO, solved with Gurobi.
  - SAS and TACO: ACO heuristics from Babincsak, Aswale and Pinciroli, MRS 2023.
  - A greedy "closest task I can contribute to" heuristic.
  - Metrics: success rate, makespan, average waiting time (AWT), computation time and ability redundancy, on 50 unseen instances per scenario — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- **Numbers.**
  - Small single-agent binary-requirement (SA-BT) case (9 agents, 3 species, 20 tasks): the exact CTAS-D gives makespan 23.66; RL(g.) 29.00; RL(s.10) 27.19; greedy 32.73; SAS 27.41; TACO 35.07. The exact solver is best on small instances.
  - At 50 agents and 50 tasks, CTAS-D found a solution in 0% of instances within 3600 s, while RL(g.) reached makespan 39.43 against greedy's 46.27.
  - Large scale (200 tasks, 50 agents): RL(s.10) 81.2 against greedy 115.0.
  - Source: [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
  - The authors claim it "closely matches" exact solutions on small instances and is "at least 100 times faster" — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).

#### Dynamic Coalition Formation and Routing (Dai, Bidwai, Sartoretti), verified [AB + README]
- **Citation, verified.** W. Dai, A. Bidwai, G. Sartoretti, "Dynamic Coalition Formation and Routing for Multirobot Task Allocation via Reinforcement Learning," *ICRA 2024*, DOI 10.1109/ICRA57147.2024.10611244 — [OpenAlex/DOI](https://doi.org/10.1109/ICRA57147.2024.10611244).
- **Setting.** Homogeneous robots, where tasks differ only in how many agents are needed to start them (for example, a payload weight sets the coalition size). An attention network sequences movement decisions, and a leader-follower technique is added — [Semantic Scholar abstract via DOI](https://doi.org/10.1109/ICRA57147.2024.10611244).
- **Code.** https://github.com/marmotlab/DCMRTA (MIT). The baselines shipped with it are OR-Tools and CTAS-D — [GitHub DCMRTA](https://github.com/marmotlab/DCMRTA).

#### Learning Policies for Dynamic Coalition Formation (Bezerra, dos Santos, Park), verified [FT\*]
- **Citation, verified.** L. C. D. Bezerra, A. M. G. dos Santos, S. Park, "Learning Policies for Dynamic Coalition Formation in Multi-Robot Task Allocation," *IEEE RA-L* 2025, DOI 10.1109/LRA.2025.3592080, arXiv 2412.20397 — [arXiv](https://arxiv.org/abs/2412.20397); [DOI](https://doi.org/10.1109/LRA.2025.3592080).
- **Setting.**
  - Robots are homogeneous. A task of level l needs l robots (1–3).
  - Tasks spawn over time, either Bernoulli with p ∈ {0.01…0.04} or by instant respawn.
  - View range is 5 cells and communication range 8 cells, on a 20×20 grid with 10 robots (default).
  - Scalability tested up to 1000 robots.
  - Source: [arXiv HTML v3](https://arxiv.org/html/2412.20397v3).
- **Method.** MAPPO with parameter sharing, extended with:
  - spatial action maps: actions are locations, and A* does the motion;
  - intention sharing: planned path, with exponential decay;
  - task revision at every step: changing the chosen task;
  - U-Net actor and critic;
  - built on EPyMARL in a custom "GyMRTA" environment.
  - Source: [arXiv HTML v3](https://arxiv.org/html/2412.20397v3).
- **Baselines.**
  - PCFA (Project Manager-oriented Coalition Formation Algorithm), a market-based method by Oh et al. 2017.
  - Ablations that remove spatial actions, intention sharing and revision.
  - The metric is average episodic reward. The proposed method "consistently outperforms PCFA."
  - Source: [arXiv HTML v3](https://arxiv.org/html/2412.20397v3).
- **Code.** No repository URL was found in the paper text — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3).

#### Learning Locally, Communicating Globally (Shibata et al.), verified [AB + intro]
- **Citation, verified.** K. Shibata, T. Jimbo, T. Odashima, K. Takeshita, T. Matsubara, "Learning Locally, Communicating Globally: Reinforcement Learning of Multi-robot Task Allocation for Cooperative Transport," *IFAC-PapersOnLine* 56(2):11436–11443, 2023 (IFAC World Congress), DOI 10.1016/j.ifacol.2023.10.431, arXiv 2212.02692 — [Crossref DOI](https://doi.org/10.1016/j.ifacol.2023.10.431); [arXiv](https://arxiv.org/abs/2212.02692).
- **Setting.** Multi-object transport where object weights differ and are unknown, so the number of robots needed is unknown.
- **Method.** A structured policy: designed dynamic task priorities shared by global communication, plus a learned decentralised network that decides the timing of coordination (cooperative or independent transport). It is trained with MARL — [arXiv](https://arxiv.org/abs/2212.02692).
- **Baselines.** "compared to other methods … can reduce the transport time." The specific baselines were not extracted — [arXiv](https://arxiv.org/abs/2212.02692).
- **Follow-up.** Shida et al., "RL of MRTA for Multi-object Transportation with Infeasible Tasks," *IEEE/SICE SII 2025*, DOI 10.1109/SII59315.2025.10870902, arXiv 2404.11817. It adds learned exclusion of infeasible tasks to avoid deadlock, with task experiences broadcast from a cloud server — [arXiv](https://arxiv.org/abs/2404.11817).

#### CASH (Fu, Jain, Howell, Ravichandar), verified [FT\*]
- **Citation, verified.** K. Fu, S. A. Jain, P. Howell, H. Ravichandar, "Capability-Aware Shared Hypernetworks for Flexible Heterogeneous Multi-Robot Coordination," arXiv 2501.06058. The arXiv comment says it was accepted at CoRL 2025 (Seoul). **The PMLR volume and page numbers were not verified** — [arXiv](https://arxiv.org/abs/2501.06058).
- **Tasks.** JaxMARL Firefighting (3 robots) and Mining (4 robots), Robotarium Material Transport and Predator-Capture-Prey, and 12-agent scaled variants.
- **Capabilities.** Continuous vectors (speed, payload, sensing radius), with out-of-distribution capability tests — [arXiv HTML v5](https://arxiv.org/html/2501.06058v5).
- **Baselines.**
  - INDV: separate policies, no sharing.
  - RNN-IMP: capabilities implicit.
  - RNN-EXP: capabilities appended to the observation.
  - RNN-ID: agent ID conditioning.
  - Each was trained with QMIX, MAPPO and DAgger.
  - CASH reports higher returns with 60–80% fewer parameters.
  - Source: [arXiv HTML v5](https://arxiv.org/html/2501.06058v5).
- **No explicit coalition formation.** Roles emerge. It "assumes lossless communication between neighboring robots," and observations include the 3 nearest teammates — [arXiv HTML v5](https://arxiv.org/html/2501.06058v5).
- **Code.** A project page exists at https://star-lab.cc.gatech.edu/papers/fu-jain-CASH-CoRL/. A code repository was not confirmed — [arXiv HTML v5](https://arxiv.org/html/2501.06058v5).

#### Generalization via Awareness and Communication of Capabilities (Howell et al.), verified [AB]
- **Citation, verified.** P. Howell, M. Rudolph, R. Torbati, K. Fu, H. Ravichandar, "Generalization of Heterogeneous Multi-Robot Policies via Awareness and Communication of Capabilities," *CoRL 2023*, PMLR 229:2772–2790 — [PMLR](https://proceedings.mlr.press/v229/howell23a.html); arXiv 2401.13127.
- **Finding.** Shared decentralised policies that know and communicate their capabilities achieve adaptive teaming on new teams — [PMLR](https://proceedings.mlr.press/v229/howell23a.html).

#### HetGPPO (Bettini, Shankar, Prorok), verified [FT, grep]
- **Citation, verified.** M. Bettini, A. Shankar, A. Prorok, "Heterogeneous Multi-Robot Reinforcement Learning," *AAMAS 2023* — [OpenAlex record](https://doi.org/10.65109/slob2372); arXiv 2301.07137.
- **Method.** GNN-based PPO (IPPO-style local critics) over a range-based communication graph, trained decentralised and executed decentralised.
- **Baseline.** The main comparison is against its own homogeneous, parameter-shared version, GPPO.
- **Environment.** VMAS tasks such as "Give Way", plus real robots.
- **Code.** https://github.com/proroklab/HetGPPO — [arXiv PDF](https://arxiv.org/abs/2301.07137).

#### HetNet (Seraj et al.), verified [AB]
- **Citation, verified.**
  - E. Seraj et al., "Learning Efficient Diverse Communication for Cooperative Heterogeneous Teaming," *AAMAS 2022* — [OpenAlex](https://doi.org/10.65109/vjxc6483).
  - Extended version: "Heterogeneous Policy Networks for Composite Robot Team Communication and Coordination," *IEEE T-RO* 40:3833–3849, 2024, DOI 10.1109/TRO.2024.3431829 — [Crossref](https://doi.org/10.1109/TRO.2024.3431829).
- **Method.** Heterogeneous graph-attention communication with binarised messages.
- **Claims.** 5.84%–707.65% improvement over the next-best baseline, with 200× less communication — [T-RO abstract](https://doi.org/10.1109/TRO.2024.3431829).
- **No coalition decision.**

#### STRATA (Ravichandar, Shaw, Chernova), verified [AB]
- **Citation, verified.** H. Ravichandar, K. Shaw, S. Chernova, "STRATA: unified framework for task assignments in large teams of heterogeneous agents," *Autonomous Agents and Multi-Agent Systems* (JAAMAS), 2020, DOI 10.1007/s10458-020-09461-y — [DOI](https://doi.org/10.1007/s10458-020-09461-y); arXiv 1903.05149.
- **Content.** A species/trait model. It computes the optimal assignment of species to tasks so that each task's trait requirements are met, models continuous traits with species-level and agent-level variation, and is evaluated in simulation and capture-the-flag — [arXiv 1903.05149](https://arxiv.org/pdf/1903.05149).

#### CTAS-D (Fu et al.), verified [AB]
- **Citation, verified.** B. Fu, W. Smith, D. Rizzo, M. Castanier, M. Ghaffari, K. Barton, "Robust Task Scheduling for Heterogeneous Robot Teams Under Capability Uncertainty," *IEEE T-RO* 39:1087–1105, 2023, DOI 10.1109/TRO.2022.3216068 — [Crossref](https://doi.org/10.1109/TRO.2022.3216068).
- **Content.** Stochastic programming that jointly decides task decomposition, assignment and scheduling. Capabilities are random vectors, and the objective is CVaR.
- **Code.** Linked from the arXiv comment at https://brg.engin.umich.edu/publications/robust-task-scheduling/ — [arXiv 2106.12111](https://arxiv.org/abs/2106.12111).
- **Name.** The HetMRTA paper calls its MILP baseline "CTAS-D [12]" and cites this paper as [12] — [HetMRTA PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).

#### Graph-attention and transformer MRTA (all cite-level)
- **CapAM**, verified [AB]: S. Paul, P. Ghassemi, S. Chowdhury, "Learning Scalable Policies over Graphs for Multi-Robot Task Allocation using Capsule Attention Networks," *ICRA 2022*, DOI 10.1109/ICRA46639.2022.9812370; arXiv 2205.03321.
  - Single-task robots and single-robot tasks only (ST-SR), so no coalitions.
  - Reports more than 10× faster decisions than non-learning online MRTA.
  - Code: https://github.com/adamslab-ub/capam-mrta.
  - Sources: [NSF PAR](https://par.nsf.gov/biblio/10345360); [DOI](https://doi.org/10.1109/ICRA46639.2022.9812370).
  - Extension: S. Paul, S. Chowdhury, *Robotics and Autonomous Systems* 2025, DOI 10.1016/j.robot.2025.105085 — [Crossref](https://doi.org/10.1016/j.robot.2025.105085).
- **ScheduleNet**, verified [AB]: J. Park, S. Bakhtiyar, J. Park, arXiv 2106.03051 (2021).
  - A semi-MDP with makespan reward, a decentralised policy, and type-aware graph attention, applied to mTSP and job-shop scheduling.
  - Venue: only arXiv was confirmed — [arXiv](https://arxiv.org/abs/2106.03051).
- **GATN** (Jose & Zhang), verified [AB]: W. J. Jose, H. Zhang, "Learning for Dynamic Subteaming and Voluntary Waiting in Heterogeneous Multi-Robot Collaborative Scheduling," *ICRA 2024*, DOI 10.1109/ICRA57147.2024.10610342.
  - Bipartite matching on a reward matrix learned by imitation.
  - Allows several robots per task (subteams).
  - Adds an explicit "idle task" for voluntary waiting — [DOI](https://doi.org/10.1109/ICRA57147.2024.10610342).
- **SADCHER**, verified [AB]: J. Bichler, A. Matoses Gimenez, J. Alonso-Mora, *IEEE MRS 2025*, arXiv 2510.14851.
  - Imitation learning with graph attention plus transformers, dynamic coalitions and precedence constraints, and a bipartite-matching scheduler.
  - Code and a dataset of 250k optimal schedules: https://autonomousrobots.nl/paper_websites/sadcher_MRTA/ — [arXiv](https://arxiv.org/abs/2510.14851).
- **HM-MATAS** (Altundas et al.), title level: "Heterogeneous Graph Transformers for Simultaneous Mobile Multi-Robot Task Allocation and Scheduling under Temporal Constraints," *NeurIPS 2025* (Advances in NeurIPS 38, pp. 100617–100654), DOI 10.52202/085713-3031.
  - Generalises up to 40 agents and 200 tasks, per a search snippet — [Crossref DOI](https://doi.org/10.52202/085713-3031); [mlanthology](https://mlanthology.org/neurips/2025/altundas2025neurips-heterogeneous/).

#### Engineered optimisation neighbours of HetMRTA
- **Aswale & Pinciroli**, verified [AB]: "Heterogeneous Coalition Formation and Scheduling with Multi-Skilled Robots," *IROS 2023*, DOI 10.1109/IROS55552.2023.10342489.
  - Centralised.
  - One exact algorithm, plus a heuristic that reaches 1×–2× of optimal cost, with stochastic travel times — [arXiv 2306.11936](https://arxiv.org/abs/2306.11936).
- **Babincsak, Aswale, Pinciroli** (the SAS/TACO ACO methods), verified [MD]: *IEEE MRS 2023* — [DOI](https://doi.org/10.1109/MRS60187.2023.10416771).

#### Other recent works with partial overlap
- **Huo et al.**, verified [AB]: "A Self-Learning Approach to Heterogeneous Multi-Robot Coalition Formation Under Uncertainty," *IEEE T-ASE* 2025, DOI 10.1109/TASE.2024.3395283.
  - Task types are incompletely known to the robots.
  - A coalition-formation game reaches a Nash-stable partition.
  - Robots update beliefs as the game repeats.
  - Convergence requires a strongly connected communication topology — [DOI](https://doi.org/10.1109/TASE.2024.3395283).
- **AssemblyGrid v1**, verified [AB]: F. Bahrpeyma, D. Heik, D. Reichelt, arXiv 2609.16075 (Sept 2026).
  - A benchmark for multi-robot production with temporary coalitions, local information and geometric constraints.
  - It evaluates IPPO, MAPPO and QMIX against centralised and structured decentralised controllers.
  - Code: github.com/Fouad-Bahrpeyma/AssemblyGrid_v1 — [arXiv](https://arxiv.org/abs/2609.16075).
- **Lin, Li, Szenher, Englot**, verified [AB]: arXiv 2610.15237, *SSRR 2026*.
  - Decentralised RL for heterogeneous tasks whose appearance times vary under spatio-temporal uncertainty.
  - 100 robots and 400 tasks, compared with 4 baselines — [arXiv](https://arxiv.org/abs/2610.15237).

### Inferences
- **HetMRTA's trait-sum model can represent MASCOT's carriability without changing it.** Give H, C and A one-hot traits. Then tiers 1–2 require [H≥1, A≥1] and tier 3 requires [H≥1, C≥1, A≥1]. Under this encoding, HC and CA pairs and single modules correctly fail, and H-A and H-C-A pass.
- **What it cannot represent:**
  - coupling and reconfiguration time (~18 s plus staging, and 150–200 s per reconfiguration);
  - a coalition that moves and loads as one body, with different passage widths;
  - a coalition that persists across many boxes;
  - nose-to-tail ordering;
  - tasks that only become known through exploration, and contact-only communication.

  So HetMRTA is the right learned ST-MR-TA comparison for "which coalition, which box, when". It has to be ported, and that port changes its assumptions.
- **Bezerra et al. is the only learned coalition work found that combines partial observability, dynamic task appearance and local communication.** Robots in it are homogeneous and the coupling is logical, but its "revision" design matches MASCOT's interruptible options (`INTERRUPTIBLE = EXPLORE, RENDEZVOUS, WAIT, RALLY` in `sim.py`), and its ablation design (revision on or off, intention sharing on or off) can be reused. MASCOT's `share_plans` flag is the same idea as their intention sharing.
- **The capability-conditioned MARL line (CASH, Howell, HetGPPO, HetNet) answers a different question:** generalising behaviour across capability vectors. Using it as the "flat policy" baseline tests whether MASCOT's explicit composition head adds value over end-to-end capability conditioning. That is a fair and useful arm, but reviewers from MRTA will still ask about coalition-allocation learners such as HetMRTA.
- **There is a pattern in how these papers pick baselines.** The learned MRTA papers compare against an exact MILP (CTAS-D or OR-Tools), ACO or market heuristics, and a greedy rule. MASCOT's existing set already mirrors this: B0 as the scripted greedy, an oracle, and the rollout planner. That will look familiar to reviewers.

### Gaps
- Shibata et al.'s exact baselines were not extracted.
- No public code was found for Bezerra et al.
- Whether CASH has a public code repository is unconfirmed, and its CoRL 2025 PMLR page numbers are unverified.
- The DOIs for the AAMAS papers (HetGPPO, HetNet) come from OpenAlex with an unusual 10.65109 prefix. The venue is consistent across sources, but cite them as AAMAS proceedings, not by that DOI.
- The full text of the Dai ICRA 2024 paper was not read (abstract and README only). Its exact metrics are unknown.
- HM-MATAS and SADCHER were read at abstract or snippet level only. I did not check whether they handle unknown tasks; the abstracts suggest they do not.

## Q2. Engineered baselines: CBBA and its coalition extensions, market-based MRTA, taxonomies, classic coalition formation, and Butler's reconfigurable teams

### Takeaway
Butler's reconfigurable-team line is the only engineered prior work found where physically reconfigurable robots decide when to **split and merge** during an exploration-type mission. The **auction with split and merge bids** appears in Butler ISIC 2012 and Butler & Hays RAS 2015. The DARS 2008 paper with Fabricant is reactive cooperative goal-seeking, and no auction is mentioned in what was read. The project's citation "Butler & Fabricant 2008 = auction" should be corrected.

The CBBA family (CBBA, CBBA with cooperation or coupled constraints, CBGA, ACBBA) is the canonical decentralised engineered allocator and handles multi-agent tasks. It assumes a known task set and a communication network that is connected, or eventually connected. Even so, it is the engineered baseline MRTA reviewers expect.

### Cited Findings

#### Butler's reconfigurable teams (the planned engineered baseline)
- **Butler & Fabricant**, verified [AB, via snippet and thesis]: Z. Butler, E. Fabricant, "Reconfigurable Teams: Cooperative Goal Seeking with Self-Reconfigurable Robots," in *Distributed Autonomous Robotic Systems 8* (DARS 2008, Tsukuba; book 2009), pp. 417–428, DOI 10.1007/978-3-642-00644-9_37 — [Crossref DOI](https://doi.org/10.1007/978-3-642-00644-9_37).
  - Modular self-reconfigurable robots "can split apart to parallelize their efforts or combine with each other to produce a larger robot capable of navigating more diverse terrain."
  - The related thesis (Fabricant 2009, advisor Butler) is "Reactive exploration with self-reconfigurable systems." It covers MSR teams in unknown environments that split and combine. No auctions are mentioned — [RIT thesis](https://repository.rit.edu/theses/155/).
- **Butler**, verified [AB]: Z. Butler, "Auction-based task allocation for teams of self-reconfigurable robots," *IEEE ISIC 2012*, pp. 25–30, DOI 10.1109/ISIC.2012.6398262 — [Crossref DOI](https://doi.org/10.1109/ISIC.2012.6398262).
  - The robots must decide whether and when to divide, how to divide objectives among the smaller robots, and when merging groups is better for later tasks.
  - It develops "an auction approach with new types of bids that incorporate splitting and merging," applied to an exploration scenario in simulation (summary of the abstract via search) — [search record: researchr Butler12](https://researchr.org/publication/Butler12-3).
- **Butler & Hays**, verified [AB]: Z. Butler, J. Hays, "Task allocation for reconfigurable teams," *Robotics and Autonomous Systems* 68:59–71, 2015, DOI 10.1016/j.robot.2015.02.001 — [Crossref DOI](https://doi.org/10.1016/j.robot.2015.02.001).
  - It presents a behaviour-based algorithm and an auction-based algorithm, each extending a classic mobile-robot method with divide and merge operations.
  - Missions are exploration and surveillance sensor placement, compared in simulation — [ScienceDirect abstract (via search)](https://www.sciencedirect.com/science/article/abs/pii/S0921889015000196).
  - Butler's CV confirms the citation and lists the precursor: J. Hays & Z. Butler, "Behavior-Based Control of Self-Reconfigurable Robot Teams for Sensor Placement," IAS 2010 — [Butler CV](https://www.cs.rit.edu/~zjb/cv-new.pdf).
  - The behaviour-based variant derives from ALLIANCE (Hays thesis, 2010) — [RIT thesis 157](https://repository.rit.edu/theses/157).
  - ALLIANCE: L. E. Parker, *IEEE Trans. Robotics and Automation* 14:220–240, 1998 — [DOI](https://doi.org/10.1109/70.681242).

#### CBBA and its extensions
- **CBBA**, verified [MD]: H.-L. Choi, L. Brunet, J. P. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation," *IEEE T-RO* 25(4), 2009, DOI 10.1109/TRO.2009.2022423 (about 1148 citations in OpenAlex) — [DOI](https://doi.org/10.1109/TRO.2009.2022423).
  - Each agent greedily builds a bundle of tasks, then a consensus phase over neighbouring links resolves conflicts.
  - It gives a conflict-free solution with a guaranteed 50% optimality — as summarised in [Hunt et al. 2014 (PMC)](https://pmc.ncbi.nlm.nih.gov/articles/PMC4150994/).
- **Cooperation constraints**, verified [AB]: H.-L. Choi, A. K. Whitten, J. P. How, "Decentralized task allocation for heterogeneous teams with cooperation constraints," *ACC 2010*, DOI 10.1109/ACC.2010.5530496.
  - Extends CBBA with task decomposition and scoring changes for soft cooperation preferences, plus a decentralised task-elimination protocol for hard cooperation requirements.
  - Keeps CBBA's convergence — [DOI](https://doi.org/10.1109/ACC.2010.5530496).
- **Coupled constraints**, verified [MD]: A. K. Whitten, H.-L. Choi, L. B. Johnson, J. P. How, "Decentralized task allocation with coupled constraints in complex missions," *ACC 2011*, pp. 1642–1649, DOI 10.1109/ACC.2011.5990917 — [Crossref](https://doi.org/10.1109/ACC.2011.5990917).
- **CBGA**, verified [FT\*]: S. Hunt, Q. Meng, C. Hinde, T. Huang, "A Consensus-Based Grouping Algorithm for Multi-agent Cooperative Task Allocation with Complex Requirements," *Cognitive Computation* 2014, DOI 10.1007/s12559-014-9265-0.
  - Extends CBBA to tasks that need multiple cooperating agents, with equipment and capability requirements and task dependencies.
  - Compared against CBBA.
  - Agents communicate over a symmetric adjacency matrix G(τ) — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC4150994/).
- **ACBBA**, verified [AB]: L. Johnson, S. Ponda, H.-L. Choi, J. How, "Asynchronous Decentralized Task Allocation for Dynamic Environments," *Infotech@Aerospace 2011*, DOI 10.2514/6.2011-1441.
  - Asynchronous CBBA with an "asynchronous replan" for large changes in local situational awareness, run over UDP — [DOI](https://doi.org/10.2514/6.2011-1441).
  - Its performance under lossy networks was studied by Rantanen et al., IEEE SAM 2018 — [DOI](https://doi.org/10.1109/SAM.2018.8448984).
- **GCAA**, verified [MD]: M. Braquet, E. Bakolas, "Greedy Decentralized Auction-based Task Allocation for Multi-Agent Systems," *IFAC-PapersOnLine* 54:675–680, 2021 — [DOI](https://doi.org/10.1016/j.ifacol.2021.11.249).

#### Market-based coordination and taxonomies
- **Market-based survey**, verified [MD]: M. B. Dias, R. Zlot, N. Kalra, A. Stentz, "Market-Based Multirobot Coordination: A Survey and Analysis," *Proceedings of the IEEE* 94(7), 2006 — [DOI](https://doi.org/10.1109/JPROC.2006.876939).
  - Earlier: Dias & Stentz, "A Market Approach to Multirobot Coordination," CMU technical report, 2000 — [DOI](https://doi.org/10.21236/ada531275).
- **Taxonomies**, verified [MD]:
  - B. P. Gerkey, M. J. Matarić, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems," *IJRR* 23(9), 2004 — [DOI](https://doi.org/10.1177/0278364904045564).
  - G. A. Korsah, A. Stentz, M. B. Dias, "A comprehensive taxonomy for multi-robot task allocation," *IJRR* 32(12), 2013 — [DOI](https://doi.org/10.1177/0278364913496484).
  - The three axes are ST/MT, SR/MR and IA/TA, and HetMRTA places itself in ST-MR-TA — [HetMRTA PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).

#### Classic coalition formation
- All verified [MD]:
  - O. Shehory, S. Kraus, "Methods for task allocation via agent coalition formation," *Artificial Intelligence* 101, 1998 — [DOI](https://doi.org/10.1016/S0004-3702(98)00045-9).
  - L. Vig, J. A. Adams, "Multi-robot coalition formation," *IEEE T-RO* 22(4):637–649, 2006 — [DOI](https://doi.org/10.1109/TRO.2006.878948).
  - L. Vig, J. A. Adams, "Market-Based Multi-robot Coalition Formation," *DARS 7*, pp. 227–236 — [DOI](https://doi.org/10.1007/4-431-35881-1_23).
  - T. C. Service, J. A. Adams, "Coalition formation for task allocation: theory and algorithms," *JAAMAS* 2010 — [DOI](https://doi.org/10.1007/s10458-010-9123-8).
- **GRAPE**, verified [AB]: I. Jang, H.-S. Shin, A. Tsourdos, "Anonymous Hedonic Game for Task Allocation in a Large-Scale Multiple Agent System," *IEEE T-RO* 34:1534–1548, 2018.
  - Decentralised, and converges to a Nash-stable partition in polynomial time.
  - Requires a strongly connected network but tolerates asynchrony.
  - At least 50% suboptimality bound when utilities are nondecreasing in the number of co-workers — [DOI](https://doi.org/10.1109/TRO.2018.2858292).
- **PCFA** (Oh et al. 2017, market-based dynamic coalition formation for homogeneous teams) is known here only as Bezerra et al.'s baseline [unverified] — [arXiv HTML](https://arxiv.org/html/2412.20397v3).

### Inferences
- **Butler's auction with split and merge bids is structurally the closest engineered competitor.** Composition is a decision, it is made during the mission, and merging unlocks a capability. In Butler the capability is terrain mobility; in MASCOT it is tier carriability. It stays the must-include engineered baseline. Two cautions:
  - Its mechanism details are known only at abstract level here (RAS and Springer are paywalled). The MASCOT version must be called a "Butler-style reconstruction" and its rules documented.
  - What the two papers contributed must be cited correctly: DARS 2008 is reactive goal-seeking; ISIC 2012 and RAS 2015 are the auction and behaviour-based allocation.
- **CBBA or CBGA does not decide composition.** It allocates tasks to agents, or coalitions of agents, given capabilities. In MASCOT a natural port is: modules bid on known boxes; a tier-3 box is a multi-agent task that needs H, C and A; the winning coalition then performs FORM. This gives a clean "allocation-first, composition-follows" engineered baseline. It contrasts with the composition head's "composition-first, from known demand".
- **Classic coalition formation (Shehory & Kraus; Vig & Adams; GRAPE) solves one-shot partitioning against a known task list.** These are cite-only background. GRAPE's Nash-stable partition is a possible cheap "composition only" rule but adds little over B0's chooser.
- **Taxonomy positioning (definitions unverified this session).** MASCOT is ST-MR-TA with complex dependencies: how a box is "decomposed" (which composition carries it) changes what other modules can do. In Korsah et al.'s terms this is the hardest class. Check the iTax definitions before writing this into the paper.

### Gaps
- The full text of Butler & Hays 2015 and Butler 2012 was not obtained. Exact bid formulas, how often the auctioneer runs, the communication assumptions, whether goals are revealed during exploration, and the metrics they used all remain unknown. Get the PDFs through the library before implementing.
- The abstracts of Vig & Adams 2006 and Whitten et al. 2011 were not read. Their content is described from general knowledge only.
- The TraderBots thesis (Dias 2004) and PCFA (Oh et al. 2017) were not verified.
- An open-source CBBA or CBGA implementation was not verified. Several Python and MATLAB ports exist on GitHub (unverified this session).

## Q3. Allocation when tasks are discovered during operation and communication is limited

### Takeaway
Few works combine allocation with task discovery and limited communication.
- The closest engineered system is Bramblett, Peddi and Bezzo (IROS 2022, open MATLAB code). It uses an explore, rendezvous and task-allocation finite-state machine in which exploration deliberately lets robots disconnect, rendezvous restores information sharing, and tasks are allocated as they are discovered.
- On the learned side, Bezerra et al. (dynamic arrivals, local view and communication) and Huo et al. (unknown task types with belief updates) cover parts of this.
- CBBA variants (ACBBA) cover asynchronous messages but still assume eventual network connectivity, not information carried physically between contacts.

No surveyed work combines physically coupled coalitions with contact-only communication.

### Cited Findings
- **Bramblett, Peddi & Bezzo**, verified [AB + README]: L. Bramblett, R. Peddi, N. Bezzo, "Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in Unknown Environments with Limited Connectivity," *IROS 2022*, pp. 12706–12712, DOI 10.1109/IROS47612.2022.9981898 — [Crossref DOI](https://doi.org/10.1109/IROS47612.2022.9981898).
  - Three behaviours: (i) exploration that promotes separation and disconnection (a Sobel-edge frontier method); (ii) rendezvous to reconnect and share information; (iii) task allocation for prioritised objectives once a task is discovered, by multi-objective weighted-sum optimisation with expectation estimation.
  - Compared against fully connected networks and frontier-based exploration.
  - Tested with real ground vehicles — [Semantic Scholar abstract via DOI](https://doi.org/10.1109/IROS47612.2022.9981898).
  - Code (MATLAB FSM, `mainFSM_run.m`): https://github.com/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments — [GitHub](https://github.com/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments).
- **Bramblett & Bezzo**, verified [AB]: "Epistemic planning for multi-robot systems in communication-restricted environments," *Frontiers in Robotics and AI* 10, 2023, DOI 10.3389/frobt.2023.1149439.
  - Robots propagate beliefs about the system's state while communication is lost, so they can disconnect and regroup.
  - Task allocation uses a gossip protocol — [DOI](https://doi.org/10.3389/frobt.2023.1149439).
  - Related: Bramblett, Gao, Bezzo, "Epistemic Prediction and Planning with Implicit Coordination for Multi-Robot Teams in Communication Restricted Environments," *ICRA 2023*, pp. 5744–5750 — [DOI](https://doi.org/10.1109/ICRA48891.2023.10161553).
- **Bezerra et al.** Tasks spawn during the episode, and robots see within 5 cells and talk within 8 cells — [arXiv HTML](https://arxiv.org/html/2412.20397v3).
- **Huo et al.** Task types are incompletely known, and beliefs are updated through a repeated coalition game. Convergence assumes a strongly connected topology — [DOI](https://doi.org/10.1109/TASE.2024.3395283).
- **Shibata et al.** Object weights, and so the coalition size needed, are unknown until robots try. The task priorities themselves rely on global communication — [arXiv](https://arxiv.org/abs/2212.02692).
- **ACBBA.** Asynchronous messages with replanning when local awareness changes — [DOI](https://doi.org/10.2514/6.2011-1441).
- **HetMRTA.** Global broadcast and a known task set — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- **Ginting et al.**, verified [AB]: "Capability-aware Task Allocation and Team Formation Analysis for Cooperative Exploration of Complex Environments," arXiv 2411.00400 (2024).
  - An MDP deployment policy for team formation under sensor failures, limited communication coverage and mobility-stressing terrain.
  - Validated against the DARPA SubT setting — [arXiv](https://arxiv.org/abs/2411.00400).

### Inferences
- **Bramblett et al. 2022 is the best engineered reference for MASCOT's EXPLORE, RENDEZVOUS and allocation loop.** Its finite-state machine can be reproduced in the event simulator with modest effort, as a non-reconfiguring engineered baseline. This mainly concerns the exploration/communication side, so coordinate with the exploration researcher to avoid double-counting it.
- **For any baseline built on a known task list (HetMRTA, CBBA, CTAS-D), define "the task list" carefully.** The fair port is: each unit's task list is the set of boxes it currently knows, from its own `Knowledge` plus whatever it received on contact. A box seen but not yet named (tier unknown) needs either an INSPECT pseudo-task or the prior tier distribution. MASCOT's `plan_baseline.py` already draws unnamed tiers from B0's prior, and the same convention should be reused.
- **MASCOT's contact-only communication sits outside the CBBA convergence assumptions.** This is an argument that "CBBA as published" is unfair to CBBA. Report it in two regimes:
  - **Privileged:** `known=True` and a large `comm_range`. CBBA's native assumptions hold.
  - **Native:** a range of 1–3 m, with consensus only at contacts.

### Gaps
- It is unclear whether Bramblett et al.'s allocated tasks need multiple robots (coalitions) or single robots. The abstract says "prioritized objectives" only.
- No learned method was found that couples exploration actions with coalition allocation for physically coupling robots. This is likely a genuine gap that MASCOT occupies, but the exploration-focused researcher's results should be checked.

## Q4. Level-Based Foraging as the abstract "summed capability" benchmark: how close it is to MASCOT, and what does well on it

### Takeaway
Level-Based Foraging (LBF) is the standard MARL testbed where an item needs the **sum of the loading agents' levels** to reach its level. With `force_coop`, all agents must take part. So it isolates the "coalition needed to unlock a task" signal in its simplest form.

It is far from MASCOT in several ways:
- scalar levels that simply add up;
- coalitions that are transient adjacency with zero coupling cost and no persistence;
- no delivery leg and no reconfiguration;
- items in a small grid, within a sight radius.

In the NeurIPS 2021 benchmark, independent learners and value decomposition (VDN and QMIX) do best on LBF. Naive "go to food and try to load" is a hard-to-escape local optimum.

### Cited Findings
- **Rules.** Agents and items have levels. A group can collect an item if the sum of their levels is at least the item's level. LBF can be configured for partial observability and for a "highly cooperative" mode in which all agents must load simultaneously. Seven tasks were defined in the benchmark — [Papoudakis et al., arXiv 2006.07869](https://arxiv.org/abs/2006.07869).
- **Rewards and settings.** The reward is food level times agent level, normalised. Sight range and `force_coop` are configurable. The README cites Christianos et al. NeurIPS 2020 (SEAC) and Papoudakis et al. 2021. The licence is MIT — [lb-foraging GitHub](https://github.com/semitable/lb-foraging).
- **Venue and origin.**
  - The benchmark paper is G. Papoudakis, F. Christianos, L. Schäfer, S. V. Albrecht, "Benchmarking Multi-Agent Deep Reinforcement Learning Algorithms in Cooperative Tasks," *NeurIPS 2021 Datasets and Benchmarks Track*. It released EPyMARL, LBF and RWARE — [arXiv](https://arxiv.org/abs/2006.07869).
  - LBF originates in S. V. Albrecht, S. Ramamoorthy, "A game-theoretic model and best-response learning method for ad hoc coordination in multiagent systems," *AAMAS 2013* (extended abstract, pp. 1155–1156) — [Crossref record](https://doi.org/10.65109/bhxm6519).
- **Results on LBF** — all from [arXiv 2006.07869](https://arxiv.org/abs/2006.07869):
  - "IQL is particularly effective in all but three LBF tasks, where relatively larger grid-worlds are used."
  - IA2C is above IPPO on LBF.
  - MAA2C is slightly above MAPPO on LBF.
  - MAPPO "only performs slightly worse than other algorithms in some MPE and LBF tasks."
  - VDN and QMIX "perform similarly … across all LBF tasks," and value decomposition matches or beats the best elsewhere except RWARE.
  - MADDPG and COMA are poor on LBF.
  - Independent learning is competitive with centralised-training methods in fully observable LBF.
- **Failure mode** — [arXiv 2006.07869](https://arxiv.org/abs/2006.07869): "naively going to food (especially when others are also close) and attempting to pick it up can be a viable local minima policy, and hard to improve upon. Whenever more complicated coordination is required, such as simultaneously picking up an item with higher level, exploring and learning those joint actions [becomes difficult]."

### Inferences
- **Structural match:**
  - "Item needs a coalition whose combined capability reaches its level" corresponds to "tier needs H-A or H-C-A".
  - Partial observability corresponds to MASCOT's sensing.
  - The number of items is fixed per episode. MASCOT is told the box count in advance, but it is unclear whether LBF agents are told the item count.
- **Mismatches:**
  1. In MASCOT, capability is a set of module types, not an additive scalar.
  2. A MASCOT coalition costs time to form and persists, and a trained body moves differently.
  3. MASCOT must carry boxes to an unknown tower.
  4. MASCOT's communication is contact-only. LBF has no explicit communication model.
  5. MASCOT's horizon and macro-action level are very different from LBF's primitive grid moves.
- **Usefulness.** LBF is therefore not a baseline. The EPyMARL finding is useful evidence, though: flat MARL on coalition-gated items gets stuck in a "solo easy items" local optimum. That supports the design choice of a separate composition head, and it is a plausible failure to look for in the flat CASH/HetGPPO baseline.
- **Optional.** If the paper claims a framework that generalises to other robot systems, as in the user's 10-21 general-framework goal, a small LBF-style port could show transfer. That is a generality demonstration, not a comparison baseline.

### Gaps
- The exact LBF configurations and return numbers per algorithm (benchmark tables) were not extracted.
- I did not check whether any LBF variant models persistent coalitions or coupling costs. None was seen.

## Q5. Per-candidate verdict, assumptions, what changes in the MASCOT port, effort, and fairness

### Takeaway
Recommended comparison set on the decision side:
- **(a) must-include:**
  1. A Butler-style auction with split and merge bids, plus its behaviour-based variant (the planned engineered baseline, with the citation corrected).
  2. A HetMRTA port (the learned coalition-allocation baseline).
  3. A capability-conditioned flat MARL policy, CASH or HetGPPO style (already planned).
- **(b) good optional:**
  1. CBBA or CBGA with a composition-follows-allocation rule (the canonical decentralised market baseline).
  2. A Bramblett-style FSM for explore, rendezvous and allocate.
  3. A clairvoyant MILP or exact bound in the style of CTAS-D, on small instances (MASCOT already has an oracle and a rollout planner that partly fill this role).

Everything else is cite-only.

Every baseline should be run in two regimes:
- **Native assumptions (privileged):** `known=True`, large `comm_range`.
- **MASCOT-native:** box knowledge from the unit's own `Knowledge`, and communication of 1–3 m at contact.

Every baseline should get the same macro-options, the same tuning budget, and the same per-module audits (`module_audit.py`, `decision_audit.py`).

### Cited Findings
- HetMRTA's decision timing (each agent chooses on finishing its task, so decisions are asynchronous) and its makespan-plus-waiting reward — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).
- Butler's auction bids include splitting and merging, in an exploration scenario — [researchr](https://researchr.org/publication/Butler12-3); behaviour-based and auction algorithms — [ScienceDirect abstract](https://www.sciencedirect.com/science/article/abs/pii/S0921889015000196).
- CBGA handles multi-agent tasks with capability requirements over an adjacency-based network — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC4150994/).
- CASH assumes lossless neighbour communication and uses the 3 nearest teammates — [arXiv HTML](https://arxiv.org/html/2501.06058v5); HetGPPO communicates over a range-based graph — [arXiv](https://arxiv.org/abs/2301.07137).
- Bramblett et al.: an FSM that explores, rendezvouses and allocates under limited connectivity, with MATLAB code — [GitHub](https://github.com/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments).
- CTAS-D is an exact MILP solved with Gurobi. At 50 agents it finds a solution in 0% of cases within 3600 s — [HetMRTA PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf).

### Inferences

#### Verdict table
Effort sizes are for the existing `sim.py` option interface: S is under 2 days, M is 3–7 days, L is more than 1 week.

| Candidate | Assumptions in the original | What changes in the MASCOT port | Verdict | Effort | Fairness concerns |
|---|---|---|---|---|---|
| **Butler-style auction with split/merge bids (ISIC 2012; RAS 2015), plus the behaviour-based (ALLIANCE-like) variant** | MSR modules; split and merge as operations; exploration and sensor placement; communication model unknown (not read) | <ul><li>Auctioneer = any unit at an event; bidders = units in contact or comm range.</li><li>Tasks = known boxes plus EXPLORE regions.</li><li>Bid types: serve with the current body; "split to serve two"; "merge to serve a tier-3" (cost = coupling plus staging time, from the system file).</li><li>The winning bid maps onto FORM or MERGE options.</li></ul> | **(a)** | M | <ul><li>Reconstructed from the abstract: document the rules and tune bid weights on dev worlds with the same budget as B0 and the head.</li><li>It must get MASCOT's comm model, not a global auctioneer.</li><li>Give it all compositions (keep-all-options rule).</li></ul> |
| **HetMRTA (Dai et al. RA-L 2025)** | Known tasks; global broadcast; logical coalitions that wait at the task; summed traits; no coupling cost | <ul><li>Species = H, C, A.</li><li>Tier requirements as one-hot trait vectors (Q1 inferences).</li><li>Task graph = boxes this unit knows, plus INSPECT, EXPLORE and DELIVER pseudo-nodes.</li><li>Arrival at a box by modules that are not coupled triggers FORM (coupling time added to the task duration).</li><li>Coalition persistence must be allowed: either keep the train as one "agent", or let the policy pick the same partners again.</li><li>Retrain with REINFORCE and the POMO baseline in the fast sim; reuse its attention network.</li></ul> | **(a)** | L | <ul><li>Out of its assumptions in the native regime: also report the privileged regime, where it is in its element.</li><li>Equal environment-step budget with MASCOT's head and PPO.</li><li>Its anti-deadlock constraint (limit on open tasks) should be kept, because MASCOT has the same deadlock risk.</li></ul> |
| **CASH / HetGPPO flat capability-conditioned policy** | Neighbour communication (lossless, or range graph); no explicit coalition | <ul><li>A flat PPO over MASCOT macro-options.</li><li>The capability vector of the current composition is in the observation.</li><li>FORM and MERGE are just more actions.</li><li>HetGPPO's code is open; CASH's code is unconfirmed.</li></ul> | **(a)** (already planned) | M | <ul><li>Same options, features and budget as the head.</li><li>Watch for the LBF-style local optimum (see Q4 inferences).</li><li>Say it is "CASH/HetGPPO-style", not a reproduction.</li></ul> |
| **CBBA / CBBA with cooperation constraints / CBGA** | Known task list; connected or eventually connected network; multi-agent tasks via a grouping extension | <ul><li>Modules or units bid on known boxes, with tier-3 as a 3-module grouped task.</li><li>Consensus runs only on contact.</li><li>The winning coalition performs FORM.</li><li>EXPLORE when the bundle is empty.</li></ul> | **(b)**, strongly advised if the venue is MRTA-heavy | M | <ul><li>Report both regimes, because convergence guarantees break with contact-only communication.</li><li>Do not let it see unnamed tiers; use the same prior as the planner.</li></ul> |
| **Bramblett et al. IROS 2022 FSM** | Limited connectivity; exploration and rendezvous; weighted-sum allocation; probably single-robot tasks | Reproduce the FSM over EXPLORE, RENDEZVOUS and ACQUIRE, with a fixed composition (no reconfiguration), or with B0's composition rule. | **(b)** (coordinate with the exploration study) | M | Its exploration is frontier-based on a different sensor; use MASCOT's EXPLORE options so the comparison isolates the decision logic. |
| **Clairvoyant exact bound (CTAS-D/MILP style)** | Centralised; full information | Solve small instances offline with true box positions and tiers. | **(b)**, as a bound, not a competitor | M | Label it clairvoyant; MASCOT's existing oracle and rollout planner may already suffice. |
| Dai et al. ICRA 2024 (homogeneous) | Known tasks; global communication | Subsumed by HetMRTA | (c) | – | – |
| Bezerra et al. RA-L 2025 (MAPPO + revision + intention sharing) | Homogeneous; grid; local view and communication; dynamic tasks | Ideas only: a revision on/off ablation, and intention sharing via `share_plans` | (c), but borrow the ablations | – | – |
| Shibata et al. IFAC 2023; Shida et al. SII 2025 | Global communication priorities; unknown weights | – | (c) | – | – |
| Jose & Zhang ICRA 2024; SADCHER (MRS 2025); HM-MATAS (NeurIPS 2025); ScheduleNet; CapAM | Known tasks; centralised or imitation from optimal schedules | – | (c) | – | – |
| STRATA; CTAS-D (as a method); Aswale & Pinciroli; Babincsak et al. | Known tasks; centralised optimisation | – | (c) (cite for the trait model and exact methods) | – | – |
| GRAPE (Jang et al. T-RO 2018); Huo et al. T-ASE 2025 | Strongly connected network; static or known task sets | – | (c) | – | – |
| Vig & Adams; Shehory & Kraus; Service & Adams; Dias et al.; Gerkey & Matarić; Korsah et al.; ALLIANCE | Classic background and taxonomy | – | (c) | – | – |
| HetNet (AAMAS 2022; T-RO 2024); Howell et al. CoRL 2023 | Capability-aware communicating MARL | – | (c) (CASH/HetGPPO represent this line) | – | – |
| AssemblyGrid v1 (2026) | Temporary coalitions benchmark | – | (c) | – | – |
| LBF / EPyMARL | Summed-level grid MARL | Optional generality demonstration only | (c), or (d) as a baseline | – | – |

#### Cross-cutting rules for fair adaptation
1. **Regimes.** Run the privileged regime (`known=True`, large `comm_range`, `share_plans=True`) to show each baseline under its native assumptions. Run the MASCOT-native regime for the main claim.
2. **Same building blocks.** Use the same skills, perception, option set, horizon and failure model.
3. **Equal tuning.** Give engineered baselines equal tuning budgets on dev worlds and learned baselines equal environment-step budgets. Use the same evaluation worlds.
4. **Report what MASCOT reports.** For every baseline: makespan, success, dangerous failures, still/idle time, and per-module audits.
5. **Say whether anything was learned.** Following the user's standing request, state explicitly for each learned baseline whether it learned anything or collapsed into a scripted fallback.

### Gaps
- Without Butler's full text, the bid semantics, auction frequency and communication model are reconstructions. This is the single biggest fidelity risk in the must-include set.
- HetMRTA's coalition persistence: the original disbands coalitions after each task. The best way to represent a persistent coupled train (one agent with a combined trait vector versus repeated co-selection) is a design decision for the user.
- The effort estimates are mine, based on the existing `sim.py` option interface. They are not measured.
