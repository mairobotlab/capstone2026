# C. Forward-citation and venue sweep for direct prior works (as of 2026-11-01)

DIRECT means three things together: (a) the method is learned, (b) robots explore unknown space and find their tasks while they explore, and (c) the team makes team-level decisions (allocation, coalitions, composition or roles). A work counts as closer still if it also has limited communication, heterogeneous capabilities or physical coupling.

Verification levels used below:
- **V2**: I read the abstract myself from the Semantic Scholar API or the arXiv API, and the metadata (DOI, venue, year) is consistent.
- **V1**: I saw only the title and metadata, plus a search-engine summary. There was no abstract.
- **V0**: title only.

I read no full texts.

Already known works are not repeated here (CATMiP, IAOM, Bezerra 2025, Teamformer, IR2, MARVEL, DORA, HetMRTA, SADCHER, HOLA, etc.). Some candidates found here were already in the earlier notes folder "MASCOT 비교군 선행연구 조사". They are marked **[in earlier notes]**: BOFD, Ginting 2411.00400, Dec-MARVEL, Lin/Englot 2610.15237, Shida 2404.11817, Reasoner/Bezzo, and Bramblett IROS 2023.

## Q0. Which newly found works are DIRECT or near-DIRECT, ranked by closeness?

### Takeaway
No citer of Bramblett IROS 2022, IR2, CATMiP, Teamformer or IAOM adds learning to Bramblett's combination of exploration, rendezvous and allocation. I searched for the direct competitor the user was worried about and did not find one in the S2 or OpenAlex citation graphs. The keyword sweep did surface three works that are DIRECT and that earlier sweeps missed: NCADRL4TEA (IEEE TNSM), HIG-SAR (AINIT 2026), and Zhu et al.'s learned role selection (IEEE TASE 2025, which has a sibling DA-HGNN preprint). None of the three has heterogeneous composition, physical coupling or split/merge.

### Cited Findings

**Rank 1 — NCADRL4TEA: He, Li, Yang, Chang, Zhou. "A Network Connectivity-Aware Reinforcement Learning Method for Task Exploration and Allocation." *IEEE Trans. Network and Service Management*, 2025, published online 18 Dec 2024. DOI 10.1109/TNSM.2024.3514894. V2.**
- What it does: a "limited scale self-organized multi-agent system operating in environments with unknown task distributions." It integrates task exploration with task allocation through two learned policies. A "leaving" policy steers global exploration between regions. A "stay" policy allocates tasks inside a region "via multi-hop intermittent network connectivity." The goal is lower task response time and a higher completion rate. — [DOI](https://doi.org/10.1109/TNSM.2024.3514894); [OpenAlex record](https://api.openalex.org/works/doi:10.1109%2FTNSM.2024.3514894)
- Why it is DIRECT: it is DRL, tasks are found by exploring, it makes a team-level allocation, and it adds limited communication (intermittent multi-hop). It meets every part of the definition.
- No code URL appears in the abstract. Citation count is 1 (S2).
- How it differs from MASCOT: it is a networking-venue paper. The environment is abstracted into regions with point tasks, and as far as the abstract says there are no heterogeneous capabilities, no physical coupling, no makespan carry tasks and no composition decision.

**Rank 2 — HIG-SAR: Yiming Luo, Tao Yang. "HIG-SAR: A Hierarchical Information-Guided MARL Framework for Multi-UAV Search and Rescue in Unknown Environments." *2026 7th Int. Seminar on AI, Networking and Information Technology (AINIT)*. DOI 10.1109/AINIT70033.2026.11557759. V2.**
- What it does: agents must "simultaneously explore uncertain regions, discover sparse targets, and execute rescue tasks." It is a hierarchical SMDP. A high-level policy chooses between exploration candidate nodes and detected targets, and "a dynamic heterogeneous graph policy performs relation-aware task selection over UAVs, detected targets, and candidate nodes." Both layers are trained with MAPPO under centralised training and decentralised execution (CTDE). — [DOI](https://doi.org/10.1109/AINIT70033.2026.11557759)
- Why it is DIRECT: it is learned, tasks are found online, and the team allocates between exploring and serving targets. Its explicit motivation, "existing methods focus on either coverage search or task allocation with known targets," is close to MASCOT's.
- Code: none stated. Citations: 0.
- How it differs from MASCOT: the UAVs are homogeneous, the abstract does not mention limited communication, and there is no composition, coupling or carrying.

**Rank 3 — Zhu, Cheng, Zhang, Cui, Zhang, Liu. "Autonomous and Adaptive Role Selection for Multi-Robot Collaborative Area Search Based on Deep Reinforcement Learning." *IEEE TASE*, DOI 10.1109/TASE.2025.3579736 (arXiv 2312.01747). V2.**
- What it does: hierarchical MARL. The upper level learns a role for each robot, either exploration (mapping to sense more targets) or coverage (locating targets), with "intelligent role switching." The lower level is a role-conditioned primitive policy. — [arXiv](https://arxiv.org/abs/2312.01747)
- Code: https://github.com/linaug/Role_selection (stated in the abstract) — [arXiv](https://arxiv.org/abs/2312.01747)
- Why it is DIRECT: it is learned, targets are discovered during exploration, and the team-level decision is a role assignment. Citations: 8.
- How it differs from MASCOT: robots are homogeneous, communication is not limited, and the roles are explore/cover rather than physical composition or carrying.
- Sibling paper: Zhu, Cheng, Liu, Zhang. "Dual-Attention Heterogeneous GNN for Multi-robot Collaborative Area Search via Deep Reinforcement Learning." arXiv 2601.03686 (2026). V2. It builds a heterogeneous graph of robot nodes, frontier nodes and "interesting" (target) nodes, and its type-aware attention balances exploring unknown areas against covering targets to be rescued. — [arXiv](https://arxiv.org/abs/2601.03686)

**Rank 4 — Güven, Yanmaz. "Adaptive Multi-UAV Coordination for Heterogeneous Target Search and Connect Missions Using Proximal Policy Optimization." *IEEE VTC2025-Spring*. DOI 10.1109/VTC2025-Spring65109.2025.11174683. V2.**
- What it does: MARL (PPO) for search and rescue (SAR) "where multiple targets with different connectivity requirements are present." Its reward balances "exploration, target identification, and network connectivity," and it is evaluated across team sizes and target configurations. — [DOI](https://doi.org/10.1109/VTC2025-Spring65109.2025.11174683)
- Why it is near-DIRECT: it is learned, finds targets online and treats communication as part of the task. Allocation is implicit, coming from the reward, and there is no explicit team-level decision. Citations: 3.
- How it differs from MASCOT: the task is to connect discovered targets rather than carry them, there is no composition, and the "heterogeneous" in the title refers to target types, not robots.

**Rank 5 — BCRT: Haoming Wu. "Belief-Consensus Role Tokens: Distributed MARL for UAV-UGV Task Allocation under Intermittent Communication." *2026 6th Int. Conf. on AI, Big Data and Algorithms (CAIBDA)*. DOI 10.1109/CAIBDA70336.2026.11621189. V2, but the abstract is thin.**
- What it does: MARL for heterogeneous UAV-UGV task allocation under intermittent communication, combining "role-conditioned policy learning, belief consensus propagation, and decentralized token-based role assignment." It is tested in simulated SAR. The author says it is "not uniformly superior in raw return." — [DOI](https://doi.org/10.1109/CAIBDA70336.2026.11621189)
- Why it is near-DIRECT, PLAUSIBLE only: it has learning, heterogeneous robots, role allocation and intermittent communication. The abstract does not say whether tasks are discovered by exploring. It is a single-author paper at a minor venue.
- How it differs from MASCOT: no exploration-coupled task discovery is evident, and there is no physical composition.

**Rank 6 — Wu, Zhu, Sun, Zhu (NWPU). "An Adaptive Multi-Robot Exploration Framework for Lunar Lava Tubes: Reinforcement Learning-Driven Self-Organized Task Allocation and Local Heuristic Path Planning." *IAC 2025, IAF Space Exploration Symposium*. DOI 10.52202/083076-0091. V1 (search summary only).**
- What it does: a self-organising map (SOM) clusters the exploration area, and PPO "dynamically adjusts task allocation according to robot power, sensor range and task complexity." — [IAF directory](https://iafastro.directory/iac/paper/id/96426/summary/); [NWPU pure](https://pure.nwpu.edu.cn/en/publications/an-adaptive-multi-robot-exploration-framework-for-lunar-lava-tube/)
- Why it is partial: it uses learned allocation for exploration and accounts for capability differences. However, the tasks are the exploration regions themselves, not objects found while exploring.

**Rank 7 — Inoue, Sakamoto, Kunii (Chuo Univ.). "Dynamic Swarm Reconfiguration via Multi-Level Adaptive Cooperative Architecture for Multi-Robot Exploration." *IEEE/SICE SII 2026*. DOI 10.1109/SII64115.2026.11404579. V2.**
- What it does: a "dynamic branching–integration mechanism that adapts swarm structures," with a System Agent and Swarm Agents. "Learning-based optimization of branching–integration conditions further improves early-stage exploration speed." — [DOI](https://doi.org/10.1109/SII64115.2026.11404579)
- Why it matters: it is the closest structural analogue to MASCOT's learned split/merge (team reconfiguration during exploration). It is not DIRECT, because there are no discovered tasks and learning only tunes the thresholds. The groups are logical sub-swarms, not physically docked units. It belongs to Kunii's Moonshot project. — [Kunii lab Moonshot page](https://moonshot.r.chuo-u.ac.jp/kunii/en/?p=144)

**Rank 8 — Li, Feng. "Task Graph Generation for Heterogeneous UAV Swarms in Partially Observable Adversarial Environments." *Entropy* 2026. DOI 10.3390/e28060708. V2.**
- What it does: heterogeneous swarms "generate tasks online from noisy observations." A relation-biased graph attention network (GAT), trained from an offline search teacher, outputs task graphs that respect capabilities and resources. — [DOI](https://doi.org/10.3390/e28060708)
- Why it is partial: it learns online task generation with heterogeneous capabilities, but the setting is adversarial targeting rather than exploring an unknown map.

**Rank 9 — Karam, Lin, Butler, Egerstedt. "Learning Altruistic Collaboration in Heterogeneous Multi-Team Systems." arXiv 2605.21723 (2026). V2.**
- What it does: robots are "transferable resources" between teams. A GNN policy trained with CTDE approximates Hamilton's-rule altruistic transfers and assigns robots to teams, i.e. learned team composition. It is evaluated on fire-fighting, with 15 physical robots. — [arXiv](https://arxiv.org/abs/2605.21723)
- Why it is partial: it learns dynamic team composition with heterogeneous capabilities, but there is no exploration and the fires are not discovered.

**Rank 10 — Guo, Huang, Liu (Kent State). "Development of an Attention Mechanism for Task-Adaptive Heterogeneous Robot Teaming (innerATT)." *AI* (MDPI) 2024, DOI 10.3390/ai5020029. Volume 5, issue 2 is inferred from the DOI. V2.**
- What it does: an attention mechanism inside multi-agent actor–critic RL "to dynamically configure teams of heterogeneous robots in response to evolving task types." — [DOI](https://doi.org/10.3390/ai5020029)
- Why it is partial: it learns composition, but there is no exploration.

**Other partial matches, each missing at least one of exploration-discovered tasks or a team-level decision:**
- Rao, Sartoretti, Choset. "Learning Heterogeneous Multi-Agent Allocations for Ergodic Search." ICRA 2024. DOI 10.1109/ICRA57147.2024.10611297. V2. RL allocates heterogeneous agents to spectral search regions, so it is learned allocation for search, but there are no task-carrying targets. — [DOI](https://doi.org/10.1109/ICRA57147.2024.10611297)
  - Companion: Rao, Choset, Wettergreen. "Measure-Based Heterogeneous Multi-Agent Team Selection for Information Gathering in Disaster Response." SSRR 2025. DOI 10.1109/SSRR68451.2025.11391318. V2. Selects team composition for search, without learning. — [DOI](https://doi.org/10.1109/SSRR68451.2025.11391318)
- Salt, Arvin, Hu. "Hierarchical Multi-Agent Deep Reinforcement Learning for Cooperative Exploration of UAV Swarms." ICPADS 2025. DOI 10.1109/ICPADS67057.2025.11323196. V2. Learned high-level grid-region "strategic task allocation" plus MASAC control, for exploration only. — [DOI](https://doi.org/10.1109/ICPADS67057.2025.11323196)
- He, Yan, Wang, Wang. "Radio-Aware Cognitive Network for Multi-Robot Exploration: MAPPO-Based Adaptive Relay and Multi-Dimensional Map Fusion." IEEE TCCN 2026. DOI 10.1109/TCCN.2026.3691576. V2. Exploration is learned with MAPPO, but relay roles are chosen by an SNR/PER rule and there are no tasks. — [DOI](https://doi.org/10.1109/TCCN.2026.3691576)
- Cardei, Doryab. "Factorized Deep Q-Network for Cooperative MARL in Victim Tagging." IEEE TASE 2025. DOI 10.1109/TASE.2025.3627429 (arXiv 2503.00684). V2. MARL for multi-responder victim tagging under local or global communication. Victims are spatial tasks, but exploration of an unknown map is not central. — [arXiv](https://arxiv.org/abs/2503.00684)
- Hickling, Hogan, Tammam, Aouf. "DRL based Autonomous Decision-Making for Cooperative UAVs: A Search and Rescue Real World Application." arXiv 2502.20326. The S2 index also lists a J. Field Robotics 2026 version, DOI 10.1002/rob.70248. V2. Uses a TD3 controller plus centralised GAT task allocation, in an indoor GNSS-denied search-and-rescue task, flight-tested, with only 2 UAVs. — [arXiv](https://arxiv.org/abs/2502.20326)
- Rubio, Richter, Kolvenbach, Hutter (ETH). "Collaborative Task and Path Planning for Heterogeneous Robotic Teams using Multi-Agent PPO." arXiv 2604.01213. V2. MAPPO for heterogeneous robot-to-target allocation and scheduling in planetary exploration, with online replanning. The targets are known. — [arXiv](https://arxiv.org/abs/2604.01213)
- Ge et al. "Nexus: Communication-Aware Role Differentiation for Adaptive Multi-Robot Exploration." IEEE INFOCOM 2026. DOI 10.1109/INFOCOM59046.2026.11571431. V2. Robots switch between explorer and messenger roles based on predicted communication quality. The abstract does not say the role policy is learned, and there are no tasks. — [DOI](https://doi.org/10.1109/INFOCOM59046.2026.11571431)
- Wu et al. "HAMSAR: Hierarchical Adaptive Multi-UAV Framework for Radiation Source Search in Unknown Environments With Multihop Communication and Auction-Based Task Allocation." IEEE TAES 2026. DOI 10.1109/TAES.2026.3733919. V2. NOT learned. It is the closest non-learning analogue of Bramblett found: exploration, sources discovered online, auction allocation and multihop communication. — [DOI](https://doi.org/10.1109/TAES.2026.3733919)
- Mishra, Neppel, Santra, …, Uno, Yoshida (Tohoku). "Distributed Multi Robot Lunar Cargo Transportation via Phase Decomposed Reinforcement Learning." arXiv 2607.00160. V2. Learned cooperative carrying by modular reconfigurable units with strong payload coupling, i.e. physical coupling. There is no exploration or allocation. — [arXiv](https://arxiv.org/abs/2607.00160)
- Lin, Li, Szenher, Englot. arXiv 2610.15237 [in earlier notes]. Decentralised RL for heterogeneous task allocation with tasks appearing over time and a makespan objective. There is no exploration. — [arXiv](https://arxiv.org/abs/2610.15237)

### Inferences
- The space where learning, exploration-discovered tasks and team-level decisions meet is now occupied by about three DIRECT works (NCADRL4TEA, HIG-SAR, Zhu role selection), all published in 2024–2026. All three are homogeneous and abstract the task as "serve a point target." That leaves heterogeneous composition, physical coupling and split/merge open as MASCOT's distinguishing axes. Only NCADRL4TEA adds limited communication.
- Rank 7 (Inoue/Kunii SII 2026) is the only work found that reconfigures team structure during exploration with a learned component. It is weak evidence (thresholds only), but it is worth citing as the nearest "split/merge during exploration" precedent.
- Most near-misses come from networking or UAV venues (TNSM, TCCN, INFOCOM, VTC, TMC, TVT, AINIT). This explains why sweeps of robotics venues missed them.

### Gaps
- I read no full texts. For NCADRL4TEA and HIG-SAR I could not check whether agents are heterogeneous, how communication is modelled in HIG-SAR, or whether code exists.
- The Lunar Lava Tubes paper (Rank 6) is known only from search summaries. I found no abstract in S2.
- The BCRT abstract is too thin to confirm that tasks are discovered by exploring.

## Q1. Forward citations of the seeds: what was screened and what is relevant?

### Takeaway
I screened about 150 unique citing papers from S2 and OpenAlex. None is a learning-based extension of Bramblett's exploration, rendezvous and allocation. CATMiP has almost no indexed citers (S2 does not index it, and OpenAlex lists one irrelevant citer), and Teamformer has none. Google Scholar "cited by" could not be used, so a GS-only citer of CATMiP or Bramblett could still be missing.

### Cited Findings

Coverage table. S2 is the Semantic Scholar Graph API `/citations`; OA is OpenAlex `filter=cites:`. Both were pulled on 2026-11-01.

| Seed | S2 citers | OA citers | Unique screened (title + abstract) | Relevant (DIRECT / partial) |
|---|---|---|---|---|
| Bramblett, Peddi, Bezzo, IROS 2022 (DOI 10.1109/IROS47612.2022.9981898) | 25 | 22 (5 not in S2) | ~30 | 0 DIRECT. Partial: Radio-Aware MAPPO relay (TCCN 2026); Factorized DQN victim tagging (TASE 2025); Reasoner/Bramblett/Bezzo IROS 2025 (LLM attention for implicit coordination, not RL) [in earlier notes]. Non-learning near-misses: Bramblett & Bezzo IROS 2023 heterogeneous epistemic planning [in earlier notes]; Reasoner & Bezzo ICRA 2026; MACE (Rossano, Lim, How, arXiv 2609.12502); Er et al. UAV-UGV energy-aware (arXiv 2603.22507); Luperto et al. RAS 2025 rendezvous; da Silva et al. IROS 2024 intermittent rendezvous |
| IR2, Tan et al., IROS 2024 (arXiv 2409.04730) | 20 | 14 reported, but `cites:` returned 0 | 20 | 0 DIRECT. Partial: Dec-MARVEL [in earlier notes]; Salt et al. ICPADS 2025; Gao et al. CCSSTA 2026 (learned communication gate for exploration); ORION RA-L 2026 (learned online navigation, individual targets); HAMSAR TAES 2026 (non-learning near-miss) |
| CATMiP, Farjadnasab & Sirouspour, RAS 2025 (DOI 10.1016/j.robot.2025.105131) | not indexed (lookups by DOI and arXiv id both failed) | 1 | 1 | 0 (the citer is an XR/digital-twin manipulator paper) |
| Teamformer, Boehme & Hollinger, ICRA 2026 | 0 | 0 | 0 | — |
| IAOM, Long & Liang, RA-L 2026 | 2 | 1 | 2 | 0 DIRECT. Partial: EARS-Info (arXiv 2610.38040, event-driven reallocation for exploration on city grids; whether it is learned is unclear) |
| Bezerra, dos Santos, Park, RA-L 2025 | 13 | 16 (5 not in S2) | ~18 | 0 DIRECT. Partial: Karam et al. arXiv 2605.21723 (learned team composition); Hu et al. TVT 2026 (bi-level DRL for "role-complete coalitions"); Teamformer (known) |
| HetMRTA, Dai et al., RA-L 2025 | 46 | 58 (~25 not in S2) | ~70 | 0 DIRECT. Partial: Lin/Englot arXiv 2610.15237 [in earlier notes]; HIPPO-MAT ICRA 2026 (GraphSAGE+IPPO, communication-range ego-graphs, heterogeneous UAV/UGV); DP-MACN AIAC 2025 (diffusion+GNN, heterogeneous, communication constraints); Wang et al. EAAI 2026, "Dynamic collaborative search for multiple AUVs based on hierarchical MARL" (no abstract available, V0, worth a look); Zeng et al. IET CSR 2026 (learning-guided bidding weights); SADCHER and IAOM (known) |
| Butler & Hays, RAS 68:59–71, 2015 (DOI 10.1016/j.robot.2015.02.001) | 9 | 9 | 9 | 0. All are 2016–2022 classical task-allocation or survey papers, plus a 2026 ROS 2 map-fusion paper |
| Extra seeds (Bezzo line): Bramblett ICRA 2023, Frontiers 2023, IROS 2023 | not pulled | OA counts 9 / 6 / 2, but `cites:` returned 0 | — | Not screened (see Gaps) |

Sources:
- Seed citation counts come from the S2 metadata: Bramblett 25, IR2 20, Bezerra 13, HetMRTA 46, IAOM 2, Teamformer 0. — [S2 API, Bramblett](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/IROS47612.2022.9981898?fields=title,citationCount)
- OpenAlex reports CATMiP under its full title, "Cooperative and Asynchronous Transformer-Based Mission Planning…", with cited_by_count 1. — [OpenAlex](https://api.openalex.org/works/doi:10.1016/j.robot.2025.105131)
- CATMiP appeared in RAS vol. 194, Dec 2025. — [McMaster experts](https://experts.mcmaster.ca/scholarly-works/3623985); [arXiv html v2](https://arxiv.org/html/2410.06372v2)
- The Bramblett citers that are not learning-based are these, all V2:
  - Reasoner & Bezzo, ICRA 2026: epistemic planning with higher-order belief particles and MPPI, communication-free. — [DOI](https://doi.org/10.1109/ICRA57385.2026.11695878)
  - Rossano, Lim, How: MACE, orienteering-based communication windows. — [arXiv](https://arxiv.org/abs/2609.12502)
  - Luperto, Tellaroli, Antonazzi, Basilico, RAS 2025: rendezvous by backtracking and semantic frontier exploration. — [DOI](https://doi.org/10.1016/j.robot.2025.105137)

### Inferences
- Bramblett IROS 2022 has about 30 indexed citers. They split into the Bezzo lab's own epistemic-planning line (non-learning, now using LLMs for attention selection) and communication-constrained exploration papers that drop task allocation. Nobody in the index has yet built the learned version of Bramblett's combined problem. This supports MASCOT's claim of a gap, conditional on the GS gap noted below.
- CATMiP's lack of citers is real in both indexes, not an artefact of one index. S2 does not have the paper at all, which also hides its citers from tools that use S2.

### Gaps
- **Google Scholar was not reached.** A scripted fetch of GS "cited by" pages was refused by the permission system as bot-check circumvention, and I did not try to work around that. Citers indexed only by GS are therefore unchecked, for example theses, workshop papers and non-IEEE Chinese venues. This matters most for CATMiP and Bramblett. The user could check manually: GS → each seed → "Cited by".
- **OpenAlex limits.** The `cites:` filter returned 0 records for IR2 and the three Bramblett 2023 papers, although OA reports 14/9/6/2 citers. The likely cause is that the DOI resolves to a duplicate work id, but I did not confirm this. Soon after, the anonymous daily OpenAlex budget ran out ("$0 remaining; resets at midnight UTC"), so I could not retry. I did not create an API key, because that would mean sending the user's email to a service.
- S2 abstracts were missing for the Dynamic AUV search (EAAI 2026), Agentic HRL amphibious teams (ASOC 2026), wildfire aircraft DRL (EJOR 2026), MADDPG heterogeneous search (LNEE 2024) and LLM role-adaptive communication (ICSR+AI 2025) papers. They are screened on title only.

## Q2. Venue and keyword sweep, 2023–2026: titles combining exploration or search with allocation, coalition, composition or heterogeneity and with learning

### Takeaway
dblp was blocked by a bot-check page, so I swept with Semantic Scholar bulk search and the arXiv API instead. The ICRA, IROS, RA-L, T-RO, CoRL, RSS, AAMAS and MRS/DARS/SSRR titles that combine all three themes added only Rao et al. ICRA 2024 and Rao et al. SSRR 2025 (partial). The DIRECT hits (NCADRL4TEA, HIG-SAR, Zhu TASE) all came from outside those venues.

### Cited Findings
- Sweep A. S2 `/paper/search/bulk` for 2023–2026 with the boolean query (explor*|search*|unknown|…) + (allocat*|coalition*|"team formation"|reconfigur*|modular|heterogeneous|composition|roles|docking|split*) + (robot*|multi-agent|swarm) + (learn*|reinforcement|neural|transformer|attention|"graph neural") returned 5,231 papers.
  - Filtering to titles that match all three themes left 84. In the target venues that left 3, of which 2 are relevant:
    - Rao et al. ICRA 2024 (partial).
    - "Learning to Explore Efficiently: Heterogeneous Topological Graphs…" RA-L 2025 (DOI 10.1109/LRA.2025.3622906). This is single-robot exploration, and "heterogeneous" refers to graph node types, so it is not relevant to team decisions.
  — [S2 bulk search API](https://api.semanticscholar.org/graph/v1/paper/search/bulk)
- Sweep B. A narrower S2 bulk query (exploration/unknown/SAR/online tasks + task allocation/coalition/team formation/team composition/reconfigur*/role assignment/heterogeneous team/rendezvous + RL/GNN/transformer/MARL) returned 459 papers with abstracts.
- Sweep C. An arXiv API query on cs.RO or cs.MA abstracts (exploration|unknown) ∧ (allocation|coalition|team formation|reconfigurable|team composition|roles) ∧ (reinforcement|learning|transformer) returned 342 papers, about 250 from 2023 onward.
- I read all titles from B and C, together about 512 after deduplication. The abstracts of 45 shortlisted papers came from the S2 batch API. The hits are those listed in Q0.
- The other hits in the target venues are robotics papers that are not DIRECT:
  - TACC (ICRA 2026, DOI 10.1109/ICRA57385.2026.11697138) and its sibling CATA (TAES 2026): learned communication gating for UAV-swarm task allocation, with no exploration. — [DOI](https://doi.org/10.1109/ICRA57385.2026.11697138)
  - M2oE (ICRA 2026): RL for modular-robot morphology, i.e. locomotion, not team decisions.
  - "Learning-Based Motion Controller for Reconfigurable Microswarms" (IROS 2025).
  - "An Intention-Guided RL Approach With Dirichlet Energy Constraint for Heterogeneous Multi-Robot Cooperation" (RA-L 2026, DOI 10.1109/LRA.2025.3643304). Title only, V0. It could be worth one more look.
- Learned heterogeneous target search from UAV and transport venues. These are partial: they search for unknown targets with heterogeneous teams, but have no explicit team-level allocation or composition.
  - Ao et al., TVT 2026, DOI 10.1109/TVT.2025.3594534: fixed-wing leaders act as relays and multirotor followers search, using a graph attention network (GAT) with MARL. — [DOI](https://doi.org/10.1109/TVT.2025.3594534)
  - Zhang et al., TMC 2026: ensemble MARL for a heterogeneous swarm searching in 3D. — [DOI](https://doi.org/10.1109/TMC.2026.3656917)
  - Dong et al., T-ITS 2024: hierarchical heterogeneous multi-agent cross-domain search with aerial, surface and underwater vehicles. — [DOI](https://doi.org/10.1109/TITS.2024.3417698)
  - Chen & Xiao, MIR 2023 (arXiv 2308.00331): UAV+UGV search and navigation with multi-stage RL. — [arXiv](https://arxiv.org/abs/2308.00331)
  - Barth & Ma, Acta Astronautica 2023: heterogeneous planetary exploration team with DRL. V0, no abstract.
- Composition and design-level works that are not DIRECT:
  - BOFD, Molina Concha et al., arXiv 2408.11751 [in earlier notes]: Bayesian optimisation of fleet composition for MARL exploration. — [arXiv](https://arxiv.org/abs/2408.11751)
  - KrisshnaKumar, Paul, Chowdhury, arXiv 2411.18519: co-design of robot morphology with graph-RL task allocation in flood response. — [arXiv](https://arxiv.org/abs/2411.18519)
  - Ginting et al., arXiv 2411.00400 [in earlier notes]: an MDP-based team-formation and deployment policy for SubT exploration, planned rather than learned. — [arXiv](https://arxiv.org/abs/2411.00400)
  - Mandal et al., arXiv 2509.08242: frontier allocation for behaviourally heterogeneous robots by a game-theoretic method, not learned. — [arXiv](https://arxiv.org/abs/2509.08242)

### Inferences
- The robotics venues the user listed hold few titles combining all three themes. Competitors more often publish in networking or UAV venues (TNSM, TCCN, VTC, TMC, TVT, INFOCOM) or at minor IEEE conferences (AINIT, CAIBDA, ICPADS, SII). The related-work section should cite across venues rather than only CoRL/ICRA/IROS/RA-L.
- No paper in the 2023–2026 sweep learns team composition through physical docking or split/merge while exploring for tasks. The nearest are Inoue/Kunii SII 2026 (logical sub-swarms, learned thresholds) and Mishra et al. 2026 (learned coupled carrying, no exploration).

### Gaps
- **dblp was not reachable.** Both dblp.org/search and the publ/api endpoint returned an Anubis "Making sure you're not a bot!" page (HTTP 202). I did not try to circumvent it, so there is no pure title sweep of dblp proceedings. The S2 venue field is also blank for many arXiv-first papers, which makes venue filtering lossy.
- I fetched no conference program pages for CoRL/RSS/AAMAS/MRS/DARS 2025–2026, so very recent proceedings that S2 has not indexed may be missing.
- The arXiv API sweep searched abstracts only and returned at most 342 records, sorted by date. Papers that phrase the problem differently (e.g. "object search and retrieval", "foraging") were not systematically captured. O'Flynn & Siljak arXiv 2505.00540 (foraging with emergent roles) is one example that only showed up incidentally.

## Q3. Lab check, 2025–2026 (Sartoretti, Hollinger, Bezzo, Ravichandar, Amato, Prorok, Sirouspour)

### Takeaway
None of the seven labs has published, by 2026-11-01, a learned method that joins exploration with team-level allocation or composition beyond the works already known. Sartoretti's group is the most active on learned exploration, with several new 2026 preprints that are exploration-only. S2 author profiles for Amato and Prorok are fragmented, so that part of the check is weak.

### Cited Findings
- **Sartoretti (NUS MARMot).** New 2025–26 items beyond the known ones: Dec-MARVEL [in earlier notes], "Planner-Conditioned Diffusion for Coordinated Multi-Agent Exploration" (arXiv 2608.16229), FARE (arXiv 2601.14681), GRATE (ICRA 2026), HEADER (arXiv 2510.15679) and HELM (arXiv 2503.07006). All are exploration-only, with no task allocation. "Learning to Solve Compositional Geometry Routing Problems" (arXiv 2605.18094) is routing. ORION (RA-L 2026, Tan et al.) is learned cooperative navigation in partially known maps. — [S2 author API listing](https://api.semanticscholar.org/graph/v1/author/2292917033/papers); [ORION arXiv](https://arxiv.org/abs/2601.01155)
- **Bezzo (UVA).** Reasoner, Bramblett, Bezzo, IROS 2025 (LLM-based attention selection plus epistemic and active-inference ToM) [in earlier notes], and Reasoner & Bezzo, ICRA 2026 (communication-less higher-order reasoning with MPPI). Neither learns allocation. — [ICRA 2026 DOI](https://doi.org/10.1109/ICRA57385.2026.11695878); [IROS 2025 DOI](https://doi.org/10.1109/IROS60139.2025.11246158)
- **Ravichandar (Georgia Tech).** CASH (known); "Learning and Optimizing the Efficacy of Spatio-Temporal Task Allocation under Temporal and Resource Constraints" (arXiv 2601.02505); "Modeling and Optimizing the Provisioning of Exhaustible Capabilities for Simultaneous Task Allocation and Scheduling" (AAMAS 2026, arXiv 2602.13866). These cover allocation and scheduling with no exploration. — [arXiv 2602.13866](https://arxiv.org/abs/2602.13866)
- **Hollinger (OSU).** Only Teamformer is visible for 2025–26, and it has 0 citers. — [OSU multi-robot research page](https://engineering.oregonstate.edu/research/robotics/multiple-robot-swarm-coordination)
- **Sirouspour (McMaster).** Only CATMiP (RAS vol. 194, Dec 2025) is visible, with no 2026 follow-up found. — [McMaster experts](https://experts.mcmaster.ca/scholarly-works/3623985)
- **Amato (Northeastern).** No 2025–26 learned exploration-and-allocation paper was found beyond MADE-Net (known). — [Amato home page](https://www.khoury.northeastern.edu/home/camato)
- **Prorok (Cambridge).** The S2 profile with the most papers shows 0 entries for 2025–26, a disambiguation artefact. I did not find a new relevant paper by web search, but this check is weak.
- **Egerstedt group (UC Irvine).** Not on the user's list. Karam, Lin, Butler, Egerstedt 2026 (Q0, Rank 9) is a learned team-composition paper from this lab to watch.

### Inferences
- The likeliest next competitor is Sartoretti's group. They have learned exploration (MARVEL/Dec-MARVEL/GRATE), learned heterogeneous allocation (HetMRTA) and implicit rendezvous (IR2), but have not yet combined them. A paper merging these would be a direct competitor. Nothing of that kind was visible on S2 or arXiv as of 2026-11-01.

### Gaps
- S2 author disambiguation is unreliable for Amato, Prorok and Hollinger (0–4 papers listed for 2025–26). I fetched no lab publication pages, because of the tool-call budget. A manual look at each lab's 2026 publications page would close this gap.
