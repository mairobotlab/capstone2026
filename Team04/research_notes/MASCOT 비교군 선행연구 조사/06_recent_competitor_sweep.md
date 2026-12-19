# Recent (2024-01 to 2026-10) direct-competitor sweep for MASCOT's claim

Claim under test: a learned, decentralised meet-to-merge / composition decision (whom to meet, part or dock) for physically docking modules, made under physically carried knowledge (radio 1-3 m), during exploration of an unknown room, generated from a system descriptor so the same framework transfers to other reconfigurable robot systems.

Verdict codes: **A** = direct competitor (must be compared and discussed); **B** = baseline candidate; **C** = cite-only. Verification codes: **FT** = full text read; **AB** = abstract read (arXiv/S2/Crossref/publisher); **SN** = search-snippet or secondary summary only; **TI** = title/metadata only. No full texts were read in this sweep. The one exception is page 1 of Xiao et al. (IJRR 2025).

Method and tools (sweep run on 2026-10-31):
- **Forward citations:** Semantic Scholar Graph API `citations` endpoint, unauthenticated, with retry and backoff. OpenAlex `cites:` was tried but hit the shared free-tier limit (HTTP 429) after one query. That query showed 0 citers for CASH, so OpenAlex lags S2 here. Google Scholar "cited by" was not reachable (no API).
- **Keyword searches:** 20 arXiv API phrase queries (`abs:"..."`) plus about 25 general web searches. The S2 keyword `search` endpoint was throttled ("giveup" after 12 retries) and contributed little.
- **Metadata:** arXiv `id_list` for 40 IDs, and Crossref for DOIs, authors and pages.

## Q1. Forward-citation sweep of the closest prior works: what cites them, and is any citer a competitor?

### Takeaway
I screened 378 unique citing records (400 rows) across 16 seed records. None learns a decentralised decision to physically dock or undock robots while exploring an unknown environment with carried knowledge. The relevant 2024–2026 citers are learned or negotiated dynamic team formation (Teamformer, IAOM, LGTC-IPPO, SADCHER, Proactive Collaboration, STAF), capability-conditioned heterogeneous MARL (CASH follow-ups, Cai et al., SHPPO, HetNet, Events-as-Triggers), and communication-limited exploration (Dec-MARVEL, DORA, MAST). All are B or C.

### Cited Findings
**Screening counts per seed (Semantic Scholar, snapshot 2026-10-31; total / 2024+ / relevant kept):**
- CASH (Fu, Jain, Howell, Ravichandar), arXiv 2501.06058, accepted at CoRL 2025 per the arXiv comment. Counts: **4 / 4 / 2 kept** (Events-as-Triggers; JaxRobotarium, a benchmark only). — [arXiv](https://arxiv.org/abs/2501.06058). An AAMAS 2025 extended-abstract version exists under the title "Learning Flexible Heterogeneous Coordination with Capability-Aware Shared Hypernetworks". — [AAMAS 2025 pdf](https://aamas.csc.liv.ac.uk/Proceedings/aamas2025/pdfs/p2526.pdf)
- Howell et al., "Generalization of Heterogeneous Multi-Robot Policies via Awareness and Communication of Capabilities", CoRL 2023. Counts: **10 / 9 / 4 kept** (CASH, Cai et al. IROS 2024, trait-aware pursuit EAAI 2025, CoRE 2026). — [arXiv 2401.13127](https://arxiv.org/abs/2401.13127)
- IR2 (Tan, Ma, Liang, Chng, Cao, Sartoretti), IROS 2024 per S2. Counts: **20 / 20 / 5 kept** (Dec-MARVEL, MARVEL, MEF-Explore, Intermittent Rendezvous MILP, DORA). — [arXiv 2409.04730](https://arxiv.org/abs/2409.04730)
- HetMRTA (Dai et al.), RA-L 2025, DOI 10.1109/LRA.2025.3534682. Counts: **46 / 45 / 8 kept** (Teamformer, SADCHER, LGTC-IPPO, RL heterogeneous allocation under spatio-temporal uncertainty, model-based RL heterogeneous assignment, ARMATA, plus two surveys). — [Semantic Scholar](https://www.semanticscholar.org/paper/2baf5fc029effc9a6b3790a7221dc84dba9a0f8e)
- Roehr, "Active Exploitation of Redundancies in Reconfigurable Multirobot Systems", IEEE T-RO 2021, DOI 10.1109/TRO.2021.3118284. Counts: **7 / 6 / 1 kept** ("Context-attentive robot reconfiguration for human-machine space missions", J. Phys. Conf. Ser. 2024, a context-awareness architecture with no learned reconfiguration decision). — [arXiv 2106.12079](https://arxiv.org/abs/2106.12079); [citer, S2](https://www.semanticscholar.org/paper/c01c4bf6cee508574e746acc39ec7df5e6b1601b)
- Dai, Bidwai, Sartoretti, "Dynamic Coalition Formation and Routing for Multirobot Task Allocation via RL", ICRA 2024, DOI 10.1109/ICRA57147.2024.10611244. Counts: **21 / 21 / 7 kept** (Teamformer, IAOM, SADCHER, Hypergraph-NN coalitions, Iterative Clustering, Proactive Collaboration in Nat. Commun., Collaboration survey). — [Semantic Scholar](https://www.semanticscholar.org/paper/715a365578c69d57eabd2315a54fd72a01055a41)
- Bramblett & Bezzo epistemic planning, three seed records: ICRA 2023 (12 / 10), Frontiers 2023 (7 / 7), IROS 2024 (7 / 7). Kept 5: Bramblett et al. 2025 active epistemic inference; Reasoner et al. IROS 2025; Dec-MARVEL; Probabilistic Peer Intent 2026; "The Sound of Silence" RA-L 2024. All are cite-only, and none learns composition. — [ICRA 2023 arXiv 2302.10393](https://arxiv.org/abs/2302.10393); [IROS 2024 arXiv 2403.00641](https://arxiv.org/abs/2403.00641); [Frontiers 2023](https://doi.org/10.3389/frobt.2023.1149439)
- HetGPPO (Bettini et al., AAMAS 2023). Counts: **70 / 55 / 12 kept** (STAF, BOFD fleet design, SHPPO, Unified Action Space, HHAC, Predicting Specialization, HM-MATAS NeurIPS 2025, DC-Ada, Continual Graph MARL, Events-as-Triggers, CASH, Cai et al.). — [arXiv 2301.07137](https://arxiv.org/abs/2301.07137)
- Pathak et al., "Learning to Control Self-Assembling Morphologies", NeurIPS 2019. Counts: **172 / 71 / 5 kept** (Rusin & Medvet, Artificial Life 2024; Task-Adaptive Morphology Design, SmartIoT 2026; terrain-aware morphology search for SMRR, ASC 2026; Cellular Space Robots cross-configuration skills, AST 2026; Emergent interactions in robotic matter 2025). Almost all 2024+ citers are single-body morphology, co-design or cross-embodiment work, and none decides multi-robot docking during a mission. — [arXiv 1902.05546](https://arxiv.org/abs/1902.05546)
- CATMiP (Farjadnasab & Sirouspour), RAS 194:105131 (2025), DOI 10.1016/j.robot.2025.105131. S2 holds this record under the corrupted title "Robotics and Autonomous Systems", and arXiv-ID lookup returned 404. Counts: **3 / 3 / 2 kept** (MAST; Staggered Participation Learning). — [arXiv 2410.06372](https://arxiv.org/abs/2410.06372); [S2 record](https://www.semanticscholar.org/paper/171c1f8205f16bc209872982945963cadcf4f8c3)
- Extra seeds:
  - Butler & Hays, "Task allocation for reconfigurable teams", RAS 2015: 9 / 1 / 0.
  - "Auction-based task allocation for teams of self-reconfigurable robots", ISIC 2012: 3 / 0 / 0.
  - IM-RMARL (Mechatronics 2024): 7 / 7 / 0 (only a 2026 search-and-rescue survey).
  - DMADDPG (ICRA 2024): 2 / 2 / 0.
  - — [Butler & Hays DOI](https://doi.org/10.1016/j.robot.2015.02.001)

**Relevant citers, with abstract-level details:**
- **Teamformer** (Boehme & Hollinger, ICRA 2026, pp. 495–502). Formulates a Team Formation MDP (TF-MDP) to train a scalable, decentralised transformer policy that dynamically forms heterogeneous teams for diverse tasks. It generalises to combinations of 100 robot and task types and runs decentralised on up to 20 Robotarium robots. Teams are logical, not physical, and the abstract does not mention exploration or communication limits. — [S2 abstract](https://www.semanticscholar.org/paper/220996ec357a539a9456212886c480ca020f8193); [DOI](https://doi.org/10.1109/ICRA57385.2026.11696548)
- **IAOM** (Long & Liang, RA-L 11:9120–9127, 2026). Dynamic cooperative task allocation in multi-stage scout-rescue missions "with unknown and evolving task demands". A GAT-PPO policy on an intention graph is coupled to a hybrid-A* motion layer, so "allocation, coalition formation, and congestion handling" are optimised jointly. It reports up to about 20% shorter makespan than the best baseline. — [S2 abstract](https://www.semanticscholar.org/paper/b35db4d04f4b9fcecde60a103f5fff1a535ff1ac); [DOI](https://doi.org/10.1109/LRA.2026.3703220)
- **LGTC-IPPO** (Marino, Restrepo, Pacchierotti, Robuffo Giordano, RA-L 10(8):8123–8130, 2025). Decentralised IPPO plus dynamic cluster consensus "that allows agents to form and adapt local sub-teams based on resource demands". — [arXiv 2503.02437](https://arxiv.org/abs/2503.02437)
- **SADCHER** (Bichler, Matoses Gimenez, Alonso-Mora, MRS 2025). Imitation-learned graph-attention and transformer reward prediction plus bipartite matching for real-time scheduling with dynamic coalitions and precedence. Code and a dataset of 250k optimal schedules are released. — [arXiv 2510.14851](https://arxiv.org/abs/2510.14851)
- **Proactive Collaboration via Autonomous Interaction** (Li, Zhang, Yang, Hu, Wang, Wang, Li, Guo, Liu; Nat. Commun. 17:6306, 2026). The working team "autonomously recruits or releases members as tasks evolve" via "need-driven multi-round communication… negotiated task allocation, and dynamic team resizing", tested on real robots and in simulation. — [S2 abstract](https://www.semanticscholar.org/paper/da10fb2056c383afed77727c8304a7d7e217c0cf); [DOI](https://doi.org/10.1038/s41467-026-72797-8)
- **STAF** (Deng, Gao, Jose, Wigness, Rogers, Reily, Reardon, Zhang; CoRL 2025, PMLR 305:2665–2677). A learned hierarchical method: a deep graph cut splits the team into subteams, graph learning coordinates them, and RL handles low-level control. The goal is formation navigation through narrow passages. — [arXiv 2509.16412](https://arxiv.org/abs/2509.16412); [PMLR](https://proceedings.mlr.press/v305/deng25b.html)
- **Hypergraph Neural Networks for Coalition Formation Under Uncertainty** (Koresis, Akasiadis, Chalkiadakis, Algorithms 18(11):724, 2025). An HGNN learns the values of coalition-task configurations, and informed search uses that output to propose coalitions. — [S2 abstract](https://www.semanticscholar.org/paper/aa451e8ce98a8907e57fbab296fdbbbcac108f10); [DOI](https://doi.org/10.3390/a18110724)
- **Cai, He, Guo, Yau, Lv** (IROS 2024). Transformer MARL with GNN and self-attention plus a "capability-oriented decoder" that acts autoregressively. It targets combinatorial generalisation to new team compositions and sizes, with decentralised decisions. — [DOI](https://doi.org/10.1109/IROS58592.2024.10802580)
- **Events as Triggers for Behavioral Diversity in MARL** (Büchi, Flageat, Sebastián, Prorok; arXiv 2605.12388, 2026). An event-based hypernetwork generates LoRA modules over a shared team policy, giving "on-the-fly agent-policy reconfiguration in response to events". The reconfiguration is behavioural, not physical. — [arXiv](https://arxiv.org/abs/2605.12388)
- **Dec-MARVEL** (Cho, Chiun, Sartoretti, Nam; arXiv 2607.09060). Decentralised, communication-free, budget-constrained multi-UAV exploration. — [arXiv](https://arxiv.org/abs/2607.09060)
- **DORA** (Diller, Cladera, Taylor, Kumar; arXiv 2609.36395). Heterogeneous mission-aware coverage under intermittent communication. Relaying is driven by the value of information relative to each teammate's estimated knowledge, and the method is not learned. — [arXiv](https://arxiv.org/abs/2609.36395)
- **MAST** (Owerko, Vatnsdal, Agarwal, Kumar, Ribeiro; arXiv 2509.17195). An imitation-learned decentralised transformer communication policy under limited communication range. — [arXiv](https://arxiv.org/abs/2509.17195)
- **Staggered Participation Learning, SPL** (Qiao, Hu, Nguyen, Cao, Sukkarieh; arXiv 2610.07578, 2026). MARL where earlier agents leave information that later agents use. This is the closest learning-side analogue to "knowledge carried forward in time". — [arXiv](https://arxiv.org/abs/2610.07578)
- **Rusin & Medvet** (Artificial Life 2024, DOI 10.1162/artl_a_00447). Optimised controllers for simulated modular soft robots whose modules "contract, expand, attach, and detach". Studies how perception, actuation and communication affect collective intelligence (abstract read via the S2 citations API). — [DOI](https://doi.org/10.1162/artl_a_00447)

### Inferences
- The project's October 2026 conclusion holds under forward citation: none of the 2025–2026 citers of CASH, CATMiP, IR2, Roehr 2021 or Pathak 2019 combines (i) physical coupling decisions, (ii) learning, (iii) decentralised execution with carried knowledge and (iv) exploration.
- The 2026 trend is toward learned *logical* team formation: Teamformer, IAOM, Proactive Collaboration and SADCHER. MASCOT's novelty therefore has to rest on physical coupling (capability, sensing and communication change with composition) and on knowledge carried between contacts. "Dynamic team formation is learned" alone would be undercut.
- The S2 citer counts for CASH (4) and CATMiP (3) look low for 9–12-month-old CoRL/RAS papers. Coverage of very recent citers is probably incomplete (see Gaps).

### Gaps
- Google Scholar "cited by" could not be queried (no API, scraping blocked), and OpenAlex `cites:` was rate-limited after one query. Recent citers indexed only by Scholar may be missing, especially 2026 conference papers.
- No full texts were read. The Proactive Collaboration mechanism (LLM negotiation vs learned policy) is not verifiable from the abstract, and the Nature page redirected to a login.
- The project's list names Butler & Fabricant as a seed, but it was not resolved or swept.
- A Bramblett & Bezzo IROS 2022 seed was not found as a separate record; the three records swept were ICRA 2023, Frontiers 2023 and IROS 2024.

## Q2. Keyword searches (arXiv, Semantic Scholar, web) for 2024–2026: what new candidates appear?

### Takeaway
The keyword sweep surfaced three classes the citation sweep missed. The first is two same-group "reconfigurable robot split/reorganise" MARL papers (IM-RMARL, Mechatronics 2024; DMADDPG, ICRA 2024). The second is a transport-domain DQN that learns when physically modular vehicles split and merge (Liu, Chen & Wang, TR-B 2024). The third is physical self-assembly hardware (LEGION, BEATLE, MobiDock, Morphogenetic Assembly, lunar Dec-RL) whose dock/undock decisions are not learned. None is a full competitor, but IM-RMARL needs a full-text read before it can be ruled out.

### Cited Findings
**Screening counts:** 20 arXiv phrase queries returned 111 records, 82 of them 2024+. Most were off-topic. For example, "reconfigurable" AND MARL returned 21 2024+ hits that were almost all RIS/antenna papers. About 25 web searches were also screened. Three arXiv queries returned zero records: modular robot + RL + dock/merge/split; docking + multi-robot + RL; morphology + task allocation + multi-robot.

**Candidates found:**
- **IM-RMARL**: Zhao, Li, Lu, Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent reinforcement learning", Mechatronics 101:103206 (2024), DOI 10.1016/j.mechatronics.2024.103206. From the University of Electronic Science and Technology of China (UESTC). According to the abstract snippet, it introduces "an agent mapping mechanism and isomorphic experience sharing mechanism to solve the modeling problem of agent split and reorganization of reconfigurable robot in the process of transportation", built on MADDPG. Verification: SN plus Crossref metadata. The full abstract was not retrievable (ScienceDirect 403; S2 has no abstract). — [Crossref DOI](https://doi.org/10.1016/j.mechatronics.2024.103206); [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710); [napstic record](https://search.napstic.cn/literature/periodical/0220241000518524)
- **DMADDPG**: "Dynamic Multi-Agent Deep Deterministic Policy Gradient for Autonomous Navigation of Reconfigurable Unmanned Aerial Vehicle", ICRA 2024, pp. 10574–10580, DOI 10.1109/ICRA57147.2024.10611422. Crossref lists the authors as "Lu Xin, Wu Zegui, Zhao Ruqing, Li Fusheng" (same group as IM-RMARL). A ResearchGate summary says it proposes simultaneous target assignment and path planning (STAPP) based on MADDPG. Verification: TI/SN; no abstract was retrievable. — [Crossref DOI](https://doi.org/10.1109/ICRA57147.2024.10611422); [ResearchGate](https://www.researchgate.net/publication/382990914_Dynamic_Multi-Agent_Deep_Deterministic_Policy_Gradient_for_Autonomous_Navigation_of_Reconfigurable_Unmanned_Aerial_Vehicle)
- **Liu, Chen, Wang**, "Alleviating bus bunching via modular vehicles", Transportation Research Part B (Nov 2024), DOI 10.1016/j.trb.2024.103051. Modular autonomous vehicles "split and merge en route". A customised DQN (multiple replay buffers, penalised ruin state) "optimize[s] the splitting and merging strategy for each MAV", using catch-up splits and holding splits. It beats a myopic MAV strategy and two-way-looking holding. Verification: SN (secondary summary). — [Crossref DOI](https://doi.org/10.1016/j.trb.2024.103051); [x-mol summary](https://x-mol.com/paper/1857650618170437632)
- **Tian, Yu, Liang, Lin, Yang, Wang**, "Operation design of last-mile transit service with modular vehicles", SSRN 2025, DOI 10.2139/ssrn.5574006. A two-stage route-stop RL framework (SAC plus an optimisation model) decides dispatching and module coupling/decoupling under spatially heterogeneous demand. Verification: SN. — [Crossref DOI](https://doi.org/10.2139/ssrn.5574006); [TRID](https://trid.trb.org/View/2714776)
- **Multi-Modal Decentralized RL for Modular Reconfigurable Lunar Robots** (Mishra, Santra, Neppel, Rossi Lombardi, Karimov, Uno, Yoshida; IEEE iSpaRo 2025). Per-module policies (SAC for wheels, PPO for limbs) generalise zero-shot to unseen configurations. Field tests showed only "preliminary alignment for reconfiguration". Verification: AB. — [arXiv 2510.20347](https://arxiv.org/abs/2510.20347)
- **MobiDock** (Nguyen et al., arXiv 2510.27178, submitted to IROS 2026). Two mobile manipulators physically dock (AprilTag vision plus a screw-lock) into one bimanual platform, which beats two separate robots on stability and speed. The abstract describes no learned decision of when to dock. Verification: AB. — [arXiv](https://arxiv.org/abs/2510.27178)
- **Morphogenetic Assembly and Adaptive Control for Heterogeneous Modular Robots** (Meng et al., ICRA 2026). A mobile manipulator assembles modules. A hierarchical planner (bidirectional heuristic search plus A*) and an annealing MPPI controller handle the rest, with no RL. Verification: AB. — [arXiv 2602.10561](https://arxiv.org/abs/2602.10561)
- **LEGION** (Sugihara et al., arXiv 2605.19431, 2026) and **BEATLE** (Sugihara et al., arXiv 2404.09153, 2024). Aerial modules that dock in flight. BEATLE's reconfiguration motion uses a finite-state-machine planner, so neither learns when to merge. Verification: AB. — [LEGION](https://arxiv.org/abs/2605.19431); [BEATLE](https://arxiv.org/abs/2404.09153)
- **Marsupial teams:**
  - Zacharia, Dharmadhikari, Alexis (RA-L 2025) deploy the aerial robot where its expected gain "significantly exceeds that of the ground robot" using graph-based planning with compressed map sharing. Not learned. — [arXiv 2509.07655](https://arxiv.org/abs/2509.07655)
  - Hu, Jayawardhana, Cao (IEEE L-CSS 2025) give an equilibrium-driven carrier-passenger separation controller. — [arXiv 2506.13198](https://arxiv.org/abs/2506.13198)
  - A web search for learned marsupial deployment timing found only planning/MCTS deployment work. — [Stochastic assignment for marsupial robots](https://arxiv.org/abs/2110.10237)
- **HOLA** (Li, Xue, Mo, Liu, Wang, Wen, Zhang, Mou, Pan; arXiv 2607.04972, 2026). "Open adaptive multi-robot teaming" with a hypergraphic-form game "when team composition changes dynamically within episodes". Zero-shot hardware transfer to Crazyflie and Zsibot L1 for cooperative pursuit. Verification: AB. — [arXiv](https://arxiv.org/abs/2607.04972)
- **Heterogeneous Policy Networks for Composite Robot Team Communication and Coordination** (Seraj, Paleja, …, Gombolay; T-RO per the arXiv comment, 2026). Here "composite" means heterogeneous members with different state, action and observation spaces, not physical coupling. It learns binarised heterogeneous communication. Verification: AB. — [arXiv 2606.20962](https://arxiv.org/abs/2606.20962)
- **Learning Bilateral Team Formation in Cooperative MARL** (Moslemi & Lee, CoCoMARL workshop at RLC 2025). Two-sided team formation in dynamic populations. Verification: AB. — [arXiv 2506.20039](https://arxiv.org/abs/2506.20039)
- **Open-team MARL:** CIAO, "Open Ad Hoc Teamwork with Cooperative Game Theory" (Wang, Li, Zhang, Pan, Kaski; ICML 2024, code released), and PC3D (Akman & Kucharski, arXiv 2605.10377, 2026), which handles episodic roster variation. Verification: AB. — [CIAO](https://arxiv.org/abs/2402.15259); [PC3D](https://arxiv.org/abs/2605.10377)
- **Capability-aware / descriptor items:**
  - D-VLC (Zhou et al., arXiv 2607.29009): VLM-based, decentralised, asynchronous, capability-aware collaboration in unknown environments with a "unified action interface" and no robot-specific training. — [arXiv](https://arxiv.org/abs/2607.29009)
  - MOSAIC (Oberacker et al., IEEE T-FR 2026): capability-based exploration task allocation in a lunar-analogue field test, with lessons on team composition. — [arXiv 2601.23038](https://arxiv.org/abs/2601.23038)
  - URMA "One Policy to Run Them All" (Bohlinger et al., arXiv 2409.06366): morphology-agnostic encoders for cross-embodiment locomotion. The venue was not stated in the arXiv comment and is unverified. — [arXiv](https://arxiv.org/abs/2409.06366)
  - CA-HCBF (Kim, Zhang, Luo, Lyu, arXiv 2604.13245): capability-aware CBFs, not learned composition. — [arXiv](https://arxiv.org/abs/2604.13245)
- **Fleet / team composition:**
  - BOFD (Molina Concha et al., arXiv 2408.11751): multi-objective Bayesian optimisation over heterogeneous fleet compositions for RL-based multi-robot exploration. It is offline design and stresses that "modifying the fleet composition results in changes in the learned behavior". — [arXiv](https://arxiv.org/abs/2408.11751)
  - Mieczkowski et al. (arXiv 2503.15703): a closed-form bound for when specialisation pays, based on task parallelisability. — [arXiv](https://arxiv.org/abs/2503.15703)
- **Asynchronous macro-action MARL:** Xiao, Tan, Hoffman, Xia, Amato, "Asynchronous multi-agent deep reinforcement learning under partial observability", IJRR 2025, DOI 10.1177/02783649241306124. It gives value-based and policy-gradient macro-action MARL in decentralised, centralised and CTDE paradigms, tested on real robots. Verification: page 1 read. — [PDF](https://www.ccs.neu.edu/home/camato/publications/xiao-et-al-2025.pdf)

### Inferences
- IM-RMARL and DMADDPG are the only 2024+ robotics papers found whose stated subject is learned MARL for agents that split and reorganise in a reconfigurable robot. The snippets suggest a fixed-structure transport/navigation setting with an "agent mapping" bookkeeping mechanism, not exploration, carried knowledge or a composition value. That reading is an inference until the full text is read.
- Liu, Chen & Wang (TR-B 2024) shows that a per-unit learned split/merge policy for physically modular vehicles already exists, outside robotics. MASCOT should not claim "first learned physical split/merge decision". It can claim the robotics, exploration and carried-knowledge setting, and the descriptor-generated transfer.
- The physical-docking hardware line (LEGION, BEATLE, MobiDock, lunar Dec-RL, Morphogenetic Assembly) increasingly motivates "when to dock" as an open decision problem. That is useful framing support for MASCOT.

### Gaps
- Full texts or abstracts of IM-RMARL and DMADDPG could not be retrieved (ScienceDirect and IEEE pages are blocked or JS-only, and S2 has no abstracts). Whether their split/reorganise *decision* is learned, scripted or externally triggered is unverified.
- The S2 keyword search endpoint was throttled, so the S2 keyword queries in the brief were effectively run via arXiv API and web search instead. arXiv `abs:"phrase"` matching is strict and misses paraphrases.
- Two surfaced titles were not screened: "Federated Single-Agent Robotics" (arXiv 2604.11028) and "Modular Reinforcement Learning For Cooperative Swarms" (arXiv 2605.04939). — [2604.11028](https://arxiv.org/pdf/2604.11028); [2605.04939](https://arxiv.org/pdf/2605.04939)
- Ravichandar lab titles seen only on the lab site were not screened: "Resilient Coalition Formation in Heterogeneous Teams via Imitation Learning" (year not verified); "Learning and Optimizing the Efficacy of Spatio-Temporal Task Allocation under Temporal and Resource Constraints" (2026 preprint). — [STAR lab](https://star-lab.cc.gatech.edu/papers/srikanthan-resilient-imitation)

## Q3. Per-paper assessment against MASCOT's claim: competitor / baseline / cite-only

### Takeaway
No paper qualifies as a confirmed **A**. One is **A-provisional**: IM-RMARL (with sibling DMADDPG), which stays A until its full text shows it is not a learned split/merge decision under exploration. The baseline candidates (**B**) are Teamformer, IAOM, CATMiP, CASH, IR2, HetMRTA/Dai 2024, the Amato-lab macro-action MARL (Xiao et al. 2025), and optionally LGTC-IPPO. Everything else is **C**. Liu, Chen & Wang (TR-B 2024) and Proactive Collaboration (Nat. Commun. 2026) are must-cite C's because they pre-empt "first learned physical split/merge" and "first autonomous recruit/release" wording respectively.

### Cited Findings
For each paper: what is learned; physical coupling; decentralised; communication limits; unknown environment; transfer; verdict, verification level, and the one-line structural difference from MASCOT.

**A-provisional**
- **IM-RMARL** (Mechatronics 2024).
  - Learned: MADDPG-based MARL with agent mapping and isomorphic experience sharing.
  - Coupling: "agent split and reorganization of reconfigurable robot" during transport, so physical coupling is likely.
  - Decentralised: unknown (MADDPG is centralised-critic CTDE).
  - Communication limits, exploration, cross-system transfer: none stated.
  - Verdict: **A-provisional**, verification SN/TI.
  - Difference: the setting is transport by one reconfigurable robot system with known objectives, with no exploration, carried knowledge or descriptor transfer. This must be confirmed from the full text. — [DOI](https://doi.org/10.1016/j.mechatronics.2024.103206); [snippet source](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710)
- **DMADDPG** (ICRA 2024, same group).
  - Learned: dynamic MADDPG for target assignment and path planning of a reconfigurable UAV.
  - Physical coupling: unknown.
  - Verdict: **A-provisional → likely C**, verification TI/SN.
  - Difference: navigation of a reconfigurable UAV, with no evidence of a learned merge decision. — [DOI](https://doi.org/10.1109/ICRA57147.2024.10611422)

**B — baseline candidates**
- **Teamformer** (ICRA 2026).
  - Learned: a decentralised transformer policy for dynamic heterogeneous team formation (TF-MDP).
  - Coupling: none (logical teams). Communication limits and exploration: not stated.
  - Transfer: 100 robot and task types.
  - Verdict: **B**, verification AB. It is the strongest 2026 learned team-formation baseline for MASCOT's composition head; it could be run with MASCOT compositions as "teams".
  - Difference: tasks are known and teams carry no physical capability change, sensing change or knowledge-carrying contact. — [S2](https://www.semanticscholar.org/paper/220996ec357a539a9456212886c480ca020f8193)
- **IAOM** (RA-L 2026).
  - Learned: GAT-PPO over an intention graph for allocation plus coalition formation.
  - Coupling: none. Task demands are "unknown and evolving" (scout-rescue). Objective: makespan.
  - Decentralised and communication limits: not stated.
  - Verdict: **B**, verification AB. It is the closest found for criterion (2), learned coalitions with demands discovered over time.
  - Difference: coalitions are logical and allocation-level, with no physical coupling or carried knowledge. — [S2](https://www.semanticscholar.org/paper/b35db4d04f4b9fcecde60a103f5fff1a535ff1ac)
- **CATMiP** (RAS 2025, seed).
  - Learned: a class-based macro-action Dec-POMDP with an asynchronous multi-agent transformer, under sporadic ad hoc communication. It generalises to team sizes and compositions and has code (github.com/mylad13/CATMiP).
  - Verdict: **B**, verification AB.
  - Difference: composition is fixed within an episode and there is no coupling decision. — [arXiv](https://arxiv.org/abs/2410.06372)
- **Xiao et al., asynchronous macro-action MARL** (IJRR 2025).
  - Verdict: **B** (algorithmic baseline for MASCOT's asynchronous macro-action actor), verification page 1.
  - Difference: generic method with no composition decision. — [PDF](https://www.ccs.neu.edu/home/camato/publications/xiao-et-al-2025.pdf)
- **CASH** (CoRL 2025), **IR2** (IROS 2024), **HetMRTA** (RA-L 2025), **Dai et al.** (ICRA 2024): already in the project's list. They stay **B** (CASH for capability-conditioned generalisation, IR2 for learned rendezvous, HetMRTA/Dai for learned coalition MRTA). No newer version superseding them was found. — [CASH](https://arxiv.org/abs/2501.06058); [IR2](https://arxiv.org/abs/2409.04730)
- **LGTC-IPPO** (RA-L 2025).
  - Learned: decentralised IPPO with dynamic local sub-team clustering.
  - Verdict: **B-optional / C**, verification AB.
  - Difference: resource-allocation sub-teams with no physical coupling or exploration. — [arXiv](https://arxiv.org/abs/2503.02437)

**C — cite-only (must-cite marked ★)**
- ★ **Liu, Chen, Wang** (TR-B 2024). DQN learns per-vehicle en-route split/merge of physically modular buses. Verification SN. Difference: known route network and demand, a one-dimensional line with no exploration, sensing or knowledge-carrying, and a different domain. It pre-empts "first learned physical split/merge". — [DOI](https://doi.org/10.1016/j.trb.2024.103051)
- **Tian et al.** (SSRN 2025). SAC plus optimisation for modular-vehicle coupling and dispatch. Verification SN. Same difference as above. — [DOI](https://doi.org/10.2139/ssrn.5574006)
- ★ **Proactive Collaboration** (Nat. Commun. 2026). Autonomous recruit/release and team resizing through negotiated multi-round communication. Verification AB. Difference: logical membership, apparently negotiation/LLM-driven rather than a learned value over compositions (inference), with no physical coupling. — [S2](https://www.semanticscholar.org/paper/da10fb2056c383afed77727c8304a7d7e217c0cf)
- **STAF** (CoRL 2025). Learned team splitting via a deep graph cut, for formation navigation. Verification AB. Difference: formation geometry, no capability-changing coupling. — [arXiv](https://arxiv.org/abs/2509.16412)
- **SADCHER** (MRS 2025). Imitation-learned dynamic-coalition scheduling. Verification AB. Difference: centralised with known tasks. — [arXiv](https://arxiv.org/abs/2510.14851)
- **Hypergraph-NN coalition values** (Algorithms 2025). Learned coalition-value model plus search. This is structurally the nearest to MASCOT's "value learner over compositions". Verification AB. Difference: static coalition-task matching with no physical or temporal decision. — [DOI](https://doi.org/10.3390/a18110724)
- **HOLA** (arXiv 2026). Open teaming with in-episode composition change and hardware transfer. Verification AB. Difference: partners join or leave exogenously and are not chosen or merged. — [arXiv](https://arxiv.org/abs/2607.04972)
- **Events as Triggers** (arXiv 2026). Verification AB. Difference: behavioural reconfiguration only. — [arXiv](https://arxiv.org/abs/2605.12388)
- **Cai et al.** (IROS 2024), **SHPPO** (Neurocomputing 2024), **HetNet T-RO 2026**, **HHAC** (IEEE TCDS 2025), **Unified Action Space** (arXiv 2408.07395). Heterogeneous MARL that generalises across team compositions or sizes. Verification AB. Difference: composition is exogenous. — [Cai DOI](https://doi.org/10.1109/IROS58592.2024.10802580); [SHPPO](https://arxiv.org/abs/2404.03869); [HetNet](https://arxiv.org/abs/2606.20962); [HHAC DOI](https://doi.org/10.1109/TCDS.2025.3570497); [UAS](https://arxiv.org/abs/2408.07395)
- **Open-team MARL:** CIAO (ICML 2024), PC3D (2026), Bilateral Team Formation (RLC workshop 2025). Verification AB. Difference: teams are formed abstractly in MARL benchmarks. — [CIAO](https://arxiv.org/abs/2402.15259); [PC3D](https://arxiv.org/abs/2605.10377); [Bilateral](https://arxiv.org/abs/2506.20039)
- **BOFD** (arXiv 2024): offline fleet composition. **Predicting Specialization** (arXiv 2025). Verification AB. Difference: design-time, not in-mission. — [BOFD](https://arxiv.org/abs/2408.11751); [Specialization](https://arxiv.org/abs/2503.15703)
- **Communication-limited exploration:** Dec-MARVEL, MARVEL (ICRA 2025), DORA, MAST, SPL, Bramblett et al. 2025, Reasoner et al. (IROS 2025). Verification AB. Difference: fixed teams with no coupling decision. SPL is the closest to "knowledge left for later agents". — [Dec-MARVEL](https://arxiv.org/abs/2607.09060); [MARVEL](https://arxiv.org/abs/2502.20217); [DORA](https://arxiv.org/abs/2609.36395); [MAST](https://arxiv.org/abs/2509.17195); [SPL](https://arxiv.org/abs/2610.07578); [Bramblett 2025](https://arxiv.org/abs/2501.03907); [Reasoner DOI](https://doi.org/10.1109/IROS60139.2025.11246158)
- **Physical reconfiguration hardware/control:** lunar Dec-RL (iSpaRo 2025), MobiDock, Morphogenetic Assembly (ICRA 2026), LEGION, BEATLE, Rusin & Medvet (Artificial Life 2024), and the marsupial papers (Zacharia RA-L 2025; Hu L-CSS 2025). Verification AB. Difference: the dock/undock or deploy decision is scripted, planned or human-given, not learned under exploration. — [lunar](https://arxiv.org/abs/2510.20347); [MobiDock](https://arxiv.org/abs/2510.27178); [Morphogenetic](https://arxiv.org/abs/2602.10561); [LEGION](https://arxiv.org/abs/2605.19431); [BEATLE](https://arxiv.org/abs/2404.09153); [Zacharia](https://arxiv.org/abs/2509.07655); [Hu](https://arxiv.org/abs/2506.13198)
- **Descriptor- or capability-conditioned transfer outside learned composition:** D-VLC (2026), MOSAIC (T-FR 2026), URMA (2024), CA-HCBF (2026). Verification AB. Difference: transfer across embodiments or capabilities without endogenous team restructuring. — [D-VLC](https://arxiv.org/abs/2607.29009); [MOSAIC](https://arxiv.org/abs/2601.23038); [URMA](https://arxiv.org/abs/2409.06366)
- **Older, newly surfaced:** Wu et al., "Learning to Self-Reconfigure for Freeform Modular Robots via Altruism MARL" (AAMAS 2023), a MARL self-reconfiguration planner for one modular robot. Verification TI/SN. Difference: shape reconfiguration of one body, not team composition for a mission. — [NWPU record](https://pure.nwpu.edu.cn/en/publications/learning-to-self-reconfigure-for-freeform-modular-robots-via-altr/)

### Inferences
- **Novelty wording.** The defensible core is the conjunction of three things: (a) learned, decentralised, in-mission choice of whom to meet and whether to dock or part, where docking changes carrying capability, sensing and communication; (b) knowledge physically carried between 1–3 m contacts during exploration of an unknown room; (c) a composition value generated from a system descriptor so it transfers across reconfigurable systems.
- **Wording to avoid.** Each piece alone is now covered: (a)-logical by Teamformer, IAOM and Proactive Collaboration; (a)-physical-but-known-world by Liu, Chen & Wang and possibly IM-RMARL; (b) by IR2, Dec-MARVEL and DORA; (c)-for-policies by CASH and URMA. So no "first learned split/merge" or "first learned team formation".
- **Baselines.** For the composition head, Teamformer and IAOM are the natural learned baselines (logical team formation given the same capability features), with CATMiP as the macro-action actor baseline. For "whom to meet", IR2 is the learned rendezvous baseline. A "never dock / always dock / scripted dock" ablation stays necessary because no learned physical-dock baseline exists in robotics.
- **Reviewer risk.** The most likely objection is "this is coalition formation (Teamformer/IAOM) plus rendezvous (IR2)". The rebuttal must show the physical coupling side-effects (capability unlocks, sensing loss, communication merge) that those methods cannot represent, ideally by running Teamformer-style logical teams in MASCOT's sim and showing where they fail.

### Gaps
- IM-RMARL and DMADDPG remain unread. Their full texts (Mechatronics 101:103206; ICRA 2024 pp. 10574–10580) should be obtained through institutional access before the A label can be removed.
- The learning paradigm of Teamformer (RL vs imitation), its communication assumptions, and code availability were not in the abstract. The code status of IAOM is also unknown.
- Whether Liu, Chen & Wang's DQN is per-vehicle decentralised or centralised is not verified (secondary summary only).

## Q4. Survey papers (2023–2026) a related-work section should cite

### Takeaway
There is no survey specifically on *learning* for reconfigurable multi-robot teams, which itself supports the gap claim. A related-work section should combine modular/self-reconfigurable robot surveys (hardware and reconfiguration planning) with MRTA-with-DRL, cooperative-exploration and multi-agent embodied-AI surveys.

### Cited Findings
- Liang, Wu, Tu, Lam, "Decoding modular reconfigurable robots: A survey on mechanisms and design", IJRR (2024), DOI 10.1177/02783649241283847. Covers modular reconfigurable robot (MRR) hardware 1985–2023 with a connectors/actuators/homogeneity framework. — [arXiv 2310.09743](https://arxiv.org/abs/2310.09743); [DOI](https://doi.org/10.1177/02783649241283847)
- Dai, He, Nie, Rui, Li, He, "Research on Reconfiguration Strategies for Self-reconfiguring Modular Robots: A Review", J. Intell. Robot. Syst. (2024), DOI 10.1007/s10846-024-02067-6. — [Springer](https://link.springer.com/article/10.1007/s10846-024-02067-6)
- Dokuyucu & Gürsel Özmen, "Achievements and future directions in self-reconfigurable modular robotic systems", J. Field Robotics (online Dec 2022, 2023 volume), DOI 10.1002/rob.22139. — [DOI](https://doi.org/10.1002/rob.22139)
- Wang, Yu, Xu, Gao, Yang, Tang, et al., "Multi-Robot System for Cooperative Exploration in Unknown Environments: A Survey", arXiv 2503.07278 (2025; also SSRN 10.2139/ssrn.5564274). Covers learning-based cooperative exploration and communication-constrained exchange. — [arXiv](https://arxiv.org/abs/2503.07278)
- Bakhat, Ullah, Bai, Zhang, Li, Ge, "Advancing Multirobot Task Allocation: A Comprehensive Review of Emerging Trends and Challenges", IEEE IoT Journal (2026), DOI 10.1109/JIOT.2026.3699696. Covers DRL/MARL with CTDE and attention encoders for MRTA. — [S2](https://www.semanticscholar.org/paper/0b33e6268fbcadd8f11d2c46caddd747ec418116)
- Al Mahmud, Ibrahim, Khan, "A comprehensive review on multi robot task assignment and path planning: … potentials of deep reinforcement learning", Applied Soft Computing (2026), DOI 10.1016/j.asoc.2025.114498. Verification TI. — [DOI](https://doi.org/10.1016/j.asoc.2025.114498)
- Karam, Nguyen, Lin, Martin, Morales, Butler, Egerstedt, "Collaboration in Multi-Robot Systems: Taxonomy and Survey of Frameworks for Collaboration", arXiv 2603.23898 (2026). Defines cooperation, coordination and collaboration, where collaboration means teams that create capabilities no individual has. That is directly useful vocabulary for MASCOT's carrying-capability-by-composition. — [arXiv](https://arxiv.org/abs/2603.23898)
- Feng, Xue, Yuan, Yu, Ding, Liu, et al., "Multi-agent embodied AI: advances and future directions", Sci. China Inf. Sci. (2026), DOI 10.1007/s11432-025-4820-4. — [arXiv 2505.05108](https://arxiv.org/abs/2505.05108)
- Li, An, Abrar, Zhou, "Large language models for multi-robot systems: a survey", Autonomous Robots (2026), DOI 10.1007/s10514-026-10257-4. Relevant if LLM-negotiated team formation (e.g., Proactive Collaboration) is discussed. — [arXiv 2502.03814](https://arxiv.org/abs/2502.03814)
- Shuvo, Fime, Ashraf, Alam, Kim, "Learning-enabled collaborative intelligence in search and rescue robotics: a survey of paradigms, models, and challenges", Frontiers in Robotics and AI (Oct 2026), DOI 10.3389/frobt.2026.1832982. It cites IM-RMARL. — [DOI](https://doi.org/10.3389/frobt.2026.1832982)
- Xu, Liu, Yang, Nie, Zhang, "Swarm Robotics Collaborative Architecture Based on Embodied Cognition: A Survey From Emergence to Intelligent Decision-Making", IEEE T-ASE (2026), DOI 10.1109/TASE.2026.3708974. — [S2](https://www.semanticscholar.org/paper/2f1492f919b9f0ff64d86f7c28219a28b77af8d7)
- Older but standard: Rizk, Awad, Tunstel, "Cooperative Heterogeneous Multi-Robot Systems: A Survey", ACM Computing Surveys (2019), DOI 10.1145/3303848. Found as a Butler & Hays citer. — [DOI](https://doi.org/10.1145/3303848)

### Inferences
- None of these surveys has a category for learned, in-mission physical composition decisions. The MRR surveys stop at reconfiguration planning, and the MRTA/MARL surveys treat teams as logical coalitions. That absence can be cited, carefully, as evidence that the intersection is unsurveyed.
- The Karam et al. taxonomy ("collaboration = capabilities beyond any individual") fits MASCOT's composition-dependent carrying capability and is a cheap way to frame the problem.

### Gaps
- Two items were verified only at title/metadata level: the Applied Soft Computing 2026 review (no abstract available) and the Rizk et al. author list (from memory; the DOI was seen in S2).
- No 2024–2026 survey dedicated to marsupial or heterogeneous carrier-passenger systems was found.
- No survey on heterogeneous-MARL generalisation (capability-conditioned policies) was found. Its content would have to be assembled from CASH, Howell 2023, HetGPPO and their citers.
