# Learned team-structure change (couple/decouple, deploy/recover, merge/split, dynamic team formation) during exploration or online-discovered tasks — targeted follow-up search (2015–2026)

Scope reminder: criteria C1 learning-based; C2 team-structure change; C3 exploration of unknown space or tasks discovered online; C4 decentralised / limited communication; C5 the structure change alters capability. DIRECT = C1+C2+C3; VERY DIRECT = DIRECT + C5 (+C4). Papers on the "already known" list are not re-reported except for corrections/confirmations (section 4).

## 1. Is there any prior work closer to MASCOT than Teamformer?

### Takeaway
No. After ~54 web queries, 45 arXiv API queries (172 unique post-2015 records screened), 172 forward citations of Pathak et al. 2019 and 7 of Lee/Best/Hollinger 2021 screened, I found no paper where agents learn when and into what composition to physically couple/decouple (or deploy/recover) while exploring unknown space. The new DIRECT-by-the-letter hits fall in two separate groups that never meet: (a) decentralised MARL with online-discovered tasks needing k-robot coalitions, where the coalitions are only virtual/co-located; (b) centralised logistics DRL with physical deploy/recover (truck–drone) and randomly arriving requests on known road networks.

### Cited Findings
- Closest decision-structure analogue (new): Bezerra, dos Santos & Park learn decentralised dynamic coalition formation with MAPPO. Tasks spawn during the episode (Bernoulli or instant respawn), are seen only within a view range Rview, need a coalition of "level" robots (1..Lmax), and robots share intention maps only within a communication range Rcomm — [arXiv 2412.20397 (HTML v3)](https://arxiv.org/html/2412.20397v3). The coalition is robots choosing the same task cell, not a physical coupling — [arXiv 2412.20397](https://arxiv.org/abs/2412.20397)
- Closest physical-structure analogue (new): Cui, Li, Jia & Meng model truck–drone delivery with randomly arriving requests as an MDP solved by RL. The RL decides request acceptance, vehicle assignment, and en-route take-off/landing (deploy/recover) positions; it reports +28.03 % profit over benchmarks — [TRID record, TR-E 192 (2024), DOI 10.1016/j.tre.2024.103802](https://trid.trb.org/View/2440402)
- Earlier learned-marsupial searches return only planning methods. Lee/Best/Hollinger use MCTS / sequential stochastic assignment, and the 7 Semantic Scholar forward citations of "Stochastic Assignment for Deploying Multiple Marsupial Robots" contain no learning-based follow-up (Zacharia RA-L 2025; "Equilibrium-Driven Smooth Separation and Navigation of Marsupial Robotic Systems", L-CSS 2025, presumably the known Hu L-CSS 2025; De Petris SSRR 2022; and four non-marsupial papers) — [arXiv 2110.10237](https://arxiv.org/abs/2110.10237); [Zacharia et al. arXiv 2509.07655](https://arxiv.org/abs/2509.07655)
- Pathak et al. 2019 forward citations (172 screened) are morphology-agnostic control or co-design (MetaMorph, Transform2Act, BodyGen, GET-Zero, etc.). None adds exploration or online tasks to learned self-assembly — [Pathak et al. arXiv 1902.05546](https://arxiv.org/abs/1902.05546) (citation list via Semantic Scholar API, `paper/arXiv:1902.05546/citations`)

### Inferences
- The MASCOT combination is still unoccupied in what I could reach: learned physical split/merge decisions, inside unknown-space exploration, where docking also changes sensing, communication and the number of decision-makers. The nearest works each miss at least one pillar: Bezerra has no physical coupling; Cui/Peng are centralised with no unknown space; IR2 has no capability change.
- Nothing found is closer than Teamformer. Bezerra et al. is the strongest new comparator for the decision layer (task-gated coalition size + online discovery + range-limited comm). Cui et al. is the strongest new comparator for "learned physical deploy/recover + online tasks".

### Gaps
- Forward citations of Teamformer (not on arXiv under that name; ICRA 2026 too recent), Butler & Hays RAS 2015, and Wu et al. IJCAI 2023 could not be pulled: the Semantic Scholar API returned HTTP 429 repeatedly and the OpenAlex free budget on this IP was exhausted. IEEE Xplore was not searched directly. These are the main residual risk of a missed paper.

## 2. New DIRECT / near-DIRECT papers (ranked by closeness to MASCOT)

### Takeaway
Seven new items (or families) are worth recording. Only #1–#3 meet C1+C2+C3 by the letter, and none combines physical coupling with exploration of unknown space.

### Cited Findings

**#1 — Bezerra, L. C. D., dos Santos, A. M. G., Park, S. "Learning Policies for Dynamic Coalition Formation in Multi-Robot Task Allocation." arXiv:2412.20397 (v1 Dec 2024, v3 Jul 2025); no journal ref on arXiv.** Verification: full text (arXiv HTML).
- C1 ✓ MAPPO with parameter sharing, extended with spatial action maps, motion planning, intention sharing and task-allocation revision — [arXiv abs](https://arxiv.org/abs/2412.20397)
- C2 ✓ (virtual) The policy outputs a task location, and coalitions form when enough robots commit to the same task — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3)
- C3 ✓ Tasks spawn online and are visible only within Rview — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3)
- C4 ✓ Each robot uses local information only, and intentions are shared within Rcomm — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3)
- C5 ✓ (weak) A task's level sets how many robots must be present at once — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3)
- Baselines: PCFA (market-based); the gap widens as the spawn rate rises — [arXiv HTML v3](https://arxiv.org/html/2412.20397v3)
- Environment: custom GyMRT²A grid world — [search summary of arXiv 2412.20397](https://arxiv.org/pdf/2412.20397)
- Code: none on the arXiv page — [arXiv abs](https://arxiv.org/abs/2412.20397)
- Difference from MASCOT: the coalitions are transient co-locations on a grid cell. They do not travel as one body or change the members' mobility, sensing or communication. Exploration is incidental: there is no map-building objective.

**#2 — Cui, H., Li, K., Jia, S., Meng, Q. "Dynamic collaborative truck-drone delivery with en-route synchronization and random requests." Transportation Research Part E 192 (2024), DOI 10.1016/j.tre.2024.103802.** Verification: abstract (TRID).
- C1 ✓ RL on an MDP — [TRID](https://trid.trb.org/View/2440402)
- C2 ✓ The drone takes off from and lands on the truck en route (marsupial deploy/recover); the learned policy picks the positions — [TRID](https://trid.trb.org/View/2440402)
- C3 ✓ (online tasks) Requests arrive randomly and acceptance is decided online — [TRID](https://trid.trb.org/View/2440402)
- C4 ✗ (single centralised decision-maker, inferred from the MDP formulation)
- C5 ✓ En-route take-off/landing gives +8.43 % profit vs node-based landing and saves 0.9 h/(drone·day) of waiting — [TRID](https://trid.trb.org/View/2440402)
- Baselines: "benchmark algorithms" (names not in the abstract); data: Solomon instances plus real Singapore data — [TRID](https://trid.trb.org/View/2440402)
- Code: not found.
- Difference from MASCOT: one carrier and one passenger on a known road graph, centralised, with no exploration of unknown space and no peer-to-peer coupling.

**#3 — Peng, W., Wang, D., Yin, Y., Cheng, T. C. E. "Multi-agent deep reinforcement learning-based truck-drone collaborative routing with dynamic emergency response." Transportation Research Part E 195 (2025), PII S1366554525000158.** Verification: metadata plus search-engine abstract summary; the publisher page returned 403, and the DOI suffix was not verified.
- C1 ✓ MADRL with prioritized experience replay and invalid-action masking; C2 ✓ each truck is a mobile depot from which its drone launches and rendezvouses back; C3 ✓ affected areas are updated dynamically as the disaster evolves; C5 ✓ case study shows the truck–drone mode beats truck-only and helicopter-only modes (Wenchuan 2008) — [IDEAS/RePEc record](https://ideas.repec.org/a/eee/transe/v195y2025ics1366554525000158.html); [ScienceDirect abs](https://www.sciencedirect.com/science/article/abs/pii/S1366554525000158)
- C4 unknown (multi-agent, but the execution mode was not verified). Baselines and code: not verified.
- Difference from MASCOT: humanitarian logistics on known nodes; the truck–drone pairs are fixed, so drones never re-pair.

**#4 — Shibata, K., Jimbo, T., Odashima, T., Takeshita, K., Matsubara, T. "Learning Locally, Communicating Globally: Reinforcement Learning of Multi-robot Task Allocation for Cooperative Transport." arXiv:2212.02692 (2022); published in IFAC-PapersOnLine (2023), PII S240589632300798X (volume/pages not verified). Follow-up: Shida, Y., Jimbo, T., Odashima, T., Matsubara, T. "Reinforcement Learning of Multi-robot Task Allocation for Multi-object Transportation with Infeasible Tasks." IEEE/SII 2025, pp. 1548–1555, DOI 10.1109/SII59315.2025.10870902.** Verification: abstract.
- C1 ✓ MARL; a neural distributed policy decides the timing of coordination and chooses cooperative vs independent action — [arXiv 2212.02692](https://arxiv.org/abs/2212.02692)
- C2 ✓ (task-coupled coalitions) Several robots jointly transport one object; robots do not dock to each other — [arXiv 2212.02692](https://arxiv.org/abs/2212.02692)
- C3 partial: object weights are unknown, and the follow-up learns to exclude infeasible (untransportable) objects at run time — [arXiv 2404.11817](https://arxiv.org/abs/2404.11817)
- C4 partial: local observations, but task priorities use global communication (a cloud server in the follow-up) — [arXiv 2212.02692](https://arxiv.org/abs/2212.02692); [arXiv 2404.11817](https://arxiv.org/abs/2404.11817)
- C5 ✓ An object heavier than one robot's capacity needs a coalition — [arXiv 2212.02692](https://arxiv.org/abs/2212.02692)
- Baselines and code: not verified.
- Difference from MASCOT: this is the closest analogue of MASCOT's "box tier needs H-C-A". However, the capability gate is applied to an object and not to a docked body, positions are known, and there is no exploration.

**#5 — Tan, D. M. S., Ma, Y., Liang, J., Chng, Y. C., Cao, Y., Sartoretti, G. "IR²: Implicit Rendezvous for Robotic Exploration Teams under Sparse Intermittent Connectivity." arXiv:2409.04730; the project page states IROS 2024 (not cross-checked in IEEE Xplore).** Verification: abstract plus project page.
- C1 ✓ attention-based DRL with curriculum learning; C3 ✓ multi-robot exploration in large Gazebo environments; C4 ✓ proximity or signal-strength connectivity — [arXiv 2409.04730](https://arxiv.org/abs/2409.04730); [project page](https://ir2-explore.github.io)
- C2 partial: the robots learn the trade-off between "disconnecting for solo exploration and reconnecting for information sharing". This is a split/merge of the communication group, with no physical or team-role change — [arXiv 2409.04730](https://arxiv.org/abs/2409.04730)
- C5 ✗.
- Baselines: pursuit-based and preplanned-rendezvous; 6.6–34.1 % shorter exploration paths; hardware deployment — [arXiv 2409.04730](https://arxiv.org/abs/2409.04730); [project page](https://ir2-explore.github.io)
- Code: [github.com/marmotlab/IR2-Multi-Robot-RL-Exploration](https://github.com/marmotlab/IR2-Multi-Robot-RL-Exploration)
- Difference from MASCOT: this is the best learned comparator for MASCOT's "knowledge carried physically between 1–3 m contacts", but meeting does not change anyone's capability.
- Related, weaker: Calzolari et al. learn to "communicate or explore" with HAPPO on TurtleBot3/ROS2 — [arXiv 2412.20075](https://arxiv.org/abs/2412.20075)

**#6 — Guo, Y., Huang, C., Liu, R. "Development of an Attention Mechanism for Task-Adaptive Heterogeneous Robot Teaming." AI (MDPI) 5(2):29, 2024 (innerATT).** Precursors: Huang & Liu arXiv:2002.06024 / 2006.15482 (RSS 2020 workshop). Related: Yu, Shen, Pang, Liu "Mix-RL" arXiv:2002.03910. Verification: abstract (MDPI full text 403).
- C1 ✓ multi-agent actor-critic with inner attention; C2 ✓ (virtual) dynamically configures teams of heterogeneous robots; C3 partial ("evolving task types and environmental conditions"); C5 ✓ teams are matched to task capability demands; C4 partial (attention over available teammates' messages) — [DOAJ record](https://doaj.org/article/9afdca899563483aad623ae51ea5336e); [arXiv 2006.15482](https://arxiv.org/abs/2006.15482); [Mix-RL arXiv 2002.03910](https://arxiv.org/abs/2002.03910)
- Baselines and code: not verified.
- Difference from MASCOT: no physical coupling and no unknown map; the task is rescue/tracking in simulation.

**#7 — Learned dynamic grouping in MARL (virtual teams, no exploration objective):**
- Shao et al. "Self-Organized Group (SOG)", NeurIPS 2022: conductor election plus message summary; followers talk only to their conductor (C4 ✓); targets dynamic team composition — [NeurIPS proceedings](https://proceedings.neurips.cc/paper_files/paper/2022/hash/25b040c97a75021e57100648a20b1e10-Abstract.html)
- Li et al. "Rochico", AAMAS 2021: learned adaptive grouping policy (organization control) followed by hierarchical consensus — [arXiv 2102.04775](https://arxiv.org/abs/2102.04775)
- Moslemi & Lee, CoCoMARL workshop at RLC 2025: bilateral leader–follower team formation, SMAC with dynamic populations — [arXiv 2506.20039](https://arxiv.org/abs/2506.20039)
- Yu et al. "DynaHMRC" (2026): decentralised LLM agents with leadership bidding and leader election for dynamic tasks (LLM, fine-tuned) — [arXiv 2606.14882](https://arxiv.org/abs/2606.14882)
- Difference from MASCOT: the "teams" are communication/credit structures, not bodies, and the benchmarks are SMAC-like or abstract.

**Static-task learned coalition MRTA (C3 ✗, listed so they are not re-searched):**
- Dai, Bidwai, Sartoretti, ICRA 2024, "Dynamic Coalition Formation and Routing for Multirobot Task Allocation via RL" — [PDF](https://www.marmotlab.org/publications/56-ICRA2024-MRTA.pdf); code [marmotlab/DCMRTA](https://www.github.com/marmotlab/DCMRTA)
- Marmot lab RA-L 2025 HetMRTA (authors not verified) — [PDF](https://www.marmotlab.org/publications/73-RAL2025-HetMRTA.pdf)
- Bichler, Matoses Gimenez, Alonso-Mora, MRS 2025, "SADCHER" (imitation learning, dynamic coalitions, precedence constraints) — [arXiv 2510.14851](https://arxiv.org/abs/2510.14851)

### Inferences
- In the coalition-MRTA line, Bezerra et al. is the first I found with all three of: online task appearance, view-range discovery and range-limited communication. GyMRT²A is a cheap reference environment for MASCOT's decision layer, and PCFA is a ready non-learned baseline.
- Logistics DRL (Cui 2024, Peng 2025, plus the known Bogyrbayeva 2023, Liu/Chen/Wang 2024, Tian 2026) is the only body of work with learned physical structure change plus online tasks. It is centralised and map-known, so it does not threaten the exploration and decentralisation parts of MASCOT's novelty claim. It should still be cited when MASCOT claims "learned split/merge".

### Gaps
- Baselines/code for Cui 2024, Peng 2025, Shibata 2023, innerATT: paywalled or not stated in abstracts; only abstract-level verification.
- IR² venue: taken from the project page, not from IEEE Xplore.

## 3. Adjacent: learning plus physical structure, but the structure decision is not learned (or there is no C3)

### Takeaway
Several 2023–2026 papers learn the control around a physical structure change (landing on or redocking to a carrier, per-module locomotion that transfers zero-shot across configurations, coupled transport). None of them learns when or into what to reconfigure during exploration.

### Cited Findings
- MorphoLander (Karaf et al., IEEE SMC 2023): a morphogenetic leader drone deploys smaller drones to explore rough terrain, and they return and land on it. RL learns only the precise landing (0.5 cm accuracy on even terrain, 2.35 cm on uneven) — [arXiv 2307.14147](https://arxiv.org/abs/2307.14147)
- Sahu & Kumar 2026: a child UAV takes off from an airborne carrier, flies a sortie and redocks. PPO controls only the terminal recovery (99.55 % in sim vs 78.4 % for PD; 13/14 outdoor missions) — [arXiv 2609.20629](https://arxiv.org/abs/2609.20629)
- Mishra et al. (Tohoku), IEEE iSpaRo 2025: per-module decentralised RL (SAC wheels, PPO limbs) transfers zero-shot to unseen MoonBot configurations. The field tests only reached "preliminary alignment for reconfiguration", and reconfiguration decisions are not learned — [arXiv 2510.20347](https://arxiv.org/abs/2510.20347)
- Mishra et al., IROS 2026: phase-decomposed RL for distributed lunar cargo transport with modular units — [arXiv 2607.00160](https://arxiv.org/abs/2607.00160)
- Xue, Lu, Li, AAAI 2021 (student abstract): GA plus a fitness-estimation NN chooses a self-reconfiguring robot's morphology and control in unknown "dynamic environments". This is a single robot, and morphology search is offline per scene — [mlanthology](https://mlanthology.org/aaai/2021/xue2021aaai-improving); DOI 10.1609/aaai.v35i18.17966
- Space: IL+RL learns the module-handling order for on-orbit spacecraft self-reconfiguration (Liu et al. 2024) — [arXiv 2411.17137](https://arxiv.org/abs/2411.17137). Goal-oriented RL path planning for modular self-reconfigurable satellites (Liu et al. 2025) — [arXiv 2505.01966](https://arxiv.org/abs/2505.01966)
- Fixed coupling, learned control: pre-attached aggregates (Bloom, Mukherjee, Pinciroli 2022) — [arXiv 2203.15129](https://arxiv.org/abs/2203.15129). Cable-towing quadruped team with a variable number of robots via CTDE MARL (Chen et al. 2025) — [arXiv 2503.18221](https://arxiv.org/abs/2503.18221)
- Non-learning physical coupling, for completeness:
  - two connectable legged robots vary connection length over obstacle fields (model-based) — [arXiv 2409.11709](https://arxiv.org/abs/2409.11709)
  - PuzzleBot soft-anchor couple/decouple with MPC (RSS 2023) — [arXiv 2306.16265](https://arxiv.org/abs/2306.16265)
  - energy-aware UAV–UGV exploration with the UGV as mobile charger, solved as coupled orienteering (IROS 2026) — [arXiv 2603.22507](https://arxiv.org/abs/2603.22507)
  - army-ant-style emergent self-assembly with local rules (AAMAS 2022 extended abstract, Gonzalez/Houel/Nagpal/Malley) — [AAMAS 2022 p1601](https://aamas.csc.liv.ac.uk/Proceedings/aamas2022/pdfs/p1601.pdf)
  - Fabricant's 2009 RIT thesis on reactive split/merge of self-reconfigurable teams in unknown environments (state-based, no learning; same line as the known Butler & Fabricant) — [RIT repository](https://repository.rit.edu/theses/155)
- Screened and excluded:
  - Xiao et al., IJPR 63(13) 2025: DQL for same-day delivery with drone resupply. The drone flies from the warehouse and is not carried, so C2 is weak — [IDEAS](https://ideas.repec.org/a/taf/tprsxx/v63y2025i13p4845-4863.html)
  - Brotee et al. 2024: UAV–UGV "coalitions" are sized by mean-shift clustering, not learned, and the targets are predefined — [arXiv 2401.01481](https://arxiv.org/abs/2401.01481)
  - Chen & Xiao, Machine Intelligence Research 2024: UAV+UGV RL search in an unknown mine with no structure change — [arXiv 2308.00331](https://arxiv.org/abs/2308.00331)
  - Mondal et al. 2025: DRL UAV–UGV recharging rendezvous for persistent surveillance, same family as the known Mondal RSS 2025 — [arXiv 2502.02666](https://arxiv.org/abs/2502.02666)

### Inferences
- The learning in the physical-coupling literature sits at the skill level (dock, land, locomote across configurations). That matches MASCOT's existing split between engineered or learned skills and a learned composition decision. It suggests MASCOT's novelty lies in the decision layer, not in learned docking.

### Gaps
- Chinese-language journals and patents were not searched. One search surfaced a 2026 NWPU patent (QMIX for module reconfiguration), which was not verified.
- A Russian NCFU paper on RL for kinematic reconfiguration of mechatronic-modular robots was unreachable (ECONNREFUSED).

## 4. Corrections / confirmations to the "already known" list

### Takeaway
No hard corrections. One possible over-attribution (Kawashima) and one bibliographic confirmation (Tian).

### Cited Findings
- Kawashima et al. (arXiv 2603.04762): the arXiv journal-ref gives Proc. AROB-ISBC 2026, pp. 923–927. Per the abstract, team formation comes from "an algorithm for self-organization", and the LLM is used only for each team's choice of next exploration target. If the earlier survey credited it with learned or LLM team formation, that should be downgraded: team formation there is not learned (abstract-level check) — [arXiv 2603.04762](https://arxiv.org/abs/2603.04762)
- Tian et al. TR-C 2026 confirmed: Tian, Q., Yu, Y., Liang, J., Lin, Y. H., Yang, K., Wang, D. Z. W. "Operation design of last-mile transit service with modular vehicles." TR-C 190 (2026), DOI 10.1016/j.trc.2026.105778. It uses a two-stage SAC + optimization framework that couples/decouples modules under real-time demand — [TRID](https://trid.trb.org/View/2714776)

### Inferences
- None beyond the above.

### Gaps
- Teamformer itself was not re-read, so I could not check whether it is still "closest" on its own terms. The verdict above only says nothing found exceeds it.

## 5. Search coverage

### Takeaway
Broad coverage across arXiv, the web and one citation graph, but citation-graph coverage was blocked for 3 of the 4 requested seeds.

### Cited Findings
- **arXiv API (export.arxiv.org):** 45 phrase/abstract queries, 181 raw hits, 172 unique records from 2015 on screened by title, ~25 abstracts read.
  - Query families: RL + modular robot/dock; self-reconfigurable; self-assembl*; marsupial; mothership; carrier robot; passenger deploy; tethered; coalition formation; team formation; merge+split; agent merging; variable number of agents; modular aerial assembly; physically connect; coupled/decouple; reconfigurable multi-robot exploration; robot train; drone+ground vehicle launch; dynamic team + exploration; ad hoc teamwork + robots; recharging exploration; LLM + modular/self-reconfigurable; LLM + coalition; lunar/planetary modular RL; towing; attach/detach; docking + task allocation; MARL grouping exploration; modular (autonomous) vehicle RL; heterogeneous aerial-ground exploration RL; self-reconfiguration learning; satellite reconfiguration RL; physical cooperation MARL.
  - Source: [arXiv API](https://export.arxiv.org/api/query)
- **Web search (~54 queries):** RL dock/undock exploration; learned marsupial deployment; MARL physical connection; modular AV coupling RL; SOG; LLM modular reconfiguration (×2); merge-into-one-body MARL; UAV–UGV landing/recharge RL (×2); swarm self-assembly RL (×3); tethered RL (×2); modular aerial RL; coalition formation SAR; Pathak follow-ups; lunar Dec-RL; Bezerra; chain/bridge RL; split/merge exploration comm; ground-carries-drone RL; truck–drone dynamic RL (×3); mothership USV/AUV MARL; modular vehicles SAC; SMR terrain morphology; MoonBot; heterogeneous physical coalitions; Shibata/Matsubara (×2); agent merging; convoy/train RL; LLM team split/merge; formation split/merge RL; UAV swarm grouping; marsupial GNN; carrier drone micro-drones RL; MARL attach/assembly; snake split; AGV coupling; ant-bridge MARL; legged carries robot; "when to reconfigure"; dynamic team formation SAR; innerATT; carrier–passenger RL; self-assembling transport; "learn when to connect"; Dai ICRA 2024.
- **Semantic Scholar:** forward citations of Pathak et al. 2019 (172 screened) and Lee/Best/Hollinger "Stochastic Assignment for Deploying Multiple Marsupial Robots" (7 screened) — [Semantic Scholar API](https://api.semanticscholar.org/graph/v1/paper/arXiv:1902.05546/citations). Searches for Teamformer, Butler & Hays 2015 and Wu IJCAI 2023 hit HTTP 429.
- **OpenAlex:** unavailable (shared free daily budget exhausted on this IP; an API key would need the user's email, which was not used).

### Inferences
- The yield pattern is itself evidence: searches combining "learning" with "physical coupling" with "exploration" consistently return only (i) skill-level learning around a coupling, (ii) virtual coalition learning, or (iii) centralised logistics. This supports the earlier survey's "few direct works" conclusion.

### Gaps
- IEEE Xplore, IFAAMAS full proceedings and Springer were reached only through web search, not native search. A follow-up with a Semantic Scholar API key (Teamformer, Butler & Hays 2015, Wu IJCAI 2023, Liu/Chen/Wang TR-B 2024 forward citations) is the most valuable remaining check.
