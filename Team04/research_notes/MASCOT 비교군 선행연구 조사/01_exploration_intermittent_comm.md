# Multi-robot exploration and search under limited / intermittent communication: related work and candidate baselines for MASCOT (exploration side)

Scope note: research done 2026-10-31. "Verification level" for each work is one of: full text (I read the paper text), abstract (arXiv/publisher abstract or summary page), or title-only (seen only as a reference in another paper). Verdict codes: (a) must-include baseline, (b) good optional baseline, (c) cite-only, (d) irrelevant. Verdicts, effort estimates and fairness notes are my inferences and appear only in the Inferences sections.

MASCOT terms used below: event-level simulator = the fast decision-level simulator where agents act at macro-action boundaries. Contact merge = knowledge merges only within 1-3 m radio range, or by wire when docked. Composition = which modules are docked together (H-C-A, H-A, singles).

---

## Q1. Learned multi-robot exploration with communication constraints: what exists, what did each compare against, is code public?

### Takeaway
The only learned works that model sparse, intermittent connectivity and explicitly reason about when to disconnect and reconnect are **IR2** (Sartoretti lab, IROS 2024) and, for heterogeneous teams with a downstream task, **CATMiP** (McMaster, RAS 2025). Both have public code. MADE-Net (RA-L 2023) handles random message dropouts, not a range-limited rendezvous trade-off, and has no public code. The rest of the learned literature (ACE, MAANS, ARiADNE/DARE/MARVEL, MAGE-X) assumes a shared map or near-perfect communication, or is single-robot. The learned papers compare mostly against frontier, utility, RRT and APF planners and seldom against other learned comm-aware methods. IR2 is the exception: it compares against the two rendezvous planners Pursuit and Preplanned.

### Cited Findings

#### L1. IR2: Implicit Rendezvous (verification: full text, arXiv v1 HTML + PDF)
- **Citation:** D. M. S. Tan, Y. Ma, J. Liang, Y. C. Chng, Y. Cao, G. Sartoretti, "IR2: Implicit Rendezvous for Robotic Exploration Teams under Sparse Intermittent Connectivity," *2024 IEEE/RSJ IROS*, pp. 13245–13252, 2024; arXiv:2409.04730. **The venue is verified as IROS 2024** by the official repo BibTeX and the lab's publication list. I did not retrieve the IEEE DOI. — [arXiv](https://arxiv.org/abs/2409.04730); [repo BibTeX](https://github.com/marmotlab/IR2-Multi-Robot-RL-Exploration); [MARMoT lab publications](https://www.marmotlab.org/publications.html)
- **Setting:**
  - 2D occupancy grid; each robot keeps its own map belief.
  - Robots exchange map, graph and position whenever they are within communication range, and the beliefs are merged.
  - Relative positions of all robots are known at the start.
  - Robots are homogeneous, with a 360° lidar.
  - Objective: minimise the maximum trajectory length until every robot's map reaches 99% of the ground-truth free space. This is pure coverage.
  - Communication models: a 30 m proximity disk, and a log-distance path-loss signal model.
  - Teams of 2–6 robots in Gazebo Indoor 130×100 m, Forest 150×150 m and Campus 340×340 m.
  - [IR2 full text](https://arxiv.org/html/2409.04730v1/)
- **Method:**
  - Hierarchical graph: a sparse global graph toward frontier clusters plus a dense local graph.
  - Attention encoder with a pointer-network decoder over the k nearest line-of-sight graph vertices.
  - Node features include a "map-surplus utility", which measures a robot's perceived information advantage over each teammate.
  - The reward includes a frontier-contribution term computed on a privileged combined map.
  - Trained with SAC and a two-stage curriculum, 32 parallel simulations, 18–60 h of training.
  - [IR2 full text](https://arxiv.org/html/2409.04730v1/)
- **Baselines they used:**
  - **Pursuit**, from [13] C. Cao, H. Zhu, Z. Ren, H. Choset et al., "Representation granularity enables time-efficient autonomous exploration in large, complex worlds," *Science Robotics* 8(80) eadf0970, 2023.
  - **Preplanned**, from [11] Bramblett, Peddi, Bezzo, IROS 2022. IR2 says it removed "other robot states intended for task completion" from Preplanned "for fair comparison".
  - Preplanned was not run in Campus.
  - Only Pursuit runs that reached 99% exploration were kept, because Pursuit robots "often terminate exploration before achieving 99%".
  - [IR2 PDF](https://arxiv.org/pdf/2409.04730)
- **Metrics and results:**
  - Metrics: time efficiency, distance efficiency, map-area standard deviation, computation time; 3 runs per cell.
  - Distance efficiency is 6.6–34.1% better than the baselines. Indoor, 4 robots: IR2 11.4 vs Pursuit 8.5 vs Preplanned 5.9.
  - IR2 loses to Pursuit in some time-efficiency cells, e.g. Campus with 2 robots: 46.7 vs 57.7.
  - IR2 is worse in open 2-robot maps.
  - [IR2 PDF](https://arxiv.org/pdf/2409.04730)
- **Hardware:** three robots in a 25×10 m space, with a 3.5 m lidar and a **3.0 m-range mesh radio**. This range regime is the same as MASCOT's. — [IR2 full text](https://arxiv.org/html/2409.04730v1/)
- **Code:**
  - The paper names github.com/marmotlab/IR2. The live repo is marmotlab/IR2-Multi-Robot-RL-Exploration, Apache-2.0, Python 3.8 / PyTorch 1.10 / Ray.
  - It contains training and evaluation code. **No Pursuit or Preplanned baseline code** is mentioned.
  - [repo](https://github.com/marmotlab/IR2-Multi-Robot-RL-Exploration)
- **Stated limitations / future work:** sim-to-real gap (trained holonomic, deployed non-holonomic); latency and packet loss not modelled; "subteam-based preplanned rendezvous" is listed as future work. — [IR2 PDF](https://arxiv.org/pdf/2409.04730)

#### L2. CATMiP (verification: full text, journal version PDF on arXiv)
- **Citation:** M. Farjadnasab, S. Sirouspour (McMaster University), "Cooperative and Asynchronous Transformer-based Mission Planning for Heterogeneous Teams of Mobile Robots," *Robotics and Autonomous Systems* 194 (2025) 105131, doi:10.1016/j.robot.2025.105131; arXiv:2410.06372. **Authors and venue are verified.** — [arXiv](https://arxiv.org/abs/2410.06372); [DOI](https://doi.org/10.1016/j.robot.2025.105131)
- **Setting:**
  - Heterogeneous classes: fast **explorers** and slower **rescuers**. The mission succeeds when a rescuer reaches a target whose location is initially unknown. This is search plus a downstream task.
  - Minigrid 2D grid-world with cluttered rooms.
  - Communication: a dynamic ad hoc network. Link probability decays with distance (parameter σ). Robots relay multi-hop within a connected group.
  - Maps are merged by C-SLAM and reconciled when neighbourhoods meet ("eventual consistency").
  - **During centralised training all robots are assumed always connected with a shared map.**
  - [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- **Method:**
  - Class-based Macro-Action Dec-POMDP (CMacDec-POMDP).
  - Asynchronous Multi-Agent Transformer (AMAT): an autoregressive decoder that picks macro-actions agent by agent, extending MAT. Trained with clipped PPO.
  - At execution, an elected coordinator in each communication group runs the policy for that group.
  - Macro-action = a goal cell in a D×D local window (D = 7, 49 actions), maximum duration 10 steps.
  - Team reward: 300(1−0.9·h_t) on success, 100(1−0.9·h_t) when the target is located, −0.05 per move. There are no class-specific shaping rewards.
  - [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- **Baselines they used:**
  - APF (from SMMR-Explore, ICRA 2021), Utility (Juliá et al. 2012), Nearest frontier (Yamauchi 1997) and RRT (Umari & Mukhopadhyay, IROS 2017), adapted to plan on a shared map that holds only the latest received information during dropouts.
  - **No MARL baselines**; the authors argue that adapting synchronous MAPPO would be "ambiguous and potentially misleading".
  - [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- **Metrics and results:**
  - Metric: success rate vs mission time over 100 episodes, for three tasks with no, moderate (σ=4) and heavy (σ=2) communication loss.
  - Task 1: 97% success by step 100 vs 86% for the best baseline (RRT).
  - Task 3 (32×32 grid, 2 rescuers + 4 explorers): learned models are on par with RRT and Nearest.
  - Inference takes 4 / 5.2 / 9 ms for 2 / 3 / 6 agents.
  - [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- **Code:** [github.com/mylad13/CATMiP](https://github.com/mylad13/CATMiP)

#### L3. MADE-Net (verification: full text, RA-L version)
- **Citation:** A. H. Tan, F. Pizarro Bejarano, Y. Zhu, R. Ren, G. Nejat (University of Toronto, ASBLab), "Deep Reinforcement Learning for Decentralized Multi-Robot Exploration With Macro Actions," *IEEE RA-L* 8(1):272–279, Jan. 2023; arXiv:2110.02181. **The venue is verified** from the RA-L header in the PDF. Note: the first author is **Aaron Hao Tan**, not the IR2 Tan. — [arXiv](https://arxiv.org/abs/2110.02181); [PDF](https://www.arxiv.org/pdf/2110.02181)
- **Setting:**
  - Grid world, 20×20 m training maps with 40–60% obstacle density.
  - Robots exchange teammate goals, positions and maps within a 4-cell range.
  - Dropouts are modelled by a **communication success probability (CSP)**, sampled from U(0,1) during training and evaluated at 0%, 50%, 80% and 100%.
  - During dropouts a robot keeps each teammate's last observation.
  - Coverage objective.
  - [PDF](https://www.arxiv.org/pdf/2110.02181)
- **Method:**
  - Macro-action Dec-POMDP with 4 macro-actions per robot, which are clustered frontier goal candidates.
  - CTDE with a centralised (CEP) and a decentralised (DEP) policy, a CNN map-feature extractor and an LSTM.
  - Value-based training with replay and ε-greedy, over 350 h.
  - [PDF](https://www.arxiv.org/pdf/2110.02181)
- **Baselines they used:**
  - Nearest Frontier (Yamauchi, "Frontier-based exploration using multiple robots").
  - Utility-based (Colares & Chaimowicz, "The next frontier").
  - Planning-based Dec-MDP (Matignon, Jeanpierre, Mouaddib, AAAI 2012, pp. 2017–2023).
  - DME-DRL (MADDPG with primitive actions).
  - MADE-Net-DT (decentralised training only).
  - [PDF](https://www.arxiv.org/pdf/2110.02181)
- **Metrics and results:**
  - Metrics: total number of steps, total travel distance, number of local interactions, objective value; scalability over 2–6 robots in 20×20 to 60×60 m.
  - At 100% CSP: steps 45 vs 65 (planning-based) and 72 (utility-based); distance 154 m vs 271 m and 293 m.
  - [PDF](https://www.arxiv.org/pdf/2110.02181)
- **Code:** none linked on arXiv and none found. — [arXiv](https://arxiv.org/abs/2110.02181)

#### L4. ACE: asynchronous MARL exploration (verification: full text via ar5iv, tool-summarised)
- **Citation:** C. Yu, X. Yang, J. Gao, et al., "Asynchronous Multi-Agent Reinforcement Learning for Efficient Real-Time Multi-Robot Cooperative Exploration," *AAMAS 2023*; arXiv:2301.03398. — [arXiv](https://arxiv.org/abs/2301.03398); [AAMAS PDF](https://www.southampton.ac.uk/~eg/AAMAS2023/pdfs/p1108.pdf)
- **Setting and method:**
  - Async-MAPPO with macro-actions (goal cells) and action-delay randomisation.
  - Robots share CNN feature embeddings, and planning uses a **merged global map**. There is no range-limited communication model.
  - [ar5iv](https://ar5iv.labs.arxiv.org/html/2301.03398)
- **Baselines they used:** Utility, Nearest-frontier, RRT, APF, Voronoi, and synchronous MAPPO. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2301.03398)
- **Results:** real-world exploration time is 10.07% lower than synchronous MAPPO and 33.86% lower than Nearest, on 2 real robots with OptiTrack localisation. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2301.03398)
- **Code / site:** [sites.google.com/view/ace-aamas](https://sites.google.com/view/ace-aamas). I did not confirm whether code is released.

#### L5. MAANS (verification: abstract)
- **Citation:** C. Yu et al., "Learning Efficient Multi-Agent Cooperative Visual Exploration," *ECCV 2022*; arXiv:2110.05734. The first author is **Chao Yu** (Tsinghua). — [ECVA](https://www.ecva.net/papers/eccv_2022/papers_ECCV/html/4906_ECCV_2022_paper.php); [site](https://sites.google.com/view/maans)
- **Method and results:** multi-agent Active Neural SLAM in Habitat. It beats 4 planning-based baselines (including RRT and Voronoi) and RL baselines, with 20.56% fewer steps on training scenes and 7.99% fewer on test scenes than the best planner. — [ECVA / summary](https://www.ecva.net/papers/eccv_2022/papers_ECCV/html/4906_ECCV_2022_paper.php)

#### L6. Sartoretti-lab lineage (verification: titles and venues from the lab page; abstracts where noted)
- **ARiADNE:** Y. Cao, T. Hou, Y. Wang, X. Yi, G. Sartoretti, *ICRA 2023*, pp. 10219–10225. Single-robot attention-based exploration; IR2 extends it. — [lab page](https://www.marmotlab.org/publications.html); [IR2 refs](https://arxiv.org/pdf/2409.04730)
- **Large-scale DRL exploration:** Y. Cao, R. Zhao, Y. Wang, B. Xiang, G. Sartoretti, "Deep Reinforcement Learning-based Large-scale Robot Exploration," *RA-L 2024*. Single robot. — [lab page](https://www.marmotlab.org/publications.html)
- **DARE:** Y. Cao, J. Lew, J. Liang, J. Cheng, G. Sartoretti, "DARE: Diffusion Policy for Autonomous Robot Exploration," *ICRA 2025*. Single robot. — [lab page](https://www.marmotlab.org/publications.html)
- **MARVEL:** J. Chiun, S. Zhang, Y. Wang, Y. Cao, G. Sartoretti, *ICRA 2025*. Multi-robot MARL with a constrained field of view, graph attention, real drones. Code at [github.com/marmotlab/MARVEL](https://github.com/marmotlab/MARVEL). — [arXiv 2502.20217](https://arxiv.org/pdf/2502.20217)
- **Privileged communication learning:** Y. Ma, J. Liang, Y. Cao, D. M. S. Tan, G. Sartoretti, "Privileged Reinforcement and Communication Learning for Distributed, Bandwidth-limited Multi-robot Exploration," *DARS 2024*. Learned fixed-size messages cut communication by up to two orders of magnitude at a 2.4% travel-distance cost. No code link. — [arXiv 2407.20203](https://arxiv.org/abs/2407.20203)
- **PCDP:** M. Y. S. Teo, J. Lew, T. Duhan, G. Sartoretti, "Planner-Conditioned Diffusion for Coordinated Multi-Agent Exploration," *DARS 2026* (per the lab page); arXiv Aug 2026. Trained on demonstrations from several planners; compared to diffusion baselines including DARE. Code at [github.com/marmotlab/PCDP](https://github.com/marmotlab/PCDP). — [arXiv 2608.16229](https://arxiv.org/abs/2608.16229); [lab page](https://www.marmotlab.org/publications.html)
- **Community follow-up of IR2:** a third-party repo "IR2-Continuous-Connectivity" exists. Its content was not read. — [GitHub](https://github.com/Orange-wjc/IR2-Continuous-Connectivity)

#### L7. MAGE-X, Commander-Executor (verification: abstract)
- **Citation:** X. Yang, S. Huang, Y. Sun, Y. Yang, C. Yu, W.-W. Tu, H. Yang, Y. Wang, "Learning Graph-Enhanced Commander-Executor for Multi-Agent Navigation," *AAMAS 2023*; arXiv:2302.04094. — [arXiv](https://arxiv.org/abs/2302.04094v1)
- **Scope:** a goal commander assigns targets and a GNN executor reaches them, in MPE (50 agents) and quadrotor navigation. There is no exploration under communication limits. — [arXiv](https://arxiv.org/abs/2302.04094v1)

#### L8. Other 2024–2026 learned items (verification: abstract via search snippet only)
- "Reinforcement Learning Driven Multi-Robot Exploration via Explicit Communication and Density-Based Frontier Search" (arXiv:2412.20049): proximity-based communication is placed in the agent's action space. — [arXiv](https://arxiv.org/abs/2412.20049)
- "Latent Space Reinforcement Learning for Multi-Robot Exploration" (arXiv:2601.01139, Jan 2026): compresses occupancy maps with an autoencoder. — [arXiv](https://arxiv.org/abs/2601.01139)

### Inferences
- IR2 is the canonical learned comparator for "disconnect to explore vs reconnect to share", so a learned-comm-aware baseline slot is expected by reviewers. MASCOT already fills it with a "flat PPO IR2-style" policy. That policy is **not IR2**: it drops the attention and pointer decoder over candidates, the map-surplus feature, the privileged frontier-contribution reward and the curriculum. A reviewer can call it a strawman unless at least the map-surplus feature and attention over candidates are kept, and the result is labelled "IR2-adapted".
- CATMiP is the closest learned prior to MASCOT's *combination*: heterogeneous classes, asynchronous macro-actions, sporadic communication, and exploration followed by a downstream acquisition task.
  - Its coordinator-per-communication-group design resembles MASCOT's docked train as one decision body.
  - It has **no composition change**: classes are fixed, and there is no docking, split or merge.
  - It trains with an always-connected, shared-map assumption.
- MADE-Net's random-dropout model (CSP) treats communication as a Bernoulli channel failure, not as geometry. It therefore never has to decide to travel to meet. That makes it a weaker match than IR2 for MASCOT's contact-only model.
- Across all learned works, the baseline suites are dominated by single-agent frontier planners adapted to multi-agent: Nearest, Utility, RRT, APF, Voronoi. Only IR2 compares against rendezvous-aware planners. This makes MASCOT's existing Pursuit and rollout-planner baselines stronger than the field norm.
- None of the learned works reviewed treats team composition (physically merging bodies) as a decision coupled to information merge. IR2's future-work item "subteam-based rendezvous" is the nearest acknowledgement.

### Gaps
- I did not retrieve the IR2 IEEE Xplore DOI. The venue (IROS 2024, pp. 13245–13252) comes from the repo BibTeX and the lab page.
- I found no dedicated "learning to rendezvous" paper (learned rendezvous-point selection for exploration) beyond IR2. The searches returned nothing specific.
- HDPlanner (Sartoretti lab, reportedly RA-L 2024) was not verified in this session, and it did not appear in the lab-page extract I received.
- I did not check MARVEL's and PCDP's communication assumptions. I believe they assume a shared map, but this is unverified.
- I did not confirm ACE code availability. I did not read MAANS's communication assumptions in the full text.
- I did not collect citation counts (OpenAlex / Scholar not queried).

---

## Q2. Planning-based exploration under intermittent communication, and the classic frontier baselines

### Takeaway
The planning literature splits into three groups, a taxonomy IR2 makes explicit:
- **Opportunistic** connectivity: frontier exploration where maps merge on chance encounters (Yamauchi; Burgard et al.).
- **Continuous** connectivity: robots stay connected (e.g. ACHORD).
- **Recurrent / periodic** connectivity: robots split and meet again.
  - Preplanned rendezvous: Bramblett et al. IROS 2022, da Silva et al., Gao et al. M3.
  - Pursuit: Cao et al., M-TARE.
  - Base-station recurrence: Hollinger & Singh 2012, Banfi et al. 2018, de Hoog et al. 2009.

Bramblett & Bezzo's epistemic planning with gossip (ICRA 2023, Frontiers 2023) stands out. Robots predict where disconnected teammates are, physically travel there to deliver discovered tasks, and allocate multi-robot tasks to minimise makespan. That is the closest planning analogue to MASCOT's "knowledge physically carried".

### Cited Findings

#### P1. Pursuit: M-TARE / Cao et al., Science Robotics 2023 (verification: secondary description in IR2's full text plus the CMU project/GitHub summary; primary paper not read)
- **Citation:** C. Cao, H. Zhu, Z. Ren, H. Choset, J. Zhang, "Representation granularity enables time-efficient autonomous exploration in large, complex worlds," *Science Robotics* 8(80): eadf0970, 2023. This is the reference IR2 cites for Pursuit. — [IR2 refs](https://arxiv.org/pdf/2409.04730)
- **Method:**
  - The map is decomposed into frontier-cluster exploration volumes, which are allocated by solving a vehicle-routing problem.
  - Each robot decides "whether and whom to pursue by weighing the distance cost of deviating from its intended route to obtain map information from others, versus staying on-route". — [IR2 PDF](https://arxiv.org/pdf/2409.04730)
  - Robots share a coarse grid map.
  - Pursuit beat "conventional rendezvous-based strategies" in 2000 simulation runs with up to 20 robots. — [CMU project page](https://www.ri.cmu.edu/project/multi-agent-planning-multi-agent-2d-3d-exploration); [code summary](https://github.com/caochao39/mtare_planner)
- **Code:** [github.com/caochao39/mtare_planner](https://github.com/caochao39/mtare_planner) (C++/ROS, Docker).

#### P2. Preplanned rendezvous: Bramblett, Peddi, Bezzo, IROS 2022 (verification: title plus secondary descriptions in IR2 and the Frontiers 2023 full text; primary paper not read)
- **Citation:** L. Bramblett, R. Peddi, N. Bezzo, "Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in Unknown Environments with Limited Connectivity," *IEEE/RSJ IROS 2022*, Kyoto. **The venue is verified** through the IR2 and Frontiers 2023 reference lists. — [IR2 refs](https://arxiv.org/pdf/2409.04730); [Frontiers 2023](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/); [ResearchGate](https://www.researchgate.net/publication/366610511_Coordinated_Multi-Agent_Exploration_Rendezvous_Task_Allocation_in_Unknown_Environments_with_Limited_Connectivity)
- **Method:**
  - Robots agree on a preset, constant exploration time budget and a rendezvous location chosen to minimise weighted travel distance.
  - The original includes task-completion states, which IR2 removed.
  - [IR2 PDF](https://arxiv.org/pdf/2409.04730)
  - The Frontiers 2023 follow-up describes the IROS 2022 work as using "static time rendezvous at predefined locations". — [Frontiers 2023](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Code:**
  - A GitHub repo by the author is listed: laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments. — [relatedrepos listing](https://relatedrepos.com/gh/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments); [author GitHub](https://github.com/laurenbramblett)
  - IR2 reports that Preplanned runs in MATLAB. — [IR2 PDF](https://arxiv.org/pdf/2409.04730)

#### P3. Epistemic planning with gossip: Bramblett & Bezzo, ICRA 2023 and Frontiers 2023 (verification: Frontiers full text; ICRA abstract)
- **Citations:**
  - L. Bramblett, S. Gao, N. Bezzo, "Epistemic Prediction and Planning with Implicit Coordination for Multi-Robot Teams in Communication Restricted Environments," *ICRA 2023*, London; arXiv:2302.10393. — [arXiv](https://arxiv.org/abs/2302.10393v1); [Frontiers ref list](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
  - L. Bramblett, N. Bezzo, "Epistemic planning for multi-robot systems in communication-restricted environments," *Frontiers in Robotics and AI* 10:1149439, 2023, doi:10.3389/frobt.2023.1149439. — [Frontiers](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2023.1149439/full); [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Setting (Frontiers):**
  - Tasks are defined as (x_τ, y_τ, r_τ, λ_τ): location, **number of required robots**, and reward.
  - Tasks are discovered during exploration with a 5 m simulated lidar.
  - Communication is a disk model.
  - **Gossip:** "Each agent may attempt to communicate and allocate found tasks by traveling to the believed location of another agent". Robots "must deliver the information, acting as an ad hoc network".
  - Objective: **makespan**.
  - 2, 3, 5 and 8 robots in 15 random 50×50 m cluttered maps.
  - Hardware: ROSbot 2.0 with **1 m sensing and communication range**; Vicon used for localisation.
  - [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Method:** dynamic epistemic logic. Each robot keeps particle "belief" states (where teammates may be) and "empathy" states (what teammates believe about it). Coverage uses frontier-based Voronoi partitioning on common beliefs. Tasks are allocated by sequential single-item auction with makespan minimisation. Navigation uses A* plus APF. — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Baselines they used:**
  - "Flock": connectivity always maintained, 10 m range.
  - "Ideal": perfect communication.
  - Results:
    - Single task: about 11 s slower than Ideal and 13 s faster than Flock; standard deviation 11 s vs 48 s for Flock.
    - Multiple tasks: 16 s slower than Ideal and 35 s faster than Flock.
  - [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Code:** none provided for the Frontiers paper. — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Follow-ups:**
  - "Epistemic Planning for Heterogeneous Robotic Systems" (arXiv:2308.00579). Venue unverified. — [arXiv](https://arxiv.org/pdf/2308.00579)
  - A 2026 arXiv paper on higher-order reasoning for "communicationless" operations (arXiv:2605.21901). Authors and venue unverified. — [arXiv](https://arxiv.org/html/2605.21901)

#### P4. Scheduled rendezvous plans: da Silva et al. (verification: abstracts)
- **Rendezvous via JSSP:**
  - Citation: A. R. da Silva, L. Chaimowicz, T. C. Silva, M. A. Hsieh, "Communication-Constrained Multi-Robot Exploration with Intermittent Rendezvous," arXiv:2309.13494 (v6, July 2024).
  - Method: the problem is modelled as a Dec-POMDP; a rendezvous plan is generated as a **job-shop scheduling problem** that minimises waiting time and increases connectivity. Maps are shared opportunistically or at rendezvous points.
  - Compared against relays and base-station intermittent communication.
  - Code: [ROS-Noetic-Multi-robot-Sandbox](https://github.com/multirobotplayground/ROS-Noetic-Multi-robot-Sandbox).
  - [arXiv](https://arxiv.org/abs/2309.13494)
  - **Venue unverified.** The arXiv comments give no venue.
  - **Author-list conflict:** a search index lists Vijay Kumar as a co-author. The arXiv abstract page lists four authors. — [arXiv v6 listing](https://arxiv.org/abs/2309.13494v6)
- **Rendezvous via MILP:** A. R. da Silva, L. Chaimowicz, "Intermittent Rendezvous Plans with Mixed Integer Linear Program for Large-Scale Multi-Robot Exploration," International Conference on Advanced Robotics (per arXiv), arXiv:2511.12237, Nov 2025. Open-source MILP plan generator. — [arXiv](https://arxiv.org/abs/2511.12237)

#### P5. Meeting-merging and continuous connectivity (verification: title-only, from IR2's reference list)
- Y. Gao, Y. Wang, X. Zhong, et al., "Meeting-Merging-Mission: A Multi-robot Coordinate Framework for Large-Scale Communication-Limited Exploration," *IROS 2022*, pp. 13700–13707. — [IR2 refs](https://arxiv.org/pdf/2409.04730)
- M. Saboia, L. Clark, V. Thangavelu, et al., "ACHORD: Communication-aware multi-robot coordination with intermittent connectivity," *RA-L* 7(4):10184–10191, 2022. — [IR2 refs](https://arxiv.org/pdf/2409.04730)
- K. Masaba, A. Q. Li, "GVGExp: Communication-constrained multi-robot exploration system based on generalized Voronoi graphs," *MRS 2021*. This is IR2's example of opportunistic connectivity. — [IR2 refs](https://arxiv.org/pdf/2409.04730)

#### P6. Periodic and recurrent connectivity classics (verification: abstracts)
- **Hollinger & Singh 2012:** G. A. Hollinger, S. Singh, "Multirobot Coordination With Periodic Connectivity: Theory and Experiments," *IEEE T-RO* 28(4):967–973, 2012. The network must regain connectivity at a fixed interval; the online algorithm scales linearly in the number of robots. — [CMU RI](https://www.ri.cmu.edu/publications/multirobot-coordination-with-periodic-connectivity-theory-and-experiments); [dblp](https://dblp.uni-trier.de/rec/journals/trob/HollingerS12.html)
- **Banfi et al. 2018:** J. Banfi, A. Quattrini Li, I. Rekleitis, F. Amigoni, N. Basilico, "Strategies for coordinated multirobot exploration with recurrent connectivity constraints," *Autonomous Robots* 42(4):875–894, 2018. Robots must connect to a base station when making new observations; centralised, asynchronous planning framework. — [PDF](https://www.cs.dartmouth.edu/~rlab/publications/banfi2018auro.pdf); [dblp](https://dblp.org/rec/journals/arobots/BanfiLRAB18)
- **de Hoog et al. 2009:** J. de Hoog, S. Cameron, A. Visser, "Role-Based Autonomous Multi-Robot Exploration," COGNITIVE 2009, Athens.
  - Robots are **explorers** or **relays**. Explorers return to agreed rendezvous points to hand knowledge to relays, and relays ferry it to the command centre.
  - Roles swap within a tree hierarchy.
  - [Oxford abstract](https://www.cs.ox.ac.uk/publications/publication3300-abstract.html)
  - Companion paper: "Selection of Rendezvous Points for Multi-Robot Exploration in Dynamic Environments" (2010). — [Oxford abstract](https://cs.ox.ac.uk/publications/publication3529-abstract.html)

#### P7. Decentralised online planning (verification: abstracts / title)
- **Dec-MCTS:** G. Best, O. M. Cliff, T. Patten, R. R. Mettu, R. Fitch, "Dec-MCTS: Decentralized planning for multi-robot active perception," *IJRR* 38(2–3):316–337, 2019, doi:10.1177/0278364918755924.
  - Robots exchange compressed distributions over their plans.
  - Performance matches or beats centralised MCTS "even with significant communication message loss".
  - Evaluated on team orienteering and active object recognition.
  - [SAGE](https://journals.sagepub.com/doi/reader/10.1177/0278364918755924); [dblp](https://dblp.uni-trier.de/rec/journals/ijrr/BestCPMF19.html)
- **Matignon et al. 2012:** L. Matignon, L. Jeanpierre, A.-I. Mouaddib, "Coordinated multi-robot exploration under communication constraints using decentralized Markov decision processes," *AAAI 2012*, pp. 2017–2023. Online Dec-MDP that predicts teammate states from last-seen position and elapsed time. MADE-Net used it as its "PB" baseline. — [MADE-Net PDF](https://www.arxiv.org/pdf/2110.02181)

#### P8. Multi-agent active search with asynchronous communication (CMU, Schneider group) (verification: SPATS full text, partial; others abstract)
- **SPATS / LATSI:** R. Ghods, A. Banerjee, J. Schneider, "Decentralized Multi-Agent Active Search for Sparse Signals," *UAI 2021*, PMLR 161:696–706.
  - Communication assumptions: agents share past actions and observations "when possible"; there is "no requirement that the set of available past measurements remains consistent across agents"; and no agent ever waits for teammates.
  - Uses the asynchronous parallel Thompson-sampling analysis of **Kandasamy et al.**
  - [PMLR PDF](https://proceedings.mlr.press/v161/ghods21a/ghods21a.pdf); [arXiv 2006.14718](https://arxiv.org/pdf/2006.14718)
- **GUTS:** N. A. Bakshi, T. Gupta, R. Ghods, J. Schneider, "GUTS: Generalized Uncertainty-Aware Thompson Sampling for Multi-Agent Active Search," *ICRA 2023* (Outstanding Deployed Systems Paper). Baselines: parallelised Thompson sampling and exhaustive search. Recovers all objects of interest in 80% of runs; field tests over 75,000 m². — [arXiv](https://arxiv.org/abs/2304.02075)
- **CAST:** A. Banerjee, R. Ghods, J. Schneider, "Cost Aware Asynchronous Multi-Agent Active Search," arXiv:2210.02259. Combines Thompson sampling, MCTS and Pareto-optimal confidence bounds. An IOS Press FAIA DOI (10.3233/FAIA230269) appears in search results; that suggests ECAI 2023 but is unverified. — [arXiv](https://arxiv.org/abs/2210.02259); [IOS Press](https://ebooks.iospress.nl/pdf/doi/10.3233/FAIA230269)
- **Detection and location uncertainty:** "Multi-Agent Active Search using Detection and Location Uncertainty" (Banerjee, Ghods, Schneider), accepted to ICRA 2023. — [arXiv 2203.04524](https://arxiv.org/abs/2203.04524)
- **Search and tracking:** "Decentralized Multi-Agent Active Search and Tracking when Targets Outnumber Agents" (arXiv:2401.03154). — [arXiv](https://arxiv.org/html/2401.03154v2)

#### P9. Recent planning work, 2024–2026 (verification: abstracts)
- **iHERO:** Z. Tian, Y. Zhang, J. Wei, M. Guo, "iHERO: Interactive Human-oriented Exploration and Supervision Under Scarce Communication," *RSS 2024*. Robots switch "among fast exploration, intermittent exchange of map and sensory data, and return to the operator", under latency guarantees. — [arXiv](https://arxiv.org/abs/2405.12571)
- **MACE:** B. Rossano, J. Lim, J. P. How, "Communication-Constrained Multi-Robot Exploration With Adaptive Communication Windows," arXiv:2609.12502, Sept 2026.
  - Robots decide when communication is worthwhile via a vehicle-orienteering cost-benefit test over known communication locations.
  - Up to 23% less exploration time than opportunistic and fixed-rendezvous strategies.
  - [arXiv](https://arxiv.org/abs/2609.12502)
- **PRoID:** S. Kim, S. Baek, M. Corah, G. Best, B. Moon, S. Scherer, "PRoID: Predicted Rate of Information Delivery in Multi-Robot Exploration and Relaying," arXiv:2604.10433, Apr 2026. Learned map prediction decides when to relay to a fixed base station; beats fixed-schedule baselines. — [arXiv](https://arxiv.org/abs/2604.10433)

#### P10. Classic engineered exploration baselines (verification: title-only, via reference lists)
- **Yamauchi 1997:** B. Yamauchi, "A frontier-based approach for autonomous exploration," CIRA'97, pp. 146–151. — [CATMiP refs](https://arxiv.org/pdf/2410.06372)
- **Yamauchi 1998:** B. Yamauchi, "Frontier-based exploration using multiple robots." MADE-Net's "Nearest Frontier" baseline. My recollection is Agents '98, pp. 47–53, which is unverified. — [MADE-Net refs](https://www.arxiv.org/pdf/2110.02181)
- **Burgard et al. 2005:** W. Burgard, M. Moors, C. Stachniss, F. Schneider, "Coordinated multi-robot exploration," *IEEE T-RO* 21(3):376–386, 2005. IR2's example of opportunistic connectivity. — [IR2 refs](https://arxiv.org/pdf/2409.04730)
- **Juliá et al. 2012** (Utility baseline in CATMiP) and **Umari & Mukhopadhyay, IROS 2017** (RRT baseline). — [CATMiP refs](https://arxiv.org/pdf/2410.06372)

### Inferences
- MASCOT's "Pursuit-like split-pursuit" baseline matches the M-TARE Pursuit class that IR2 used. Its fidelity should be stated: the original weighs detour cost against expected information gain and the probability of catching the teammate, on top of VRP-allocated frontier volumes.
- Preplanned (Bramblett 2022) is the second rendezvous-class baseline IR2 used. It is cheap to reproduce at event level: a time budget plus a meeting point that minimises weighted travel.
- Bramblett & Bezzo 2023 is the strongest **conceptual** competitor to MASCOT's novelty claim:
  - Robots predict where disconnected teammates are, physically travel there to deliver newly found tasks, and allocate tasks that need λ robots, under a makespan objective.
  - This mirrors MASCOT's "knowledge carried by robots" plus "tiers need compositions of 2–3 modules".
  - It does not learn, and it does not dock or merge bodies.
- Base-station-centric works (Hollinger & Singh, Banfi, de Hoog, PRoID, iHERO, ACHORD) optimise delivery of information to a fixed sink. MASCOT has no base station, so these are cite-only.
- de Hoog's explorer/relay roles are the classic precedent for "information ferried physically". They deserve citation when MASCOT argues about knowledge carried between contacts.
- Dec-MCTS is the principled decentralised-planning comparator for a "learning vs online planning" claim. MASCOT already has a same-abstraction rollout planner. A Dec-MCTS-style variant would answer the question "is your planner baseline centralised or unfairly informed?"

### Gaps
- I did not read the primary M-TARE / Science Robotics paper, so its exact pursuit decision rule (catch probability, information-value model) is only known second-hand from IR2 and the CMU page.
- I did not read the primary Bramblett IROS 2022 paper. Its task-allocation details are known only via the Frontiers summary and IR2.
- The venue of da Silva et al. 2023 (arXiv:2309.13494) is unverified, and its author list conflicts between sources.
- NATS (Noise-Aware Thompson Sampling) appeared only in a search-engine summary. I did not verify its citation or venue.
- The Bramblett follow-ups (IROS 2023/2024, the heterogeneous-epistemic paper, the 2026 arXiv) have unverified venues.

---

## Q3. Which works couple exploration with a downstream task (allocation, rescue, retrieval) rather than coverage alone?

### Takeaway
Only a handful do:
- **Bramblett et al. IROS 2022:** exploration plus rendezvous plus task allocation.
- **Bramblett & Bezzo Frontiers 2023:** task discovery with tasks needing λ robots, gossip delivery and makespan.
- **CATMiP:** explorers find a target that a rescuer must reach.
- **Active search** (SPATS/GUTS): find sparse targets, but without acting on them.
- **Dec-MCTS:** orienteering and active perception.

IR2, MADE-Net, ACE, MAANS, Pursuit, Preplanned-as-used-by-IR2, M3, da Silva and Banfi are coverage-only. None couples exploration with **physically re-forming the team** (docking or merging bodies) as part of the task.

### Cited Findings
- Bramblett IROS 2022 explicitly targets "exploration, rendezvous, & task allocation". IR2 stripped the task states when using it as a baseline. — [IR2 PDF](https://arxiv.org/pdf/2409.04730)
- Frontiers 2023 tasks carry a required robot count λ_τ, and the objective is makespan. Discovered tasks are spread by robots "traveling to the believed location of another agent". — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- CATMiP's success condition is "a rescuer robot to reach the target as quickly as possible". Explorers get no class-specific reward, yet learn heterogeneous roles. — [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- IR2's objective is coverage only: 99% of free space for every robot. — [IR2 full text](https://arxiv.org/html/2409.04730v1/)
- MADE-Net and ACE are coverage-only. — [MADE-Net PDF](https://www.arxiv.org/pdf/2110.02181); [ACE ar5iv](https://ar5iv.labs.arxiv.org/html/2301.03398)
- The active-search objective is to locate sparse targets (gas leaks, survivors) with asynchronous agents. Sparsity-based priors fit a known, small number of targets. — [PMLR](https://proceedings.mlr.press/v161/ghods21a/ghods21a.pdf)
- Dec-MCTS is evaluated on generalised team orienteering and active object recognition. — [dblp/SAGE](https://journals.sagepub.com/doi/reader/10.1177/0278364918755924)
- iHERO couples exploration with reporting back to a human operator under latency constraints. — [arXiv](https://arxiv.org/abs/2405.12571)

### Inferences
- **Closest overall to MASCOT's exploration + decision combination**, ranked:
  1. Bramblett & Bezzo 2023: planning, multi-robot tasks, physically carried information, makespan.
  2. CATMiP: learned, heterogeneous, asynchronous macro-actions, sporadic communication, downstream task.
  3. Bramblett et al. 2022: planning, rendezvous plus task allocation.
  4. IR2: learned rendezvous trade-off, coverage only.
- The MASCOT-specific gap the protagonist can claim, given the works reviewed here: *learned* decisions on whether to meet in order to **merge bodies** (composition) as well as knowledge, where composition changes both capability (which tiers can be carried) and the number of independent explorers.
  - Bramblett 2023 has robots co-locate for λ-robot tasks, but by auction, not learning, and without body merging.
  - CATMiP learns heterogeneity but over fixed classes.
- Because MASCOT knows the box count, coverage-objective baselines (IR2, Pursuit, Preplanned, frontier) would over-explore unless given the same "stop exploring once all N boxes are named" rule. Active-search methods natively use target-count and sparsity knowledge.

### Gaps
- I found no learned paper that combines exploration under range-limited communication with multi-robot *physical* coupling (docking or towing) or composition change. This is absence of evidence from a bounded search, not proof of absence.
- I did not search for foraging or retrieval MARL under communication limits (e.g. swarm foraging), which might also couple exploration with carrying.

---

## Q4. Assumptions of each candidate, what changes when ported to MASCOT's event-level simulator, effort, and verdicts

### Takeaway
Every candidate assumes **known relative poses or perfect localisation**, and all but CATMiP assume **homogeneous robots**. None models composition change. Most planners assume a shared or merged map whenever connected. MASCOT's event-level simulator already makes the localisation and map-merge abstractions, so the main porting work is:
- (i) mapping each method's decision cadence onto macro-action boundaries and contact events;
- (ii) giving composition-agnostic methods a fixed, identical FORM (split/merge) rule and the same downstream task layer;
- (iii) giving coverage-objective methods the same box-count stopping knowledge.

Recommended set:
- **Must include:** frontier/utility with opportunistic merge (Yamauchi/Burgard), Pursuit (M-TARE), Preplanned (Bramblett 2022), IR2-adapted.
- **Strong optional:** epistemic-gossip planner (Bramblett & Bezzo 2023) and CATMiP-adapted.
- **Everything else:** cite.

### Cited Findings (assumptions as stated by the sources)
- **IR2:** relative positions known at start; homogeneous robots; full map, graph and position exchange when in range; coverage objective; SAC with a privileged training reward; trained holonomic. — [IR2 full text](https://arxiv.org/html/2409.04730v1/)
- **CATMiP:**
  - Heterogeneous classes.
  - Multi-hop relay within connected groups, with distance-decayed link probability.
  - C-SLAM map merging.
  - **Training assumes always-connected, shared map.**
  - An elected coordinator runs the policy for its group.
  - No MARL baselines.
  - [CATMiP PDF](https://arxiv.org/pdf/2410.06372)
- **MADE-Net:** Bernoulli dropout (CSP); communication within a 4-cell range; teammates' last observations retained; 4 macro-actions; homogeneous robots. — [PDF](https://www.arxiv.org/pdf/2110.02181)
- **ACE:** merged global map, shared features, OptiTrack localisation on real robots. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2301.03398)
- **Bramblett & Bezzo 2023:** disk communication model; known initial positions and perfect localisation (Vicon); maps synchronised on reconnection; homogeneous robots. — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10243298/)
- **Preplanned in IR2's use:** needed all robots in communication range at the start (1 s launch gap vs 10 s for the others); it was run in MATLAB through a ROS bridge, which hurt its time metrics. — [IR2 PDF](https://arxiv.org/pdf/2409.04730)
- **Pursuit:** robots share a coarse grid map; C++ implementation. IR2 notes it is "difficult to fairly compare Pursuit in C++ with IR2 in Python". — [IR2 PDF](https://arxiv.org/pdf/2409.04730); [M-TARE](https://github.com/caochao39/mtare_planner)
- **SPATS-family:** no waiting for communication; inconsistent measurement sets across agents are allowed. — [PMLR](https://proceedings.mlr.press/v161/ghods21a/ghods21a.pdf)
- **Dec-MCTS:** periodic, possibly lossy exchange of plan distributions. — [SAGE](https://journals.sagepub.com/doi/reader/10.1177/0278364918755924)
- **Evidence for test-protocol issues in the field:**
  - IR2 kept only the Pursuit runs that reached 99% and did not run Preplanned in Campus. — [IR2 PDF](https://arxiv.org/pdf/2409.04730)
  - CATMiP omitted MARL baselines. — [CATMiP PDF](https://arxiv.org/pdf/2410.06372)

### Inferences

**Common porting protocol (applies to every baseline, for fairness):**
1. **One knowledge model for all methods.**
   - Belief maps and box lists merge only within the connected component of the 1–3 m contact graph at an event, or by wire when docked.
   - No method gets a shared map that the protagonist does not get.
   - Baselines built on "shared global map" (frontier, Utility, ACE-style, CATMiP training) must plan on each unit's *own* merged belief.
2. **Agent = independently moving unit** (single module or docked train), so the same agent definition is used for the protagonist and the baselines. Capability (which tiers it can carry) comes from the composition.
3. **Exploration-layer swap.** For baselines that have no task or composition logic (IR2, Pursuit, Preplanned, frontier), hold INSPECT, ACQUIRE, DELIVER and FORM at MASCOT's scripted B0 rules and vary only the EXPLORE / RENDEZVOUS / WAIT choices.
   - This isolates the exploration-communication contribution.
   - Report a second variant where the baseline's rendezvous also triggers FORM, if that is natural for the method.
4. **Same stopping knowledge.** Every method knows the box count N and stops exploring once N boxes are named. Otherwise coverage baselines are strawmen.
5. **Decision cadence.** Re-evaluate at every macro-action boundary *and* at every contact event, for all methods.
   - Pursuit's continuous "pursue or not" check becomes a check at boundaries and contacts.
   - Preplanned's time budget is measured in simulator time.
6. **Budget parity.**
   - Learned baselines get the same training-sample budget and hyperparameter-search effort as the protagonist.
   - Planners get the same per-decision compute.
   - Report "not chosen" outcomes as results, in line with MASCOT's keep-all-options rule.
7. **Reporting.** Count failed and timeout runs in the statistics; do not drop them (IR2 dropped Pursuit runs that did not finish). Use per-module audits as already required.

**Verdict table:**

| # | Work | Verdict | What to port | Est. effort (event-level sim, Python) | Main fairness concern |
|---|---|---|---|---|---|
| 1 | Frontier nearest (Yamauchi 1997/98) + Utility / coordinated (Burgard 2005), opportunistic merge | **(a)** | Nearest or utility frontier-block choice on own belief; merge on contact; no deliberate rendezvous | 1–2 days | Must use MASCOT's frontier blocks and the same stop-at-N rule; this is the floor every learned paper also used |
| 2 | Pursuit (M-TARE, Cao et al. Sci. Robot. 2023) | **(a)**, already present | Detour cost vs expected gain × catch probability, evaluated at boundaries and contacts | Already built; 1–2 days to audit fidelity | Label it "Pursuit (M-TARE rule)"; check that the catch-probability and target-choice logic match the original rather than a simplified chase |
| 3 | Preplanned (Bramblett, Peddi, Bezzo IROS 2022) | **(a)** | Fixed exploration time budget T; rendezvous at the point minimising weighted travel; sweep T over 3–4 values and report the best plus all | 2–4 days | IR2 used it with a single preset budget; sweep T so it is not tuned against. Keep the original task-allocation states, since MASCOT has a task (IR2 removed them) |
| 4 | IR2 (Tan et al. IROS 2024) | **(a)**, upgrade the current flat PPO | Attention over candidate macro-actions; map-surplus utility feature per teammate; frontier-contribution reward on the privileged merged map; curriculum; SAC or PPO with equal budget | 1–2 weeks (reference code public) | The current "flat PPO IR2-style" is not IR2. Either port the ingredients or rename it. IR2 never saw tasks or compositions, so use the exploration-layer swap |
| 5 | Epistemic planning + gossip (Bramblett & Bezzo ICRA 2023 / Frontiers 2023) | **(b)**, strongly recommended; promote to (a) if the paper's headline claim is about physically carried knowledge | Particle beliefs of teammate positions propagated along their last-known macro-plans; "go to believed location to deliver" macro; SSI auction for λ-robot tasks (λ = composition size per tier); makespan objective | 1–2 weeks | It is the planning answer to MASCOT's claim. Skipping it leaves "would a hand-designed belief-gossip planner do as well?" unanswered. No public code, so it is a reimplementation; document choices |
| 6 | CATMiP (Farjadnasab & Sirouspour RAS 2025) | **(b)**, strong; promote to (a) if heterogeneity or async MARL is claimed as novel | AMAT autoregressive decoder over units in a contact group (coordinator = docked train or contact group); class = composition type; MASCOT macro-actions; variant without FORM (rule) and with FORM as an extra macro-action | 2–4 weeks (PyTorch code public; retrain needed) | Trained always-connected: train it under MASCOT's contact model for parity, and also report the original always-connected training. Multi-hop relay is natural within a connected component and should be allowed for all methods. Fixed classes mean no composition decisions unless FORM is added |
| 7 | Dec-MCTS (Best et al. IJRR 2019) | **(b)** | Each unit runs MCTS over its macro-actions using teammates' last-received plan distributions; exchange on contact | 1–2 weeks if MASCOT's rollout model is reused | Make sure MASCOT's existing rollout planner is not centrally informed. If it is, Dec-MCTS is the fair decentralised counterpart |
| 8 | Asynchronous Thompson-sampling active search (SPATS/LATSI UAI 2021; GUTS ICRA 2023) | **(b)**, for the box-search phase only | Posterior over box locations with known count N; sample a hypothesis and go to the block maximising expected detection; merge observations on contact; never wait | About 1 week | Designed for aerial or region sensing with sparse targets; the lidar-to-camera two-stage detection must be modelled; no rendezvous logic, so pair it with the opportunistic merge |
| 9 | MADE-Net (Tan et al. RA-L 2023) | **(c)** | Optionally borrow CSP dropout augmentation as a robustness ablation | n/a (no public code) | Bernoulli dropout differs from geometric contact; IR2 already fills the learned-comm slot |
| 10 | ACE (Yu et al. AAMAS 2023) | **(c)** | Cite for async MAPPO and action-delay randomisation | n/a | Assumes a merged global map |
| 11 | MAANS (ECCV 2022) | **(c)**, weak | — | n/a | Visual Habitat setting; communication not modelled (unverified) |
| 12 | ARiADNE, Large-scale DRL, DARE, HDPlanner (single robot) | **(c)** | Cite ARiADNE as IR2's architectural ancestor | n/a | Single-robot |
| 13 | MARVEL (ICRA 2025), Privileged comm learning (DARS 2024), PCDP (DARS 2026) | **(c)** | — | n/a | Field-of-view or bandwidth focus, not intermittent contact |
| 14 | Meeting-Merging-Mission (Gao IROS 2022), da Silva JSSP 2023 / MILP 2025, MACE 2026 | **(c)** (optional: da Silva as a second "scheduled rendezvous" variant) | — | 1 week if wanted | Map-merge rendezvous only; cite M3 to separate "merging maps" from MASCOT's "merging bodies" |
| 15 | Hollinger & Singh 2012; Banfi et al. 2018; de Hoog et al. 2009; ACHORD 2022; iHERO 2024; PRoID 2026 | **(c)** | — | n/a | Base-station or operator-centric; define the connectivity taxonomy; de Hoog is the precedent for information ferried physically |
| 16 | Matignon et al. AAAI 2012 (Dec-MDP) | **(c)** | — | n/a | Superseded by Dec-MCTS as the planning comparator |
| 17 | MAGE-X Commander-Executor (AAMAS 2023) | **(d)** | — | n/a | Navigation goal assignment without exploration or communication limits |
| 18 | CAST (2022), multi-agent active search with detection and location uncertainty (ICRA 2023), active search and tracking (2024) | **(c)** | — | n/a | Same family as #8 |

**Other notes:**
- **Hardware-range coincidence worth citing:** IR2's hardware used a 3.0 m radio and Bramblett 2023's hardware a 1 m range. Both sit in MASCOT's 1–3 m regime, which supports MASCOT's communication model as realistic rather than artificially harsh.
- **Effort ranking of the recommended additions beyond what exists:** Preplanned (days) → frontier/utility (days) → IR2 upgrade (1–2 weeks) → epistemic gossip (1–2 weeks) → CATMiP (2–4 weeks). With limited time, do the (a) items first, then epistemic gossip, because it targets the novelty claim directly.

### Gaps
- All effort estimates are my judgement, not measured.
- I did not inspect the internals of MASCOT's current "IR2-style" PPO or the rollout planner (centralised or decentralised information) for this note. The fairness points above assume the descriptions in the task brief.
- The original rendezvous-selection rules of Bramblett 2022 and the M-TARE pursuit probability model were not read in primary form. Ports should be checked against the primary papers and code (MATLAB repo; mtare_planner).
- Citation counts for prioritisation were not collected.
