# Verification of the newly flagged 2024–2026 competitors (Teamformer, IAOM, modular-vehicle DQN, Proactive Collaboration, IM-RMARL/DMADDPG)

Date: 2026-10-31. Every claim from sweep 06 was treated as unverified and checked again against primary sources: Crossref, Semantic Scholar and OpenAlex APIs, publisher pages, the authors' code, and repositories.

Verification levels used below:
- **FT**: full text read.
- **CODE**: the authors' released code was read.
- **AB**: the full abstract from a primary or indexer source.
- **SN**: a search-engine or news snippet only.
- **MD**: metadata only.

IEEE Xplore returned HTTP 202 (a bot challenge) for every document page. ScienceDirect and ResearchGate returned 403. arXiv has no preprint of Teamformer, IAOM, Liu et al., Proactive Collaboration, IM-RMARL or DMADDPG; searches by title and by author returned nothing.

## Q1. Teamformer (Boehme & Hollinger, ICRA 2026): what is learned, are the teams physical, what is assumed, and is it a competitor?

### Takeaway
The paper exists and the bibliographic data is confirmed. The released code changes the earlier reading. Teamformer is a **PPO-trained, decentralised, per-team policy that outputs the composition its team should have**. Its decoder autoregressively emits a capability sequence, and the environment realises that sequence by **splitting the team's ordered chain** or **joining a co-located team**. That makes it the closest learned analogue of MASCOT's composition head. Two things are absent: exploration (all targets' positions and requirements are globally known) and any physical side effect of composition. **Verdict: upgrade from B to A** (direct competitor; must be compared and discussed). Verification: AB + CODE. The paper's full text was not read.

### Cited Findings
- **Bibliographic record.** Title "Teamformer: Scalable Heterogeneous Multi-Robot Team Formation". Authors Noah Boehme and Geoffrey Hollinger, both Oregon State University. 2026 IEEE ICRA, pp. 495–502, June 2026, DOI 10.1109/ICRA57385.2026.11696548. — [Crossref](https://api.crossref.org/works/10.1109/ICRA57385.2026.11696548). It is listed on the lab's publication page as "Proc. IEEE ICRA, Vienna, Austria, June 2026". — [OSU RDML publications](https://research.engr.oregonstate.edu/rdml/publications)
- **No open version.** There is no arXiv version (arXiv API, title and author search). Semantic Scholar and OpenAlex mark it CLOSED. — [S2 API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/ICRA57385.2026.11696548?fields=title,abstract,openAccessPdf); [OpenAlex](https://api.openalex.org/works/https://doi.org/10.1109/ICRA57385.2026.11696548)
- **Abstract.** It formulates "the Team Formation Markov Decision Process (TF-MDP) for training Teamformer: a scalable, decentralized transformer policy for dynamically forming heterogeneous teams of robots to complete diverse tasks". It "scale[s] linearly in the number of robots, tasks, and combinations". In simulation it generalises "to combinations of 100 different types of robots and tasks". In hardware it coordinates "up to 20 heterogeneous robots" on Georgia Tech's Robotarium. — [S2 abstract](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/ICRA57385.2026.11696548?fields=abstract)
- **Code is public.** The repo is `njayboehme/Teamformer`, MIT licence, created 2025-11-05 and last pushed 2026-02-05. Its README cites "N. Boehme and Geoffrey Hollinger … ICRA 2026". — [GitHub repo](https://github.com/njayboehme/Teamformer)
- **Learning method: on-policy RL (PPO), not imitation.** `train.py` builds `PPO(policy, env, …)` from a forked stable-baselines3 and calls `model.learn(...)`. The config sets γ=0.99, GAE λ=0.95, lr 5e-5, entropy 0.4, clip 0.2 and 1M environment steps. No expert, pretraining or demonstration code exists. — [train.py](https://github.com/njayboehme/Teamformer/blob/main/train.py); [train_config.yaml](https://github.com/njayboehme/Teamformer/blob/main/train_config.yaml)
- **Action = desired team composition.** `take_action(cur_team, action, …)` documents `action` as "The new caps the team should have":
  - If the action equals the current capabilities, the team runs the planner, a TSP/A* task-allocation step.
  - Otherwise it is a **join** ("Based on the join action, join a team that meets those requirements") or a **split** ("split the team such that a new team is created that has the desired capabilities").
  - The Teamformer decoder emits this capability sequence autoregressively, with SOS and EOS tokens. — [TF_environment.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/TF_environment.py); [teamformer.py](https://github.com/njayboehme/Teamformer/blob/main/Networks/Teamformer/teamformer.py)
- **Teams are ordered chains with one shared position.** `Team.remove(index)` removes "the agent … [and] all agents behind this agent". On a join, the team is moved to the partner's position and the two are combined. Each team has a single `pos`. Only the team head (`team.team[0]`) acts: "if the agent is not the head … don't do anything". — [Team.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/Team.py); [TF_environment.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/TF_environment.py)
- **Who can be joined.** The join mask allows only teams within `join_radius` (`dist_mask = new_dist_mat <= self.join_radius`). The released train and test configs set `join_radius: 0` and `sensing_radius: 1`. A `min_join_dist` branch can move a team toward a chosen partner before combining. — [TF_environment.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/TF_environment.py); [train_config.yaml](https://github.com/njayboehme/Teamformer/blob/main/train_config.yaml); [test_config.yaml](https://github.com/njayboehme/Teamformer/blob/main/test_config.yaml)
- **Information model.**
  - Other teams are observed only within `sensing_radius` (`get_team_states`: "the current team's state as well as the states of all nearby teams").
  - Targets are global. All uncompleted targets' positions and requirement vectors are given in a global TSP order, and "the target information does not change throughout the episode".
  - An optional `do_dynamic_targets` mode adds extra targets at a random step (10–25), visible to all teams once added. It is off by default in `test_config.yaml`. — [TF_environment.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/TF_environment.py); [test_config.yaml](https://github.com/njayboehme/Teamformer/blob/main/test_config.yaml)
- **Task completion and reward.**
  - A target completes when the team(s) on its cell together meet its capability requirements.
  - Reward = target-complete bonus + "alignment" shaping (requirements met minus surplus capabilities) + a per-step penalty. — [TF_environment.py](https://github.com/njayboehme/Teamformer/blob/main/Environment/TF_environment.py)
- **Baselines in the code.** DeepSet and GNN policies under the same PPO/TF-MDP, an OR-Tools CP-SAT "optimal" planner, and a TSP policy. — [test.py](https://github.com/njayboehme/Teamformer/blob/main/test.py); [optimal_planner.py](https://github.com/njayboehme/Teamformer/blob/main/Planners/optimal_planner.py)
- **Scale of the released config.** A 10×10 grid with 4 agents, 4 capabilities and 4 targets. The network is d_model 32, with 1 encoder and 1 decoder layer. — [train_config.yaml](https://github.com/njayboehme/Teamformer/blob/main/train_config.yaml)

### Inferences
- The earlier label "logical teams, B" is wrong in the way that matters. The policy chooses **composition changes (split a chain or merge with a nearby team) to match capability requirements, decentrally, by PPO**. That is MASCOT's composition decision in abstract form, even down to ordered chains split at an index. It must be discussed head-on, and a "first learned decentralised split/merge decision" claim is not available.
- **One-sentence structural difference.** Teamformer learns which capability composition each co-located team should have, against globally known task requirements, with free reconfiguration. MASCOT learns whether to physically merge or split when composition also changes sensing, wired communication, explorer count and mobility, and when task knowledge (box tiers, the tower) is undiscovered and physically carried between contacts.
- **What Teamformer cannot represent:**
  - The exploration value of staying split (it has no unknown targets).
  - Knowledge transfer as a by-product of merging (its targets are global).
  - Reconfiguration cost and failure risk (a join is instantaneous once co-located).
  - Composition-dependent sensing and communication.
- **How to port it to the event-level simulator (`research/fastsim_20261021`):**
  1. **Decision.** At each FORM event in `compose.py` (a group within coupling range), run a Teamformer-style encoder–decoder.
  2. **Encoder tokens.** The group's ordered chain (H/C/A as capability one-hots), nearby groups within radio range, and the boxes in the group's merged belief, with tier mapped to a capability-requirement vector.
  3. **Decoder output.** The desired chain, masked to the reachable compositions `compose.py` already enumerates. Stay means "planner".
  4. **Training.** PPO on the mission return, keeping B0's task layer fixed as `head_train.py` does.
  5. **Two variants.** (a) A *faithful* port that sees only discovered boxes and has no exploration term. This tests whether a known-task team-formation learner fails under discovery. (b) A *fair* port that sees MASCOT's C1 features. This isolates PPO policy-gradient versus MASCOT's counterfactual-branch value regression on the same option set.
  6. **Effort.** About 3–6 working days: an adapter of roughly 200–300 lines plus training runs. The network is tiny and MIT-licensed, but the SB3 and PettingZoo grid environment cannot be reused and must be re-hosted on fastsim events.

### Gaps
- The paper's full text was not obtained (IEEE 202 challenge, no preprint). Not verified from the paper itself: the exact TF-MDP definition, the paper's reported baselines and metrics, whether the paper's experiments use `join_radius > 0` (meet-to-merge travel), and how decentralised execution was run on the Robotarium (communication model).
- Whether the GitHub account `njayboehme` is the first author rests on the README citation and the handle only.

## Q2. IAOM (Long & Liang, IEEE RA-L 2026): scouts discovering tasks, decentralisation, communication limits, coalition persistence and cost

### Takeaway
The paper exists: RA-L 11(8):9120–9127, Aug 2026, Beijing University of Posts and Telecommunications. Only the abstract could be verified. It is a GAT-PPO allocation/coalition policy for "multi-stage scout-rescue missions with unknown and evolving task demands" with a makespan objective. None of the specific questions (do scouts discover tasks, decentralised execution, communication limits, coalition persistence, formation cost) can be answered from available sources. No code was found. **Verdict: B (baseline candidate for MASCOT's task/allocation layer), provisional on reading the full text.** Verification: AB + MD.

### Cited Findings
- **Bibliographic record.** Title "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for Dynamic Multi-Robot Cooperative Task Allocation". Authors Qingyang Long and Liping Liang, School of Integrated Circuits, Beijing University of Posts and Telecommunications. IEEE RA-L vol. 11, no. 8, pp. 9120–9127, Aug 2026, DOI 10.1109/LRA.2026.3703220, IEEE article number 11560910. DBLP key journals/ral/LongL26. — [Crossref](https://api.crossref.org/works/10.1109/LRA.2026.3703220); [S2 API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/LRA.2026.3703220?fields=title,abstract,externalIds)
- **Abstract, verbatim parts:**
  - "dynamic multi-robot cooperative task allocation in multi-stage scout-rescue missions with unknown and evolving task demands".
  - Each robot's "decision state–target task, role, and planner-derived ETA–[is encoded] as an intention vector". Robots and tasks are organised into "an execution-aware intention graph capturing residual demand and active commitments".
  - "A GAT-PPO policy is learned on this graph and coupled to a hybrid A* based motion layer, so that allocation, coalition formation, and congestion handling are optimized within a single framework."
  - Evaluation is "on grid based urban rescue benchmarks … against optimization-, heuristic-, and learning-based baselines". Results are "up to about 20% shorter makespan and about 50% lower completion time". Under tight resources "gains are smaller … but IAOM remains competitive".
  - Recommended by Editor M. Ani Hsieh.
  - — [S2 abstract](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/LRA.2026.3703220?fields=abstract); [OpenAlex](https://api.openalex.org/works/https://doi.org/10.1109/LRA.2026.3703220)
- **Access.** Closed (OpenAlex `oa_status: closed`). No arXiv version. GitHub search for IAOM, scout-rescue coalition and intention-graph allocation found no related repository. — [OpenAlex](https://api.openalex.org/works/https://doi.org/10.1109/LRA.2026.3703220)
- **Only open description found.** One citing paper (EARS-Info, arXiv 2610.38040) describes it only as "learned intention-aware allocation". — [arXiv 2610.38040](https://arxiv.org/html/2610.38040)

### Inferences
- The word "role" in the intention vector, together with "multi-stage scout-rescue", suggests robots hold scout or rescuer roles, and possibly switch. "Unknown and evolving task demands" suggests demands revealed during the mission. This is an inference from the abstract, not confirmed.
- The coalitions appear to be logical: robots converge on a rescue task until residual demand is met. Nothing indicates physical coupling, carried knowledge or communication-range limits.
- **One-sentence structural difference.** IAOM learns task-to-robot assignment (coalitions as co-assignment to a task) on a shared intention graph. MASCOT learns physical composition changes whose side effects (carrying class, sensing, communication, number of explorers) persist after the task, under range-limited, carried knowledge.
- **How to port it:**
  1. Use IAOM as an alternative **task actor**, not as a composition head. A GAT over a bipartite graph of units/groups and known boxes, with edges carrying the ETA and the residual tier requirement, trained with PPO at fastsim events.
  2. Feed the intention vector (target, role ∈ {explore, carry}, ETA) from each group's merged belief, not a global graph. This keeps MASCOT's information model.
  3. Effort: about 1.5–3 weeks. There is no code, and the reimplementation can only start after the full text is obtained (graph features, reward, how coalition membership is represented).

### Gaps
- Full text not accessible (IEEE 202 challenge, no preprint, closed). Still unverified:
  - Whether scouts discover tasks while rescuers form coalitions.
  - Centralised or decentralised training and execution.
  - The communication assumptions.
  - Whether coalitions persist or are re-formed every step, and whether forming one has a cost.
  - The exact baselines and code availability.

## Q3. Liu, Chen & Wang (TR-B 2024) "Alleviating bus bunching via modular vehicles", and Tian et al. (SSRN 2025): is the physical split/merge learned, and by whom?

### Takeaway
Confirmed. A customised DQN learns the en-route **splitting and merging strategy of physically modular buses**, applied "for each MAV". The abstract does not say whether the policy is single-agent and shared, centralised, or what state it uses. Tian et al. is now published in TR-C 190:105778 (2026). There, SAC decides route-level dispatching, and an optimisation model decides the module and passenger operations. **Verdict for both: C (must-cite).** They pre-empt any "first learned physical split/merge" wording, but they are known-route transit control with no exploration or discovery. Verification: Liu AB; Tian AB.

### Cited Findings
- **Liu et al. record.** Yuhao Liu, Zhibin Chen, Xiaolei Wang, "Alleviating bus bunching via modular vehicles", Transportation Research Part B 189:103051, Nov 2024, DOI 10.1016/j.trb.2024.103051. — [Crossref](https://api.crossref.org/works/10.1016/j.trb.2024.103051)
- **Liu et al. abstract:**
  - MAVs, "due to their ability to split and merge en route", can help late and early buses recover.
  - A continuum-approximation model (Model I, soft capacity), then "an infinite-horizon stochastic optimization model to determine the optimal splitting and merging strategy". Model II adds hard capacity.
  - "we develop a customized deep Q-network (DQN) algorithm with multiple relay buffers and a penalized ruin state applicable for both models to optimize the strategy for each MAV".
  - It beats "the myopic strategy for MAV-aided systems and the two-way-looking strategy for conventional bus systems".
  - — [IDEAS/RePEc abstract](https://ideas.repec.org/a/eee/transb/v189y2024ics0191261524001759.html)
- **Liu et al., the two operations.** "catch-up split" for late buses and "holding split" for early buses. — [NYU group page](https://wp.nyu.edu/lists/modular-vehicle-operation-design)
- **Liu et al., access.** Closed. ScienceDirect returned 403. No arXiv or SSRN version was found. — [OpenAlex](https://api.openalex.org/works/https://doi.org/10.1016/j.trb.2024.103051)
- **Tian et al. record.** Qingyun Tian, Yitong Yu, Jinhao Liang, Yun Hui Lin, Kaidi Yang, Zhiwei Wang, "Operation design of last-mile transit service with modular vehicles". SSRN 10.2139/ssrn.5574006 (2025), published as Transportation Research Part C 190:105778 (Sept 2026), DOI 10.1016/j.trc.2026.105778. — [Crossref TR-C](https://api.crossref.org/works/10.1016/j.trc.2026.105778); [OpenAlex SSRN record linking both](https://api.openalex.org/works/https://doi.org/10.2139/ssrn.5574006)
- **Tian et al. abstract:**
  - Modules are coupled or decoupled "in response to real-time, spatially heterogeneous demand".
  - "a two-stage route-stop reinforcement learning (RL) framework, integrating the Soft Actor-Critic (SAC) algorithm with an optimization model … the SAC-based RL model determines initial dispatching decisions on each route, while the optimization model derives more detailed operational decisions for both the modules and the passengers".
  - — [DR-NTU record](https://hdl.handle.net/10356/219333)

### Inferences
- In Liu et al. the split/merge decision itself is learned. "For each MAV" suggests one DQN policy applied per vehicle on that vehicle's schedule-deviation state, with system dynamics from the CA model. Whether execution is decentralised, and which neighbour or headway information enters the state, is not stated in the abstract.
- In Tian et al. learning covers route-level dispatch. Module coupling and decoupling at stops comes from the optimisation stage, so the formation decision is only partly learned.
- **One-sentence structural difference (both).** Physical modular split/merge is learned for headway or capacity control on fixed, fully known routes with centrally observable demand. MASCOT's merge/split trades carrying capability against exploration breadth and communication under unknown task locations, with knowledge carried between contacts.

### Gaps
- Liu et al.'s full text was not read. Unverified: the DQN state, whether one policy is shared across MAVs, and whether the decision is centralised.
- Tian et al.'s full text was not read. Unverified: whether "dispatching decisions on each route" includes the number of modules per vehicle.

## Q4. "Proactive collaboration via autonomous interaction" (Nature Communications 17:6306, 2026): authors, what is learned, physical or logical teams

### Takeaway
Confirmed from the full text, which is open access. It is an **LLM-driven, training-free** framework (gpt-4o-mini, temperature 0.7). Robots in a working team negotiate in need-driven multi-round dialogue to recruit or release members from an off-site robot pool. **Teams are logical memberships.** Robots physically enter or leave the workspace, but there is no coupling. The mission (explore rooms, identify misplaced objects, relocate them, with unknown task requirements) resembles MASCOT's mission structure. **Verdict: C (must-cite and discuss).** It is not a learned baseline. It pre-empts "autonomous recruit/release under unknown demands" wording. Verification: FT.

### Cited Findings
- **Bibliographic record.** Peiyan Li, Shuyuan Zhang, Wenju Yang (equal contribution), Yitong Hu, Yuhang Wang, Dunzheng Wang, Hang Li, Di Guo, Huaping Liu. Tsinghua University (BNRIST) and Beijing University of Posts and Telecommunications. Nature Communications 17, Article 6306, published 9 May 2026, open access, DOI 10.1038/s41467-026-72797-8. — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8); [Crossref](https://api.crossref.org/works/10.1038/s41467-026-72797-8)
- **Paradigm.** "the working team autonomously recruits or releases members as tasks evolve", using "need-driven multi-round communication to facilitate discussions over task progress, negotiated task allocation, and dynamic team resizing". — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Mechanism: an LLM, no RL training.**
  - "we utilize the gpt-4o-mini-2024-07-18 model … temperature to 0.7". Core prompts are in the supplement.
  - Action Decision: "an LLM selects high-level robot skills".
  - Task Summary extracts "team composition changes (e.g., Recruit/Release)" from the message history, "without requiring a centralized controller".
  - Skill-to-primitive mappings are rule-based.
  - — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Team model.** It "separates agents inside the active operation (the working team) from available resources outside the workspace (the robot pool)". Robots "must physically enter the active workspace". Three paradigms are compared: Fixed (closed boundary), Responsive (an external dispatcher decides) and Proactive (the team decides). — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Task.** An embodied tidying task: "explore, identify misplaced objects, infer their correct goal locations, and physically relocate them". Some tasks need coordinated joint actions, such as pulling a cart. Teams were "initialized … without prior knowledge of the specific obstacles or messes". — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Communication.** The real-world coordination is "implemented via a TCP-based centralized scheme over a fixed-IP LAN" (because the robots mix ROS 1 and ROS 2). No communication-range limit is modelled. Limited bandwidth is named as future work. — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Results.** Real robots: a pool of five (AgileX LIMO, Unitree Go2, Unitree AlienGo, Hello Robot Stretch, iRobot Create3) and 60 episodes. Success rate and average time were Fixed 0.45 / 931 s, Responsive 0.55 / 894 s, Proactive 0.90 / 735 s. — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Simulation and baselines.** The DynaTeamTHOR benchmark (AI2-THOR based, 10 layouts, 720 scenarios). Planning baselines are Random, Direct_LLM and EMOS (adapted to decentralised execution). Communication baselines are Round-Robin Broadcast and Round-Robin Targeted. — [Nature Communications](https://www.nature.com/articles/s41467-026-72797-8)
- **Code and data.** Zenodo DOI 10.5281/zenodo.19240700. — [Zenodo](https://doi.org/10.5281/zenodo.19240700)

### Inferences
- **One-sentence structural difference.** Membership changes are decided by LLM negotiation over global, unrestricted communication, and joining a team adds a robot's capabilities without changing anyone's body. MASCOT learns a value over physical compositions whose sensing, communication and explorer-count effects must be traded off, with knowledge exchanged only on contact.
- Porting it as a baseline is possible: run an LLM negotiator at fastsim FORM events. It would be expensive (API cost per event over thousands of episodes) and confounded by prompt engineering. It is not recommended beyond a small qualitative comparison.

### Gaps
- The supplementary ablations and the exact prompts were not read. The Zenodo contents were not inspected.

## Q5. IM-RMARL (Mechatronics 2024) and DMADDPG (ICRA 2024): is split/merge a learned action or exogenous?

### Takeaway
Neither full text could be obtained: ScienceDirect and ResearchGate returned 403, IEEE returned 202, and there is no arXiv version or thesis. The available abstract wording points the same way for both papers. **Reconfiguration is exogenous** ("for the changes in task or environment"), and the MARL's added mechanisms handle **agents appearing and disappearing** (leader assignment, agent mapping) while the policies learn navigation and transport. **Verdicts:** DMADDPG is C. IM-RMARL drops from "A-provisional" to **C-provisional**; one look at its method section with institutional access would close it. Verification: DMADDPG AB; IM-RMARL SN + MD.

### Cited Findings
- **DMADDPG record.** Xin Lu, Zegui Wu, Ruqing Zhao, Fusheng Li (Crossref lists the names in given/family-swapped order), UESTC School of Automation Engineering. ICRA 2024, pp. 10574–10580, DOI 10.1109/ICRA57147.2024.10611422. — [Crossref](https://api.crossref.org/works/10.1109/ICRA57147.2024.10611422)
- **DMADDPG abstract:**
  - The R-UAV "has the ability to create and break physical links to self-assemble and self-disassemble in midair. **For the changes in task or environment**, this system can dynamically disassemble the rectangular structure into multiple individual UAV modules or integrate these UAV modules into a whole."
  - DMADDPG is "for autonomous navigation of R-UAV". It introduces "the leader agent assignment mechanism and a collaborative experience reward. The former deals with the action conflict problem caused by **the disappearance of the UAV agent when multiple UAV modules are assembled**. The latter provides guidance for the UAV agent to plan a collision-free and efficient trajectory."
  - Video: youtu.be/mVm0qCvB7HY.
  - — [OpenAlex abstract](https://api.openalex.org/works/https://doi.org/10.1109/ICRA57147.2024.10611422); [S2 API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/ICRA57147.2024.10611422?fields=abstract)
- **DMADDPG video.** The YouTube description is only the title, "Autonomous Navigation of Reconfigurable Unmanned Aerial Vehicle" (2:29, posted 2024-03-03). — [YouTube](https://youtu.be/mVm0qCvB7HY)
- **IM-RMARL record.** Ruqing Zhao, Fusheng Li, Xin Lu, Shubin Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent reinforcement learning", Mechatronics 101:103206 (Aug 2024), DOI 10.1016/j.mechatronics.2024.103206. — [Crossref](https://api.crossref.org/works/10.1016/j.mechatronics.2024.103206)
- **IM-RMARL abstract (search-engine snippets of the publisher abstract only):** It introduces "an agent mapping mechanism and isomorphic experience sharing mechanism to solve the **modeling problem of agent split and reorganization** of reconfigurable robot in the process of transportation", built on MADDPG. It "address[es] the challenge of **mapping between robot cells and agents during the reconstruction** of reconfigurable robot cells". — [ScienceDirect (abstract page, 403 to direct fetch; text via search snippet)](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710)
- **IM-RMARL news digest.** A NewsRx digest (UESTC, Chengdu) quotes only that IM-RMARL "is suitable for decision-making scenarios in reconfigurable multi-agent reinforcement learning", with applications in logistics and disaster relief. — [NSTL/napstic record](https://search.napstic.cn/literature/periodical/0220241000518524)
- **Access.** Both papers are closed (OpenAlex `any_repository_has_fulltext: false`). — [OpenAlex IM-RMARL](https://api.openalex.org/works/https://doi.org/10.1016/j.mechatronics.2024.103206); [OpenAlex DMADDPG](https://api.openalex.org/works/https://doi.org/10.1109/ICRA57147.2024.10611422)

### Inferences
- **DMADDPG.** Assembly and disassembly are driven by "changes in task or environment". The learned contribution is trajectory planning with a leader re-assigned when agents vanish on assembly. So the split/merge is most likely exogenous: scripted or task-triggered, not a policy action. This is moderate-confidence, abstract-level.
- **IM-RMARL.** "Modeling problem" and "mapping between robot cells and agents" describe keeping a fixed-size MADDPG consistent while the agent set changes. That reads as bookkeeping for exogenous reconfiguration, not a learned "when to split" decision. This is low-to-moderate confidence; the snippet is not the full abstract.
- **One-sentence structural difference (both).** Physical reconfiguration is handled as a change of the agent set that MARL must survive during navigation or transport to known targets. MASCOT makes the merge/split the decision itself, valued against exploration and carried knowledge.

### Gaps
- Not determinable from any accessible source: whether IM-RMARL's policy outputs a split/reorganise action, and what triggers reconfiguration in either paper. This needs institutional access (Mechatronics 101:103206, Sections 3–4; ICRA 2024 pp. 10574–10580).

## Q6. Consolidated verdicts and the consequence for MASCOT's claim

### Takeaway
After verification, **Teamformer is the one direct competitor (A)**. It has a learned, decentralised split/join composition decision, with released code. IAOM remains a B for the task layer, pending its full text. Liu et al., Tian et al., Proactive Collaboration, DMADDPG and IM-RMARL are C (must-cite). MASCOT's defensible novelty narrows to: **learning when to physically merge or split when composition changes sensing, communication and explorer count, and when tasks are undiscovered and knowledge is carried**. "Learned decentralised split/merge from a capability descriptor" alone is pre-empted by Teamformer.

### Cited Findings

| Paper | Verified as | Level | Learned split/merge? | Physical? | Tasks discovered? | Verdict |
|---|---|---|---|---|---|---|
| Teamformer, ICRA 2026, DOI 10.1109/ICRA57385.2026.11696548 | exists; PPO; desired-composition action | AB + CODE | **Yes** (split chain / join nearby team) | Co-located abstract teams, no side effects | No (global targets; optional spawns visible to all) | **A** |
| IAOM, RA-L 11(8) 2026, DOI 10.1109/LRA.2026.3703220 | exists; GAT-PPO + hybrid A* | AB | Coalitions via allocation (not verified) | Not indicated | "unknown and evolving demands" (mechanism unverified) | **B** (provisional) |
| Liu, Chen, Wang, TR-B 189 2024, DOI 10.1016/j.trb.2024.103051 | exists; DQN "for each MAV" | AB | **Yes** (catch-up / holding splits) | Yes (modular buses) | No (fixed route) | **C** must-cite |
| Tian et al., SSRN 2025, now TR-C 190:105778 (2026) | exists; SAC + optimisation | AB | Partly (dispatch by SAC; module operations optimised) | Yes | No | **C** |
| Proactive Collaboration, Nat. Commun. 17:6306 (2026) | exists; LLM negotiation (gpt-4o-mini), no training | FT | Recruit/release by negotiation, not learned | No (logical membership) | Yes (unknown messes) | **C** must-cite |
| DMADDPG, ICRA 2024, DOI 10.1109/ICRA57147.2024.10611422 | exists; MADDPG navigation | AB | Probably no (task/environment-triggered) | Yes (R-UAV) | No | **C** |
| IM-RMARL, Mechatronics 101:103206 (2024) | exists; MADDPG + agent mapping | SN + MD | Unclear; wording points to bookkeeping | Yes | No | **C** (provisional) |

Sources: [Teamformer repo](https://github.com/njayboehme/Teamformer); [IAOM abstract](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/LRA.2026.3703220?fields=abstract); [Liu et al. abstract](https://ideas.repec.org/a/eee/transb/v189y2024ics0191261524001759.html); [Tian et al. DR-NTU](https://hdl.handle.net/10356/219333); [Proactive Collaboration](https://www.nature.com/articles/s41467-026-72797-8); [DMADDPG abstract](https://api.openalex.org/works/https://doi.org/10.1109/ICRA57147.2024.10611422); [IM-RMARL abstract page](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710)

### Inferences
- **Experiment implied for MASCOT.** Add a Teamformer arm to the composition-head evaluation, in two forms:
  - A faithful port that sees only discovered boxes, which is expected to under-value staying split for exploration.
  - A fair port: a PPO autoregressive composition policy over the same option set and features. This separates the contribution of MASCOT's counterfactual-branch value learning from that of the information model.
- If the fair port matches MASCOT's head, the novelty rests on the problem formulation (physical side effects plus carried knowledge), not the learner.
- **Wording to avoid:**
  - "first learned split/merge" (pre-empted by Liu et al. 2024 and Teamformer 2026).
  - "first decentralised learned team formation" (Teamformer).
  - "first autonomous recruit/release under unknown demands" (Proactive Collaboration).

### Gaps
- Full texts of Teamformer, IAOM, Liu et al., IM-RMARL and DMADDPG are needed through institutional access to finish verification. The highest-value missing item is Teamformer's paper: its experimental settings (join radius, dynamic targets) and its communication model on the Robotarium.
