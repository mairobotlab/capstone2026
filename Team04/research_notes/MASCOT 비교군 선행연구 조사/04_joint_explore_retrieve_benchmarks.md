# Joint explore + decide + act multi-robot problems, comparable MARL benchmarks, and LLM heterogeneous planners: baseline selection for MASCOT

Scope note: this file covers works that couple exploration/discovery with a downstream task (search and retrieval, foraging, search and rescue, online pickup and delivery), public MARL benchmarks whose structure resembles MASCOT, and LLM-based heterogeneous multi-robot planners. Researched 2026-10-31. Verification levels: **FT** = full text read (PDF or HTML, at least the setup/baseline/result sections), **ABS** = abstract read from arXiv/OpenAlex, **TV** = title, authors and venue checked against OpenAlex/arXiv/DOI only, **UNVERIFIED** = from memory, not confirmed this session.

Verdict codes (as requested): (a) must-include baseline, (b) good optional baseline, (c) cite only, (d) irrelevant.

---

## Q1. Multi-robot search and retrieval / foraging, information cost, and cooperative transport after search

### Takeaway
Search-and-retrieval and foraging research covers "find items in an unknown space, bring them to a central place". It also names MASCOT's information-cost trade-off (Pitonakova's ICR framework). But none of it has items that need a coupled multi-robot body chosen by the team. The closest structural precedent is Amato et al.'s MacDec-POMDP warehouse: large boxes need two robots, depot contents are unknown and robots sense each other only within about 1 m. It is a planning work, not a reusable baseline. All foraging works are cite-only. BW4T-style allocation strategies (Wei et al.) are useful as variants for MASCOT's scripted baseline.

### Cited Findings

**Record 1: Wei, Hindriks, Jonker, "Dynamic task allocation for multi-robot search and retrieval tasks"**
- Citation verified: Changyun Wei, Koen V. Hindriks, Catholijn M. Jonker, *Applied Intelligence* 45, pp. 383–401, 2016, DOI 10.1007/s10489-016-0771-5 (the prompt's "verify authors/venue" is resolved). Verification: TV for the 2016 paper (the abstract was not retrievable; the Springer page requires login and the TU Delft repository refused connection). The content below comes from the same authors' companion paper (FT of page 1) and search snippets. — [DOI](https://doi.org/10.1007/s10489-016-0771-5); [dblp](https://dblp.org/rec/journals/apin/WeiHJ16a)
- Same group, earlier work: "Auction-Based Dynamic Task Allocation for Foraging with a Cooperative Robot Team", LNCS 2015, DOI 10.1007/978-3-319-17130-2_11 (TV). — [DOI](https://doi.org/10.1007/978-3-319-17130-2_11)
- Setting (companion paper, Wei/Hindriks/Jonker 2014, SciTePress): the team goal is "to search and retrieve a number of target blocks in an initially unknown environment", tested in the Blocks World for Teams (BW4T) simulator (office rooms, a drop zone). There are two variants: all blocks the same colour (no ordering), and blocks of various colours "retrieved in a particular order". The paper starts from a no-communication baseline and adds belief and/or goal exchange for subtask allocation and destination selection. It varies team size and environment size. — [Wei et al. 2014 PDF](https://www.scitepress.org/Papers/2014/47587/47587.pdf)
- Finding: "communication increases performance but significantly more so for the second variant [ordering constraints] and ... exchanging more messages does not always yield a better team performance." — [Wei et al. 2014](https://www.scitepress.org/Documents/2014/47587/)
- The 2016 paper frames search and retrieval as MRTA "in the search and retrieval (also called foraging) domain": robots search for targets and bring them back to a home base. This comes from a search-result snippet, not the PDF. — [search result: Springer/dblp entry](https://dblp.org/rec/journals/apin/WeiHJ16a)
- Relation to MASCOT. Covers: unknown item locations, typed (coloured) items, a single drop zone, an optional ordering constraint (comparable to tower order if MASCOT imposes one), and rule-based decentralized allocation. Does not cover: items that need coupled robots, team composition, physically carried knowledge (BW4T messaging is not range-limited as far as I could verify), or learning.
- **Verdict: (c) cite-only.** Optionally borrow its strategy taxonomy (no-comm / share-beliefs / share-goals, nearest vs. look-ahead destination) as named ablations of MASCOT's engineered B0. Effort: low. Code: BW4T exists, but no 2016 code URL was verified.

**Record 2: Hecker & Moses, CPFA (central-place foraging algorithm)**
- Citation: Joshua P. Hecker, Melanie E. Moses, "Beyond pheromones: evolving error-tolerant, flexible, and scalable ant-inspired robot swarms", *Swarm Intelligence* 9:43–70, 2015, DOI 10.1007/s11721-015-0104-z. Verification: FT of page 1 (abstract). — [PDF](https://cs.unm.edu/~joel/cs351/paper/BeyondPheromones.pdf)
- Method: ant-inspired behaviours (memory, communication, movement) whose parameters a GA tunes. Evolved solutions: "(1) increased communication when sensed information is reliable and resources ... are highly clustered, (2) less communication and more individual memory when cluster sizes are variable, and (3) greater dispersal with increasing swarm size." — [PDF](https://cs.unm.edu/~joel/cs351/paper/BeyondPheromones.pdf)
- Details from secondary sources: the GA evolves 7 CPFA parameters for clustered, power-law and random distributions. Fitness is the number of resources collected in a finite time. Physical tests used up to 6 iAnt robots with large sensing and navigation error. Mechanisms are site fidelity and pheromone recruitment. — [Moses lab slides](https://moseslab.cs.unm.edu/website-archives/courses/sp2019-cs523/presentation-beyondpheromones.pdf); [CORE PDF](https://core.ac.uk/download/151574801.pdf)
- Relation: the "central place" matches MASCOT's tower. The point that communication pays off only under certain information conditions matches MASCOT's information-carrying trade-off. Does not cover: heterogeneity, coupled carrying, a known item count, or a makespan objective (CPFA maximizes items per fixed time).
- **Verdict: (c) cite-only.**

**Record 3: Lu, Fricke, Ericksen, Moses, swarm foraging review**
- Citation: Qi Lu, G. Matthew Fricke, John Ericksen, Melanie E. Moses, "Swarm Foraging Review: Closing the Gap Between Proof and Practice", *Current Robotics Reports* 1:215–225, 2020, DOI 10.1007/s43154-020-00018-1. Verification: TV (no abstract available from OpenAlex or Semantic Scholar). — [DOI](https://doi.org/10.1007/s43154-020-00018-1)
- **Verdict: (c) cite-only**, as the survey anchor for foraging.

**Record 4: ForMIC**
- Citation: Samuel Shaw, Emerson Wenzel, Alexis Walker, Guillaume Sartoretti, "ForMIC: Foraging via Multiagent RL With Implicit Communication", *IEEE Robotics and Automation Letters*, 2022, DOI 10.1109/LRA.2022.3152688; arXiv 2006.08152. The prompt's authors and venue are verified; the author list is Shaw, Wenzel, Walker, Sartoretti. Verification: FT (ar5iv). — [DOI](https://doi.org/10.1109/lra.2022.3152688); [arXiv](https://arxiv.org/abs/2006.08152)
- Setting: a 128×128 grid with one central nest (4 cache entries), random resources (infinite-capacity or finite/respawning), 0 or 5% obstacles, and 16–128 agents. Agents have an 11×11 FOV and lay and sense pheromones (stigmergy). Reward: −0.05 per step, +10 per deposit. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2006.08152)
- Training tricks: curriculum, action filtering, and "non-learning agents to increase the agent density at training time". — [arXiv abstract](https://arxiv.org/abs/2006.08152)
- Baselines: C-SAF-11 (hand-crafted pheromone gradient following), Cardinality-MR (agent beacons, no pheromones), and a centralized planner with full observability and greedy allocation. Metric: resources collected over time. ForMIC "is comparable to a centralized planner in obstacle-free environments with infinite-capacity resources". Code: https://bit.ly/ForMICcode. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2006.08152)
- Relation: learned decentralized foraging with information moved by the environment (pheromones) instead of carried by robots. Homogeneous agents; single-agent items.
- **Verdict: (c) cite-only.** It is the canonical "learned foraging" citation. A comparison would be unfair (different objective, no coupling).

**Record 5: Pitonakova, Crowder, Bullock, the Information-Cost-Reward (ICR) framework**
- Citation: Lenka Pitonakova, Richard Crowder, Seth Bullock, "The Information-Cost-Reward framework for understanding robot swarm foraging", *Swarm Intelligence* 12:71–96 (published online 2017, issue 2018), DOI 10.1007/s11721-017-0148-3. Code and dataset: DOI 10.5258/soton/403544. Verification: ABS. — [DOI](https://doi.org/10.1007/s11721-017-0148-3); [code/data DOI](https://doi.org/10.5258/soton/403544)
- Core claim: "The framework relates the way in which robots obtain and share information (about where work needs to be done) to the swarm’s ability to exploit that information in order to obtain reward efficiently in the context of a particular task and environment." — [OpenAlex abstract via DOI](https://doi.org/10.1007/s11721-017-0148-3)
- Relation: this is the closest existing statement of MASCOT's "cost of moving information between robots". It is an analysis framework, not a planner or learner.
- **Verdict: (c) cite-only, but cite prominently** in the problem motivation and in the analysis of why split or merge pays.

**Record 6: Heterogeneous foraging**
- Gal A. Kaminka, Yinon Douchan, "Heterogeneous foraging swarms can be better", *Frontiers in Robotics and AI*, 2025, DOI 10.3389/frobt.2024.1426282 (ABS). They model foraging as an extensive-form cooperative game and show swarms do better "when they self-adapt to admit heterogeneous behavior roles". The roles are behavioural (collision avoidance), not physical. — [DOI](https://doi.org/10.3389/frobt.2024.1426282)
- Prithviraj Dasgupta, "Multi-Robot Task Allocation for Performing Cooperative Foraging Tasks in an Initially Unknown Environment", *Studies in Computational Intelligence*, 2011, DOI 10.1007/978-3-642-17764-4_2 (TV plus snippet: "the location of each task must be discovered by each robot through searching"). — [Springer](https://link.springer.com/chapter/10.1007/978-3-642-17764-4_2)
- Ouarda Zedadra, Nicolas Jouandeau, Hamid Seridi, Giancarlo Fortino, "Multi-Agent Foraging: state-of-the-art and research challenges", *Complex Adaptive Systems Modeling*, 2017, DOI 10.1186/s40294-016-0041-8 (TV). — [DOI](https://doi.org/10.1186/s40294-016-0041-8)
- **Verdicts: (c) cite-only.**

**Record 7: Coupled carrying after search, the closest structural precedent**
- Citation: Christopher Amato, George Konidaris, Gabriel Cruz, Christopher A. Maynor, Jonathan P. How, Leslie P. Kaelbling, "Planning for Decentralized Control of Multiple Robots Under Uncertainty", *ICRA 2015*, pp. 1241–1248, DOI 10.1109/ICRA.2015.7139350; arXiv 1402.2871. Verification: FT. — [DOI](https://doi.org/10.1109/icra.2015.7139350); [arXiv](https://arxiv.org/abs/1402.2871)
- Setting (verbatim): "three robots in a warehouse tasked with retrieving two different sized boxes: large and small ... The larger boxes require two robots to move ... While the locations of the depots are known, the contents (the number and type of boxes) are unknown." Robots "see other robots if they were within (approximately) one meter". Run on iRobot Creates, with three variants that differ in communication ability. The policy is a MacDec-POMDP (option-based MBDP initialized with a hand-coded heuristic) executed as decentralized SMACH controllers. — [arXiv PDF](https://arxiv.org/pdf/1402.2871)
- Relation. Covers: capacity that depends on coupling (large box = 2 robots, like MASCOT tiers), unknown contents, local sensing, macro-actions, decentralized execution, real robots. Does not cover: unknown map or positions (depots are known), persistent docking, scale (3 robots already gives about 1.26e9 states), or makespan over many boxes.
- **Verdict: (c) cite-only** as the problem-definition precedent. Its learning successors (Xiao et al., Q4) are the reusable code.

**Record 8: Cooperative or self-assembled transport (swarm)**
- Elio Tuci, Muhanad H. M. Alkilabi, Otar Akanyeti, "Cooperative Object Transport in Multi-Robot Systems: A Review of the State-of-the-Art", *Frontiers in Robotics and AI*, 2018, DOI 10.3389/frobt.2018.00059 (TV). — [DOI](https://doi.org/10.3389/frobt.2018.00059)
- Marco Dorigo et al., "Swarmanoid: A Novel Concept for the Study of Heterogeneous Robotic Swarms", *IEEE Robotics & Automation Magazine*, 2013, DOI 10.1109/MRA.2013.2252996 (ABS: argues swarm robotics "must embrace heterogeneity"). — [DOI](https://doi.org/10.1109/mra.2013.2252996)
- Nithin Mathews, Anders L. Christensen, Rehan O’Grady, Francesco Mondada, Marco Dorigo, "Mergeable nervous systems for robots", *Nature Communications*, 2017, DOI 10.1038/s41467-017-00109-2 (ABS): robots "can merge to form larger bodies with a single centralized controller, split into separate bodies with independent controllers, and self-heal". — [DOI](https://doi.org/10.1038/s41467-017-00109-2)
- **Verdicts: (c) cite-only.** These are the physical merge/split precedent. None of them decides when to merge in order to trade off exploration against carrying.

### Inferences
- Across foraging, the "information" axis (pheromones, recruitment, ICR) and the "carrying" axis (cooperative transport, self-assembly) are studied separately. MASCOT's claimed novelty, the trade-off between parallel discovery and coupled carrying when information moves physically, is not covered by any foraging work found here. Pitonakova (ICR) and Amato 2015 are the two works a reviewer will most likely raise as "already done". Both should be cited and contrasted explicitly: ICR has no coupling decisions; Amato 2015 has a known map and depots and no persistent docking.
- Foraging baselines optimize items per fixed time. MASCOT minimizes makespan with a known item count. Reusing their metrics needs care.

### Gaps
- The full text of Wei et al. 2016 (allocation strategies compared, metrics) was not accessible. Its exact comparison methods are unverified.
- The Swarmanoid "search and retrieval of a book" scenario (eye-bots, foot-bots, hand-bots) is from memory and was not confirmed in the abstract read here.
- No found work combines heterogeneous recruitment-based foraging with physically coupled carrying.

---

## Q2. Search and rescue with heterogeneous explorer/rescuer teams (learned and planned), simultaneous exploration and task allocation, Dec-POMDP SAR

### Takeaway
CATMiP (Farjadnasab & Sirouspour, RAS 2025) is the closest learned work to MASCOT's decision layer. It has heterogeneous explorer and rescuer classes, a target at an unknown location, asynchronous macro-actions, decentralized execution with communication dropouts, transformer-based MARL, and public code. It lacks carrying, delivery, multiple targets and any composition change. It is the one external learned baseline that should be included. ALMA (NeurIPS 2022) and COPA (ICML 2021) are the closest learned "who goes with whom" allocators. They do logical allocation, not physical merging. ALMA is a good optional comparator for the composition head.

### Cited Findings

**Record 9: CATMiP**
- Citation verified: Milad Farjadnasab, Shahin Sirouspour, "Cooperative and Asynchronous Transformer-Based Mission Planning for heterogeneous teams of mobile robots", *Robotics and Autonomous Systems* 194, 105131, 2025, DOI 10.1016/j.robot.2025.105131; arXiv 2410.06372. Verification: FT. — [DOI](https://doi.org/10.1016/j.robot.2025.105131); [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- A related 2026 thesis by the first author: "A Transformer-Based Multi-Agent Reinforcement Learning Framework for Asynchronous Mission Planning of Heterogeneous Robotic Teams", DOI 10.71548/169 (TV). — [DOI](https://doi.org/10.71548/169)
- Problem: "an indoor search and target acquisition scenario involving two agent classes: explorers and rescuers. The mission objective is for a rescuer agent to reach a target with an initially unknown location as quickly as possible." Explorers move 1 cell per step; rescuers take 2 steps per move or turn. FOV is 7×7 and blocked by walls. Cells next to the target are "detectable clues". — [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- Formulation and method: Class-based MacDec-POMDP (CMacDec-POMDP) and an Asynchronous Multi-Agent Transformer (AMAT). Macro-actions are goal cells in a D×D window (D=7, 49 MAs). A local planner executes them. Training is asynchronous and centralized; execution is asynchronous and distributed over time-varying communication neighbourhoods with "sporadic ad hoc communication". A macro-action is interrupted when the target location is learned. The reward is a time-discounted team reward on completion (scale 300) and on discovery (scale 100), plus −0.05 per move. There are no class-specific shaping rewards, yet "they still learn to adopt heterogeneous skills". — [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- Training cost: 64 parallel envs, 20×20 maps, 62,500 episodes, about 285 h on one RTX 3090. Variants: Synch-CATMiP and CATMiP-SmallMA (D=5). — [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- Baselines (verbatim): "the multi-agent method of artificial potential field (APF) and three single-agent frontier-based methods, namely a utility-maximizing algorithm (Utility), a search-based nearest frontier method (Nearest), and a rapid-exploring-random-tree-based method (RRT)". These are adapted to multi-agent planning on a shared map. "All agent classes were treated identically during exploration". MAPPO was deliberately omitted because "Adapting existing MARL methods to our setting would require substantial modification ... making comparisons ambiguous and potentially misleading". — [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- Evaluation: Task 1 is 15×15 with 1 rescuer and 1 explorer; Task 2 is 20×20 with 1 rescuer and 2 explorers; Task 3 is 32×32 with 2 rescuers and 4 explorers. 100 randomized episodes each, under three communication-loss levels plus observation noise. Metric: success rate against mission time. Headline: "97% of the experiments using the CATMiP variants were successful by the 100th step ..., while the best performing baseline method, RRT, achieves 86%" (Task 1). Inference takes 4 / 5.2 / 9 ms for 2 / 3 / 6 agents. — [arXiv PDF](https://arxiv.org/pdf/2410.06372)
- Code: https://github.com/mylad13/CATMiP (12 stars, last push 2026-03-26, no licence file reported by the GitHub API). — [GitHub API](https://api.github.com/repos/mylad13/CATMiP)
- Relation. Covers: heterogeneous capability classes, discovery that triggers the downstream task, asynchronous macro-action decisions, decentralized execution under intermittent communication, one model that generalizes across team sizes and maps (very close to MASCOT's "N sets" aim), and grid-world training. Does not cover: multiple items, carrying/delivery, capacity that depends on coupling, changing composition (class membership is fixed), physically carried knowledge as the only channel (its communication is probabilistic dropout, not contact-only), or real robots.
- **Verdict: (a) must-include baseline**, as "CATMiP-adapted". Effort: medium-high. Classes become MASCOT unit types (H, C, A and the docked trains). Macro-actions become MASCOT's EXPLORE goal cells plus INSPECT/ACQUIRE/DELIVER, with FORM removed or fixed by rule. Retrain on MASCOT's fast sim with a matched sample budget. This isolates whether the composition head adds value over a strong async heterogeneous MARL with no explicit composition reasoning.
- Fairness concerns: CATMiP's planning baselines are weak by construction (classes treated identically during exploration). MASCOT should compare against its own stronger engineered B0 and not repeat that weakness. CATMiP needs about 285 h of training at its scale, so budgets must be matched and reported.

**Record 10: ALMA (learned subtask allocation)**
- Citation: Shariq Iqbal, Robby Costales, Fei Sha, "ALMA: Hierarchical Learning for Composite Multi-Agent Tasks", *NeurIPS 2022*, DOI 10.52202/068431-0519; arXiv 2205.14205. Verification: FT (selected sections). — [arXiv](https://arxiv.org/abs/2205.14205)
- Method: "ALMA simultaneously learns a high-level subtask allocation policy and low-level agent policies". Agents are allocated to subtasks and act only towards them. — [arXiv](https://arxiv.org/abs/2205.14205)
- Environments: SaveTheCity is "inspired by the classical Dec-POMDP task 'Factored Firefighting'". Agents extinguish fires and rebuild, there are "different agent types each with distinct abilities", the allocation function "must discover these abilities from experience", and "we do not consider partial observability". The second environment is multi-task SMAC. Baselines: A-QMIX, REFIL, COPA, and heuristic allocation. Code: https://github.com/shariqiqbal2810/ALMA. — [arXiv PDF](https://arxiv.org/pdf/2205.14205)
- Relation: ALMA's high-level allocator is the closest learned analogue of MASCOT's composition head (which agents commit to which job). Differences: logical grouping (no docked body), full observability, synchronous decisions, no exploration.
- **Verdict: (b) good optional baseline** for the composition decision. Swap MASCOT's composition head for an ALMA-style allocator over {boxes, explore regions} × {modules}. Effort: medium-high. Fairness: ALMA assumes full observability; give it each robot's carried knowledge only.

**Record 11: COPA (dynamic team composition)**
- Citation: Bo Liu, Qiang Liu, Peter Stone, Animesh Garg, Yuke Zhu, Animashree Anandkumar, "Coach-Player Multi-Agent Reinforcement Learning for Dynamic Team Composition", *ICML 2021*; arXiv 2105.08692. Verification: FT (selected sections). — [arXiv](https://arxiv.org/abs/2105.08692)
- Setting: "agents with different capabilities may join or leave". A coach with a global view distributes strategies to partially observing players and adaptively decides when to communicate. Evaluated on resource collection, a rescue game and SMAC, with "zero-shot generalization to new team compositions". — [arXiv](https://arxiv.org/abs/2105.08692)
- Resource Collection (an MPE-based environment): 6 resources of 3 colours, a home and an invader. Each agent has per-colour collection efficiencies and a max speed, carries one resource at a time and must bring it home. Training uses 2–4 agents; tests use 5, 6 and varying numbers of agents. Baselines: A-QMIX, REFIL. Code: https://github.com/Cranial-XIX/marl-copa. — [arXiv PDF](https://arxiv.org/pdf/2105.08692)
- Relation: composition changes are exogenous (agents join or leave), not chosen. The coach needs global observation, which contradicts MASCOT's contact-only communication.
- **Verdict: (c) cite-only.** Cite it for "dynamic composition" and to distinguish chosen from imposed composition change.

**Record 12: Other heterogeneous SAR and exploration works**
- Yun Chen, Jiaping Xiao, "Target Search and Navigation in Heterogeneous Robot Systems with Deep Reinforcement Learning", *Machine Intelligence Research*. OpenAlex lists 2025 (DOI 10.1007/s11633-024-1512-6); arXiv's journal reference says 2024 (minor conflict). arXiv 2308.00331, ABS: a UAV plus UGV team in a maze-like mine, multi-stage RL plus a curiosity module, "search and navigation with unknown target locations". — [arXiv](https://arxiv.org/abs/2308.00331); [DOI](https://doi.org/10.1007/s11633-024-1512-6). **(c)**
- Matteo Bettini, Ajay Shankar, Amanda Prorok, "Heterogeneous Multi-Robot Reinforcement Learning" (HetGPPO), arXiv 2301.07137, ABS. The venue (AAMAS 2023) is UNVERIFIED. — [arXiv](https://arxiv.org/abs/2301.07137). **(c)**, relevant only if MASCOT discusses parameter sharing across H, C and A.
- HEHA, Yang et al., arXiv 2510.04161, ABS: heterogeneous (drone, wheeled, legged) exploration framed as a constrained multiple-Hamiltonian-path problem, re-solved whenever new space is explored. — [arXiv](https://arxiv.org/abs/2510.04161). **(c)**, coverage-only.
- Kawashima et al., "LLM-Guided Decentralized Exploration with Self-Organizing Robot Teams", arXiv 2603.04762, FT. Teams form and dissolve by a desired-team-size rule ("logically organized", no physical coupling). Leaders ask GPT-4o to choose a frontier. The baseline is probabilistic frontier sampling. Metric: explored area in 300 steps. About +20% at N=15, scaled to 100 robots, no code. — [arXiv HTML](https://arxiv.org/html/2603.04762). **(c)**. It is the only found work with dynamic team formation during exploration, but its value is coverage only.
- RoboCup Rescue: Hiroaki Kitano et al., "RoboCup Rescue: search and rescue in large-scale disasters as a domain for autonomous agents research", *IEEE SMC 1999*, DOI 10.1109/ICSMC.1999.816643 (TV). Sarvapali D. Ramchurn, Alessandro Farinelli, Kathryn Macarthur, Nicholas R. Jennings, "Decentralized Coordination in RoboCup Rescue", *The Computer Journal*, 2010, DOI 10.1093/comjnl/bxq022 (TV). The simulator is still maintained (roborescue/rcrs-server, last push 2026-10-12). — [Kitano DOI](https://doi.org/10.1109/icsmc.1999.816643); [Ramchurn DOI](https://doi.org/10.1093/comjnl/bxq022); [rcrs-server](https://api.github.com/repos/roborescue/rcrs-server). **(c)**. Its heterogeneous roles and tasks discovered online make it the classic "explore + allocate" benchmark, but it is too far from MASCOT physically to serve as a test bed.
- Search-surfaced, TV only: "Distributed multirobot exploration, mapping, and task allocation", *Annals of Mathematics and AI*, DOI 10.1007/s10472-009-9124-y. — [Springer](https://link.springer.com/article/10.1007/s10472-009-9124-y). **(c)**, content unverified.

### Inferences
- MASCOT can call its problem "CATMiP's explorer/rescuer setting generalized". Roles are not fixed classes but configurations the team forms and dissolves. "Rescue" becomes multi-item acquire-and-deliver whose feasibility depends on the configuration. Communication is contact-only and knowledge is physically carried. This is a clean, citable delta.
- CATMiP's stated reason for not running MAPPO ("substantial modification ... ambiguous") is a precedent MASCOT can quote if it skips other MARL baselines. A reviewer will still expect at least one learned comparator, and CATMiP itself is the natural one because its code is public.
- No found SAR work, learned or planned, judges exploration by a downstream multi-item delivery makespan with coupling decisions. The "joint problem" as MASCOT defines it appears open.

### Gaps
- CATMiP's exact communication model (its Eq. 8, distance-dependent with parameter σ) was not extracted verbatim. It is unclear whether its dropouts are distance-based.
- A dedicated "simultaneous exploration and task allocation" learned method with public code that values exploration by task outcome was not found beyond CATMiP.
- The COPA rescue-game rules were not read.

---

## Q3. Online / lifelong multi-agent pickup and delivery (MAPD) and RL for dynamic vehicle routing as allocation-under-discovery analogues

### Takeaway
MAPD and DVRP are "tasks revealed over time" problems, but the tasks arrive exogenously on a known map. Robots never cause discovery by exploring. They supply vocabulary (online, lifelong, degree of dynamism) and allocation heuristics (token passing), not baselines. No "exploration + pickup" MAPD variant was found.

### Cited Findings
- **Record 13, Ma, Li, Kumar, Koenig, "Lifelong Multi-Agent Path Finding for Online Pickup and Delivery Tasks", *AAMAS 2017*, arXiv 1705.10868 (ABS).** "Agents have to attend to a stream of delivery tasks in an online setting. One agent has to be assigned to each delivery task." It proposes Token Passing (TP) and TP with Task Swaps (TPTS), proves completeness for "well-formed" instances, and compares against a centralized strawman. — [arXiv](https://arxiv.org/abs/1705.10868); [DOI](https://doi.org/10.5555/3091125.3091243). **(c)**: known graph, one agent per task, no exploration.
- **Record 14, Minghua Liu, Hang Ma, Jiaoyang Li, Sven Koenig, "Task and Path Planning for Multi-Agent Pickup and Delivery", *AAMAS 2019* (TV).** — [OpenAlex DOI](https://doi.org/10.65109/qtkr1570). **(c)**.
- **Record 15, Zhe Chen, Javier Alonso-Mora, Xiaoshan Bai, Daniel Harabor, Peter J. Stuckey, "Integrated Task Assignment and Path Planning for Capacitated Multi-Agent Pickup and Delivery", *IEEE RA-L* 2021, DOI 10.1109/LRA.2021.3074883 (TV).** Agent capacity is fixed, not composable. — [DOI](https://doi.org/10.1109/lra.2021.3074883). **(c)**.
- **Record 16, Waldy Joe, Hoong Chuin Lau, "Deep Reinforcement Learning Approach to Solve Dynamic Vehicle Routing Problem with Stochastic Customers", *ICAPS 2020*, vol. 30, pp. 394–402, DOI 10.1609/icaps.v30i1.6685 (ABS).** A route-based MDP with known and stochastic customers. DRL value approximation combined with a simulated-annealing routing heuristic (DRLSA). Evaluated against Approximate Value Iteration and the Multiple Scenario Approach. "On average, 10% improvement over myopic ... on problems with degree of dynamism above 0.5". — [DOI](https://doi.org/10.1609/icaps.v30i1.6685). **(c)**. Its "learned value + classical heuristic" structure parallels MASCOT's "composition value learner + engineered skills", and it is a useful related-work hook for a learned value that steers a planner.

### Inferences
- In MAPD/DVRP the arrival process is exogenous. In MASCOT it is endogenous: what is discovered depends on where robots go and in which configuration. This is the key distinction to state when reviewers cite MAPD.
- The DVRP "degree of dynamism" metric could describe MASCOT worlds (the fraction of the box set found late). This is optional.

### Gaps
- No MAPD paper in which task locations must be found by exploration was found in two searches. If a reviewer cites one, it is likely a niche workshop paper.
- Multi-vehicle DVRP RL with attention (Bono et al., "Solving Multi-Agent Routing Problems Using Deep Attention Mechanisms", IEEE T-ITS 2021) is UNVERIFIED; the OpenAlex and Semantic Scholar lookups were rate-limited.

---

## Q4. MARL benchmark environments that resemble MASCOT, and which would be a fair public test bed

### Takeaway
No public benchmark has agents that choose to merge into a capability-summed body that then explores and carries. Two come close. **VMAS "Discovery"** has unknown targets that need `agents_per_target` agents at once (default 2), lidar sensing and communication range equal to lidar range, GPU-vectorized, and VMAS also supports physical linkages (Joint Passage). **Level-Based Foraging (LBF)** has items loadable only when the summed agent levels reach the item level. VMAS Discovery with heterogeneous `agents_per_target` plus a link/unlink action is the fairest public stand-in. Unmodified LBF is a cheap sanity check. The MacDec-POMDP domains (Box Pushing, Warehouse Tool Delivery) are the reference for asynchronous macro-actions.

### Cited Findings
- **Record 17: Level-Based Foraging (LBF).** Rule: agents load food only when "the sum of the levels of the agents involved in loading is equal to or higher than the level of the food". Other parameters: `sight` (partial observability), `force_coop`, env ID `Foraging-{GRID}x{GRID}-{P}p-{F}f{-coop}-v3`, `max_episode_steps` (default 50 shown). "The number of agents is fixed per environment instance"; there is no team-formation mechanic. MIT licence. Repo semitable/lb-foraging (216 stars, last push 2024-09). — [GitHub README](https://github.com/semitable/lb-foraging); [GitHub API](https://api.github.com/repos/semitable/lb-foraging)
  - Benchmark papers: Papoudakis, Christianos, Schäfer, Albrecht, "Benchmarking Multi-Agent Deep Reinforcement Learning Algorithms in Cooperative Tasks", NeurIPS Datasets & Benchmarks 2021, arXiv 2006.07869 (TV). Christianos, Schäfer, Albrecht, "Shared Experience Actor-Critic for Multi-Agent Reinforcement Learning" (SEAC), NeurIPS 2020, arXiv 2006.07169 (TV). — [arXiv 2006.07869](https://arxiv.org/abs/2006.07869); [arXiv 2006.07169](https://arxiv.org/abs/2006.07169)
  - Relation: the summed-level rule is the closest public analogue of "tier k needs a k-module train". Missing: delivery (food disappears on load), persistent coupling, exploration value (small grids), contact-only communication, and a known item count with a makespan objective.
  - **Verdict: (b) optional public test bed.** Fair use: (i) unmodified `-coop` LBF with small `sight` as a sanity check that the composition head does not hurt a generic coalition task; or (ii) an "LBF-dock" variant (dock action: agents become one body with summed level and shared moves; food must be carried to a nest; agents share knowledge only when adjacent). Option (ii) loses the "public benchmark" credibility and should be presented as a released extension.
- **Record 18: VMAS.** Matteo Bettini, Ryan Kortvelesy, Jan Blumenkamp, Amanda Prorok, "VMAS: A Vectorized Multi-agent Simulator for Collective Robot Learning", DARS 2022 (Springer Proceedings in Advanced Robotics 2024, DOI 10.1007/978-3-031-51497-5_4). GPL-3.0. — [DOI](https://doi.org/10.1007/978-3-031-51497-5_4); [GitHub](https://github.com/proroklab/VectorizedMultiAgentSimulator)
  - Discovery: "a team of n_agents has to coordinate to cover n_targets targets as quickly as possible". Source defaults: `n_targets=7`, `agents_per_target=2`, `lidar_range=0.35`, `covering_range=0.25`, `targets_respawn=True`, `_comms_range = _lidar_range`. — [GitHub](https://github.com/proroklab/VectorizedMultiAgentSimulator); [discovery.py source](https://raw.githubusercontent.com/proroklab/VectorizedMultiAgentSimulator/main/vmas/scenarios/discovery.py)
  - Transport: packages are "very heavy and one agent is barely able to push them". Joint Passage: "two robots connected by linkage must cross a passage". Balance: agents carry a suspended package. — [GitHub](https://github.com/proroklab/VectorizedMultiAgentSimulator)
  - **Verdict: (b) best public test bed.** It is the only public simulator found that combines target discovery, k-agents-needed coupling, range-limited communication and physical linkages, and it is GPU-vectorized (matching MASCOT's GPU/MuJoCo Warp direction). Changes needed for a fair composition test: set `targets_respawn=False` with a known count; give targets heterogeneous `agents_per_target` ∈ {1,2,3}; add a deliver-to-nest step or keep "cover" as acquisition; add link/unlink actions built on the Joint Passage joints; restrict communication to contact. Effort: medium.
- **Record 19: RWARE (Multi-Robot Warehouse).** From Christianos et al. 2020 (SEAC); repo semitable/robotic-warehouse (444 stars). Requested shelves are known and there is no discovery and no coupling. — [GitHub API](https://api.github.com/repos/semitable/robotic-warehouse). **(d)** for MASCOT.
- **Record 20: MacDec-POMDP domains.** Yuchen Xiao, Joshua Hoffman, Christopher Amato, "Macro-Action-Based Deep Multi-Agent Reinforcement Learning", *CoRL 2019*, arXiv 2004.08646 (FT, domain list). Domains: "(a) Capture Target ...; (b) Box Pushing, a benchmark Dec-POMDP domain; (c) Warehouse Tool Delivery". — [arXiv PDF](https://arxiv.org/pdf/2004.08646)
  - Yuchen Xiao, Weihao Tan, Christopher Amato, "Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning", *NeurIPS 2022*, DOI 10.52202/068431-0317, arXiv 2209.10113 (FT, domain list). Domains: Box Pushing, a variant of Overcooked, and "a larger warehouse service domain". — [arXiv PDF](https://arxiv.org/pdf/2209.10113)
  - **Verdict: (b) optional.** Use their asynchronous macro-action actor-critic as a learned baseline only if a second MARL comparator is wanted; it overlaps with CATMiP. Box Pushing (big box needs 2 agents) is a tiny public sanity domain. These may also be covered by the MacDec-POMDP/asynchronous-MARL researcher.
- **Record 21: Benchmarks with dynamic composition or allocation.**
  - COPA Resource Collection and rescue game; ALMA SaveTheCity. See Records 10–11. **(c)** as environments: synchronous, logical allocation.
  - Deepak Pathak, Christopher Lu, Trevor Darrell, Phillip Isola, Alexei A. Efros, "Learning to Control Self-Assembling Morphologies: A Study of Generalization via Modularity", arXiv 1902.05546 (TV; the NeurIPS 2019 venue is UNVERIFIED). This is the only RL environment found where agents physically link and unlink. Its task is locomotion, not task allocation. — [arXiv](https://arxiv.org/abs/1902.05546). **(c)**
  - JaxMARL (Rutherford et al., NeurIPS 2024, DOI 10.52202/079017-1612, TV) is a GPU suite. Which environments it bundles (e.g., whether it includes LBF) was not verified. — [DOI](https://doi.org/10.52202/079017-1612)
- MPE (Lowe et al. 2017) and Overcooked (Carroll et al. 2019) were not re-verified this session. Overcooked has no exploration or coupling; MPE is the substrate COPA used. **(d)/(c)**.

### Inferences
- A reviewer asking "show it on a public benchmark" is best answered with VMAS Discovery (lightly modified, modifications released). LBF-coop can serve as a no-modification secondary check. Both lack physically carried information, so results there test composition decisions only, not the information-moving trade-off.
- A fair comparison on these benchmarks also needs the benchmark's standard baselines (e.g., MAPPO/IPPO from the VMAS/BenchMARL ecosystem; SEAC/MAPPO from the LBF benchmark paper) in addition to MASCOT's method. Otherwise reviewers will discount the result.

### Gaps
- No benchmark with agent merging as an action and a downstream task was found. Building one (VMAS-based) would be a contribution in itself.
- Whether BenchMARL's standard task list includes VMAS Discovery was not verified.

---

## Q5. LLM / foundation-model heterogeneous multi-robot planners (2023–2026): reconfiguration, unknown-environment exploration + task decisions, and reviewer expectations

### Takeaway
None of the LLM planners found handles physical reconfiguration (docking or merging robots). Most assume known, structured environments and a centralized planner with full communication. Three recent works do handle unknown environments with tasks that appear online: DEXTER-LLM (IROS 2025), COMRES-VLM (formerly LLM-MCoX, arXiv 2025) and SPINE-HT (arXiv 2025). A 2026–27 robotics reviewer may well ask "why not an LLM planner?". The cheap, defensible answer is one LLM-policy reference condition in the fast sim (same macro-action interface, same per-robot knowledge, latency and cost reported), argued as cite-plus-reference rather than a main baseline. The reasons: MASCOT decides onboard Raspberry Pis with contact-only radio, and the LLM-MRS survey lists latency, hallucination and mathematical-reasoning limits.

### Cited Findings
- **Record 22, SMART-LLM.** Shyam Sundar Kannan, Vishnunandan L. N. Venkatesh, Byung-Cheol Min, "SMART-LLM: Smart Multi-Agent Robot Task Planning using Large Language Models", *IROS 2024*, DOI 10.1109/IROS58592.2024.10802322 (TV; OpenAlex shows 199 citations). Code: SMARTlab-Purdue/SMART-LLM. — [DOI](https://doi.org/10.1109/iros58592.2024.10802322); [GitHub search](https://api.github.com/search/repositories?q=SMART-LLM+multi-robot)
  - The pipeline stages (task decomposition, coalition formation, allocation, in AI2-THOR) are from memory and UNVERIFIED this session.
  - **(c)**: known simulated household environment, no exploration.
- **Record 23, RoCo.** Zhao Mandi, Shreeya Jain, Shuran Song, "RoCo: Dialectic Multi-Robot Collaboration with Large Language Models", *ICRA 2024*, DOI 10.1109/ICRA57147.2024.10610855; arXiv 2307.04738 (ABS). LLM agents "discuss and collectively reason task strategies", produce subtask plans and waypoints for a multi-arm motion planner, and are evaluated on RoCoBench (6 tasks). — [arXiv](https://arxiv.org/abs/2307.04738). **(d)**: tabletop multi-arm.
- **Record 24, COHERENT.** Kehui Liu, Zixin Tang, Dong Wang, Zhigang Wang, Xuelong Li, Bin Zhao, *ICRA 2025*, DOI 10.1109/ICRA55743.2025.11127808; arXiv 2409.15146 (ABS). Heterogeneous quadrotors, robot dogs and arms. A Proposal-Execution-Feedback-Adjustment loop in which "a centralized task assigner makes a task planning proposal". Code: MrKeee/COHERENT (111 stars). — [arXiv](https://arxiv.org/abs/2409.15146); [DOI](https://doi.org/10.1109/icra55743.2025.11127808). **(c)**: centralized, known scene.
- **Record 25, EMOS / Habitat-MAS.** Junting Chen, Checheng Yu, Xunzhe Zhou, Tianqi Xu, Yao Mu, Mengkang Hu, Wenqi Shao, Yikai Wang, Guohao Li, Lin Shao, arXiv 2410.22662 (ABS). The venue (ICLR 2025) rests only on a search hit pointing to an ICLR 2025 proceedings PDF that mentions Habitat-MAS; that PDF was not opened. — [arXiv](https://arxiv.org/abs/2410.22662); [ICLR 2025 proceedings PDF (search hit)](https://proceedings.iclr.cc/paper_files/paper/2025/file/8ec46cecdae5407662899c5f6698cd8b-Paper-Conference.pdf)
  - Key sentence: "the capabilities of each agent in a multi-robot system are inherently tied to the physical composition of the robots, rather than predefined roles". "Robot Resume" derives capabilities from URDF. The paper introduces the Habitat-MAS benchmark.
  - **(c)**. It is the closest LLM work to "capability = embodiment", but embodiments are fixed. No reconfiguration.
- **Record 26, DART-LLM.** Yongdong Wang, Runze Xiao, Jun Younes Louhi Kasahara, Ryosuke Yajima, Keiji Nagatani, Atsushi Yamashita, Hajime Asama, arXiv 2411.09022 (ABS). DAG task dependencies for multi-robot execution. The venue is UNVERIFIED ("first submitted to an IEEE conference"). — [arXiv](https://arxiv.org/abs/2411.09022). **(c)/(d)**.
- **Record 27, Co-NavGPT.** Bangguo Yu, Qihao Yuan, Kailai Li, Hamidreza Kasaei, Ming Cao, *IEEE RA-L* 2025, DOI 10.1109/LRA.2025.3645650; arXiv 2310.07937 (ABS). A VLM assigns frontiers from merged sub-maps for multi-robot object-goal navigation in unknown environments (HM3D). — [arXiv](https://arxiv.org/abs/2310.07937); [DOI](https://doi.org/10.1109/lra.2025.3645650). **(c)**: an exploration-only LLM allocator.
- **Record 28, COMRES-VLM (v1 titled LLM-MCoX).** Ruiyang Wang, Hao-Lun Hsu, David Hunt, Jiwoo Kim, Shaocheng Luo, Miroslav Pajic, arXiv 2509.26324 (ABS; v1 had the LLM-MCoX title). — [arXiv](https://arxiv.org/abs/2509.26324); [v1 HTML](https://arxiv.org/html/2509.26324v1)
  - A VLM reasons over shared occupancy maps, frontier clusters and skeletons to assign waypoints. Up to 6 robots. It beats CVRP- and Voronoi-based planners: "10.2% faster exploration completion and 55.7% higher object search efficiency".
  - **(b) optional** as the LLM reference for MASCOT's EXPLORE layer only. Centralized, shared map.
- **Record 29, DEXTER-LLM.** Yuxiao Zhu, Junfeng Chen, Xintong Zhang, Meng Guo, Zhongkui Li, "DEXTER-LLM: Dynamic and Explainable Coordination of Multi-Robot Systems in Unknown Environments via Large Language Models", *IROS 2025*, DOI 10.1109/IROS60139.2025.11247301 (ABS). — [DOI](https://doi.org/10.1109/iros60139.2025.11247301)
  - Handles "semantic features detected during operation [that] dynamically trigger new tasks". An LLM generates subtasks online, "an optimal subtask assigner and scheduler ... via search-based optimization" allocates them, and multi-rate event-based updates adapt both.
  - **(b) optional.** It is the closest LLM work to "tasks discovered during operation". Code was not verified. It is centralized.
- **Record 30, SPINE-HT.** Zachary Ravichandran, Fernando Cladera, Ankit Prabhu, Jason Hughes, Carlos Nieto-Granda, Varun Murali, Camillo J. Taylor, George J. Pappas, "Heterogeneous Robot Collaboration in Unstructured Environments with Grounded Generative Intelligence", arXiv 2510.26915 (ABS). An LLM infers subtasks, validates feasibility and assigns by capability (traversability, perception), then updates online from semantic maps. "Nearly twice the success rate compared to prior LLM-enabled heterogeneous teaming approaches"; real-world heterogeneous team. — [arXiv](https://arxiv.org/abs/2510.26915). **(c)**.
- **Record 31, other LLM multi-robot works (TV/ABS).**
  - Yongchao Chen, Jacob Arkin, Yang Zhang, Nicholas Roy, Chuchu Fan, "Scalable Multi-Robot Collaboration with Large Language Models: Centralized or Decentralized Systems?", *ICRA 2024*, DOI 10.1109/ICRA57147.2024.10610676 (TV). — [DOI](https://doi.org/10.1109/icra57147.2024.10610676)
  - Xiaopan Zhang et al., "LaMMA-P", *ICRA 2025*, DOI 10.1109/ICRA55743.2025.11127951 (TV). — [DOI](https://doi.org/10.1109/icra55743.2025.11127951)
  - Borate et al., CoMuRoS, arXiv 2511.22354 (ABS; short version accepted at Frontiers in Robotics and AI). Event-driven replanning; coordinated transport 8/8 in hardware. — [arXiv](https://arxiv.org/abs/2511.22354)
  - Fan Yang et al., IndoorR2X, arXiv 2603.20182 (ABS). A benchmark for LLM multi-robot indoor planning with IoT sensors. — [arXiv](https://arxiv.org/abs/2603.20182)
  - Verdicts: **(c)**.
- **Survey evidence on limits.** Peihan Li, Zijian An, Shams Abrar, Lifeng Zhou, "Large language models for multi-robot systems: a survey", *Autonomous Robots* 50, 2026, DOI 10.1007/s10514-026-10257-4 (ABS). Listed challenges: "mathematical reasoning limitations, hallucination, latency issues, and the need for robust benchmarking systems". — [DOI](https://doi.org/10.1007/s10514-026-10257-4)
- **Reconfiguration.** A search for LLM plus modular self-reconfigurable docking returned only non-LLM docking or reconfiguration work. Example: MobiDock (arXiv 2510.27178) docks mobile manipulators, "transforming a complex multi-robot coordination problem into the control of a single, unified bimanual platform". — [arXiv](https://arxiv.org/pdf/2510.27178)

### Inferences
- **Would a reviewer expect an LLM baseline?** Likely as a question, not as a hard requirement. LLM multi-robot planners are highly cited (OpenAlex: SMART-LLM 199, RoCo 180, Chen et al. 96 citations), but none addresses reconfiguration, contact-only communication or onboard compute. Recommended handling:
  1. Cite DEXTER-LLM, COMRES-VLM, SPINE-HT and EMOS as "LLM planners for unknown or heterogeneous teams", with the explicit gaps: centralized, full communication, fixed embodiments.
  2. Optionally run one "LLM-as-macro-policy" reference in the fast sim. At each decision event, prompt the model with that robot's carried knowledge and the same macro-action menu, including FORM. Report success, makespan, decisions per second, and token cost.
  3. Mark it as an upper-communication, off-board reference. It cannot run on MASCOT's Pis under the 1–3 m radio constraint, and that is itself a result.
- Fairness concern: an LLM given a global map would be an oracle-communication comparator, not a fair baseline. Give it only per-robot knowledge.

### Gaps
- SMART-LLM's internal stages, its metrics and the official RoCo repository were not verified this session (arXiv rate limit).
- The EMOS venue (ICLR 2025) rests on a search hit; the proceedings PDF was not opened.
- No LLM paper on self-reconfigurable or docking multi-robot task planning was found. Absence is likely but not proven.

---

## Q6. Summary: per-work verdicts, adaptation effort, fairness

### Takeaway
Must-include external baseline: **CATMiP-adapted** (async heterogeneous transformer MARL with public code). It sits alongside MASCOT's own engineered B0 and fixed-composition ablations; per the user's "keep all options" rule, always-docked, always-split and pairs stay in every reproduction. Strong optional choices: an **ALMA-style learned allocator** in place of the composition head; a **VMAS Discovery-based public test bed** (plus LBF-coop as a sanity check); an **LLM-macro-policy reference** (DEXTER-LLM- or COMRES-VLM-style). Everything else is cite-only.

### Cited Findings
| # | Work (venue, year) | Verif. | Closest MASCOT aspect | Missing vs MASCOT | Their baselines / metrics | Code | Verdict | Effort / fairness |
|---|---|---|---|---|---|---|---|---|
| 9 | CATMiP, RAS 2025 — [arXiv](https://arxiv.org/abs/2410.06372) | FT | Heterogeneous explorer/rescuer, unknown target, async macro-actions, comm dropouts, size-generalizing | Single target, no carry, fixed classes, no merge, grid | APF, Utility, Nearest, RRT frontier; success vs mission time | [mylad13/CATMiP](https://github.com/mylad13/CATMiP) | **(a)** | Medium-high: add task macro-actions, retrain on fast sim, match budget (~285 h at their scale) |
| 10 | ALMA, NeurIPS 2022 — [arXiv](https://arxiv.org/abs/2205.14205) | FT | Learned agent-to-subtask allocation, heterogeneous types | Logical groups, full obs, sync, no exploration | A-QMIX, REFIL, COPA, heuristics | [ALMA](https://github.com/shariqiqbal2810/ALMA) | **(b)** | Medium-high: replace composition head; restrict obs to carried knowledge |
| 18 | VMAS Discovery, DARS 2022 — [GitHub](https://github.com/proroklab/VectorizedMultiAgentSimulator) | FT (README + source) | Unknown targets need k agents; comm = lidar range; linkages exist | No delivery, no merge action, respawning targets | — | GPL-3.0 | **(b) public test bed** | Medium: heterogeneous k, no respawn, link action, contact comm |
| 17 | LBF, NeurIPS D&B 2021 — [GitHub](https://github.com/semitable/lb-foraging) | FT (README) | Summed levels ≥ item level | No delivery, no persistent coupling, fixed agents | Benchmark paper: many MARL algos | MIT | **(b) sanity test bed** | Low (unmodified) / medium (dock variant) |
| 28/29 | COMRES-VLM (arXiv 2025) / DEXTER-LLM (IROS 2025) | ABS | LLM planning in unknown env, tasks found online | Centralized, full comm, no reconfiguration | CVRP, Voronoi (COMRES) | Not verified | **(b) LLM reference** | Low-medium in fast sim; report cost and latency; per-robot knowledge only |
| 20 | Xiao et al., CoRL 2019 / NeurIPS 2022 — [arXiv](https://arxiv.org/abs/2209.10113) | FT (domains) | Async macro-action MARL; Box Pushing coupling | No exploration value, small domains | — | Not verified | (b)/(c) | Overlaps CATMiP; use only if a second MARL comparator is wanted |
| 7 | Amato et al., ICRA 2015 — [arXiv](https://arxiv.org/abs/1402.2871) | FT | Large box needs 2 robots, unknown contents, ~1 m sensing | Known depots, 3 robots, offline planner | Hand-coded heuristic init | — | (c) | Cite as problem precedent |
| 5 | Pitonakova ICR, Swarm Intell. 2018 — [DOI](https://doi.org/10.1007/s11721-017-0148-3) | ABS | Information cost vs reward | Analysis framework only | — | Data/code DOI | (c), cite prominently | — |
| 1 | Wei et al., Appl. Intell. 2016 — [DOI](https://doi.org/10.1007/s10489-016-0771-5) | TV (+2014 FT p.1) | Search and retrieve coloured blocks, ordering, unknown env | No coupling, no learning | Comm-protocol variants | BW4T | (c) | Borrow strategies as B0 ablations |
| 2–4, 6 | CPFA, Lu et al. review, ForMIC, Kaminka, Dasgupta, Zedadra | ABS/TV/FT | Central-place foraging | Homogeneous single-agent items | ForMIC: C-SAF-11, Cardinality-MR, centralized planner | ForMIC bit.ly | (c) | — |
| 8 | Tuci review, Swarmanoid, Mergeable nervous systems | TV/ABS | Coupled transport, merge/split bodies | No explore-vs-carry decision | — | — | (c) | — |
| 11 | COPA, ICML 2021 — [arXiv](https://arxiv.org/abs/2105.08692) | FT | Dynamic composition, resource collection | Exogenous join/leave, global coach | A-QMIX, REFIL | [marl-copa](https://github.com/Cranial-XIX/marl-copa) | (c) | — |
| 12 | Chen & Xiao MIR; HetGPPO; HEHA; Kawashima 2026; RoboCup Rescue | ABS/TV/FT | Heterogeneous SAR / exploration / logical teaming | Coverage-only or no coupling | Kawashima: prob. frontier sampling | rcrs-server | (c) | — |
| 13–16 | MAPD (Ma 2017; Liu 2019; Chen 2021), DVRP (Joe & Lau 2020) | ABS/TV | Online task arrival | Exogenous arrivals, known map | TP/TPTS vs centralized; DRLSA vs AVI/MSA | — | (c) | — |
| 22–27, 30–31 | SMART-LLM, RoCo, COHERENT, EMOS, DART-LLM, Co-NavGPT, SPINE-HT, Chen 2024, LaMMA-P, CoMuRoS, IndoorR2X | TV/ABS | LLM heterogeneous teaming | Known env and/or centralized; no reconfiguration | — | SMART-LLM, COHERENT repos | (c) (RoCo, RWARE (d)) | — |
| 19, 21 | RWARE, MPE, Overcooked, Pathak 2019, JaxMARL | TV | — | No discovery or coupling (Pathak: linking only) | — | — | (c)/(d) | — |

### Inferences
- The "joint problem" (exploration judged by downstream multi-item, coupling-dependent delivery under contact-only information flow) is not solved by any work found. The nearest neighbours each cover two of its three pillars:
  - CATMiP: explore + heterogeneous decide.
  - Amato 2015: coupled carry + local sensing.
  - ALMA: learned composition.
  - Pitonakova: information cost.
- This framing supports both a novelty claim and the baseline set above. Per the user's contribution criteria (effectiveness/proof, efficiency/scalability, generality), CATMiP-adapted tests effectiveness against learned SOTA. VMAS Discovery tests generality on a public platform. Fixed-composition ablations test whether the composition decision itself matters.

### Gaps
- Code for DEXTER-LLM, COMRES-VLM, the Amato 2015 planner and Xiao et al. was not verified.
- Adaptation-effort estimates are my judgement from the papers' setups, not measured.
