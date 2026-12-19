# Physical coupling / decoupling decisions (dock, split, merge, self-assemble, deploy/recover) — closest prior work and candidate baselines for MASCOT

Scope note (researcher): searched 2026-10-31. Full texts of IM-RMARL (Elsevier, captcha) and DMADDPG (IEEE Xplore) were NOT accessible; every statement about them below is from the published abstract, Crossref reference lists, or search-engine abstract snippets. OpenAlex, arXiv-API and Semantic Scholar rate limits cut some verification short; items marked "metadata only" were verified for citation (authors/venue/year/DOI) but not for content. Verification levels used: **FULL** (full text read, at least the relevant sections), **ABS** (abstract read), **SNIP** (abstract fragments via search snippet only), **META** (citation metadata only).

---

## Q1. The two flagged works: IM-RMARL (Mechatronics 2024) and DMADDPG (ICRA 2024) — exact identity, method, and how their structure differs from MASCOT

### Takeaway
Both are real, both are from the same UESTC group (Ruqing Zhao, Fusheng Li, Xin Lu), both are MADDPG variants for **physically reconfigurable robots whose agent count changes when modules join or leave**. Their stated contributions are mechanisms for *training MARL when agents appear/disappear* (agent mapping + isomorphic experience sharing; a leader-agent assignment that resolves action conflicts when an assembled UAV "disappears"). The abstracts never say that the policy *chooses* when or into what to split or merge. Nor do they mention exploration of an unknown environment, partial observability with carried knowledge, or communication limits. So they are must-cite prior art that blocks any "first MARL for split/rejoin physically coupled robots" claim, but on the evidence available they do not cover MASCOT's claimed core: a learned, decentralised decision about which composition to take, made under exploration with physically carried knowledge. This verdict stays provisional until the full texts are read.

### Cited Findings

**IM-RMARL — record**
- Full citation: Ruqing Zhao, Fusheng Li, Xin Lu, Shubin Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent reinforcement learning," *Mechatronics*, vol. 101, article 103206, Aug. 2024, DOI 10.1016/j.mechatronics.2024.103206; all four authors at the University of Electronic Science and Technology of China (UESTC) — [Crossref record](https://api.crossref.org/works/10.1016/j.mechatronics.2024.103206); [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710); [Semantic Scholar API (abstract field empty, CLOSED access, 7 citations)](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1016/j.mechatronics.2024.103206)
- Verification level: **SNIP** (no public abstract in Crossref/S2/OpenAlex; ScienceDirect blocked by a captcha; abstract fragments only via search snippets). No arXiv version found; no GitHub code found (GitHub repository search for "IM-RMARL" returned 0 results).
- Problem/method (snippet text): IM-RMARL is "suitable for decision-making scenarios in reconfigurable multi-agent reinforcement learning"; "agent mapping mechanism and isomorphic experience sharing mechanism are introduced to solve the modeling problem of agent split and reorganization of reconfigurable robot in the process of transportation"; the "two improved mechanisms [are] based on the MADDPG framework … so that the improved algorithm is suitable for the special system of reconfigurable agent"; "practical application … verified … through actual transportation experiments" — [ScienceDirect abstract page via search snippet](https://www.sciencedirect.com/science/article/abs/pii/S0957415824000710)
- A trade-news summary says only that the method suits "logistics transportation systems and disaster relief" — [Robotics & Machine Learning Daily News summary (napstic.cn)](https://search.napstic.cn/literature/periodical/0220241000518524)
- The paper's 26 references are almost entirely modular and multi-UAV aerial work: ModQuad (self-assembly in midair), the Distributed Flight Array, LASDRA, Naldi's modular aerial robots, a transformable multirotor, multi-UAV MARL/path planning, MAXQ hierarchical RL for manned/unmanned aerial vehicles, and MADDPG (Lowe 2017). The only non-aerial self-assembly reference is O'Hara's self-assembling boats — [Crossref reference list](https://api.crossref.org/works/10.1016/j.mechatronics.2024.103206)
- The same group's hardware: Zhao et al., "Design and Control of Rapid In-Air Reconfiguration for Modular Quadrotors With Full Controllable Degrees of Freedom," *IEEE RA-L* 2024 (DOI 10.1109/LRA.2024.3416797). It describes "in-air self-disassembly", an "active undocking mechanism" using electromagnets, a "distributed framework to alleviate the burden on the communication system", and in-air reconfiguration in under 3 s — [DOI](https://doi.org/10.1109/lra.2024.3416797) (abstract read via OpenAlex)

**DMADDPG — record**
- Full citation: Xin Lu (listed as "Lu Xin"), Zegui Wu, Ruqing Zhao, Fusheng Li, "Dynamic Multi-Agent Deep Deterministic Policy Gradient for Autonomous Navigation of Reconfigurable Unmanned Aerial Vehicle," *2024 IEEE International Conference on Robotics and Automation (ICRA)*, pp. 10574–10580, DOI 10.1109/ICRA57147.2024.10611422 (UESTC) — [IEEE Xplore](https://ieeexplore.ieee.org/document/10611422/); [Crossref](https://api.crossref.org/works/10.1109/icra57147.2024.10611422)
- Verification level: **ABS** (full abstract via the [Semantic Scholar API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/ICRA57147.2024.10611422); full text paywalled; no arXiv version; no public code found (GitHub search for "DMADDPG" returned 0)).
- Abstract (verbatim key sentences): "The reconfigurable unmanned aerial vehicle (RUAV) has the ability to create and break physical links to self-assemble and self-disassemble in midair. For the changes in task or environment, this system can dynamically disassemble the rectangular structure into multiple individual UAV modules or integrate these UAV modules into a whole. … the navigation problem of the R-UAV has not been investigated. … we propose a dynamic multi-agent deep deterministic policy gradient (DMADDPG) algorithm for autonomous navigation of R-UAV. This algorithm introduces the leader agent assignment mechanism and a collaborative experience reward. The former deals with the action conflict problem caused by the disappearance of the UAV agent when multiple UAV modules are assembled. The latter provides guidance for the UAV agent to plan a collision-free and efficient trajectory. We validate our strategy in both simulation and practical scenarios … reasonable and efficient paths for R-UAV in the presence of obstacles." — [Semantic Scholar](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/ICRA57147.2024.10611422)
- The visible references include VDN (Sunehag), MADDPG (Lowe 2017) and QMIX (Rashid 2020); most other entries are blank in Crossref — [Crossref](https://api.crossref.org/works/10.1109/icra57147.2024.10611422). The demo video is titled "Autonomous Navigation of Reconfigurable Unmanned Aerial Vehicle" — [YouTube oEmbed for youtu.be/mVm0qCvB7HY](https://www.youtube.com/oembed?url=https://www.youtube.com/watch?v=mVm0qCvB7HY&format=json)
- Low citation footprint: 3 citing works in OpenAlex for DMADDPG and 8 for IM-RMARL. None of the citing works found is an open-access paper describing them in detail — [OpenAlex citing-works query (W4401417071 / W4398190907)](https://api.openalex.org/works?filter=cites:W4401417071)
- The MASCOT project's own paper plan lists both as "nearest prior work; full texts still unread (paywalled)" and "the biggest risk to the claim" — `software/docs/NEXT-STEPS-PAPER.md` §2.2 and §6 (local repository file)

### Inferences
- **Same object, different emphasis.** On the evidence of the reference list, the RA-L 2024 hardware paper and the ICRA 2024 abstract, IM-RMARL's "reconfigurable robot" is very likely the group's modular aerial platform carrying payloads ("cooperative transportation"), and "multi-objective" probably means several destinations or targets. This is inferred, not confirmed.
- **What they solve:** the *bookkeeping* of MARL when the agent set changes. When modules dock, one agent "disappears" (DMADDPG: a leader takes over; IM-RMARL: agents are mapped onto a fixed network and experience is shared between isomorphic agents). MASCOT faces the same problem: a docked train is one decision-maker, and the root's camera is the only one looking. These two papers are therefore direct prior art for MASCOT's "variable-agent credit/representation" machinery, alongside MA-POCA and Pathak 2019. The project's structural audit already notes this as "Zhao et al. Mechatronics 2024 not yet read".
- **What the abstracts do not show:**
  - (i) a learned *decision variable* for split/merge. In DMADDPG the change is triggered by "changes in task or environment", with no statement that the policy chooses it.
  - (ii) exploration or unknown targets.
  - (iii) partial observability of teammates' knowledge, or knowledge carried by contact.
  - (iv) radio-range limits.
  - (v) asynchronous macro-actions. Both are MADDPG (continuous, synchronous low-level actions, centralised critic, decentralised actors).
  - (vi) a capability change that gates task feasibility, as MASCOT's tier 1–3 carrying does. "Transportation" in IM-RMARL might involve payload capability; unknown.
- **How MASCOT differs (to state in the paper, after checking the full text):** MASCOT's composition head learns *when and into what to split or merge*, as an endogenous macro-decision. It is trained on counterfactual branch rollouts, with knowledge that moves only by physical contact or radio within 1–3 m. Coupling changes four things at once: capability, sensing, communication and the number of decision-makers. IM-RMARL and DMADDPG (as far as the abstracts show) learn *navigation/transport control given the reconfiguration*.
- **Risk level:** LOW–MEDIUM for MASCOT's narrow claim; HIGH for any broad claim such as "first MARL for split-and-rejoin physically coupled robots", which these two papers (plus Pathak 2019) clearly pre-empt.
- **Verdict:** (c) cite-only, must cite and differentiate, conditionally upgradeable to (b). The upgrade applies only if the full text shows a learned assemble/disassemble action. Adaptation effort would be high: no code, a continuous-control MADDPG at the navigation level, a mismatched abstraction (MASCOT decides at macro-action level in a fast decision simulator), and a re-implementation from the paper text would draw fairness objections.
- **Exact questions to answer from the full texts (obtain via the UESTC authors or library access):**
  1. Is "split/assemble" an action in the policy's action space, or a scripted or environmental event?
  2. What do agents observe — global state or local?
  3. Is there any exploration or unknown goal?
  4. Which baselines were used (plain MADDPG? MAPPO? QMIX?) and which metrics?
  5. How many modules, and was the real robot aerial or ground?
  6. Are communication limits modelled?

### Gaps
- Full texts of both papers unread (Elsevier captcha, IEEE paywall). The IM-RMARL abstract is reconstructed from search snippets only; its baselines, metrics, robot type and whether the split decision is learned are **unverified**.
- No code for either was found. No author pages with PDFs were found. A ResearchGate entry exists for DMADDPG ([ResearchGate](https://www.researchgate.net/publication/382990914_Dynamic_Multi-Agent_Deep_Deterministic_Policy_Gradient_for_Autonomous_Navigation_of_Reconfigurable_Unmanned_Aerial_Vehicle)) but could not be fetched.

---

## Q2. Self-assembling / modular robots that couple on demand (Swarm-bots, Swarmanoid, SMORES-EP, Mergeable Nervous Systems, Butler's reconfigurable teams, Pathak 2019, Wu 2023, recent RL)

### Takeaway
The **engineered** idea that robots decide autonomously *whether and when* to physically join, depending on the task and environment, is old and well established:
- Swarm-bots / O'Grady 2010: "let the system choose when and if to self-assemble" in a hill-crossing task whose configuration is unknown in advance.
- Butler & Fabricant 2008 / Butler & Hays 2015: distributed split-for-parallel-exploration and merge-for-capability "reconfigurable teams" in unknown terrain, with reactive and auction controllers.

Butler's reconfigurable teams is the single closest engineered problem formulation to MASCOT and should be a **must-include baseline**. Among learned approaches, Pathak 2019 already has a *learned* link-up/unlink action, but for locomotion morphologies in simulation, not team task allocation. Wu 2023 learns *how* to reconfigure to a given target shape, not *whether*. No 2022–2026 work found learns team-level composition decisions under exploration and limited communication.

### Cited Findings

**Butler & Fabricant, DARS 2008 — record (FULL)**
- Citation: Zack Butler, Eric Fabricant, "Reconfigurable Teams: Cooperative Goal Seeking with Self-Reconfigurable Robots," in *Distributed Autonomous Robotic Systems 8*, Springer 2009, pp. 417–428, DOI 10.1007/978-3-642-00644-9_37 — [author PDF](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf); [Springer](https://link.springer.com/chapter/10.1007/978-3-642-00644-9_37)
- Problem: "with a large number of modules, the system may be able to divide to explore areas in parallel and recombine to make larger, more capable groups. However, the choice of how to divide and merge these 'reconfigurable teams' to most effectively solve tasks such as exploration of unknown terrain remains unanswered … a superset of traditional multi-robot exploration" — [PDF](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf)
- Setting: an initially unknown environment with predefined goal locations to visit. Each "blob" decides "what goal to attempt to reach, as well as whether or not it should split (to achieve two goals in parallel) or merge with another blob (to form a blob with greater capability)". Capability scales with blob size q (step height st_max = q/3, sensing radius grows with q). "We assume that all blobs can communicate with each other throughout the environment through wireless means" — [PDF](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf)
- Method: a reactive, state-based distributed controller using local sensing plus a team model; deliberately "toward the reactive end" rather than search-based planning. Four behaviours are compared:
  - "generous": help stuck blobs first.
  - "greedy": nearest unclaimed goal first. The authors note this "may be appropriate if the merge action is difficult, as the time taken to merge is not explicitly considered in our algorithm".
  - "neutral": nearest destination, whether a blob or a goal.
  - "limited": no splits or merges.
  — [PDF](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf)
- Results:
  - The neutral behaviour "had the best overall success and efficiency"; greedy "can be more efficient in difficult environments at the expense of achieving somewhat fewer goals"; generous was "the least effective".
  - When modules start in one group, "the use of splits dramatically decreases the distance".
  - In the pillar environment the reactive algorithm "will optimistically split before reaching the pillars and finding that it needs to merge again", and "limited" is most efficient when the initial group is large enough.
  - With complete information the problem "becomes a superset of the multiple traveling salesmen problem (mTSP would define the 'limited' behavior problem)".
  — [PDF](https://www.cs.rit.edu/~zjb/pubs/dars08.pdf)
- Code: none found. Learned: no. Decentralised: yes (per blob). Partial observability: local sensing in unknown terrain. Communication limits: none (global wireless assumed). Physical modules abstracted away ("we have abstracted the physicality of the SR system").

**Butler & Hays, RAS 2015 — record (SNIP)**
- Citation: Zack Butler, Jacob Hays, "Task allocation for reconfigurable teams," *Robotics and Autonomous Systems* 68:59–71, June 2015, DOI 10.1016/j.robot.2015.02.001 — [Crossref query result](https://api.crossref.org/works?query.bibliographic=Butler+Hays+task+allocation+reconfigurable+teams); [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0921889015000196)
- Content (abstract snippet): "a behavior-based algorithm and an auction-based algorithm, each inspired by previous work in mobile robot task allocation, to control reconfigurable teams"; the methods are extended "with the ability to utilize dividing and merging operations to improve mission efficiency", applied "to missions of exploration and placement of surveillance sensors"; "both techniques successfully take advantage of reconfigurations in an efficient and effective manner" — [ScienceDirect via search snippet](https://www.sciencedirect.com/science/article/abs/pii/S0921889015000196)
- Precursor: Z. Butler, "Auction-based task allocation for teams of self-reconfigurable robots," *IEEE ISIC* 2012, pp. 25–30, DOI 10.1109/ISIC.2012.6398262 (META) — [IEEE Xplore](https://ieeexplore.ieee.org/document/6398262). Butler's research page frames reconfigurable teams as "an extension to multi-robot task allocation, in which the number of robots and their capabilities is no longer fixed" — [Butler research page](https://www.cs.rit.edu/~zjb/research.html)
- Low citation count (Semantic Scholar: 9 for RAS 2015, 4 for DARS 2008) — [S2 API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1016/j.robot.2015.02.001)

**Swarm-bots line (Dorigo group)**
- O'Grady, Groß, Christensen, Dorigo, "Self-assembly strategies in a group of autonomous mobile robots," *Autonomous Robots* 28:439–455 (2010), DOI 10.1007/s10514-010-9177-0 (SNIP) — [Crossref](https://api.crossref.org/works?query.bibliographic=Self-assembly+strategies+in+a+group+of+autonomous+mobile+robots). Content: quantifies the costs and benefits of "(i) acting as a physically larger self-assembled entity, (ii) letting the system choose when and if to self-assemble, and (iii) coordinating the sensing and actuation of connected robots"; in a real-robot hill-crossing task "where the configuration is not known by the robots in advance", some configurations are crossed faster individually and others require self-assembly; hole-crossing and robot-rescue proofs of concept follow — [EPFL Infoscience record (search snippet)](https://infoscience.epfl.ch/handle/20.500.14299/45484)
- O'Grady, Groß, Mondada, Bonani, Dorigo, "Self-assembly on Demand in a Group of Physical Autonomous Mobile Robots Navigating Rough Terrain," ECAL 2005, LNCS pp. 272–281, DOI 10.1007/11553090_28 (META) — [DOI](https://doi.org/10.1007/11553090_28)
- O'Grady, Christensen, Pinciroli, Dorigo, "Robots autonomously self-assemble into dedicated morphologies to solve different tasks," AAMAS 2010 (extended abstract) pp. 1517–1518 (ABS): "the first real-world multi-robot system that can autonomously self-assemble (and dis-assemble) to form different morphologies capable of solving tasks that appear in an a priori unknown order". Crossref gives the unusual DOI 10.65109/dewy7535 — [DOI as listed by Crossref](https://doi.org/10.65109/dewy7535)
- Groß, Bonani, Mondada, Dorigo, "Autonomous Self-Assembly in Swarm-Bots," *IEEE T-RO* 22(6):1115–1130, 2006, DOI 10.1109/TRO.2006.882919 (META) — [DOI](https://doi.org/10.1109/tro.2006.882919)
- Ampatzis, Tuci, Trianni, Christensen, Dorigo, "Evolving Self-Assembly in Autonomous Homogeneous Robots: Experiments with Two Physical Robots," *Artificial Life* 15:465–484 (2009) (ABS): evolved dynamic neural network controllers in which "self-assembly is initiated and regulated by perceptual cues". This is the *evolved (learned)* coupling controller of this line, for two robots — [DOI](https://doi.org/10.1162/artl.2009.ampatzis.013)
- Dorigo et al., "Swarmanoid: A Novel Concept for the Study of Heterogeneous Robotic Swarms," *IEEE Robotics & Automation Magazine* 20(4):60–71, Dec 2013, DOI 10.1109/MRA.2013.2252996 (META only; content not verified this session) — [DOI](https://doi.org/10.1109/mra.2013.2252996)

**Mergeable Nervous Systems — record (FULL, relevant sections)**
- Mathews, Christensen, O'Grady, Mondada, Dorigo, "Mergeable nervous systems for robots," *Nature Communications* 8:439 (2017), DOI 10.1038/s41467-017-00109-2 (plus an author-contribution correction, 8:1754) — [Nature Communications](https://www.nature.com/articles/s41467-017-00109-2)
- Merged robots get "a single centralized controller", can "split into separate bodies with independent controllers, and self-heal". The root unit becomes the "brain unit"; sensing is fused up the tree and the brain "decides what action to take". When a robot splits, "each root unit of the uncoupling body segments already has all the knowledge it needs to become the brain unit of the new independent robot" — [Nature Communications](https://www.nature.com/articles/s41467-017-00109-2)
- Merging/splitting is driven by designed behavioural rules (e.g., "we design behavioral rules for eight robotic units so that they self-assemble into an MNS robot with an Y-shape"; faults detected by heartbeat trigger detachment). Choosing morphologies autonomously is future work: "robots of the future will display a new type of adaptivity by autonomously choosing appropriate morphologies for the tasks and environments they encounter" — [Nature Communications](https://www.nature.com/articles/s41467-017-00109-2)

**SMORES-EP perception-driven reconfiguration — record (ABS)**
- Daudelin, Jing, Tosun, Yim, Kress-Gazit, Campbell, "An integrated system for perception-driven autonomy with modular robots," *Science Robotics* 3(23):eaat4983, Oct 2018, DOI 10.1126/scirobotics.aat4983; arXiv 1709.05435 — [arXiv](https://arxiv.org/abs/1709.05435)
- The robot "autonomously explores unknown environments, determines when and how to reconfigure, and manipulates objects", guided by "a high-level task specification". The design pairs "distributed mechanical elements with centralized perception, planning, and control". No learning is mentioned — [arXiv abstract](https://arxiv.org/abs/1709.05435)
- Companion: Tosun et al., "Perception-Informed Autonomous Environment Augmentation with Modular Robots," ICRA 2018, pp. 6818–6824 (META) — [DOI](https://doi.org/10.1109/icra.2018.8463155)

**Learned coupling / reconfiguration**
- Pathak, Lu, Darrell, Isola, Efros, "Learning to Control Self-Assembling Morphologies: A Study of Generalization via Modularity," NeurIPS 2019 (spotlight), arXiv 1902.05546 (ABS) — [arXiv](https://arxiv.org/abs/1902.05546). Primitive limb agents "may choose to link up to form collectives". A link-up action magnetically attaches a nearby limb, forming "a new single agent, which may further link". The policy architecture mirrors the morphology. The paper reports "better generalization … compared to static and monolithic baselines". Simulated only. Code: [github.com/pathak22/modular-assemblies](https://github.com/pathak22/modular-assemblies) (verified to exist, ~120 stars)
- Wu, Guo, Zhang, Sun, Zhang, Yu, "Learning to Self-Reconfigure for Freeform Modular Robots via Altruism Proximal Policy Optimization," IJCAI 2023, pp. 5494–5502, DOI 10.24963/ijcai.2023/610 (ABS); extended abstract at AAMAS 2023 pp. 2544–2546 — [IJCAI](https://ijcai.org/proceedings/2023/610); [AAMAS EA PDF](https://www.southampton.ac.uk/~eg/AAMAS2023/pdfs/p2544.pdf). Problem: the self-reconfiguration problem (reaching a target configuration) for freeform modules in a continuous motion space. Method: "a parallel distributed self-reconfiguration algorithm based on multi-agent reinforcement learning". Simulations show improved efficiency/congruence — [Crossref abstract](https://api.crossref.org/works?query.bibliographic=Learning+to+Self-Reconfigure+for+Freeform+Modular+Robots+via+Altruism+Proximal+Policy+Optimization). No code found (not searched exhaustively).

**Engineered composition/partition planners**
- Dutta, Dasgupta, Nelson, "Distributed configuration formation with modular robots using (sub)graph isomorphism-based approach," *Autonomous Robots* 43:837–857 (2019) (META) — [DOI](https://doi.org/10.1007/s10514-018-9759-9). Dutta's 2017 dissertation frames "partitioning of modules" as "a decision-making problem … where each module decides which partition or team of modules it should be in" (NP-complete), solved with centralised and distributed game-theoretic methods — [dissertation PDF](https://digitalcommons.unomaha.edu/context/studentwork/article/3919/viewcontent/Dutta__Ayan_2017__Diss_.pdf)
- Roehr, "Active Exploitation of Redundancies in Reconfigurable Multirobot Systems," *IEEE T-RO* 38:180–196 (2022) (META) — [DOI](https://doi.org/10.1109/tro.2021.3118284). Roehr 2018, "A Constraint-based Mission Planning Approach for Reconfigurable Multi-Robot Systems" (ABS), on planning that can "exploit this flexibility" of modular systems and "significantly intersects with operations research" — [DOI](https://doi.org/10.4114/intartif.vol21iss62pp25-39)

**Recent hardware (2023–2026) that couples on demand, without a learned team-level decision**
- LEGION (Sugihara, …, Moju Zhao, arXiv 2605.19431, 2026): in-flight self-assembly into a flying manipulator; "morphological switching between nimble individual flight and collective articulated manipulation" — [arXiv](https://arxiv.org/abs/2605.19431)
- MobiDock (arXiv 2510.27178; submitted to IROS 2026): two mobile manipulators dock into one bimanual platform; the docked configuration beats two separately cooperating robots on stability and task time; docking uses AprilTag vision and a screw lock — [arXiv](https://arxiv.org/abs/2510.27178)
- Meng et al., "Morphogenetic Assembly and Adaptive Control for Heterogeneous Modular Robots" (ICRA 2026, arXiv 2602.10561): a hierarchical search planner over module-handling sequences plus MPPI control; validates "module assembly, robot merging and splitting" — [arXiv](https://arxiv.org/abs/2602.10561)
- Wang et al. (arXiv 2308.03328): single-wheeled modules aggregate to cage and transport objects; optimisation-based wheel control — [arXiv](https://arxiv.org/abs/2308.03328)
- Targeted searches for 2022–2026 RL work in which robots *learn when to dock/merge/split at team level* found nothing beyond the items above — [search results incl. multi-robot MARL reviews](https://journals.sagepub.com/doi/10.1177/15741702251370050)

### Inferences
- **Butler & Fabricant 2008 / Butler & Hays 2015 is the closest engineered formulation to MASCOT:**
  - unknown environment;
  - distributed per-group decisions;
  - split for parallel exploration, merge for capability (size-dependent step height ≈ MASCOT's tier capability);
  - the same "best strategy depends on environment" finding;
  - a "limited" (no split/merge) behaviour that maps exactly onto MASCOT's "keep composition" rules.
  It *ignores merge time*, assumes *global communication*, and uses abstract blobs. MASCOT's additions are a calibrated coupling cost (about 18 s plus staging; reconfiguration about 150–200 s), radio of 1–3 m with knowledge carried physically, sensing that changes with composition (root camera only), heterogeneous fixed module roles (H/C/A), and *learning*.
  **Verdict: (a) must-include.** Implement the neutral, greedy and generous behaviours plus the RAS-2015 auction variant on MASCOT's fast simulator. Run two versions: "as published" (global radio) and "adapted" (MASCOT radio, coupling cost). Effort is about 2 days, which matches the project plan's estimate. Fairness: give it the same macro-actions and the same coupling primitives, and tune its thresholds (e.g., minimum group size q_l) on the dev set, as was done for MASCOT's rules.
- **O'Grady 2010's strategy (ii), "the system chooses when and if to self-assemble", is the provenance of MASCOT's existing "split, re-form when tier 3 is needed" rule (D3p/P2).** Verdict: (c) cite-only as the origin of the "assemble-on-demand" rule class. There is no need for a separate implementation because D3p already instantiates it; say so explicitly in the paper.
- **Pathak 2019** already has a *learned* decision to physically link, plus a modular policy; this pre-empts "first learned coupling decision". It operates at the low-level morphology/locomotion level with no exploration, team task or communication constraints. Verdict: (c) cite-only. MASCOT's existing "flat PPO with FORM as an ordinary action" baseline is effectively the Pathak-style "coupling as just another action" baseline at macro level; cite Pathak as its provenance.
- **MNS 2017** is the canonical precedent for "after merging only the root decides and senses for the body", exactly MASCOT's root-camera / wired-sharing effect. It also shows split robots *keep the knowledge* (each new root "already has all the knowledge it needs"), which is relevant to "knowledge carried physically". Verdict: (c) cite-only.
- **SMORES-EP (Daudelin 2018)** decides "when and how to reconfigure" from perception for *one* modular robot with a library and a centralised planner. Verdict: (c) cite-only. It shows that perception-driven reconfiguration is engineered prior art for a single body; MASCOT's contribution is the multi-team, decentralised, learned decision.
- **Wu 2023 IJCAI** concerns *how* to reach a given target shape. Verdict: (d) irrelevant as a baseline, or at most a cite in passing.
- **Dutta, Roehr**: (c) cite-only. They are composition/partition planners for known missions and show that "which team to join" is a recognised coalition-formation problem.
- **Recent hardware (LEGION, MobiDock, Morphogenetic Assembly)**: (c) cite to motivate the generality claim. These are other systems where a descriptor-generated composition decision could transfer, and none of them learns that decision.

### Gaps
- Butler & Hays 2015 full text is unread (auction details, communication assumptions, whether merge time is modelled); only the abstract snippet was seen.
- Swarmanoid and Groß 2006 content not verified this session (metadata only).
- The O'Grady 2010 abstract was seen only as a search snippet; the exact decision mechanism (timeout-based? failure-triggered?) is unverified.
- Searches for learned team-level composition decisions in 2022–2026 returned nothing. That is absence of evidence from a limited number of queries, not proof that none exists.

---

## Q3. Marsupial / carrier–passenger deployment and recovery (Lee–Best–Hollinger, Mondal RSS 2025, DARPA SubT teams, learned deployment)

### Takeaway
Deployment decisions are formalised as **when/where to release a passenger** (one-way). Optimal stopping and stochastic assignment do this for a single carrier (Lee, Best, Hollinger, ICRA 2021); centralised MCTS with SSAP rollouts handles several carriers (MRS 2021). In SubT practice the decision was engineered (information-gain graph search; ANYmal + drone) or **made by a human supervisor** (CSIRO). "Mondal RSS 2025" exists but is a *learned* UAV–UGV recharging-rendezvous router over *known* task points. Coupling there is a recharge rendezvous, the policy is one centralised constructive decoder (despite the paper calling it "decentralized"), and baselines are OR-Tools metaheuristics. No marsupial work found learns deploy-and-recover decisions under exploration with knowledge carried by contact.

### Cited Findings
- **Lee, Best, Hollinger, "Optimal Sequential Stochastic Deployment of Multiple Passenger Robots," ICRA 2021, pp. 8934–8940, DOI 10.1109/ICRA48506.2021.9561059, arXiv 2110.10236 (ABS):**
  - Carrier (ground) plus passengers (e.g., short-duration aerial robots).
  - Formulated as a sequential stochastic assignment problem using a prior over features of interest. A recurrence gives "observation thresholds that are used to decide when to deploy passenger robots", computed in O(NR).
  - Evaluated on DARPA SubT data.
  - Beats "the classic secretary approach and baseline partitioning methods" and is "comparable to an offline oracle".
  — [arXiv](https://arxiv.org/abs/2110.10236)
- **Lee, Best, Hollinger, "Stochastic Assignment for Deploying Multiple Marsupial Robots," MRS 2021, pp. 75–82, DOI 10.1109/MRS50823.2021.9620693, arXiv 2110.10237 (ABS):**
  - Plans "the deployment times and locations of the carrier robots" under "uncertain future observations and rewards".
  - Uses a "centralized heuristic search algorithm … Monte Carlo Tree Search with a dynamic programming-based solution to the Sequential Stochastic Assignment Problem as a rollout action-selection policy".
  - Evaluated on procedurally generated data and the SubT Urban Circuit, with substantial exploration gains over alternatives.
  — [arXiv](https://arxiv.org/abs/2110.10237)
- **Mondal et al., RSS 2025 — identity verified:** "How to Coordinate UAVs and UGVs for Efficient Mission Planning? Optimizing Energy-Constrained Cooperative Routing with a DRL Framework," *Robotics: Science and Systems XXI* (2025), paper p101. The RSS listing gives Mohammad Safwan Mondal, Subramanian Ramasamy, Pranav Bhounsule — [RSS proceedings](https://www.roboticsproceedings.org/rss21/p101.html); [RSS 2025 paper list](https://roboticsconference.org/2025/program/papers/). The arXiv version 2504.21111 lists six authors (adds Luca Russo, James D. Humann, James M. Dotterweich; UIC + DEVCOM ARL) — [arXiv](https://arxiv.org/abs/2504.21111). The author lists differ between venues; cite the RSS version.
- **Mondal et al. — content (FULL, arXiv text):**
  - UGVs act "as mobile recharging stations" on a road network, and "UAVs can only land on UGVs" to recharge.
  - The aim is to "visit a set of task points in minimal time"; the task points are generated per instance and known to the planner.
  - Encoder–decoder transformer (3 attention layers, 8 heads) trained with REINFORCE and a rollout baseline, with a "one-agent-per-sortie agent selection strategy" that the paper calls a "decentralized framework".
  - Baselines: a bi-level heuristic using OR-Tools CP-SAT for an E-VRPTW with Guided Local Search / Tabu / Simulated Annealing, plus a DRL baseline using Fan et al.'s agent-selection scheme ("DRL(MF)").
  - Results: up to 9 % reduction in mission time; 1.5–10× faster than the heuristics.
  - Team sizes up to 4 UAV / 2 UGV (trained), "maximum of six UAVs and four UGVs" overall.
  - Stated limitations: a fixed road network and "a greedy strategy for assigning UAVs to UGVs for recharging".
  - Website: sites.google.com/view/muavugvdrl.
  — [arXiv 2504.21111 PDF](https://arxiv.org/pdf/2504.21111)
- **De Petris et al., "Marsupial Walking-and-Flying Robotic Deployment for Collaborative Exploration of Unknown Environments," SSRR 2022, pp. 188–194, arXiv 2205.05477 (ABS):** ANYmal carries a drone; "a tailored graph search onboard the legged robot allows it to identify where and when the ferried aerial platform should be deployed"; the robots share LiDAR maps — [arXiv](https://arxiv.org/abs/2205.05477)
- **Zacharia, Dharmadhikari, Alexis, "Collaborative Exploration with a Marsupial Ground-Aerial Robot Team through Task-Driven Map Compression," IEEE RA-L (accepted), arXiv 2509.07655 (ABS):** deploys the aerial robot "in areas where its expected gain significantly exceeds that of the ground robot"; uses bandwidth-efficient map compression under limited communication — [arXiv](https://arxiv.org/abs/2509.07655)
- **CSIRO Data61 (Hudson et al., arXiv 2104.09053; Field Robotics 2022) (FULL, relevant passages):** "In the Urban and Cave circuits the UAVs were mounted on the large tracked platforms, and launched in the field … enabled the UAV to be carried through narrow openings and conserved battery life". The human supervisor's role includes "deciding when to launch the UAV". Tracked UGVs also dropped mesh-network nodes — [arXiv](https://arxiv.org/abs/2104.09053)
- **CERBERUS (Tranzatto et al., arXiv 2201.07067):** ANYmal robots ferry and deploy communication breadcrumbs; the paper plans to share maps "to facilitate the launching of aerial robots from ground robots deeper into the circuit" — [arXiv](https://arxiv.org/abs/2201.07067)
- **CoSTAR NeBula (Agha et al., arXiv 2103.11470):** communication nodes are "carried by mobile robots and deployed"; the overview did not show a marsupial aerial deployment in a keyword scan — [arXiv](https://arxiv.org/abs/2103.11470)
- **Classic:** Murphy et al., "Marsupial-like mobile robot societies," *Agents '99*, pp. 364–365, DOI 10.1145/301136.301236 (META) — [DOI](https://doi.org/10.1145/301136.301236)
- **Control of separation (not a decision paper):** Hu et al., "Equilibrium-Driven Smooth Separation and Navigation of Marsupial Robotic Systems," arXiv 2506.13198 — [arXiv](https://arxiv.org/abs/2506.13198)

### Inferences
- **Lee–Best–Hollinger SSAP:** the cleanest *principled engineered* rule for "when to release a sub-unit". It maps naturally onto MASCOT's decision of when the docked train should release a scout (H-A + C, or singles) as features are observed. It needs a prior over box positions and observation values, which MASCOT's layout generator can supply.
  **Verdict: (b) good optional baseline.** Effort is about 1–2 days on the fast simulator (threshold recurrence O(NR)).
  Fairness: SSAP is one-way (deploy, never re-dock) and assumes a known feature prior, while MASCOT also merges. Either restrict the comparison to the "first split" decision, or pair SSAP-for-split with MASCOT's existing re-form rule. Report both.
- **Information-gain deployment rules (De Petris 2022; Zacharia 2025)** give a second cheap engineered rule: "split when the expected exploration gain of the split team exceeds the docked team's gain by a margin". **Verdict: (b) optional.** It is a more defensible hand-designed competitor to the learned head than fixed timing rules. Effort is about 1 day if the fast simulator exposes a frontier-gain estimate. Fairness: tune the margin on dev layouts.
- **Mondal RSS 2025:** a *learned* coupling-related policy (when and where to rendezvous to recharge), but with known task points and a single centralised constructive policy. The "decentralized" label refers to selecting one agent per sortie, not to decentralised execution under limited communication. No exploration, no capability change of the team. **Verdict: (c) cite-only.** It is the closest *learned heterogeneous rendezvous* work and must be differentiated (known demand, central decoder, no merge-for-capability). As a baseline it could at most serve as a full-information learned router, which is high effort (a transformer constructive policy for MASCOT's tiered boxes) for little added insight over the existing perfect-information bound.
- **SubT teams:** (c) cite as field evidence that deployment timing was left to engineered planners or to humans (CSIRO: the supervisor decides when to launch). This is useful motivation for a learned, onboard composition decision.
- **Gap that MASCOT fills:** none of the marsupial works found models *recovery/re-docking* as a decision, *capability-gated* carrying, or *knowledge moved only by contact*.

### Gaps
- Full texts of the Lee–Best–Hollinger papers were not read. Whether recovery or re-docking is modelled, and whether communication is limited, is unknown beyond the abstracts.
- Mondal's communication assumptions are not stated in the parts read. Code availability beyond the project website is unknown.
- No paper was found that *learns* marsupial deploy/recover decisions under exploration. The search was limited to a few queries.
- CoSTAR's marsupial use (if any) was not confirmed.

---

## Q4. Operations-research analogues with en-route coupling (truck-and-drone, modular vehicles that dock/split, platoon split/merge) — usable as full-information bounds or same-abstraction planners?

### Takeaway
OR has rigorous, solver-backed formulations of **en-route coupling** with *known demand and centralised planning*:
- FSTSP / TSP-D for truck–drone launch and recovery.
- The Modular Vehicle Routing Problem (MVRP) for vehicles that "dock and split during a trip".
- Platoon formation.

There are learned solvers (Bogyrbayeva 2023 for TSP-D; Mondal 2025 for UAV–UGV; ATDrive for platoons), but all assume known tasks. They are not competitors to MASCOT's decentralised exploration problem. An MVRP-style MILP/Tabu solved on MASCOT's *known* layouts (with composition-dependent tier capability and calibrated coupling times) would be a stronger **full-information bound / same-abstraction oracle planner** than MASCOT's current "known=True" run of its own policy.

### Cited Findings
- **Murray & Chu, FSTSP:** C. C. Murray, A. G. Chu, "The flying sidekick traveling salesman problem: Optimization of drone-assisted parcel delivery," *Transportation Research Part C* 54:86–109 (May 2015), DOI 10.1016/j.trc.2015.03.005 (META; DOI verified on Crossref) — [DOI](https://doi.org/10.1016/j.trc.2015.03.005). Extension: Murray & Raj, "The multiple flying sidekicks traveling salesman problem: Parcel delivery with multiple drones," TR-C 110:368–398 (2020) — [DOI](https://doi.org/10.1016/j.trc.2019.11.003)
- **Agatz, Bouman, Schmidt, "Optimization Approaches for the Traveling Salesman Problem with Drone,"** *Transportation Science* 52:965–981 (2018), DOI 10.1287/trsc.2017.0791 (ABS via the SSRN preprint): "a truck collaborates with a drone to make deliveries"; MIP model plus "fast route first-cluster second" heuristics — [DOI](https://doi.org/10.1287/trsc.2017.0791); [SSRN](https://doi.org/10.2139/ssrn.2639672)
- **Bogyrbayeva, Yoon, Ko, Lim, Yun, Kwon, "A deep reinforcement learning approach for solving the Traveling Salesman Problem with Drone,"** *TR-C* 148:103981 (2023), DOI 10.1016/j.trc.2022.103981, arXiv 2112.12545 (ABS):
  - In TSP-D "the two vehicles are moving in tandem and may need to wait at a node for the other vehicle to join".
  - A stateless attention decoder "fails to make such coordination". A hybrid attention encoder + LSTM decoder improves on the purely attention-based model and "demonstrates comparable results as the operations research baseline methods".
  — [Semantic Scholar API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1016/j.trc.2022.103981); [DOI](https://doi.org/10.1016/j.trc.2022.103981). Code: not located. The first author's GitHub has an "attention-learn-to-route" fork but no TSP-D repository was confirmed — [github.com/aigerimb](https://github.com/aigerimb?tab=repositories)
- **Yang & Fan, "Optimization of Multi-Agent Flying Sidekick Traveling Salesman Problem Over Road Networks"** (SSRN 2024): MILP plus a three-phase heuristic for several trucks, each with several drones — [SSRN DOI](https://doi.org/10.2139/ssrn.4931448)
- **Yan et al., "Continuous Spatiotemporal Truck-Drone Traveling Salesman Problem with En-route Interaction and Recharging: A Multi-Agent Deep Reinforcement Learning Approach"** (SSRN preprint 2026): truck–drone interaction en route rather than at predefined nodes, solved with MADRL (ABS) — [SSRN DOI](https://doi.org/10.2139/ssrn.6254081)
- **Zhou, Li, Ma, Long, Li, "Modular vehicle routing problem: Applications in logistics,"** *Transportation Research Part E* 197:104022 (May 2025), DOI 10.1016/j.tre.2025.104022, arXiv 2409.01518 (ABS; title/venue verified):
  - Modular vehicles "dock and split during a trip"; "MVs can either serve customers independently or dock with other MVs to form a platoon, thereby reducing the average cost per unit".
  - Capacitated MVRP and MVRP with time windows, solved by MILP (commercial solver) and Tabu Search over a Gantt-chart representation.
  - TS "successfully identifies nearly all optimal" solutions in the reported experiments.
  — [arXiv](https://arxiv.org/abs/2409.01518); [Semantic Scholar](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1016/j.tre.2025.104022)
- **Hatzenbühler, Jenelius, Gidófalvi, Cats, "Modular Vehicle Routing for Combined Passenger and Freight Transport"** (arXiv 2209.01461): platoons of connectable modules serving mixed demand; pickup-and-delivery model solved by CPLEX and ALNS — [arXiv](https://arxiv.org/abs/2209.01461)
- **Platoon split/merge with learning:**
  - ATDrive (Yang, Li, Fang, Cui, Hu, Zhao, *TR-E* 198, 2025): QMIX-based CTDE MARL for truck platoons with "adaptive leadership roles" and a "flexible formation" — 16.76 % less energy than IDM-MOBIL and 39 % fewer collisions than representative formations (ABS) — [RePEc/IDEAS](https://ideas.repec.org/a/eee/transe/v198y2025ics1366554525001504.html)
  - Elbert, Roeper, Rammensee, "Decentralized coordination of platoons – A conceptual approach using deep reinforcement learning," *Transportation Research Procedia* 82:734–748 (2025) (META) — [TRID](https://trid.trb.org/View/2493196)
  - Coalition-game / RL dual-layer platoon reorganisation frameworks also exist (search results only, not verified) — [search-result source list incl. arXiv 2506.16311](https://arxiv.org/html/2506.16311v1)

### Inferences
- **Can they serve as bounds?** Yes, for the *known-layout* relaxation.
  - MASCOT's MuJoCo/fast-sim "known=True" bound is currently its own policy given perfect information (−25…−28 % at 6–7.5 m, per the project's notes).
  - An **MVRP-style optimiser** (MILP for small instances, Tabu/ALNS for 10–15 boxes) over the known layout gives an *optimising* full-information bound on composition and routing. Its decision variables are which modules travel coupled on which legs, with tier-capability constraints per composition (H-C-A: tiers 1–3; H-A: tiers 1–2; singles: none) and coupling/decoupling time costs (≈18 s plus staging).
  - **Verdict: (b) good optional**, high value for the paper's "how far from optimal" question. Effort: medium-high (about 3–5 days for a MILP/Tabu with tower-room geometry simplified).
  - Fairness: it is a bound, not a competitor. It ignores exploration, radio limits and stochastic coupling failures, and needs the tower's capacity and room constraints simplified, so label it as such.
- **Same-abstraction planner baseline?** Only as an *oracle replanning* baseline (re-solve the MVRP over currently known boxes every time knowledge changes, centrally, with free communication). That is a meaningful "centralised omniscient-communication planner" comparator, but it changes two variables at once (central planning and global communication). Report it alongside the unlimited-radio ablation MASCOT already has.
- **TSP-D/FSTSP/Mondal:** launch–recover synchronisation (wait for the partner to rejoin) is the closest OR analogue of MASCOT's rendezvous-to-merge. Verdict: (c) cite-only, to position the "decision to couple en route" as known-demand OR versus MASCOT's unknown-demand, decentralised setting. Bogyrbayeva's finding that stateless decoders fail at coordination and need a recurrent state is a useful related observation for MASCOT's head design (cite).
- **Platoon RL (ATDrive, Elbert):** (c)/(d). These are split/merge decisions for fuel and traffic, with no capability gating and no exploration. Cite only in a sentence on "learned split/merge in vehicle fleets".

### Gaps
- Full texts of the MVRP paper and TSP-D DRL were not read; their exact instance sizes and solve times were not extracted.
- The platoon coalitional-game and RL frameworks were seen only in search results.
- No OR work was found that couples *exploration (unknown demand)* with *en-route coupling decisions*. The dynamic-scenario case study in Mondal 2025 (dynamically appearing task points) is the nearest, and it is still centralised.

---

## Q5. Cross-cutting record: is the coupling decision learned / decentralised / under partial observability / with comm limits? Baselines they used, code, and the verdict per work

### Takeaway
No single prior work combines all four properties MASCOT claims for its composition decision: learned, decentralised, under exploration/partial observability, and with knowledge carried physically or radio limited.
- Engineered work covers decentralised split/merge under exploration (Butler, global communication; O'Grady, local).
- Learned work covers coupling as an action (Pathak; probably IM-RMARL/DMADDPG; Mondal), but with known goals, full observability, or low-level control.

Must-include baselines: **Butler-style reconfigurable-team behaviours + auction** (engineered, closest problem). Strongly recommended optional: **SSAP deployment thresholds**, an **information-gain split rule**, and an **MVRP-style full-information optimiser**. Everything else is cite-only.

### Cited Findings
(One row per work; sources are as cited in Q1–Q4. L = coupling decision learned; D = decentralised execution; PO = partial observability / exploration; C = communication limits modelled.)

| Work | Verif. | L | D | PO | C | Baselines they used | Code |
|---|---|---|---|---|---|---|---|
| IM-RMARL, Zhao et al., *Mechatronics* 101:103206 (2024) | SNIP | unclear (MARL handles split/reorganisation; decision variable not stated) | MADDPG CTDE (actors decentralised) | not mentioned | not mentioned | unknown | none found |
| DMADDPG, Lu/Wu/Zhao/Li, ICRA 2024 pp.10574–80 | ABS | unclear (assembly "for changes in task or environment") | MADDPG CTDE | navigation with obstacles; no exploration mentioned | not mentioned | unknown (refs: VDN, MADDPG, QMIX) | none found |
| Butler & Fabricant, DARS 2008 | FULL | no (reactive rules) | yes (per blob) | yes (unknown terrain, local sensing) | no (global wireless) | own variants: generous / greedy / neutral / limited | none |
| Butler & Hays, RAS 68 (2015) | SNIP | no (behaviour-based + auction) | yes | exploration + sensor placement | unknown | unknown | none found |
| O'Grady et al., AuRo 28 (2010) | SNIP | no | yes (swarm) | task configuration unknown in advance | local | strategies compared against each other | none found |
| Ampatzis et al., Artif. Life 15 (2009) | ABS | evolved (2 robots) | yes | perceptual cues | none | — | none found |
| MNS, Nat. Commun. 8:439 (2017) | FULL | no (behavioural rules) | merged body centralised (brain unit) | — | Wi-Fi within body | — | data-availability statement only |
| Daudelin et al., Sci. Robot. (2018) | ABS | no (task spec + planner) | centralised | yes (unknown environment) | n/a (one robot) | — | not checked |
| Pathak et al., NeurIPS 2019 | ABS | yes (link-up action) | modular message-passing policy | no (locomotion) | no | static and monolithic agents | [pathak22/modular-assemblies](https://github.com/pathak22/modular-assemblies) |
| Wu et al., IJCAI 2023 | ABS | learns *how* to reconfigure (target given) | distributed MARL | — | — | not extracted | none found |
| Lee/Best/Hollinger, ICRA 2021 | ABS | no (optimal SSAP thresholds) | single carrier | stochastic observations | not stated | secretary, partitioning, offline oracle | not checked |
| Lee/Best/Hollinger, MRS 2021 | ABS | no (MCTS + SSAP) | centralised | stochastic | not stated | "alternative algorithms" | not checked |
| Mondal et al., RSS 2025 | FULL (arXiv) | yes (rendezvous in a constructive policy) | central decoder ("one-agent-per-sortie") | known task points | not stated | OR-Tools CP-SAT + GLS/TS/SA; DRL(MF) | project site only |
| De Petris et al., SSRR 2022 | ABS | no (graph search) | onboard legged robot | yes | map sharing | not extracted | not checked |
| Zacharia et al., RA-L 2025 | ABS | no (gain comparison) | yes | yes | bandwidth-limited (compression) | not extracted | not checked |
| CSIRO SubT (Hudson et al.) | FULL (passages) | no (human decides UAV launch) | MRTA consensus | yes | mesh + drop nodes | — | — |
| Murray & Chu 2015; Agatz 2018 | META/ABS | no (MILP/heuristics) | centralised | known | n/a | MILP vs heuristics | — |
| Bogyrbayeva et al., TR-C 2023 | ABS | yes (learned router) | centralised | known | n/a | OR baselines; attention-only model | not located |
| MVRP, Zhou et al., TR-E 2025 | ABS | no (MILP + Tabu) | centralised | known | n/a | MILP optimum | not checked |
| ATDrive, TR-E 198 (2025) | ABS | yes (QMIX formation roles) | CTDE | partial perception | not stated | IDM-MOBIL, multi-agent imitation learning | not checked |

### Inferences
**Verdicts (a = must-include baseline, b = good optional baseline, c = cite-only, d = irrelevant), with adaptation effort and fairness notes:**
- **(a) Butler & Fabricant 2008 + Butler & Hays 2015 (reconfigurable teams: reactive behaviours + auction).**
  - Why: the same problem class (decentralised split for parallel exploration / merge for capability in unknown terrain). It is the "closest non-learning prior work" the project already named.
  - Effort: about 2 days on the fast simulator.
  - Fairness:
    1. Run "as published" (global communication, merge time ignored) and "adapted" (MASCOT radio 1–3 m, calibrated coupling cost).
    2. Same macro-actions and primitives as the learned head.
    3. Tune their few parameters (minimum group size, behaviour choice) on dev layouts.
    4. Their "limited" behaviour equals MASCOT's keep-composition rules, which already exist, so reuse them.
- **(b) Lee–Best–Hollinger SSAP deployment thresholds.** A principled "when to release" rule. Effort 1–2 days. Fairness: one-way only; pair with the existing re-form rule; give it the true layout prior.
- **(b) Information-gain split rule (De Petris 2022 / Zacharia 2025 style).** Effort about 1 day. Fairness: tune the margin on dev.
- **(b) MVRP-style full-information optimiser (Zhou et al. 2025 formulation + MASCOT capability constraints).** A bound, not a competitor. Effort 3–5 days. Fairness: label as an omniscient central bound and keep the tower geometry consistent.
- **(c, must cite and differentiate) IM-RMARL, DMADDPG.** Upgrade to (b) only if the full text shows a learned split/merge action. They pre-empt "first MARL for split/rejoin physically coupled robots".
- **(c, must cite) Pathak 2019** (learned link-up action, the provenance of the "FORM as ordinary action" flat baseline); **O'Grady 2010 / AAMAS 2010** (autonomous "when and if to self-assemble", the provenance of the D3p rule class); **MNS 2017** (root-only sensing and control after merging; knowledge kept on split); **Daudelin 2018** (perception-driven reconfiguration, single robot); **Mondal 2025** (learned UAV–UGV rendezvous, known demand); **Bogyrbayeva 2023, Murray & Chu 2015, Agatz 2018** (en-route coupling in OR); **CSIRO/CERBERUS SubT** (human or engineered deployment decisions in the field).
- **(c, low priority) Dutta 2019, Roehr 2022, Ampatzis 2009, Swarmanoid 2013, Groß 2006, Murphy 1999, LEGION/MobiDock/Morphogenetic Assembly, ATDrive/Elbert.**
- **(d) Wu 2023 IJCAI** as a baseline (shape reconfiguration to a given target).

**Claim hygiene for the paper (derived from the above):**
- Do NOT claim:
  - "first to let robots decide when to physically couple" (O'Grady 2010; Butler 2008; SMORES-EP 2018);
  - "first learned coupling decision" (Pathak 2019; likely IM-RMARL/DMADDPG; Mondal 2025 for rendezvous);
  - "first split/merge for multi-robot exploration" (Butler 2008).
- A defensible claim is the conjunction: a *learned*, *decentralised*, *asynchronous macro-level* composition decision (when and into what to split or merge) in which coupling jointly changes capability, sensing, communication and the number of decision-makers. It is made under *exploration with knowledge moved only by contact or short-range radio*, and generated from a *system descriptor*.
- Evidence still needed: (i) it beats the Butler-style engineered baselines adapted to the same communication model; (ii) it is not explained by the full-information bound alone. The project's own result that a fixed "split at start, keep composition" rule matches the head in the one-set case mirrors Butler's observation that, from a single starting group, early splits capture most of the benefit. So the learned head's value must be shown where Butler/fixed rules fail: two sets with asymmetric roles, larger N, tier-3-heavy layouts.

### Gaps
- Baselines and metrics of IM-RMARL/DMADDPG, Butler & Hays 2015, Lee–Best–Hollinger and MVRP were not fully extracted (paywalls or abstract-only access).
- Code availability was not checked for several works (Daudelin, Lee–Best–Hollinger, De Petris, MVRP, ATDrive). The GitHub API rate limit was hit during checking.
- Whether any 2025–2026 work (beyond those found) learns *team composition with physical docking under limited communication* cannot be ruled out from this search budget. A follow-up citation crawl from Pathak 2019 and Butler & Hays 2015 (forward citations) is the most efficient next check.
