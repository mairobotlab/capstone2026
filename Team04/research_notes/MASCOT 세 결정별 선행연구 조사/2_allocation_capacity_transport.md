# Strand 2: multi-robot task allocation and transport decisions with carrying capacity

Survey date 2026-11-14. Scope: MASCOT decision (2) only, i.e. which boxes a carrier takes, in what order, and when it delivers, with a bay of limited length (several small boxes or one large box), tasks discovered during the mission, range-limited communication, decentralised claims. Exploration, team/coalition formation, combined-decision works and the learning-method lineage belong to other strands and get one line each.

Verification legend. VERIFIED = title, authors, venue, year and pages copied from Crossref (api.crossref.org/works/DOI), the arXiv abstract page or API, or the publisher/proceedings page in this session. UNVERIFIED = the source could not be opened; what is missing is stated. Read levels: FT (method and experiment sections read from the PDF or HTML in this session), AB (abstract only), MD (metadata only).

## 1 Summary in ten lines

1. 54 works recorded (section 3). Every citation was checked against Crossref, the arXiv abstract page or API, or the proceedings page in this session; the only gaps are missing page numbers (RSS 2005, ICLR 2019, NeurIPS 2018, AAAI 2026, AAMAS 2026, Infotech 2011), the editors of Toth & Vigo, and the proceedings entries of two arXiv papers whose comments name a venue (Rossano et al., IROS 2026; Lin et al., SSRR 2026). Preprints are marked as such. Method and experiment sections were read for 15 works; the rest are abstract or metadata level, said per record.
2. Standard citations. Vocabulary ST/MT, SR/MR, IA/TA is Gerkey & Matarić 2004 (definitions read). iTax is Korsah et al. 2013 (abstract only; its classes were not read). Auctions: Gerkey & Matarić 2002 (MURDOCH, hardware), Lagoudakis et al. RSS 2005 (SSI with bounds), Dias et al. 2006 (survey). Decentralised consensus: CBBA (Choi et al. 2009) and ACBBA (2011). Dynamic routing: Bullo et al. 2011. OR roots: Dantzig & Ramser 1959, Savelsbergh & Sol 1995, Berbeglia et al. 2010, Pillac et al. 2013.
3. In Gerkey & Matarić's terms a MASCOT carrier holding several boxes is a multi-task (MT) robot, a class they call "uncommon" because mobile robots "can rarely execute more than one task at a time". In robotics the capacity line is capacitated multi-agent pickup and delivery: Chen et al. RA-L 2021 (C items per robot, central), Farinelli et al. AAMAS 2020 and Contini & Farinelli RAS 2021 (multi-item trips, token), Çilden & Polat KBS 2025 (lifelong, several items per agent).
4. Who decides when a carrier stops collecting and delivers. Fixed rules in engineered systems (return when payload is empty or range is low: Ghassemi et al. 2019 precursor of RAS 2022; Paul et al. ICRA 2023 problem statement). Online planning in Claes et al. AAMAS 2017 (each robot runs MCTS with a CLEAR LOAD action and a pick-up limit). Learned in neural routing, where the depot is an action (Nazari et al. NeurIPS 2018, including a stochastic VRP where customers arrive and the policy chooses refills; Kool et al. ICLR 2019). Learning this timing is therefore not new in itself.
5. MASCOT's rule model for decision (2), greedy nearest neighbour with capacity and claims, is the recognised baseline of this literature: token passing assigns "the one with the smallest h-value ... to the pickup location" and removes it from the shared task set (Ma et al. 2017), and Çilden & Polat 2025 name "the nearest pickup location" as the contemporary method and beat it with engineered waypoint-aware rules. A reviewer may ask why MASCOT's learned decision is not also compared with such a stronger engineered rule.
6. Learned allocation: CapAM (ICRA 2022; "work capacity" is a work rate, full observability, broadcast), Paul et al. ICRA 2023 (payload capacity, decentralised, range-limited exchange, known tasks), HetMRTA (RA-L 2025; global broadcast, known tasks), DISPATCH (preprint; tasks discovered within a sensing radius, multi-hop relay within a communication radius, one task per agent), MAPT (AAAI 2026; volume capacity, requests revealed online, central), IAOM (RA-L 2026; "unknown and evolving task demands", abstract only).
7. Online allocation in OR, MAPD and DVR treats arrivals as exogenous (Bullo et al. 2011 "generated over time by an exogenous process"; MAPD adds tasks each timestep). Only DISPATCH, Dadvar et al. 2021 and Bramblett et al. 2022 make tasks appear through the robots' own sensing, and none of them models a load.
8. Limited communication: CBBA-family methods resolve conflicts by consensus over a network; Otte et al. 2020 analyse auctions over lossy links; a 2026 benchmark (Lott & Honary, preprint) shows several consensus allocators losing viability as links degrade. Claes et al. 2017 have no inter-robot messages but give every robot the global state; Lerman et al. 2006 allocate from local observation alone. No allocator found moves claims only by contact or docking.
9. Threat to the protected sentence from this strand: none found. Nearest: Paul et al. 2023 (learned, capacity, range-limited communication, but known tasks and fixed bodies), DISPATCH (learned, discovery, range-limited communication, but one task per agent and no load), IAOM (needs its full text). Wording to avoid: "first to learn which items a carrier takes and when it delivers".
10. Earlier-note issues (section 4): two different "ScheduleNet" models exist; Bono et al. T-ITS 2021 is now verified; CapAM's "capacity" is not a payload; the CBBA 50 % bound came from a secondary source; Otte et al., the capacitated MAPD line, Claes et al. and the neural CVRP line were missing. Full texts still needed: Korsah et al. (iTax classes), IAOM, Otte et al. 2020, Wei et al. 2016, Nanjanath & Gini 2010.

## 2 Table of the most important works

Abbreviations: ✓ = VERIFIED in this session (source in the record); FT/AB/MD as in the legend; n.s. = not stated in what was read; Eng = engineered. Threat is to the protected sentence.

| Work | Verification | Read | Decides | Learned or engineered | Tasks | Communication | Execution | Capacity | Team | Evidence | Difference from MASCOT | Threat |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Gerkey & Matarić, IJRR 23(9) 2004 | ✓ Crossref | FT (taxonomy) | Taxonomy ST/MT, SR/MR, IA/TA | n/a | Example ST-MR-TA with packages "known in advance" | n/a | n/a | MT = several tasks at once, "uncommon" | n/a | Theory | Vocabulary only | None |
| Korsah, Stentz, Dias, IJRR 32(12) 2013 | ✓ Crossref | AB | Taxonomy iTax (interrelated utilities, constraints) | n/a | n/a | n/a | n/a | n.s. | n/a | Theory | Classes not read | None |
| Gerkey & Matarić, T-RA 18(5) 2002 | ✓ Crossref | AB | Auction allocation (MURDOCH) | Eng | Dynamic | Publish/subscribe | Decentralised | n.s. | n.s. | Hardware | One task per auction, networked | None |
| Lagoudakis et al., RSS 2005 | ✓ Crossref + PDF | FT | Targets to robots and visit order (SSI) | Eng | Known | Bids | Decentralised bidding | None | Homogeneous | Theory | Known targets, no loads | None |
| Choi, Brunet, How, T-RO 25(4) 2009 (CBBA) | ✓ Crossref | AB | Task bundles, consensus on winners | Eng | n.s. | Local, consensus | Decentralised | n.s. | Fleet | Numerical | Conflicts resolved over a network | None |
| Ma, Li, Kumar, Koenig, AAMAS 2017 (MAPD) | ✓ Crossref + arXiv | FT | Nearest-pickup self-assignment, claim by removal | Eng | Exogenous stream | Shared token | Token order | One task at a time | Homogeneous, 50 agents | Simulation | Shared memory, capacity 1 | None |
| Chen et al., RA-L 6(3) 2021 (capacitated MAPD) | ✓ Crossref + arXiv | FT | Assignment and pickup/delivery order | Eng (MCA, RMCA, LNS) | Released over time | n.s. | Centralised | C tasks per robot | Homogeneous | Simulation | Central, unit items | None |
| Farinelli et al., AAMAS 2020; Contini & Farinelli, RAS 146 2021 | ✓ Crossref | FT (EA); MD | Items batched into trips, trips assigned greedily | Eng | Given items | Token | Central batching, token assignment | C per robot | Homogeneous | Simulation | Batches formed centrally | None |
| Çilden & Polat, KBS 329 2025 | ✓ Crossref | AB | Next task for a capacitated agent (TPMC) | Eng | Lifelong | Token (implied) | n.s. | Several items per agent | n.s. | Simulation | Nearest pickup is their baseline | None |
| Claes et al., AAMAS 2017 | ✓ Crossref + PDF | FT | Pick, move, clear load at depot | Eng (MCTS) | Exogenous, known rate | Global state, no direct messages | Decentralised | Limited pick-ups before return | Homogeneous | Simulation (ROS) | Global state, unit items | Low |
| Ghassemi & Chowdhury, RAS 147 2022 (+MRS 2019) | ✓ Crossref + arXiv | MD; FT precursor | Next task by bipartite matching | Eng | New tasks appear | Perfect (stated limitation) | Decentralised, asynchronous | Payload Q per tour, rule-based return | Homogeneous UAVs, up to 100 | Simulation | Threshold return | None |
| Nazari et al., NeurIPS 2018 | ✓ Proceedings | FT | Next node including depot | Learned | Known; stochastic variant with arrivals | n/a | Single vehicle | Load, refill at depot | One vehicle | Simulation | One vehicle, no exploration | Low |
| Kool, van Hoof, Welling, ICLR 2019 | ✓ arXiv + PDF | FT | Next node including depot | Learned | Known | n/a | Centralised | Capacity D | Identical vehicles | Simulation | Offline | Low |
| Zou et al., AAAI 2026 (MAPT) | ✓ Crossref + arXiv | FT (problem) | Joint vehicle-request assignment | Learned | Revealed at appearance time | n/a | Centralised | Volume per request | Multi-vehicle | Simulation | Central scheduler | Low |
| Paul, Ghassemi, Chowdhury, ICRA 2022 (CapAM) | ✓ Crossref + arXiv | FT | Next task per robot | Learned | Known (full observability) | Broadcast | Decentralised, asynchronous | Work rate only | Mildly heterogeneous, 2-7 | Simulation | Known tasks, no loads | None |
| Paul et al., ICRA 2023 (MRTA-CT) | ✓ Crossref + arXiv | FT | Next task or depot | Learned (PPO) | Known | Range-limited exchange | Decentralised, asynchronous | C_max kits, stated return conditions | Homogeneous, up to 121 | Simulation | Known tasks, fixed bodies | Medium (narrow claim) |
| Dai et al., RA-L 10(3) 2025 (HetMRTA) | ✓ Crossref + PDF | FT | Next task, hence coalition | Learned | Known | Global broadcast | Decentralised, asynchronous | None | Heterogeneous, up to 150 | Simulation | Known tasks | Low here |
| Liu et al., arXiv 2511.17915 (DISPATCH), preprint | ✓ arXiv | FT | One task per agent | Learned (EG-MARL) | Discovered within sensing radius | Radius, multi-hop relay | Decentralised | None | Heterogeneous preferences, N ≤ 15 | Simulation, Webots | No loads | Medium (general), low (sentence) |
| Long & Liang, RA-L 11(8) 2026 (IAOM) | ✓ Crossref | AB | Allocation, coalition, congestion | Learned (GAT-PPO) | Unknown, evolving demands | n.s. | n.s. | Residual demand tracked | n.s. | Simulation | Full text unread | Medium until read |
| Otte, Kuhlman, Sofge, AuRo 44 2020 | ✓ Crossref | MD (+AB precursor) | Auctions with message loss | Eng | Visit tasks | Lossy | Auctioneer and bidders | n.s. | n.s. | Theory | No loads | None |
| Bullo et al., Proc. IEEE 99(9) 2011 | ✓ Crossref | AB | Dynamic vehicle routing | Eng | Exogenous random arrivals | Per scenario | Per scenario | n.s. | Multi-vehicle | Theory | Exogenous tasks | None |
| Bramblett, Peddi, Bezzo, IROS 2022 | ✓ Crossref | AB | Allocate tasks once discovered | Eng | Discovered | Rendezvous | Decentralised | n.s. | n.s. | Simulation, UGVs | Engineered, no loads | Low |

## 3 Full records

Record fields are exactly those requested. "Read" says FT only where the method and experiment sections were read in this session (text extracted from the PDF with pdftotext and read, not summarised by a tool). "not stated" means the source does not say it.

### 3.1 Canonical taxonomies and engineered allocators

**R-GM04. Gerkey & Matarić 2004 (MRTA taxonomy)**
- Citation. B. P. Gerkey, M. J. Matarić, "A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems," The International Journal of Robotics Research 23(9):939-954, 2004. DOI 10.1177/0278364904045564.
- Verification. Crossref by DOI. VERIFIED. Text read from a course-hosted copy (cse-robotics.engr.tamu.edu/dshell/cs689/papers/gerkey04formal.pdf).
- Read. FT of the taxonomy section and the class-by-class analysis (ST-SR-IA to ST-MR-TA, MT classes).
- Decides. Not a method. Defines three axes. "ST means that each robot is capable of executing as most one task at a time, while MT means that some robots can execute multiple tasks simultaneously." "SR means that each task requires exactly one robot to achieve it, while MR means that some tasks can require multiple robots." "IA means that the available information ... permits only an instantaneous allocation of tasks to robots, with no planning for future allocations. TA means that more information is available, such as the set of all tasks that will need to be assigned, or a model of how tasks are expected to arrive over time."
- Learned or engineered. Analysis; maps classes to OR problems (optimal assignment, scheduling, set partitioning).
- Tasks. Its ST-MR-TA example is transport with known tasks: "The number of packages and their destinations are known in advance, as is the size of each package, which determines the number of robots required to carry it."
- Communication. not stated (taxonomy).
- Execution. Not applicable.
- Capacity. No load model. The MT axis is the nearest notion: "The MT-SR-IA and MT-SR-TA problems are currently uncommon, as they assume robots that can each concurrently execute multiple tasks. Today's mobile robots ... can rarely execute more than one task at a time."
- Team. Not applicable.
- Evidence. Theory.
- Difference from MASCOT. Taxonomy only. In its terms a MASCOT carrier holding several boxes executes several delivery tasks at once (MT), assignment is time-extended over tasks that arrive by the team's own discovery, and a large box needs a docked body (MR from the module's view).
- Threat. None. Standard citation for the ST/MT, SR/MR, IA/TA vocabulary.

**R-ITAX. Korsah, Stentz, Dias 2013 (iTax)**
- Citation. G. A. Korsah, A. Stentz, M. B. Dias, "A comprehensive taxonomy for multi-robot task allocation," The International Journal of Robotics Research 32(12):1495-1512, 2013. DOI 10.1177/0278364913496484.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB only (publisher abstract through OpenAlex). No open full text was found; the iTax dependency classes were NOT read in this session.
- Decides. Not a method. A taxonomy that "explicitly takes into consideration the issues of interrelated utilities and constraints" and "maps categories of MRTA problems to existing mathematical models from combinatorial optimization and operations research".
- Learned or engineered. Not applicable.
- Tasks. Not applicable. Communication. Not applicable. Execution. Not applicable.
- Capacity. not stated in the abstract.
- Team. Covers "homogenous" to "heterogenous" teams (abstract).
- Evidence. Survey and theory.
- Difference from MASCOT. Taxonomy only.
- Threat. None. Before the paper places MASCOT in an iTax class (for example "complex dependencies"), the definitions must be read in the full text.

**R-SOLD. Gerkey & Matarić 2002 (MURDOCH auctions)**
- Citation. B. P. Gerkey, M. J. Matarić, "Sold!: auction methods for multirobot coordination," IEEE Transactions on Robotics and Automation 18(5):758-768, 2002. DOI 10.1109/TRA.2002.803462.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Dynamic task allocation by auction (MURDOCH, "a variant of the Contract Net Protocol").
- Learned or engineered. Engineered.
- Tasks. Dynamic ("a method of dynamic task allocation"); arrival model not stated in the abstract.
- Communication. "a principled, resource centric, publish/subscribe communication model".
- Execution. Decentralised ("distributed negotiation mechanisms").
- Capacity. not stated.
- Team. not stated in the abstract.
- Evidence. Hardware: "a tightly coupled multirobot physical manipulation task and a loosely coupled multirobot experiment in long-term autonomy".
- Difference from MASCOT. One task per auction, no load capacity, network messaging.
- Threat. None. Classic citation for auction-based allocation on real robots.

**R-DIAS. Dias, Zlot, Kalra, Stentz 2006 (market-based survey)**
- Citation. M. B. Dias, R. Zlot, N. Kalra, A. Stentz, "Market-Based Multirobot Coordination: A Survey and Analysis," Proceedings of the IEEE 94(7):1257-1270, 2006. DOI 10.1109/JPROC.2006.876939.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Survey of market-based (auction) coordination, "a review and analysis of the state of the art in the field".
- Learned or engineered. Survey of engineered methods.
- Tasks, Communication, Execution, Capacity, Team. Not applicable (survey).
- Evidence. Survey.
- Difference from MASCOT. Survey.
- Threat. None. Standard citation for market-based MRTA.

**R-LAG. Lagoudakis et al. 2005 (auction-based multi-robot routing, SSI)**
- Citation. M. G. Lagoudakis, E. Markakis, D. Kempe, P. Keskinocak, A. Kleywegt, S. Koenig, C. Tovey, A. Meyerson, S. Jain, "Auction-Based Multi-Robot Routing," Robotics: Science and Systems I (RSS 2005). DOI 10.15607/RSS.2005.I.045.
- Verification. Crossref by DOI (nine authors in this order); PDF from roboticsproceedings.org/rss01/p45.pdf. VERIFIED. Crossref gives no page numbers.
- Read. FT (problem definition, bidding rules, bounds).
- Decides. Allocation of targets to robots and each robot's visiting order (multi-robot routing), by sequential single-item auctions.
- Learned or engineered. Engineered; six bidding rules for MINISUM, MINIMAX and MINIAVE with proven performance bounds.
- Tasks. Known: "a set of targets, T = {t1, ..., tm}, their locations".
- Communication. not stated beyond "the communicated information consists of bids".
- Execution. Decentralised bidding with an auctioneer that determines winners.
- Capacity. Not modelled (robots visit targets; no loads).
- Team. Homogeneous ("costs ... are the same for all robots").
- Evidence. Theory (bounds) only.
- Difference from MASCOT. Known targets, no loads, no discovery.
- Threat. None. Standard citation for SSI auctions and for the greedy-insertion family that nearest-neighbour belongs to.

**R-CBBA. Choi, Brunet, How 2009 (CBBA)**
- Citation. H.-L. Choi, L. Brunet, J. P. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation," IEEE Transactions on Robotics 25(4):912-926, 2009. DOI 10.1109/TRO.2009.2022423.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB (publisher abstract through OpenAlex). The open MIT copy sits behind a bot check and was not read, so the bundle-length limit and the network assumptions inside the proofs are NOT recorded here.
- Decides. Multi-assignment of tasks to agents: CBAA and "its generalization to the multi-assignment problem, i.e., the consensus-based bundle algorithm (CBBA)".
- Learned or engineered. Engineered: "a market-based decision strategy as the mechanism for decentralized task selection and ... a consensus routine based on local communication as the conflict resolution mechanism to achieve agreement on the winning bid values".
- Tasks. not stated in the abstract.
- Communication. Local communication with consensus; solutions "robust to both inconsistencies in the situational awareness across the fleet and variations in the communication network topology".
- Execution. Decentralised.
- Capacity. not stated in the abstract.
- Team. "a fleet of autonomous vehicles".
- Evidence. "Numerical experiments".
- Difference from MASCOT. Conflicts are resolved by repeated bid consensus over a network; MASCOT's box claims spread only when units meet within radio range or are docked.
- Threat. None. Standard decentralised allocator and the reference for decentralised conflict resolution.

**R-BULLO. Bullo, Frazzoli, Pavone, Savla, Smith 2011 (dynamic vehicle routing for robots)**
- Citation. F. Bullo, E. Frazzoli, M. Pavone, K. Savla, S. L. Smith, "Dynamic Vehicle Routing for Robotic Systems," Proceedings of the IEEE 99(9):1482-1504, 2011. DOI 10.1109/JPROC.2011.2158181.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Multivehicle routing "to perform tasks that are generated over time by an exogenous process".
- Learned or engineered. Engineered with guarantees (queueing theory, combinatorial optimisation, stochastic geometry).
- Tasks. "demands for service arrive at random locations at random times" (exogenous).
- Communication. Treated as one of the vehicle models ("motion constraints, communication, and sensing capabilities").
- Execution. Several scenarios; not stated in general.
- Capacity. not stated in the abstract.
- Team. Multi-vehicle.
- Evidence. Theory (performance limits and provable algorithms).
- Difference from MASCOT. Exogenous arrivals; MASCOT's tasks appear only where its own units look.
- Threat. None. Standard citation for online allocation of tasks that appear over time.

**R-LERMAN. Lerman, Jones, Galstyan, Matarić 2006 (dynamic task allocation without communication)**
- Citation. K. Lerman, C. Jones, A. Galstyan, M. J. Matarić, "Analysis of Dynamic Task Allocation in Multi-Robot Systems," The International Journal of Robotics Research 25(3):225-241, 2006. DOI 10.1177/0278364906063426. arXiv cs/0604111.
- Verification. Crossref by DOI; arXiv PDF. VERIFIED.
- Read. AB plus introduction.
- Decides. Which task type each robot takes, from its own observations: "Robots estimate the state of the environment from repeated local observations and decide which task to choose based on these observations."
- Learned or engineered. Engineered decision functions, analysed with a stochastic model.
- Tasks. Multi-foraging scenario (two kinds of objects in the arena).
- Communication. None: "achieve a desired task division in the absence of explicit communication and global knowledge".
- Execution. Decentralised.
- Capacity. not stated.
- Team. Homogeneous foragers.
- Evidence. Model predictions compared with simulation of the multi-foraging scenario.
- Difference from MASCOT. Chooses a task type, not specific objects, a load or a delivery time.
- Threat. None. Classic citation for allocation from local observation without communication.

### 3.2 Capacity, several items per trip, pickup and delivery (engineered)

**R-DR59. Dantzig & Ramser 1959 (origin of the capacitated VRP)**
- Citation. G. B. Dantzig, J. H. Ramser, "The Truck Dispatching Problem," Management Science 6(1):80-91, 1959. DOI 10.1287/mnsc.6.1.80.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD (title and bibliographic record only).
- Decides. Routing of capacity-limited trucks from a terminal (classic statement; content not read here).
- Learned or engineered. Engineered.
- Tasks, Communication, Execution, Team. not read.
- Capacity. The problem is the origin of the capacitated VRP (Kool et al. and Nazari et al. cite the CVRP lineage through Toth & Vigo).
- Evidence. not read.
- Difference from MASCOT. OR origin.
- Threat. None. Cite only as the origin of the capacitated routing problem.

**R-TV14. Toth & Vigo (eds.) 2014 (VRP book)**
- Citation. P. Toth, D. Vigo (eds.), Vehicle Routing: Problems, Methods, and Applications, 2nd ed., SIAM, 2014. DOI 10.1137/1.9781611973594.
- Verification. Crossref by DOI gives the title "Vehicle Routing", type edited-book, year 2014, but lists no editors; editor names and subtitle are UNVERIFIED in this session (Kool et al. cite it as "Toth & Vigo, 2014" for the CVRP).
- Read. MD.
- Decides, Learned, Tasks, Communication, Execution, Capacity, Team, Evidence. Reference book; not read.
- Difference from MASCOT. Reference.
- Threat. None.

**R-SS95. Savelsbergh & Sol 1995 (general pickup and delivery problem)**
- Citation. M. W. P. Savelsbergh, M. Sol, "The General Pickup and Delivery Problem," Transportation Science 29(1):17-29, 1995. DOI 10.1287/trsc.29.1.17.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD.
- Remaining fields. not read; cite only as the standard pickup-and-delivery formulation.
- Threat. None.

**R-BCL10. Berbeglia, Cordeau, Laporte 2010 (dynamic pickup and delivery review)**
- Citation. G. Berbeglia, J.-F. Cordeau, G. Laporte, "Dynamic pickup and delivery problems," European Journal of Operational Research 202(1):8-15, 2010. DOI 10.1016/j.ejor.2009.04.024.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD (no abstract in OpenAlex; publisher page not opened).
- Remaining fields. not read; cite as the review of pickup and delivery when requests are revealed over time.
- Threat. None.

**R-PILLAC13. Pillac, Gendreau, Guéret, Medaglia 2013 (dynamic VRP review)**
- Citation. V. Pillac, M. Gendreau, C. Guéret, A. L. Medaglia, "A review of dynamic vehicle routing problems," European Journal of Operational Research 225(1):1-11, 2013. DOI 10.1016/j.ejor.2012.08.015.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD.
- Remaining fields. not read; cite as the review of dynamic VRP.
- Threat. None.

**R-MAPD. Ma, Li, Kumar, Koenig 2017 (MAPD, token passing)**
- Citation. H. Ma, J. Li, T. K. S. Kumar, S. Koenig, "Lifelong Multi-Agent Path Finding for Online Pickup and Delivery Tasks," Proc. 16th Int. Conf. on Autonomous Agents and Multiagent Systems (AAMAS 2017), São Paulo, pp. 837-845. DOI 10.65109/TNMO6004. arXiv 1705.10868.
- Verification. Crossref by DOI (title, four authors, pages 837-845, 2017; the container title in this IFAAMAS record is garbled, so cite the AAMAS 2017 proceedings), arXiv API (comment "In AAMAS 2017") and the paper's footer "Appears in: Proc. of the 16th International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2017), S. Das, E. Durfee, K. Larson, M. Winikoff (eds.)". VERIFIED.
- Read. FT (problem definition, Token Passing algorithm).
- Decides. Which free agent takes which pickup-and-delivery task, plus collision-free paths.
- Learned or engineered. Engineered. In Token Passing the agent holding the token "assigns itself to the one with the smallest h-value from its current location to the pickup location of the task and removes this task from the task set", i.e. nearest-pickup greedy with a claim.
- Tasks. Discovered over time but exogenous: "In each timestep, the system adds all new tasks to the task set." Locations of all added tasks are known to all.
- Communication. "The token is a synchronized shared block of memory that contains the current paths of all agents, task set, and agent assignments." Agents request the token in turn, so it is shared memory (TPTS "requires limited communication among agents").
- Execution. Decentralised decision order through the shared token; also a centralised strawman.
- Capacity. Not modelled beyond one task at a time: an agent executes one task from pickup to delivery and is "free" again only after delivery.
- Team. Homogeneous; simulated warehouse with 50 agents (Fig. 4 caption) and up to hundreds of agents.
- Evidence. Simulation (grid warehouse).
- Difference from MASCOT. Exogenous task stream on a known map with capacity one and a shared token; MASCOT's tasks are found by its own search, carriers hold several boxes, and there is no shared memory.
- Threat. None. It is the standard citation for greedy nearest-pickup self-assignment with a claim, which is MASCOT's rule model for decision (2).

**R-CMAPD. Chen, Alonso-Mora, Bai, Harabor, Stuckey 2021 (capacitated MAPD)**
- Citation. Z. Chen, J. Alonso-Mora, X. Bai, D. D. Harabor, P. J. Stuckey, "Integrated Task Assignment and Path Planning for Capacitated Multi-Agent Pickup and Delivery," IEEE Robotics and Automation Letters 6(3):5816-5823, 2021. DOI 10.1109/LRA.2021.3074883. arXiv 2110.14891.
- Verification. Crossref by DOI; arXiv API. VERIFIED.
- Read. FT (problem formulation, experiments).
- Decides. Task-to-robot assignment and the order of pickups and deliveries in each robot's route, jointly with collision-free paths.
- Learned or engineered. Engineered: marginal-cost assignment (MCA), regret-based variant (RMCA), and Large Neighbourhood Search improvement.
- Tasks. Each task has origin, destination and release time. One-shot experiments assume "all the tasks are initially released"; the lifelong experiment adds "newly released tasks" each timestep. Release is exogenous and the task's endpoints are known on release.
- Communication. not stated (a centralised solver).
- Execution. Centralised.
- Capacity. Modelled as a count: "the robots can carry a maximum of C tasks at any time instant", n_k(t) ≤ C. Every task takes one slot (no item sizes). The interleaving of pickups and deliveries in the route decides implicitly when each item is dropped.
- Team. Homogeneous (same C for all); several agent counts and capacities in the experiments.
- Evidence. Simulation (grid warehouse and sortation); code at github.com/nobodyczcz/MCA-RMCA.
- Difference from MASCOT. Centralised optimisation over released tasks with unit-size items; MASCOT decides per carrier on its own map, with box sizes that use different amounts of bay length and tasks that appear only when found.
- Threat. None for the protected sentence; it is the standard robotics citation for "capacity of several items per robot" in pickup and delivery.

**R-CILDEN. Çilden & Polat 2025 (capacitated agents in lifelong MAPD)**
- Citation. E. Çilden, F. Polat, "Task assignment strategies for capacitated agents engaged in lifelong pickup and delivery tasks," Knowledge-Based Systems 329:114281, 2025. DOI 10.1016/j.knosys.2025.114281. Follow-up: E. Çilden, F. Polat, "Evaluation of Task Assignment Strategies for Capacitated Multi-Agent Pickup and Delivery in Automated Sortation Systems," Proc. 18th Int. Conf. on Agents and Artificial Intelligence (ICAART 2026), pp. 1009-1016. DOI 10.5220/0014453900004052.
- Verification. Crossref by DOI for both. VERIFIED.
- Read. AB (METU open repository record, open.metu.edu.tr/handle/11511/115949). The ICAART paper: MD.
- Decides. Which task a capacitated agent takes next in lifelong MAPD, within "Token Passing with Multiple Capacity (TPMC)".
- Learned or engineered. Engineered heuristics in three families: closeness centrality, Hausdorff distance, cost estimation.
- Tasks. Lifelong (a stream of pickup-and-delivery tasks); arrival model not stated in the abstract.
- Communication. not stated (token passing implies a shared token, see R-MAPD).
- Execution. not stated in the abstract.
- Capacity. Modelled: "Capacity-enhanced agents can carry multiple items, allowing them to operate several tasks simultaneously."
- Team. not stated in the abstract.
- Evidence. Simulation, small and large automated warehouses, makespan.
- Difference from MASCOT. The baseline they improve on is MASCOT's rule: "select the task with the nearest pickup location to the agent's current location". Tasks are not discovered, and the token is shared memory.
- Threat. None for the protected sentence. Important for the paper: it shows that nearest-pickup with capacity is the recognised baseline in capacitated MAPD, and that engineered waypoint-aware rules (Hausdorff, cost estimation) already beat it, the abstract reporting "significant improvements across all scenarios" for cost estimation. MASCOT's learned decision (2) should be described as improving on a recognised baseline, and a reviewer may ask why a stronger engineered rule was not the comparison.

**R-FARINELLI. Farinelli, Contini, Zorzi 2020; Contini & Farinelli 2021 (multi-item MAPD)**
- Citation. A. Farinelli, A. Contini, D. Zorzi, "Decentralized Task Assignment for Multi-item Pickup and Delivery in Logistic Scenarios," Proc. 19th Int. Conf. on Autonomous Agents and Multiagent Systems (AAMAS 2020), Extended Abstract, pp. 1843-1845. DOI 10.65109/NNWY2634. Journal version: A. Contini, A. Farinelli, "Coordination approaches for multi-item pickup and delivery in logistic scenarios," Robotics and Autonomous Systems 146:103871, 2021. DOI 10.1016/j.robot.2021.103871.
- Verification. Crossref by DOI for both (AAMAS record's container title garbled as with other IFAAMAS records); the AAMAS PDF footer "Proc. of the 19th International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2020), B. An, N. Yorke-Smith, A. El Fallah Seghrouchni, G. Sukthankar (eds.)". VERIFIED.
- Read. AAMAS 2020 extended abstract: FT. RAS 2021: MD (closed access, no abstract in OpenAlex).
- Decides. Which items travel together on one trip, and which robot takes each multi-item trip.
- Learned or engineered. Engineered, in three steps: "(1) A set of single-item tasks T is aggregated to form the multi-item task set P ... performed by a centralized module called task planner with an exhaustive approach that evaluates all the possible partitions"; "(2) ... assignment, is executed distributively using the token ... When a robot receives the token, it chooses a task in a greedy way and removes it from the token"; then path planning.
- Tasks. A given set of items with pickup and delivery locations (lifelong MAPD setting).
- Communication. A token shared "between the robots in a cyclic order".
- Execution. Mixed: centralised aggregation, decentralised greedy assignment.
- Capacity. Modelled: "a capacity value C, equal for each robot, has been defined" and robots "pick up multiple items at once and deliver them to their destinations".
- Team. Homogeneous.
- Evidence. Simulation (logistic scenarios).
- Difference from MASCOT. Batches are formed centrally from known items before assignment; MASCOT's carrier forms its batch online, one found box at a time.
- Threat. None. Standard citation for multi-item (capacitated) MAPD with greedy token-based claims.

**R-CLAES17. Claes, Oliehoek, Baier, Tuyls 2017 (decentralised online planning, warehouse commissioning)**
- Citation. D. Claes, F. Oliehoek, H. Baier, K. Tuyls, "Decentralised Online Planning for Multi-Robot Warehouse Commissioning," Proc. 16th Int. Conf. on Autonomous Agents and Multiagent Systems (AAMAS 2017), pp. 492-500. DOI 10.65109/SBJB8939 (Crossref; the container title in that record is garbled as "Proceedings of the Third International Joint Conference ...", so cite the AAMAS 2017 proceedings).
- Verification. Crossref by DOI (title, four authors, pages 492-500, year 2017); PDF from ifaamas.org/Proceedings/aamas2017/pdfs/p492.pdf with the footer "Appears in: Proc. of the 16th International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2017)". VERIFIED.
- Read. FT (problem description, MCTS for spatial task allocation problems, rollout heuristics, experiments).
- Decides. Each robot's next move, PERFORM TASK, and CLEAR LOAD at the depot, so both which items to pick and when to go back and unload are planned online.
- Learned or engineered. Engineered online planning: each robot runs Monte Carlo tree search and predicts teammates with greedy heuristics (greedy with a social law, reverse greedy, iterative greedy).
- Tasks. Appear over time, exogenously: "each node has a given chance p that a task appears in the next time step t, and p is known to the agents".
- Communication. "(λ, ι, τ) is communicated from the simulator to the agents, and there is no direct communication between agents"; the heuristics "can be run decentralised on the robots, which is possible, since the global state is known".
- Execution. Decentralised (each agent plans for itself).
- Capacity. Modelled as an item count: "they can only perform a limited amount of pick-ups before they have to return to the depot location to drop off their load". In the rollout heuristic an agent at its "capacity limit ... will choose the shortest path to the depot and unload".
- Team. Homogeneous.
- Evidence. Simulation in ROS of a warehouse graph; movement succeeds with 90 % probability; 30 runs of 100 time steps.
- Difference from MASCOT. Global state known to every robot, a known task-arrival distribution, unit-size items. MASCOT has no global state, tasks appear only where units look, and items occupy different bay lengths.
- Threat. Low. Closest engineered precedent for a decentralised capacity-limited carrier that decides online when to return to the depot; it does not learn and does not explore.

**R-GHASSEMI. Ghassemi & Chowdhury 2022 (payload- and range-limited MRTA, disaster response)**
- Citation. P. Ghassemi, S. Chowdhury, "Multi-robot task allocation in disaster response: Addressing dynamic tasks with deadlines and robots with range and payload constraints," Robotics and Autonomous Systems 147:103905, 2022. DOI 10.1016/j.robot.2021.103905. Precursor: P. Ghassemi, D. DePauw, S. Chowdhury, "Decentralized Dynamic Task Allocation in Swarm Robotic Systems for Disaster Response," extended abstract, IEEE MRS 2019, DOI 10.1109/MRS.2019.8901062; arXiv 1907.04394.
- Verification. Crossref by DOI (RAS paper; MRS record found by Crossref search); arXiv abstract page for 1907.04394 (comment: extended abstract in the MRS 2019 proceedings). VERIFIED.
- Read. RAS 2022: MD (the accepted manuscript link sits behind a bot check). Precursor arXiv 1907.04394: FT. The fields below come from the precursor.
- Decides. Each robot's next task, by maximum-weight matching on a bipartite graph built at its own decision time.
- Learned or engineered. Engineered: "We handcraft the incentive (graph edge weight) model".
- Tasks. Dynamic: "new tasks appear during" the mission (flood-response kit delivery).
- Communication. Perfect communication assumed: "Future work will focus on alleviating the deterministic environment and perfect communication assumptions made in applying Dec-MRTA"; a 1-minute latency study is reported.
- Execution. Decentralised and asynchronous ("this (uniquely) asynchronous decentralized decision-making process ... inherently conflict free").
- Capacity. Modelled: "Each robot has a limited payload capacity Q (i.e., maximum tasks per tour)". The return is a fixed rule: the decision defaults to "return to the depot" unless "robot-payload > 0 and Δr ≥ ε".
- Team. Homogeneous UAVs; up to 100 robots and 1000 tasks.
- Evidence. Simulation; ILP (centralised, optimal benchmark) and feasibility-preserving random walk baselines.
- Difference from MASCOT. Delivery from a depot (distribution) rather than collection; return by threshold rule; perfect communication; known task locations once they appear.
- Threat. None. Shows the engineered "go back when empty or low on range" rule that a learned delivery-timing decision replaces.

**R-QIU. Qiu, Zhu, Hu, Zeng, Lu 2024 (CBPA, payload-aware consensus, preprint)**
- Citation. X. Qiu, P. Zhu, Y. Hu, Z. Zeng, H. Lu, "Consensus-Based Dynamic Task Allocation for Multi-Robot System Considering Payloads Consumption," arXiv 2412.10087 (13 Dec 2024). Preprint; no venue given on arXiv.
- Verification. arXiv abstract page and PDF. VERIFIED as a preprint.
- Read. AB plus introduction.
- Decides. Task bundles and coalition sizes as robots' payloads are consumed.
- Learned or engineered. Engineered extension of CBBA: "payload bundle construction and consensus phases" with "a payload assignment matrix to track the payloads carried by the robots and the demands of multi-robot tasks in real time".
- Tasks. Dynamic (title); details not read.
- Communication. Consensus phase in which robots "share their respective payload assignment matrix".
- Execution. Decentralised.
- Capacity. Modelled as consumable payload that lowers capability over time.
- Team. not stated in the part read.
- Evidence. not read beyond the abstract.
- Difference from MASCOT. Payload is a consumable resource for multi-robot tasks, not a bay that fills with collected objects.
- Threat. None.

**R-DADVAR. Dadvar, Moazami, Myler, Zargarzadeh 2021 (hunters and gatherers)**
- Citation. M. Dadvar, S. Moazami, H. R. Myler, H. Zargarzadeh, "Exploration and Coordination of Complementary Multirobot Teams in a Hunter-and-Gatherer Scenario," Complexity 2021:9087250 (17 pages). DOI 10.1155/2021/9087250. arXiv 1912.07521. Earlier: same authors, "Multiagent Task Allocation in Complementary Teams: A Hunter-and-Gatherer Approach," Complexity 2020:1752571, DOI 10.1155/2020/1752571.
- Verification. Crossref search (both DOIs); journal header on the arXiv PDF (Hindawi Complexity, Article ID 9087250, published 6 September 2021). VERIFIED.
- Read. AB plus introduction and related work.
- Decides. Allocation of found tasks to gatherers, with hunters exploring to find them; "the novel notion of profit margins" in expected information gain couples the two.
- Learned or engineered. Engineered.
- Tasks. Discovered: "dynamic multirobot task allocation, where tasks are unknowingly distributed".
- Communication. not stated in the part read.
- Execution. not stated in the part read.
- Capacity. not stated in the part read.
- Team. Heterogeneous by role (hunters find, gatherers complete).
- Evidence. Simulation (not read in detail).
- Difference from MASCOT. Fixed roles, no load capacity, engineered.
- Threat. Low. Belongs mainly to the exploration and combined-decision strands; cite here only as an engineered precedent for allocating tasks as they are found.

**R-WEI16. Wei, Hindriks, Jonker 2016 (search and retrieval)**
- Citation. C. Wei, K. V. Hindriks, C. M. Jonker, "Dynamic task allocation for multi-robot search and retrieval tasks," Applied Intelligence 45(2):383-401, 2016. DOI 10.1007/s10489-016-0771-5.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD only. No abstract in OpenAlex and the Springer page requires a login redirect, so no content is recorded here. (Earlier note 04 described it from a search snippet only.)
- Remaining fields. not read.
- Threat. Unknown until read; likely low (search and retrieval with dynamic allocation). Read before citing for any specific claim.

### 3.3 Learned routing with capacity (neural combinatorial optimisation)

**R-NAZ. Nazari, Oroojlooy, Snyder, Takáč 2018 (RL for the VRP)**
- Citation. M. Nazari, A. Oroojlooy, L. V. Snyder, M. Takáč, "Reinforcement Learning for Solving the Vehicle Routing Problem," Advances in Neural Information Processing Systems 31 (NeurIPS 2018). arXiv 1802.04240.
- Verification. NeurIPS proceedings page (proceedings.neurips.cc/paper/2018/hash/9fb4651c05b2ed70fba5afe0b039a550-Abstract.html: journal title "Advances in Neural Information Processing Systems", volume 31, 2018) and the proceedings PDF (papers.neurips.cc). VERIFIED. Conflict: the proceedings metadata and the arXiv API give the order Nazari, Oroojlooy, Snyder, Takáč; the first page of both PDFs prints Nazari, Oroojlooy, Takáč, Snyder. Use the metadata order (which is also the order in Kool et al.'s and most citations) and keep this note. Page numbers are not on the proceedings page.
- Read. FT (Sections 3-4 and Appendix C.6 stochastic VRP).
- Decides. The next node for one vehicle, customer or depot, so the policy decides when to go back to the depot to refill.
- Learned or engineered. Learned: attention decoder (no RNN encoder) trained with policy gradient (REINFORCE with critic; A3C for the stochastic variant).
- Tasks. Static CVRP: "X0 includes all customer locations as well as their demands". Stochastic VRP (App. C.6): "customers with random demands arrive at the system according to a Poisson process".
- Communication. Not applicable (one vehicle).
- Execution. Single vehicle, centralised.
- Capacity. Modelled: remaining load l_t; customers masked if demand exceeds load; "When the vehicle's load runs out, it returns to the depot to refill." The depot is never masked, so returns before empty are possible. In the stochastic variant the input set includes "the customers with positive demand, the depot, and the vehicle's current location" (waiting is allowed), while the hand-made baselines are forced to "route to the depot and refill when its load is zero".
- Team. One vehicle.
- Evidence. Simulation (CVRP 10-100 nodes; vs Clarke-Wright, Sweep, OR-Tools). Stochastic VRP: A3C satisfied 28.8 % of demand vs 19.6 % for the best rule (Max-Reachable), Table 5.
- Difference from MASCOT. Single vehicle, known or exogenously arriving customers, no exploration, no other vehicles to coordinate with.
- Threat. Low. It shows that a learned "when to return and refill" decision under capacity, including with customers arriving online, predates MASCOT. MASCOT must not claim that learning the delivery-timing decision is new in itself.

**R-KOOL. Kool, van Hoof, Welling 2019 (Attention Model)**
- Citation. W. Kool, H. van Hoof, M. Welling, "Attention, Learn to Solve Routing Problems!," International Conference on Learning Representations (ICLR 2019). arXiv 1803.08475.
- Verification. arXiv API (comment "Accepted at ICLR 2019"); first page of the PDF reads "Published as a conference paper at ICLR 2019". VERIFIED (ICLR has no page numbers).
- Read. FT (Section 5 and Appendix C on CVRP/SDVRP).
- Decides. Next node of a route for one vehicle, including when to return to the depot.
- Learned or engineered. Learned: transformer encoder and attention decoder, REINFORCE with a greedy-rollout baseline.
- Tasks. Known instance: "an instance with size n as a depot location x0, n node locations xi ... and (normalized) demands".
- Communication. Not applicable.
- Execution. Centralised construction of all routes, one vehicle route at a time.
- Capacity. Modelled: "A vehicle (route) has capacity D > 0"; remaining capacity D̂t is decoder context; nodes masked if their demand exceeds D̂t. "The depot can be visited multiple times, but we do not allow it to be visited at two subsequent timesteps", so the model chooses when each route ends.
- Team. Identical vehicles; the formulation fixes no number of routes ("multiple routes should be created, each starting and ending at the depot").
- Evidence. Simulation. CVRP gap to Gurobi/LKH3 with greedy decoding 4.97 %, 5.86 %, 7.34 % for n = 20, 50, 100 (Table 1).
- Difference from MASCOT. Offline, known demand, no partial observability or multiple decision makers.
- Threat. Low. It is the canonical learned capacitated router; MASCOT's novelty cannot rest on learning which items go into a load or when to return.

**R-HCVRP. Li, Ma, Gao, Cao, Lim, Song, Zhang 2022 (heterogeneous capacitated VRP by DRL)**
- Citation. J. Li, Y. Ma, R. Gao, Z. Cao, A. Lim, W. Song, J. Zhang, "Deep Reinforcement Learning for Solving the Heterogeneous Capacitated Vehicle Routing Problem," IEEE Transactions on Cybernetics 52(12):13572-13585, 2022. DOI 10.1109/TCYB.2021.3111082. arXiv 2110.02629.
- Verification. Crossref by DOI (seven authors); arXiv title search. VERIFIED.
- Read. AB plus introduction (arXiv PDF).
- Decides. At each step both which vehicle moves and which node it visits: "a vehicle selection decoder accounting for the heterogeneous fleet constraint and a node selection decoder accounting for the route construction".
- Learned or engineered. Learned (attention model, DRL).
- Tasks. Known instance ("a set of customers with demands").
- Communication. Not applicable (centralised constructor).
- Execution. Centralised.
- Capacity. Modelled; vehicles "mainly characterized by different capacities"; min-max and min-sum objectives.
- Team. Heterogeneous capacities.
- Evidence. Simulation on randomly generated instances.
- Difference from MASCOT. Centralised, known demand.
- Threat. Low. Precedent for learned allocation over carriers of different capacity, which matters if MASCOT's carriers (two-module and three-module bodies) differ in bay length.

**R-BONO. Bono, Dibangoye, Simonin, Matignon, Pereyron 2021 (MARDAM, dynamic and stochastic VRP)**
- Citation. G. Bono, J. S. Dibangoye, O. Simonin, L. Matignon, F. Pereyron, "Solving Multi-Agent Routing Problems Using Deep Attention Mechanisms," IEEE Transactions on Intelligent Transportation Systems 22(12):7804-7813, 2021. DOI 10.1109/TITS.2020.3009289.
- Verification. Crossref by DOI. VERIFIED. (Earlier note 04 listed it as UNVERIFIED; now verified.)
- Read. AB (publisher abstract through OpenAlex). No open copy found.
- Decides. Online routing decisions for several delivery vehicles.
- Learned or engineered. Learned: "a sequential multi-agent decision-making model to formalize the description and the temporal evolution of a Dynamic and Stochastic Vehicle Routing Problem" with attention networks that "output online decision rules".
- Tasks. Dynamic and stochastic customers ("including the customers configuration itself" in the measured state).
- Communication. not stated in the abstract.
- Execution. not stated in the abstract.
- Capacity. not stated in the abstract.
- Team. Multiple vehicles.
- Evidence. "artificially-generated data".
- Difference from MASCOT. Known road network and customer reports; no exploration.
- Threat. Low. Read the full text before claiming anything about its capacity or decision timing.

**R-MAPDP. Zong, Zheng, Li, Jin 2022 (MAPDP)**
- Citation. Z. Zong, M. Zheng, Y. Li, D. Jin, "MAPDP: Cooperative Multi-Agent Reinforcement Learning to Solve Pickup and Delivery Problems," Proceedings of the AAAI Conference on Artificial Intelligence 36(9):9980-9988, 2022. DOI 10.1609/aaai.v36i9.21236.
- Verification. Crossref by DOI (after one HTTP 429 retry). VERIFIED.
- Read. AB.
- Decides. Routes of several vehicles for cooperative pickup and delivery.
- Learned or engineered. Learned: "cooperative multi-agent decoders ... based on a special communication embedding" trained with "a novel cooperative A2C algorithm".
- Tasks. A dataset of PDP instances (random and real-world); dynamics not stated in the abstract.
- Communication. A learned "communication embedding" between decoders (model-internal).
- Execution. not stated in the abstract.
- Capacity. not stated in the abstract.
- Team. Multiple vehicles.
- Evidence. Simulation; "outperform all other baselines by at least 1.64 %".
- Difference from MASCOT. Known requests, no exploration.
- Threat. Low.

**R-MAPT. Zou, Wang, Huang, Wu 2026 (Multi-Agent Pointer Transformer)**
- Citation. Z. Zou, J. Wang, Y. Huang, J. Wu, "Multi-Agent Pointer Transformer: Seq-to-Seq Reinforcement Learning for Multi-Vehicle Dynamic Pickup-Delivery Problems," Proceedings of the AAAI Conference on Artificial Intelligence 40(19), 2026. DOI 10.1609/aaai.v40i19.38700. arXiv 2511.17435.
- Verification. Crossref search (DOI, title, authors, AAAI 2026); arXiv abstract page. VERIFIED; page numbers not retrieved.
- Read. FT of the problem definition (Section 2) and AB.
- Decides. Joint vehicle-to-request assignments and next destinations for the whole fleet at every time slice.
- Learned or engineered. Learned: centralised sequence-to-sequence policy (Transformer encoder, pointer decoder, relation-aware attention), trained by RL with "informative priors".
- Tasks. Revealed online: "A request becomes visible only when the current time reaches its appearance time"; origin and destination are revealed with it.
- Communication. Not applicable (centralised scheduler).
- Execution. Centralised; argues that "independent decoding across multiple vehicles fails to model joint action distributions" and that independent decisions "may conflict among agents (e.g., competing for the same request)".
- Capacity. Modelled by volume: each vehicle has capacity cap_k and free space spa_k, each request has volume vol_m, and a request can be loaded only if spa_k ≥ vol_m.
- Team. Multiple vehicles (8 datasets).
- Evidence. Simulation.
- Difference from MASCOT. A central scheduler sees every revealed request; MASCOT's units decide alone on their own maps.
- Threat. Low for the protected sentence, but it is the closest learned match to MASCOT's capacity model (items of different volume in a shared space), and it names conflicts between independent deciders as the problem that claims solve in MASCOT.

**R-JOE. Joe & Lau 2020 (DRL for dynamic VRP with stochastic customers)**
- Citation. W. Joe, H. C. Lau, "Deep Reinforcement Learning Approach to Solve Dynamic Vehicle Routing Problem with Stochastic Customers," Proceedings of the International Conference on Automated Planning and Scheduling 30:394-402, 2020. DOI 10.1609/icaps.v30i1.6685.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Re-routing decisions when stochastic customers appear.
- Learned or engineered. Hybrid: TD-learned value function plus simulated-annealing routing heuristic (DRLSA).
- Tasks. "both known and stochastic customers".
- Communication. not stated.
- Execution. not stated in the abstract (planner).
- Capacity. not stated in the abstract (time windows are).
- Team. not stated in the abstract ("vehicles").
- Evidence. Simulation; about 10 % over myopic on problems "with degree of dynamism above 0.5".
- Difference from MASCOT. Exogenous customer arrivals on a known network.
- Threat. None.

**R-BOGY. Bogyrbayeva, Meraliyev, Mustakhov, Dauletbayev 2024 (survey of ML for VRP)**
- Citation. A. Bogyrbayeva, M. Meraliyev, T. Mustakhov, B. Dauletbayev, "Machine Learning to Solve Vehicle Routing Problems: A Survey," IEEE Transactions on Intelligent Transportation Systems 25(6):4754-4772, 2024. DOI 10.1109/TITS.2023.3334976.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Survey: "a taxonomy of studies on learning paradigms, solution structures, underlying models, and algorithms".
- Remaining fields. Not applicable (survey).
- Threat. None. Use as the single survey citation for learned routing.

### 3.4 Learned multi-robot task allocation

**R-CAPAM. Paul, Ghassemi, Chowdhury 2022 (CapAM)**
- Citation. S. Paul, P. Ghassemi, S. Chowdhury, "Learning Scalable Policies over Graphs for Multi-Robot Task Allocation using Capsule Attention Networks," 2022 IEEE Int. Conf. on Robotics and Automation (ICRA 2022), pp. 8815-8822. DOI 10.1109/ICRA46639.2022.9812370. arXiv 2205.03321.
- Verification. Crossref by DOI; arXiv PDF. VERIFIED.
- Read. FT (MDP formulation, experiments).
- Decides. Which task a robot visits next, chosen each time the robot reaches its selected task or the depot.
- Learned or engineered. Learned (graph capsule encoder, attention decoder, REINFORCE).
- Tasks. Known: "under full observability of the task environment and peers' decisions"; the state includes "the location and time deadline of tasks".
- Communication. "we assume that each robot can broadcast its information ... to its peers without the need for a centralized system"; "environmental uncertainties and communication issues (thus partial observation) are not considered in this paper".
- Execution. Decentralised, asynchronous, event-based ("An event is defined as the condition that a robot reaches its selected task or visits the depot").
- Capacity. Not a carrying capacity. "Work capacity" c_j in 1-3 is a work rate: "A task i is considered to be completed only if a robot j visits node i and spends a time of w_i/c_j". The paper only says the context "can be modified to account for ... remaining ferry-range and payloads of robots".
- Team. "mildly heterogeneous robots (with different task completion rates)", 2-7 robots, 100 tasks (TAPTC).
- Evidence. Simulation; baselines ILS, EILS, BiG-MRTA and an attention-model RL policy (AM-RL). Code linked in the paper.
- Difference from MASCOT. Known tasks, broadcast state, single-robot tasks, no load.
- Threat. None.

**R-HETMRTA. Dai, Rai, Chiun, Cao, Sartoretti 2025**
- Citation. W. Dai, U. Rai, J. Chiun, Y. Cao, G. Sartoretti, "Heterogeneous Multi-robot Task Allocation and Scheduling via Reinforcement Learning," IEEE Robotics and Automation Letters 10(3):2654-2661, 2025. DOI 10.1109/LRA.2025.3534682.
- Verification. Crossref by DOI; lab PDF (marmotlab.org). VERIFIED.
- Read. FT re-check of the formulation in this session (the earlier note 02 read the full text).
- Decides. Next task (and so the coalition) for each agent when it finishes a task; return to its species depot.
- Learned or engineered. Learned (attention network, REINFORCE, constrained flashforward).
- Tasks. Known: the observation contains the "information of all the tasks and the species depot".
- Communication. "a decentralized sequential decision-making problem with global communication, allowing agents to broadcast their information (e.g., task status and agent's working condition)".
- Execution. Decentralised, asynchronous.
- Capacity. Not modelled (skills and trait sums, no loads).
- Team. Heterogeneous species; up to 150 agents and 500 tasks, up to 5 skills.
- Evidence. Simulation; baselines CTAS-D (MILP), SAS, TACO, greedy.
- Difference from MASCOT. Known tasks, global broadcast, logical coalitions, no carrying.
- Threat. Low for strand 2 (its threat is to the coalition strand).

**R-DISPATCH. Liu, Mohanty, Ondula, Krishnamachari 2025 (preprint)**
- Citation. Y. Liu, S. Mohanty, E. Ondula, B. Krishnamachari, "DISPATCH - Decentralized Informed Spatial Planning and Assignment of Tasks for Cooperative Heterogeneous Agents," arXiv 2511.17915 (v4, 22 Jan 2026). Preprint; no journal-ref.
- Verification. arXiv API and PDF. VERIFIED as a preprint.
- Read. FT (Dec-POMDP formulation, communication, baselines).
- Decides. Which task each agent serves (one-to-one), learned with a fairness-oriented Eisenberg-Gale equilibrium guiding training (EG-MARL), plus an online explore-and-assign optimiser.
- Learned or engineered. EG-MARL learned (CTDE, GNN); the online assignment variant is optimisation.
- Tasks. Discovered: "Tasks are static in location but are discovered online as agents explore the environment; an undiscovered task becomes visible only when it enters an agent's sensing radius."
- Communication. EG-MARL: "shares this information only with neighbors within a fixed communication radius" with "relay-based multihop propagation". The online assignment method "operates under full centralized communication".
- Execution. Decentralised (EG-MARL); centralised (online optimiser).
- Capacity. Not modelled: "N heterogeneous agents and N tasks", each agent aims "to reach and service a single task".
- Team. Heterogeneous through per-agent, per-task preference parameters; N = 3, 7, 10, 15.
- Evidence. Simulation (MPE) and a Webots warehouse proof of concept.
- Difference from MASCOT. One task per agent and no carrying or delivery leg; MASCOT's carriers take several boxes per trip and must decide when to deliver.
- Threat. Medium for "learned allocation of tasks that must be discovered under range-limited communication" in general; low for the protected sentence, which also requires composition and capacity.

**R-LIN. Lin, Li, Szenher, Englot 2026 (preprint)**
- Citation. X. Lin, Y. Li, P. Szenher, B. Englot, "Reinforcement Learning Based Heterogeneous Task Allocation Under Spatio-Temporal Environmental Uncertainty for Multi-Robot Teams," arXiv 2610.15237 (Oct 2026); arXiv comment: SSRR 2026.
- Verification. arXiv API and PDF. VERIFIED as arXiv; the SSRR 2026 proceedings entry is UNVERIFIED (not yet in Crossref when checked).
- Read. Sections I-III (introduction and problem setting) and the abstract.
- Decides. Which task each robot takes next.
- Learned or engineered. Learned (decentralised DRL policy).
- Tasks. Appear over time ("tasks have different appearance times"); includes transport tasks whose paths "are simplified as straight lines connecting start and goal locations".
- Communication. Lossy: "the probabilities of communication failures among robots as well as with centralized planners ... are proportional to their local uncertainty levels".
- Execution. Decentralised.
- Capacity. not stated.
- Team. Heterogeneous ASVs; up to 100 robots and 400 tasks.
- Evidence. Simulation, four baselines.
- Difference from MASCOT. Exogenous appearance, no exploration, no multi-item loads.
- Threat. Low.

**R-COMMHG. Yuan, Wang, Yang, Min 2026 (preprint)**
- Citation. Z. Yuan, R. Wang, B. Yang, B.-C. Min, "Communication-Aware Heterogeneous Graph Learning for Decentralized Multi-Human Multi-Robot Task Allocation," arXiv 2609.32935 (26 Sep 2026). Preprint.
- Verification. arXiv API and PDF. VERIFIED as a preprint.
- Read. AB plus problem-setting passages (task model, observation).
- Decides. Task allocation jointly with communication actions (whom to query, when to broadcast).
- Learned or engineered. Learned (cooperative MARL, heterogeneous graph).
- Tasks. Released over time: "Released task locations and announced attributes are public"; robots "additionally sense nearby tasks".
- Communication. Limited robot-robot and human-robot links; stale and missing records are represented with age and "knownness".
- Execution. Decentralised.
- Capacity. not stated.
- Team. Heterogeneous robots plus human operators.
- Evidence. Simulation (benchmark website).
- Difference from MASCOT. Task locations public on release; no exploration, no loads, no composition.
- Threat. Low.

**R-PAULCT. Paul, Li, Smyth, Chen, Gel, Chowdhury 2023 (MRTA collective transport, CapAM-TD)**
- Citation. S. Paul, W. Li, B. Smyth, Y. Chen, Y. Gel, S. Chowdhury, "Efficient Planning of Multi-Robot Collective Transport using Graph Reinforcement Learning with Higher Order Topological Abstraction," 2023 IEEE Int. Conf. on Robotics and Automation (ICRA 2023), pp. 5779-5785. DOI 10.1109/ICRA48891.2023.10161517. arXiv 2303.08933.
- Verification. Crossref by DOI; arXiv abstract page (comment: accepted at ICRA 2023). VERIFIED.
- Read. FT (problem description, MDP, communication model, baselines).
- Decides. Each robot's next destination (a task or the depot) when it reaches a task or the depot.
- Learned or engineered. Learned (CapAM-TD policy with topological descriptors, PPO).
- Tasks. Known locations, demands and deadlines ("Each task i ∈ V has a unique location ... a workload/demand w_i (time-varying) ... and a time deadline").
- Communication. Range-limited: "two robots can only communicate if their separation distance is less than a threshold distance"; peer states and task completion ratios are updated "only during an information exchange".
- Execution. Decentralised and asynchronous (event-based: "a robot reaches its selected task or visits the depot").
- Capacity. Modelled: each robot has "a defined maximum capacity C_max" of relief kits; partial delivery allowed; "A robot returns to the depot once it is fully unloaded, it is running out of battery, or there are no more remaining tasks", while the action space also contains the depot (index 0).
- Team. Homogeneous; scaled to N = 500 tasks and M = 121 robots in the generalisation study.
- Evidence. Simulation; baselines MINLP (Gurobi, without communication constraints), BiG-MRTA, feasibility-preserving random walk, MLP-RL and CapAM-RL.
- Difference from MASCOT. Distribution from one depot to known demand points; no exploration; homogeneous robots with a fixed payload.
- Threat. Medium for the narrower claim "learned decentralised allocation with carrying capacity under range-limited communication": this paper has all three. It does not discover tasks, and composition is fixed, so the protected sentence holds.

**R-WANGGOMB. Wang & Gombolay 2020 (graph attention scheduling; ScheduleNet)**
- Citation. Z. Wang, M. Gombolay, "Learning Scheduling Policies for Multi-Robot Coordination With Graph Attention Networks," IEEE Robotics and Automation Letters 5(3):4509-4516, 2020, DOI 10.1109/LRA.2020.3002198 (arXiv 1912.02059, whose arXiv title is "Learning to Dynamically Coordinate Multi-Robot Teams in Graph Attention Networks"). Companion: Z. Wang, M. Gombolay, "Heterogeneous Graph Attention Networks for Scalable Multi-Robot Scheduling with Temporospatial Constraints," Robotics: Science and Systems XVI (RSS 2020), DOI 10.15607/RSS.2020.XVI.094; journal version Z. Wang, C. Liu, M. Gombolay, Autonomous Robots 2021, DOI 10.1007/s10514-021-09997-2 (found by Crossref search; full record not checked).
- Verification. Crossref by DOI (RA-L and RSS); OpenAlex lists arXiv 1912.02059 as the open copy of the RA-L paper; RSS PDF from roboticsproceedings.org/rss16/p094.pdf. VERIFIED.
- Read. RA-L: problem statement (FT of Section III). RSS: AB and introduction.
- Decides. Schedules (task-to-robot assignment and order) under temporal and spatial constraints. The RSS model is named "ScheduleNet": "a novel heterogeneous graph attention network model, called ScheduleNet".
- Learned or engineered. Learned: imitation learning on small problems plus deep Q-learning (RA-L).
- Tasks. Known task set with durations and deadlines (simple temporal network).
- Communication. not stated (centralised scheduler).
- Execution. Centralised.
- Capacity. Not modelled.
- Team. RA-L: "robot agents that we assume are homogeneous in task completion"; RSS: heterogeneous robots.
- Evidence. Simulation; RA-L benchmarks include earliest deadline first and Gurobi.
- Difference from MASCOT. Known tasks, central scheduler, no loads. The RA-L paper places itself "under the XD (ST-SR-TA) category" of iTax.
- Threat. None.

**R-PARK. Park, Bakhtiyar, Park 2021 (a different "ScheduleNet", preprint)**
- Citation. J. Park, S. Bakhtiyar, J. Park, "ScheduleNet: Learn to solve multi-agent scheduling problems with reinforcement learning," arXiv 2106.03051 (2021). Preprint; no journal-ref on arXiv.
- Verification. arXiv API. VERIFIED as a preprint.
- Read. AB plus introduction.
- Decides. Next task for each agent in mTSP and job-shop scheduling.
- Learned or engineered. Learned: "a semi-MDP with episodic reward (makespan) ... a decentralized decision making policy that can be shared by all agents".
- Tasks. Known instances.
- Communication. not stated in the part read.
- Execution. Decentralised policy.
- Capacity. Not modelled.
- Team. Homogeneous salesmen (mTSP).
- Evidence. Simulation.
- Difference from MASCOT. Known tasks, no loads.
- Threat. None. Note the name clash with Wang & Gombolay's ScheduleNet (RSS 2020).

**R-RTAW. Agrawal, Bedi, Manocha 2023 (RTAW, warehouse)**
- Citation. A. Agrawal, A. S. Bedi, D. Manocha, "RTAW: An Attention Inspired Reinforcement Learning Method for Multi-Robot Task Allocation in Warehouse Environments," 2023 IEEE Int. Conf. on Robotics and Automation (ICRA 2023), pp. 1393-1399. DOI 10.1109/ICRA48891.2023.10161310. arXiv 2209.05738.
- Verification. Crossref by DOI; arXiv title search. VERIFIED.
- Read. AB plus introduction and the dynamic-task experiment description.
- Decides. Which pick-and-deliver task an available robot takes, to minimise total travel delay.
- Learned or engineered. Learned (attention-based RL).
- Tasks. Online: "new tasks are continuously generated and task is allocated to a robot as soon as it becomes available".
- Communication. not stated in the part read.
- Execution. not stated for allocation; combined with decentralised navigation.
- Capacity. Not modelled: robots are ST, "which execute only a single task at any given time"; "the variable load capacity of the robots" is named as future work.
- Team. Homogeneous; "scalable to thousands of robots".
- Evidence. Simulation; baselines "myopic pickup distance minimization (greedy) and regret based".
- Difference from MASCOT. Capacity one, known pick locations, no exploration.
- Threat. None. Shows "myopic pickup distance" greedy as the standard warehouse baseline.

**R-GOARIN. Goarin & Loianno 2024 (DGNN-GA)**
- Citation. M. Goarin, G. Loianno, "Graph Neural Network for Decentralized Multi-Robot Goal Assignment," IEEE Robotics and Automation Letters 9(5):4051-4058, 2024. DOI 10.1109/LRA.2024.3371254.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. One-to-one assignment of spatial goals to robots (linear sum assignment).
- Learned or engineered. Learned (heterogeneous graph neural network, DGNN-GA).
- Tasks. Known goal set.
- Communication. Restricted; the method "outperforms popular state-of-the art approaches in strictly restricted communication scenarios" and "does not rely on any initial conflict-free guess".
- Execution. Decentralised.
- Capacity. Not modelled (one-to-one matching).
- Team. not stated in the abstract.
- Evidence. Simulation and real-world experiments.
- Difference from MASCOT. Known goals, one goal per robot.
- Threat. None. Useful as the learned decentralised conflict-free assignment under restricted communication.

**R-IAOM. Long & Liang 2026 (IAOM)**
- Citation. Q. Long, L. Liang, "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for Dynamic Multi-Robot Cooperative Task Allocation," IEEE Robotics and Automation Letters 11(8):9120-9127, 2026. DOI 10.1109/LRA.2026.3703220.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB (publisher abstract through OpenAlex). No open copy found.
- Decides. "allocation, coalition formation, and congestion handling ... within a single framework".
- Learned or engineered. Learned (GAT-PPO on an "execution-aware intention graph"), coupled to a hybrid A* motion layer.
- Tasks. "multi-stage scout-rescue missions with unknown and evolving task demands". Whether scouts discover task locations is not stated in the abstract.
- Communication. not stated in the abstract.
- Execution. not stated in the abstract.
- Capacity. "residual demand" is tracked; robot carrying capacity not stated.
- Team. not stated in the abstract.
- Evidence. Simulation on "grid based urban rescue benchmarks"; up to about 20 % shorter makespan than the best baseline under abundant and normal resources.
- Difference from MASCOT. Unknown at abstract level beyond the absence of physical composition.
- Threat. Medium until read: "unknown and evolving task demands" plus learned allocation and coalitions is close to the protected sentence. Needs the full text (does a scout phase discover tasks, what communication is assumed).

**R-KWAN. Kwan, Qureshi, Fletcher, Laganier, Nockles, Walters 2025 (onboard mission replanning)**
- Citation. E. Kwan, R. Qureshi, L. Fletcher, C. Laganier, V. Nockles, R. Walters, "Onboard Mission Replanning for Adaptive Cooperative Multi-Robot Systems," IEEE Robotics and Automation Letters 10(12):13225-13232, 2025. DOI 10.1109/LRA.2025.3627093. arXiv 2506.06094.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Replanned multi-agent tours (a "Cooperative Mission Replanning Problem as a novel adaptation of multiple TSP").
- Learned or engineered. Learned (encoder/decoder RL).
- Tasks. Known, with replanning when agents "do not start at a single location".
- Communication. Motivated by avoiding "fragile or slow communication links to centralized compute"; model details not in the abstract.
- Execution. Onboard.
- Capacity. not stated.
- Team. Cooperative drones (example).
- Evidence. Within 10 % of LKH3 in 90 % of cases, "85-370 times faster on a Raspberry Pi".
- Difference from MASCOT. Known tasks; no loads.
- Threat. None. Relevant to MASCOT's onboard-Pi constraint only.

**R-PAULCAM. Paul & Chowdhury 2024 (covariant attention, time-bound and dynamic tasks)**
- Citation. S. Paul, S. Chowdhury, "Learning to Allocate Time-Bound and Dynamic Tasks to Multiple Robots Using Covariant Attention Neural Networks," Journal of Computing and Information Science in Engineering 24(9):091005, 2024. DOI 10.1115/1.4065883.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB (publisher abstract through OpenAlex; closed access).
- Decides. Assignment of tasks to robots, "efficiently and without conflicts".
- Learned or engineered. Learned (graph RL; covariant attention mechanism encoder, multi-head attention decoder).
- Tasks. "tasks that are known a priori and tasks added during run time".
- Communication. not stated in the abstract.
- Execution. not stated in the abstract.
- Capacity. "MRTA problems with time deadlines, robot ferry range constraints, and multi-trip settings"; payload not named in the abstract.
- Team. not stated in the abstract.
- Evidence. Simulation; on par with BiG-MRTA, "up to a 70-fold improvement in decision-making efficiency".
- Difference from MASCOT. Tasks are added by the mission, not found by the robots; no composition.
- Threat. Low.

**R-MRTAGENT. Pal, Chauhan, Baranwal 2025 (MRTAgent)**
- Citation. A. Pal, A. Chauhan, M. Baranwal, "Together We Rise: Optimizing Real-Time Multi-Robot Task Allocation using Coordinated Heterogeneous Plays," Proc. 24th Int. Conf. on Autonomous Agents and Multiagent Systems (AAMAS 2025), pp. 1586-1594. DOI 10.65109/MNXY5406. arXiv 2502.16079.
- Verification. Crossref by DOI (pages 1586-1594, 2025); arXiv abstract page (comment "Accepted to AAMAS 2025"). VERIFIED.
- Read. AB.
- Decides. Task selection and robot selection by two RL agents ("a dual-agent Reinforcement Learning (RL) framework inspired by self-play").
- Learned or engineered. Learned.
- Tasks. Online: "tasks emerge with specified start and end locations".
- Communication. not stated in the abstract.
- Execution. Centralised assignment (implied by a task-selection agent and a robot-selection agent; not stated as decentralised).
- Capacity. not stated (battery management is).
- Team. Warehouse robots.
- Evidence. Simulation.
- Difference from MASCOT. Exogenous warehouse orders, central assignment.
- Threat. None.

**R-KRNJAIC. Krnjaic et al. 2024 (hierarchical MARL for order picking)**
- Citation. A. Krnjaic, R. D. Steleac, J. D. Thomas, G. Papoudakis, L. Schäfer, A. W. K. To, K.-H. Lao, M. Cubuktepe, M. Haley, P. Börsting, S. V. Albrecht, "Scalable Multi-Agent Reinforcement Learning for Warehouse Logistics with Robotic and Human Co-Workers," 2024 IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS 2024), pp. 677-684. DOI 10.1109/IROS58592.2024.10802813. arXiv 2212.11498.
- Verification. Crossref by DOI (eleven authors); arXiv abstract page. VERIFIED.
- Read. AB plus introduction.
- Decides. Goals for worker agents (robots and human pickers), assigned by a learned manager.
- Learned or engineered. Learned: "a manager agent assigns goals to worker agents, and the policies of the manager and workers are co-trained".
- Tasks. Orders with order-lines in a warehouse (known locations).
- Communication. not stated in the part read.
- Execution. Hierarchical (central manager).
- Capacity. not stated in the part read.
- Team. Heterogeneous (robots and humans).
- Evidence. Simulation; beats "multiple established industry heuristics" on pick rate.
- Difference from MASCOT. Known item locations and a central manager.
- Threat. None.

### 3.5 Online allocation of discovered tasks, limited communication, decentralised claims

**R-ROSSANO. Rossano, Lim, How 2026 (AURA)**
- Citation. B. Rossano, J. Lim, J. P. How, "Uncertainty-Aware Multi-Robot Task Allocation With Strongly Coupled Inter-Robot Rewards," arXiv 2509.22469 (v3, Jul 2026); arXiv comment "accepted to IROS 2026".
- Verification. arXiv API and PDF. VERIFIED as arXiv; IROS 2026 proceedings entry UNVERIFIED.
- Read. FT (formulation, uncertainty model, baselines).
- Decides. Robot-to-task assignment, including support robots pre-positioned near tasks that may need an extra capability.
- Learned or engineered. Engineered: "a centralized auction-based algorithm that extends SSI".
- Tasks. Known set with uncertain requirements: P_j is "the probability that task j will require an additional capability" revealed T_j after arrival.
- Communication. not stated (centralised; Robust CBBA baseline "implement[ed] ... on a centralized node for fair comparison").
- Execution. Centralised.
- Capacity. Not modelled.
- Team. Heterogeneous (e.g. 4 search and 4 debris robots, 12 tasks).
- Evidence. Simulation; baselines CTAS, Robust CBBA, SGAT.
- Difference from MASCOT. Known tasks and a central auctioneer.
- Threat. None for strand 2.

**R-ACBBA. Johnson, Ponda, Choi, How 2011 (asynchronous CBBA)**
- Citation. L. Johnson, S. Ponda, H.-L. Choi, J. How, "Asynchronous Decentralized Task Allocation for Dynamic Environments," Infotech@Aerospace 2011, AIAA. DOI 10.2514/6.2011-1441.
- Verification. Crossref by DOI. VERIFIED (no page numbers in Crossref).
- Read. AB (OpenAlex).
- Decides. Task bundles per agent, as CBBA, with asynchronous messages.
- Learned or engineered. Engineered.
- Tasks. Dynamic environment; "asynchronous replan ... enables efficient updates to large changes in local situational awareness".
- Communication. "networked agents communicating through an asynchronous channel"; compares "global and local convergence in asynchronous consensus".
- Execution. Decentralised.
- Capacity. not stated in the abstract.
- Team. not stated in the abstract.
- Evidence. "A real-time software implementation using multiple agents communicating through the user datagram protocol (UDP)".
- Difference from MASCOT. Agents stay networked (asynchronously); MASCOT units can be out of contact for long periods.
- Threat. None.

**R-OTTE. Otte, Kuhlman, Sofge 2020 (auctions under limited communication)**
- Citation. M. Otte, M. J. Kuhlman, D. Sofge, "Auctions for multi-robot task allocation in communication limited environments," Autonomous Robots 44(3-4):547-584, 2020 (published online 29 Jan 2019). DOI 10.1007/s10514-019-09828-5. Precursor: M. Otte, M. Kuhlman, D. Sofge, "Multi-robot task allocation with auctions in harsh communication environments," 2017 Int. Symp. on Multi-Robot and Multi-Agent Systems (MRS), pp. 32-39, DOI 10.1109/MRS.2017.8250928.
- Verification. Crossref by DOI for both (journal: published-print March 2020, published-online 29 Jan 2019). VERIFIED.
- Read. Journal paper: MD (closed; no abstract in OpenAlex; Springer page needs a login redirect). Precursor: AB.
- Decides. Task allocation by auction when messages can be lost.
- Learned or engineered. Engineered. The precursor evaluates "the Sequential Auction, the Parallel Auction, and a generalization of the Prim Allocation Auction called the G-Prim Auction".
- Tasks. Precursor: "task valuations are random variables drawn from a distribution" or "tasks represent locations that must be visited".
- Communication. Precursor: "when the communication channel is lossy".
- Execution. Auctioneer and bidders.
- Capacity. not stated.
- Team. not stated in the abstract.
- Evidence. Precursor: closed-form expected performance and bounds.
- Difference from MASCOT. Lossy links to an auctioneer, not contact-only knowledge exchange; no loads.
- Threat. None. The standard citation for auctions under message loss; the journal text should be read before quoting any specific result.

**R-NANJ. Nanjanath & Gini 2010 (repeated auctions)**
- Citation. M. Nanjanath, M. Gini, "Repeated auctions for robust task execution by a robot team," Robotics and Autonomous Systems 58(7):900-909, 2010. DOI 10.1016/j.robot.2010.03.011.
- Verification. Crossref by DOI. VERIFIED.
- Read. MD (no abstract in OpenAlex; the open copy is behind a bot check).
- Remaining fields. not read. Cite only for "re-auctioning unfinished tasks during execution" after reading the paper.
- Threat. None.

**R-LOTT. Lott & Honary 2026 (benchmark under degraded communication, preprint)**
- Citation. J. Lott, V. Honary, "Decentralized Multi-Robot Task Allocation Under Degraded Communication: A Benchmark of Performance, Reliability, and Computation," arXiv 2609.13711 (12 Sep 2026). Preprint.
- Verification. arXiv abstract page and PDF. VERIFIED as a preprint.
- Read. AB.
- Decides. Benchmark of six decentralised allocators: "CBAA, ACBBA, PI, HIPC, DMCHBA, and DGA".
- Learned or engineered. Engineered allocators.
- Tasks. "Collaborative Visit (CV) scenario", "500 paired ten-target instances".
- Communication. "25 ideal and degraded communication conditions spanning Bernoulli loss, Gilbert-Elliott loss, and Rayleigh fading".
- Execution. Decentralised.
- Capacity. not stated.
- Team. not stated in the abstract.
- Evidence. Simulation. "In ten-target pre-allocation, HIPC and DMCHBA remained viable and stable in every tested condition, while ACBBA, PI, and DGA" lost viability in some.
- Difference from MASCOT. Known targets, no loads; degraded radio rather than contact-only exchange.
- Threat. None. Useful to justify that consensus allocators degrade when communication degrades.

**R-AZNAR. Aznar, Pujol, Díez 2026 (event-triggered consensus)**
- Citation. F. Aznar, M. Pujol, Á. Díez, "Event-triggered adaptive consensus for multi-robot task allocation," Computer Communications 251:108499, 2026. DOI 10.1016/j.comcom.2026.108499. arXiv 2604.06813.
- Verification. Crossref search (DOI, journal, year); arXiv journal-ref "Computer Communications, Volume 251, 2026, 108499". VERIFIED.
- Read. AB.
- Decides. Task allocation in a heterogeneous swarm; "communication for task negotiation is initiated only in response to significant events".
- Learned or engineered. Engineered (adaptive consensus, behaviour trees).
- Tasks. Dynamic environment.
- Communication. "communication-constrained environments".
- Execution. Decentralised.
- Capacity. not stated (energy models are).
- Team. Heterogeneous swarm.
- Evidence. Simulation; compared with a non-communicating reactive behaviour, simple information sharing, CBBA, periodic CBBA and Clustering-CBBA.
- Difference from MASCOT. Engineered consensus; no loads.
- Threat. None.

**R-BRAMBLETT. Bramblett, Peddi, Bezzo 2022 (exploration, rendezvous and task allocation)**
- Citation. L. Bramblett, R. Peddi, N. Bezzo, "Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in Unknown Environments with Limited Connectivity," 2022 IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS 2022), pp. 12706-12712. DOI 10.1109/IROS47612.2022.9981898.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. "Once a task is discovered, a multi-objective weighted sum optimization method is proposed for allocating tasks based on prioritization and expectation estimation."
- Learned or engineered. Engineered.
- Tasks. Discovered during exploration.
- Communication. No constant communication; rendezvous "to reconnect and share information gained during exploration".
- Execution. Decentralised behaviours.
- Capacity. not stated.
- Team. not stated in the abstract.
- Evidence. Simulation and "experiments with unmanned ground vehicles".
- Difference from MASCOT. Engineered, no loads, no composition.
- Threat. Low for strand 2 (it belongs to the exploration strand; one line in this paragraph).

### 3.6 Tasks that need several robots (only as needed to separate them from pure allocation)

**R-SHIBATA. Shibata, Jimbo, Odashima, Takeshita, Matsubara 2023**
- Citation. K. Shibata, T. Jimbo, T. Odashima, K. Takeshita, T. Matsubara, "Learning Locally, Communicating Globally: Reinforcement Learning of Multi-robot Task Allocation for Cooperative Transport," IFAC-PapersOnLine 56(2):11436-11443, 2023. DOI 10.1016/j.ifacol.2023.10.431. arXiv 2212.02692.
- Verification. Crossref by DOI. VERIFIED.
- Read. AB.
- Decides. Which object each robot transports and when to coordinate: "each robot selects one object among multiple objects with different and unknown weights".
- Learned or engineered. Hybrid: "predesigned dynamic task priorities with global communication" plus a learned distributed policy "that determines the timing for coordination".
- Tasks. Objects with unknown weights.
- Communication. Global for priorities; local observations for the learned part.
- Execution. Decentralised policy.
- Capacity. Each robot has a load capacity; heavy objects need several robots ("cannot transport an object whose weight exceeds the load capacity of robots observing the object").
- Team. not stated in the abstract.
- Evidence. Simulation (not stated in the abstract which).
- Difference from MASCOT. One object per robot or group, global priority broadcast, no exploration.
- Threat. Low.

**R-CTTAPF. Zhou, Bode, Hunt 2026 (CT-TAPF)**
- Citation. N. Zhou, N. W. F. Bode, E. R. Hunt, "Multi-Agent Cooperative Transportation: Optimal and Efficient Task Allocation and Path Finding," Proc. 25th Int. Conf. on Autonomous Agents and Multiagent Systems (AAMAS 2026). DOI 10.65109/WZSB2882. arXiv 2605.16097.
- Verification. Crossref by DOI (title, three authors, "Proceedings of the 25th International Conference on Autonomous Agents and Multiagent Systems"; no pages or year in the record). VERIFIED except pages.
- Read. AB.
- Decides. "team formation, task assignment, and collision-free pathfinding" for "large items that require multiple agents".
- Learned or engineered. Engineered (optimal CT-TCBS and task-centric suboptimal solvers).
- Tasks. Known.
- Communication. Not applicable (centralised solver).
- Execution. Centralised.
- Capacity. Items need several agents (MR tasks); per-agent load capacity not stated.
- Team. not stated in the abstract.
- Evidence. Simulation ("comprehensive empirical evaluation").
- Difference from MASCOT. Known items, central solver, teams formed per item.
- Threat. None.

**One-line pointers to other strands.** Dai, Bidwai, Sartoretti, ICRA 2024, pp. 16567-16573, DOI 10.1109/ICRA57147.2024.10611244 (Crossref VERIFIED), and Bezerra, dos Santos, Park, RA-L 10(9):9216-9223, 2025, DOI 10.1109/LRA.2025.3592080 (Crossref VERIFIED; from its text: new tasks "continuously spawn", each robot "shares its plan with other robots that are within its communication range", task allocation revision) decide coalitions for multi-robot tasks and belong to the coalition strand, as does HetMRTA (R-HETMRTA). Teamformer (N. Boehme, G. Hollinger, "Teamformer: Scalable Heterogeneous Multi-Robot Team Formation," ICRA 2026, pp. 495-502, DOI 10.1109/ICRA57385.2026.11696548, Crossref VERIFIED; abstract: "a scalable, decentralized transformer policy for dynamically forming heterogeneous teams of robots") belongs to the team-formation strand. Paul & Chowdhury's journal extension of CapAM (RAS 193:105085, 2025, DOI 10.1016/j.robot.2025.105085, Crossref VERIFIED, not read) and Lv, Lei, Yi's LIA_MADDPG for swarm dynamic task allocation (arXiv 2411.19526, preprint, AB) are noted but not recorded.

## 4 Errors found in the earlier notes

Checked against `research_notes/MASCOT 비교군 선행연구 조사/02_task_allocation_coalition.md` (note 02), note 04 in the same folder, the allocation parts of `reports/MASCOT 비교군 선행연구 조사.md` (report), and `research_notes/MASCOT 비교군 엄격 재검토/missed_works.md`. No wrong venue, year or author list was found among the allocation works the paper would cite; the problems are ambiguities, second-hand claims and unverified items.

1. **Two different "ScheduleNet" models.** Note 02 lists "ScheduleNet ... J. Park, S. Bakhtiyar, J. Park, arXiv 2106.03051". A different, peer-reviewed model with the same name exists: Wang & Gombolay, RSS 2020 ("a novel heterogeneous graph attention network model, called ScheduleNet", DOI 10.15607/RSS.2020.XVI.094), with the related RA-L 5(3):4509-4516, 2020 and an Autonomous Robots 2021 version. Park et al. is still an arXiv preprint with no journal-ref. Any sentence that says "ScheduleNet" must give the authors.
2. **Bono et al. was marked UNVERIFIED in note 04.** Now VERIFIED by Crossref: G. Bono, J. S. Dibangoye, O. Simonin, L. Matignon, F. Pereyron, IEEE T-ITS 22(12):7804-7813, 2021, DOI 10.1109/TITS.2020.3009289.
3. **CapAM and "capacity".** Note 02 is correct that CapAM handles single-robot tasks, but it does not say that CapAM's "robots with constrained work capacity" means a work rate ("spends a time of w_i/c_j"), not a payload, nor that it assumes "full observability of the task environment and peers' decisions" and broadcast. The word must not be read as carrying capacity.
4. **CBBA's 50 % bound is second-hand.** Note 02 attributes "a conflict-free solution with a guaranteed 50 % optimality" to CBBA "as summarised in Hunt et al. 2014". The CBBA abstract only says the converged solutions "exhibit provable worst-case performance" under "reasonable assumptions on the scoring scheme". Quote the bound only after reading it in Choi et al. 2009.
5. **Wei, Hindriks, Jonker 2016 was described from a search snippet** in note 04. Its bibliographic record is now VERIFIED (Applied Intelligence 45(2):383-401, 2016) but its content is still unread; nothing about capacity or communication should be claimed from it yet.
6. **iTax classification is still unchecked.** The report's terminology row and note 02 suggest MASCOT may fall into an iTax class with complex dependencies. The iTax definitions were again not readable in this session. Note: Wang & Gombolay's RA-L paper places its own problem "under the XD (ST-SR-TA) category", which shows how citing papers use iTax but is not a definition.
7. **Missing page numbers, now filled:** Dai, Bidwai, Sartoretti, ICRA 2024 pp. 16567-16573; Bezerra et al., RA-L 10(9):9216-9223, 2025; Ma et al., AAMAS 2017 pp. 837-845; Chen et al., RA-L 6(3):5816-5823, 2021.
8. **DISPATCH venue.** Still a preprint (arXiv 2511.17915v4, 22 Jan 2026, no journal-ref), as note A said. The online-assignment variant "operates under full centralized communication"; only EG-MARL is range-limited. Earlier notes describe the communication correctly, but any citation should say which variant.
9. **CommHG nuance (missed_works R11).** "Released task locations and announced attributes are public", but robots also "sense nearby tasks"; "no exploration" remains a fair summary.
10. **Author-order conflict for Nazari et al.** (not in the earlier notes, recorded here so it is not reintroduced): proceedings metadata and arXiv give Nazari, Oroojlooy, Snyder, Takáč; the PDF header prints Nazari, Oroojlooy, Takáč, Snyder.

## 5 Works the earlier notes missed

Ordered by relevance to decision (2). All are recorded in section 3.

- **Delivery timing and capacity, learned:** Nazari et al., NeurIPS 2018 (refill decisions, including a stochastic VRP with arriving customers); Kool et al., ICLR 2019 (depot is an action); Li et al., T-Cybernetics 2022 (heterogeneous capacities); Zong et al., AAAI 2022 (MAPDP); Zou et al., AAAI 2026 (MAPT, volume capacity, requests revealed online); Bogyrbayeva et al., T-ITS 2024 (survey).
- **Delivery timing and capacity, engineered:** Claes et al., AAMAS 2017 (decentralised MCTS with a pick-up limit and CLEAR LOAD); Farinelli et al., AAMAS 2020 and Contini & Farinelli, RAS 2021 (multi-item MAPD); Çilden & Polat, KBS 2025 and ICAART 2026 (capacitated lifelong MAPD, nearest-pickup baseline); Ghassemi & Chowdhury, RAS 2022 with the MRS 2019 precursor (payload Q, return rule); Qiu et al. 2024 (CBPA, preprint).
- **Learned robot allocation with capacity or limited communication:** Paul et al., ICRA 2023 (payload, range-limited exchange); Paul & Chowdhury, JCISE 2024 (tasks added during run time, multi-trip); Goarin & Loianno, RA-L 2024 (decentralised GNN assignment under restricted communication); Wang & Gombolay, RA-L 2020 and RSS 2020 (ScheduleNet); RTAW, ICRA 2023; MRTAgent, AAMAS 2025; Krnjaic et al., IROS 2024.
- **Communication-limited allocation:** Otte et al., Autonomous Robots 2020 (+ MRS 2017); Lott & Honary 2026 (preprint benchmark); Aznar et al., Computer Communications 2026; Nanjanath & Gini, RAS 2010 (MD only).
- **Canon not in the earlier notes:** Gerkey & Matarić 2002 ("Sold!"); Lagoudakis et al., RSS 2005; Bullo et al., Proc. IEEE 2011; Lerman et al., IJRR 2006; OR roots (Dantzig & Ramser 1959; Savelsbergh & Sol 1995; Berbeglia et al. 2010; Pillac et al. 2013; Toth & Vigo 2014).
- **Discovery plus allocation, engineered:** Dadvar et al., Complexity 2021 (hunters and gatherers).
- **Verified but not recorded (one line each).** Nunes, Manner, Mitiche, Gini, "A taxonomy for task allocation problems with temporal and ordering constraints," RAS 90:55-70, 2017, DOI 10.1016/j.robot.2016.10.008 (Crossref, MD). Chakraa, Guérin, Leclercq, Lefebvre, "Optimization techniques for Multi-Robot Task Allocation problems: Review on the state-of-the-art," RAS 168:104492, 2023 (Crossref, MD). Athira K A, Divya Udayan J, U. Subramaniam, "A Systematic Literature Review on Multi-Robot Task Allocation," ACM Computing Surveys 57(3):1-28, 2024, DOI 10.1145/3700591 (Crossref, AB). Nguyen et al., "Task Allocation for Autonomous Machines using Computational Intelligence and Deep Reinforcement Learning," arXiv 2508.20688 (comment: accepted to IEEE SMC 2025; AB not read). Sullivan, Grainger, Cazzolato, "Sequential single-item auction improvements for heterogeneous multi-robot routing," RAS 115:130-142, 2019 (Crossref, MD). Agrawal, Hariharan, Bedi, Manocha, "DC-MRTA: Decentralized Multi-Robot Task Allocation and Navigation in Complex Environments," arXiv 2209.02865 (journal-ref IROS-2022; MD). Zhu, Xu, Guo, Lin, "The Combined Problem of Online Task Assignment and Lifelong Path Finding in Logistics Warehouses: Rule-Based Systems Matter," EPTCS 439:167-187, 2026 (ICLP 2025; arXiv 2502.07332; MD). Gaber, Alharbi, Gammelli, Zardini, "GRAND: Guidance, Rebalancing, and Assignment for Networked Dispatch in Multi-Agent Path Finding," arXiv 2512.03194 (preprint; MD). Shah, Park, Choi, "Neural ATTF," arXiv 2504.15130 (preprint; AB). Lv, Lei, Yi, LIA_MADDPG, arXiv 2411.19526 (preprint; AB). Paul & Chowdhury, RAS 193:105085, 2025 (CapAM journal extension; MD).

## 6 Search log

Tool: a scratchpad script (`verify.py`) that queries api.crossref.org/works/DOI, the Crossref bibliographic search, and the arXiv export API, and prints title, authors, venue, volume, issue, pages and year as the source gives them.

Batch V1 (2026-11-14, Crossref by DOI), all VERIFIED: Gerkey & Matarić IJRR 23(9):939-954, 2004; Korsah, Stentz, Dias IJRR 32(12):1495-1512, 2013; Dias, Zlot, Kalra, Stentz Proc. IEEE 94(7):1257-1270, 2006; Choi, Brunet, How T-RO 25(4):912-926, 2009; Gerkey & Matarić "Sold!" T-RA 18(5):758-768, 2002; Nunes, Manner, Mitiche, Gini RAS 90:55-70, 2017; Bullo, Frazzoli, Pavone, Savla, Smith Proc. IEEE 99(9):1482-1504, 2011; Lerman, Jones, Galstyan, Matarić IJRR 25(3):225-241, 2006; Chakraa, Guérin, Leclercq, Lefebvre RAS 168:104492, 2023; Johnson, Ponda, Choi, How Infotech@Aerospace 2011, DOI 10.2514/6.2011-1441; Otte, Kuhlman, Sofge Autonomous Robots 44(3-4):547-584 (Crossref "issued" 2019); Dantzig & Ramser Management Science 6(1):80-91, 1959; Toth & Vigo (eds.) Vehicle Routing, SIAM 2014, DOI 10.1137/1.9781611973594 (Crossref lists no editors, see record); Savelsbergh & Sol Transportation Science 29(1):17-29, 1995; Berbeglia, Cordeau, Laporte EJOR 202(1):8-15, 2010; Pillac, Gendreau, Guéret, Medaglia EJOR 225(1):1-11, 2013; Chen, Alonso-Mora, Bai, Harabor, Stuckey RA-L 6(3):5816-5823, 2021; Joe & Lau ICAPS 30:394-402, 2020.
- A DOI typed from memory for Nanjanath & Gini (10.1016/j.robot.2010.02.007) resolved to an unrelated stereo-vision paper. The correct DOI, found by Crossref search, is 10.1016/j.robot.2010.03.011. Every DOI below was found by search, not typed from memory.

Batch V2 (Crossref search, then Crossref by DOI, and arXiv API), VERIFIED unless noted: Nanjanath & Gini RAS 58(7):900-909, 2010; Ghassemi & Chowdhury RAS 147:103905, 2022; Wei, Hindriks, Jonker Applied Intelligence 45(2):383-401, 2016; Bono, Dibangoye, Simonin, Matignon, Pereyron T-ITS 22(12):7804-7813, 2021; Wang & Gombolay RA-L 5(3):4509-4516, 2020; Wang & Gombolay RSS XVI 2020, DOI 10.15607/RSS.2020.XVI.094; Bogyrbayeva, Meraliyev, Mustakhov, Dauletbayev T-ITS 25(6):4754-4772, 2024; Li, Ma, Gao, Cao, Lim, Song, Zhang T-Cybernetics 52(12):13572-13585, 2022; Agrawal, Bedi, Manocha ICRA 2023 pp. 1393-1399; Goarin & Loianno RA-L 9(5):4051-4058, 2024; Lagoudakis et al. RSS I 2005, DOI 10.15607/RSS.2005.I.045; Sullivan, Grainger, Cazzolato RAS 115:130-142, 2019; Kwan et al. RA-L 10(12):13225-13232, 2025; Paul, Ghassemi, Chowdhury ICRA 2022 pp. 8815-8822; Dai, Rai, Chiun, Cao, Sartoretti RA-L 10(3):2654-2661, 2025; Dai, Bidwai, Sartoretti ICRA 2024 pp. 16567-16573; Long & Liang RA-L 11(8):9120-9127, 2026; Bezerra, dos Santos, Park RA-L 10(9):9216-9223, 2025. arXiv API: Park, Bakhtiyar, Park 2106.03051 (no journal-ref); Liu, Mohanty, Ondula, Krishnamachari 2511.17915v4 (no journal-ref); Yuan, Wang, Yang, Min 2609.32935v1; Rossano, Lim, How 2509.22469v3 (comment "accepted to IROS 2026"); Kwon et al. 2010.16011 (comment "Accepted at NeurIPS 2020"); Kool, van Hoof, Welling 1803.08475 (comment "Accepted at ICLR 2019"); Nazari, Oroojlooy, Snyder, Takáč 1802.04240 (no venue in arXiv); Lin, Li, Szenher, Englot 2610.15237 (comment SSRR 2026); Ma, Li, Kumar, Koenig 1705.10868 (comment "In AAMAS 2017"). Zong et al. MAPDP (AAAI 2022, DOI 10.1609/aaai.v36i9.21236 found by search) returned HTTP 429 on the DOI call; retried later and VERIFIED (AAAI 36(9):9980-9988).

Batch V3 (Crossref, arXiv abstract pages, OpenAlex abstracts): Claes et al. AAMAS 2017 pp. 492-500 (DOI 10.65109/SBJB8939) and Claes et al. AAMAS 2015 pp. 881-890 (DOI 10.65109/EYXA7182, not recorded); Çilden & Polat KBS 329:114281, 2025 and ICAART 2026 pp. 1009-1016; Athira K A et al. ACM CSUR 57(3), 2024; Paul et al. ICRA 2023 pp. 5779-5785; Teamformer ICRA 2026 pp. 495-502; Paul & Chowdhury RAS 193:105085, 2025; Shibata et al. IFAC-PapersOnLine 56(2):11436-11443, 2023; Bramblett et al. IROS 2022 pp. 12706-12712; Dadvar et al. Complexity 2021:9087250; Zou et al. AAAI 2026 (DOI 10.1609/aaai.v40i19.38700); Aznar et al. Computer Communications 251:108499, 2026; Farinelli et al. AAMAS 2020 pp. 1843-1845 (DOI 10.65109/NNWY2634); Contini & Farinelli RAS 146:103871, 2021; Otte et al. MRS 2017 pp. 32-39; Otte et al. 2020 published-print March 2020, online 29 Jan 2019; Ma et al. AAMAS 2017 pp. 837-845 (DOI 10.65109/TNMO6004); Pal et al. AAMAS 2025 pp. 1586-1594; Krnjaic et al. IROS 2024 pp. 677-684; Zhou, Bode, Hunt AAMAS 2026 (DOI 10.65109/WZSB2882, no pages); Paul & Chowdhury JCISE 24(9):091005, 2024; Nazari et al. NeurIPS 2018 (proceedings page, volume 31). arXiv abstract pages: 2303.08933, 1912.07521, 2511.17435, 2212.11498, 2512.03194, 2609.13711, 2604.06813, 2502.07332, 2209.02865, 2508.20688, 1907.04394, 2412.10087, 2502.16079, 2504.15130, 2411.19526.

Full texts read in this session (pdftotext on PDFs from arXiv, roboticsproceedings.org, ifaamas.org, papers.neurips.cc, marmotlab.org, a TAMU course page, Hindawi via arXiv): Kool, Nazari (arXiv and NeurIPS first page), CapAM, Chen et al., Ma et al., Lagoudakis et al., HetMRTA (re-check), DISPATCH, Rossano et al., Claes et al. 2017, Paul et al. 2023, Ghassemi et al. 2019, Farinelli et al. 2020, MAPT (problem definition), Gerkey & Matarić 2004 (taxonomy sections). Partial reads (introduction or setting only): Lin et al., CommHG, RTAW, Wang & Gombolay RA-L and RSS, Park et al., Krnjaic et al., Dadvar et al., Lerman et al., Qiu et al., Lott & Honary, Li et al. (HCVRP).

Search rounds (WebSearch unless stated):
- Round 1. "multi-robot task allocation carrying capacity reinforcement learning pickup multiple items 2025" returned Shida et al. (SII 2025), Paul et al. 2303.08933, Shibata et al., DC-MRTA, a warehouse RL paper in FAIA (not followed). "survey multi-robot task allocation learning-based methods 2025" returned Nguyen et al. 2508.20688, the ACM CSUR review, Meseguer Valenzuela 2501.08726 and a 2026 game-theory survey (not followed). "decentralized task allocation intermittent communication multi-robot 2025 RA-L" returned Lott & Honary, CoCoPlan (exploration strand), Aznar et al., a UMD news item on SDPbA/TSPbA (not verified, no paper found). "multi-agent pickup and delivery reinforcement learning task assignment lifelong 2024 2025" returned GRAND, Zhu et al. (ICLP 2025), Çilden & Polat, Neural ATTF.
- Round 2. "multi-robot foraging carrying capacity when to return to nest ..." returned an AAMAS 2015 continuous-foraging paper with carrying capacity (aamas2015 p1325; title and authors not identified, NOT recorded), an energy-aware foraging preprint 1906.01957 (not verified) and a multiple-depot foraging paper (not verified). "multi-agent reinforcement learning dynamic stochastic vehicle routing multiple vehicles capacity asynchronous decisions" returned Bono et al., MAPT, a MARL VRP environment library 2411.14411 (not recorded). "warehouse order picking robots multi-agent reinforcement learning capacity items Krnjaic" returned Krnjaic et al. "multi-robot task allocation unknown task locations discovered during exploration capacity delivery depot" returned Dadvar et al. and the Claes et al. warehouse-commissioning line.
- Round 3 (full texts of canonical works). Korsah et al.: no open PDF (CMU page lists none). Gerkey & Matarić 2004: TAMU course copy. CBBA: MIT DSpace copy behind a bot check. Ghassemi & Chowdhury: no arXiv version of the RAS paper; found the MRS 2019 precursor 1907.04394 and Qiu et al. 2412.10087.
- Round 4. Otte et al.: no open copy; found the MRS 2017 precursor. "ICRA 2026 OR IROS 2025 OR CoRL 2025 learned multi-robot task allocation pickup delivery capacity decentralized arXiv" returned MRTAgent (AAMAS 2025) and Farinelli et al. (AAMAS 2020). "multi-robot object collection unknown locations capacity return to base reinforcement learning decentralized 2025 2026 arXiv" returned nothing that matches (resource-budget informative path planning 2409.16967 and DeReCo 2603.08111 transport control, both out of scope). Nanjanath & Gini: only the thesis copy and the IAS 2006 paper.
- Round 5. IAOM: no open copy; returned Paul & Chowdhury JCISE 2024 and LIA_MADDPG.
- Stop. Stopped on the record-count rule (54 recorded, above the target of about 40). Rounds 4 and 5 still added relevant works (Farinelli et al., Paul & Chowdhury 2024), so the "two empty rounds" rule was not met; a further round on AAMAS and ICRA 2025-2026 capacitated pickup-and-delivery learning could still add items.
- Blocked or unusable. dblp API (non-JSON, then HTTP 429); arXiv export API (HTTP 429 after two calls, replaced by arXiv abstract pages); Springer article pages (login redirect); MIT DSpace, UMN Conservancy and ScienceDirect accepted-manuscript links (bot checks); WebFetch cannot parse PDFs (PDFs were saved and read with pdftotext instead); Semantic Scholar not used.

## 7 Sentences the paper could write about this strand

Written to the paper's style rules (no em dash, colon or semicolon in paper text, conventional terms). Citation keys refer to the records in section 3.

1. Multi-robot task allocation is classified by whether a robot executes one or several tasks at a time, whether a task needs one or several robots, and whether assignment is instantaneous or time-extended, and later taxonomies add interrelated utilities and constraints. [R-GM04 Gerkey & Matarić 2004, R-ITAX Korsah et al. 2013]
2. Engineered allocators assign tasks by auctions and consensus or by greedy self-assignment from a shared task list, and capacitated pickup and delivery extends these rules to robots that carry several items per trip, where assigning the nearest pickup is the usual baseline. [R-SOLD Gerkey & Matarić 2002, R-LAG Lagoudakis et al. 2005, R-DIAS Dias et al. 2006, R-CBBA Choi et al. 2009, R-MAPD Ma et al. 2017, R-CMAPD Chen et al. 2021, R-FARINELLI Farinelli et al. 2020 and Contini & Farinelli 2021, R-CILDEN Çilden & Polat 2025]
3. When a carrier goes back to the depot, to unload what it collected or to reload, is set by fixed conditions such as an empty load or low range in several robot allocators, is planned online in warehouse commissioning, and is one of the actions of learned routing policies. [R-GHASSEMI Ghassemi & Chowdhury 2022 and its 2019 precursor, R-PAULCT Paul et al. 2023, R-CLAES17 Claes et al. 2017, R-NAZ Nazari et al. 2018, R-KOOL Kool et al. 2019]
4. Learned allocators now handle carrying capacity, decentralised decisions with range-limited communication, and tasks that appear during the mission, but each assumes known or externally announced tasks, a central scheduler or global information, or one task per robot. [R-NAZ, R-KOOL, R-HCVRP Li et al. 2022, R-MAPT Zou et al. 2026, R-CAPAM Paul et al. 2022, R-PAULCT Paul et al. 2023, R-GOARIN Goarin & Loianno 2024, R-HETMRTA Dai et al. 2025, R-DISPATCH Liu et al. 2025 (preprint)]
5. In online routing and pickup and delivery a new task is generated by an outside process, whereas in our problem a box becomes a task only when a unit sees it, and claims spread only between units within radio range or docked together, unlike consensus and auction methods that assume a network, even a lossy or asynchronous one. [R-BULLO Bullo et al. 2011, R-BCL10 Berbeglia et al. 2010, R-PILLAC13 Pillac et al. 2013, R-MAPD Ma et al. 2017, R-ACBBA Johnson et al. 2011, R-OTTE Otte et al. 2020]

Assumptions-table row group for this strand (from the table in section 2): rows "task knowledge" (known, externally revealed over time, discovered by the team's own sensing), "communication" (network or broadcast, lossy or asynchronous network, range-limited exchange or docking), "capacity" (none, item count, volume or bay length), "return timing" (fixed rule, online planning, learned), "execution" (central, shared token or consensus, independent decisions). MASCOT's entries are discovered, range-limited exchange or docking, bay length, learned, independent decisions. The split that matters: the recorded works with discovered tasks (R-DISPATCH, R-DADVAR, R-BRAMBLETT) model no load, and the recorded works with a load (R-PAULCT, R-CLAES17, R-GHASSEMI, R-MAPT, R-NAZ, R-KOOL, the capacitated MAPD line) have known or externally revealed tasks. R-PAULCT shares the most entries with MASCOT (range-limited exchange, payload capacity, independent asynchronous decisions, and the depot as an action), but its tasks are known.
