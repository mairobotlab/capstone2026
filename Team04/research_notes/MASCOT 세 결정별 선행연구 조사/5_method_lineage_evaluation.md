# Method lineage and evaluation practice (strand 5 of 5), survey date 2026-11-14

Status: COMPLETE (2026-11-14). Verification codes: VERIFIED = bibliographic fields copied in this session from the DOI record (Crossref) or the publisher, proceedings or arXiv page. "Read" names the sections whose passages were read in this session. UNVERIFIED = the source could not be opened, with the missing fields named. Keys (TG96, AGG14, ...) are defined in Sec. 3.0 and the records.

## 1 Summary in ten lines

1. **Closest named relative: AggreVaTe** (Ross & Bagnell 2014, arXiv preprint; deep version AggreVaTeD, ICML 2017). Missions are played with the learner, an action is explored at a decision, the expert (here the hand-designed base policy) finishes the episode, its cost-to-go is regressed, and data are aggregated (AGG14 Sec. 2).
2. **How the recipe differs from it.** It branches every option from a copied state with common random numbers (TRPO vine, PEGASUS) instead of one sampled action. It regresses the advantage over the base action (regret-weighted, as in DPI). The network sees the unit's own map while rollouts start from the full state (asymmetric training). It adds five-network unanimity for the dock/split decision.
3. **Place in the rollout lineage.** It is one distilled policy-improvement step over the base policy (TG96, NDP96 Sec. 6.1.3, BTW97, ROLL20), not iterated API (LP03, FYG04/06, LGM16), because the continuation is never replaced. LOLS (ICML 2015, Table 1) marks this roll-in/roll-out pairing "Not locally opt.".
4. **Closest multi-robot uses.** Bhattacharya et al. (CoRL 2020, journal version IEEE T-RO 40:2003-2023, 2024), Weber et al. (AAMAS 2024, decentralised, local radius, robots), Garces et al. (ICRA 2023), Riviere et al. (RA-L 2021).
5. **No cost improvement guarantee applies.** It needs exact evaluation, a belief state shared by all agents and ordered, communicated choices (B21). Bhattacharya et al. state it "does not hold" under imperfect communication. API is not monotone (LP03), and decentralised rollout beat its base only above a "critical sensing radius" (WGPBR24).
6. **Ensemble unanimity** belongs to safe policy improvement (SPIBB19, HCPI15) and pessimistic Q-ensembles (EDAC21), but carries none of their guarantees. **Why not policy gradient:** MEI20b ("softmax gravity well") and MEI21 (positive failure probability with sampled gradients), plus MEI20a and LWCC23.
7. **Options and macro-actions.** SPS99, AKKH19, XTA22. No formal model was found for deciders that merge by their own choice. The nearest are a MacDec-POMDP over the fixed module set and open agent systems (ESDS20).
8. **Evaluation.** Loss to the per-setting best rule is the virtual-best-solver comparison of algorithm selection (ASLIB16, KHNT19, LRK19), and the worst setting is Savage's minimax regret (as cited by PAIRED20). Pre-registration has NOSEK18 and PREREG21, single use of test worlds has DWORK15, CT10 and COBBE19. No robotics pre-registration precedent was found.
9. **Hardness.** Dec-POMDP NEXP-complete (BGIZ02). Coalition structure generation NP-complete (SLASTE99). Vehicle routing NP-hard (LRK81, with DR59).
10. **Earlier-notes errors.** A claimed planner guarantee over the base rule (E1, E16). LOLS named as closest instead of AggreVaTe (E5). Mei 2020 alone as the PG argument (E9). T-RO version missing (E4). Still unverifiable: Gumbel MuZero's text, BTW97 and Savage 1951 full texts, and LP03's page numbers.

## 2 Ingredient-to-citation table

| # | Ingredient or protocol element | Best one or two citations | Optional or supporting | Note |
|---|---|---|---|---|
| R1 | Improve a hand-designed base policy by simulating each option and following the base policy (rollout) | TG96, NDP96 Sec. 6.1.3 | BTW97 (deterministic conditions, via ROLL20), ROLL20 | Name "rollout" from TG96 (ROLL20 footnote) |
| R2 | Play missions with the current policy and aggregate decisions (learner roll-in) | AGG14, DAGGER11 | GUO14 (interleaved) | |
| R3 | Copy the simulator state at a decision and branch every option | TRPO15 (vine), LP03 (rollouts per action) | AGG14 (one sampled action) | |
| R4 | Four rollouts per option with common random numbers | PEG00, TRPO15 | GY92 (when CRN provably helps), ROLL20 Sec. 2.2, DL08 (allocating rollouts), LGM16 (rollout count in the bound) | |
| R5 | Continue with the base policy to the end (fixed reference roll-out) | AGG14, LOLS15 (limit: not locally optimal) | ATB17 Sec. 7 | |
| R6 | Regress the advantage (seconds saved against the base action) | LGM16 (regret-weighted loss), GUO14 (regression on planner action values) | AGGD17 | |
| R7 | Network input is the unit's own observation while rollouts use the full state | PINTO18, A2D21 (pitfall when imitating) | RHAC21, LBC19 (bibliographic only) | PINTO18 content not read |
| R8 | Act greedily on the Q-network and repeat | NDP96 (policy improvement), LP03 (API, not monotone) | BKBGB20 (API with networks for robot teams) | One improvement step, not iterated API |
| R9 | Five-network ensemble, switch only on unanimity | SPIBB19, EDAC21 | HCPI15, DE17 | Heuristic, no guarantee |
| R10 | Three decisions trained one after another, earlier ones frozen | B21 (agent-by-agent PI reaches a component-wise optimum) | none | Analogy only |
| R11 | Decisions at event times on engineered skills (options, macro-actions) | SPS99, AKKH19 | XTA22, XHA19 | |
| R12 | Deciders that merge and split | AKKH19 (fixed agent set) with ESDS20 (agent openness) | MAPOCA21 | No exact formal model found |
| R13 | Why rollouts of every option instead of policy gradient | MEI20b, MEI21 | MEI20a, LWCC23 | |
| R14 | Search or rollout improvement distilled into a network (context) | ATB17, AGZ17 | GUMBEL22 (bibliographic only), SEARN09 | |
| R15 | Learning on top of a hand-designed controller (robotics framing) | RPL18, JOH19 | JSRL23, HURL21 | Continuous residuals, not option switches |
| R16 | Earlier multi-robot uses of rollout or API | BKBGB20/BKBGB24, WGPBR24 | GBGB23, RHAC21, S01 and GOT13 (OR) | |
| P1 | Loss to the best rule of each setting | ASLIB16, KHNT19 | RICE76, SATZ08 (bibliographic only) | Per setting, not per instance |
| P2 | Best single rule over all settings, share of gap closed | KHNT19, LRK19 | | |
| P3 | Worst setting (minimax regret) | SAV51 (via PAIRED20), PAIRED20 | | Read SAV51 before quoting it |
| P4 | Mean over settings | LRK19 (average remaining gap) | KHNT19 | |
| P5 | Regret-based environment design (context only) | PAIRED20, PLR21 | | PLR scores by TD-error |
| P6 | Hypotheses, predictions and pass criteria written before the run | NOSEK18, PREREG21 | VAC26 (not recommended) | Internal, not venue-registered |
| P7 | Frozen, never-used test worlds | DWORK15, CT10 | COBBE19 | |
| P8 | Failed predictions reported as they are | PREREG21, NOSEK18 | | |
| P9 | Seeds and statistics (context) | GORSANE22, AGARWAL21 | | Content from notes 05 |
| H1 | Dec-POMDP hardness | BGIZ02 | GZ04 | |
| H2 | Coalition structure hardness | SLASTE99 | | |
| H3 | Capacitated routing hardness | LRK81, DR59 | TV14 | DR59 and TV14 not read |

## 3 Full records

### 3.0 Bibliographic register (fields copied from the registry or proceedings page named; passages are in 3.1 onward)

Crossref = api.crossref.org/works/DOI record. PMLR = proceedings.mlr.press volume index. NeurIPS = proceedings.neurips.cc paper page (citation_* meta). Pages missing on NeurIPS pages before 2020 are left blank, not filled from memory.

| Key | Citation as verified | Source |
|---|---|---|
| BTW97 | D. P. Bertsekas, J. N. Tsitsiklis, C. Wu, "Rollout Algorithms for Combinatorial Optimization," Journal of Heuristics 3(3):245-262, 1997. DOI 10.1023/A:1009635226865 | Crossref |
| TG96 | G. Tesauro, G. Galperin, "On-line Policy Improvement using Monte-Carlo Search," Advances in Neural Information Processing Systems 9 (NIPS 1996) | NeurIPS page (no pages in meta) |
| DL08 | C. Dimitrakakis, M. G. Lagoudakis, "Rollout sampling approximate policy iteration," Machine Learning 72(3):157-171, 2008. DOI 10.1007/s10994-008-5069-3 | Crossref |
| FYG06 | A. Fern, S. Yoon, R. Givan, "Approximate Policy Iteration with a Policy Language Bias: Solving Relational Markov Decision Processes," JAIR 25:75-118, 2006. DOI 10.1613/jair.1700 | Crossref |
| B11 | D. P. Bertsekas, "Approximate policy iteration: a survey and some new methods," Journal of Control Theory and Applications 9(3):310-335, 2011. DOI 10.1007/s11768-011-1005-3 | Crossref |
| B21 | D. Bertsekas, "Multiagent Reinforcement Learning: Rollout and Policy Iteration," IEEE/CAA Journal of Automatica Sinica 8(2):249-272, 2021. DOI 10.1109/JAS.2021.1003814 | Crossref |
| BKBGB20 | S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, "Multiagent Rollout and Policy Iteration for POMDP with Application to Multi-Robot Repair Problems," Proc. 2020 Conference on Robot Learning, PMLR 155:1814-1828 | PMLR |
| BKBGB24 | S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, "Multiagent Reinforcement Learning: Rollout and Policy Iteration for POMDP With Application to Multirobot Problems," IEEE Transactions on Robotics 40:2003-2023, 2024. DOI 10.1109/TRO.2023.3347128 | Crossref |
| BBWGB20 | S. Bhattacharya, S. Badyal, T. Wheeler, S. Gil, D. Bertsekas, "Reinforcement Learning for POMDP: Partitioned Rollout and Policy Iteration With Application to Autonomous Sequential Repair Problems," IEEE RA-L 5(3):3967-3974, 2020. DOI 10.1109/LRA.2020.2978451 | Crossref |
| GBGB23 | D. Garces, S. Bhattacharya, S. Gil, D. Bertsekas, "Multiagent Reinforcement Learning for Autonomous Routing and Pickup Problem with Adaptation to Variable Demand," ICRA 2023, pp. 3524-3531. DOI 10.1109/ICRA48891.2023.10161067 | Crossref |
| GBBG24 | D. Garces, S. Bhattacharya, D. Bertsekas, S. Gil, "Approximate Multiagent Reinforcement Learning for On-Demand Urban Mobility Problem on a Large Map," ICRA 2024, pp. 6843-6849. DOI 10.1109/ICRA57147.2024.10611063 | Crossref |
| WGPBR24 | J. W. Weber, D. R. Giriyan, D. R. Parkar, D. P. Bertsekas, A. W. Richa, "Distributed Online Rollout for Multivehicle Routing in Unmapped Environments," AAMAS 2024, pp. 1910-1918 | Crossref record under DOI 10.65109/rgus1716 carries a wrong container title ("Third ... AAMAS"); venue must be taken from the IFAAMAS page (see record) |
| S01 | N. Secomandi, "A Rollout Policy for the Vehicle Routing Problem with Stochastic Demands," Operations Research 49(5):796-802, 2001. DOI 10.1287/opre.49.5.796.10608 | Crossref |
| GOT13 | J. C. Goodson, J. W. Ohlmann, B. W. Thomas, "Rollout Policies for Dynamic Solutions to the Multivehicle Routing Problem with Stochastic Demand and Duration Limits," Operations Research 61(1):138-154, 2013. DOI 10.1287/opre.1120.1127 | Crossref |
| BAHZ09 | D. S. Bernstein, C. Amato, E. A. Hansen, S. Zilberstein, "Policy Iteration for Decentralized Control of Markov Decision Processes," JAIR 34:89-132, 2009. DOI 10.1613/jair.2667 | Crossref |
| BHV08 | B. Bethke, J. P. How, J. Vian, "Group health management of UAV teams with applications to persistent surveillance," American Control Conference 2008, pp. 3145-3150. DOI 10.1109/ACC.2008.4586976 | Crossref |
| AMATO15 | C. Amato, G. Konidaris, G. Cruz, C. A. Maynor, J. P. How, L. P. Kaelbling, "Planning for decentralized control of multiple robots under uncertainty," ICRA 2015, pp. 1241-1248. DOI 10.1109/ICRA.2015.7139350 | Crossref |
| RHAC21 | B. Riviere, W. Hönig, M. Anderson, S.-J. Chung, "Neural Tree Expansion for Multi-Robot Planning in Non-Cooperative Environments," IEEE RA-L 6(4):6868-6875, 2021. DOI 10.1109/LRA.2021.3096758 | Crossref |
| SPS99 | R. S. Sutton, D. Precup, S. Singh, "Between MDPs and semi-MDPs: A framework for temporal abstraction in reinforcement learning," Artificial Intelligence 112(1-2):181-211, 1999. DOI 10.1016/S0004-3702(99)00052-1 | Crossref |
| AKKH19 | C. Amato, G. Konidaris, L. P. Kaelbling, J. P. How, "Modeling and Planning with Macro-Actions in Decentralized POMDPs," JAIR 64:817-859, 2019. DOI 10.1613/jair.1.11418 | Crossref |
| XTA22 | Y. Xiao, W. Tan, C. Amato, "Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning," NeurIPS 35, pp. 4385-4400, 2022 | NeurIPS |
| XHA19 | Y. Xiao, J. Hoffman, C. Amato, "Macro-Action-Based Deep Multi-Agent Reinforcement Learning," Proc. Conference on Robot Learning (CoRL 2019), PMLR 100:1146-1161 | PMLR |
| GMM06 | M. Ghavamzadeh, S. Mahadevan, R. Makar, "Hierarchical multi-agent reinforcement learning," JAAMAS 13(2):197-229, 2006. DOI 10.1007/s10458-006-7035-4 | Crossref |
| GZ04 | C. V. Goldman, S. Zilberstein, "Decentralized Control of Cooperative Systems: Categorization and Complexity Analysis," JAIR 22:143-174, 2004. DOI 10.1613/jair.1427 | Crossref |
| ESDS20 | A. Eck, M. Shah, P. Doshi, L.-K. Soh, "Scalable Decision-Theoretic Planning in Open and Typed Multiagent Systems," Proc. AAAI 34(05):7127-7134, 2020. DOI 10.1609/aaai.v34i05.6200 | Crossref |
| ATB17 | T. Anthony, Z. Tian, D. Barber, "Thinking Fast and Slow with Deep Learning and Tree Search," NeurIPS 30, 2017 | NeurIPS (no pages in meta) |
| AGZ17 | D. Silver et al. (17 authors), "Mastering the game of Go without human knowledge," Nature 550(7676):354-359, 2017. DOI 10.1038/nature24270 | Crossref |
| AZ18 | D. Silver et al. (13 authors), "A general reinforcement learning algorithm that masters chess, shogi, and Go through self-play," Science 362(6419):1140-1144, 2018. DOI 10.1126/science.aar6404 | Crossref |
| TRPO15 | J. Schulman et al., "Trust Region Policy Optimization," Proc. ICML 2015, PMLR 37:1889-1897 (PMLR index lists Schulman, Levine, Abbeel, Jordan, Moritz; author order to be checked on the PDF) | PMLR |
| DAGGER11 | S. Ross, G. Gordon, D. Bagnell, "A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning," Proc. AISTATS 2011, PMLR 15:627-635 | PMLR |
| LOLS15 | K.-W. Chang, A. Krishnamurthy, A. Agarwal, H. Daumé III, J. Langford, "Learning to Search Better than Your Teacher," Proc. ICML 2015, PMLR 37:2058-2066 | PMLR |
| AGGD17 | W. Sun, A. Venkatraman, G. J. Gordon, B. Boots, J. A. Bagnell, "Deeply AggreVaTeD: Differentiable Imitation Learning for Sequential Prediction," Proc. ICML 2017, PMLR 70:3309-3318 | PMLR |
| SEARN09 | H. Daumé III, J. Langford, D. Marcu, "Search-based structured prediction," Machine Learning 75(3):297-325, 2009. DOI 10.1007/s10994-009-5106-x | Crossref |
| GUO14 | X. Guo, S. Singh, H. Lee, R. Lewis, X. Wang, "Deep Learning for Real-Time Atari Game Play Using Offline Monte-Carlo Tree Search Planning," NeurIPS 27, 2014 | NeurIPS (no pages in meta) |
| JOH19 | T. Johannink, S. Bahl, A. Nair, J. Luo, A. Kumar, M. Loskyll, J. A. Ojea, E. Solowjow, S. Levine, "Residual Reinforcement Learning for Robot Control," ICRA 2019, pp. 6023-6029. DOI 10.1109/ICRA.2019.8794127 | Crossref |
| JSRL23 | I. Uchendu et al. (12 authors), "Jump-Start Reinforcement Learning," Proc. ICML 2023, PMLR 202:34556-34583 | PMLR |
| HURL21 | C.-A. Cheng, A. Kolobov, A. Swaminathan, "Heuristic-Guided Reinforcement Learning," NeurIPS 34, pp. 13550-13563, 2021 | NeurIPS |
| GY92 | P. Glasserman, D. D. Yao, "Some Guidelines and Guarantees for Common Random Numbers," Management Science 38(6):884-908, 1992. DOI 10.1287/mnsc.38.6.884 | Crossref |
| SPIBB19 | R. Laroche, P. Trichelair, R. Tachet des Combes, "Safe Policy Improvement with Baseline Bootstrapping," Proc. ICML 2019, PMLR 97:3652-3661 | PMLR |
| HCPI15 | P. Thomas, G. Theocharous, M. Ghavamzadeh, "High Confidence Policy Improvement," Proc. ICML 2015, PMLR 37:2380-2388 | PMLR |
| DE17 | B. Lakshminarayanan, A. Pritzel, C. Blundell, "Simple and Scalable Predictive Uncertainty Estimation using Deep Ensembles," NeurIPS 30, 2017 | NeurIPS (no pages in meta) |
| BDQN16 | I. Osband, C. Blundell, A. Pritzel, B. Van Roy, "Deep Exploration via Bootstrapped DQN," NeurIPS 29, 2016 | NeurIPS (no pages in meta) |
| QBC92 | H. S. Seung, M. Opper, H. Sompolinsky, "Query by committee," Proc. 5th Annual Workshop on Computational Learning Theory (COLT 1992), pp. 287-294. DOI 10.1145/130385.130417 | Crossref |
| MEI20a | J. Mei, C. Xiao, C. Szepesvári, D. Schuurmans, "On the Global Convergence Rates of Softmax Policy Gradient Methods," Proc. ICML 2020, PMLR 119:6820-6829 | PMLR |
| MEI20b | J. Mei, C. Xiao, B. Dai, L. Li, C. Szepesvári, D. Schuurmans, "Escaping the Gravitational Pull of Softmax," NeurIPS 33, pp. 21130-21140, 2020 | NeurIPS |
| MEI21 | J. Mei, B. Dai, C. Xiao, C. Szepesvári, D. Schuurmans, "Understanding the Effect of Stochasticity in Policy Optimization," NeurIPS 34, pp. 19339-19351, 2021 | NeurIPS |
| LWCC23 | G. Li, Y. Wei, Y. Chi, Y. Chen, "Softmax policy gradient methods can take exponential time to converge," Mathematical Programming 201(1-2):707-802, 2023. DOI 10.1007/s10107-022-01920-6 | Crossref |
| RICE76 | J. R. Rice, "The Algorithm Selection Problem," Advances in Computers 15:65-118, Elsevier, 1976 (book chapter). DOI 10.1016/S0065-2458(08)60520-3 | Crossref |
| SATZ08 | L. Xu, F. Hutter, H. H. Hoos, K. Leyton-Brown, "SATzilla: Portfolio-based Algorithm Selection for SAT," JAIR 32:565-606, 2008. DOI 10.1613/jair.2490 | Crossref |
| ASLIB16 | B. Bischl et al. (11 authors), "ASlib: A benchmark library for algorithm selection," Artificial Intelligence 237:41-58, 2016. DOI 10.1016/j.artint.2016.04.003 | Crossref |
| KHNT19 | P. Kerschke, H. H. Hoos, F. Neumann, H. Trautmann, "Automated Algorithm Selection: Survey and Perspectives," Evolutionary Computation 27(1):3-45, 2019. DOI 10.1162/evco_a_00242 | Crossref |
| LRK19 | M. Lindauer, J. N. van Rijn, L. Kotthoff, "The algorithm selection competitions 2015 and 2017," Artificial Intelligence 272:86-100, 2019. DOI 10.1016/j.artint.2018.10.004 | Crossref |
| SAV51 | L. J. Savage, "The Theory of Statistical Decision," JASA 46(253):55-67, 1951. DOI 10.1080/01621459.1951.10500768 | Crossref |
| PAIRED20 | M. Dennis, N. Jaques, E. Vinitsky, A. Bayen, S. Russell, A. Critch, S. Levine, "Emergent Complexity and Zero-shot Transfer via Unsupervised Environment Design," NeurIPS 33, pp. 13049-13061, 2020 | NeurIPS |
| PLR21 | M. Jiang, E. Grefenstette, T. Rocktäschel, "Prioritized Level Replay," Proc. ICML 2021, PMLR 139:4940-4950 | PMLR |
| NOSEK18 | B. A. Nosek, C. R. Ebersole, A. C. DeHaven, D. T. Mellor, "The preregistration revolution," PNAS 115(11):2600-2606, 2018. DOI 10.1073/pnas.1708274114 | Crossref |
| DWORK15 | C. Dwork, V. Feldman, M. Hardt, T. Pitassi, O. Reingold, A. Roth, "The reusable holdout: Preserving validity in adaptive data analysis," Science 349(6248):636-638, 2015. DOI 10.1126/science.aaa9375 | Crossref |
| COBBE19 | K. Cobbe, O. Klimov, C. Hesse, T. Kim, J. Schulman, "Quantifying Generalization in Reinforcement Learning," Proc. ICML 2019, PMLR 97:1282-1289 | PMLR |
| AGARWAL21 | R. Agarwal, M. Schwarzer, P. S. Castro, A. Courville, M. Bellemare, "Deep Reinforcement Learning at the Edge of the Statistical Precipice," NeurIPS 34, pp. 29304-29320, 2021 | NeurIPS |
| GORSANE22 | R. Gorsane, O. Mahjoub, R. J. de Kock, R. Dubb, S. Singh, A. Pretorius, "Towards a Standardised Performance Evaluation Protocol for Cooperative MARL," NeurIPS 35, pp. 5510-5521, 2022 | NeurIPS |
| BGIZ02 | D. S. Bernstein, R. Givan, N. Immerman, S. Zilberstein, "The Complexity of Decentralized Control of Markov Decision Processes," Mathematics of Operations Research 27(4):819-840, 2002. DOI 10.1287/moor.27.4.819.297 | Crossref |
| SLASTE99 | T. Sandholm, K. Larson, M. Andersson, O. Shehory, F. Tohmé, "Coalition structure generation with worst case guarantees," Artificial Intelligence 111(1-2):209-238, 1999. DOI 10.1016/S0004-3702(99)00036-3 | Crossref |
| DR59 | G. B. Dantzig, J. H. Ramser, "The Truck Dispatching Problem," Management Science 6(1):80-91, 1959. DOI 10.1287/mnsc.6.1.80 | Crossref |
| LRK81 | J. K. Lenstra, A. H. G. Rinnooy Kan, "Complexity of vehicle routing and scheduling problems," Networks 11(2):221-227, 1981. DOI 10.1002/net.3230110211 | Crossref |
| TV14 | P. Toth, D. Vigo (eds.), Vehicle Routing: Problems, Methods, and Applications, 2nd ed., SIAM (MOS-SIAM Series on Optimization), 2014. DOI 10.1137/1.9781611973594 | Crossref lists the book (2014, SIAM); "2nd ed." and series name not in the record (UNVERIFIED fields) |

### 3.1 Rollout and approximate policy iteration

**[TG96] Tesauro & Galperin 1996**
- Citation. G. Tesauro, G. Galperin, "On-line Policy Improvement using Monte-Carlo Search," in Advances in Neural Information Processing Systems 9 (NIPS 1996), MIT Press, 1997. Pages: the NeurIPS page gives none; the PDF running heads show 1069 and 1073, so the paper starts on p. 1068 (inferred, last page not confirmed).
- Verification. NeurIPS proceedings page https://proceedings.neurips.cc/paper_files/paper/1996/hash/996009f2374006606f4c0b0fda878af1-Abstract.html and its PDF. VERIFIED (title, authors, volume, year); pages UNVERIFIED.
- Read. Abstract, Sec. 1 Introduction, closing paragraph of the discussion.
- Idea contributed, with the passage. Monte-Carlo rollout of a base policy from every candidate move as one on-line step of policy iteration. Sec. 1: policy iteration "consists of repeatedly iterating the following policy improvement computation (Bertsekas, 1995)"; "our on-line Monte-Carlo algorithm, which basically implements a single step of policy iteration, was found to give very substantial error reductions." The last paragraph already proposes training a network on the rollout player's choices: "Because the improved choice of move achieved by the rollout player yields an expectation closer to the true (optimal) value, we expect the learned policy to differ from, and possibly be closer to optimal than, the original policy."
- The sentence in the paper this citation would support. "Evaluating each option by simulating the base policy to the end is the rollout algorithm of Tesauro and Galperin [TG96], one step of policy iteration [NDP96, ROLL20]."
- Caveat on attribution. TG96 coined the name: ROLL20 (Ch. 1 footnote) says "The name 'rollout' (also called 'policy rollout') was introduced by Tesauro and Galperin [TeG96]". The policy-improvement step itself is older (TG96 cites Bertsekas 1995 for it). The same-year NDP96 Sec. 6.1.3 "Rollout Policies" states the idea independently. Cite TG96 together with NDP96 or BTW97, never TG96 alone as the origin of policy improvement.

**[NDP96] Bertsekas & Tsitsiklis 1996 (book)**
- Citation. D. P. Bertsekas, J. N. Tsitsiklis, Neuro-Dynamic Programming, Athena Scientific, Belmont, MA, 1996.
- Verification. Author's books page http://web.mit.edu/dimitrib/www/books.htm ("Neuro-Dynamic Programming, Athena Scientific, 1996"), free PDF from the same page (NDP.pdf). VERIFIED (publisher, year; first edition, no later edition listed).
- Read. Table of contents of Ch. 6; Sec. 6.1.3 opening; Sec. 6.2 opening and 6.2.1 opening; a passage on non-convergence of approximate policy iteration.
- Idea contributed, with the passage. Sec. 6.1.3 "Rollout Policies": "Suppose that through some method we have obtained a policy µ that we can simulate in our system. Then it is possible (at least in principle) to implement in real-time, instead of µ, the improved policy µ̄ that is obtained by a single exact policy improvement". Sec. 6.2 introduces approximate policy iteration from "a fairly good initial policy through heuristics" and gives error bounds (6.2.2) and their tightness (6.2.3). On non-convergence: "there are cases where the sequence of vectors J converges to a limit different than J* (in which case, the sequence of policies µ must oscillate); there are also cases where J fails to converge."
- The sentence in the paper this citation would support. "With an approximate evaluation the improvement is no longer monotone and the policies can oscillate [NDP96, Sec. 6.2; LP03]."
- Caveat on attribution. None. Section numbers are from the book's own table of contents.

**[BTW97] Bertsekas, Tsitsiklis & Wu 1997**
- Citation. D. P. Bertsekas, J. N. Tsitsiklis, C. Wu, "Rollout Algorithms for Combinatorial Optimization," Journal of Heuristics 3(3):245-262, 1997. DOI 10.1023/A:1009635226865.
- Verification. Crossref. VERIFIED (bibliographic).
- Read. The article itself was NOT read (paywalled). Its contribution was read in ROLL20, end-of-chapter notes of Ch. 2.
- Idea contributed, with the passage (via ROLL20). ROLL20 Ch. 2 notes: "the notions of sequential consistency, sequential improvement, fortified rollout, and the use of multiple heuristics for parallel rollout were first given in the paper by Bertsekas, Tsitsiklis, and Wu [BTW97], and were also discussed in the neuro-dynamic programming book [BeT96]."
- The sentence in the paper this citation would support. "For deterministic problems, cost improvement over a base heuristic requires the heuristic to be sequentially improving [BTW97]."
- Caveat on attribution. Attribution is second-hand (the author's own book). If the paper quotes BTW97's definitions, read the article first.

**[ROLL20] Bertsekas 2020 (book)**
- Citation. D. P. Bertsekas, Rollout, Policy Iteration, and Distributed Reinforcement Learning, Athena Scientific, Belmont, MA, 2020.
- Verification. Author's page http://web.mit.edu/dimitrib/www/dp_rollout_book.html ("Athena Scientific, August 2020"; free PDF "Rollout_Complete Book.pdf") and books page. VERIFIED (publisher, year; first edition).
- Read. Preface section "Research Content of this Book"; Ch. 1 footnote on the name; Sec. 2.2 note on Monte Carlo samples; Sec. 2.3 Definition 2.3.2 and Proposition 2.3.2; passage on approximate rollout; Ch. 2 notes; TOC of Sec. 3.3.1.
- Idea contributed, with the passage. (a) Cost improvement for deterministic problems needs a condition on the base heuristic. Definition 2.3.2: the base heuristic is "sequentially improving if for all xk and k ... min Q̃k(xk,uk) ≤ Hk(xk)", i.e. "Minimal heuristic Q-factor at xk ≤ Heuristic cost at xk". Proposition 2.3.2 is "Cost Improvement Under Sequential Improvement". The book prefers "base heuristic" over "base policy" because "the heuristic may not qualify as a legitimate DP policy". (b) With an approximate base-policy cost, the improvement is approximate: "This policy satisfies the cost improvement property (2.2) in an approximate sense (within some error bound, which is small if J̃k is close to Jk,π; see Section 5.4 ...)". (c) Common random numbers inside rollout: "when Monte Carlo simulation is used to evaluate the expectation over wk, it may be important to use the same samples of wk for all controls for purposes of variance reduction. This issue is discussed in Section 2.4.4." (d) Off-line policy iteration supplies the base policy for on-line rollout, which the book calls "largely responsible for the success of the AlphaGo/AlphaZero programs, as well as Tesauro's 1996 backgammon program."
- The sentence in the paper this citation would support. "Rollout guarantees no loss against the base policy only when the base policy's cost is evaluated exactly. With sampled or learned evaluations the guarantee holds within an error bound [ROLL20, Secs. 2.3, 5.4]."
- Caveat on attribution. A research monograph, not peer reviewed. Use it for definitions and for the history notes, and cite the papers for the results.

**[B21] Bertsekas 2021 (multiagent rollout and PI)**
- Citation. D. Bertsekas, "Multiagent Reinforcement Learning: Rollout and Policy Iteration," IEEE/CAA Journal of Automatica Sinica 8(2):249-272, 2021. DOI 10.1109/JAS.2021.1003814. Preprint: D. Bertsekas, "Multiagent Rollout Algorithms and Reinforcement Learning," arXiv:1910.00120 (v1 2019-09-30).
- Verification. Crossref for the journal record. arXiv API for the preprint. Author's PDF of the journal paper (http://web.mit.edu/dimitrib/www/Multiagent_Sinica_2020.pdf, running head "BERTSEKAS: MULTIAGENT REINFORCEMENT LEARNING: ROLLOUT AND POLICY ITERATION 251"). VERIFIED.
- Read. Abstract, Sec. I, footnote 2, Example 1 (spiders and fly), the passages on autonomous rollout, and the multiagent PI convergence passage.
- Idea contributed, with the passage. (a) One-agent-at-a-time rollout keeps cost improvement: "our multiagent rollout algorithm has the fundamental cost improvement property of standard rollout: it guarantees an improved performance relative to the base policy." (b) It requires coordination: "it requires that the agents select their controls sequentially in a prespecified order, with each agent communicating its control selection to the other agents." (c) Under partial observation the guarantee assumes a shared belief: footnote 2, "Our assumption then amounts to perfect knowledge of the belief state by all agents. For example, we may think of a central processing computational 'cloud' that collects and processes state information, and broadcasts a belief state to all agents at each stage." (d) Training a network to imitate the rollout policy gives "autonomous multiagent rollout", which "allows the use of autonomous, and faster distributed and asynchronous on-line control selection by the agents, with a potential sacrifice of performance, which depends on the quality of the policy space approximation." (e) "multiagent PI need not converge to an optimal policy", only to an agent-by-agent optimal one.
- The sentence in the paper this citation would support. "Bertsekas's cost improvement guarantee for multiagent rollout assumes a belief state known to all agents and controls chosen in sequence and communicated [B21]. Our units decide on their own maps, so the guarantee does not apply and we test improvement empirically."
- Caveat on attribution. The abstract says that "precomputed signaling information ... is sufficient to maintain the cost improvement property". That statement is about exact signaling, and Sec. I adds that a learned signaling policy may lose performance. Do not cite B21 for a guarantee of a learned, decentralised policy.

**[BKBGB20 / BKBGB24] Bhattacharya, Kailas, Badyal, Gil & Bertsekas**
- Citation. S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, "Multiagent Rollout and Policy Iteration for POMDP with Application to Multi-Robot Repair Problems," Proc. 2020 Conference on Robot Learning, PMLR 155:1814-1828, 2021 (arXiv:2011.04222). Journal version: same authors, "Multiagent Reinforcement Learning: Rollout and Policy Iteration for POMDP With Application to Multirobot Problems," IEEE Transactions on Robotics 40:2003-2023, 2024, DOI 10.1109/TRO.2023.3347128.
- Verification. PMLR v155 index. Crossref for T-RO. arXiv API. VERIFIED.
- Read. The CoRL/arXiv text (author's copy Multiagent_Rollout_CORL_Arxiv_2020.pdf): abstract, Sec. 1 contributions, Appendix A.1. The T-RO version was NOT read (paywalled). Its content is assumed to extend the CoRL paper, so cite T-RO for the archival record and CoRL for the quoted statements.
- Idea contributed, with the passage. (a) Approximate PI with neural-network classifiers trained on rollout policies, for teams of robots: "we incorporate our multiagent rollout algorithms as building blocks in an approximate policy iteration scheme, where successive rollout policies are approximated by using neural network classifiers. While this scheme requires a strictly off-line implementation, it works well in our computational experiments and produces additional significant performance improvement over the single online rollout iteration method." (b) Truncation weakens the guarantee: "Our multiagent rollout policy may also be implemented approximately by using truncated rollout, and a terminal cost function approximation. In this case, the policy improvement property applies in an approximate form, which is quantified by an error bound". (c) Imperfect communication removes it: "We assume perfect communication of controls and/or belief states amongst agents. ... we also consider an extension where agents cannot communicate their belief states and controls to one another at all times. We note that in the imperfect communication case the cost improvement property does not hold". (d) Signaling (App. A.1): agents "use estimates of other agents' controls (what we refer to as 'signaling') that can be precomputed, combined with belief state estimation."
- The sentence in the paper this citation would support. "The closest multi-robot use of the recipe is multiagent rollout distilled into networks by approximate policy iteration [BKBGB20, BKBGB24]. That work assumes shared belief states and communicated controls and notes that the cost improvement property does not hold without them, which is our setting."
- Caveat on attribution. Their API re-uses each distilled policy as the next base policy. The paper's recipe keeps the hand-designed base policy as the continuation (see Sec. 3.2, AggreVaTe and LOLS), so it is one distilled improvement step, not iterated API.

**[LP03] Lagoudakis & Parr 2003**
- Citation. M. G. Lagoudakis, R. Parr, "Reinforcement Learning as Classification: Leveraging Modern Classifiers," Proc. 20th International Conference on Machine Learning (ICML 2003), Washington, DC, AAAI Press, 2003. Pages 424-431 per the reference list of BKBGB20 (secondary, UNVERIFIED from the publisher).
- Verification. PDF from AAAI's ICML 2003 archive (https://cdn.aaai.org/ICML/2003/ICML03-057.pdf). The title page lists authors, title and "Proceedings of the Twentieth International Conference on Machine Learning (ICML-2003), Washington DC, 2003". VERIFIED except pages.
- Read. Abstract, Sec. 1, Sec. 2 (API with rollouts, Fig. 2).
- Idea contributed, with the passage. "We use a variant of approximate policy iteration based on rollouts that allows us to use a pure classification learner, such as a support vector machine (SVM), in the inner loop of the algorithm." "By using rollouts and a classifier to represent policies, we avoid the sometimes problematic step of value function approximation." On guarantees: "API cannot guarantee monotonic improvement and convergence to the optimal policy. However, in practice it often finds very good policies in a few iterations".
- The sentence in the paper this citation would support. "Estimating the value of each option by rollouts and fitting a learner to the improved choices is rollout-based approximate policy iteration [LP03, FYG04/06], which does not guarantee monotonic improvement [LP03]."
- Caveat on attribution. Contemporaneous with Fern, Yoon & Givan (NIPS 2003). Cite both.

**[FYG04 / FYG06] Fern, Yoon & Givan**
- Citation. A. Fern, S. Yoon, R. Givan, "Approximate Policy Iteration with a Policy Language Bias," Advances in Neural Information Processing Systems 16 (NIPS 2003). Journal version: "Approximate Policy Iteration with a Policy Language Bias: Solving Relational Markov Decision Processes," JAIR 25:75-118, 2006, DOI 10.1613/jair.1700.
- Verification. NeurIPS page (https://proceedings.neurips.cc/paper_files/paper/2003/hash/7cf64379eb6f29a4d25c4b6a2df713e4-Abstract.html; no pages in meta). Crossref and arXiv:1109.2156 (journal_ref "Journal Of Artificial Intelligence Research, Volume 25, pages 75-118, 2006") for JAIR. VERIFIED.
- Read. JAIR version: Sec. 1, Sec. 3 Step 1, and the related-work paragraph on Lagoudakis and Parr.
- Idea contributed, with the passage. "Given a base policy π, the simulation technique of policy rollout (Tesauro & Galperin, 1996; Bertsekas & Tsitsiklis, 1996) computes an approximation π̂ to the improved policy π′ = PI π, where π′ is the result of applying one step of policy iteration to π." "Lagoudakis and Parr (2003) proposed a classification-based API approach that is closely related to ours. The primary difference is the form of the classification problem produced on each iteration."
- The sentence in the paper this citation would support. Same as LP03.
- Caveat on attribution. None.

**[DL08] Dimitrakakis & Lagoudakis 2008**
- Citation. C. Dimitrakakis, M. G. Lagoudakis, "Rollout sampling approximate policy iteration," Machine Learning 72(3):157-171, 2008. DOI 10.1007/s10994-008-5069-3. arXiv:0805.2027.
- Verification. Crossref. arXiv API (comment: "to appear in Machine Learning 72(3)"). VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. Rollout budgets allocated adaptively across states: the paper "proposes variants of an improved policy iteration scheme which addresses the core sampling problem in evaluating a policy through simulation as a multi-armed bandit machine", viewing the setting "as akin to a bandit problem over the rollout states". The result is comparable policies "with significantly less computational effort".
- The sentence in the paper this citation would support. "We use a fixed four rollouts per option. Adaptive allocation of rollouts across states [DL08] is a known way to cut this cost."
- Caveat on attribution. None.

**[LGM16] Lazaric, Ghavamzadeh & Munos 2016 (DPI)**
- Citation. A. Lazaric, M. Ghavamzadeh, R. Munos, "Analysis of Classification-based Policy Iteration Algorithms," Journal of Machine Learning Research 17:1-30, 2016 (paper 10-364). Earlier: "Analysis of a Classification-based Policy Iteration Algorithm," ICML 2010 (not re-verified this session).
- Verification. JMLR PDF header (https://jmlr.org/papers/volume17/10-364/10-364.pdf): "Journal of Machine Learning Research 17 (2016) 1-30 ... Published 4/16". VERIFIED.
- Read. Abstract, Sec. 1, algorithm box.
- Idea contributed, with the passage. The loss weights each mistake by its regret: "a cost-sensitive loss function weighting each classification mistake by its actual regret, that is, the difference between the action-value of the greedy action and of the action chosen by the classifier." The bound is "in terms of the number of policy improvement steps, the number of rollouts used in each iteration, the capacity of the considered policy space (classifier), and a capacity measure which indicates how well the policy space can approximate policies that are greedy with respect to any of its members."
- The sentence in the paper this citation would support. "Regressing the measured advantage rather than classifying the best option weights each error by the time it costs, as in cost-sensitive classification-based policy iteration [LGM16]."
- Caveat on attribution. The paper regresses advantages per option, which is closer to DPI's regret-weighted loss than to LP03's plain classification. Say "related to", not "an instance of".

### 3.2 Policy improvement from search or rollouts distilled into a network

**[ATB17] Anthony, Tian & Barber 2017 (Expert Iteration)**
- Citation. T. Anthony, Z. Tian, D. Barber, "Thinking Fast and Slow with Deep Learning and Tree Search," Advances in Neural Information Processing Systems 30 (NIPS 2017). arXiv:1705.08439.
- Verification. NeurIPS page (https://proceedings.neurips.cc/paper_files/paper/2017/hash/d8e1344e27a5b08cdfd5d027d9b8d6de-Abstract.html; no pages in meta). arXiv v4. VERIFIED (pages UNVERIFIED).
- Read. Abstract, Sec. 1, Sec. 4.2 (learning targets), Sec. 7 related work (arXiv v4).
- Idea contributed, with the passage. Sec. 1: "In IL an apprentice is trained to imitate the behaviour of an expert policy. Within EXIT, we iteratively re-solve the IL problem. Between each iteration, we perform an expert improvement step, where we bootstrap the (fast) apprentice policy to increase the performance of the (comparatively slow) expert." Sec. 7: "we can recover a version of Policy Iteration by using Monte Carlo Search as our expert". The same section contrasts earlier work that keeps the original expert in the roll-out: "Neither of these approaches is able to improve the original expert policy ... In contrast, because EXIT creates stronger experts for itself, it is able to" keep improving. Sec. 4.2 names the targets: "chosen-action targets (CAT)" from Guo et al. versus "tree-policy targets (TPT)".
- The sentence in the paper this citation would support. "Unlike expert iteration [ATB17], our search never uses the learned network. Each option is followed by the fixed base policy, so the learner can improve on the base policy only by one decision's worth of lookahead."
- Caveat on attribution. ExIt was published at the same time as AlphaGo Zero (ATB17 v3 note: "clarify independence of ExIt and AG0"). Cite both for "search as an improvement operator distilled into a network".

**[AGZ17 / AZ18] Silver et al.**
- Citation. D. Silver et al., "Mastering the game of Go without human knowledge," Nature 550(7676):354-359, 2017, DOI 10.1038/nature24270. D. Silver et al., "A general reinforcement learning algorithm that masters chess, shogi, and Go through self-play," Science 362(6419):1140-1144, 2018, DOI 10.1126/science.aar6404.
- Verification. Crossref (both). VERIFIED.
- Read. AGZ17 accepted manuscript (UCL Discovery, agz_unformatted_nature.pdf), the passage on search as an operator. AZ18 was not read.
- Idea contributed, with the passage. AGZ17: "These search probabilities usually select much stronger moves than the raw move probabilities p of the neural network fθ(s); MCTS may therefore be viewed as a powerful policy improvement operator. Self-play with search ... may be viewed as a powerful policy evaluation operator."
- The sentence in the paper this citation would support. Cite with ATB17 as the best-known instance of search-based improvement distilled into a network.
- Caveat on attribution. AGZ17 credits the operator view to its refs 20 and 21 (policy iteration literature). Cite AZ18 only for the general algorithm.

**[GUMBEL22] Danihelka, Guez, Schrittwieser & Silver 2022**
- Citation. I. Danihelka, A. Guez, J. Schrittwieser, D. Silver, "Policy improvement by planning with Gumbel," International Conference on Learning Representations (ICLR 2022), spotlight.
- Verification. OpenReview API search result (forum bERaNdoegnO; title, authors and "ICLR 2022 Spotlight"). VERIFIED (bibliographic). The PDF was blocked by OpenReview's browser check (curl and WebFetch both failed).
- Read. NOT read. The completed-Q-value passage is UNVERIFIED.
- Idea contributed, with the passage. Not attributable from this session's reading. The earlier notes (05, Rec. 4.5) summarise the abstract: sampling actions without replacement fixes AlphaZero's failure to improve the policy when not all root actions are visited.
- The sentence in the paper this citation would support. Only as context: "Search-based improvement with few simulations per decision is studied in [GUMBEL22]."
- Caveat on attribution. Do not write "completed Q-values" or any guarantee from GUMBEL22 into the paper until Secs. 3-4 have been read in the PDF.

**[TRPO15] Schulman et al. 2015 (vine procedure)**
- Citation. J. Schulman, S. Levine, P. Moritz, M. Jordan, P. Abbeel, "Trust Region Policy Optimization," Proc. 32nd ICML, PMLR 37:1889-1897, 2015.
- Verification. PMLR v37 index (pages) and the PMLR PDF title page (author order). VERIFIED. The PMLR index page lists the authors as Schulman, Levine, Abbeel, Jordan, Moritz, but the PDF title page (and arXiv) lists Schulman, Levine, Moritz, Jordan, Abbeel. Use the PDF order.
- Read. Sec. 5.2 "Vine" and the Fig. 1 caption (arXiv v5).
- Idea contributed, with the passage. Fig. 1 caption: "We generate a set of 'trunk' trajectories, and then generate 'branch' rollouts from a subset of the reached states. For each of these states sn, we perform multiple actions ... and perform a rollout after each action, using common random numbers (CRN) to reduce the variance." Sec. 5.2: "We can greatly reduce the variance of the Q-value differences between rollouts by using the same random number sequence for the noise in each of the K rollouts, i.e., common random numbers. See (Bertsekas, 2005) for additional discussion on Monte Carlo estimation of Q-values and (Ng & Jordan, 2000) for a discussion of common random numbers in reinforcement learning."
- The sentence in the paper this citation would support. "Branching every option from a copied state and using common random numbers across the branches is the vine estimator of TRPO [TRPO15], applied with the base policy as the continuation."
- Caveat on attribution. TRPO's vine continues with the current policy, not with a fixed base policy. TRPO credits CRN in RL to PEGASUS.

**[DAGGER11] Ross, Gordon & Bagnell 2011**
- Citation. S. Ross, G. Gordon, D. Bagnell, "A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning," Proc. 14th AISTATS, PMLR 15:627-635, 2011.
- Verification. PMLR v15 index. arXiv:1011.0686. VERIFIED.
- Read. Sec. 1.
- Idea contributed, with the passage. Training on the learner's own state distribution by aggregating data: "the DAGGER (Dataset Aggregation) method. We analyze this approach using a no-regret and a reduction approach".
- The sentence in the paper this citation would support. "Collecting decisions from missions played with the current learned policy follows dataset aggregation [DAGGER11]."
- Caveat on attribution. DAgger imitates expert actions. The cost-to-go version is AggreVaTe.

**[AGG14] Ross & Bagnell 2014 (AggreVaTe), the closest named relative**
- Citation. S. Ross, J. A. Bagnell, "Reinforcement and Imitation Learning via Interactive No-Regret Learning," arXiv:1406.5979, 2014 (preprint; comment "Under review for NIPS 2014". No archival venue was found in this session).
- Verification. arXiv API. VERIFIED (preprint).
- Read. Abstract, Sec. 1, Sec. 2 (algorithm), Sec. 3 (NRPI) and 3.1.
- Idea contributed, with the passage. Sec. 2: "for each trajectory, begin by using the current learner's policy π̂n to perform the task, interrupt at a uniformly random time t, explore an action a in the current state s, after which control is provided back to the expert to continue up to time-horizon T. This results in new examples of the cost-to-go of the expert (s, t, a, Q), under the distribution of states visited by the current policy π̂n. This new data is aggregated". The learner "learns to choose actions to minimize the cost-to-go of the expert rather than the zero-one classification loss of mimicking its actions". Abstract: the same strategy gives API variants "with guarantees as strong as any available in the literature" (NRPI), which provides "theoretical support to the commonly observed successes of online approximate policy iteration."
- The sentence in the paper this citation would support. "Our estimator is AggreVaTe [AGG14] with the hand-designed rule as the expert: missions are played with the current policy, and at a decision each option is followed by the base policy to the end. We differ in branching every option from a copied state with common random numbers rather than one sampled action, and in regressing the advantage over the base action from the unit's own observation."
- Caveat on attribution. A preprint. Pair it with the published deep version (AGGD17) and with LOLS, which analyses exactly this roll-in/roll-out pairing.

**[LOLS15] Chang, Krishnamurthy, Agarwal, Daumé III & Langford 2015**
- Citation. K.-W. Chang, A. Krishnamurthy, A. Agarwal, H. Daumé III, J. Langford, "Learning to Search Better than Your Teacher," Proc. 32nd ICML, PMLR 37:2058-2066, 2015.
- Verification. PMLR v37 index (all five authors confirmed; the earlier notes had only the first three). arXiv:1502.02206. VERIFIED.
- Read. Sec. 1, Sec. 2 (Algorithm 1), Table 1, end of Sec. 3.1, start of Sec. 3.2.
- Idea contributed, with the passage. Table 1, "Effect of different roll-in and roll-out policies": roll-in Learned with roll-out Reference is marked "Not locally opt.", and the caption says such strategies "could be much worse than its one step deviation". End of Sec. 3.1: "a one step deviation (a → b) does radically better and can be learned by instead rolling out with a mixture policy." LOLS's default is "the learned policy π̂i for roll-in and a mixture policy for roll-out", which "achieves a bound on a convex combination of regret-to-reference and regret-to-own-one-step-deviations".
- The sentence in the paper this citation would support. "Rolling in with the learned policy and rolling out with the reference makes the learner competitive with one-step improvements of the reference but not locally optimal [LOLS15]. A roll-out mixing in the learned policy is the known remedy."
- Caveat on attribution. LOLS works with structured prediction (end-state loss). The mapping to a cost-to-go MDP is direct but should be stated as an analogy.

**[AGGD17] Sun, Venkatraman, Gordon, Boots & Bagnell 2017**
- Citation. W. Sun, A. Venkatraman, G. J. Gordon, B. Boots, J. A. Bagnell, "Deeply AggreVaTeD: Differentiable Imitation Learning for Sequential Prediction," Proc. 34th ICML, PMLR 70:3309-3318, 2017.
- Verification. PMLR v70 index. arXiv:1703.01030. VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. Interactive imitation methods such as AggreVaTe and LOLS reduce the problem to supervised learning by "leveraging one special property ...: at training time we usually have a (near) optimal cost-to-go oracle." Abstract: "we can expect up to exponentially lower sample complexity for learning with AggreVaTeD than with RL algorithms".
- The sentence in the paper this citation would support. Cite with AGG14 when arguing that cost-to-go supervision from an oracle (here, rollouts of the base policy) is far more sample-efficient than RL from returns.
- Caveat on attribution. AGGD17's exponential separation assumes a near-optimal oracle. The paper's oracle is a hand-designed rule, so cite the result as motivation, not as a guarantee.

**[SEARN09] Daumé III, Langford & Marcu 2009**
- Citation. H. Daumé III, J. Langford, D. Marcu, "Search-based structured prediction," Machine Learning 75(3):297-325, 2009. DOI 10.1007/s10994-009-5106-x.
- Verification. Crossref. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Named only as the origin of learning to search, through AGG14's description ("SEARN ... does reason about cost-to-go, but uses rollouts from the current policy ... additionally requires the use of stochastic policies").
- Caveat on attribution. Cite only with LOLS or AGG14.

**[GUO14] Guo, Singh, Lee, Lewis & Wang 2014**
- Citation. X. Guo, S. Singh, H. Lee, R. Lewis, X. Wang, "Deep Learning for Real-Time Atari Game Play Using Offline Monte-Carlo Tree Search Planning," Advances in Neural Information Processing Systems 27 (NIPS 2014).
- Verification. NeurIPS page (https://proceedings.neurips.cc/paper_files/paper/2014/hash/88bf0c64edabeeb913c378227beef8f9-Abstract.html; no pages in meta). VERIFIED (pages UNVERIFIED).
- Read. Sec. 4.2 (three methods).
- Idea contributed, with the passage. "Method 1: UCTtoRegression ... The key idea is to use the action values computed by the UCT-agent to train a regression-based CNN." "Method 3: UCTtoClassification-Interleaved ... The key idea is to focus UCT planning on that part of the state space experienced by the (partially trained) CNN player ... by interleaving training and data collection".
- The sentence in the paper this citation would support. "Regressing planner action values into a network and collecting data on the network's own state distribution was done for Atari by Guo et al. [GUO14]."
- Caveat on attribution. The planner there is UCT with its own default policy, not a fixed hand-designed base policy.

### 3.3 Learning on top of a hand-designed base policy, and training from privileged simulator state

**[RPL18] Silver, Allen, Tenenbaum & Kaelbling 2018**
- Citation. T. Silver, K. Allen, J. Tenenbaum, L. Kaelbling, "Residual Policy Learning," arXiv:1812.06298, 2018 (preprint; no archival venue found).
- Verification. arXiv API and PDF title page (v2, 3 Jan 2019). VERIFIED (preprint).
- Read. Abstract.
- Idea contributed, with the passage. "a simple method for improving nondifferentiable policies using model-free deep reinforcement learning ... learning a residual on top of the initial controller can yield substantial improvements ... For initial controllers, we consider both hand-designed policies and model-predictive controllers".
- The sentence in the paper this citation would support. "Learning a correction to a hand-designed controller is residual policy learning [RPL18, JOH19]. Our correction is discrete, since the network may only replace the base option."
- Caveat on attribution. Residual RL adds a continuous action residual and trains it by RL from returns. The paper's change is a discrete switch trained by regression on rollout advantages. Cite it as the robotics framing, not as the estimator.

**[JOH19] Johannink et al. 2019**
- Citation. T. Johannink, S. Bahl, A. Nair, J. Luo, A. Kumar, M. Loskyll, J. A. Ojea, E. Solowjow, S. Levine, "Residual Reinforcement Learning for Robot Control," ICRA 2019, pp. 6023-6029. DOI 10.1109/ICRA.2019.8794127.
- Verification. Crossref. arXiv:1812.03201. VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "decomposing them into a part that is solved efficiently by conventional feedback control methods, and the residual which is solved with RL. The final control policy is a superposition of both control signals."
- The sentence in the paper this citation would support. Same as RPL18.
- Caveat on attribution. Published together with RPL18 (both Dec. 2018). Cite both.

**[JSRL23] Uchendu et al. 2023**
- Citation. I. Uchendu, T. Xiao, Y. Lu, B. Zhu, M. Yan, J. Simon, M. Bennice, C. Fu, C. Ma, J. Jiao, S. Levine, K. Hausman, "Jump-Start Reinforcement Learning," Proc. 40th ICML, PMLR 202:34556-34583, 2023.
- Verification. PMLR v202 index. arXiv:2204.02372. VERIFIED.
- Read. Abstract, Sec. 2 (the guide-policy assumption).
- Idea contributed, with the passage. A prior "guide-policy" initialises RL: "it could be learned with imitation learning, RL, or it could be manually scripted". The method "bootstrap[s] an RL algorithm by gradually 'rolling in' with the prior policy".
- The sentence in the paper this citation would support. "Prior policies have been used to warm-start RL by rolling in with the prior and letting the learner act afterwards [JSRL23]. We do the reverse, rolling in with the learner and rolling out with the base policy [AGG14]."
- Caveat on attribution. None.

**[HURL21] Cheng, Kolobov & Swaminathan 2021**
- Citation. C.-A. Cheng, A. Kolobov, A. Swaminathan, "Heuristic-Guided Reinforcement Learning," NeurIPS 34, pp. 13550-13563, 2021.
- Verification. NeurIPS page. arXiv:2106.02757. VERIFIED.
- Read. Abstract, Sec. 2 (heuristic definition), related work.
- Idea contributed, with the passage. "heuristics constructed from domain knowledge or offline data ... heuristic-guided RL induces a much shorter-horizon subproblem". The heuristic is "a prior guess of the optimal value function V*".
- The sentence in the paper this citation would support. Optional context, used only when contrasting the base policy's measured cost-to-go (full rollouts) with heuristic value guesses.
- Caveat on attribution. HuRL uses heuristic values, not a base policy.

**[PINTO18] Pinto et al. 2018 (asymmetric actor-critic)**
- Citation. L. Pinto, M. Andrychowicz, P. Welinder, W. Zaremba, P. Abbeel, "Asymmetric Actor Critic for Image-Based Robot Learning," Robotics: Science and Systems XIV, 2018.
- Verification. RSS proceedings page https://www.roboticsproceedings.org/rss14/p08.html (citation_* meta). VERIFIED.
- Read. Proceedings page metadata only. The content was NOT read in this session.
- Idea contributed, with the passage. Not quoted. Cited only for the lineage name "asymmetric" (privileged training-time information).
- The sentence in the paper this citation would support. "The rollouts start from the full simulator state while the network sees only the unit's own map, an asymmetric training setup [PINTO18, LBC19, A2D21]."
- Caveat on attribution. Read Sec. 3 before attributing any specific mechanism.

**[LBC19] Chen, Zhou, Koltun & Krähenbühl 2019 (Learning by Cheating)**
- Citation. D. Chen, B. Zhou, V. Koltun, P. Krähenbühl, "Learning by Cheating," Proc. Conference on Robot Learning (CoRL 2019), PMLR 100:66-75.
- Verification. PMLR v100 index. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Not quoted (privileged expert distilled into a sensorimotor student, per its title and common use). Mark as UNVERIFIED content.
- The sentence in the paper this citation would support. Same as PINTO18.
- Caveat on attribution. Content not read.

**[A2D21] Warrington, Lavington, Ścibior, Schmidt & Wood 2021**
- Citation. A. Warrington, J. W. Lavington, A. Ścibior, M. Schmidt, F. Wood, "Robust Asymmetric Learning in POMDPs," Proc. 38th ICML, PMLR 139:11013-11023, 2021.
- Verification. PMLR v139 index. arXiv:2012.15566 v3. VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "Policies for partially observed Markov decision processes can be efficiently learned by imitating expert policies learned using asymmetric information. Unfortunately, existing approaches for this kind of imitation learning have a serious flaw: the expert does not know what the trainee cannot see, and may therefore encourage actions that are sub-optimal or unsafe under partial information."
- The sentence in the paper this citation would support. "Imitating a privileged expert can mislead a partially observing learner [A2D21]. We avoid imitation of privileged actions: the continuation after each option is the base policy acting on the units' own maps, and the network regresses the advantage, whose expectation given the unit's observation is the quantity a partially observing unit can act on."
- Caveat on attribution. The paper's recipe is not the imitation setting A2D21 analyses. Cite it as the known pitfall the design avoids, and state that this is the authors' argument, not A2D21's result.

### 3.4 Options and macro-actions under decentralised partial observability

**[SPS99] Sutton, Precup & Singh 1999**
- Citation. R. S. Sutton, D. Precup, S. Singh, "Between MDPs and semi-MDPs: A framework for temporal abstraction in reinforcement learning," Artificial Intelligence 112(1-2):181-211, 1999. DOI 10.1016/S0004-3702(99)00052-1.
- Verification. Crossref. Author-hosted PDF (UMass course copy) with the journal header "Artificial Intelligence 112 (1999) 181-211". VERIFIED.
- Read. Abstract, Sec. 0 introduction.
- Idea contributed, with the passage. "We extend the usual notion of action in this framework to include options—closed-loop policies for taking action over a period of time." "Formally, a set of options defined over an MDP constitutes a semi-Markov decision process (SMDP), and the theory of SMDPs provides the foundation for the theory of options."
- The sentence in the paper this citation would support. "The three decisions choose among options [SPS99] that run engineered skills until an event."
- Caveat on attribution. SMDP theory and macro-operators are older (the paper's keywords list "Macros; Macroactions"). Cite SPS99 for the options formalism only.

**[AKKH19] Amato, Konidaris, Kaelbling & How 2019**
- Citation. C. Amato, G. Konidaris, L. P. Kaelbling, J. P. How, "Modeling and Planning with Macro-Actions in Decentralized POMDPs," JAIR 64:817-859, 2019. DOI 10.1613/jair.1.11418.
- Verification. Crossref. Author PDF (lis.csail.mit.edu/pubs/amato-konidaris-jair19.pdf), header "Journal of Artificial Intelligence Research 64 (2019) 817-859 Submitted 07/18; published 03/19". VERIFIED.
- Read. Sec. 3.1 (MacDec-POMDP definition) and the policy-evaluation passage.
- Idea contributed, with the passage. "In the MacDec-POMDP, the agent and state spaces remain the same as in the Dec-POMDP definition, but macro-actions and macro-observations are added." "Note that agents' macro-actions may terminate at different times; the appropriate action is then chosen by the relevant agent's policy and evaluation continues."
- The sentence in the paper this citation would support. "Units decide asynchronously when their own option ends, which is the MacDec-POMDP model [AKKH19]."
- Caveat on attribution. The earlier AAMAS 2014 version (Amato, Konidaris, Kaelbling) was not re-verified this session. AKKH19 keeps a fixed agent set (see Sec. 6 on merging deciders).

**[XTA22] Xiao, Tan & Amato 2022**
- Citation. Y. Xiao, W. Tan, C. Amato, "Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning," NeurIPS 35, pp. 4385-4400, 2022.
- Verification. NeurIPS page and PDF. VERIFIED.
- Read. Sec. 1, Sec. 4 (critic passage).
- Idea contributed, with the passage. "agents can start and end macro-actions at different time steps so decision-making can be asynchronous." "current policy gradient methods are not applicable in asynchronous settings, as they assume that agents synchronously reason about action selection at every time step."
- The sentence in the paper this citation would support. "Learning asynchronous macro-action policies by policy gradient requires dedicated estimators [XTA22]. Rollouts of each option sidestep this because each decision is evaluated separately."
- Caveat on attribution. None.

**[XHA19] Xiao, Hoffman & Amato 2019**
- Citation. Y. Xiao, J. Hoffman, C. Amato, "Macro-Action-Based Deep Multi-Agent Reinforcement Learning," Proc. CoRL 2019, PMLR 100:1146-1161.
- Verification. PMLR v100 index. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Value-based macro-action MARL (from the title only).
- The sentence in the paper this citation would support. Cite with XTA22 as macro-action MARL.
- Caveat on attribution. Content not read.

**[ESDS20] Eck, Shah, Doshi & Soh 2020**
- Citation. A. Eck, M. Shah, P. Doshi, L.-K. Soh, "Scalable Decision-Theoretic Planning in Open and Typed Multiagent Systems," Proc. AAAI 34(05):7127-7134, 2020. DOI 10.1609/aaai.v34i05.6200.
- Verification. Crossref (record and abstract). VERIFIED.
- Read. Abstract (Crossref).
- Idea contributed, with the passage. "In open agent systems, the set of agents that are cooperating or competing changes over time and in ways that are nontrivial to predict. For example, if collaborative robots were tasked with fighting wildfires, they may run out of suppressants and be temporarily unavailable to assist their peers. We consider the problem of planning in these contexts with the additional challenges that the agents are unable to communicate with each other".
- The sentence in the paper this citation would support. "Docked modules stop deciding while the coupled body acts as one decider. This resembles agent openness [ESDS20], except that here the team itself chooses when deciders leave and return."
- Caveat on attribution. Openness in ESDS20 is exogenous. None of the works found models deciders that merge by their own choice.

**[GZ04] Goldman & Zilberstein 2004**
- Citation. C. V. Goldman, S. Zilberstein, "Decentralized Control of Cooperative Systems: Categorization and Complexity Analysis," JAIR 22:143-174, 2004. DOI 10.1613/jair.1427.
- Verification. Crossref (record and abstract). VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "The general problem has been shown to be NEXP-complete. In this paper, we identify classes of decentralized control problems whose complexity ranges between NEXP and P. In particular, we study problems characterized by independent transitions, independent observations, and goal-oriented objective functions."
- The sentence in the paper this citation would support. Hardness context, with BGIZ02.
- Caveat on attribution. Often cited for the Dec-POMDP-Com model with communication. That part was not read here.

**[MAPOCA21] Cohen et al. 2021**
- Citation. A. Cohen, E. Teng, V.-P. Berges, R.-P. Dong, H. Henry, M. Mattar, A. Zook, S. Ganguly, "On the Use and Misuse of Absorbing States in Multi-agent Reinforcement Learning," arXiv:2111.05992, 2021 (RL in Games Workshop, AAAI 2022; workshop paper, preprint).
- Verification. arXiv API (all eight authors, comment "RL in Games Workshop AAAI 2022"). VERIFIED (bibliographic). Abstract read in earlier notes 05 (Rec. 1.6), not re-read.
- Idea contributed, with the passage. Per notes 05: agents "may terminate early or spawn, without the use of absorbing states".
- The sentence in the paper this citation would support. Only if a learned critic over a varying number of deciders is discussed.
- Caveat on attribution. A workshop paper. Re-read before quoting.

**[GMM06] Ghavamzadeh, Mahadevan & Makar 2006**
- Citation. M. Ghavamzadeh, S. Mahadevan, R. Makar, "Hierarchical multi-agent reinforcement learning," JAAMAS 13(2):197-229, 2006. DOI 10.1007/s10458-006-7035-4. Earlier conference version: R. Makar, S. Mahadevan, M. Ghavamzadeh, Proc. 5th Int. Conf. on Autonomous Agents 2001, pp. 246-253, DOI 10.1145/375735.376302.
- Verification. Crossref. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Multi-agent RL over temporally extended subtasks (from the title only).
- The sentence in the paper this citation would support. Optional lineage of multi-agent options.
- Caveat on attribution. Content not read.

### 3.5 Common random numbers, paired rollouts, and conservative ensemble selection

**[PEG00] Ng & Jordan 2000 (PEGASUS)**
- Citation. A. Y. Ng, M. Jordan, "PEGASUS: A policy search method for large MDPs and POMDPs," Proc. 16th Conference on Uncertainty in Artificial Intelligence (UAI 2000), starting p. 406.
- Verification. UAI-proceedings PDF via arXiv:1301.3878 (header "UNCERTAINTY IN ARTIFICIAL INTELLIGENCE PROCEEDINGS 2000 406"). VERIFIED (title, authors, venue, first page). Last page UNVERIFIED.
- Read. Abstract, introduction.
- Idea contributed, with the passage. "Any (PO)MDP can be transformed into an 'equivalent' POMDP in which all state transitions (given the current state and action) are deterministic." The simulator "has no internal random number generator, so that it has to ask us to provide it with random numbers whenever it needs them ... This small change to a generative model results in what we will call a deterministic simulative model".
- The sentence in the paper this citation would support. "All options at a decision are simulated with the same random numbers, which makes their comparison a paired one [PEG00, TRPO15]."
- Caveat on attribution. CRN is far older than PEGASUS (simulation literature, see GY92). PEGASUS is the standard RL citation, and TRPO15 cites it for exactly this.

**[GY92] Glasserman & Yao 1992**
- Citation. P. Glasserman, D. D. Yao, "Some Guidelines and Guarantees for Common Random Numbers," Management Science 38(6):884-908, 1992. DOI 10.1287/mnsc.38.6.884.
- Verification. Crossref (record and abstract). VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "Common random numbers (CRN) is a widely-used technique for reducing variance in comparing stochastic systems through simulation ... However, though CRN has been observed to work well with a broad range of models, the class of systems for which it is provably advantageous has remained rather limited ... stressing the roles played by monotonicity and continuity properties."
- The sentence in the paper this citation would support. "Common random numbers reduce the variance of differences when outputs respond monotonically to the shared random inputs [GY92]. We report the measured variance of paired against unpaired advantages rather than assume it."
- Caveat on attribution. Do not claim a variance guarantee for a mission simulator with branching events.

**[SPIBB19] Laroche, Trichelair & Tachet des Combes 2019**
- Citation. R. Laroche, P. Trichelair, R. Tachet des Combes, "Safe Policy Improvement with Baseline Bootstrapping," Proc. 36th ICML, PMLR 97:3652-3661, 2019.
- Verification. PMLR v97 index. arXiv:1712.06924 v5. VERIFIED.
- Read. The discussion passage on baseline bootstrapping ("knows-what-it-knows") and the experimental passage just before Sec. 3.2 (section numbers of the first passage not recorded).
- Idea contributed, with the passage. Falls back to the baseline where uncertain: "SPIBB algorithms are not allowed to jump to conclusions without sufficient proof and have to conservatively reproduce the baseline policy in those configurations." The algorithm keeps the baseline "when the uncertainty is too high ... asking for help from the baseline when it does not know whether it knows ... our algorithms can be seen as pessimistic".
- The sentence in the paper this citation would support. "Keeping the base action unless all ensemble members agree on another option follows the principle of safe policy improvement, which reproduces the baseline where the learner is uncertain [SPIBB19, HCPI15]."
- Caveat on attribution. SPIBB measures uncertainty by state-action counts and comes with a guarantee. Ensemble unanimity is a heuristic stand-in with no guarantee.

**[HCPI15] Thomas, Theocharous & Ghavamzadeh 2015**
- Citation. P. Thomas, G. Theocharous, M. Ghavamzadeh, "High Confidence Policy Improvement," Proc. 32nd ICML, PMLR 37:2380-2388, 2015.
- Verification. PMLR v37 index and PDF. VERIFIED.
- Read. Sec. 1, the definition of the improvement algorithm.
- Idea contributed, with the passage. The improvement algorithm "takes as input a set of trajectories ... a performance lower bound, ρ−, and a confidence level, δ, and outputs either a new policy or NO SOLUTION FOUND (NSF)." A policy is "safe if we can ensure that ρ(π) ≥ ρ− with confidence 1−δ."
- The sentence in the paper this citation would support. Same as SPIBB19.
- Caveat on attribution. HCPI's guarantee rests on high-confidence off-policy evaluation, which the paper does not perform.

**[EDAC21] An, Moon, Kim & Song 2021**
- Citation. G. An, S. Moon, J.-H. Kim, H. O. Song, "Uncertainty-Based Offline Reinforcement Learning with Diversified Q-Ensemble," NeurIPS 34, pp. 7436-7447, 2021.
- Verification. NeurIPS page. arXiv:2110.01548. VERIFIED.
- Read. Abstract, Sec. 3 opening.
- Idea contributed, with the passage. "the clipped Q-learning, a technique widely used in online RL, can be leveraged to successfully penalize OOD data points with high prediction uncertainties ... by simply increasing the number of Q-networks along with the clipped Q-learning." Taking the minimum over Q-networks is used "to enforce their Q-value estimates to be more pessimistic".
- The sentence in the paper this citation would support. "Requiring all five networks to prefer the same option is a pessimistic use of a Q-ensemble [EDAC21, DE17]."
- Caveat on attribution. EDAC acts on the minimum Q value, while the paper uses argmax agreement. Say "in the spirit of".

**[DE17] Lakshminarayanan, Pritzel & Blundell 2017**
- Citation. B. Lakshminarayanan, A. Pritzel, C. Blundell, "Simple and Scalable Predictive Uncertainty Estimation using Deep Ensembles," NeurIPS 30, 2017.
- Verification. NeurIPS page (no pages in meta). arXiv:1612.01474. VERIFIED (pages UNVERIFIED).
- Read. Sec. 1.
- Idea contributed, with the passage. "This interpretation motivates the investigation of ensembles as an alternative solution for estimating predictive uncertainty."
- The sentence in the paper this citation would support. Cite with EDAC21 for "disagreement among independently trained networks as uncertainty".
- Caveat on attribution. QBC92 (committee disagreement) is older but was not read.

**[QBC92] Seung, Opper & Sompolinsky 1992** and **[BDQN16] Osband, Blundell, Pritzel & Van Roy 2016**
- Citation. H. S. Seung, M. Opper, H. Sompolinsky, "Query by committee," Proc. 5th Annual Workshop on Computational Learning Theory (COLT 1992), pp. 287-294, DOI 10.1145/130385.130417. I. Osband, C. Blundell, A. Pritzel, B. Van Roy, "Deep Exploration via Bootstrapped DQN," NeurIPS 29, 2016.
- Verification. Crossref and NeurIPS page. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Not quoted.
- The sentence in the paper this citation would support. None recommended until read.
- Caveat on attribution. Bibliographic only.

### 3.6 Why policy gradient struggles with rarely chosen options

**[MEI20a] Mei, Xiao, Szepesvári & Schuurmans 2020**
- Citation. J. Mei, C. Xiao, C. Szepesvári, D. Schuurmans, "On the Global Convergence Rates of Softmax Policy Gradient Methods," Proc. 37th ICML, PMLR 119:6820-6829, 2020.
- Verification. PMLR v119 index. arXiv:2005.06392. VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. With the true gradient, softmax PG "converges at a O(1/t) rate, with constants depending on the problem and initialization ... the minimum probability of an optimal action during optimization can be bounded in terms of its initial value."
- The sentence in the paper this citation would support. See MEI21.
- Caveat on attribution. This is the exact-gradient setting. On its own it does not show failure with sampled gradients. Cite it together with MEI20b and MEI21.

**[MEI20b] Mei, Xiao, Dai, Li, Szepesvári & Schuurmans 2020**
- Citation. J. Mei, C. Xiao, B. Dai, L. Li, C. Szepesvári, D. Schuurmans, "Escaping the Gravitational Pull of Softmax," NeurIPS 33, pp. 21130-21140, 2020.
- Verification. NeurIPS page and PDF. VERIFIED.
- Read. Abstract, Sec. 1, the Fig. 2 discussion.
- Idea contributed, with the passage. "optimizing any expectation with respect to the softmax must exhibit sensitivity to parameter initialization ('softmax gravity well')". Softmax PG has "an inherent disadvantage ... whereby gradient ascent trajectories are drawn toward suboptimal corners of the probability simplex and subsequently slowed in their progress toward the optimal vertex ... the behavior of SPG depends strongly on initialization."
- The sentence in the paper this citation would support. See MEI21.
- Caveat on attribution. None.

**[MEI21] Mei, Dai, Xiao, Szepesvári & Schuurmans 2021**
- Citation. J. Mei, B. Dai, C. Xiao, C. Szepesvári, D. Schuurmans, "Understanding the Effect of Stochasticity in Policy Optimization," NeurIPS 34, pp. 19339-19351, 2021.
- Verification. NeurIPS page. arXiv:2110.15572. VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. "no uninformed algorithm can improve the O(1/t) convergence rate without incurring a positive probability of failure (i.e. diverging or converging to a sub-optimal stationary point)". It introduces the "committal rate" and explains "why practical policy optimization methods are sensitive to random initialization".
- The sentence in the paper this citation would support. "Softmax policy gradient recovers slowly from options that start with low probability, and with sampled gradients it can converge to a suboptimal policy with positive probability [MEI20a, MEI20b, MEI21]. We therefore estimate every option directly by rollouts."
- Caveat on attribution. These are tabular or bandit results, so state them as motivation, with the paper's own measurement as the evidence.

**[LWCC23] Li, Wei, Chi & Chen 2023**
- Citation. G. Li, Y. Wei, Y. Chi, Y. Chen, "Softmax policy gradient methods can take exponential time to converge," Mathematical Programming 201(1-2):707-802, 2023. DOI 10.1007/s10107-022-01920-6. arXiv:2102.11270.
- Verification. Crossref. arXiv v3 title page. VERIFIED.
- Read. Title page and opening of the abstract.
- Idea contributed, with the passage. The title claim. The abstract body was not quoted in this session.
- The sentence in the paper this citation would support. Cite with MEI21.
- Caveat on attribution. Quote only the title claim.

### 3.7 Evaluation practice

**[RICE76] Rice 1976**
- Citation. J. R. Rice, "The Algorithm Selection Problem," in Advances in Computers 15:65-118, Elsevier, 1976 (book chapter). DOI 10.1016/S0065-2458(08)60520-3.
- Verification. Crossref. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Origin of the algorithm selection problem (by title). For definitions, quote KHNT19 or ASLIB16.
- The sentence in the paper this citation would support. With ASLIB16 and KHNT19 (see there).
- Caveat on attribution. Content not read.

**[ASLIB16] Bischl et al. 2016**
- Citation. B. Bischl, P. Kerschke, L. Kotthoff, M. Lindauer, Y. Malitsky, A. Fréchette, H. Hoos, F. Hutter, K. Leyton-Brown, K. Tierney, J. Vanschoren, "ASlib: A benchmark library for algorithm selection," Artificial Intelligence 237:41-58, 2016. DOI 10.1016/j.artint.2016.04.003.
- Verification. Crossref. arXiv:1506.02465 v3. VERIFIED.
- Read. Sec. 3 opening and its footnotes 5 and 6.
- Idea contributed, with the passage. Footnote 5: "The VBS is defined as a solver that perfectly selects the best solver from A on a per-instance basis." Footnote 6: "The single best solver has the best performance averaged across all instances." Scenarios are chosen where "the virtual best solver (VBS) is significantly better than the single best solver".
- The sentence in the paper this citation would support. "We measure the learned policy against the rule family as algorithm selection does. The per-setting best rule plays the role of the virtual best solver and the best rule over all settings that of the single best solver [ASLIB16, KHNT19]."
- Caveat on attribution. In AS the oracle selects per instance. The paper selects per setting, so say "per setting".

**[KHNT19] Kerschke, Hoos, Neumann & Trautmann 2019**
- Citation. P. Kerschke, H. H. Hoos, F. Neumann, H. Trautmann, "Automated Algorithm Selection: Survey and Perspectives," Evolutionary Computation 27(1):3-45, 2019. DOI 10.1162/evco_a_00242.
- Verification. Crossref. arXiv:1811.11597 (author's final version). VERIFIED.
- Read. Sec. 2 definitions, the TSP example.
- Idea contributed, with the passage. The oracle selector "often also referred to as an oracle selector or virtual best solver (VBS), provides a lower bound on the performance of any realistically achievable algorithm selector". The SBS "is the solution to the closely related per-set algorithm selection problem, and its performance provides a natural upper bound on the performance of any reasonable per-instance" selector. Example of the gap metric: a selector "closed the gap between the single best solver ... and the virtual best solver ... by more than 75%".
- The sentence in the paper this citation would support. Same as ASLIB16, plus "the share of the gap between the best single rule and the per-setting best that the learned policy closes".
- Caveat on attribution. None.

**[LRK19] Lindauer, van Rijn & Kotthoff 2019**
- Citation. M. Lindauer, J. N. van Rijn, L. Kotthoff, "The algorithm selection competitions 2015 and 2017," Artificial Intelligence 272:86-100, 2019. DOI 10.1016/j.artint.2018.10.004.
- Verification. Crossref. arXiv:1805.01214. VERIFIED.
- Read. Sec. 3.2 (scoring), Sec. 5.1.
- Idea contributed, with the passage. Systems are scored by "the average remaining gap" between them and the oracle, and Sec. 5.1 reports progress "In terms of the remaining gap between virtual best and single best solver".
- The sentence in the paper this citation would support. Cite for the closed-gap score if it is used.
- Caveat on attribution. None.

**[SATZ08] Xu, Hutter, Hoos & Leyton-Brown 2008**
- Citation. L. Xu, F. Hutter, H. H. Hoos, K. Leyton-Brown, "SATzilla: Portfolio-based Algorithm Selection for SAT," JAIR 32:565-606, 2008. DOI 10.1613/jair.2490.
- Verification. Crossref. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Not quoted.
- The sentence in the paper this citation would support. Optional example of portfolio evaluation.
- Caveat on attribution. Bibliographic only.

**[SAV51] Savage 1951 and [PAIRED20] Dennis et al. 2020**
- Citation. L. J. Savage, "The Theory of Statistical Decision," JASA 46(253):55-67, 1951, DOI 10.1080/01621459.1951.10500768. M. Dennis, N. Jaques, E. Vinitsky, A. Bayen, S. Russell, A. Critch, S. Levine, "Emergent Complexity and Zero-shot Transfer via Unsupervised Environment Design," NeurIPS 33, pp. 13049-13061, 2020.
- Verification. Crossref (SAV51). NeurIPS page (PAIRED20). arXiv:2012.02096. VERIFIED.
- Read. SAV51 NOT read (paywalled). PAIRED20: related-work passage and reference [35].
- Idea contributed, with the passage. PAIRED20: "we see domain randomization ... as 'the principle of insufficient reason' proposed by Laplace, minimax adversarial training ... as the 'maximin principle' proposed by Wald, and our approach, PAIRED, as 'minimax regret' proposed by Savage [35]", where [35] is Savage 1951 (JASA 46(253):55-67).
- The sentence in the paper this citation would support. "Reporting the worst setting's loss to its best rule is the minimax regret criterion of Savage [SAV51]. Regret-based environment design applies the same criterion to training curricula [PAIRED20, PLR21]."
- Caveat on attribution. The minimax-regret attribution is via PAIRED20's reading. Read SAV51 before quoting it.

**[PLR21] Jiang, Grefenstette & Rocktäschel 2021**
- Citation. M. Jiang, E. Grefenstette, T. Rocktäschel, "Prioritized Level Replay," Proc. 38th ICML, PMLR 139:4940-4950, 2021.
- Verification. PMLR v139 index. arXiv:2010.03934. VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. Sampling training levels "by prioritizing those with higher estimated learning potential when revisited in the future. We show TD-errors effectively estimate a level's future learning potential".
- The sentence in the paper this citation would support. Context only (with PAIRED20).
- Caveat on attribution. PLR scores by TD-error, not regret (no "regret" in the text). Regret-based replay is the later robust PLR, which was not verified.

**[NOSEK18] Nosek, Ebersole, DeHaven & Mellor 2018**
- Citation. B. A. Nosek, C. R. Ebersole, A. C. DeHaven, D. T. Mellor, "The preregistration revolution," PNAS 115(11):2600-2606, 2018. DOI 10.1073/pnas.1708274114.
- Verification. Crossref (record and abstract). VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "Mistaking generation of postdictions with testing of predictions reduces the credibility of research findings ... An effective solution is to define the research questions and analysis plan before observing the research outcomes—a process called preregistration."
- The sentence in the paper this citation would support. "Hypotheses, predictions and pass criteria were written before the single run on the test worlds [NOSEK18, PREREG21]."
- Caveat on attribution. None.

**[PREREG21] Bertinetto, Henriques, Albanie, Paganini & Varol 2021**
- Citation. L. Bertinetto, J. F. Henriques, S. Albanie, M. Paganini, G. Varol, "Preface," NeurIPS 2020 Workshop on Pre-registration in Machine Learning, PMLR 148:i, published 8 July 2021.
- Verification. PMLR v148 page meta and PDF. VERIFIED.
- Read. Full preface (one page).
- Idea contributed, with the passage. "Since typically only positive results are rewarded, the negative results inevitably encountered during research are often omitted ... A preregistered paper is a regular paper that is submitted for peer-review without any experimental results, describing instead an experimental protocol to be followed after the paper is accepted." A "confirmatory" review checks "that the experiments faithfully followed the proposed experimental protocol".
- The sentence in the paper this citation would support. Same as NOSEK18, plus "failed predictions are reported as they came out".
- Caveat on attribution. The paper's pre-registration is internal (not reviewed before results). Say "written down before", not "pre-registered with a venue".

**[DWORK15] Dwork et al. 2015**
- Citation. C. Dwork, V. Feldman, M. Hardt, T. Pitassi, O. Reingold, A. Roth, "Generalization in Adaptive Data Analysis and Holdout Reuse," NeurIPS 28, 2015 (arXiv:1506.02629). Companion: same authors, "The reusable holdout: Preserving validity in adaptive data analysis," Science 349(6248):636-638, 2015, DOI 10.1126/science.aaa9375.
- Verification. NeurIPS page. Crossref for Science. arXiv v2. VERIFIED.
- Read. NeurIPS/arXiv abstract. The Science article: Crossref editor's summary only.
- Idea contributed, with the passage. "Reusing a holdout set adaptively multiple times can easily lead to overfitting to the holdout set itself."
- The sentence in the paper this citation would support. "The test worlds were frozen and used once, because reusing a holdout adaptively overfits to it [DWORK15, CT10]."
- Caveat on attribution. Cite the NeurIPS paper for the quoted sentence.

**[CT10] Cawley & Talbot 2010**
- Citation. G. C. Cawley, N. L. C. Talbot, "On Over-fitting in Model Selection and Subsequent Selection Bias in Performance Evaluation," JMLR 11(70):2079-2107, 2010.
- Verification. JMLR page meta and PDF header. VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. "the effects of this form of over-fitting are often of comparable magnitude to differences in performance between learning algorithms ... some common performance evaluation practices are susceptible to a form of selection bias as a result of this form of over-fitting and hence are unreliable."
- The sentence in the paper this citation would support. Same as DWORK15.
- Caveat on attribution. None.

**[COBBE19] Cobbe, Klimov, Hesse, Kim & Schulman 2019**
- Citation. K. Cobbe, O. Klimov, C. Hesse, T. Kim, J. Schulman, "Quantifying Generalization in Reinforcement Learning," Proc. 36th ICML, PMLR 97:1282-1289, 2019.
- Verification. PMLR v97 index. arXiv:1812.02341. VERIFIED.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. "it is customary to use the same environments for both training and testing. This practice offers relatively little insight into an agent's ability to generalize. We address this issue by using procedurally generated environments to construct distinct training and test sets ... agents overfit to surprisingly large training sets."
- The sentence in the paper this citation would support. "Training, development and test worlds are disjoint, procedurally generated sets [COBBE19]."
- Caveat on attribution. None.

**[GORSANE22] and [AGARWAL21]**
- Citation. R. Gorsane, O. Mahjoub, R. J. de Kock, R. Dubb, S. Singh, A. Pretorius, "Towards a Standardised Performance Evaluation Protocol for Cooperative MARL," NeurIPS 35, pp. 5510-5521, 2022. R. Agarwal, M. Schwarzer, P. S. Castro, A. Courville, M. Bellemare, "Deep Reinforcement Learning at the Edge of the Statistical Precipice," NeurIPS 34, pp. 29304-29320, 2021.
- Verification. NeurIPS pages. VERIFIED (bibliographic, pages now filled). Content read in earlier notes 05 (Q6), not re-read here.
- Idea contributed, with the passage. See notes 05 Q6 (R = 10 runs, IQM, stratified bootstrap CIs).
- The sentence in the paper this citation would support. Statistics of training seeds, if reported.
- Caveat on attribution. None.

**[VAC26] Vaccaro 2026 (found, weak relevance)**
- Citation. M. Vaccaro, "Position: Preregister Experiments with AI Agents," Proc. ICML 2026, PMLR 306:172351-172364 (published 2026-09-29).
- Verification. PMLR page meta and abstract. VERIFIED.
- Read. Abstract.
- Idea contributed, with the passage. "this position paper argues that preregistration practices ... should now be extended to experiments with AI agents", where the agents are LLM agents in "in silico" behavioural experiments.
- The sentence in the paper this citation would support. Not recommended. It concerns LLM-agent behavioural studies, not RL or robotics evaluation.
- Caveat on attribution. None.

### 3.8 Hardness references

**[BGIZ02] Bernstein, Givan, Immerman & Zilberstein 2002**
- Citation. D. S. Bernstein, R. Givan, N. Immerman, S. Zilberstein, "The Complexity of Decentralized Control of Markov Decision Processes," Mathematics of Operations Research 27(4):819-840, 2002. DOI 10.1287/moor.27.4.819.297.
- Verification. Crossref. VERIFIED.
- Read. The UAI 2000 conference version (Bernstein, Zilberstein, Immerman; arXiv:1301.3836, UAI 2000 proceedings p. 32), introduction.
- Idea contributed, with the passage. "solving a DEC-POMDP with a constant number, m ≥ 2, of agents is complete for the complexity class nondeterministic exponential time (NEXP). Furthermore, solving a DEC-MDP with a constant number, m ≥ 3, of agents is NEXP-complete ... these problems provably do not admit polynomial-time algorithms."
- The sentence in the paper this citation would support. "Optimal decentralised control under partial observation is NEXP-complete [BGIZ02]."
- Caveat on attribution. The quoted text is from the UAI 2000 version, whose author list lacks Givan. Cite MOR 2002 (four authors) as the archival result.

**[SLASTE99] Sandholm, Larson, Andersson, Shehory & Tohmé 1999**
- Citation. T. Sandholm, K. Larson, M. Andersson, O. Shehory, F. Tohmé, "Coalition structure generation with worst case guarantees," Artificial Intelligence 111(1-2):209-238, 1999. DOI 10.1016/S0004-3702(99)00036-3.
- Verification. Crossref. Author-hosted full text (cs.uwaterloo.ca/~klarson/papers/coalstruct-aij.pdf). VERIFIED.
- Read. Abstract, Proposition 2.
- Idea contributed, with the passage. "often the number of coalition structures is too large to allow exhaustive search for the optimal one. Furthermore, finding the optimal coalition structure is NP-complete." Proposition 2: "Finding the optimal coalition structure is NP-complete."
- The sentence in the paper this citation would support. "Choosing which units form each body is a coalition structure problem, NP-complete even when coalition values are known [SLASTE99]."
- Caveat on attribution. The result holds for characteristic-function games with given values, which the paper's setting does not provide.

**[LRK81] Lenstra & Rinnooy Kan 1981, [DR59] Dantzig & Ramser 1959, [TV14] Toth & Vigo 2014**
- Citation. J. K. Lenstra, A. H. G. Rinnooy Kan, "Complexity of vehicle routing and scheduling problems," Networks 11(2):221-227, 1981, DOI 10.1002/net.3230110211. G. B. Dantzig, J. H. Ramser, "The Truck Dispatching Problem," Management Science 6(1):80-91, 1959, DOI 10.1287/mnsc.6.1.80. P. Toth, D. Vigo (eds.), Vehicle Routing: Problems, Methods, and Applications, SIAM, 2014, DOI 10.1137/1.9781611973594.
- Verification. Crossref (all three). LRK81 abstract via Crossref. VERIFIED. TV14 edition and series fields UNVERIFIED (Crossref lists the 2014 SIAM book without an edition number).
- Read. LRK81 abstract only. DR59 and TV14 not read.
- Idea contributed, with the passage. LRK81: "The complexity of a class of vehicle routing and scheduling problems is investigated. We review known NP-hardness results and compile the results on the worst-case performance of approximation algorithms."
- The sentence in the paper this citation would support. "Carrying boxes with capacity-limited bodies contains capacitated vehicle routing, which is NP-hard [DR59, LRK81]."
- Caveat on attribution. DR59 is the origin of the capacitated routing problem by title. The NP-hardness statement should rest on LRK81 (or a textbook chapter after reading it).

### 3.9 Multi-robot (and multi-vehicle) uses of rollout or approximate policy iteration for high-level decisions

BKBGB20/24 (Sec. 3.1) are the closest. Others found:

**[WGPBR24] Weber, Giriyan, Parkar, Bertsekas & Richa 2024**
- Citation. J. W. Weber, D. R. Giriyan, D. R. Parkar, D. P. Bertsekas, A. W. Richa, "Distributed Online Rollout for Multivehicle Routing in Unmapped Environments," Proc. 23rd International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2024), Auckland, IFAAMAS, pp. 1910-1918. arXiv:2305.15596.
- Verification. arXiv v3 PDF (ACM reference format: "Proc. of the 23rd International Conference on Autonomous Agents and Multiagent Systems (AAMAS 2024), Auckland, New Zealand, May 6 – 10, 2024, IFAAMAS"). Pages from Crossref (record 10.65109/rgus1716, whose container title is wrong). VERIFIED (venue). Pages cross-checked only against that faulty record.
- Read. Abstract, Sec. 1.
- Idea contributed, with the passage. Fully decentralised rollout with local sensing and communication: "each agent is an individual processor with no a priori knowledge of the underlying network, including the locations of tasks and other agents. Moreover, our agents possess strictly local communication and sensing capabilities (restricted to a fixed radius)". Agents "self-organize into local clusters to which they independently apply a multiagent rollout scheme". Improvement is empirical and radius-dependent: "there exists a critical sensing radius beyond which the distributed rollout algorithm begins to improve over a greedy base policy ... approximately a factor of two cost improvement over the base policy for a range of radii between two and three times the critical sensing radius". Physical robot experiments are reported.
- The sentence in the paper this citation would support. "Decentralised rollout with local communication has been observed to improve on its base policy only above a critical sensing radius [WGPBR24]. Our radio radius sweep tests the same dependence for a learned policy."
- Caveat on attribution. Online rollout without distillation.

**[GBGB23] Garces, Bhattacharya, Gil & Bertsekas 2023** (and **[GBBG24]**)
- Citation. D. Garces, S. Bhattacharya, S. Gil, D. Bertsekas, "Multiagent Reinforcement Learning for Autonomous Routing and Pickup Problem with Adaptation to Variable Demand," ICRA 2023, pp. 3524-3531, DOI 10.1109/ICRA48891.2023.10161067 (arXiv:2211.14983). Follow-up: D. Garces, S. Bhattacharya, D. Bertsekas, S. Gil, "Approximate Multiagent Reinforcement Learning for On-Demand Urban Mobility Problem on a Large Map," ICRA 2024, pp. 6843-6849, DOI 10.1109/ICRA57147.2024.10611063 (not read).
- Verification. Crossref. arXiv v2. VERIFIED.
- Read. GBGB23 abstract, Sec. I contributions, Sec. III-A.
- Idea contributed, with the passage. "an online play algorithm that improves the performance of an offline-trained policy". "We choose an offline policy that approximates a variant of the rollout algorithm known as one-agent-at-a-time ... rollout". "We use an offline trained approximation as the base policy for online play". The offline part is "based on approximate policy iteration, with the policy cost functions approximated using neural networks." They note that "the one-at-a-time rollout with one-step lookahead guarantees cost improvement".
- The sentence in the paper this citation would support. "Offline distillation of multiagent rollout into networks has been applied to fleets of vehicles [GBGB23]."
- Caveat on attribution. Taxi fleet on a city graph with central information. Not decentralised.

**[RHAC21] Riviere, Hönig, Anderson & Chung 2021**
- Citation. B. Riviere, W. Hönig, M. Anderson, S.-J. Chung, "Neural Tree Expansion for Multi-Robot Planning in Non-Cooperative Environments," IEEE RA-L 6(4):6868-6875, 2021. DOI 10.1109/LRA.2021.3096758.
- Verification. Crossref. arXiv:2104.09705 v3. VERIFIED.
- Read. Abstract, Fig. 1 caption.
- Idea contributed, with the passage. "Our algorithm adapts the centralized, perfect information, discrete-action space method from AlphaZero to a decentralized, partial information, continuous action space setting for multi-robot applications ... (i) a centralized, perfect-information 'expert' Monte Carlo Tree Search (MCTS) with large computation resources". "Offline, the learner finds relevant states through self-play, for which the expert generates demonstration data. The data is used to train policy and value neural networks". Aerial swarm hardware at 20 Hz.
- The sentence in the paper this citation would support. "Search with privileged information distilled into decentralised robot policies was shown for non-cooperative multi-robot games [RHAC21]."
- Caveat on attribution. Non-cooperative games with low-level actions, not cooperative option choice.

**[BBWGB20] Bhattacharya, Badyal, Wheeler, Gil & Bertsekas 2020 (single robot)**
- Citation. S. Bhattacharya, S. Badyal, T. Wheeler, S. Gil, D. Bertsekas, "Reinforcement Learning for POMDP: Partitioned Rollout and Policy Iteration With Application to Autonomous Sequential Repair Problems," IEEE RA-L 5(3):3967-3974, 2020. DOI 10.1109/LRA.2020.2978451.
- Verification. Crossref. Author copy of the published version (header "IEEE ROBOTICS AND AUTOMATION LETTERS, VOL. 5, NO. 3, JULY 2020 3967"). VERIFIED.
- Read. Abstract, Sec. on network architecture.
- Idea contributed, with the passage. "truncated rollout with a known base policy, and a terminal cost function approximation. This algorithm is also used for policy improvement in an approximate policy iteration scheme, where successive policies are approximated by using a neural network classifier." The application is one robot: "a robot inspects and repairs a pipeline".
- The sentence in the paper this citation would support. Cite with BKBGB20 only as the single-robot predecessor.
- Caveat on attribution. Not multi-robot.

**[S01], [GOT13] Operations-research uses of rollout for multi-vehicle routing**
- Citation. S01 and GOT13 as in 3.0 (Operations Research 49(5):796-802, 2001, and 61(1):138-154, 2013).
- Verification. Crossref. VERIFIED (bibliographic). NOT read.
- Idea contributed, with the passage. Rollout policies for vehicle routing with stochastic demand (single vehicle in S01, multiple vehicles in GOT13), from the titles.
- The sentence in the paper this citation would support. Optional. "Rollout over a base routing heuristic is established for capacitated vehicle routing [S01, GOT13]."
- Caveat on attribution. Titles only.

**Excluded after reading.** Bethke, How & Vian, ACC 2008 (BHV08, pp. 3145-3150, DOI 10.1109/ACC.2008.4586976, read from the ACC08 proceedings mirror). It formulates multi-UAV health management as a dynamic program ("A. Dynamic Program Formulation") with flight tests. The read sections show no rollout or approximate policy iteration, so it is not a precedent for the recipe.

## 4 What the cost improvement property does and does not guarantee here

**The property.** Take a base policy π with cost J_π. The rollout policy picks, at each state, the control that minimises the expected stage cost plus J_π of the next state. Then J_rollout ≤ J_π: one exact step of policy iteration cannot be worse than its base [NDP96 Sec. 6.1.3; TG96 Sec. 1; ROLL20 Sec. 2.3; B21 abstract].

**Conditions it needs, each checked against the paper's recipe.**

| # | Condition stated in the source | Source (section) | Holds in the paper? |
|---|---|---|---|
| C1 | The base policy's cost is evaluated exactly. With approximate evaluation (simulation, truncation, terminal cost) the property holds "in an approximate sense (within some error bound, which is small if J̃k is close to Jk,π)". | ROLL20 Sec. 2.3 and 5.4. BKBGB20 Sec. 1 ("applies in an approximate form, which is quantified by an error bound") | No. Four CRN samples per option give a Monte Carlo estimate. Improvement can hold only approximately and in expectation, and a single decision can be made worse by sampling noise. |
| C2 | For deterministic problems the base heuristic must be sequentially improving (Def. 2.3.2), which sequential consistency implies. A heuristic "may not qualify as a legitimate DP policy". | ROLL20 Def. 2.3.2, Prop. 2.3.2. BTW97 (via ROLL20 notes) | Partly. The base rule is a fixed function of the simulator state, which includes every unit's map, so it is a legitimate policy of the simulated system and the stochastic version applies. This must be stated, not assumed. |
| C3 | Perfect state information, or "perfect knowledge of the belief state by all agents" (for example a central cloud broadcasting the belief). | B21 footnote 2 | No. Each unit decides on its own map. The rollout evaluates Q_π at the copied full state, and the network regresses this onto the unit's observation, which estimates E[Q_π given the observation] under the training distribution. That is neither a shared belief nor exact. |
| C4 | Several agents: either a joint minimisation over all controls, or agents choosing "sequentially in a prespecified order, with each agent communicating its control selection" (or exact precomputed signaling). "in the imperfect communication case the cost improvement property does not hold". | B21 Sec. I. BKBGB20 Sec. 1 and App. A.1 | No. Units decide alone within radio range, and several units may switch at once while each rollout assumes the others continue with the base policy. Not covered by any theorem found. |
| C5 | The improved policy is used as computed. A network approximating it ("autonomous multiagent rollout") brings "a potential sacrifice of performance, which depends on the quality of the policy space approximation". Approximate PI "cannot guarantee monotonic improvement". Policies can oscillate. | B21 Sec. I. LP03 Sec. 2. NDP96 Sec. 6.2 | No. The deployed policy is the greedy action of a Q-network. |
| C6 | Rolling in with the learned policy and rolling out with the reference makes the learner at best competitive with one-step deviations from the reference. LOLS Table 1 marks this pairing "Not locally opt.", and repeating it with the same reference cannot improve on that reference. | LOLS15 Table 1, Sec. 3.1. ATB17 Sec. 7 | Applies. The continuation is always the hand-designed rule, so repeating the loop does not compound improvements as true policy iteration would. |
| C7 | Improving one component at a time while freezing the others converges at best to a component-wise optimum: "multiagent PI need not converge to an optimal policy", only to an agent-by-agent optimal one. | B21, subsection "C. Convergence to an Agent-by-Agent Optimal Policy" (section number not recorded) | By analogy only. Training the three decisions one after another with earlier ones frozen can at best reach a decision-by-decision optimum. No theorem covers the paper's case. |
| C8 | Empirically, decentralised rollout with local sensing improves on a greedy base policy only "beyond" a "critical sensing radius". | WGPBR24 abstract | Relevant evidence. The radio radius can decide whether any improvement exists. |
| C9 | Safe policy improvement guarantees rest on explicit uncertainty bounds (state-action counts in SPIBB, high-confidence off-policy bounds in HCPI). | SPIBB19, passage on baseline bootstrapping ("knows-what-it-knows"). HCPI15, definition of the policy improvement algorithm (section numbers not recorded) | No. Five-network unanimity is a conservative heuristic without a bound. |
| C10 | CRN reduces the variance of a comparison provably only under monotonicity and continuity conditions. | GY92 abstract | Not shown for the mission simulator. Measure it. |

**What the paper can state truthfully.**
1. At a copied full state, the paired branch returns are unbiased Monte Carlo estimates of the base policy's cost-to-go for each option. Their differences estimate the advantage over the base action, with CRN pairing as variance reduction, not as a guarantee (TRPO15 Sec. 5.2, PEG00, GY92).
2. If evaluations were exact, the network were exact, the observation were a sufficient statistic, and units switched one at a time with communication, acting greedily would be one rollout step and would inherit cost improvement (B21, BKBGB20). None of these holds, so improvement over the base policy is an empirical claim tested on held-out worlds and reported per setting.
3. Repeating data collection with the current policy while keeping the base continuation targets the base policy's one-step improvement on the learner's own state distribution (AGG14, DAGGER11). It is not a convergent policy iteration.

## 5 Errors found in the earlier notes

Notes = research_notes/MASCOT 비교군 선행연구 조사/05_generic_methods_planners_conventions.md. Report = reports/MASCOT 비교군 선행연구 조사.md.

| # | Where | What it says | Correction (source) |
|---|---|---|---|
| E1 | Notes Q4 Inferences, last bullet | "state that the rollout planner's cost-improvement property guarantees it is at least as good as the base rule" | Wrong for this setting. The guarantee needs exact base-cost evaluation, a belief state shared by all agents, and communicated sequential choices. "in the imperfect communication case the cost improvement property does not hold" (BKBGB20 Sec. 1). Monte Carlo evaluation makes it approximate (ROLL20 Sec. 2.3). The planner baseline and the learned policy both need an empirical comparison with the base rule. See Sec. 4. |
| E2 | Notes Rec. 4.1 | Multiagent rollout keeps "the cost-improvement property of standard rollout" (conditions omitted) | Add the conditions: sequential order with communication of each choice, or exact signaling (B21 Sec. I), and a shared belief (B21 fn. 2). The learned ("autonomous") version may lose performance (B21). |
| E3 | Notes Rec. 4.1 | B21 journal "exact journal title/pages not verified" | Verified: IEEE/CAA J. Autom. Sinica 8(2):249-272, 2021, DOI 10.1109/JAS.2021.1003814. The journal title differs from the arXiv title ("Multiagent Rollout Algorithms and Reinforcement Learning"). |
| E4 | Notes Rec. 4.2 and Q5, Report novelty table | Bhattacharya et al. cited only as CoRL 2020 | Also cite the journal version, IEEE T-RO 40:2003-2023, 2024, DOI 10.1109/TRO.2023.3347128. Its abstract adds the imperfect-communication case and "online play". |
| E5 | Notes Q5, LOLS entry | LOLS "is the closest match to 'counterfactual branch rollouts per decision with a scripted reference policy'" | Mischaracterised. LOLS by default rolls out with a mixture of learned and reference policies. The pairing the paper uses (roll-in learned, roll-out fixed reference) is AggreVaTe (AGG14 Sec. 2), and LOLS's own Table 1 marks that pairing "Not locally opt.". The closest named relative is AggreVaTe, and LOLS supplies the analysis of its limit. |
| E6 | Notes Q5, LOLS entry | "author list partially verified: first three confirmed" | Full list (PMLR 37:2058-2066): K.-W. Chang, A. Krishnamurthy, A. Agarwal, H. Daumé III, J. Langford. |
| E7 | Notes Q5 Inferences, suggested wording | "The composition head is a rollout-based approximate policy-iteration learner (Lagoudakis & Parr 2003; Lazaric et al. 2010/2016)" | Imprecise. API replaces the base policy each iteration (LP03 Fig. 2. BKBGB20 "successive rollout policies"). The paper keeps the hand-designed continuation, so it is one distilled policy-improvement step (AGG14), related to but not an instance of iterated API. |
| E8 | Notes Rec. 4.5, Q5 | Expert Iteration is "the planner-as-expert / network-as-apprentice template that MASCOT's head partially instantiates" | Misleading. ExIt's defining step is improving the expert with the apprentice (ATB17 Sec. 1). The paper never feeds the network back into the search. ATB17 Sec. 7 itself contrasts methods that keep the original expert: "Neither of these approaches is able to improve the original expert policy." |
| E9 | Notes Q5, softmax-PG entry | Mei et al. ICML 2020 as the reason PG starves the split option | Incomplete. MEI20a is the exact-gradient rate result (constants depend on the initial probability of the optimal action). The failure under sampled gradients is MEI21 (NeurIPS 2021, "positive probability of failure"), and the trapping is MEI20b (NeurIPS 2020, "softmax gravity well"). Cite all three, plus LWCC23 (verified: Math. Program. 201(1-2):707-802). |
| E10 | Notes Rec. 4.5 | Gumbel paper: "results down to n=2 simulations", "fixes AlphaZero's failure to improve" | Not verifiable this session (OpenReview blocked the PDF). Keep it flagged, and do not quote "completed Q-values" until read. |
| E11 | Notes Rec. 1.1 | Amato et al. JAIR 2019 "volume/pages not verified" | Verified: JAIR 64:817-859 (submitted 07/18, published 03/19). |
| E12 | Notes Rec. 1.2, Q6 | NeurIPS pages missing (Xiao et al. 2022, Gorsane et al. 2022, Agarwal et al. 2021) | Verified: Xiao et al. NeurIPS 35:4385-4400. Gorsane et al. NeurIPS 35:5510-5521. Agarwal et al. NeurIPS 34:29304-29320. |
| E13 | Notes Q5, TRPO entry | Author order "Schulman, Levine, Moritz, Jordan, Abbeel" | Correct per the PDF title page (ICML and arXiv). The PMLR index page lists a different order (Schulman, Levine, Abbeel, Jordan, Moritz). Use the PDF order and expect BibTeX exported from the index to differ. |
| E14 | Notes Q5, RCPI entry | Lagoudakis & Parr 2003 cited without pages | Pages 424-431 appear only in a secondary reference list (BKBGB20). Not verified from the publisher. |
| E15 | Report, novelty table row "반사실 rollout으로 학습한 구조 옵션 가치(추정기)" | Pre-empting works listed without AggreVaTe | Add AGG14 (and AGGD17) as the closest named estimator, TG96 and NDP96 as the origin of rollout, FYG04/06 next to RCPI, and BKBGB24, WGPBR24, GBGB23 as multi-robot or multi-vehicle uses. |
| E16 | Notes Q4 Takeaway | "MASCOT's k=4 paired one-step rollout over the scripted base rule is exactly Bertsekas rollout" | Exact rollout would need the joint minimisation or the sequential agent-by-agent scheme with communication. A unit-wise rollout on the unit's own information is a decentralised approximation of it (see E1, E2). |

## 6 Lineages the earlier notes missed

1. **AggreVaTe and its deep version (AGG14, AGGD17)**, the closest named relative of the estimator. Roll-in with the learner, explore at a decision, roll out with a fixed expert, regress cost-to-go, aggregate data. The notes listed AggreVaTe bibliographically only.
2. **Origin of rollout and its conditions.** TG96 (the name and the first suggestion to train on rollout decisions), NDP96 Sec. 6.1.3 and 6.2 (rollout policies, API error bounds and oscillation), BTW97 via ROLL20 (sequential consistency and improvement), ROLL20 (approximate cost improvement, same samples across controls).
3. **Classification-based API alongside RCPI.** FYG04/06 (NIPS 2003, JAIR 2006) is contemporaneous with LP03. DL08 covers rollout allocation as a bandit problem.
4. **Regression of planner action values with interleaved data collection.** GUO14 (UCTtoRegression, UCTtoClassification-Interleaved).
5. **Multi-robot and multi-vehicle uses of the recipe.** WGPBR24 (decentralised rollout with local radius, critical sensing radius, robot experiments), GBGB23/GBBG24 (offline-distilled one-at-a-time rollout plus online play), RHAC21 (privileged MCTS expert distilled into decentralised robot policies), BKBGB24 (T-RO journal version), and the OR precedent S01 and GOT13.
6. **Privileged-information training.** PINTO18, LBC19 (bibliographic), A2D21 (the pitfall of imitating a privileged expert). Relevant because the rollouts start from the full simulator state while the network sees only the unit's map.
7. **Safe or conservative improvement over a baseline and pessimistic ensembles.** SPIBB19, HCPI15, EDAC21, DE17. These are the lineage for "switch only when all five networks agree".
8. **Residual and guided RL on hand-designed controllers.** RPL18, JOH19, JSRL23, HURL21.
9. **Algorithm-selection evaluation.** VBS, SBS and closed gap (ASLIB16, KHNT19, LRK19, with RICE76 and SATZ08 bibliographic). Minimax regret via SAV51 as read in PAIRED20. This is the direct precedent for scoring a learned policy by its loss to the per-setting best rule.
10. **Pre-registration and single-use test sets.** NOSEK18, PREREG21 (NeurIPS 2020 workshop preface), DWORK15, CT10, COBBE19.
11. **Hardness.** BGIZ02, SLASTE99, LRK81 (with DR59), GZ04.
12. **Formal models for changing decider sets.** ESDS20 (open agent systems). No Dec-POMDP variant was found in which agents merge into one decider by their own choice (Sec. 7, search S3).
13. **Policy-gradient pathologies under sampling.** MEI20b and MEI21.

## 7 Search log

- 2026-11-14. Read research_notes/MASCOT 비교군 선행연구 조사/05_generic_methods_planners_conventions.md (all) and reports/MASCOT 비교군 선행연구 조사.md (method parts, novelty table, conflict table).
- **Bibliographic verification.** Crossref REST API by DOI and by query.bibliographic (rate-limited at first, then retried with delays). PMLR volume index pages v15, v37, v70, v97, v100, v119, v139, v148, v155, v202 and v306 page. NeurIPS proceedings year indexes 1996, 2003, 2014, 2015, 2016, 2017, 2020, 2021, 2022 and paper pages (citation_* meta). JMLR pages (v11 Cawley & Talbot, v17 Lazaric et al.). RSS proceedings page (rss14/p08). arXiv API for preprint metadata. Bertsekas's own pages (books.htm, dp_rollout_book.html, RLbook.html) for book publisher and year. The dblp API was tried for discovery and refused (HTTP 429), so no field comes from dblp.
- **Full texts or passages read** (PDF text extraction, then the passage located and read in context): TG96, NDP96 (free PDF), ROLL20 (free PDF), B21 (author PDF), BKBGB20 (author PDF), BBWGB20 (author PDF), LP03 (AAAI archive), FYG06 (arXiv), DL08 (arXiv), LGM16 (JMLR), ATB17, TRPO15 (arXiv and PMLR PDF), DAGGER11, AGG14, LOLS15, AGGD17, GUO14, AGZ17 (UCL accepted manuscript), RPL18, JOH19, JSRL23, HURL21, A2D21, SPS99 (author-hosted), AKKH19 (author PDF), XTA22, PEG00, SPIBB19, HCPI15, DE17, EDAC21, MEI20a, MEI20b, MEI21, LWCC23 (title page), KHNT19, ASLIB16, LRK19, PAIRED20, PLR21, COBBE19, DWORK15 (NeurIPS/arXiv), CT10, PREREG21, BGIZ02 (UAI 2000 version), SLASTE99 (author-hosted), GBGB23, WGPBR24, RHAC21, BHV08 (ACC08 mirror). Abstracts only via Crossref: GY92, ESDS20, NOSEK18, LRK81, GZ04, DWORK15 (Science summary). Abstract via the authors' lab page: BKBGB24 (T-RO).
- **Could not open.** GUMBEL22 PDF (OpenReview browser check blocked curl and WebFetch). BTW97, SAV51, AZ18 and the T-RO full text (paywalled). The Elements of Statistical Learning PDF (the "vault" passage on test sets was wanted, but the link on the authors' site was not found and the old path returned 404, so ESL is not cited). Kakade & Langford 2002 (no DOI; not pursued after LP03, NDP96 and B21 covered non-monotonic API).
- **Web searches.** (S1) "multiagent rollout" robots policy iteration 2025: only the Bhattacharya et al. line (CoRL 2020, T-RO) and a secondary overview, no distinct 2025-2026 paper. (S2) preregistration in robotics or robot learning: no robotics paper pre-registering hypotheses found. Nearest are a child-robot-interaction reproducibility review (arXiv 2309.01822, not verified) and the ICML 2026 position paper VAC26 (LLM agents). (S3) Dec-POMDP agents merging into one decider: no formal model found. Results were team-POMDP reductions and factored Dec-POMDPs. (S4) Sandholm 1999 and Bethke 2008 full texts (found and read, see records).
- **Gap stated plainly.** Multi-robot residual or warm-started RL on a hand-designed team rule was not searched separately. The multi-robot examples of improving a hand-designed base policy found here all belong to the rollout family (BKBGB20/24, WGPBR24, GBGB23). Bertsekas's other 2020 multiagent papers (multiagent value iteration, constrained multiagent rollout) were not verified. B21 and ROLL20 cover the 2020-2021 multiagent rollout results that the paper needs.
- **Leads not pursued (out of scope or not needed for one or two citations per ingredient).** Robust PLR (Jiang et al., NeurIPS 2021, regret-based replay), Kakade & Langford 2002 (conservative policy iteration), Munos 2003 (API error bounds), Guestrin, Lagoudakis & Parr 2002 (coordinated RL), the AAMAS 2014 MacDec-POMDP paper, Howard 1960 for policy improvement, and Marschak & Radner team theory for person-by-person optimality. Verify any of these before citing.

## 8 Claims the paper must not make, and sentences it can write

**Claims to avoid, with the prior work that already made them or rules them out.**

| # | Claim to avoid | Why (sources) |
|---|---|---|
| N1 | A new estimator, or "learning from counterfactual rollouts" as a method contribution | Rollout of a base policy (TG96, NDP96, BTW97). Rollout-based API with a learned policy (LP03, FYG04/06, LGM16). Learner roll-in with expert roll-out and cost-to-go regression (AGG14, AGGD17, LOLS15). Regression of planner action values (GUO14). The authors already say the estimator is borrowed, and the citations must show from where. |
| N2 | First to improve a robot team's high-level decisions over a hand-designed base policy by rollouts or API | BKBGB20/24 (multi-robot repair, API with networks), WGPBR24 (decentralised, local radius, robot experiments), GBGB23 (vehicle fleet, distilled one-at-a-time rollout), RHAC21 (privileged search distilled into decentralised robot policies). |
| N3 | The learned policy is guaranteed to be no worse than the base policy | Conditions unmet (Sec. 4, C1-C5). Explicitly false under imperfect communication (BKBGB20). API is not monotone (LP03). |
| N4 | Common random numbers guarantee lower variance | Provable only under monotonicity and continuity conditions (GY92). Report the measured variance reduction. |
| N5 | The five-network unanimity rule makes the switch safe or gives safe policy improvement | Safe-improvement guarantees need explicit uncertainty bounds (SPIBB19, HCPI15). Unanimity is a heuristic. |
| N6 | Repeating the training loop converges to an optimal or locally optimal policy | Fixed-reference roll-out is "Not locally opt." (LOLS15). The original expert cannot be surpassed by such loops (ATB17 Sec. 7). Component-wise improvement reaches at best a component-wise optimum (B21). |
| N7 | Policy gradient cannot learn rare options | The theory gives slow rates and a positive failure probability, not impossibility (MEI20a, MEI20b, MEI21, LWCC23). The paper's own measurement is the evidence. |
| N8 | A new evaluation metric (loss to the per-setting best rule, worst-case regret) | VBS, SBS and closed gap (ASLIB16, KHNT19, LRK19). Minimax regret (SAV51, as read in PAIRED20). |
| N9 | "Pre-registered" in the formal sense | The formal model has peer review of the protocol before results (PREREG21). The paper's protocol was written down internally before the run, so say exactly that. |
| N10 | First asynchronous decentralised learning of option choices | MacDec-POMDP (AKKH19), asynchronous macro-action MARL (XTA22, XHA19). |
| N11 | The unit-wise decision equals Bertsekas's multiagent rollout | Multiagent rollout needs ordered, communicated choices or exact signaling (B21). Units deciding alone are a decentralised approximation (BKBGB20 App. A.1, WGPBR24). |

**Sentences the paper can write** (no colon, semicolon or em dash, per the user's paper punctuation rule; conventional terms only).

1. Each decision is improved by rollout of a hand-designed base policy [TG96, NDP96, BTW97], in which every option is simulated four times from a copy of the simulator state with common random numbers [PEG00, TRPO15] and then continued with the base policy to the end.
2. A Q-network regresses the measured advantage over the base action from the unit's own observation on decisions collected with the current policy, which is AggreVaTe with the base policy as the cost-to-go oracle [AGG14, DAGGER11], and which is close to multiagent rollout distilled into networks for robot teams [BKBGB20, BKBGB24] except that we keep the base policy as the continuation instead of iterating it [LP03, FYG06].
3. We claim no improvement guarantee, because the cost improvement property of rollout assumes exact evaluation and, for several agents, a shared belief state with communicated choices [B21, BKBGB20], because learned approximations of rollout policies need not improve monotonically [LP03], and because decentralised rollout has been observed to beat its base policy only above a critical sensing radius [WGPBR24].
4. We estimate every option by rollouts rather than by policy gradient because softmax policy gradient recovers slowly from actions that start with low probability and can converge to a suboptimal policy with positive probability [MEI20b, MEI21], and the dock or split decision leaves the base action only when all five networks of an ensemble agree, a conservative rule in the spirit of safe policy improvement and pessimistic Q-ensembles [SPIBB19, EDAC21].
5. The learned policy is scored by its loss to the best rule of each setting, the analogue of the virtual best solver in algorithm selection [ASLIB16, KHNT19], with the worst setting reported as the minimax regret criterion [SAV51, PAIRED20], and its hypotheses, predictions and pass criteria were written down before a single run on test worlds never used during development [NOSEK18, PREREG21, DWORK15, CT10].
