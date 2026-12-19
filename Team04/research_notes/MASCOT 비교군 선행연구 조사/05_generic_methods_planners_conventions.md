# Generic method baselines, same-model planners, and evaluation conventions for MASCOT (learned decision structure for a reconfigurable multi-robot team)

Scope note: this file covers generic MARL algorithms, hierarchical/role/subtask-allocation MARL, same-model planners, estimator prior art, and evaluation conventions. Modular/reconfigurable-robot-specific prior work is out of scope (other researchers). Verification levels used below: **full text** (I read the method/experiment sections), **abstract** (abstract or proceedings page only), **bib-only** (title/authors/venue/year confirmed in OpenAlex, Semantic Scholar, Crossref or a proceedings page, content from memory), **unverified** (not confirmed during this session; flagged).

Verdict codes: **(a)** must-include baseline, **(b)** good optional baseline, **(c)** cite-only, **(d)** irrelevant / exclude with one sentence.

---

## Q1. Asynchronous macro-action MARL: which is the right "standard learned baseline" for MASCOT?

### Takeaway
The canonical learned baseline for an asynchronous, decentralised MacDec-POMDP with CTDE is **Mac-IAICC** (Xiao, Tan, Amato, NeurIPS 2022; code in `yuchen-x/MacroMARL`), and its PPO cousin "asynchronous MAPPO" (ACE, AAMAS 2023). MASCOT's planned "flat PPO (IR2-style)" baseline should be re-labelled and implemented as *flat Mac-IAICC/async-MAPPO with FORM in the option set*, because that is the name reviewers recognise; **ACAC** (ICML 2025, code available) is the strongest recent optional upgrade of the critic, and **MA-POCA** is the reference for agents that appear/disappear (merges) but is cite-plus-optional.

### Cited Findings

**Record 1.1 — MacDec-POMDP formalism**
- Citation: C. Amato, G. Konidaris, L. P. Kaelbling, J. P. How, "Modeling and Planning with Macro-Actions in Decentralized POMDPs," *Journal of Artificial Intelligence Research*, 2019, DOI 10.1613/jair.1.11418 — [OpenAlex record via DOI](https://doi.org/10.1613/jair.1.11418). Verification: bib-only (volume/pages not verified).
- What: the formal model MASCOT already uses (macro-actions with variable durations, asynchronous decision points). Applicability: exact. Code: n/a. **Verdict (c)** cite as the problem formalism.

**Record 1.2 — Mac-IAC / Mac-CAC / Naive Mac-IACC / Mac-IAICC**
- Citation: Y. Xiao, W. Tan, C. Amato, "Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning," NeurIPS 35, 2022 — [proceedings](https://proceedings.neurips.cc/paper_files/paper/2022/hash/1c153788756d35559c22d105d1182c30-Abstract.html), [arXiv 2209.10113](https://arxiv.org/abs/2209.10113), DOI 10.52202/068431-0317 (OpenAlex). Verification: **full text**.
- The paper states that "current policy gradient methods are not applicable in asynchronous settings, as they assume that agents synchronously reason about action selection at every time step," and formulates asynchronous actor-critic methods for decentralized learning, centralized learning and CTDE — [NeurIPS PDF](https://proceedings.neurips.cc/paper_files/paper/2022/file/1c153788756d35559c22d105d1182c30-Paper-Conference.pdf).
- Variants: Mac-IAC (independent actor-critic), Mac-CAC (one centralized actor and critic over joint macro-actions, "for the case where full communication is available during execution"), Naive Mac-IACC (each decentralized actor uses a shared joint macro-action critic), and Mac-IAICC ("Independent Actor with Individual Centralized Critic" — individual critics learned from centralized information to handle per-agent asynchronous termination); experience is "squeezed" so that updates happen only when an agent's macro-action terminates — [NeurIPS PDF](https://proceedings.neurips.cc/paper_files/paper/2022/file/1c153788756d35559c22d105d1182c30-Paper-Conference.pdf).
- Results: primitive-action methods could not learn the tasks while macro-action methods could; Mac-IAICC was strongest for decentralized policies; Mac-IAC did well in Overcooked because subtasks are largely independent but performed worst in Warehouse (partial observability, delayed rewards); Mac-CAC reached near-optimal Box Pushing. Policies from Mac-IAICC were deployed on real robots (warehouse tool delivery) — [NeurIPS PDF](https://proceedings.neurips.cc/paper_files/paper/2022/file/1c153788756d35559c22d105d1182c30-Paper-Conference.pdf).
- Protocol: "20 independent trials", evaluation every 100 episodes over 10 testing episodes, mean ± one standard error, optimal return plotted as a line in Box Pushing — [NeurIPS PDF](https://proceedings.neurips.cc/paper_files/paper/2022/file/1c153788756d35559c22d105d1182c30-Paper-Conference.pdf).
- Code: `github.com/yuchen-x/MacroMARL` — README lists "Mac-IAC, Mac-CAC, Naive-Mac-IACC, Mac-IAICC: Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning" plus MacDec-Q/MacCen-Q and MacDec-DDRQN — [MacroMARL README](https://github.com/yuchen-x/MacroMARL). (The older `yuchen-x/MacDeepMARL` is the CoRL-2019 value-based code — [README](https://github.com/yuchen-x/MacDeepMARL).)
- Applicability: exact (asynchronous, decentralized, macro-actions, CTDE, hardware). **Verdict (a) must-include**. Adaptation: low — MASCOT's PPO task actor with per-agent critics is already Mac-IAICC-like; the baseline is the same actor with FORM (split/merge) inside the flat option set and no separate composition head. Fairness: same macro-action set, observations (unit belief), reward, training env-steps and tuning budget; per-agent critics may use centralized info at training time only.

**Record 1.3 — ACAC (agent-centric actor-critic)**
- Citation: W. Jung, S. Hong, D. Yoon, K. Lee, W. Lim, "Agent-Centric Actor-Critic for Asynchronous Multi-Agent Reinforcement Learning," ICML 2025, PMLR 267:28481–28502 — [PMLR](https://proceedings.mlr.press/v267/jung25a.html), [OpenReview](https://openreview.net/forum?id=323GZNnGqe). Verification: abstract + code README. (Venue confirmed: ICML 2025; the brief's "ICML 2025?" is correct.)
- What: asynchrony handled "without relying on padding"; agent-centric history encoders process each agent's macro-observation history independently and an attention-based module aggregates them into a centralized critic; trained with PPO and a modified GAE — [PMLR](https://proceedings.mlr.press/v267/jung25a.html).
- Code: `github.com/LGAI-Research/acac` (official, ICML 2025), built on MacroMARL; benchmarks BoxPushing (6×6–10×10) and Overcooked incl. "Overcooked-Large" with N=6 and randomized variants; algorithm flags include ACAC, ACAC-vanilla, micro-level-GAE ablation — [ACAC README](https://github.com/LGAI-Research/acac).
- Applicability: high (asynchronous macro-action PPO with attention critic ≈ MASCOT's actor-critic). **Verdict (b) good optional** — either cite as the state of the art critic or swap MASCOT's flat baseline critic for ACAC's to pre-empt "your flat baseline used a weak critic". Adaptation: low–medium (critic architecture only). Gap: exact baseline list not verified (OpenReview blocked).

**Record 1.4 — ACE (asynchronous MAPPO for multi-robot exploration)**
- Citation: C. Yu, X. Yang, J. Gao, J. Chen, Y. Li, J. Liu, Y. Xiang, R. Huang, H. Yang, Y. Wu, Y. Wang, "Asynchronous Multi-Agent Reinforcement Learning for Efficient Real-Time Multi-Robot Cooperative Exploration," AAMAS 2023 — [arXiv 2301.03398](https://arxiv.org/abs/2301.03398), [AAMAS PDF](https://www.southampton.ac.uk/~eg/AAMAS2023/pdfs/p1108.pdf). Verification: **full text**. (Brief's "AAMAS 2023?" is correct.)
- What: extends MAPPO to the asynchronous setting plus action-delay randomization; team-size-invariant CNN policy; reports 10.07% less real-world exploration time than the synchronous RL baseline and 33.86% less than the fastest planning method with 2 Mecanum robots — [AAMAS PDF](https://www.southampton.ac.uk/~eg/AAMAS2023/pdfs/p1108.pdf).
- Applicability: high (asynchronous decisions on real robots), but homogeneous exploration only, no reconfiguration. **Verdict (b)/(c)**: cite; "async MAPPO with delay randomization" is a legitimate name for MASCOT's flat baseline. Code URL: paper refers to a repository but I did not verify the URL (gap).

**Record 1.5 — other asynchronous value-factorization / credit methods**
- ToMacVF: W. Zhang, W. Zhang, "ToMacVF: Temporal Macro-action Value Factorization for Asynchronous Multi-Agent Reinforcement Learning," arXiv 2507.10251, 2025 — [arXiv](https://arxiv.org/abs/2507.10251). Abstract. **(c)**.
- Y. Liang, H. Wu, H. Wang, H. Cai, "Asynchronous Credit Assignment for Multi-Agent Reinforcement Learning," IJCAI 2025, pp. 170–178 (Virtual Synchrony Proxy + Multiplicative Value Decomposition) — [IJCAI PDF](https://www.ijcai.org/proceedings/2025/0020.pdf). Abstract. **(c)**.
- H. Zhang, X. Zhang, Z. Feng, X. Xiao, "Heterogeneous Multi-Robot Cooperation With Asynchronous Multi-Agent Reinforcement Learning," IEEE RA-L 9(1):159–166, 2024, DOI 10.1109/LRA.2023.3328448 (Qrainbow: Qatten mixer + Rainbow components + macro-actions for asynchronous heterogeneous robots) — [record](https://ersearch2.cvtisr.sk/vufind/SummonRecord/FETCH-LOGICAL-c292t-cf6318a91956d02c7cf7bccc6a4810874a3d65d26969bbbbc2cf849fe8b7d1623?lng=en). Abstract. **(c)** — robotics-venue precedent for "heterogeneous + asynchronous MARL".
- Y. Xiao, J. Hoffman, T. Xia, C. Amato, "Learning Multi-Robot Decentralized Macro-Action-Based Policies via a Centralized Q-Net," ICRA 2020, DOI 10.1109/ICRA40945.2020.9196684 (OpenAlex). Bib-only. **(c)**.
- A. H. Tan, F. P. Bejarano, Y. Zhu, R. Ren, G. Nejat, "Deep Reinforcement Learning for Decentralized Multi-Robot Exploration With Macro Actions," IEEE RA-L, 2022/2023, DOI 10.1109/LRA.2022.3224667 (OpenAlex). Bib-only. **(c)**.

**Record 1.6 — MA-POCA (agents that terminate early or spawn)**
- Citation: A. Cohen et al. (Unity Technologies), "On the Use and Misuse of Absorbing States in Multi-agent Reinforcement Learning," arXiv 2111.05992, 2021 (AAAI-22 RL in Games workshop) — [arXiv](https://arxiv.org/abs/2111.05992). Verification: abstract.
- What: identifies "Posthumous Credit Assignment"; MA-POCA trains groups "in which individual agents may terminate early or spawn, without the use of absorbing states," handles varying numbers of agents and gives a counterfactual baseline via self-attention; outperforms COMA and PPO — [arXiv](https://arxiv.org/abs/2111.05992), [summary](https://ai-scholar.tech/en/articles/reinforcement-learning/MA-POCA).
- Related minimal alternative: MAPPO's "death masking" (replace an inactive agent's value input by a zero state plus agent ID) — [MAPPO arXiv 2103.01955, App. C.3](https://arxiv.org/abs/2103.01955).
- Applicability: medium–high — when modules dock, a train acts as one decision-maker and the other modules' decision streams stop (and restart on undock). Code: ML-Agents repository exists ([github.com/Unity-Technologies/ml-agents](https://github.com/Unity-Technologies/ml-agents)); that MA-POCA ships inside ML-Agents is from memory (unverified). **Verdict (b)/(c)**: cite; state in the paper how the flat baseline's critic handles merged/absent modules (death-mask or MA-POCA-style attention) so a reviewer cannot attribute the flat baseline's failure to bad handling of disappearing agents.

### Inferences
- For MASCOT the "standard learned baseline" name should be **Mac-IAICC (PPO form) = asynchronous MAPPO with per-agent centralized critics**, not "IR2-style flat PPO" (IR2 is a robotics exploration system, not an algorithm reviewers benchmark against). Keep IR2 as the *architecture* citation (attention policy) and Mac-IAICC as the *algorithm* citation.
- Because Mac-IAICC, ACAC and ACE are all actor-critic + softmax policy, they inherit the same softmax-PG vanishing-gradient pathology MASCOT measured on the split option; this makes them the right "flat" foil for the claim that a separate value learner is needed for rare structural options.
- Adding ACAC's critic to the flat baseline is the cheapest way to pre-empt "weak flat baseline" criticism; adding MA-POCA-style handling pre-empts "flat baseline mishandles merging agents".

### Gaps
- ACAC's exact baseline list and seeds (OpenReview page blocked by a bot check).
- ACE's code URL not verified.
- No published asynchronous-MARL paper found where agents physically merge into a single decision-maker (MASCOT's dock/undock); MA-POCA is the nearest formal treatment of agent count change.

---

## Q2. Standard cooperative MARL baselines (IPPO, MAPPO, HAPPO/HATRPO, MAT, QMIX): what is the minimum a reviewer expects?

### Takeaway
Minimum expected: an **independent** (IPPO) and a **CTDE** (MAPPO) PPO baseline, both run in their asynchronous macro-action form (Q1). **HAPPO** is a reasonable optional because the team is heterogeneous (H/C/A), but its sequential-update scheme assumes synchronous joint steps. **MAT** and **QMIX**-family methods need synchronous joint actions/centralised execution and should be excluded with a one-line reason.

### Cited Findings

**Record 2.1 — IPPO**
- C. Schroeder de Witt, T. Gupta, D. Makoviichuk, V. Makoviychuk, P. H. S. Torr, M. Sun, S. Whiteson, "Is Independent Learning All You Need in the StarCraft Multi-Agent Challenge?," arXiv 2011.09533, 2020 — [arXiv](https://arxiv.org/abs/2011.09533). Abstract. IPPO, "in which each agent simply estimates its local value function, can perform just as well as or better than state-of-the-art joint learning approaches" on SMAC — [arXiv](https://arxiv.org/abs/2011.09533).
- **Verdict (a)** (as Mac-IAC-PPO; nearly free to run). Fairness: local critics only.

**Record 2.2 — MAPPO**
- C. Yu, A. Velu, E. Vinitsky, J. Gao, Y. Wang, A. Bayen, Y. Wu, "The Surprising Effectiveness of PPO in Cooperative Multi-Agent Games," NeurIPS 2022 Datasets & Benchmarks, DOI 10.52202/068431-1787 — [arXiv 2103.01955](https://arxiv.org/abs/2103.01955). Verification: full text (grep of PDF). Code: [github.com/marlbenchmark/on-policy](https://github.com/marlbenchmark/on-policy) (repo exists).
- Findings relevant to MASCOT: PPO-based methods are "a strong baseline in cooperative MARL" when implementation practices are followed; value input as an "Agent-Specific Global State"; death masking for inactive agents; MPE results averaged over ten seeds; SMAC median win rate over six seeds using 32 evaluation games — [arXiv 2103.01955](https://arxiv.org/abs/2103.01955).
- **Verdict (a)** (in asynchronous form = Mac-IAICC/ACE). Fairness: the joint critic may use privileged training-time state; execution must stay decentralized under the 1–3 m radio.

**Record 2.3 — HATRPO/HAPPO (HARL)**
- J. G. Kuba, R. Chen, M. Wen, Y. Wen, F. Sun, J. Wang, Y. Yang, "Trust Region Policy Optimisation in Multi-Agent Reinforcement Learning," arXiv 2109.11251 (ICLR 2022 per brief; venue not re-verified) — [arXiv](https://arxiv.org/abs/2109.11251). Bib-only.
- Y. Zhong, J. G. Kuba, X. Feng, S. Hu, J. Ji, Y. Yang, "Heterogeneous-Agent Reinforcement Learning," JMLR 25(32):1–67, 2024 — [JMLR](https://jmlr.org/papers/v25/23-0488.html). Abstract: HATRPO/HAPPO via HATRL; HAML gives monotonic improvement and NE convergence guarantees; code [github.com/PKU-MARL/HARL](https://github.com/PKU-MARL/HARL).
- **Verdict (b) optional**. Rationale: heterogeneity (H/C/A) makes reviewers in RL venues ask for it; adaptation medium (sequential agent-by-agent updates must be defined over asynchronous decision points). Fairness: no parameter sharing across types, same budget.

**Record 2.4 — MAT**
- M. Wen, J. G. Kuba, R. Lin, W. Zhang, Y. Wen, J. Wang, Y. Yang, "Multi-Agent Reinforcement Learning is a Sequence Modeling Problem," NeurIPS 2022, DOI 10.52202/068431-1201 (OpenAlex); code [github.com/PKU-MARL/Multi-Agent-Transformer](https://github.com/PKU-MARL/Multi-Agent-Transformer). Bib-only.
- **Verdict (d)/(c)**: its autoregressive decoder generates all agents' actions jointly at a synchronous step, which needs every agent's observation at every decision — incompatible with asynchronous, radio-limited decentralised execution. Cite in "excluded baselines".

**Record 2.5 — QMIX and the value-factorization family; benchmark suites**
- T. Rashid, M. Samvelyan, C. Schroeder de Witt, G. Farquhar, J. Foerster, S. Whiteson, "QMIX: Monotonic Value Function Factorisation for Deep Multi-Agent Reinforcement Learning," ICML 2018 — [arXiv 1803.11485](https://arxiv.org/abs/1803.11485). Bib-only. Code [github.com/oxwhirl/pymarl](https://github.com/oxwhirl/pymarl).
- G. Papoudakis, F. Christianos, L. Schäfer, S. V. Albrecht, "Benchmarking Multi-Agent Deep Reinforcement Learning Algorithms in Cooperative Tasks," NeurIPS 2021 Datasets & Benchmarks — [arXiv 2006.07869](https://arxiv.org/abs/2006.07869); code [github.com/uoe-agents/epymarl](https://github.com/uoe-agents/epymarl). Bib-only.
- **Verdict (c)**: synchronous joint-step factorization; asynchronous versions exist (MacCen-Q in MacroMARL, ToMacVF) but add little to MASCOT's claim. Cite only.

**Record 2.6 — COMA (counterfactual baseline)**
- J. Foerster, G. Farquhar, T. Afouras, N. Nardelli, S. Whiteson, "Counterfactual Multi-Agent Policy Gradients," AAAI 2018, DOI 10.1609/aaai.v32i1.11794 (Crossref). Bib-only. **Verdict (c)** — estimator credit (see Q5); MA-POCA reports outperforming COMA ([arXiv 2111.05992](https://arxiv.org/abs/2111.05992)).

### Inferences
- Minimum learned set for a RL-venue reviewer: IPPO-form and MAPPO-form asynchronous PPO (one of them is MASCOT's existing flat PPO), plus one heterogeneous-aware or capability-aware variant (HAPPO or the Howell capability-conditioned policy, Q3). Robotics-venue reviewers typically accept fewer learned baselines if engineered and planner baselines are strong (see Q6 exemplars).
- An explicit "excluded baselines" paragraph (MAT, QMIX/RODE/GoMARL/LDSA/VAST: require synchronous joint steps and/or centralised execution) is cheaper than implementing them and is the usual practice.

### Gaps
- I did not find a published head-to-head of MAPPO vs HAPPO in an asynchronous macro-action setting.

---

## Q3. Learned structural alternatives (grouping / subtask allocation / roles / hierarchy): which is closest to "a separate learner decides team composition, a worker policy does the task", what is implementable in days, and is code available?

### Takeaway
**ALMA** (NeurIPS 2022) is the closest published structure: a separately trained high-level allocation controller (value-based, amortized Q-learning over a combinatorial allocation space) plus low-level worker policies, with code. The second-closest controls are a **hierarchical PG manager over compositions** (option-critic style) and a **capability-conditioned flat policy** (Howell et al., CoRL 2023). Role/grouping methods (RODE, ROMA, LDSA, GoMARL, VAST, HSD) form *logical* groups for credit assignment in synchronous QMIX-style learners — cite-only. Nachum et al. 2019 warns that hierarchy's gains are mostly exploration, which dictates a must-run ablation.

### Cited Findings

**Record 3.1 — ALMA (closest)**
- S. Iqbal, R. Costales, F. Sha, "ALMA: Hierarchical Learning for Composite Multi-Agent Tasks," NeurIPS 2022 — [NeurIPS](https://neurips.cc/virtual/2022/poster/53656), [arXiv 2205.14205](https://ar5iv.labs.arxiv.org/html/2205.14205); code [github.com/shariqiqbal2810/ALMA](https://github.com/shariqiqbal2810/ALMA). Verification: full text (method/experiments).
- Method: the allocation controller assigns each agent to one subtask; trained by value-based Q-learning with amortized approximate maximization (a learned proposal distribution samples high-value allocations instead of enumerating |I|^|A|); allocations are revised every N_t steps (5 in SaveTheCity, 3 in StarCraft); subtasks are predefined by the Dec-POMDP; low-level policies are trained with attention-based value factorization on sub-environments — [ar5iv](https://ar5iv.labs.arxiv.org/html/2205.14205).
- Baselines: A-QMIX, REFIL, COPA, domain heuristics; 8 seeds (SaveTheCity), 5 seeds (StarCraft) — [ar5iv](https://ar5iv.labs.arxiv.org/html/2205.14205).
- Stated assumptions: subtasks with independent transitions/rewards, centralized allocation controller, synchronous steps; performance degrades when independence is violated — [ar5iv](https://ar5iv.labs.arxiv.org/html/2205.14205).
- Applicability: high in structure, mismatched in assumptions — MASCOT's "composition" is physical (docking changes carrying capability), decisions are decentralized and asynchronous, and subtasks are coupled (one train carries for several boxes). **Verdict (a) must-cite; (b)→(a) as a baseline if the paper claims a structural novelty**: implement an "ALMA-style allocator" = MASCOT's composition head architecture trained with a TD/Q-learning target (not counterfactual-rollout regression), invoked at the same asynchronous decision points. Effort: ~2–4 days in the event-level simulator (re-implement the target; do not port ALMA's pymarl code). Fairness: give it the same per-unit belief (not ALMA's centralized state), same decision points, same replay size and env-step budget.

**Record 3.2 — COPA (coach-player, dynamic team composition)**
- B. Liu, Q. Liu, P. Stone, A. Garg, Y. Zhu, A. Anandkumar, "Coach-Player Multi-Agent Reinforcement Learning for Dynamic Team Composition," ICML 2021 — [ICML](https://icml.cc/virtual/2021/poster/9723), [arXiv 2105.08692](https://arxiv.org/abs/2105.08692v3); code [github.com/Cranial-XIX/marl-copa](https://github.com/Cranial-XIX/marl-copa). Abstract.
- What: a coach with a global view distributes strategies to partially observing players; attention for both, a variational objective, adaptive communication (coach communicates as little as 13% of the time); zero-shot generalization to new team compositions — [ICML](https://icml.cc/virtual/2021/oral/9724), [deepai](https://deepai.org/publication/coach-player-multi-agent-reinforcement-learning-for-dynamic-team-composition).
- Note: "dynamic team composition" here means agents with different capabilities join/leave exogenously; COPA does not *choose* the composition. **Verdict (c)** (optional (b) only as a privileged-communication reference: the global-view coach violates MASCOT's 1–3 m radio).

**Record 3.3 — capability-conditioned flat policy (the published reference for MASCOT's planned baseline)**
- P. Howell, M. Rudolph, R. Torbati, K. Fu, H. Ravichandar, "Generalization of Heterogeneous Multi-Robot Policies via Awareness and Communication of Capabilities," CoRL 2023, PMLR 229 — [PMLR](https://proceedings.mlr.press/v229/howell23a.html), [arXiv 2401.13127](https://arxiv.org/html/2401.13127v1). Verification: full text (HTML).
- Variants compared: ID(MLP), ID(GNN), CA(MLP), CA(GNN), CA+CC(GNN); tasks: heterogeneous material transport (different carrying capacities) and heterogeneous sensor network; three seeds per configuration; generalization to new team compositions/sizes (3, 5, up to 15 robots) and unseen capability values with 100 test teams; Robotarium hardware with 3–4 robots — [arXiv HTML](https://arxiv.org/html/2401.13127v1). Code URL not found (videos at sites.google.com/view/cap-comm per [PMLR](https://proceedings.mlr.press/v229/howell23a.html)).
- **Verdict (a)**: cite this as the source of MASCOT's "capability-conditioned flat policy" baseline. Effort: low (add per-composition capability features to the flat actor's input; MASCOT already computes "what each composition makes carriable"). Fairness: identical feature set as the composition head receives — otherwise the comparison confounds features with structure.

**Record 3.4 — option-critic / HIRO / hierarchy analysis**
- P.-L. Bacon, J. Harb, D. Precup, "The Option-Critic Architecture," AAAI 2017, DOI 10.1609/aaai.v31i1.10916 (OpenAlex). Bib-only.
- J. Harb, P.-L. Bacon, M. Klissarov, D. Precup, "When Waiting is Not an Option: Learning Options with a Deliberation Cost," AAAI 2018 — [arXiv 1709.04571](https://arxiv.org/abs/1709.04571). Abstract (deliberation cost added to option-critic; relevant because learned options otherwise tend to switch too often — that last point is from memory).
- O. Nachum, S. Gu, H. Lee, S. Levine, "Data-Efficient Hierarchical Reinforcement Learning" (HIRO), NeurIPS 2018 — [arXiv 1805.08296](https://arxiv.org/abs/1805.08296). Bib-only. Continuous goal-conditioned manager with off-policy correction.
- O. Nachum, H. Tang, X. Lu, S. Gu, H. Lee, S. Levine, "Why Does Hierarchy (Sometimes) Work So Well in Reinforcement Learning?," arXiv 1909.10618, 2019 — [arXiv](https://arxiv.org/abs/1909.10618). Abstract: "most of the observed benefits of hierarchy can be attributed to improved exploration, as opposed to easier policy learning or imposed hierarchical structures," and hierarchy-inspired exploration methods match hierarchical RL — [arXiv](https://arxiv.org/abs/1909.10618).
- Verdicts: option-critic **(a) as an ablation-style baseline** — "HRL manager over compositions trained by policy gradient" using the *same* head architecture and features as MASCOT's composition head, differing only in the training signal (PG on returns vs regression on counterfactual rollouts). Effort: 1–2 days. HIRO **(c)/(d)**: continuous goals do not map onto a discrete composition choice — cite only. Nachum 2019 **(c), but it mandates an ablation**: flat PPO + the same Boltzmann/floor exploration on FORM (no separate head) to separate "exploration" from "structure".

**Record 3.5 — role / subtask / grouping methods (logical groups)**
- RODE: T. Wang, T. Gupta, A. Mahajan, B. Peng, S. Whiteson, C. Zhang, "RODE: Learning Roles to Decompose Multi-Agent Tasks," arXiv 2010.01523 (ICLR 2021; venue from memory) — [arXiv](https://arxiv.org/abs/2010.01523); code [github.com/TonghanWang/RODE](https://github.com/TonghanWang/RODE). Bib-only. **(c)**.
- ROMA: T. Wang, H. Dong, V. Lesser, C. Zhang, "ROMA: Multi-Agent Reinforcement Learning with Emergent Roles," arXiv 2003.08039 (ICML 2020; venue from memory) — [arXiv](https://arxiv.org/abs/2003.08039); code [github.com/TonghanWang/ROMA](https://github.com/TonghanWang/ROMA). Bib-only. **(c)**.
- LDSA: M. Yang, J. Zhao, X. Hu, W. Zhou, J. Zhu, H. Li, "LDSA: Learning Dynamic Subtask Assignment in Cooperative Multi-Agent Reinforcement Learning," NeurIPS 2022 — [proceedings](https://proceedings.neurips.cc/paper_files/paper/2022/hash/0b4145b562cc22fb7fa50a2cd17c191d-Abstract.html). Abstract: subtask encoder, ability-based subtask selection that groups agents with similar abilities, regularizers that discourage frequent subtask changes; SMAC and Google Research Football. Code: not found in a GitHub search (gap). **(c)**.
- GoMARL: Y. Zang, J. He, K. Li, H. Fu, Q. Fu, J. Xing, J. Cheng, "Automatic Grouping for Efficient Cooperative Multi-Agent Reinforcement Learning," NeurIPS 2023 — [proceedings](https://proceedings.neurips.cc/paper_files/paper/2023/hash/906c860f1b7515a8ffec02dcdac74048-Abstract.html); code [github.com/zyfsjycc/GoMARL](https://github.com/zyfsjycc/GoMARL). Abstract: learns grouping "without domain knowledge," factorizes joint values into group-wise values. **(c)**.
- VAST: T. Phan, F. Ritz, L. Belzner, P. Altmann, T. Gabor, C. Linnhoff-Popien, "VAST: Value Function Factorization with Variable Agent Sub-Teams," **NeurIPS 2021** per OpenAlex (the brief's "AAAI 2021" appears incorrect) — bib-only. **(c)**.
- HSD: J. Yang, I. Borovikov, H. Zha, "Hierarchical Cooperative Multi-Agent Reinforcement Learning with Skill Discovery," AAMAS 2020 (OpenAlex); code [github.com/011235813/hierarchical-marl](https://github.com/011235813/hierarchical-marl). Bib-only. High-level picks discrete skills every k steps (from memory). **(c)**; optional **(b)** only if a "learned discrete high-level selector" variant beyond option-critic is wanted.
- REFIL: S. Iqbal, C. Schroeder de Witt, B. Peng, W. Böhmer, S. Whiteson, F. Sha, "Randomized Entity-wise Factorization for Multi-Agent Reinforcement Learning," ICML 2021 — [arXiv 2006.04222](https://arxiv.org/abs/2006.04222); code [github.com/shariqiqbal2810/REFIL](https://github.com/shariqiqbal2810/REFIL). Bib-only. **(c)**.
- Feudal MARL: S. Ahilan, P. Dayan, "Feudal Multi-Agent Hierarchies for Cooperative Reinforcement Learning," arXiv 1901.08492, 2019 — [arXiv](https://arxiv.org/abs/1901.08492). Bib-only. **(c)**.

### Inferences
- Closest analogue ranking: (1) ALMA (separate allocation learner + worker policies, discrete combinatorial allocation, value-based); (2) option-critic/HSD-style manager (separate discrete high level, PG-trained); (3) COPA (separate coach, but centralized and does not choose composition); role/grouping methods are farther because their "groups" are credit-assignment constructs, not physical capability changes.
- The three structural baselines that isolate MASCOT's claim with the least code are all *same-architecture, different-target* variants of the composition head: (i) PG manager (option-critic style), (ii) TD/Q-learning allocator (ALMA style), (iii) MASCOT's counterfactual-rollout regression. Together with (iv) flat PPO + exploration floor (Nachum 2019) and (v) capability-conditioned flat (Howell 2023) they answer "is it the head, the target, the exploration, or the features?".
- A novelty statement should not say "first to learn team composition"; ALMA (allocation learner), COPA (composition-aware coaching) and Howell (capability-aware) are direct precedents. A defensible claim is narrower: learning a *physically binding* composition decision in a decentralised asynchronous MacDec-POMDP, where the structural option is rare and PG on a shared actor provably/empirically starves it.

### Gaps
- No public code found for LDSA or Howell et al.
- I did not verify whether any 2024–2026 paper learns physical docking/merging decisions with MARL (likely covered by the modular-robot researcher).
- RODE/ROMA venues not re-verified in this session.

---

## Q4. Same-model planners as baselines, and how to match planning compute (decision time on a Raspberry Pi)

### Takeaway
MASCOT's k=4 paired one-step rollout over the scripted base rule is exactly **Bertsekas rollout**, and the multi-robot POMDP instance (Bhattacharya et al., CoRL 2020) is the **must-include** planner citation and template; it also shows the expected compute protocol (fixed per-stage time limit for all planners, POMCP and tuned MADDPG as comparators). **Dec-MCTS** is the natural decentralized planner with intermittent communication (optional); **Expert Iteration** and **Gumbel AlphaZero/MuZero** are the cite-only bridges between planning and learned values. Compute should be reported as a performance-vs-budget curve plus measured on-robot decision latency.

### Cited Findings

**Record 4.1 — Multiagent rollout (Bertsekas)**
- D. Bertsekas, "Multiagent Rollout Algorithms and Reinforcement Learning," arXiv 1910.00120, 2019 — [arXiv](https://arxiv.org/pdf/1910.00120); journal version in IEEE/CAA Journal of Automatica Sinica 2021 — [IEEE/CAA JAS 2021 issue 2](https://www.ieee-jas.com/en/article/2021/2), [author PDF](https://www.mit.edu/~dimitrib/Multiagent_Sinica_2020.pdf) (exact journal title/pages not verified). Abstract.
- What: one-agent-at-a-time control selection "unfolds" the joint control; per-stage computation O(nm) rather than exponential in the number of agents while keeping the cost-improvement property of standard rollout over the base policy — [arXiv](https://arxiv.org/pdf/1910.00120).
- **Verdict (c)** as theory credit; MASCOT's rollout planner should cite it and state whether it is all-agents-at-once or one-agent-at-a-time.

**Record 4.2 — Multiagent rollout for multi-robot POMDPs (template)**
- S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, "Multiagent Rollout and Policy Iteration for POMDP with Application to Multi-Robot Repair Problems," CoRL 2020, PMLR 155:1814–1828 (2021) — [PMLR](https://proceedings.mlr.press/v155/bhattacharya21a.html), [arXiv 2011.04222](https://arxiv.org/pdf/2011.04222.pdf). Verification: **full text**. (Brief's citation is correct.)
- Setup: up to 10 repair robots on a 32-location graph; truncated rollout with a known base policy plus terminal cost approximation; approximate policy iteration where successive rollout policies are approximated by neural-network classifiers, giving "additional significant performance improvement over the single online rollout iteration" — [PMLR](https://proceedings.mlr.press/v155/bhattacharya21a.html).
- Comparators: POMCP and MADDPG. MADDPG was run with "both the public source code provided by the MADDPG authors and the Berkeley Ray RLLib implementation" with "an extensive hyperparameter search," and "was consistently outperformed by the base policy"; standard (all-at-once) rollout was "unsuccessful for the 4-agent problem within a reasonable time limit (1 second per stage)"; POMCP handled 4 agents but not more; one-agent-at-a-time rollout performed comparably to standard rollout with much less computation — [arXiv PDF](https://arxiv.org/pdf/2011.04222.pdf).
- Decentralization: an appendix studies imperfect communication of controls with "signaling" (agents use base-policy estimates of others' controls) — [arXiv PDF](https://arxiv.org/pdf/2011.04222.pdf).
- **Verdict (a) must-include planner** (MASCOT's planner already is this). Adaptation: none beyond reporting variants. Fairness: the planner queries the simulator online; the learned head does not — so compare at matched per-decision latency *and* report total simulator calls.

**Record 4.3 — Dec-MCTS**
- G. Best, O. M. Cliff, T. Patten, R. R. Mettu, R. Fitch, "Dec-MCTS: Decentralized planning for multi-robot active perception," IJRR 38(2–3):316–337, 2019, DOI 10.1177/0278364918755924 — [SAGE](https://journals.sagepub.com/doi/reader/10.1177/0278364918755924), [author PDF](https://olivercliff.github.io/articles/best2018decmcts.pdf). Abstract.
- What: each robot keeps a probability distribution over joint plans and periodically exchanges compressed search trees; "assumes intermittent communication, is anytime, and is suitable for online replanning"; performs as well as or better than centralized MCTS even with significant message loss — [dblp/IJRR](https://dblp.uni-trier.de/rec/journals/ijrr/BestCPMF19.html), [summary](https://opus.lib.uts.edu.au/handle/10453/135053).
- **Verdict (b) optional**: the reviewer-recognised decentralized planner under intermittent comms. Effort: medium–high (macro-action tree per unit + plan-distribution exchange only within radio range). Fairness: same radio model, same per-decision time budget.

**Record 4.4 — POMCP**
- D. Silver, J. Veness, "Monte-Carlo Planning in Large POMDPs," NeurIPS 2010. **Unverified** bibliographic record in this session (API lookups failed); used as "state-of-art software" comparator in [Bhattacharya et al.](https://arxiv.org/pdf/2011.04222.pdf). **Verdict (c)** (or (b) per unit with base-policy rollouts; Bhattacharya found it did not scale past 4 agents at 1 s/stage).

**Record 4.5 — learned value + search**
- T. Anthony, Z. Tian, D. Barber, "Thinking Fast and Slow with Deep Learning and Tree Search" (Expert Iteration), NeurIPS 2017 — [arXiv 1705.08439](https://arxiv.org/abs/1705.08439) (Semantic Scholar). Bib-only. **Verdict (c)** — the planner-as-expert / network-as-apprentice template that MASCOT's head partially instantiates (see Q5).
- I. Danihelka, A. Guez, J. Schrittwieser, D. Silver, "Policy improvement by planning with Gumbel," ICLR 2022 — [ICLR](https://iclr.cc/virtual/2022/poster/6418), [mlanthology](https://mlanthology.org/iclr/2022/danihelka2022iclr-policy). Abstract: sampling actions without replacement fixes AlphaZero's failure to improve when not all root actions are visited; Gumbel AlphaZero/MuZero "significantly improve prior performance when planning with few simulations" (results down to n=2 simulations); code [github.com/google-deepmind/mctx](https://github.com/google-deepmind/mctx). **Verdict (c)/(b)**: cite for "few-simulation planning with a learned prior"; an optional hybrid baseline is "rollout planner with the composition head as leaf value at k simulations".

**Record 4.6 — engineered auction baseline**
- H.-L. Choi, L. Brunet, J. P. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation," IEEE T-RO 25(4), 2009, DOI 10.1109/TRO.2009.2022423 (Semantic Scholar). Bib-only. **Verdict (b)** — robotics reviewers commonly expect an auction/CBBA allocator; needs a coalition extension for tier-3 boxes (H-C-A). If MASCOT's scripted base rule already embodies greedy allocation, state why CBBA would reduce to it.

**Record 4.7 — how exemplars report planning compute**
- Bhattacharya et al. fix the same time limit (1 s per stage) for all planners — [arXiv PDF](https://arxiv.org/pdf/2011.04222.pdf).
- SADCHER reports per-decision time for instantaneous methods (22 ms per decision) vs total solve time for full-solution methods (MILP up to 12 min worst case) and uses sampled variants with 10 rollouts — [arXiv 2510.14851](https://arxiv.org/html/2510.14851v1).
- IR2 reports computation time (planning and map post-processing) as a metric — [arXiv 2409.04730](https://arxiv.org/html/2409.04730v3).
- Gumbel planners are evaluated across simulation counts down to n=2 — [ICLR 2022](https://iclr.cc/virtual/2022/poster/6418).

### Inferences
- Recommended compute protocol for MASCOT: (1) measure decision latency of every method on the actual Raspberry Pi (median and 95th percentile per FORM/ACQUIRE decision); (2) run the rollout planner at k ∈ {1, 2, 4, 8, 16, …} and plot makespan vs per-decision latency/simulator calls, marking the Pi's real-time budget; (3) report the learned head's offline rollout count (total simulator calls during training) so readers see that learning *amortizes* the same rollouts the planner spends online — this is the cleanest way to "separate 'abstraction helps' from 'learning helps'".
- If rollout(k=4) at matched latency matches the learned head, the paper's claim must shift to "amortization: same quality at a fraction of on-robot compute / no simulator on the robot"; if the head beats rollout at equal latency, the claim is "learning helps beyond one-step lookahead".
- Since MASCOT's planner and learner share the same macro-action abstraction and simulator, also report one planner that does *not* share the scripted base rule (e.g., Dec-MCTS with random/greedy rollouts) only if time allows — otherwise state that the rollout planner's cost-improvement property guarantees it is at least as good as the base rule.

### Gaps
- No published measurement of Bertsekas-rollout or MCTS decision latency on Raspberry Pi-class hardware was found (not searched exhaustively).
- POMCP and Tesauro & Galperin (1996) rollout bibliographic records not verified in this session.

---

## Q5. Estimator prior art: is "a learned value over discrete structural options trained on counterfactual rollouts" already a known method?

### Takeaway
Yes — as an *estimator*, it is rollout-based approximate policy iteration (RCPI, DPI, CBMPI), learning-to-search with one-step-deviation roll-outs (LOLS, AggreVaTe), and planner-distillation (Expert Iteration); paired/common-random-number rollouts are PEGASUS/TRPO-vine. Bhattacharya et al. (CoRL 2020) already distil multiagent rollout policies into neural classifiers for multi-robot POMDPs. MASCOT should cite these and claim only the *application/structure* (where the estimator is placed, and evidence that a shared PG actor starves the structural option), not the estimator.

### Cited Findings
- **RCPI**: M. G. Lagoudakis, R. Parr, "Reinforcement Learning as Classification: Leveraging Modern Classifiers," ICML 2003 — rollouts inside approximate policy iteration estimate state–action values so that a pure classifier (SVM/NN) learns the improved policy, avoiding value-function approximation — [mlanthology](https://mlanthology.org/icml/2003/lagoudakis2003icml-reinforcement), [UT summary](https://www.cs.utexas.edu/~shivaram/readings/b2hd-LagoudakisParr2003-classifiers.html). Abstract. **(c) must-cite**.
- **DPI**: A. Lazaric, M. Ghavamzadeh, R. Munos, "Analysis of a Classification-based Policy Iteration Algorithm," ICML 2010 — performance bound in terms of policy-improvement steps, "the number of rollouts used in each iteration," and policy-space capacity; JMLR 17 (2016) version uses a cost-sensitive loss weighting mistakes by regret — [ICML PDF](https://icml.cc/imls/conferences/2010/papers/303.pdf), [JMLR](https://jmlr.org/papers/v17/10-364.html). Abstract. **(c)** — gives MASCOT a theory hook for "how many branch rollouts per state".
- **CBMPI/AMPI**: B. Scherrer, M. Ghavamzadeh, V. Gabillon, B. Lesner, M. Geist, "Approximate Modified Policy Iteration and its Application to the Game of Tetris," JMLR 2015 (Semantic Scholar). Bib-only. **(c)**.
- **LOLS**: K.-W. Chang, A. Krishnamurthy, A. Agarwal, H. Daumé III, J. Langford, "Learning to Search Better than Your Teacher," ICML 2015 — [arXiv 1502.02206](https://arxiv.org/pdf/1502.02206) (author list partially verified: first three confirmed). It evaluates the chosen action and one-step deviations, "each of these deviations completed using the roll-out policy until an end state," trained by cost-sensitive classification; regret bound against a combination of the reference policy and own one-step deviations — [arXiv](https://arxiv.org/pdf/1502.02206), [summary](https://liner.com/review/learning-to-search-better-than-your-teacher). **(c) must-cite** — this is the closest match to "counterfactual branch rollouts per decision with a scripted reference policy".
- **AggreVaTe**: S. Ross, J. A. Bagnell, "Reinforcement and Imitation Learning via Interactive No-Regret Learning," arXiv 1406.5979, 2014 (Semantic Scholar). Bib-only. **(c)**.
- **Expert Iteration**: Anthony, Tian, Barber, NeurIPS 2017 — [arXiv 1705.08439](https://arxiv.org/abs/1705.08439). Bib-only. **(c)**.
- **Multi-robot precedent**: Bhattacharya et al. incorporate multiagent rollout "as building blocks in an approximate policy iteration scheme, where successive rollout policies are approximated by using neural network classifiers" — [PMLR](https://proceedings.mlr.press/v155/bhattacharya21a.html). **(c) must-cite**.
- **Common random numbers**: A. Y. Ng, M. Jordan, "PEGASUS: A Policy Search Method for Large MDPs and POMDPs," UAI 2000 — transforms a (PO)MDP into one with deterministic transitions given fixed random numbers so all policies can be evaluated on the same scenarios — [arXiv 1301.3878](https://arxiv.org/pdf/1301.3878), [mlanthology](https://mlanthology.org/uai/2000/ng2000uai-pegasus/). Abstract. **(c)**. TRPO (vine): J. Schulman, S. Levine, P. Moritz, M. Jordan, P. Abbeel, ICML 2015 — [arXiv 1502.05477](https://arxiv.org/abs/1502.05477) (Semantic Scholar). Bib-only. **(c)**.
- **Softmax-PG vanishing gradient**: J. Mei, C. Xiao, C. Szepesvári, D. Schuurmans, "On the Global Convergence Rates of Softmax Policy Gradient Methods," ICML 2020 — [arXiv 2005.06392](https://arxiv.org/abs/2005.06392) (OpenAlex). Additional supporting result: G. Li, Y. Wei, Y. Chi, Y. Chen, "Softmax policy gradient methods can take exponential time to converge," *Mathematical Programming*, 2023, DOI 10.1007/s10107-022-01920-6 (OpenAlex). Bib-only. **(c)** — strengthens the diagnosis of the flat-PPO split-option extinction (0.27→0.003).
- **Counterfactual baselines**: COMA (AAAI 2018, DOI 10.1609/aaai.v32i1.11794) and MA-POCA's attention-based counterfactual baseline — [arXiv 2111.05992](https://arxiv.org/abs/2111.05992). **(c)**; distinction: these marginalize a *learned* critic, whereas MASCOT branches the *simulator*.
- **Hierarchy = exploration**: Nachum et al. 2019 — [arXiv 1909.10618](https://arxiv.org/abs/1909.10618). **(c)**.

### Inferences
- Suggested wording: "The composition head is a rollout-based approximate policy-iteration learner (Lagoudakis & Parr 2003; Lazaric et al. 2010/2016) restricted to the structural decision, trained on one-step-deviation branch rollouts as in learning-to-search (Chang et al. 2015) with common random numbers (Ng & Jordan 2000; Schulman et al. 2015); Bhattacharya et al. (2020) apply the same rollout-then-distil idea to multi-robot POMDPs." The contribution then sits in (i) separating it from the PG task actor in an asynchronous decentralised MacDec-POMDP, (ii) the measured evidence that PG/CE/regression patches on a shared actor fail, (iii) composition features + cost prior.
- The ablation "head target = rollout regression vs TD (ALMA-style) vs PG (option-critic-style)" directly tests whether the rollout estimator is what matters, which is the natural question once the RCPI/LOLS lineage is cited.

### Gaps
- I did not find a published method that trains a *separate* structural-option value learner on simulator branch rollouts *alongside* a PG task actor in MARL; absence of evidence after a targeted (not exhaustive) search, so phrase any novelty claim cautiously.
- Tesauro & Galperin (NeurIPS 1996) on-line rollout policy improvement not verified.

---

## Q6. Evaluation conventions reviewers expect (baselines, seeds, held-out tests, ablations, sim2real) — with exemplars

### Takeaway
MARL venues expect ≥10 independent training runs with IQM and 95% stratified-bootstrap CIs (Gorsane et al., NeurIPS 2022; rliable); robotics exemplars typically use 3 seeds but compensate with large held-out test sets (100–500 unseen instances), engineered/planner baselines, out-of-distribution team-size tests, compute reporting, ablations, and a small hardware demo (2–4 robots). Several strong robotics papers include no learned MARL baseline at all; RL-venue papers include 3–5 learned baselines plus heuristics.

### Cited Findings

**Protocol references**
- Gorsane, Mahjoub, de Kock, Dubb, Singh, Pretorius, "Towards a Standardised Performance Evaluation Protocol for Cooperative MARL," NeurIPS 2022 — [arXiv 2209.10485](https://arxiv.org/abs/2209.10485). Full text. Meta-analysis of 75 papers (2016–2022); many papers omit the evaluation interval and number of evaluation runs, and the number of independent training runs shows "no clear standard" — [arXiv PDF](https://arxiv.org/pdf/2209.10485).
- Protocol defaults: T = 20M steps (on-policy) / 2M (off-policy); **R = 10 independent training runs**; **E = 32 evaluation episodes per interval**; evaluation every 10,000 steps; per-task mean return with 95% CI; normalised absolute return over 10×E = 320 episodes of the best joint policy; **IQM and optimality gap with 95% stratified bootstrap CIs, probability of improvement, performance profiles** (rliable); report all hyperparameters, code-level optimisations, compute; publish raw evaluation data and code; encourage moving beyond one or two environments and towards generalisation — [arXiv PDF](https://arxiv.org/pdf/2209.10485).
- R. Agarwal, M. Schwarzer, P. S. Castro, A. Courville, M. G. Bellemare, "Deep Reinforcement Learning at the Edge of the Statistical Precipice," NeurIPS 2021 (outstanding paper) — recommends IQM and optimality gap; library rliable ([github.com/google-research/rliable](https://github.com/google-research/rliable)) — [arXiv 2108.13264](https://arxiv.org/abs/2108.13264v4), [AIhub](https://aihub.org/2022/01/19/rliable-towards-reliable-evaluation-and-reporting-in-reinforcement-learning). Abstract.

**Exemplar baseline tables**
1. **Xiao, Tan, Amato (NeurIPS 2022)** — baselines: own family (Mac-IAC, Mac-CAC, Naive Mac-IACC) + primitive-action methods; optimal return line in Box Pushing; 20 independent trials, 10 test episodes every 100 episodes, ±1 s.e.; hardware warehouse tool delivery — [NeurIPS PDF](https://proceedings.neurips.cc/paper_files/paper/2022/file/1c153788756d35559c22d105d1182c30-Paper-Conference.pdf).
2. **ACE (AAMAS 2023)** — baselines: four planning methods "Utility," "Nearest" frontier, "RRT," "APF" (all using global information and replanning after every macro-action), plus Voronoi, MAANS and synchronous MAPPO; metrics Time/Overlap/Coverage/ACS; RL policies trained over **3 random seeds**, results averaged over **300 testing episodes** (100 per seed); real world: 10 random 15×15 maps × 5 runs; generalization to changed team size (e.g., 3⇒2, 4⇒3) — [AAMAS PDF](https://www.southampton.ac.uk/~eg/AAMAS2023/pdfs/p1108.pdf).
3. **Bhattacharya et al. (CoRL 2020)** — base policy, standard rollout, one-agent-at-a-time rollout, API with NN classifiers, POMCP, MADDPG (tuned with two implementations); equal 1 s per stage time limit; up to 10 agents; communication/signaling ablation — [arXiv PDF](https://arxiv.org/pdf/2011.04222.pdf).
4. **Howell et al. (CoRL 2023)** — five architecture variants as baselines/ablations; 3 seeds; 100 test teams; unseen compositions, sizes (up to 15 robots) and capability values; Robotarium hardware — [arXiv HTML](https://arxiv.org/html/2401.13127v1).
5. **ALMA (NeurIPS 2022)** — A-QMIX, REFIL, COPA, domain heuristics; 8 seeds (SaveTheCity) / 5 seeds (SMAC) — [ar5iv](https://ar5iv.labs.arxiv.org/html/2205.14205).
6. **SADCHER (Bichler, Matoses Gimenez, Alonso-Mora, IEEE MRS 2025)** — MILP optimum, HeteroMRTA (RL) and its 10-rollout sampled variant, greedy heuristic; **500 unseen instances**; out-of-domain N∈{3,5,20} robots, M up to 250 tasks; makespan and per-decision compute; Wilcoxon and binomial tests; S-Sadcher 3.8% optimality gap vs MILP, HeteroMRTA 21.5% — [arXiv 2510.14851](https://arxiv.org/html/2510.14851v1). (HeteroMRTA = W. Dai et al., "Heterogeneous Multi-robot Task Allocation and Scheduling via Reinforcement Learning," IEEE RA-L 2025, DOI 10.1109/LRA.2025.3534682 — [OpenAlex](https://api.openalex.org/works/doi:10.1109/LRA.2025.3534682); code [github.com/marmotlab/HeteroMRTA](https://github.com/marmotlab/HeteroMRTA), REINFORCE with decentralized sequential task choice per README.)
7. **IR2 (Tan, Ma, Liang, Chng, Cao, Sartoretti; arXiv 2409.04730 v3, Oct 2025; venue not verified)** — baselines: preplanned rendezvous and pursuit-based methods only (no learned MARL baseline); three large Gazebo environments; ablations on 3 test sets of 100 maps; communication modelled both as 30 m proximity and log-distance path loss; hardware with 3 robots; computation time reported — [arXiv HTML](https://arxiv.org/html/2409.04730v3); code [github.com/marmotlab/IR2](https://github.com/marmotlab/IR2).
8. **MAPPO (NeurIPS 2022 D&B)** — 10 seeds (MPE), 6 seeds (SMAC, median of final 10 evaluations of 32 games) — [arXiv 2103.01955](https://arxiv.org/abs/2103.01955).

### Inferences
- **Recommended MASCOT baseline table** (synthesis of the above):
  - Engineered: scripted base rule (B0); optionally CBBA-with-coalitions.
  - Planner (same model): Bertsekas/Bhattacharya rollout k=4 (plus k-sweep and one-agent-at-a-time variant); optional Dec-MCTS.
  - Flat learned: asynchronous MAPPO/Mac-IAICC with FORM as an option (MASCOT's current flat PPO), optionally with ACAC critic and death-masking/MA-POCA handling; IPPO-form variant is nearly free.
  - Capability-aware flat: Howell et al. (CoRL 2023)-style capability-conditioned policy with the *same* composition features.
  - Structural learned: (i) PG manager over compositions (option-critic style, same head); (ii) ALMA-style TD/Q-learning allocator (same head); (iii) MASCOT (rollout-regression head).
  - Ablations: flat PPO + exploration floor (Nachum 2019 test); CRN pairing on/off; k branch rollouts; cost prior on/off; replay on/off; head without composition features.
  - Bounds: perfect information, unlimited radio, per-world hindsight oracle (all three already planned — matches the "optimal return line" convention in Xiao et al.).
  - Excluded with one-line reasons: MAT, QMIX-family, RODE/ROMA/LDSA/GoMARL/VAST (synchronous joint steps / logical grouping), COPA and Mac-CAC (centralized execution; at most as privileged references), HIRO (continuous goals).
- **Seeds/tests**: ≥10 training seeds for the learned methods (Gorsane default) if compute allows, else ≥5 with IQM + stratified bootstrap CIs and say so; a fixed held-out test set of unseen worlds (≥100, consistent with Howell/IR2/SADCHER scale), paired across methods (same worlds, same random numbers) with a paired test (Wilcoxon or bootstrap) on makespan; separate OOD tests for 1→2 sets and larger N.
- **Fairness checklist**: same macro-action set, observation (unit belief), reward (makespan), simulator, env-step budget and hyperparameter-tuning budget for all learned methods; same radio model for all decentralized methods; per-decision latency measured on the Pi for every method; report safety/"dangerous failure" counts alongside makespan.
- **Sim2real**: robotics exemplars show 2–4 robot hardware runs with ~10 maps × few repeats (ACE, IR2, Howell); a small MASCOT hardware demo (1 set) is in line with convention; full statistics come from simulation.

### Gaps
- I did not survey 2026 CoRL/ICRA/RA-L papers exhaustively; the exemplar list is drawn from 2020–2025 papers verified in this session.
- IR2's final venue and ACE's code URL not verified.
- HeteroMRTA's own baseline table not verified (only its README and DOI).
