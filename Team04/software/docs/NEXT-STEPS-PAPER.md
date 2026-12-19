# MASCOT — Next Steps toward the Paper

*Written for the team. Last updated 2026-11-14. Companion: [PROJECT-HISTORY.md](PROJECT-HISTORY.md). The 11-14 block
and Section 0 are decided; the sections after them are history and candidates. Where the two disagree (names, figure
plan), the 11-14 block holds.*

## Decided 2026-11-14: the paper's structure (RSS, 8 pages plus appendix)

*Since 2026-11-16 the paper is written in `paper/mascot.tex` and tracked in `paper/PAPER-TRACKER.md` (sections,
figures, tables, equations, terms, open decisions). Where this block and the tracker disagree, the tracker holds. One
change already made there on 11-15: MASCOT names the robot system, and the learned part is "the learned policy".*

**Names.** MASCOT is the framework and its learned policy. The robots are counted in sets (1 set, 2 sets, 3 sets) of
three modules H, C, A.

**Problem.** Search and transport in an unknown room with a short radio range. One docked body searches slowly, so
the team may split to search and dock again to carry. The paper answers three questions, in this order.
1. Rule model, split forbidden against split allowed: how much splitting pays and how. (Finished: final test 11-08
   and the search-time record of 11-14, research log 8.77.)
2. Rule model against MASCOT: MASCOT is more robust and mostly faster at every team size. (Finished: final test.)
3. The framework extends to another robot system of the same kind. (Open: an s-bot type system in the fast
   simulator, 1 and 2 sets. The design is written before any run.)

**Contributions (short sentences, no numbers).**
1. We formalize multi-agent search, coalescence and object transport under partial observability and limited
   communication, and show that splitting a team pays only when it fits the job.
2. We present MASCOT, a framework that learns where to look, which boxes to carry and when to dock or split on top of
   engineered skills, and is more robust than a family of sound hand-designed rules at every team size.
3. We show that the framework extends across team sizes, to physics simulation with the full skill stack, and to a
   second robot system of the same kind.

**No new comparison-method experiments.** The hand-designed rules stay as the comparison. Learned baselines are not
run. Related work rests on the survey in `reports/MASCOT 세 결정별 선행연구 조사.md` (novelty sentence, Table I draft,
phrases to avoid).

**MuJoCo** is the sim-to-sim check of the final model and the source of videos and frames per case, not a second
test. The batch of 11-14 (research log 8.76) covers 1 and 2 sets. Known defect found 11-14: at the 2-set delivery
radius the Unload skill can miss the tower and leave a box outside (log 8.76, not fixed yet).

**Figures** (`research/figures/`, one folder per figure, quick-look copies `figN.png` at the folder root).

| Fig. | Shows | Folder | State |
|---|---|---|---|
| 1 | the whole scenario | `fig1/` | done |
| 2 | the robot: one module, docked modules, one set in three configurations, with the skills of each | `fig2/` | rebuilt 11-14, to review |
| 3 | the learning framework: one real decision followed from the robot's map to its use, the other two decisions below | `fig3/` | rebuilt 11-14, to review, caption to write |
| 4 | split forbidden against allowed, per team size | `fig4/` | chart done, MuJoCo frames to add |
| 5 | rules against MASCOT, per team size | `fig5/` | chart done, MuJoCo frames to add |
| 6 | another robot system | none yet | waits for the s-bot type runs |

Tables: `tables/`. Appendix figures (learning data, network inputs, rule model, per-setting results): `appendix/`.
Shared code: `lib/`. Earlier figures: `archive/`. Result charts are plain bar charts per team size and carry only the
numbers a reader needs. Build with the project Python (`/home/leesg17/miniconda3/envs/mascot/bin/python`), then
`python3 research/figures/lib/view.py` for the quick-look copies.

## 0. Decided 2026-11-09: positioning and comparisons

**Positioning.** The paper presents a robot type and how its decisions were learned, not a new learning method. MASCOT
is a team of modules that dock to carry and split to search. Its three decisions (dock or split, where to look, which
boxes) are learned on top of the robot type's engineered skills by rollout-based policy improvement over a hand-designed
base policy. The estimator is borrowed (Bertsekas' rollout, approximate policy iteration) and cited as such. The claim
is that this works and stays robust across team sizes, radio ranges and box mixes (pre-registered fast-sim final test,
11-04 and 11-08), then on other robot types (Fig. 5) and in physics and on hardware (Fig. 6).

**Why.** On the dev worlds, Teamformer given our inputs matched or beat our dock-or-split learner at two and three sets
(5.0 / 11.9 / 10.7 % vs 4.8 / 8.4 / 8.0 % faster than never splitting, nominal boxes, 1 / 2 / 3 sets). A race against
published per-decision learners would not support a "better method" claim, and building five more baselines was the
largest remaining cost.

**Comparisons.**
- Kept: the eight hand-designed rules, because they define the robustness measure (loss against the best rule of each
  setting). Teamformer (fair and faithful) and Teamformer with our where-to-look and which-boxes learning stacked on it
  stay as an analysis (the dock-or-split learner can be swapped), not as a contest.
- Dropped: the five baselines of [baselines_guide.md](baselines_guide.md) (M-P, M, CBBA, PL, C).
- Claims of 11-03 (section 1): D stays as the pre-registered test inside the framework (all three decisions learned vs
  dock or split only, passed); F shrinks to the Teamformer analysis.

**Figures (updated 11-09 evening, after feedback; numbering proposed).** All figures are achromatic and told apart by
line weight, dash and shape, except Fig. 1's MuJoCo scenes, which stay in colour. Sources are in `research/figures/`.
1 the problem and the policy on every robot (`fig1/`, with a key of the modules H head, C chest, A abdomen; the letters
stay); 2 the whole framework: robot type and rule model in, steps 1-5 and the training order, the final policy out
(`framework/`); 3 the rule model in the main text, as a diagram: the loop every unit runs, the task rule, and the three
decisions with the rule's choice and the standard method behind it (`rulemodel/`); 4 how each decision is learned, with
real data: data generation by Monte Carlo rollout, regression, improvement (`learning/`), plus Table I, the Q-networks'
inputs and outputs (`io/`); 5 why this robot type (`results/`), with configuration timelines of typical test missions
and videos (`videos/`); 6 robustness on unseen worlds (pre-registered final test); 7 other robot types; 8 MuJoCo with
every skill, then one physical set. Remaining: Fig. 7, Fig. 8, the Teamformer test and the stacked runs.

**Limitations to report (agreed 11-09).**
- The which-boxes network was fitted only on decisions with three or more options, but at run time it also scores
  decisions with two options (then the two rows differ only in the flag for the rule's own plan). The tested model is
  reported as it is.
- Per decision, the learned Q-networks predict single options poorly (held-out correlation of predicted and measured
  advantage 0.37 / 0.06 / 0.04 for dock or split / where to look / which boxes); the gains add up over a mission.
- At the decision level the rule's where-to-look block is no better on average than a random block among those it
  offers (89 vs 85 s lost to the best option); candidate generation does most of the work.

Working title (user, 11-09): MASCOT, Multi-Agent Search, Coalescence and Object Transport.

## 1. The claim we are working toward

**Redefined 2026-11-03 (user-approved; research log 8.53). This replaces the claim below, which is kept as history.**
**Headline (user, same day):** the contribution is the framework itself: one framework that learns the three decisions
together (exploration, composition, and skill use = work allocation) and extends to other team sizes and robots.
"Splitting helps" (A) is motivation, not a claim. B, D and F are the evidence that it works; E (extension) is a core
experiment, not an option. Precise wording: "one model" = three heads made by one training procedure and run as one
policy (not one network); "skill decisions" = which boxes a carrier takes, in what order, and when it delivers (level 2);
the next option inside a plan (level 1) stays engineered because learning it did not beat B0 (measured, log 8.40–8.43).
The paper no longer argues "the learned model beats the best rule". It argues:
- **A** — in one set, splitting beats one big docked robot (P0).
- **B** — across team sizes, box-type mixes, radio ranges and fields, no fixed rule is robust, while one learned policy,
  not told the setting, stays near the per-setting best everywhere (smallest worst-cell regret).
- **C** — the stakes grow with team size (the spread between rules widens).
- **D** — the three decisions must be learned together; learning the composition alone (Teamformer's scope) is less robust.
- **E** — the same framework re-learns for robots with other specs (system description only).
- **F** — the comparison methods are judged on the same grid.

Primary metric: per-cell regret = mean mission time minus the best rule's mean in the same cell (set count × box mix ×
radio, fields to be added); worst and mean per set count; test set once. Rules: P0, S1, MIX, MIX2, B0, D3, SDF.
Learned: composition (HC5c), exploration (EX2), work allocation (AL1); level-1 skill choice and execution stay B0's.
Dev standing: one set −14.5 % vs P0; three sets worst-cell regret +52 s vs +108 s for the best single rule (MIX);
two sets tie MIX (+138 vs +130 s) — the open weakness. **Baseline owners:** evaluate on the same grid and keys
(layout, seed, radio, box mix) under the current protocol (wide arenas, `FASTSIM_SENSE=b0`, ring fix TP, HOLD_S 120 s)
so that regrets can be computed. Novelty is claimed for the problem, the decision structure and the robustness result,
not for the estimators.

*Earlier claim (10-31):* A **learning framework for reconfigurable robot teams** in which the team's composition is a learned, decentralised
decision taken at meetings (C2), represented by what each composition would make carriable for the known demand
(C1), with the task-level policy learned separately. Instance: MASCOT, 2 sets × (H, C, A). Novelty is claimed for
the decision structure and its necessity, not for the estimators (branch rollouts, replay regression, PPO) — those
are borrowed and must be cited as such.

Evidence required (from the structural audit, section 9): 1 structural difference, 2 the borrowed baseline fails on
this problem's scenes, 3 a fair gain, 4 ablations, 5 transfer to other systems / sizes.

| Evidence | Status (2026-10-31) |
|---|---|
| 1 structural difference | done (composition head separate from the task layer; C1 features; options generated from the system description) |
| 2 flat baseline fails | done and measured (six causes, three failed patches) |
| 3 fair gain over the best engineered strategy | **first positive result, one set (option C, HC3):** held-out fast-sim test (94 layouts × 2) −9.25 % vs docked against B0's own chooser −6.76 %, success 358 vs 357 of 376, all six seeds; 2D (34 worlds) success 32 = 32, time −1.1 % on the 31 both finished; MuJoCo with a concurrent B0 repeat running. Two sets: the full learned policy was not better than D3p on three seeds |
| 4 ablations | partial (C1 off: 1 seed; no head = flat baseline); to do for option C |
| 5 transfer | none across systems. Across team size: HC4 (trained on two sets only) on three sets: tier-3 worlds −15.2 % vs docked, best rule −14.4 %, B0 per set +8.3 %; worlds without tier 3 −15.2 % vs the best rule −23.5 % (16 dev layouts × 2 seeds, radio 2 m). One head for 1–3 sets (HC5) in training |

Update 2026-10-31 03:30. (a) The one-set head HC3 behaves exactly as a two-line rule (split at the start, then keep
the composition): held-out −9.26 % vs the rule −9.25 %; its gain over B0 comes from B0's start estimate keeping the
three docked in 20 of 96 missions. Hindsight per-world best of the rules leaves only 3.9 pp (tier-3 worlds) and 0.15 pp
(none) — the one-set setting has little room for learning, with or without radio limits. (b) Same-abstraction rollout
planner (k 4 paired rollouts per option over B0's rule, unknown tiers resampled, unseen positions leaked): −9.48 %,
success equal — the learned head matches it at no decision cost (planner: 114 rollouts per mission, 4 s per decision
on the workstation). (c) Two sets (one tower, delivery radius 1.0 m by the user's decision): an asymmetric rule (one
set docked, one split) beats a B0 per set by 11–30 pp in tier-3 worlds and is within 0.5–1.5 pp of the hindsight
best: the open question is whether the learned head discovers such roles (HC4, with a set-rank feature, queued).
Update 13:30: (d) MuJoCo, worlds 43000–43009 (HC3 13 runs, B0 20 runs): success 7/13 vs 11/20, dangers 0 for both;
on the six worlds both finished, HC3 − B0 = +0.4 % (spread ±130 s; B0 alone differs 16–75 s between runs of the same
world): parity, and the fast-sim margin is below MuJoCo's run-to-run noise. Every failure is in the shared skill and
task layer. (e) HC4 at update 30: four of six seeds assign roles from the set-rank feature (seed 0: one set splits,
the other stays docked, in 24 of 24 missions); tier-3 worlds −11.6…−12.4 % vs the hand rule −15.5 % and B0 per set
+6.3 %; training continues to update 60. (f) HC4 held-out test at update 60 (48 layouts × 2 seeds, radio 1/2/3 m):
five of six seeds learn the role split; the best seed equals the hand role rule at 1 m (−13.2 vs −13.0 %) and is
0.5–1 pp behind at 2–3 m; in tier-3 worlds it is 10–31 pp faster than B0 per set and has the most successes (95 of
96 vs 92–94 for the rule and 90–91 for B0). One-set final numbers in the corrected simulator: HC3 −8.96 % (= the
two-line rule), B0 −6.64 %.

Update 19:50. (g) Shared-skill fix (user-approved): LoadBox with a box already aboard closes its front gate before
backing off, and after a tip push the gate caught the fallen box (MuJoCo 43007; second loads 9/22 vs 131/157 with an
empty train). A shorter push when a box is aboard (0.03 m instead of 0.08) on the 36-world skill trial: second loads
20/27 → 26/27, paired, none worse (exact McNemar p = 0.031); it is now the default. It changes the skill both
deciders use, not the learned decision. (h) Three sets: 15 boxes, one tower, delivery radius 1.5 m (0.5 m per set, as
for one and two sets); at 1.25 m the tower had no room for 15 boxes. B0's code needed two exact speed-ups to run
there (its bundling enumerated every permutation and its estimate every tier draw: 789 s per fast-sim mission, now
2.2 s, same decisions). (i) The six-module MuJoCo stack is built in a separate workspace: the second set's names and
dock tags, a mission node per set, and a team link (each set always shares its bodies, for avoidance; what it knows is
merged only within radio range, as in the fast simulator). Its first trial is running.

Caveats for the one-set result: the six seeds converged to one policy (it must be shown not to be a hand rule in
disguise: decision analysis, ablations); in the one-set MuJoCo setting the set shares one map, so the knowledge-carrying
part of the claim (C2) is not exercised there; it needs radio limits or two sets.

## 2. Paper plan and comparison set (2026-10-31; structure B 11-01)

*Superseded by section 0 on 2026-11-09; kept as history.*

Target: IROS 2027 (6 + 2 pages; to confirm). Basis: the related-work survey (`reports/MASCOT 비교군 선행연구 조사.md`,
notes in `research_notes/`) and the user's rules of 10-31: MuJoCo decides; one set needs parity with the best rule; with
more sets one model must be robust across settings and beat the comparison methods; one or two representative rules,
not a list of own rules; the real robots are **one set**.

**Scope: structure B (user, 11-01).** Two decisions are learned: **where to explore** (an exploration-goal policy over
the unit's frontier candidates, CATMiP-like) and **how the team is composed** (the composition head, HC5). Inspection,
loading, delivery, the execution of a merge and every skill stay B0's engineered layer for every method. The claim is
the exploration–transport trade-off learned jointly: splitting adds an explorer and gives up carrying, docking the
reverse, and where each unit looks decides when that pays. Gate first: the learned exploration was faster than D3p's in
the fast sim on 10-28 (all boxes named 460 vs 720 s at 1 m nominal, 308 vs 327 s at 3 m no3; the full policy lost on
carrying after discovery and merge timing), measured before the 10-30 fidelity fixes, so re-measure it before building
on it; if it does not beat B0's exploration in MuJoCo, the paper falls back to structure A (composition only).

### 2.1 Outline
| Section | Content |
|---|---|
| I Introduction | reconfigurable teams; exploration and composition as one trade-off; contributions below |
| II Related work | (a) learned exploration under limited radio: CATMiP RAS 2025, IR2 IROS 2024, and the planner Bramblett et al. IROS 2022; (b) learned explore-and-allocate: Zhu TASE 2025, DISPATCH, NCADRL4TEA, HIG-SAR, DynaHMRC T-RO 2026 (single-robot tasks or LLM); (c) learned team formation and coalitions: **Teamformer ICRA 2026**, IAOM RA-L 2026, Bezerra RA-L 2025, HetMRTA RA-L 2025; (d) reconfigurable robots and the decision to couple: Butler, O'Grady 2010, SMORES-EP, Pathak 2019, modular vehicles (Liu TR-B 2024); (e) estimator lineage: rollout policy iteration (RCPI, Bertsekas / Bhattacharya 2020), LOLS, ExIt, ALMA |
| III Problem | MASCOT, compositions and what each carries / senses, contact-limited knowledge, MacDec-POMDP with merging deciders, makespan objective |
| IV Method | exploration-goal policy and composition head at the unit's events, options from the system description, C1 features, counterfactual branch targets for the composition (paired, CRN), engineered execution layer |
| V Experiments | E1–E6 (2.2) |
| VI Limitations | execution engineered; little headroom over rules at 1–2 sets; hardware one set; transfer to other systems not shown |

Contributions (draft): 1 the problem; 2 the measured failure of a flat learner on the composition decision (the split
option dies out); 3 separate learners for where to explore and how to be composed on an engineered execution layer, the
composition value learner generated from the system description; 4 results: learning both beats learning either half
(factorial), one model across team sizes matches the per-setting best rule, and beats the adapted prior methods
(CATMiP, Teamformer, flat MAPPO, a rollout planner) — to be shown — in MuJoCo (1–2 sets) and on the robot (1 set).
Not to claim: first learned split/merge (Pathak, Liu, Teamformer), first decision to couple (O'Grady, Butler), first
learned explore-and-allocate (Zhu, DISPATCH, NCADRL4TEA), a new estimator, beating the best rule at one set, transfer
to other robot systems.

### 2.2 Experiments
| ID | Where | What | Rows |
|---|---|---|---|
| E1 | fast sim | why separate learners: flat MAPPO (everything learned, FORM an ordinary action) vs ours; split-option probability over training, final time | M, ours |
| E2 | fast sim, held-out | **factorial**: exploration {B0, learned} × composition {B0's chooser, learned}; N = 1, 2, 3 (+ 4 never trained) × radio 1/2/3 m × tiers {nominal, no3} | F00 = B0, F01 = HC5, F10, F11 = ours; R0, R2, references |
| E3 | fast sim, held-out | adapted prior methods, same settings as E2; time vs P0 (paired), success, gap to the per-setting best rule (max, mean), mean over settings | 2.3 |
| E4 | fast sim | ablations (2.5) | ours variants |
| E5 | MuJoCo | one set: ours, B0, S1 (parity); two sets: ours, B0 per set, MIX, T, and C if its fast-sim gap exceeds MuJoCo's noise; fast-sim ↔ MuJoCo agreement per method | subset |
| E6 | robot, one set | ours and B0, a few missions each, dangers 0 | — |

### 2.3 Comparison set (final, 11-01)
Implementation guide for the team members who build them (titles, code, plug-in points, specs):
[comparison_candidate.md](comparison_candidate.md).

Every method below is moved into this problem the same way (the protocol IAOM also used): the decision it was designed
for is replaced, everything else is the same for all — macro-options and their events, the knowledge model (merged only
within radio range or when docked), the execution layer and skills, the training distribution (N 1–3, radio, tier-3
share U(0, .5)), the environment-step budget, 6 seeds, all reported. Each learned method is exported to numpy for the
mission node so that it can go to MuJoCo like ours.

**Rules and references (exist).**

| ID | What | Role |
|---|---|---|
| R0 | P0, always docked (B0's exploration) | normaliser; never reconfigure |
| R1 | B0 (per set) | the engineered system = factorial cell F00; MuJoCo reference |
| R2 | best fixed rule: S1 / MIX / MIX2 at 1 / 2 / 3 sets | shown across all settings: none is best everywhere |
| Ref | oracle rule selector (knows N and the tier regime); perfect information (`known=True`) | upper references |

**Adapted prior methods (to implement).**

| ID | Method | Replaces | Spec | Question it answers | Effort | Priority |
|---|---|---|---|---|---|---|
| T | **Teamformer, fair** (ICRA 2026; github.com/njayboehme/Teamformer, MIT) | the composition head (our exploration kept) | encoder over the set's units and the groups within radio range, demand from the group's belief (= HC5's C1 features); autoregressive decoder over the masked target compositions; PPO with a centralised critic | does a published learned composition policy with the same information do as well? | 3–6 days + numpy export | must |
| Tf | Teamformer, faithful | as T | only its own state: the requirement vector of discovered boxes, its reward (completion + time + capability match) | the published method as is | +0.5 day | should |
| C | **CATMiP, adapted** (RAS 2025; github.com/mylad13/CATMiP) | the exploration policy (our composition head kept) | AMAT encoder–decoder over the units of the communication group, class encoding (H, C, A, trains), macro-action = an exploration goal among the unit's candidates, asynchronous PPO; trained with contact-limited sharing as well as its own always-connected setting | does a published learned heterogeneous exploration policy do as well? | 1–2 weeks | must |
| M | flat MAPPO | both (and the execution choices) | the old flat PPO renamed: candidate attention, per-agent critic, FORM an ordinary option, set id added, same tuning budget, learning curves published | standard MARL; E1 | 1 day | must |
| PL | rollout planner, no leaks | both | `plan_baseline.py` over B0's rule, deciding the composition and the exploration goal among the top-k candidates by paired rollouts; unseen boxes and tower resampled from the unit's belief and the layout prior; k ∈ {1, 2, 4, 8}; latency on the Pi | why learn instead of planning online? | ~1 week | must |
| Z | role selection (Zhu et al. TASE 2025; github.com/linaug/Role_selection) | the composition head | hierarchical MARL learns each module's role, explore or serve; the composition follows the roles (serving modules dock, exploring ones undock) | learn roles instead of compositions? | ~1 week | should |
| BP | Preplanned (Bramblett et al. IROS 2022; MATLAB code) | the exploration policy | frontier exploration with timed rendezvous, its time budget swept | an engineered exploration that plans meetings | 2–4 days | optional |

**Not compared (cited, one line each).** IAOM (centralised coordinator, map and task locations known, only the
requirements unknown, homogeneous, no radio limit); HetMRTA, CBBA, Dai 2024 (allocators with known tasks); IR2
(homogeneous, coverage only; C covers learned exploration with classes, asynchrony and limited radio); NCADRL4TEA,
HIG-SAR, DISPATCH, DA-HGNN (single-robot tasks); Bezerra 2025 (no exploration objective, no code); DynaHMRC and other
LLM planners (off-board); Butler, O'Grady (engineered; their behaviours are R0 / the S1 family); IM-RMARL, DMADDPG
(reconfiguration exogenous by their abstracts); CASH, HetGPPO (no composition decision). The old L2 (MAPPO chooser) and
L3 (value-based chooser) are now ablations of the composition learner's target (2.5).

### 2.4 Bounds and references
Perfect information (`known=True`: −25…−28 % at 6–7.5 m, −39 % at 9–12 m), unlimited radio, the per-world hindsight
best of the rules, the oracle rule selector.

### 2.5 Ablations of ours (fast sim, 3 seeds each)
Composition target: policy gradient (MAPPO-style) / TD (ALMA-style) / counterfactual (ours); C1 features off; set-rank
feature off; the exploration policy's peer features off; cost prior off; CRN off; k ∈ {1, 2, 4}; replay window; the
liveness and last-carrier rules off; per-N heads vs one head across N.

### 2.6 Fairness and reporting (every method)
- Same events, options (all three teams), information (the unit's knowledge, merged within radio range), deployment
  (greedy), training distribution and budget; held-out test sets used once; every seed reported.
- MuJoCo (user's rule, 10-31): overall success; failures by layer (skill / environment vs decision; a deadlock or a
  regroup loop counts against the method); paired time on the worlds every method finished; exposure (H-C-A trips to a
  crowded tower, docks per mission).
- A difference goes to MuJoCo only if its fast-sim size exceeds MuJoCo's run-to-run noise (16–75 s per world); the number
  of MuJoCo worlds is sized from the fast-sim effect.

## 3. Evaluation protocol (keep as is, add the last two)
- Six regimes: radio {1, 2, 3} m × {nominal tiers, no tier 3}; dev set 48 layouts × 2 seeds; paired against every rule.
- Greedy with deployment rules (the policy the robots would run) as the primary estimator; sampled mode secondary.
- Three training seeds per claim; report all, not the best.
- Per-module audit (who explores, redundancy, time to find all), decision audit (one-step regret and timing),
  exploration audit (look redundancy split into known / unknown).
- **To add**: the held-out test set `layouts/test_b10_6to7.5.json` (96 layouts, never used so far) for the final numbers
  of each claim, once; a fixed random-physics-seed set for the hardware-facing numbers.

## 4. Scaling the model (what "generality" needs)

| Axis | Current | Next | What it tests |
|---|---|---|---|
| Arena | 6–7.5 m sides | 9–12 m (dev layouts exist), 12–15 m | carrying distance vs sensing; the known bound widens to −39 % |
| Boxes | 10 | 12, 15 (user's original scope) | more trips per discovery; multi-box bundling |
| Lidar range | 3 m (calibrated) | randomise 3–12 m (the purchased lidar is nominally 12 m; measure the box-detection range at the real scan height first) | detection vs identification regimes |
| Sets | 1, 2, 3 (3: 15 boxes, radius 1.5 m, 7.5–9 m arenas) | one head across 1–3 (HC5); held-out N; 4 sets | asymmetric roles: one set scouts while others carry — where H+C+A becomes useful |
| Cross-set coupling | off | on for ≤ 4 modules per contact group (Bell(4) = 15 compositions), pairwise beyond | the composition space generated from the descriptor |
| Second system | — | candidates: a marsupial carrier + 2 scouts that ride on it; a 4-module MASCOT (H-C-C-A); an aerial scout + ground carriers | one code path, descriptor only |
| sim2sim | adapter built (Oct 29–30) | **option C (user, Oct 30):** the learned composition head chooses H-C-A vs H-A + C at B0's events; B0's task layer and skills do the rest (`planned.py`, `head_train.py`, mission node `MASCOT_LEARNED_HEAD`). The full learned policy matched B0's success in 2D but was 1.1–2.4× slower | whether the learned decision transfers to physics with the real stack; B0 in MuJoCo: 6/10 on worlds 43000–43009 (fast sim and 2D: 10/10) |
| Hardware | — | **one set** on the real robots (user, 10-31): HC5 and B0, 1 m hotspot radio; more sets are simulation only | sim2real on the decision layer only |

Order proposed: finish evidence 3 on the current setting → ablations → arena/boxes/N scaling → second system → sim2sim.

## 5. Open technical issues (with the measured facts behind them)

1. **Seed bistability of the start decision — fixed (v8).** Cause: the start target was fat-tailed (saturated ±900 s) with
   ~8 samples per update, so its replay mean sat near 0 and the head learned exactly that. Fix: branch targets saturated
   at ±300 s and a randomized in-training comparison that also uses free starts that stayed (`--branch-clip 300 --s-mc`).
   All three seeds now split at the start in every regime.
2. **Cross-set coordination (E3b)** — both sets crowd the same corner (video); the per-set head decides blind at t = 0.
   Plan: initial contact pass + the other set's composition in the head's state; the asymmetric-role strategy
   (M2scout240) is the measured target.
3. **Post-split play 3–9 % behind the hand rule in no-tier-3 regimes** — not single-step quality (regret 0–1 %) but
   sequence-level: relay timing and exploration allocation. VOI as *shaping* did not help; VOI as *features* untested.
4. **Decision-time sink** — RENDEZVOUS re-decisions to a partner already in contact (27–43 per episode vs 2 for the rule);
   halved by a candidate rule; a FOLLOW/escort option is a candidate.
5. **EXPLORE picks near teammates** (81 % of the few explicit EXPLORE decisions) — small, but a clean target for a
   coordination feature.
6. **Simulator fidelity** — no path-crossing interference; merge-spot choice absent; +8–13 % slow vs B0. Re-calibrate
   after each rule; measure the sim2sim gap once the adapter exists. Fixed Oct 27: the learner's FORM now executes the
   rules' own primitives (it was 5–23 s cheaper per coupling); the time feature no longer depends on the horizon; all
   tools play the same deployed policy (`diag/tool_consistency.py`, run before every judgement).
7. **Deployment** — the greedy policy needs the watchdog (WAIT loops) and the switching margin; both are in `TeamPolicy`.
8. **Fast-sim fidelity, Oct 30 evening (fixed).** (a) The tower's room: B0's delivery geometry (free bearings per train length, the arc a laid line blocks, whether the lines still to come fit) now runs in the fast simulator, generated from B0's own code (`ring.py`); (b) B0's bundling rule (one more box aboard only while the tower keeps room); (c) B0's own chooser (`planned.b0_rule`); (d) all three of B0's teams, H-C-A, H-A + C and H, C, A apart (the user: removing an option would need its own justification in the paper; "never chosen" is now a measured result); (e) regroups without deadlock. Agreement with 2D on 34 worlds: success 29/34 for B0, time ×1.105.
9. **MuJoCo failures in the shared stack (B0, Oct 30)** — all four lie in the skill and task layer that B0 and option C
   share, and none is modelled by the fast simulator: (a) a merge Dock that did not latch, then no room to back off for
   a retry; (b) the tower ringed by laid boxes, so the long H-C-A train with a tier-3 box found no unload pose (also the
   one 2D failure of the first option-C head); (c) the scout touched a 12 mm chair leg (all boxes delivered, judged a
   failure); (d) a pushed box left lying under the train's nose, then 12 blocked turns, ~1 m odometry drift and rejected
   relocalizations. Fixing them changes the B0 baseline, so it is the user's call; (b) is the one that could also become
   a fast-sim feature (composition-dependent reachability of the tower).

## 6. Prior-art checks still open
Survey of 10-31: `reports/MASCOT 비교군 선행연구 조사.md`. Full texts still to read (IEEE via the university):
- Read (11-01): **Teamformer** (Boehme & Hollinger, ICRA 2026, pp. 495–502) — the one direct competitor, and the same
  decomposition as option C: PPO learns only join / split / maintain (autoregressive desired capabilities); task
  allocation (a TSP order fixed at the start, with rewiring) and motion (A*) are engineered; every task's position and
  requirements are known to every team (tasks added mid-episode in an ablation are known at once); reconfiguration is
  instantaneous and free (join within r_j, split = two teams on one cell); teams see other teams within r_s; reward =
  completion + time penalty + capability-match shaping. Baselines: Deep Set, GNN, a heuristic, OR-Tools; 50 trials;
  Robotarium with 4 and 20 robots. Its stated future work is MASCOT's setting: carrying capacities and uncertain task
  locations and requirements.
- Read (11-01): **CATMiP** (Farjadnasab & Sirouspour, RAS 194, 2025) — learns only exploration goals (a cell in a 7 × 7
  window per robot) for explorer / rescuer classes; one target; no explicit team decision; trained always connected on a
  shared map; at execution a coordinator per communication group runs the policy; 2D Minigrid, no hardware; baselines
  APF, Utility, Nearest, RRT (MARL omitted as "ambiguous"); 285 h training. The comparator if exploration is learned.
- Read (11-01): IAOM (Long & Liang, "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for
  Dynamic Multi-Robot Cooperative Task Allocation", RA-L 11(8):9120–9127, 2026) — centralised coordinator, known grid
  and task locations (only each task's required robot count revealed by a scout visit), homogeneous robots, GAT-PPO plus
  a centralised capacity-constrained assignment, A*; baselines Hungarian, greedy, MSMRTA, HeteroRL, ScheduleNet, all
  moved to one shared interface; 3 seeds, best kept. Cite only.
- IM-RMARL (Mechatronics 2024) and DMADDPG (ICRA 2024): is the reconfiguration a policy action (abstracts say exogenous)?
- Butler ISIC 2012 and Butler & Hays RAS 2015 (the split/merge auction; DARS 2008 is reactive behaviours only).
- Liu et al. TR-B 2024 (DQN split/merge of modular buses): central or per vehicle.
- Read (10-31): Bramblett, Peddi, Bezzo IROS 2022 — explore / rendezvous / allocate by hand-weighted rules, tasks only
  faster with more robots (no coalition requirement), cluster auction centralised when all connected; compared only
  with an ablation and an always-connected team. The repo's "Bramblett & Bezzo IROS 2023" matches no verified record
  (ICRA 2023, Frontiers 2023, IROS 2024).
- Estimator citations to give: Schulman 2015 (vine), Anthony 2017 (ExIt), Danihelka 2022 (Gumbel MuZero completed
  values), Mei 2020 (softmax PG extinction), Nachum 2019 (why hierarchy helps).

## 7. Suggested order and rough timeline
1. v9 verdict (fixed simulator) — 1 day. If three seeds beat −13.3 %: evidence 3 on the dev set; run the held-out test once.
2. Ablations (section 2.4) — 2–3 days of compute.
3. Structure B (§2): re-measure learned exploration (gate) → our exploration policy + HC5 → M, T, C, PL (must) → Tf, Z (should) → ablations — about 5–7 weeks single-threaded, much of it parallel.
4. E3b (cross-set roles) and N = 3 — 1 week.
5. Second system descriptor — 1 week.
6. sim2sim adapter and MuJoCo comparison with B0 — adapter done. HC2 (Oct 30) failed the 2D gate (success 28 vs B0 32 of 34; its extra failures: the docked train could not reach the tower ringed by laid boxes). The fast simulator now models B0's tower room, bundling rule, own chooser and all three teams; B0 is the reference there (−9.0 % vs docked on dev). HC3 (6 seeds) in training, then held-out test → 2D gate → MuJoCo with a concurrent B0 repeat.
7. Team size (Oct 31): HC5 (one head, 1–3 sets) → per-N held-out tests → zero-shot to an unseen N → 4 sets.
8. Two-set MuJoCo: the six-module stack → B0 per set, the role rule and the learned head on the same worlds.
9. Hardware trials — after the robots exist.
