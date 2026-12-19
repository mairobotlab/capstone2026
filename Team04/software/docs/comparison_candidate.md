# MASCOT — Comparison candidates: what to implement and how

> **2026-11-07: for CATMiP (C), CBBA, flat MAPPO (M), MAPPO on our structure (M-P) and the rollout planner (PL), follow [baselines_guide.md](baselines_guide.md)** — it replaces this file's layouts, budget rule, onboarding check and schedule. This file stays as background on the literature.

*Written for the team members who implement the baselines. No knowledge of MASCOT's code is assumed: everything
you need to plug a method in is in sections 1–2, and who does what and when is in section 8. The papers' texts are
in `papers/` (see its README; private repository only: the IEEE texts are under the university's licence). Last
updated 2026-11-01. Paper plan and claims: [NEXT-STEPS-PAPER.md](NEXT-STEPS-PAPER.md) §2 (structure B). Survey
behind the choice: `reports/MASCOT 비교군 선행연구 조사.md`.*

## 0. The problem in one page

- **The robots.** Small wheeled modules H (head), C (chest), A (abdomen) that dock nose-to-tail into trains. One *set* is
  one H, one C, one A. What a unit can do depends on its composition:

  | Composition of a set | Carries box tiers | Independent explorers |
  |---|---|---|
  | H-C-A (docked train) | 1, 2, 3 | 1 |
  | H-A + C | 1, 2 (H-A); C carries nothing | 2 |
  | H + C + A (all apart) | nothing | 3 |

  Docking also makes the members share knowledge by wire, and only the front module's camera looks. Docking takes
  about 18 s plus staging; a full split-and-regroup costs 150–200 s.
- **The mission.** An unknown room with furniture (sides 3–6 m for one set, 6–7.5 m for two, 7.5–9 m for three).
  The number of boxes is known (5 for one set, 10 for two, 15 for three); their positions and tiers and the position
  of the delivery tower are not. A lidar (3 m) detects objects, the camera (1 m) names a box's tier. Every box must be found, identified, loaded and carried to the tower.
  Objective: minimum mission time (makespan), maximum success.
- **Communication.** A unit knows only what it has seen or been told. Knowledge merges when two units are within radio
  range (1, 2 or 3 m) and otherwise travels only by being carried.
- **Decisions** are made per unit, asynchronously, when its current option ends or something new happens.
- **What the paper learns (structure B).** Two decisions: **where to explore** and **how the set is composed** (stay
  H-C-A, split to H-A + C, or go apart). Everything else — inspecting, loading, delivering, executing a merge, the
  skills — is a fixed engineered layer ("B0") shared by every method.
- **What a baseline is here.** No published method solves this exact problem. Each baseline is a published method
  *moved into this problem*: it replaces the decision it was designed for (exploration, composition, or both), and
  everything else stays identical for all methods (section 2).

## 1. The test bed you implement against

All code is in `research/fastsim_20261021/` (Python 3.12, numpy, PyTorch; environment in §8.2). The fast simulator is
event-based: 0.3–3 s per mission (more with three sets).

### 1.1 Simulator loop (`sim.py`)
```python
env = Env(System(SPEC), layout, seed=..., horizon=3600., comm_range=1.0, tier_override=..., share_plans=True,
          reconfig='primitive', known=False)          # head_train.make_env(...) builds exactly this
while not env.done:
    for uid in env.decision_units():                  # units that must decide now
        cs = env.candidates(uid)                      # list of dicts, one per option
        env.act(uid, policy.choose(env, uid, cs))
    env.advance()
```
- Option kinds in `cs`: `EXPLORE`, `INSPECT`, `ACQUIRE`, `DELIVER`, `RENDEZVOUS`, `RALLY`, `WAIT`, and the coupling
  primitives `DECOUPLE`, `COUPLE`, `ACCEPT`, `REJECT`.
- An `EXPLORE` candidate: `dict(kind='EXPLORE', target=(x, y), cells=<unlooked free cells in its 0.5 m block>,
  dist=<path length m>, rank=k, block=(i, j), sector=s)`. The simulator offers the best 4 blocks by
  `cells / (1 + dist)` plus the best block of each sector not yet offered.
- A unit's knowledge: `env.units[uid].know` — `objs` (records of boxes / things: position, tier or `None` if not yet
  named, state), `looked` (boolean grid of cells its cameras covered), `goal` (the tower if known), `last` (last known
  pose and time of other modules). Only this may be used by a decentralised policy; `env.objects` is the ground truth.
- `known=True` gives every unit the full map of boxes and tower at t = 0 (the perfect-information bound).
- `env.component(uid)` lists the units uid can exchange knowledge with now, directly or relayed: its connected
  component of the contact graph (units within radio range, the graph over which knowledge merges), uid first.

### 1.2 The engineered layer and the two plug-in points (`planned.py`)
`planned.Planned(chooser, explorer=None)` is B0's task layer as a policy for the loop above. It calls your code at two
points:

| Plug-in | Signature | Called when | Exists? |
|---|---|---|---|
| **composition** | `chooser(env, uid, now, options) -> one of options` with `now`, `options` ⊆ `('HCA', 'HA+C', 'H+C+A')` | at the set's events: the start, a box named or delivered, the tower found | yes (`planned.split_once`, `planned.HeadChooser` are examples) |
| **exploration** | `explorer(env, uid, cands) -> one of cands` (the object itself, not a copy) with `cands` the unit's `EXPLORE` candidates | whenever B0's layer decides to explore (all four places: `Planned._scout` and the three calls of `rules._greedy`) | yes (11-01); `explorer=None` takes the first offered, as B0 |

Verified (11-01, `research/fastsim_20261021/diag/plugin_check.py`): with `explorer=None`, and with an explorer that
returns the first candidate, every one of 5,896 missions (1–3 sets; P0, D3, B0, S1, MIX, MIX2, the HC3 and HC4 heads,
and the rules sharing `rules._greedy`) repeats the unchanged code's actions exactly; every one of 39,603 EXPLORE
actions is the object the explorer returned; an explorer returning the last candidate changes 2,305 missions (the hook
is live); a copy is refused. `env.component` equals the union-find components of the contact graph at every step of
104 missions (106,181 checks). After any change to `planned.py`, `rules.py` or `sim.py`, rerun it: `ref <out.json>`
before the change, `check <out.json>` and `component` after. Code that builds its own `Planned` (training rollouts:
`head_train.rollout`, `plan_baseline`) must pass the same explorer.

Features you may reuse for the composition decision: `compose.features(env, uid, opts, set_level=True)` returns the
group's state vector (23 values: time, radio, module letters, known boxes per tier the group can / cannot carry, the
set's other modules and how long ago they were seen, cargo, tower known, unexplored share, ...) and one vector per
option (22 values: stay flag, cost, unit types, boxes gained and lost per tier, can carry tier 3, free scouts, the
tower's room, roles). Exact definitions: `compose.state`, `compose.option`.

### 1.3 Settings and data (`layouts/`)
| Sets N | Boxes | Train | Dev (tuning) | Test (final, run once) |
|---|---|---|---|---|
| 1 | 5 | `train_mj5a.json` (the first 480 of `train_mj5.json`, with the load-approach tables) | `dev_mj5.json` | `test_mj5.json` |
| 2 | 10 | `train_b10r1_6to7.5.json` | `dev_b10r1_6to7.5.json` | `test_b10r1_6to7.5.json` |
| 3 | 15 | `train_b15r15_7.5to9.json` | `dev_b15r15_7.5to9.json` | `test_b15r15_7.5to9.json` |
| 4 | 20 | — (never trained on) | — | to be generated by the method owner |

- Radio: N = 1 runs with unlimited radio (one set shares its map); N ≥ 2 with 1, 2 and 3 m.
- Tiers: `nominal` (uniform 1–3) and `no3` (tier 3 → 2) at evaluation; training draws a tier-3 share in U(0, 0.5)
  per episode (`head_train.make_env(..., p3=...)`).
- Training loop template: `head_train.py` (`episode`, `rollout`, `evaluate`). Evaluation protocol: `diag/head_test.py`
  (every arm on the same layouts × 2 seeds × tier regimes × radios, paired time vs P0). It takes rules and composition
  heads today; add your chooser or explorer as one more arm (`head_train.evaluate` builds the policy per arm).

### 1.4 Going to MuJoCo
A learned method is exported to `.npz` (template `export_np.py`) and runs inside the robots' mission node with numpy
only (no torch on the robots): `MASCOT_LEARNED_HEAD=<file.npz>` → `sim2sim.learned_choose` → the same `chooser` call
on the robot's belief. Your method must therefore provide (a) a numpy forward pass and (b) a loader returning a
callable with the plug-in signature. The exploration hook in the mission node is provided by the method owner.

## 2. Rules every baseline follows

| Rule | Detail |
|---|---|
| Same plug-in | replace only the decision the method was designed for; everything else is B0's layer (except M, which replaces all) |
| Same information | a unit uses only its own knowledge (merged within radio range or when docked); a centralised critic may see the full state **in training only** |
| Same options | all three compositions are always allowed; never prune an option because it is rarely chosen; report how often each is chosen |
| Same training distribution and budget | as our method's training: per episode a team size drawn uniformly from {1, 2, 3} (`train_mj5a` with unlimited radio; `train_b10r1_6to7.5` and `train_b15r15_7.5to9` with radio 1, 2 or 3 m), tier-3 share U(0, 0.5); the same number of training episodes as our method (today's reference, HC5 in `scripts/train_hc5.sh`: 24 episodes per update, 60 updates, then 60 more in `train_hc5b.sh`; the final number is fixed by the owner with the structure-B model); 6 training seeds; report all seeds, never only the best |
| Same evaluation | dev for tuning; the test set once at the end; greedy (deterministic) deployment; N 1–3 plus N = 4 never trained |
| Two variants where the original assumes more | *faithful*: the original's own inputs, reward and assumptions as far as the problem allows; *fair*: our inputs (C1 features) and our reward. A difference between them shows whether the gap is architecture or information |
| Report | success, time vs P0 on missions every method finished, gap to the best rule per setting, training curves, decision counts per option, wall-clock per decision |
| Licences | MIT / Apache: copy with attribution. GPL-3.0: free to run, read and modify inside the team; the obligation comes only when code is distributed (e.g. released with the paper): whatever includes or links GPL code must then be released under GPL-3.0 with its source. So keep GPL code in its own folder with its licence and do not import it from our core modules, or reimplement (ideas and architectures are free; copied code lines are not). No licence: read only, reimplement |
| Naming | "Teamformer-fair", "CATMiP-adapted", ... — never present a reimplementation as the original |

## 3. Candidates to implement

| ID | Method | Replaces | Priority | Effort (estimate) |
|---|---|---|---|---|
| T | Teamformer, fair | composition | **must** | 3–6 days + numpy export |
| Tf | Teamformer, faithful | composition | should | +0.5 day |
| C | CATMiP, adapted | exploration | **must** | 1–2 weeks |
| M | flat asynchronous MAPPO | both (and the task layer) | **must** | ~1 day + compute |
| PL | rollout planner without leaks | both | **must** | ~1 week |
| Z | role selection (Zhu et al.) | composition | should | ~1 week |
| BP | Preplanned (Bramblett et al.) | exploration | optional | 2–4 days |

### 3.1 T / Tf — Teamformer
- **Paper.** N. Boehme, G. Hollinger, **"Teamformer: Scalable Heterogeneous Multi-Robot Team Formation"**, IEEE ICRA
  2026, pp. 495–502, DOI 10.1109/ICRA57385.2026.11696548. Full text read (`papers/Boehme2026_ICRA_Teamformer.pdf`).
- **Code.** github.com/njayboehme/Teamformer — **MIT**, Python (Stable-Baselines3 fork); files `Environment/TF_environment.py`,
  `Environment/Team.py`, `Networks/Teamformer/teamformer.py`, `train.py`, `train_config.yaml`.
- **What the original does.** Each team decides its desired set of capabilities with a transformer. Tokens: every team
  within sensing radius r_s (position, binary capability vector) and every task (position, binary requirement vector;
  all tasks known). An encoder (multi-head self-attention) feeds an autoregressive decoder that emits one capability per
  step or end-of-sequence, with action masking. Fewer capabilities than now → split; more → join a nearby team that has
  the missing ones (within join radius r_j); equal → maintain. Task allocation (a TSP order fixed at the start, with
  rewiring) and motion (A*) are engineered. Reward per team: R = R_comp + β(|c⁺| − |c⁻|)/|q_cur| (completion reward,
  time-step penalty, capability-match shaping). PPO with a centralised critic over all team and task states.
- **Here.** The composition plug-in. Structure:
  - Tokens: the set's units (module letters as a 3-dim capability vector H/C/A, position, cargo); the other units of the
    set as last known (position, age of the record, composition); one token per *known* box not yet delivered
    (position, requirement vector: tiers 1–2 → {H, A}, tier 3 → {H, C, A}). Unknown boxes have no token.
  - Decoder: generate the module set of the group that contains H, one module per step over {C, A, end}; map
    {H, C, A} → `HCA`, {H, A} → `HA+C`, {H} → `H+C+A`; mask to the `options` given.
  - **T (fair):** add `compose.features`' state vector as an extra token and train with our reward (minus the elapsed
    time between decisions, −1 if the mission times out).
  - **Tf (faithful):** only the tokens above and Teamformer's reward: +α per box delivered, −δ per second, the
    capability-match term against the box B0's layer targets next (none → 0).
  - Training: PPO, centralised critic (full state), our distribution and budget (section 2).
- **Deliver.** `TeamformerChooser` (plug-in signature), training script, 6 checkpoints per variant, numpy export and
  loader, dev and test results with `diag/head_test.py`.
- **Watch.** Teamformer reconfigures instantly and free; here B0 executes a merge (travel + dock) and it can fail —
  that is the point of the comparison, do not remove it.

### 3.2 C — CATMiP, adapted
- **Paper.** M. Farjadnasab, S. Sirouspour, **"Cooperative and Asynchronous Transformer-Based Mission Planning for
  heterogeneous teams of mobile robots"**, Robotics and Autonomous Systems 194 (2025) 105131,
  DOI 10.1016/j.robot.2025.105131, arXiv 2410.06372. Full text read
  (`papers/Farjadnasab2025_RAS_CATMiP_arXiv2410.06372v3.pdf`; the journal version is open access, CC BY).
- **Code.** github.com/mylad13/CATMiP — **no licence file** (read only, reimplement), Python.
- **What the original does.** Class-based macro-action Dec-POMDP; explorer and rescuer classes search a grid for one
  target. Each agent's macro-observation = a global map (S×S×7 channels: explored, occupancy, target and clues, own
  goal, other agents by class, own position) and a local map (7×7×6), processed by two CNNs (global with adaptive max
  pooling to G×G = 4×4), plus a learned class encoding (one-hot → FC, added). The Asynchronous Multi-Agent Transformer
  (AMAT): an encoder (self-attention over the agents' embeddings, value head) and an autoregressive decoder that emits
  macro-actions for the *active* agents only. Macro-action = a goal cell in a D×D = 7×7 window around the agent
  (invalid cells masked); A* moves the robot there. At execution, the agents of one communication group pick a
  temporary coordinator that runs the network for the group. Rewards: on success 300(1 − 0.9·t/h) to all; on finding
  the target 100(1 − 0.9·t/h) to all; −0.05 per cell moved. PPO (clip 0.05, lr 1e-4 linear decay, γ = 1, 10 epochs,
  embedding 192, 1 block, 1 head). Training with all agents always connected and one shared map; busy agents wake after
  a random delay of 2–5 steps; macro-actions last at most 10 steps.
- **Here.** The exploration plug-in; our composition head (HC5) stays.
  - Grid: the room at 0.25 m cells. Global channels: looked, occupancy (furniture and walls), boxes known by tier
    (unnamed / 1 / 2 / 3), tower, own current goal, last known positions of other units per class, own position.
    Local window 7×7 cells around the unit, same channels.
  - Classes: the unit types of `systems/mascot.json` (H, C, A, HC, CA, HA, HCA) as the class one-hot.
  - Macro-action: a goal cell in a 7×7 window of 0.5 m blocks around the unit (3.5 m), masked to blocks with unlooked
    free cells that are reachable; the chosen block becomes the `EXPLORE` target.
  - Group decisions: tokens = the units in the same communication component as the deciding unit (helper
    `env.component(uid)`, provided by the method owner), the active ones decoded first.
  - **Faithful training:** always connected and one shared map (their assumption), then evaluated with our radio
    limits. **Fair training:** our radio limits during training as well. Reward: their shape adapted to many targets
    (success term once; the "found" term split as 100/N per box named and for the tower; the move penalty), and for the
    fair variant our reward.
- **Deliver.** `CatmipExplorer` (plug-in signature), training script, 6 checkpoints per variant, numpy export (CNN +
  attention), results.
- **Watch.** CATMiP's own paper did not compare with MARL baselines; here it is compared against ours on equal budget —
  keep the budget equal and report training curves.

### 3.3 M — flat asynchronous MAPPO
- **Papers.** C. Yu, A. Velu, E. Vinitsky, J. Gao, Y. Wang, A. Bayen, Y. Wu, **"The Surprising Effectiveness of PPO in
  Cooperative Multi-Agent Games"**, NeurIPS 2022 (Datasets and Benchmarks), arXiv 2103.01955; asynchronous critic:
  Y. Xiao, W. Tan, C. Amato, **"Asynchronous Actor-Critic for Multi-Agent Reinforcement Learning"**, NeurIPS 2022
  (`papers/Yu2022_NeurIPS_MAPPO_arXiv2103.01955.pdf`, `papers/Xiao2022_NeurIPS_Mac-IAICC_arXiv2209.10113.pdf`).
- **Code.** github.com/marlbenchmark/on-policy — **MIT**; github.com/yuchen-x/MacroMARL — no licence (read only).
  **Our implementation already exists:** `ppo.py` + `features.py` + `policy.py` (candidate-attention actor over every
  option kind, privileged per-agent critic, PPO with per-agent GAE, the composition as an ordinary option).
- **Here.** Replaces both decisions and the task layer (no B0). Work:
  1. Add the set id as an input (the same symmetry breaking our method gets); check that it runs with three sets.
  2. Train on our distribution and budget, 6 seeds; publish the training curves and the probability of the split option
     at the start over training (this is experiment E1 of the paper).
  3. Name it "asynchronous MAPPO (Mac-IAICC-style critic)" in results.
- **Deliver.** Checkpoints, curves, results; the MuJoCo path for the full policy already exists (`MASCOT_LEARNED`).

### 3.4 PL — rollout planner without leaks
- **Papers.** S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, **"Multiagent Rollout and Policy Iteration
  for POMDP with Application to Multi-Robot Repair Problems"**, CoRL 2020, PMLR 155:1814–1828, arXiv 2011.04222;
  D. Bertsekas, **"Multiagent Reinforcement Learning: Rollout and Policy Iteration"**, IEEE/CAA J. Autom. Sinica 8(2), 2021
  (`papers/Bhattacharya2020_CoRL_Multiagent-Rollout_arXiv2011.04222.pdf`).
- **Code.** No official code. Third party: github.com/cor3bit/bertsekas-marl — **GPL-3.0** (see §2). **Ours
  exists:** `plan_baseline.py` (`RolloutChooser`: at each composition decision, every option is played to the end k times
  with B0 as the base policy, paired random numbers; the least mean time wins). Its known flaw: unseen boxes and an
  unseen tower keep their **true** positions (an information leak).
- **Here.** Make it a fair planner for both decisions:
  1. Remove the leak: in every rollout, draw the positions of boxes the set has not seen (and the tower if unknown) from
     the world generator's prior, restricted to free floor the set has not looked at (the generator's rules: box
     clearance from the tower and walls, loadable by the docked train). Tiers of unnamed boxes are already resampled.
  2. Exploration decisions: roll out each offered `EXPLORE` candidate (the top 4 by B0's score) the same way.
  3. k ∈ {1, 2, 4, 8}; optionally truncated rollouts (fixed horizon + B0's time estimate as terminal cost).
  4. Measure the decision latency on a Raspberry Pi of the robots' model (median, 95th percentile) and count the
     simulator calls per mission.
- **Deliver.** Chooser and explorer, a table of time vs k and latency, results.

### 3.5 Z — role selection
- **Paper.** L. Zhu, J. Cheng, H. Zhang, Z. Cui, W. Zhang, Y. Liu, **"Autonomous and Adaptive Role Selection for
  Multi-Robot Collaborative Area Search Based on Deep Reinforcement Learning"**, IEEE Transactions on Automation Science
  and Engineering 22 (2025) 16728–16740, DOI 10.1109/TASE.2025.3579736 (preprint arXiv 2312.01747, same title). Full
  text of the journal version read (`papers/Zhu2025_TASE_Role-Selection-Area-Search.pdf`).
- **Code.** github.com/linaug/Role_selection — the paper's own code (given in its abstract), a modification of
  Blumenkamp & Prorok's `adversarial_comms` (CoRL 2020; package name and author unchanged); **GPL-3.0** (see §2).
  Built on Python 3.7, torch 1.8.1, Ray RLlib 1.3.0 and gym 0.19: it does not install next to our environment, and
  its grid environment, primitive policy and RLlib trainer do not carry over to our plug-in. Use it as the reference
  for the role network (`adversarial_comms/models/adversarial.py`: CNN encoders and GNN aggregation) and its
  hyperparameters (`adversarial_comms/config/coverage.yaml`); reimplement the role policy in PyTorch in
  `baselines/Z/`. Running the original in its own old environment is optional (only to see its behaviour).
- **What the original does.** Multi-robot area search on an unknown grid: *exploration* (map more cells to sense
  targets) and *coverage* (visit the target cells found) at the same time. Hierarchical MARL with two actor–critic
  pairs, both trained with MAPPO (CTDE):
  - *Role policy* (upper level): each robot chooses a role in {explore, cover} at every step. Explore → head for the
    nearest frontier cell in its field of view; cover → head for the nearest target cell. Inputs: a local 4-channel
    map of r_FOV × r_FOV (obstacles, explored/frontier, covered/targets, positions of neighbours within r_comm) and a
    "joint local observation" (the union of all robots' explored and covered maps, W × H). Encoders: CNNs, a 3-layer
    MLP (128-64-32), a GNN aggregating neighbours into 128 dimensions, a 2-layer MLP (64-32) to the role distribution.
    A role-switching mechanism keeps or switches the role from the spatial distribution of frontier and target cells.
  - *Primitive policy* (lower level): {forward, turn right, backward, turn left, stop} from the local map's CNN
    features concatenated with the role.
  - Reward: role reward R = α·R_e + β·R_c with α + β = 1 (R_e = newly explored cells, normalised by the most a step
    can explore; R_c = target cells visited); robots with the same role share it.
  - Training: RLlib, lr 5e-4, clip 0.2, γ = 0.9, batch 5000 / minibatch 1000, 5·10⁶ steps (12 h on one RTX 4080);
    25 × 25 grids with 250 obstacles and 100 targets, field of view 4, radio 10 cells; 4, 8 and 15 homogeneous robots;
    240 ms per decision per robot. Baselines in the paper: Random, Greedy, an OR-Tools VRP expert (VRPC), GNN
    (Tolstaya et al. IROS 2021), H2GNN (RA-L 2022), ECC (Blumenkamp & Prorok CoRL 2021).
  - Assumption to note: the joint observation merges every robot's explored and covered maps, i.e. a shared map
    regardless of radio range.
- **Here.** The composition plug-in, by roles instead of compositions. At the set's events, C and A each choose a role
  (H always serves: only trains with H carry); the composition follows:

  | C role | A role | Composition |
  |---|---|---|
  | serve | serve | `HCA` |
  | explore | serve | `HA+C` |
  | explore | explore | `H+C+A` |
  | serve | explore | not offered (H-C carries nothing); masked |

  - The lower level is not reimplemented: exploring modules use the exploration plug-in in force (ours, or B0's while
    ours is not ready); serving modules follow B0's layer.
  - Role policy inputs, *faithful*: the module's local map (looked, occupancy, boxes known, positions of the units in
    its communication component, `env.component(uid)`) and the union of looked / covered maps **its own knowledge**
    holds (our knowledge model, not their shared map); their reward with R_c = boxes delivered by the set. *Fair*: add
    `compose.features`' state vector; our reward.
  - Training: MAPPO with a centralised critic, our distribution and budget (section 2).
- **Deliver.** Chooser (plug-in signature), training, checkpoints, export, results.

### 3.6 BP — Preplanned
- **Paper.** L. Bramblett, R. Peddi, N. Bezzo, **"Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in
  Unknown Environments with Limited Connectivity"**, IEEE/RSJ IROS 2022, pp. 12706–12712,
  DOI 10.1109/IROS47612.2022.9981898. Full text read
  (`papers/Bramblett2022_IROS_Coordinated-Exploration-Rendezvous-Task-Allocation.pdf`).
- **Code.** github.com/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments
  — **no licence file**, MATLAB (`mainFSM_run.m`). Read only.
- **What the original does.** Engineered state machine explore → rendezvous → search → exploit. Frontiers by Sobel edge
  detection on the occupancy grid. When all robots are connected, the unknown area is split by k-means into one cluster
  per robot and the clusters are auctioned (bid = distance to the centroid). Frontier cost
  F = ‖f − x‖ + Δ‖f − c_k‖ outside the robot's own cluster, ‖f − x‖ inside. Rendezvous point = cluster-size-weighted
  centroid, met after a fixed exploration time τ_e. Its task parts (stay or call for help, eqs. 10 and 12) are not used
  here: tasks are B0's.
- **Here.** The exploration plug-in. Among the `EXPLORE` candidates pick the minimum of F; recompute clusters when all
  units of the set are in contact; every τ_e send the set's exploring units to the rendezvous point (`RALLY` /
  `RENDEZVOUS` options exist). Sweep τ_e ∈ {60, 120, 240, 480} s on dev; report the best and all.
- **Deliver.** Explorer, sweep table, results.

## 4. Already implemented — no work needed

| ID | What | Code entry |
|---|---|---|
| R0 | P0: always docked (never reconfigure) | `planned.fixed('HCA')` |
| R1 | B0: the engineered system (B0's own chooser and exploration) | `planned.b0_rule` |
| R2 | best fixed rule per setting: S1 (1 set), MIX (2), MIX2 (3) | `planned.split_once`, `planned.mix_rule`, `planned.mix2_rule` |
| Ref | oracle rule selector: knows N and the tier regime, takes the best of R0–R2 on dev | from the rules' results |
| Ref | perfect information | `Env(..., known=True)` |
| Ref | per-world hindsight best of the rules | `diag/headroom.py` |

## 5. Not compared — cited only (do not implement)

| Paper | Venue | Why not a baseline |
|---|---|---|
| Q. Long, L. Liang, "IAOM: An Intention-Aware Optimization Model With GNN-Based Policy Learning for Dynamic Multi-Robot Cooperative Task Allocation" | IEEE RA-L 11(8), 2026 (`papers/Long2026_RAL_IAOM.pdf`) | centralised coordinator; map and task locations known, only demands revealed; no exploration |
| W. Dai, U. Rai, J. Chiun, Y. Cao, G. Sartoretti, "Heterogeneous Multi-robot Task Allocation and Scheduling via Reinforcement Learning" | IEEE RA-L 10(3), 2025 | tasks known in advance; replaces the task layer |
| W. Dai, A. Bidwai, G. Sartoretti, "Dynamic Coalition Formation and Routing for Multirobot Task Allocation via Reinforcement Learning" | ICRA 2024 | tasks known; identical robots |
| L. C. D. Bezerra, A. M. G. dos Santos, S. Park, "Learning Policies for Dynamic Coalition Formation in Multi-Robot Task Allocation" | IEEE RA-L 2025 (arXiv 2412.20397) | no exploration objective; virtual coalitions; no code |
| D. M. S. Tan et al., "IR2: Implicit Rendezvous for Robotic Exploration Teams under Sparse Intermittent Connectivity" | IROS 2024 | homogeneous, coverage only; C covers learned exploration with classes and limited radio |
| He et al., "A Network Connectivity-Aware Reinforcement Learning Method for Task Exploration and Allocation" | IEEE TNSM 2025 | single-robot point tasks, abstract network setting |
| Y. Luo, T. Yang, "HIG-SAR: A Hierarchical Information-Guided MARL Framework for Multi-UAV Search and Rescue in Unknown Environments" | AINIT 2026 | homogeneous UAVs, single-robot targets |
| Y. Liu, S. Mohanty, E. Ondula, B. Krishnamachari, "DISPATCH — Decentralized Informed Spatial Planning and Assignment of Tasks for Cooperative Heterogeneous Agents" | arXiv 2511.17915 | one-to-one assignment, fairness objective |
| L. Zhu, J. Cheng, Y. Liu, W. Zhang, "Dual-Attention Heterogeneous GNN for Multi-robot Collaborative Area Search via Deep Reinforcement Learning" | arXiv 2601.03686 | centralised; same group as Z |
| W. Yu et al., "DynaHMRC: Decentralized Heterogeneous Multi-Robot Collaboration for Dynamic Tasks with Large Language Models" | IEEE T-RO 2026 | LLM, off-board; radio without range limit |
| Li et al., "Proactive collaboration via autonomous interaction" | Nature Communications 17, 2026 | LLM, centralised link, logical teams |
| Z. Butler, E. Fabricant, "Reconfigurable Teams: Cooperative Goal Seeking with Self-Reconfigurable Robots"; Z. Butler, "Auction-based task allocation for teams of self-reconfigurable robots"; Z. Butler, A. Hays, "Task allocation for reconfigurable teams" | DARS 2008; IEEE ISIC 2012; RAS 68, 2015 | engineered; global radio, merge time ignored; their behaviours correspond to R0 and the S1 family |
| R. O'Grady, R. Groß, A. L. Christensen, M. Dorigo, "Self-assembly strategies in a group of autonomous mobile robots" | Autonomous Robots 2010 | engineered self-assembly on demand |
| D. Pathak et al., "Learning to Control Self-Assembling Morphologies: A Study of Generalization via Modularity" | NeurIPS 2019 | locomotion-level coupling, no tasks or exploration |
| Zhao, Li, Lu, Lyu, "Multi-objective cooperative transportation for reconfigurable robot using isomorphic mapping multi-agent reinforcement learning"; Lu, Wu, Zhao, Li, "Dynamic Multi-Agent Deep Deterministic Policy Gradient for Autonomous Navigation of Reconfigurable Unmanned Aerial Vehicle" | Mechatronics 101, 2024; ICRA 2024 | reconfiguration exogenous (by their abstracts); no code |
| Fu, Jain, Howell, Ravichandar, "Capability-Aware Shared Hypernetworks for Flexible Heterogeneous Multi-Robot Coordination" (CASH); M. Bettini, A. Shankar, A. Prorok, "Heterogeneous Multi-Robot Reinforcement Learning" (HetGPPO) | CoRL 2025; AAMAS 2023 | no composition decision |

## 6. Who provides what

Four shared pieces come from the method owner. They are not part of any one baseline; the first two are in place, the
other two are needed only for final numbers and for MuJoCo:

| # | Item | Needed by | Status |
|---|---|---|---|
| 1 | `Planned(chooser, explorer=None)`: every exploration choice of B0's layer goes through `explorer`; `None` reproduces B0 exactly | our method (structure B) and the factorial; C, BP, PL's exploration part; T, Tf, Z when run with our exploration | **done 11-01** (verified, §1.2) |
| 2 | `env.component(uid)`: the units in the deciding unit's communication component | C (group decisions); BP (clusters when the set is in contact) | **done 11-01** (verified, §1.2) |
| 3 | the training budget of our method (reference today: HC5's recipe, §2); the N = 4 layouts (`worlds.py`, the existing generator) | every learned baseline's final training; every final evaluation | open; needed for final numbers |
| 4 | the exploration hook in the mission node, and a `sim2sim` loader per exported method | MuJoCo runs of our method and of any arm that uses learned exploration | open; MuJoCo stage only |

The baseline teams provide the baseline itself, its training, 6 checkpoints per variant, the `.npz` export, dev and
test results and the training curves.

## 7. Checklist before a baseline counts as done
- [ ] Runs through the plug-in signature on N = 1, 2, 3 and on the N = 4 layouts.
- [ ] Uses only the deciding unit's knowledge at execution (a test: zero `env.objects` reads in the policy path).
- [ ] Trained with the shared distribution and budget, 6 seeds; curves saved.
- [ ] Faithful and fair variants where listed.
- [ ] Dev results on `diag/head_test.py`'s protocol, your method added as an arm next to P0, B0 and the best rule; the
      test set run once, all seeds reported.
- [ ] `.npz` export and a numpy forward pass that reproduces the torch output (max abs difference < 1e-5).
- [ ] Licence respected; the method named as a reimplementation.

## 8. Work plan

### 8.1 Before anyone starts (method owner)
- [x] Commit the code base this guide refers to (11-01: commits 9b879de and 9131e3a; checked in a fresh clone of `latest`:
      the onboarding check reproduces the reference exactly, every module imports, both plug-ins are there). It holds
      at least these 81 files, 24 MB (`research/fastsim_20261021/`: every `*.py`, `diag/`,
      `scripts/`, `systems/`, the train / dev / test layouts of N = 1–3 incl. `train_mj5a.json`, the two reference
      heads `runs/HC3_s5/head_100.pt` and `runs/HC4_s2/head_60.pt`; and B0's chooser
      `software/ros2/src/mascot_mission/mascot_mission/compose.py`, which `planned.py` loads). Checked 11-01 in a clean
      clone of `latest` plus these files: the onboarding check (§8.2) reproduces the reference exactly, every module
      imports, and both plug-ins run on two- and three-set missions.
- [ ] Fix the training budget (environment steps per seed) and generate the N = 4 layouts (§6 item 3).
- [ ] Give every member access to the private repository.
- [x] The two plug-ins (§1.2, §6 items 1–2), 11-01.

### 8.2 Onboarding (every member, days 1–2)
1. Environment: the README's conda environment (`environment.yml`) for anything MuJoCo; for the fast simulator a Python
   3.12 environment with numpy ≥ 2 and PyTorch (ours: torch 2.14.1+cu130, numpy 2.5.3). The fast simulator runs on CPU.
2. Check your setup against the reference (dev set, never the test set):
   ```
   cd research/fastsim_20261021
   PYTHONHASHSEED=0 python diag/head_test.py layouts/dev_mj5.json /tmp/onb.json --arms P0,B0,S1 --n 12
   ```
   must print exactly `logs/onboarding_dev_mj5_n12.txt`: B0 −2.71 % (nominal) / −17.17 % (no3), S1 −2.35 % / −18.42 %,
   every arm 24/24. A different number means a different code or environment: stop and ask.
3. Read §0–§2 of this guide and your method's paper (`papers/`); write a one-page design note (inputs, outputs, how the
   original maps onto the plug-in, the faithful and fair variants) for the week-0 review.

### 8.3 Who does what (suggested for three people; adjust to the team)
| Member | Work packages | Why together |
|---|---|---|
| 1 | T, Tf, M | all PPO: one training loop serves the three (M exists already: set id, retraining, curves) |
| 2 | C | the largest package (1–2 weeks) |
| 3 | PL, then Z; BP if time | PL extends the existing `plan_baseline.py`; Z follows |

Two people: member 1 takes T, Tf, M and Z; member 2 takes C and PL; BP is dropped.

### 8.4 Schedule (weeks from Monday 2026-11-02; MuJoCo needs the exports by the end of week 4)
| Week | Dates | Member 1 | Member 2 | Member 3 | Milestone (owner review) |
|---|---|---|---|---|---|
| 0 | 11-02 – 11-06 | onboarding; T design | onboarding; C design (map channels, goal window, group tokens) | onboarding; PL's leak-free sampler | design notes accepted |
| 1 | 11-09 – 11-13 | T implemented, smoke-trained on dev N = 1–3; M retraining started | C implemented, smoke-trained | PL with k = 1, 2 on dev | **M1**: every must-have runs end to end through the plug-ins on N = 1–3 |
| 2 | 11-16 – 11-20 | T and M, 6 seeds each; Tf | C, faithful variant trained | PL k sweep and Pi latency; Z design | **M2**: dev results for T, M, PL; C's training curves |
| 3 | 11-23 – 11-27 | numpy exports of T and Tf; dev tables | C, fair variant trained; export | Z implemented and trained; BP if time | **M3**: every dev result; exports reproduce torch (< 1e-5) |
| 4 | 11-30 – 12-04 | test set, once, for every method (all members) | (all) | (all) | **M4**: test-set table; T (and C if its fast-sim gap exceeds MuJoCo's noise) handed over for MuJoCo |

The owner's own method (learned exploration and composition) runs in parallel; until its exploration policy exists,
T, Tf and Z run with B0's exploration (`explorer=None`) and are rerun with ours before M4.

### 8.5 How to work
- **Code**: new code only, in `research/fastsim_20261021/baselines/<ID>/` (e.g. `baselines/T/`). `planned.py`,
  `rules.py`, `sim.py` and `compose.py` are shared: change them only with the owner, and rerun `diag/plugin_check.py`
  (`ref` before, `check` and `component` after) when they change.
- **Git**: a branch per work package, `baseline/<ID>`, merged into `latest` by pull request after the owner's review.
  Checkpoints in `research/fastsim_20261021/runs/<ID>_s<seed>/` (commit only the final one per seed); result files in
  `research/fastsim_20261021/results/baselines/`.
- **Reporting** at each milestone, a short note: what runs; the dev table (per setting: time vs P0 on missions every
  method finished, success, gap to the best rule); training curves; open problems.
- **Rules**: §2 for every method; §7 before calling a package done; licences as in §2.
- **Questions**: MASCOT and the plug-ins → the owner; the method → its paper in `papers/` first.
