# MASCOT — Baseline implementation guide (core set, November 2026)

*Written for the team members who implement and train the comparison methods. No knowledge of MASCOT's code is
assumed. Teamformer is done by the method owner; this guide covers the other five methods. It replaces
[comparison_candidate.md](comparison_candidate.md) (11-01) for them: that file stays as background on the
literature, but its layouts, budget rule, onboarding check and schedule are out of date — follow this guide.
Code: branch `latest`, commit `9a7c365` or later, folder `research/fastsim_20261021/` (all paths below are relative
to it unless they start with `software/`). Line numbers refer to commit `9a7c365`. Last updated 2026-11-07.*

> **Status 2026-11-09: dropped from the paper.** The paper no longer compares MASCOT's learning with other learning
> methods ([NEXT-STEPS-PAPER.md](NEXT-STEPS-PAPER.md), section 0), so M-P, M, CBBA, PL and C are not needed and no
> further work on them is required. This guide is kept for reference.

---

## 0. Read this first

**What you build.** Five published methods, each moved into our problem so that it replaces the decision(s) it was
designed for, with everything else identical to our method:

| WP | ID | Method (name used in the paper) | Replaces | Learns? | Paper question |
|---|---|---|---|---|---|
| 1 | M-P | MAPPO on MASCOT's decision structure | our three learned decisions, at the same plug-in points | PPO | Given our structure, is our training method needed? |
| 2 | M | asynchronous MAPPO (Mac-IAICC-style critic) | the whole task layer (every option) | PPO | Is the structure needed at all? |
| 3 | CBBA | CBBA-adapted | the allocation decision (skill use) | no | Is a standard decentralised allocator enough? |
| 4 | PL | decentralised one-step rollout over B0 (leak-free) | our three learned decisions, decided online by rollouts | no | Why learn instead of planning online? |
| 5 | C | CATMiP-adapted (fair and faithful) | the exploration decision | PPO | Is a published learned explorer enough? |

**Where:** you train and evaluate in the fast simulator only; MuJoCo is the owner's (§2.6).

**What you deliver** (per method, by 2026-12-04, §8): code in `baselines/<ID>/`, the gate reports (§5), the
hyperparameter sweep and its pre-declared choice, the final checkpoint of every seed and variant, training logs and
curves, a dev-set evaluation, a numpy export for the learned methods, and a one-page note of every deviation from the
paper. **You never run anything on the test worlds**: the owner runs every method on the frozen test set once,
with your frozen checkpoints (§7).

**Five mistakes that make a result invalid** (each has happened in this project; details in §9):
1. Reading anything the deciding unit does not know (§3.4). The leak test (G4) must pass *and* catch an injected leak.
2. Editing a shared, frozen file (§2.4). Extend by subclassing or wrapping inside `baselines/<ID>/`.
3. A different training budget, distribution or seed count than §3.6–§4 (budget = simulated seconds, not episodes).
4. Tuning after seeing results, or tuning on anything but the dev set, beyond the one sweep of §4.3.
5. A plug-in that silently falls back to B0 (returns a copy, an invalid name, `None` by accident).

---

## 1. The problem in one page

- **Robots.** Small wheeled modules H (head), C (chest), A (abdomen) that dock nose-to-tail into trains. One *set* =
  one H, one C, one A; a mission has N = 1, 2 or 3 sets. What a unit can do depends on its composition:

  | Composition of a set | Carries box tiers | Independent explorers |
  |---|---|---|
  | H-C-A (docked train) | 1, 2, 3 (one tier 3, or 2 + 1, or 1 + 1 + 1) | 1 |
  | H-A + C | H-A: one tier 2 or up to two tier 1; C carries nothing | 2 |
  | H + C + A (all apart) | nothing | 3 |

  Docked members share knowledge by wire and only the front module's camera looks. Docking and undocking take time
  (a full split and regroup costs minutes).
- **Mission.** An unknown room with furniture: sides 6–9 m (N = 1), 9–12 m (N = 2), 11–14 m (N = 3). The number of
  boxes is known (5 per set); their positions and tiers, and the delivery tower's position, are not. A lidar (3 m)
  detects objects, the camera (1 m) names a box's tier (detection 0.95; some boxes are shaded). Every box must be
  found, named, loaded and carried to the tower. Objective: minimum mission time (makespan); a failure counts as
  horizon (3600 s) + 600 s.
- **Communication.** A unit knows only what it has seen or been told. Knowledge merges between units within radio
  range (1, 2, 3 m or unlimited), relayed hop by hop through the contact graph; otherwise it travels only by being
  carried.
- **Decisions.** Per unit, asynchronous, whenever its current option ends or something new happens.
- **The engineered layer "B0"** (`planned.Planned`) runs every mission: it inspects, loads, delivers, executes
  docking, and calls three plug-in points where a decision can be replaced (§3.3): **composition** (per set: stay
  H-C-A, split to H-A + C, or go apart), **exploration** (which unexplored block a unit goes to), **allocation / skill
  use** (which boxes an empty carrier loads on its next trip).
- **Our method** learns the three decisions in stages: the composition head first (rollout policy iteration with
  counterfactual rollouts; a five-head pessimistic ensemble that switches only when all five agree), then exploration
  and allocation heads on records collected under the learned composition. Its inputs are the deciding unit's
  knowledge only. Simulated seconds it used per replicate: ~121 M (§3.6).
- **A baseline here** is a published method moved into this problem: it replaces the decision(s) it was designed for;
  everything else is identical for all methods (§4).

---

## 2. Code, environment, compute

### 2.1 Getting the code
- Repository: the project's private GitHub repository, branch `latest`, commit `9a7c365` or later (the owner gives
  access). Work in `research/fastsim_20261021/`.
- Your branch: `baseline/<ID>` from `latest` (e.g. `baseline/MP`). New files only, under `baselines/<ID>/`
  (§2.4). Pull requests into `latest` after the owner's review.

### 2.2 Environment
- Python 3.12 with numpy 2.5 and PyTorch 2.14 (the owner's: Python 3.12.14, numpy 2.5.3, torch 2.14.1+cu130; a CPU
  build of torch is enough). The fast simulator is CPU only. Do not use a GPU (results must not depend on it, and the
  shared workstation's GPU is not available).
- Every command runs from `research/fastsim_20261021/` with:
  ```
  export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES=""
  ```
  (`b0` = calibrated sensing, `b0sense.Env`; ring fix = the tower-room rule; commit 0 = the plain composition options.)
- Run `python -B` (no `.pyc` files in the tree).

### 2.3 Onboarding check (day 1; must match exactly)
```
python -B baselines/common/onboarding.py
```
It replays 36 dev missions of the rules B0, MIX and S1 (one, two and three sets, three box mixes) and compares each
mission's time with the owner's reference (`baselines/common/onboarding_ref.json`, from the dev map of 11-07). It
must print `36 / 36 identical`. Any difference means a different code or environment: stop and tell the owner.
(Provided by the owner, §11.)

### 2.4 Shared files are frozen
The owner's final test (11-07) froze 115 files (`results/r2/test2_freeze.sha256`): the simulator and decision layer
(`*.py` in this folder), the system description (`systems/*.json`), B0's chooser
(`software/ros2/src/mascot_mission/mascot_mission/compose.py`), the test worlds, the owner's checkpoints and the test
and analysis scripts. Every method is later tested with exactly these files.
- **Never edit them**, not even "harmless" changes: worker processes re-read modules, a changed module changes the
  code hash that keys the rule caches, and the owner's comparison needs the same simulator for every method.
- Extend instead: subclass `b0sense.Env` / `sim.Env` or wrap a function inside your own module and use it only in
  your own processes; copy a file into `baselines/<ID>/` and change the copy (M does this with `ppo.py`).
- Check before every pull request: `sha256sum -c --quiet results/r2/test2_freeze.sha256` prints nothing.
- If you believe a shared file has a defect, report it to the owner; do not fix it.

### 2.5 Compute
- Estimates (measure your own in G7, §5): our trainers simulate about 1–2 M simulated seconds per CPU core-hour
  (three-set missions are slower than two-set ones). With the budgets of §3.6:

  | WP | Simulated seconds (sweep + seeds/variants) | Core-hours (rough) | Wall time on 16 cores (rough) |
  |---|---|---|---|
  | 1 M-P | 4 × 12.1 M + 3 × 121.3 M ≈ 412 M | 350–500 | 2–3 days |
  | 2 M | ≈ 412 M; more decisions per simulated second | 600–1 000 | 3–6 days |
  | 3 CBBA | dev evaluation only | < 20 | hours |
  | 4 PL | dev sweep of k and the rollout horizon | 100–200 | 1–2 days |
  | 5 C | 4 × 5.1 M + 6 × 51.2 M ≈ 328 M; a CNN per decision | 400–700 | 3–5 days |
- Memory: 0.4–0.8 GB per worker process. Use worker pools with `maxtasksperchild=40` (as `baselines/T/train.py`).
- **You train on your own machine** (the owner's workstation runs Teamformer and the tests). Run the onboarding
  check (§2.3) there first. Cap memory (e.g. `systemd-run --user --scope -p MemoryMax=<n>G ...` on Linux); never
  `pkill -f`; stop a job only by its PID. Your final checkpoints are tested on the owner's machine.

### 2.6 Where training and evaluation happen
- **Training: the fast simulator only**, for every method — ours included. Nobody trains in MuJoCo: a MuJoCo
  mission costs 22–25 CPU seconds per simulated second (0.1–0.3× real time, measured 2026-10-08), thousands of times
  the fast simulator, and a method trained in MuJoCo when the others were not would break the comparison. The fast
  simulator is calibrated to MuJoCo (`FASTSIM_SENSE=b0`); MuJoCo checks that the results hold with physics and the
  robots' software, it does not train.
- **Evaluation in the fast simulator:** your dev runs (§7); the frozen test set once, by the owner, with your frozen
  checkpoints.
- **MuJoCo (the owner):** the owner connects our model and the strongest baseline of each paper question to the
  robots' mission node and compares them with two sets. The decisions run on the robots' Raspberry Pis, which have
  numpy but no torch: that is why every learned method delivers a numpy export and a numpy forward pass behind the
  same plug-in signature (§8). The rollout planner's thinking time per decision would have to be part of a MuJoCo
  run (the robots wait while it plans); whether it goes there is decided on the fast-simulator results.
- You need neither ROS 2, MuJoCo nor the robot code.

---

## 3. The test bed

### 3.1 Simulator loop (`sim.py`, `head_train.py`)
```python
env = head_train.make_env(layout, seed, radio, p3=None, tiers='nominal')   # head_train.py:49; always use this
t = head_train.play(env, policy)      # head_train.py:118: the loop below; returns env.t, or 3600 + 600 on failure
# inside play:
while not env.done:
    for uid in env.decision_units():                     # sim.py:424
        env.act(uid, policy.choose(env, uid, env.candidates(uid)))   # sim.py:326, 695
    env.advance()                                        # sim.py:1137
```
- `make_env` builds `b0sense.Env` (calibrated sensing, `share_plans=True`, primitive docking). Never build `sim.Env`
  yourself: you would get different sensing and plan sharing.
- `head_train.env_seed(lay, s)` (head_train.py:111) gives the environment seed of a world's repeat `s ∈ {0, 1}`; use
  it for every dev evaluation.
- `head_train.SIM[0]` (head_train.py:91) accumulates simulated seconds played in the process (every `play`, including
  rollouts on copies). The budget is counted in simulated seconds (§3.6).
- Option kinds in `env.candidates(uid)`: `EXPLORE`, `INSPECT`, `ACQUIRE`, `DELIVER`, `RENDEZVOUS`, `RALLY`, `WAIT`,
  and the docking primitives `DECOUPLE`, `COUPLE`, `ACCEPT`, `REJECT`.

### 3.2 What a unit knows (`sim.Knowledge`, sim.py:83)
`env.units[uid].know`: `looked` (camera-covered cells), `dead` (cells an exploration could not see; not evidence of
empty floor), `occ` (its own lidar map, outer walls known), `objs` (records: position, time, tier or `None` if not yet
named, state; keys `s<k>` are lidar records that may turn out to be nothing), `goal` / `goal_unknown` (the tower),
`last` (last heard pose and time of other modules), `types`, `plan`, `claims` (box → unit that claimed it), `cargo`,
`want`, `laid`. Grids are 0.1 m. Helpers: `env.component(uid)` (sim.py:682; the units uid can exchange knowledge with
now, uid first), `env.believed_set(uid)` (sim.py:295; uid's own set as last heard), `env.kgrid(u)` (sim.py:312;
paths on the unit's own map).

### 3.3 The three plug-in points (`planned.Planned(chooser, explorer=None, tasker=None, allocator=None)`, planned.py:86)

| Plug-in | Signature | Called when | Must return |
|---|---|---|---|
| composition | `chooser(env, uid, now, options)`; `now`, `options` ⊆ `('HCA', 'HA+C', 'H+C+A')` | per set at B0's events (start, a box named or delivered, the tower found; planned.py:189, 222, 255) | one of `options`. **An invalid string is silently replaced** — assert yourself |
| exploration | `explorer(env, uid, cands)`; `cands` = the unit's `EXPLORE` candidates | whenever B0 decides to explore: 5 call sites, all through `Planned._explore` (planned.py:109; called at 141, 176, 229, 249, 279), even with one candidate | **the same object** from `cands` (a copy raises ValueError) |
| allocation | `allocator(env, uid, opts)`; `opts = [None] + plans` from `planned.alloc_cands` (planned.py:302) | an empty carrier (H-C-A or H-A) with no plan and at least one unclaimed box it may load (`Planned._plan`, planned.py:118) | an element of `opts` by identity; `None` = B0's way (nearest box) |

- `EXPLORE` candidate: `dict(kind='EXPLORE', target=(x, y), cells, dist, rank, block, sector)` built on the unit's
  own map: the best 4 blocks (0.5 m) by `cells / (1 + dist)` plus the best block of each sector not yet offered; the
  first is B0's choice.
- Plan: `dict(kind='PLAN', boxes=[ids in pick-up order], length, n, first=<ACQUIRE candidate>, chain=<B0's fill>,
  hold)`; at most 7, from the 6 nearest offered boxes, plus the nearest single box and the chain; a docked train that
  knows the tower may also get a `hold` copy (planned.py:343-348). The chosen plan is followed box by box; a hold
  lasts at most `planned.HOLD_S` = 120 s.
- Rules for reference: `planned.b0_rule` (planned.py:495), `planned.split_once` (S1, :388), `planned.mix_rule` (MIX,
  :412), `planned.mix2_rule` (MIX2, :418), `planned.fixed('HCA')` (P0: never reconfigure).
- Features our heads use (you may reuse them; they read only knowledge, see §3.4):
  - composition: `compose.features(env, uid, opts, set_level=True)` (compose.py:250): a state vector (23) and one
    vector per option (22), including the set's rank (`compose._roles`, compose.py:175).
  - exploration: `explore_head.state(env, uid)` (46) and `explore_head.task_feats2(env, uid, cands)` (66 per
    candidate) (explore_head.py:38, 119).
  - allocation: `alloc_rpi.feats(env, uid, opts, v2=True)` (alloc_rpi.py:53): state 46, one row of 76 per plan,
    row 0 = B0's chain.

### 3.4 Information rules (the most important section)
A **deployed** policy (actor, chooser, explorer, allocator, planner) may read only what the deciding unit knows.
- **Allowed:** `env.units[uid].know` (all fields of §3.2), `env.believed_set(uid)`, the current state of the units in
  `env.component(uid)` (contact means state exchange), public facts (`env.sys`, `env.n_objects`, the furniture map,
  start poses, `env.t`, the layout's arena), the candidates offered to it.
- **Forbidden:** `env.objects`, `env.free_cells`, `env.grid`, `env.goal_xy`, `env.L['boxes' | 'tower' | 'approach']`,
  `env.laid` beyond the unit's own `know.laid`, any unit outside `env.component(uid)` (`env.units[v]` for v not in
  contact), b0sense's `tilt` and `hits`, `env.reserved`, and telling real boxes from lidar ghosts by the record key
  type (an `int` key is a real box, `s<k>` may be nothing) — none of these is knowable.
- **Shared abstraction (same for every method, part of the skill layer, stated in the paper):** whether an `ACQUIRE`
  is offered is decided on the box's true pose (approach lines), `DELIVER` on the true laid lines, a known box's
  position is its true position (records differ by ~1.5 cm), a unit knows the tiers of its own cargo, and once the
  tower is known the tower-room table `env.L['ring']` is used. You do not need to remove these.
- **Training only:** a critic / value function may read the full true state (our labels also come from rollouts on
  true-state copies). It must never be used at deployment.
- Proof: G1 (static check) and G4 (leak test) in §5.

### 3.5 Settings and data (`layouts/`)
| N | Boxes | Train | Dev (all tuning and checks) | Test (owner only, once) | Radio |
|---|---|---|---|---|---|
| 1 | 5 | `train_w1set_6to9.json` (240) | `dev_w1set_6to9.json` (48) | `test2_w1set_6to9.json` — **do not use** | unlimited |
| 2 | 10 | `train_w2set_9to12.json` (240) | `dev_w2set_9to12.json` (48) | `test2_w2set_9to12.json` — **do not use** | 1, 2, 3 m (+ unlimited at evaluation) |
| 3 | 15 | `train_w3set_11to14.json` (240) | `dev_w3set_11to14.json` (48) | `test2_w3set_11to14.json` — **do not use** | 1, 2, 3 m (+ unlimited at evaluation) |
- Box mixes at evaluation: `nominal` (tiers uniform 1–3), `no3` (tier 3 → 2), `heavy` (tier-3 share 0.5).
  Training draws a tier-3 share p3 ~ U(0, 0.5) per mission (`make_env(..., p3=p3)`).
- Never open `results/r2/test2_*` or any test result until your deliverables are frozen (M4).

### 3.6 Training distribution and budget
- **Stage 1** (methods with stages): `layouts/train_w2set_9to12.json`, radio 1/2/3 m drawn uniformly.
- **Stage 2:** files drawn 1 : 2 : 2 — `train_w1set_6to9.json@inf@1 train_w2set_9to12.json@1,2,3@2
  train_w3set_11to14.json@1,2,3@2` (the `FILE@radios@weight` syntax of `baselines/T/train.py`); stage 2 starts from
  stage 1's last checkpoint with fresh optimizers.
- **Seeds:** 0, 1, 2 (stage 2 uses seed + 200), every one reported.
- **Budget = simulated seconds** of the training missions (`sim_mission_s` in `baselines/T/train.py`; every simulated
  second counts, including any rollout or model-based simulation your method does). Our method's use, mean of its
  three replicates (with rollouts):

  | Our stage | r0 | r1 | r2 | mean |
  |---|---|---|---|---|
  | composition, stage 1 (2 sets) | 33.79 M | 34.75 M | 33.67 M | **34.07 M** |
  | composition, stage 2 (1–3 sets) | 33.69 M | 33.49 M | 33.53 M | 33.57 M |
  | exploration records (on the learned composition) | 36.59 M | 38.20 M | 37.50 M | 37.43 M |
  | allocation records (on the learned composition) | 15.33 M | 17.36 M | 16.12 M | 16.27 M |
  | exploration records (on B0's composition) | 48.09 M | 52.57 M | 52.89 M | **51.18 M** |

  | Method | Stage 1 | Stage 2 | Total per seed and variant |
  |---|---|---|---|
  | M-P, M | 34,069,642 s | 87,269,617 s (= 33.57 + 37.43 + 16.27 M) | 121.3 M s |
  | C | — | 51,181,124 s (single stage, stage-2 distribution) | 51.2 M s |
  | CBBA, PL | no training; report compute per decision instead | | |
- Stop rule: when the counter reaches the budget, finish the current update, evaluate, save, stop (as
  `baselines/T/train.py` does). Dev evaluations are not counted (ours were not either).

---

## 4. Rules every baseline follows

### 4.1 Fairness rules
| Rule | Detail |
|---|---|
| Same plug-in | replace only the decision(s) the method was designed for (table §0); B0 does everything else (M replaces all) |
| Same information | §3.4; critic truth in training only |
| Same options | never prune an option because it is rarely useful; all three compositions stay available whenever B0 offers them |
| Same distribution and budget | §3.6 |
| Same seeds | 0, 1, 2 (+ 200 in stage 2) |
| Same deployment | greedy (argmax), deterministic |
| Last checkpoint | the final checkpoint of each run is the method; no selection on dev |
| Dev only | all tuning, checks and comparisons on train/dev; the test set is the owner's, once |
| Variants | C: *faithful* (the original's assumptions as far as the problem allows) and *fair* (our information and reward); the others one variant (§6) |
| Naming | "CATMiP-adapted", "CBBA-adapted", ...; never present a reimplementation as the original |

### 4.2 Plug-in hygiene
- Wrap every plug-in in the owner's guards (`baselines/common/guard.py`): they assert that the returned object is one
  of those offered (by identity), refuse invalid composition strings, and count calls with one candidate, `None`
  returns and fallbacks. The counts go into your report.
- No state survives between missions: keep per-mission state on `env` (it is copied with the environment by
  rollouts) or build a fresh plug-in object per mission (the owner's arm factory does, §7).
- Decisions with a single candidate are not training samples.

### 4.3 Hyperparameters (one pre-declared sweep)
- Start from the paper's / code's values (§6).
- One sweep per learned method, declared before it runs: seed 0, stage-2 distribution, 10 % of the method's total
  budget per configuration, a 2 × 2 grid of learning rate × entropy coefficient (§6). Choice rule: the configuration
  with the lowest mean over the 6 dev-monitor cells (1–3 sets × nominal / no3), averaged over its last 3 evaluations.
- Write the sweep's results and the choice into your report. After that nothing changes (a defect fix is not tuning;
  a defect found during the main runs means: stop every seed, fix, restart all, report it).

### 4.4 Reporting (per method)
Success rate; mission time; per setting the gap to the best rule; training curves (dev monitor vs simulated seconds);
per option kind how often it was chosen; wall-clock per decision (median, 95th percentile); every seed.

### 4.5 Licences
Teamformer MIT; MAPPO's reference code (marlbenchmark/on-policy) MIT; CATMiP's code has **no licence** (read only,
reimplement from the paper); Mac-IAICC code no licence (read only); CBBA: reimplement from the paper. Do not copy GPL
code.

---

## 5. Gates (every method; send the outputs to the owner)

No main training run starts before G0–G9 pass. Put every gate's output into `logs/r3_<ID>_gates.txt`.

| Gate | What | Pass |
|---|---|---|
| G0 | design note: inputs (exact functions), outputs, how the paper maps onto the plug-in, variants, deviations | owner approves |
| G1 | static check: no forbidden field of §3.4 in the deployed path (`python -B baselines/common/static_check.py baselines/<ID>/`; a training-only read, e.g. in a critic or a reward, carries the marker `# critic-only` on its line, the leak your `inject()` switches on carries `# injected-leak`; `env.units` lines are listed for review), plus a hand-written list of every `env.` read in your deployed code with one line of justification each | 0 unmarked forbidden reads |
| G2 | self-test (`python -B baselines/<ID>/<module>.py`): asserts on shapes, masks, returned objects | passes |
| G3 | identity: your plug-in in "B0 mode" (`make(..., b0_mode=True)`: computes its inputs and forward pass at every call but returns B0's choice — composition `planned.b0_rule(env, uid, now, options)`, exploration `cands[0]`, allocation `None`, a whole policy (M) the choice of `planned.Planned(planned.b0_rule)`) gives every mission exactly B0's actions and time (`python -B baselines/common/identity.py --arm <spec>`; 60 dev missions, 1–3 sets) — proves the plug-in has no side effects | 60 / 60 identical, and the plug-in was called |
| G4 | leak test: `python -B baselines/common/leak.py --method <ID> --arg <checkpoint> --arm <your spec>` calls your `plugin.observe(env, uid, ctx, arg)` (your inputs **and** greedy choices for the decisions in `ctx`) at sampled decisions of real dev missions, then again on copies where everything the unit does not know is changed (A: unsensed furniture, undetected boxes, unknown tower; B: units out of contact, their cargo and composition, lines laid it has not heard of; the contact group kept). Your `plugin.inject()` re-introduces one known leak (e.g. a feature reading `env.objects`); with `--inject` the test must find it. If your method keeps per-unit state on `env` (CBBA's bids), also provide `plugin.scramble_state(e2, uid, rng)` (changes that state for the units out of uid's contact) | 0 differences; with `--inject`: the leak is caught |
| G5 | smoke training: 2 updates → resume with `--init` → the arm factory loads the checkpoint and completes a mission | finite losses; `sim_mission_s` = Σ `env.t` of the training missions |
| G6 | determinism: the same seed twice | identical first update (losses, `sim_mission_s`) |
| G7 | throughput: simulated seconds per wall-clock hour on your machine → your schedule | report; tell the owner if it exceeds §2.5 by 1.5× |
| G8 | the sweep of §4.3 | a learning signal on the dev monitor (a flat curve: look for a defect, not for new settings) |
| G9 | resources: memory-capped, within your cores, completion monitored | checked |

---

## 6. Method specifications

### 6.1 WP1 — M-P: MAPPO on MASCOT's decision structure
- **Papers.** C. Yu et al., "The Surprising Effectiveness of PPO in Cooperative Multi-Agent Games", NeurIPS 2022
  (`software/docs/papers/Yu2022_NeurIPS_MAPPO_arXiv2103.01955.pdf`); Y. Xiao, W. Tan, C. Amato, "Asynchronous
  Actor-Critic for Multi-Agent Reinforcement Learning", NeurIPS 2022 (`.../Xiao2022_NeurIPS_Mac-IAICC_arXiv2209.10113.pdf`).
- **Question.** Same structure (three plug-ins over B0), same inputs, same budget as ours — only the training method
  differs (PPO instead of our staged rollout policy iteration).
- **Actor: three heads**, the same inputs and sizes as our heads:
  - composition: `compose.features(env, uid, opts, set_level=True)` → MLP 128-128 → one logit per offered option;
  - exploration: `explore_head.state` (46) ⊕ `explore_head.task_feats2` (66 per candidate) → MLP 128-128 → logits;
  - allocation: `alloc_rpi.feats(..., v2=True)` (46 ⊕ 76 per plan) → MLP 128-128 → logits (row 0 = B0's chain).
  Softmax over the offered items; masked; greedy at deployment.
- **Critic:** shared, with a decision-kind one-hot, on an agent-specific global state (MAPPO's "AS" state, truth,
  training only). Start from `features.critic` (features.py:190) copied into `baselines/MP/`, extended to 15 boxes and
  8 other units (it holds 10 and 5 today) and the other units' current option kinds; MLP 256-256.
- **Trajectories and rewards:** one trajectory per decision maker — composition: the set; exploration: the unit;
  allocation: the carrier. Between a maker's consecutive decisions the reward is −Δt / 600 (the team's time); a failed
  mission ends at 3600 + 600 s; a maker that disappears (docked into another) gets the Monte Carlo return to the
  mission's end. γ = 1, GAE λ = 0.95 per decision (as `baselines/T/train.py`, variant T).
- **PPO (Yu et al.'s recommendations):** clip 0.2, 5 epochs, 2 minibatches, value normalisation, value clipping 0.2,
  Huber loss (δ = 10), gradient clip 10, Adam. Sweep (§4.3): learning rate {5e-5, 3e-4} × entropy {0.01, 0.05}.
- **Stages and budget:** stage 1 (2 sets) 34,069,642 s, stage 2 (1–3 sets) 87,269,617 s; 3 seeds.
- **Start from** `baselines/T/train.py` (fork it to `baselines/MP/train.py`): its job sampling, worker pool, budget
  counter, dev monitor and rule cache are reusable; replace the network, the recording plug-ins (three, recording
  (inputs, action, log-prob, mask, critic input) per decision), and the per-kind log-probabilities in the minibatch.
  Use your own rule-cache file (`--rules runs/MP_rules_*.json`; never reuse T's: the cache is keyed by a code hash
  that differs between processes that import different modules).
- **Pitfalls:** `explore_rpi.rollout` and `alloc_rpi.rollout` build their own `Planned` and drop the other plug-ins —
  you do not need them (PPO has no rollouts); single-candidate decisions are not samples; exploration and allocation
  must return the offered objects.

### 6.2 WP2 — M: asynchronous MAPPO (Mac-IAICC-style critic)
- **Question.** One policy chooses every option (exploration, inspection, loading, delivery, rendezvous, docking
  primitives) — no B0 task layer. Does learning without our structure work with the same budget?
- **Code:** an implementation exists (`ppo.py`, `policy.py`, `features.py`: candidate-attention actor over every
  option, per-agent privileged critic, per-agent GAE). These files are frozen and imported by others: **copy them to
  `baselines/M/`** and change the copies.
- **Fixes required** (strict audit of 11-05 and the owner's check of 11-07):
  1. Set identity: append `compose._roles(env, u)` (the set's rank) to the actor's own-unit vector (our heads have it;
     without it a shared policy cannot break the symmetry between sets).
  2. Yu et al.'s recipe: value normalisation, value clipping, Huber loss, gradient clip 10, few minibatches.
  3. Critic: add the other units' current option kind (and its target and elapsed time); extend to 15 boxes and
     8 other units.
  4. Absorbed modules (docking deletes the follower's uid, `sim.py` ~1091; undocking recreates uid = members[0]):
     key trajectories by (uid, incarnation); the absorbed unit's last decision bootstraps from the absorbing unit's
     value.
  5. No reward shaping (`--shape 0 --shape-carry 0`): −dt / H per tick, −1 on failure.
  6. Environment: `head_train.make_env` (b0 sensing, `share_plans=True`) in `episode` and in the rule runs
     (ppo.py builds `sim.Env` directly today).
  7. Several training files with weights and two stages (§3.6); set names per layout (today taken from the first
     layout only).
  8. Budget in simulated seconds (`sim_mission_s`); ppo's `sim_s` is wall-clock.
  9. In-loop evaluation through `TeamPolicy.choose` (its watchdog): drop the condition `and tp.head is not None`
     (ppo.py:131).
  10. Information: `features._fits` must use the unit's knowledge (`u.know.objs`), not `env.objects` (features.py:44-49).
  11. Episodes end at the horizon, not after 6 000 decisions (ppo.py:142).
  12. Dev monitor on the protocol of §3.5 (env seeds by `env_seed`, nominal and no3, rule arms from your own cache).
- **No recurrence (GRU):** decided by the owner — the inputs are already the unit's knowledge (a summary of its
  history) and our heads have no recurrence either (same memory). Stated as a limitation.
- **Stages and budget:** as M-P. Sweep: learning rate {1e-4, 3e-4} × entropy {0.01, 0.05}.
- **Record** the probability of choosing a split at the start of a mission over training (the paper's E1 curve).
- **Watch:** throughput (many decisions per simulated second): measure in G7 first.

### 6.3 WP3 — CBBA-adapted (allocation)
- **Paper.** H.-L. Choi, L. Brunet, J. P. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation",
  IEEE Trans. Robotics 25(4), 912–926, 2009 (obtain the open-access version, e.g. MIT DSpace; add it to
  `software/docs/papers/`). Implement its bundle construction and its consensus (conflict-resolution) table as
  written; if you use the asynchronous variant's timestamp rules for intermittent contact, cite it.
- **Agents:** the carriers (units containing H: H-C-A or H-A; at most one per set). **Tasks:** boxes in the agent's
  own knowledge that are named, on the floor, carriable by its composition (`env.sys.requires(cls)`, sim.py:73; capacities in
  `systems/mascot_b0sense.json`) and offered (`ACQUIRE` in its candidates).
- **Score:** the marginal time of adding a box to the agent's current trip (its own-map paths `env.kgrid(u)` plus the
  skill durations of the system description); bid = −marginal time; a bundle = one trip within capacity.
- **Consensus:** each carrier keeps its CBBA state (winning bids y, winners z, timestamps s, bundle) on `env` (so that
  copies carry it). At each allocator call: exchange states with the carriers in `env.component(uid)`, iterate bundle
  building and consensus until no change; carriers out of contact keep their last states (timestamps decide).
  Do not write into `know.claims` (B0's claims never expire).
- **Return:** the offered plan whose box set equals the agent's bundle; if none, the plan that starts with the
  bundle's first box and overlaps it most; if the bundle is empty, `None` (B0). Report the share of exact matches and
  of each fallback (the plug-in offers at most 7 plans from the 6 nearest boxes; it cannot be widened, §2.4).
- **Two arms:** (a) B0's composition + B0's exploration + CBBA; (b) our staged model with CBBA in its allocation slot.
- **No training, no sweep.** Constants (if any) fixed in G0 from the paper.

### 6.4 WP4 — PL: decentralised one-step rollout over B0 (leak-free)
- **Papers.** S. Bhattacharya, S. Kailas, S. Badyal, S. Gil, D. Bertsekas, "Multiagent Rollout and Policy Iteration
  for POMDP with Application to Multi-Robot Repair Problems", CoRL 2020
  (`software/docs/papers/Bhattacharya2020_CoRL_Multiagent-Rollout_arXiv2011.04222.pdf`); D. Bertsekas, "Multiagent
  Reinforcement Learning: Rollout and Policy Iteration", IEEE/CAA J. Autom. Sinica 8(2), 2021. Name it "decentralized
  one-step rollout over B0" — never "rollout and policy iteration", and do not claim "no worse than B0" (it does not
  hold with imperfect communication).
- **What it does:** at each of the three plug-in points, for every option: play the mission to the end (or to a
  horizon, below) with B0 as the base policy on k worlds sampled from the deciding unit's belief, common random
  numbers across the options; choose the lowest mean time. Each unit plans with its own knowledge.
- **Start from** `plan_baseline.py` (copy into `baselines/PL/`). Today it keeps the true positions of unseen boxes and
  of an unknown tower — the leak to remove.
- **Belief world sampler** (`belief_world(env, uid, rng)`), all inside `baselines/PL/`:
  - The simulator does not store which floor the lidar swept. In PL's processes only, wrap `scan_occ` to record a
    `swept` count per cell (cells swept twice = negative evidence for boxes of tiers 2–3).
  - Tower: kept if known; otherwise sampled by the generator's rules (≥ 1.0 m from walls and furniture, ≥ 0.6 m from
    robots; software/simulation/source/worldgen.py) outside cells swept twice.
  - Unseen boxes: count = public number − known; tier from the training prior (p3 ~ U(0, 0.5)) updated by the tiers
    the unit has named; position by the generator's rules (spacing ≥ 0.61 m, clearance ≥ 0.5 m, distance to the tower
    ≥ 1.0 / 1.2 / 1.7 m for 1 / 2 / 3 sets); accepted by the probability of having been missed (0 for tiers 2–3 in
    cells swept twice, tilt-dependent for tier 1, small in camera-looked cells).
  - New yaws; approach lines for every box from a planner cached per layout (`reach.py`'s facing test); the tower ring
    recomputed (`plan.delivery_bearings`); the tower footprint swapped in the static map.
  - Known boxes at their recorded positions; tiers sampled for lidar-only records; shade and tilt redrawn; hits
    cleared; `laid` from the unit's knowledge only.
  - Units out of contact rebuilt from the unit's knowledge (last pose, plan, composition, cargo); sets never met at
    their start poses. Boxes the unit knows but others took: as known to the unit.
  - Seeds from (salt, uid, t, event), not from a call counter.
  - Leaks to close (audit 11-05 + owner 11-07): (a) unseen boxes' true positions; (b) the unknown tower's position,
    footprint, room and shade; (c) units out of contact simulated from their true state; (d) the set-wide `named`;
    (e) `tilt` and `hits`; (f) `L['approach']` rows of true positions; (g) `env.laid` beyond the unit's knowledge;
    (h) the true state of known boxes others already took.
- **Truncation:** play B0 for T_h ∈ {120, 300, 600} s, then add a terminal value V = a_N + b_N × (the largest of the
  sets' B0 `estimate()`, software/ros2/.../compose.py:123); fit a_N, b_N on training layouts (B0 snapshots every 60 s
  vs the realised remaining time); report the fit.
- **Dev sweep** (pre-declared): 12 dev worlds × 2 repeats × the primary settings, k ∈ {1, 2, 4, 8} × T_h ∈ {120, 300,
  600}; choose the lowest mean time, ties to the cheaper; report agreement with untruncated rollouts on a subset.
- **Leak test (G4):** compare PL's per-option means (k = 1, T_h = 60) instead of inputs; the old leaky `resample` must
  be caught; changing the unit's own knowledge must change the means (the test is alive).
- **Compute report:** simulated seconds and CPU seconds per decision (median, 95th percentile) for each k; the owner
  measures latency on a robot's Raspberry Pi if one is available, else scales by a CPU benchmark.
- **Arms for the owner's test:** PL at the chosen (k, T_h), PL at k = 1, and PL-truth (the old leaky sampler: the size
  of the leak). The owner runs them on a pre-declared subset of the test worlds (24 per set count).

### 6.5 WP5 — C: CATMiP-adapted (exploration; fair and faithful)
- **Paper.** M. Farjadnasab, S. Sirouspour, "Cooperative and Asynchronous Transformer-Based Mission Planning for
  heterogeneous teams of mobile robots", Robotics and Autonomous Systems 194 (2025) 105131
  (`software/docs/papers/Farjadnasab2025_RAS_CATMiP_arXiv2410.06372v3.pdf`). Code github.com/mylad13/CATMiP has no
  licence: read only, reimplement. Before submission the owner re-checks MACMAT (same author, Apache-2.0).
- **Plug-in:** the exploration plug-in; composition and allocation are B0's (the comparison arm on our side is our
  exploration head learned on B0's composition, `exploreonly_r`).
- **Inputs (unit knowledge only):** a 0.25 m grid with channels — looked, occupancy (`know.occ`), dead, records
  (unnamed incl. `s` records / tier 1 / tier 2 / tier 3), tower, own current goal, other units' last-heard positions
  by class (current if in contact), own position. A global map through a CNN with adaptive max pooling to 4 × 4, a
  local 7 × 7 window through a CNN, a class encoding (one-hot over H, C, A, HC, CA, HA, HCA → FC) added.
- **AMAT:** an encoder (self-attention over the units of `env.component(uid)`, value head) and a decoder over the
  units deciding at the same time, in order. **Action = a pointer over the offered `EXPLORE` candidates** (candidate
  embedding = the grid features at its block + its cells, dist, rank). The original 7 × 7 goal window cannot pass
  the plug-in (the hook accepts only offered candidates, and the window's mask can be empty) — this is the
  adaptation; list it as a deviation.
- **PPO (the original code's values):** clip 0.05, learning rate 1e-4 with linear decay, γ = 1, 10 epochs, embedding
  192, 1 block, 1 head, entropy 0.01, GAE 0.95, value normalisation, Huber loss 10, gradient clip 10, a target
  network, LayerNorm. Sweep (§4.3): learning rate {1e-4, 3e-4} × entropy {0.01, 0.05}.
- **Rewards:** faithful — 300 (1 − 0.9 t / h) once on success, plus 100 (1 − 0.9 t / h) / (K + 1) at the first
  registration of each box and of the tower (K boxes), minus 0.05 per 0.25 m moved; fair — our reward (−Δt / 600 per
  decision, failure 3600 + 600 s).
- **Variants:** faithful — trained with every unit always connected and one shared map (their assumption),
  evaluated with our radio limits; fair — trained with our radio limits and our reward, value head on the truth in
  training (critic parity). Agent identity must survive docking and undocking.
- **Budget:** 51,181,124 s per seed and variant (single stage, stage-2 distribution); 3 seeds × 2 variants.
- **Watch:** grid features at every decision are expensive — measure in G7 before the sweep.

---

## 7. Evaluation: your dev runs and the owner's test

- **Your dev evaluation** (any time, as often as needed):
  ```
  python -B baselines/common/map.py --split dev --arm NAME=SPEC [...] --out results/r3/<ID>_dev_map.json --procs <n>
  ```
  The same missions and record format as the owner's dev map (`results/r2/dev_map.json`: 48 dev worlds × 2 repeats
  × 27 settings; one record per mission: sets, li, s, r, mix, arm, ok, t, why), so your arms pair with the owner's
  rules and models mission by mission. `--report` prints, per setting, each arm's mean time, its gap to the best rule
  and failures.
- **Arm specs** extend the owner's grammar `COMP,EXPLORE,ALLOC` (empty = B0's; a rule name; one of our checkpoints):
  a field `@<ID>:<arg>` asks your factory `baselines/<ID>/plugin.py: make(kind, arg, sets, b0_mode=False, ctx=None)`
  for that plug-in (`kind` = `chooser`, `explorer` or `allocator`; `ctx` is one dict per mission shared by the calls
  of one arm, so the plug-ins of one method can share state; build everything fresh from it); a whole policy (M) is
  the whole spec `@M!:<checkpoint>` (`make('policy', ...)`, an object with `choose(env, uid, cands)`). Only your
  plug-ins are wrapped by the guards; our arms and the rules run exactly as in the owner's maps. Examples: M-P `@MP:runs/r3_MP2_s0/last.pt,@MP:...,@MP:...`; C `B0,@C:runs/...,`;
  CBBA (a) `B0,,@CBBA:` and (b) `runs/r2_comp_s0/head_60.pt,<our exploration heads>,@CBBA:`.
- **Template:** `baselines/EX/plugin.py` is a small worked example of the whole interface (`make`, `b0_mode`,
  `observe`, `inject`) that passes G3 and G4; copy its shape.
- **The owner's test** (after M4): your final checkpoints and code are frozen (sha256), the test worlds are run once
  per method with the same protocol as the owner's test of 11-07, and paired with the owner's arms. The owner writes
  the pre-registered analysis before the first of these runs.

---

## 8. Deliverables and acceptance checklist

Per method, in `baselines/<ID>/` and the listed paths:
- [ ] `plugin.py` with `make(kind, arg, sets, b0_mode=False, ctx=None)`, `observe(env, uid, ctx, arg)`, `inject()`
      (and `scramble_state` if you keep per-unit state on `env`); the network / algorithm module; `train.py` (learned methods);
      `README.md` (how to run; every deviation from the paper, with the reason).
- [ ] Gate outputs G0–G9 in `logs/r3_<ID>_gates.txt` (§5).
- [ ] The sweep: configurations, curves, the choice by the rule of §4.3 (learned methods).
- [ ] Final checkpoints: `runs/r3_<ID>{1,2}_s{0,1,2}/last.pt` (and per variant for C), training logs `log.jsonl`,
      curves (PNG).
- [ ] Dev evaluation `results/r3/<ID>_dev_map.json` with all your arms.
- [ ] Learned methods: a numpy export and a numpy forward pass that reproduces torch (max abs difference < 1e-5) —
      the strongest method per paper question goes to MuJoCo.
- [ ] Counts from the guards (one-candidate calls, `None`, fallbacks); decisions per option kind; wall-clock per
      decision.
- [ ] `sha256sum -c --quiet results/r2/test2_freeze.sha256` prints nothing on your branch.

---

## 9. Pitfalls (each happened here)

1. Editing a module while jobs run: workers re-read modules every 40 tasks. Shared files are frozen anyway; for your
   own files, never edit what a running job imports.
2. The code hash (`head_train.code_hash`) depends on which modules a process imported: never share a rule cache with
   another method; prove identity with sha256 and by replaying missions.
3. Silent fallbacks: an invalid composition string is replaced, `None` means B0, an empty arm field means B0, the
   `K2:` arms drop exploration and allocation. Use the guards and read their counts.
4. State surviving between missions in a plug-in object or a module-level cache.
5. `sim_s` means wall-clock in `ppo.py` and `baselines/T/train.py` and simulated seconds in `head_train`; the budget
   is `sim_mission_s`.
6. Judging from a subsampled log print: read the saved summary.
7. Comparing numbers from different protocols (training monitor, dev map, test): label every number with its source.
8. Judging from one evaluation: average the last 3.
9. A leak test whose scrambling changes the contact group (then differences are not leaks), or one that cannot fail
   (always inject a leak and see it caught).
10. b0sense's `env.tick_hook` replaced instead of chained (a reward hook must call the previous hook).
11. A shared policy without the set's rank cannot break the symmetry between sets (they all choose alike).
12. CPU updates that still open CUDA (Adam's step): set `CUDA_VISIBLE_DEVICES=""` and `--device cpu`.
13. `pkill -f` / `pgrep -f` with a pattern in your own command line kills your shell: stop jobs by PID only.
14. Results written to `/tmp` (lost): everything under `research/fastsim_20261021/`.
15. Too many processes on a shared machine (an out-of-memory kill took everything down on 11-05): cap memory, keep
    within your cores.
16. Running without a written design and expectation: G0 first.
17. Changing settings after seeing results: only the sweep of §4.3, once.

---

## 10. Work plan

### 10.1 Suggested split (three people; adjust to the team)
| Member | Work packages | Why together |
|---|---|---|
| 1 | WP1 M-P, then WP2 M | both MAPPO; WP1 forks the existing PPO trainer, WP2 fixes the existing flat code |
| 2 | WP5 C | the largest package |
| 3 | WP3 CBBA, then WP4 PL | CBBA is small; PL is algorithmic (no training) |

### 10.2 Schedule (weeks from Monday 2026-11-09)
| Week | Dates | Member 1 | Member 2 | Member 3 | Milestone (owner review) |
|---|---|---|---|---|---|
| 1 | 11-09 – 11-13 | onboarding; M-P design note, implementation, G1–G6 | onboarding; C design note (grid channels, pointer head, group tokens) | onboarding; CBBA (paper, design note, implementation, G1–G4) | **M0 (11-11):** onboarding checks and design notes; **M1 (11-13):** M-P and CBBA through G1–G6 / G1–G4 |
| 2 | 11-16 – 11-20 | M-P sweep (G7–G8) → 3 seeds; M fixes, G1–G6 | C implementation, G1–G6 | PL sampler, truncation fit, leak test | **M2 (11-20):** M-P training; M, C, PL through their gates |
| 3 | 11-23 – 11-27 | M sweep → 3 seeds | C sweep → 6 runs | PL dev sweep (k × T_h); CBBA dev evaluation | **M3 (11-27):** every sweep done and reported; PL's (k, T_h) fixed |
| 4 | 11-30 – 12-04 | exports, dev evaluation, report | exports, dev evaluation, report | PL compute report, dev evaluation | **M4 (12-04):** every deliverable of §8; then the owner's test runs |

### 10.3 How to work
- Branch `baseline/<ID>` per work package; pull request into `latest` after the owner's review; commit only final
  checkpoints (one per seed and variant).
- A short note at each milestone: what runs, gate outputs, curves, dev table, open problems.
- Questions about MASCOT, the plug-ins or the information rules → the owner, **before** coding around them. About the
  method → its paper first.

---

## 11. What the owner provides

| # | Item | Status |
|---|---|---|
| 1 | The frozen code base (commit `9a7c365` on `latest`) | pushed 2026-11-07 (with the guide and items 3–8: commit `6c208bc`) |
| 2 | `baselines/T/` — Teamformer (fair, faithful) and its PPO trainer, the template for M-P and C | trainer done; seeds 1–2 training (~11-12) |
| 3 | `baselines/common/onboarding.py` + `onboarding_ref.json` (§2.3) | validated 11-08: 36 / 36 identical |
| 4 | `baselines/common/guard.py` (plug-in guards, §4.2), `static_check.py` (G1), `protocol.py` (§3.6 as code) | validated 11-08 (self-tests; the static check flags the example's injected leak until marked) |
| 5 | `baselines/common/arms.py` (arm specs, §7) and `map.py` (dev runner, same records; `--report` pairs with `results/r2/dev_map.json`, pushed with it) | validated 11-08 (the example on 2 dev worlds, paired report) |
| 6 | `baselines/common/identity.py` (G3) | validated 11-08: the example in B0 mode 60 / 60 identical (in its own mode it differs from B0) |
| 7 | `baselines/common/leak.py` (G4; `diag/leak_test.py`'s missions and scrambles applied to your `observe`) | validated 11-08: the example has no leak; its injected leak is caught |
| 8 | `baselines/EX/plugin.py`: a worked example of the interface | written 11-07 |
| 9 | The budgets (§3.6), the training distribution, the test runs and the pre-registered analysis | budgets done; test after M4 |
| 10 | MuJoCo integration (our three heads and the strongest baseline per question in the robots' mission node) | after the fast-simulator results |
