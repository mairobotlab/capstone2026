# MASCOT — Project History and Current Learning Structure

*Written for the whole team (hardware, software, research). Last updated 2026-10-31. Companion document:
[NEXT-STEPS-PAPER.md](NEXT-STEPS-PAPER.md).*

## 0. One page

**MASCOT** (Multi-Agent Search, Coalescence and Object Transport) is a team of three small wheeled modules — **HEAD (H)**,
**CHEST (C)**, **ABDOMEN (A)** — that dock nose-to-tail into trains, find coloured boxes in a room with lidar and camera,
drive over them and carry them to a tower. Docked (H-C-A) a train carries every box tier; a pair (H-A) carries tiers 1–2;
single modules carry nothing. Two such sets (6 modules) share a room. Communication exists only between units within
radio range (1–3 m), so knowledge travels by meeting.

| Phase | When | What was built | What we learned |
|---|---|---|---|
| 0 Scope | Sep 27–28 | Decisions: simulation first, camera-centric skills, boxes standing, colours = tiers, robots start docked, decisions on the Pis | The real robots were not built yet: MuJoCo is the proving ground |
| 1 Skills | Sep 27–Oct 3 | Dock / Undock / Tip-Load / Unload / box and tag perception, train-as-one-body control, Pi profiling | Dock 199/200, unload 96/96, 0 dangerous failures; lidar scan-plane limit found |
| 2 Missions | Sep 29–Oct 7 | Mission judge and trial harness; **M1** fixed train; **M2** split/merge (H-A carries, C scouts, re-form for tier 3) in 2D and MuJoCo | M2 reaches boxes M1 cannot; *when* to split is worth ~10 % — the first evidence that the decision is the research problem |
| 3 Speed | Oct 8 | Physics/camera speed-ups (2.3×) | — |
| 4 Scripted baseline B0 | Oct 12–17 | Planner on HEAD's Pi: time objective, multi-box trips, standing-still minimisation, world rules, 20-world final test | MuJoCo 20/20, mean 891 s; a chooser among fixed strategies gains little (noise) |
| 5 Learning pivot + audits | Oct 18–21 | First learning framework (GNN+GRU+async PPO) built and tested; two structural audits; approach-guard fix | Framework failed for structural reasons (information flow, observation, decision timing, reward); GNN rejected as the novelty |
| 6 Fast simulator + flat baseline | Oct 21–23 | Decision-level simulator calibrated to B0 (±8 %); gates; flat PPO baseline (IR2-style) | Parity with the best hand rules at 1 m, but it **never splits**; distribution pays only in some regimes |
| 7 Learning-structure research | Oct 23–26 | Six measured causes; three patches that failed; **composition head** (learned split/merge decision) + two generic rules; audits; fidelity rules; six training variants | Learned policy −11…−13 % vs docked, 576/576 success, 0.6 pp from the best hand rule; seed bistability is the open problem |
| 8 Fairness fixes + scaling | Oct 27–29 | FORM executes the rules' primitives; tool-consistency guard; liveness rule for the end-game merge; framework frozen at v11x (user: no more instance-specific engineering); 9–12 m arena (L12) and the one-set MuJoCo setting (L1) | v11x test −7.8…−9.6 % vs the best rule −11.3 %; 9–12 m: −11.1 / −11.9 / +1.0 % (3 seeds) vs −8.6 % — not a win over three seeds; one set: equal to the rules |
| 9 sim2sim + option C | Oct 29–30 | Adapter from the mission's belief to the fast simulator; the full learned policy in 2D and MuJoCo; **option C**: learned composition head on top of B0's task layer (head-only training); B0's MuJoCo failures analysed; fast-sim fidelity: B0's tower room, bundling rule, own chooser and all three teams | Full policy: B0's success in 2D, 1.1–2.4× slower. HC2 lost to B0 in 2D (tower room). With the fidelity fixes HC3 beats B0 in the fast sim (−9.3 vs −6.8 %) but equals a two-line rule and a rollout planner; in MuJoCo HC3 = B0 within run-to-run noise (success 54 vs 55 %, 0 dangers). Two sets: an asymmetric role rule beats B0 per set by 11–30 pp; HC4 finds the roles in 4 of 6 seeds |
| 10 Two sets, team size | Oct 31 | HC4 two-set head; shared-skill fix (a second load with a box aboard); the three-set task (15 boxes, delivery radius 1.5 m); exact speed-ups of B0's bundling and estimate code; one head for 1–3 sets (HC5) in training; the six-module MuJoCo stack (two sets, a team link) | HC4 finds a role split by itself in 5 of 6 seeds (tier-3 worlds 10–31 pp faster than B0 per set; equal to the hand role rule). Zero-shot on three sets it is the fastest in tier-3 worlds (−15.2 vs −14.4 % for the best rule) but 8 pp behind in worlds without tier 3. The skill fix lifts second loads from 20/27 to 26/27 |

Where we are: the learned decision structure works and matches the best hand-written strategy in most regimes. It has
not yet **beaten** it on average, and the perfect-information bound is −25…−28 %.

**Oct 30.** The MuJoCo path is option C (user decision): only the composition (stay docked vs split) is learned, at
B0's events; B0's real stack does everything else. In the fast simulator the head already matches the better rule per
regime (docked P0 when tier-3 boxes exist, D3 split when not). Correction (same evening): that comparison was against a
simplified rule; in 2D against the real B0, HC2 failed more (28 vs 32 of 34) because the fast simulator had no tower
room. The simulator now runs B0's own delivery geometry, bundling rule and chooser with all three teams; HC3 trains on
it, and B0's own chooser is the reference.

**Correction (Oct 27).** All learned numbers up to v8 were measured in a simulator that priced the learner's FORM
reconfiguration as a fixed macro: couplings 5–23 s cheaper than the rules' real primitive couplings (staging travel,
room check, success draw) and the freed scout held for the whole macro. The FORM now executes the rules' own primitives
(paired check: executed FORM = primitive + 1.0 s on 850 states). Re-measured, the v8 checkpoint gives −10.6 % instead of
−12.9 %; the rules are unchanged (−13.3 %). Two evaluation inconsistencies were fixed at the same time (the policy saw
a halved time feature when evaluated with a longer horizon; tools disagreed on the switching margin and on the WAIT
watchdog). v10 is the first run trained in the corrected simulator. Section 4's learned columns are pre-correction.

## 1. The system in one picture

```
  room 6–7.5 m (random), 10 boxes (tier 1/2/3 random), 1 tower, furniture
  two sets:  M1 = H C A      M2 = H C A         radio 1–3 m (neighbours only)

  compositions of one set        can carry        sensors (lidar 3 m, camera 1 m)
    H-C-A  (docked train)        tiers 1,2,3      1 (the head)
    H-A + C                      tiers 1,2        2
    H + C + A / HC + A / H + CA  nothing          3 / 2 / 2

  mission: find every box (lidar detects, camera names the tier), carry each to the tower; time is the objective
```

Everything downstream runs on three abstractions that were calibrated from MuJoCo via the 2D mission simulator:
skills as durations and success rates (load 29.5 s at 0.87, unload 13.3 s, dock 18.3 s + staging), decision time per
option (4.5 s path planning, 0.5 s for cheap options), and knowledge that merges completely when two units are in
radio contact.

## 2. The phases in more detail

### Phase 0–1: scope and skills (Sep 27 – Oct 3)
- Decisions that still hold: sim and robot code identical (ROS 2); skills use only sensor topics; boxes are tipped and
  dragged through the head gate, never lifted; tier colours red/yellow/blue, tower green; reliability targets skills
  ≥ 99 %, mission ≥ 95 % with 0 dangerous failures.
- Results (randomised MuJoCo trials): dock 199/200, undock 240/240, load 96/96, unload 96/96, identify 46/48, stuck
  recovery 120/120. Hard findings: a 9 mm docking tag's face direction is unusable far away (use line of sight), wheel
  slip after pushes breaks odometry (drop sightings), the C1 lidar's scan plane misses standing tier-1 boxes on tilted
  units.

### Phase 2: missions M0 → M1 → M2 (Sep 29 – Oct 7)
- M1 = docked train throughout, engineered map/navigation, real perception: 2D 25/30, MuJoCo passes.
- M2 = strategy D3: undock to H-A + C, C scouts with its own camera, re-form H-C-A for tier-3 boxes. 2D 27/30; MuJoCo
  smoke 282.8 s vs M1 343 s. Always-split +3.8 % slower on average but an oracle choosing per world −9.9 %: **the value is
  in deciding when to split/merge**, not in splitting itself.

### Phase 4: the scripted baseline B0 (Oct 12–17)
- Objective fixed by the user: minimise delivery time, success ≥ current, dangers 0; multi-box loading after checking
  tower room; re-split only if it saves ≥ 10 % / 60 s. Decisions run on HEAD's Raspberry Pi (never on the laptop).
- Standing-still time was the user's target: moves made one plan each, scans while moving, cheaper look policy; final
  MuJoCo 20/20, mean 891 s. World rules: no box where the train cannot enter, tower ≥ 1 m from walls.
- B0 is the engineered comparison for every later learning result. Its instrumented clock gave the calibration values
  of the fast simulator.

### Phase 5: learning pivot and the audits (Oct 18–21)
- Scope for learning (user): 2 sets, learn composition, docking timing, loading/unloading decisions; larger fields and
  10–15 boxes later; GPU/MuJoCo-Warp considered and rejected for now (1.2 M physics steps per mission).
- A first framework (local entity graph → typed GNN + GRU → asynchronous PPO + information-value auxiliary loss) was
  built and failed stage 2a. The structural audit (doc `design/Learning-Framework-Structural-Audit-KO.md`) found the
  real defects: communication only as a policy action (sharing starved), peers observed as 3 bits, no own position,
  every module deciding every 5 s (850 decisions/episode), reward covering nothing before discovery, no data budget.
  **The GNN itself was not the problem — it encoded one robot's own graph and moved no information between robots.**
- Novelty verdict (prior-art check, 4 agents): of four candidates only **C2 "meet-to-merge"** — a learned decentralised
  decision at contact about whom to meet and whether to part or dock, under physically carried knowledge — is
  defensible, with **C1 "requirement co-location"** (box knowledge + capability + goal knowledge in one unit) as its
  representation. GNN, async PPO, shaping and branching estimators are borrowed tools, not contributions.
- User decisions: build a fast decision-level simulator first (D1), no imitation (D2), unit-root asynchronous decisions
  with per-agent critics (D3), automatic sharing on contact (D4), IR2-style baseline (D5), chain potentials (D6).

### Phase 6: fast simulator and the flat baseline (Oct 21–23)
- `research/fastsim_20261021/sim.py`: event-level simulator on a grid map; options EXPLORE / INSPECT / ACQUIRE / DELIVER
  / RENDEZVOUS / RALLY / WAIT and reconfiguration; 0.3–0.6 s per episode. Calibrated against B0's 2D runs: docked
  strategy within 1.08–1.10 of B0, split within 1.12–1.13, rank correlation 0.77. Known limits: +8–13 % slow, no
  collisions between units (partly fixed later by rules), no merge-spot choice.
- Gates passed: N0 (range changes the ranking of split vs docked → information coupling exists), G1 (knowledge
  layer invariants), G4/G4b (reward sign agreement; analytic exploitability bound for shaping).
- Flat PPO baseline (candidate-attention actor over options, privileged per-agent critic, time reward + chain potential):
  matches the best rule at 1 m (+0.5 % vs docked) but never splits. Two collapses were diagnosed and fixed (information
  shaping exploitable → two-part shaping; critic trained on its own λ-return → longer critic horizon).
- Premise test: competent hand-written distributed strategies are **not** faster than docking at 1 m radio in this
  arena; the crossover analysis showed where they are (radio ≥ 2 m, no tier-3 boxes). The user chose to train over a
  regime mix: radio {1, 2, 3} m, tier-3 share U(0, 0.5), mixed start compositions ("mixA").

### Phase 7: learning-structure research (Oct 23–26)
Full log: `design/Learning-Structure-Research-Analysis-KO.md` (sections 3–8.12). The short version:

1. **Pre-registered judgement of the flat baseline** (dev 48 layouts × 2 seeds × 6 regimes): fails to split; +23–26 %
   behind the best rule where splitting pays.
2. **Six measured causes**: competence-coupled extinction of the split option (π 0.27 → 0.003 by update 50), vanishing
   softmax gradient, horizon noise (branch rollouts SD 85 s vs 80 s effect), estimator inconsistency (PPO advantage vs
   branch verdict agree 45 %), the C1 representation missing from the actor's input, one λ for two time scales.
3. **Three patches on the flat actor failed** (policy-gradient, cross-entropy and regression injections of branch values).
4. **The composition head** (`compose.py`): a separate value learner that decides the team composition wherever a
   reconfiguration is possible, from C1 features, trained on counterfactual branch returns in a replay buffer, with a
   cost prior and a Boltzmann floor. Version 1 + two generic rules (never give up the last carrier; no repeated WAIT
   without news) gave **−11.3 / −10.1 % vs docked over the six regimes, 576/576 success** (best rule −13.8 %).
5. **Audits**: 4 of 6 modules explore (C scouts; A rides on H-A by design); all boxes found at 439 s vs 880 s docked;
   single-step decision regret 0–1 %; look redundancy equal to the best rule (19 vs 18 %); the residual cost is
   re-decisions (RENDEZVOUS to a partner already in contact).
6. **Fidelity rules added to the simulator** after the video review: one unit per work spot (others wait); approaching
   a partner already in contact costs the cheap decision time. Calibration vs B0 unchanged.
7. **Variants that did not help**: branch rollouts under the greedy deployment rule (v2), VOI estimator as shaping (v3,
   v5: no gain despite held-out R² 0.79), a Monte-Carlo start-option estimator (v4, after a survivorship bug was fixed).
8. **The open problem**: with the same recipe, seeds settle on two attractors — heads that commit to splitting reach
   −12.7 % (0.6 pp from the best rule), heads that settle on staying docked reach −3…−8 %. A split-first curriculum (v6,
   three seeds) is running to remove the bistability.

## 3. The current learning structure (latest only)

```
                         ┌─────────────────────────────────────────────────────────────┐
   fast simulator        │  per-unit decision at events (option end, contact, request)  │
   (events, calibrated)  │                                                             │
         │               │  1. COMPOSITION HEAD  (compose.py)          ← C2 decision   │
         ▼               │     where a FORM is possible (contact / start):             │
   unit's own knowledge  │       options = reachable compositions + stay               │
   (boxes, tiers, map,   │       q(option | C1 state) = −cost/T + learned residual     │
    peers' last pose     │       trained on branch returns (seconds saved vs stay)     │
    and composition)     │       kept in a replay buffer; Boltzmann + floor in training│
         │               │       argmax (ties → stay) when deployed                   │
         ├──────────────►│     rules: keep the last carrier; FORM cooldown 60 s        │
         │               │                                                             │
         │               │  2. TASK ACTOR  (ppo.py, features.py)       ← borrowed      │
         │               │     candidates: EXPLORE blocks, INSPECT, ACQUIRE, DELIVER, │
         │               │       RENDEZVOUS (last pose / shared plan), RALLY, WAIT     │
         │               │     candidate attention + own vector (+ C1 demand/supply)  │
         │               │     PPO, per-agent GAE τ = 120 s, critic horizon 600 s      │
         │               │     reward: −Δt/H, −1 on timeout, chain potential (0.2/1.0)│
         │               │     watchdog: no second WAIT in a row without news          │
         └───────────────┤                                                             │
                         │  3. KNOWLEDGE: merges completely at radio contact; carried  │
                         │     physically between contacts; intentions shared          │
                         └─────────────────────────────────────────────────────────────┘
   training: 64 episodes/update × 300–400 updates, regime mix (radio 1/2/3 m, tier-3 share, start compositions),
             8 branched episodes/update for the head; ~2.5 min/update on 5 cores
   evaluation: 6 regimes × 48 dev layouts × 2 seeds, greedy with rules; rules P0 / D3p / P2 / M2split / M2scout240
```

What is learned and what is not:

| Learned (no imitation) | Engineered |
|---|---|
| when to split and into what (head), when to merge back | skills (dock, load, unload) as calibrated durations |
| where to explore, what to inspect, which box to fetch, when to deliver | map, path planning, the FORM procedure (from the system description) |
| whom to meet / when to rendezvous | the two safety rules above, cooldown, work-spot occupancy |

Everything structural is generated from a **system description** (`systems/mascot.json`: module types, capability
vectors, coupling rules, durations). Nothing in `compose.py` or `features.py` names MASCOT.

## 4. Results to date (fast simulator, dev set, vs the docked rule P0) — learned columns before the Oct 27 FORM correction

| Regime | Best hand rule | Flat PPO (Oct 23) | Composition head v1 (Oct 25) | Best seed to date (v5, Oct 26) |
|---|---|---|---|---|
| 1 m, nominal tiers | −1.4 % | −0.3 % | −1.5 % | −3 % |
| 2 m, nominal | −5.6 % | −5.8 % | −4.3 % | −8 % |
| 3 m, nominal | −6.5 % | −7.1 % | +3.7 % | −8 % |
| 1 m, no tier 3 | −21.1 % | −0.8 % | −17.0 % | −14 % |
| 2 m, no tier 3 | −24.1 % | −6.1 % | −21.0 % | −22 % |
| 3 m, no tier 3 | −23.7 % | −6.8 % | −22.0 % | −22 % |
| **mean** | **−13.3 %** | −4.5 % | −11.3 % | **−12.7 %** |

Success 575–576 / 576 in every learned policy since v1. Perfect-information bound: −25…−28 %.

## 5. Where everything is

```
~/Github/MASCOT (branch latest)
  software/docs/PROJECT-HISTORY.md, NEXT-STEPS-PAPER.md            ← start here
  software/docs/design/Learning-Structure-Research-Analysis-KO.md   full research log (Korean)
  software/docs/design/Fast-Sim-Baseline-Learning-KO.md            baseline learning, collapses, pre-registration
  software/docs/design/Fast-Decision-Simulator-KO.md               simulator design and calibration
  software/docs/design/Learning-Framework-Structural-Audit-KO.md   audits, prior art, novelty conditions
  software/docs/design/Planner-Design-KO.md, MASCOT-SW-Design-KO.md  the scripted planner B0 and the software design
  research/fastsim_20261021/        simulator, learner, tools, runs/, results/, logs/, videos/ (videos git-ignored)
  research/fastsim_20261021/scripts/ run_mj.sh (MuJoCo trials, one or two sets), layout generation, training chains
  software/ros2/                     the robot and simulation code (B0 planner in mascot_mission; two sets since 11-01)
  runs/                              MuJoCo trial results and videos (local, git-ignored; runs/README.md)
  hardware/                          CAD, prints, parts, wiring
```

Reproduce a judgement: `python eval_regimes.py runs/<run>/ckpt_300.pt --reconfig form --mode greedy`; a video:
`python record.py runs/<run>/ckpt_300.pt --layout 0 --radio 1 --tiers nominal --out videos/x.mp4`; the run index with
every variant is appendix A of the research log.

## 6. Process lessons worth keeping

- Pre-register the judgement (regimes, seeds, criteria) before training; report learned vs engineered explicitly.
- Print a tool's validity indicators (success rate, rollout timeouts) before reading its numbers: three audit runs
  were invalid because a loader dropped the composition head.
- Seed spread (3–12 pp) is as large as the effects we chase: six seeds per claim (Oct 29: a two-seed 'win' reversed
  with the third seed).
- Kill process groups by PID, never by a pattern that matches your own shell.
- Every MuJoCo runner on the machine shares one ROS-domain lock folder ($TMPDIR/mascot_domains): two lock folders
  put two trials in one domain (Oct 31).
- All work and outputs live in this repository (Nov 1); ~/mascot_work only holds runs started before.
