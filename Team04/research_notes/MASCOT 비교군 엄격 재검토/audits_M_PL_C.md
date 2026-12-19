# Strict audit of baselines M, PL, C against their original papers (2026-11-05)

Three independent audits (full texts of the papers, the code, the guide `software/docs/comparison_candidate.md`
§0-§3); missed-works search in `missed_works.md` next to this file. No repository file was changed by the audits.

## Verdict
All three are the right method families and stay; none is valid as specified or implemented today (each would be a
straw man); all are fixable. Add M-P (MAPPO on our three plug-ins).

## M - flat asynchronous MAPPO (`ppo.py`, Yu et al. NeurIPS 2022 + Xiao et al. NeurIPS 2022)
- Today: MAPPO with an agent-specific global state (Yu §5.2) on Mac-IAICC-style per-agent squeezed trajectories (Xiao
  eq. 7); replaces the whole stack incl. B0's task layer. Name: "asynchronous MAPPO, adapted (Mac-IAICC-style per-agent
  critic targets)".
- Must fix: no set id (Yu C.3; use `compose._roles` rank); no recurrence (both originals use a GRU) for the faithful
  variant; Yu's recipe (value normalisation, value clipping, few minibatches, clip < 0.2, batch); critic without the
  other units' current macro-actions (Xiao: joint macro-observation-action history); absorbed modules end with a Monte
  Carlo return (bootstrap from the absorbing unit); shaping off in the faithful variant; protocol: `ppo.episode` builds
  `sim.Env` directly (ignores FASTSIM_SENSE=b0), share_plans off by default, one training file; in-loop evaluation
  bypasses `TeamPolicy.choose`; leak test: `own()` reads `env.objects` (own cargo) and `env.free_cells`.
- Validity: supports only "standard CTDE MARL with the same information and budget does not solve the whole problem"
  (E1); confounded by B0's engineering, structure and estimator. M-P (MAPPO on composition at B0's events, the
  EXPLORE choice and allocation, B0 underneath, same budget) answers "given the structure, is our training method
  needed?".
- Training: current protocol only (one policy; favours M, conservative); budget = our total simulated seconds incl.
  every rollout (the guide's episode count undercounts ours by about 10x or more: measure); M also at 2-3x.

## PL - rollout planner (`plan_baseline.py`; Bhattacharya et al. CoRL 2020; Bertsekas JAS 2021)
- Today: one-step Monte-Carlo rollout over B0 (Bertsekas eq. 5), composition only; one-agent-at-a-time only by
  accident at coincident epochs; no policy iteration (that is what our learners do: never call PL "rollout and policy
  iteration"). Name: "decentralized one-step rollout over B0" (eq. 8; CoRL App. A.2 AMR-IB1, rho = 0). Delete the
  "no worse than B0" claim (does not hold with imperfect communication, CoRL §1).
- Leaks today: (a) unseen boxes' true positions/pose; (b) unknown tower's position, footprint, room (`L['ring']`),
  shade; (c) out-of-contact units simulated from their true state, wants, claims; (d) set-wide `named`; (e) b0sense
  `tilt` and `hits`; (f) `L['approach']` load lines of true positions. Not leaks: box count; future random outcomes
  (own salt); map furniture (shared abstraction, state it).
- The guide's fix is wrong and incomplete: lidar-swept floor (3 m) is negative evidence, not only camera-looked cells;
  sample tier and position jointly by the generator's rules; tier prior = the training prior with a posterior on named
  tiers; rebuild out-of-contact units from knowledge; resample tilt, clear hits; test: same knowledge + different hidden
  worlds -> identical decisions.
- Compute (B0, b0sense, wide dev, k = 4, untruncated): 2-3 CPU-hours per 2-3-set mission, about 1,300-1,600 CPU-hours
  per (N, k) on the dev protocol; Pi 4 roughly 15 s - 15 min per decision (not measured). Truncation mandatory: one-step
  lookahead, B0 for T_h (120/300/600 s), terminal cost = B0's `estimate()` calibrated to B0's realized remaining time.
- Risk: with unlimited compute PL may beat our learners (exact-state split-sample rollouts +75 s/decision vs heads
  <= +5.5 s); then the claim is efficiency (share of PL's gain at a tiny fraction of its online compute, onboard).
  Report unconstrained, equal-latency and equal-compute budgets; arms PL-truth (leak size) and PL over our policy.

## C - CATMiP, adapted (Farjadnasab & Sirouspour RAS 2025)
- §3.2 invalid as written: the 7x7-window macro-action cannot pass the plug-in (`Planned._explore` accepts only offered
  candidates) and its mask can be empty after deliveries/merges.
- Description errors: the mask excludes only occupied/out-of-bounds cells (a local waypoint, not a frontier choice);
  the 2-5 step delay is a batching rule that creates joint decisions; the value head estimates each agent's own return
  with a target network (not a centralised critic).
- Fixes: pointer head over the same EXPLORE candidates EX2 scores (window variant optional, needs a plug-in extension);
  one grid for local/global maps; position channels per variant; agent identity across dock/undock; active units = one
  group deciding at the same time, decoded in order; reward 300(1-0.9t/h) once + 100(1-0.9t/h)/(K+1) per first
  registration of each box and the tower - 0.05 per 0.25 m; their code's hyperparameters (Adam, entropy .01, GAE .95,
  value normalisation, Huber 10, grad clip 10, target net, LayerNorm); protocol 11-03 with HC5c_s1 and AL1 in place;
  budget = EX2's simulated time plus one run to convergence (their own: 62,500 episodes; EX2: 300 missions + 31,520
  full rollouts on true-state copies); 6 seeds for CATMiP AND EX2 (EX2 has 3); critic parity (fair variant's value
  head sees the truth in training).
- MACMAT (same author, 2026, Apache-2.0, paper under review): mapless, set encoder for targets, continuous time - closer
  but unpublished; keep CATMiP, re-check before submission; its AMAT code may be copied with attribution (CATMiP repo:
  no licence).

## Found on our side (for the owner)
1. All arms incl. ours read `env.free_cells` (true free floor, excluding true box/tower cells): `compose.state`
   (coverage), `planned.b0_rule` (unseen m^2), `features.py`.
2. `planned.b0_rule` reads the true poses of its set's modules (`units={v.ut: (v.x, v.y) for v in mine}`).
3. EX2 has 3 seeds (rule: 6).
4. Budget rule (guide §2) counts episodes only; our methods' rollouts dominate simulation use: match by simulated
   seconds for every method.
5. Our labels come from rollouts on true-state copies (allowed in training): baselines' critics get the same privilege.
