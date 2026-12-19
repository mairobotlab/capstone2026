# Round 2: diagnose the multi-set gap, then train one more improvement step only where the diagnosis leaves room

*For the teammate who runs it. Everything you run is in `research/round2/run_round2.sh`. This document says what to
run, in which order, how to read each result, and which training (if any) the results select. Written 2026-11-30.
The thresholds, variants and arms below are fixed now, before any run: do not change them after seeing a result.*

---

## 0. The whole job on one page

```
step 0  check     both systems: code and environment              -> must print "same" twice per system
step 1  diagnose  A audit + D damped deployment + C0 test records  -> rows and reports (no training)
step 2  gates     read G1, G2, G3, G4 per system                   -> section 6 picks the training arms
step 3  train     only the arms the gates select (3 replicates)    -> round-2 composition heads
step 4  test      fresh worlds, the trained families against their control and v3 (ROUND2_PREREG.md)
step 5  MuJoCo    sim2sim of the round-2 policy and its 5 videos, if step 4 shows a gain
```

| Step | Command (from the repository root; prefix `PY=<your python>`) | Time on 16 cores / 32 threads (estimate) |
|---|---|---|
| 0 | `bash research/round2/run_round2.sh check mascot` and `check sbot` | 2-3 min each |
| 1 | `audit mascot 28`, `deploy mascot 28`, `logs mascot`; the same for `sbot` | audit 3-5 h, deploy 1.5-3 h, logs 2 min, per system |
| 2 | `gates mascot`, `gates sbot` | 1 min |
| 3 | `train SYSTEM ARM REP 5` for each selected arm and REP = 0, 1, 2 | about 12 h per system for two arms |
| 4 | `worlds mascot 24`, `freeze SYSTEM`, `test SYSTEM 28`, `test-report SYSTEM` (section 8) | worlds 1-2 h; test 5-6 h per system |
| 5 | `mj-pred`, `mj-export`, `research/round2/mj/r2_trial.sh`, `mj-sbot`, `mj-report` (section 8b) | 1-3 days, several trials at once |

After each step, push its outputs (section 7) and tell us. If a check fails or anything crashes, stop and send us the
output. Do not edit code.

---

## 1. Why: the multi-set gap

The learned policy (v3: Monte Carlo rollout-based approximate policy improvement over three decisions: composition,
exploration, skill use) lost to the best rule-based strategy selected on dev worlds in the multi-set conditions of the
final test (`research/v2_20261123/v3/test_mascot_report.txt`, `test_mascot_extra.txt`, `test_sbot_report.txt`):

| System, team size | dev-selected rule | learned vs rule, mean time (radio 1 / 2 / 3 m / unlimited) | worst-cell excess (H2, 1-3 m) |
|---|---|---|---|
| MASCOT (3 modules), 2 sets | FIXsplit (C splits off and stays apart) | +4.3 / +5.1 / +5.6 / +1.5 % | learned 160 s vs rule 57 s: +104 s [95 % +25, +172] |
| MASCOT, 3 sets | FIXsplit | +2.9 / +2.5 / +3.7 / +5.0 % | 169 s vs 117 s: +52 s [-25, +129] |
| s-bot, 2 sets, unlimited radio | H1apart | | 411 s vs 19 s; per replicate +1111 / +219 / -34 s |

How the learned policy behaves there (`comp_behaviour_mascot.txt`, `comp_behaviour_sbot.txt`): it learned the role
split at the start (one set splits, the other stays docked, 99-100 % of missions), but it keeps changing composition:
per mission 4.8-7.3 changes and 1.8-2.3 re-docks with 2 sets, 9.1-12.2 changes with 3 sets. In s-bot with 2 sets,
replicate 0 changes composition 11.8-12.2 times per mission with a 1-3 m radio and 18.1 times with unlimited radio.

The paper states the hypothesis to test (`paper/mascot_full_ko.tex`, line 53): *persistent role maintenance unreachable
by one-step rollout improvement explains the multi-set carrying gap.* Every v3 composition label compares options that
are all continued by a fixed base policy (`hold` with B0's exploration and skill use; `head_train.py`, `rollout`).
The deployed policy then switches at many decision points, each justified against a continuation it will not follow.

What was tried before, in v1 (`software/docs/design/Learning-Structure-Research-Analysis-KO.md` 8.48, 8.49):

- **One joint round with the learned policy as the continuation** (`joint_rpi.py`): no gain overall (+5 s); the
  composition head barely moved. Its labels said mid-mission reconfiguration almost always loses (mid-mission split
  -154 s, re-dock -131 s on average; wins in 13-14 % of the cases), so the start decision was the only lever.
- **A commitment option 'HA+C!'** (split and keep it for the mission, chosen by the head): rejected, +198 / +12 / +204 s
  against the model without it.

v3 differs from v1: the robots do not know the box count, the composition head was trained on all team sizes and
radios, and it changes composition far more often. The question is open, but a plain second round is not enough: if
it fails we must know why. The RSS 2027 author FAQ (question 2) asks exactly this of a negative result: state the
candidate explanations and run experiments that discriminate them. Hence diagnosis first, training only where the
diagnosis leaves room.

## 2. Candidate explanations and what discriminates them

| | Explanation | The gap comes from | Discriminating measurement |
|---|---|---|---|
| E1 | Continuation mismatch | labels made under `hold` do not match the policy that is deployed | A: the best option under `hold` differs from the best under pi_1; pi_1 loses time against its own continuation (gate G2) |
| E1p | Persistent role undervalued (the paper's wording) | a one-step label cannot credit keeping a role to the end | A: switching to the option that is best when kept saves more under `keep_x` (kept to the end) than under `hold_x` (one step, then the base policy) (gate G3) |
| E2 | Information | the right composition depends on what is unknown when deciding | A: pi_1 is near the best option under every continuation (G2 and G3 fail) |
| E3 | Approximation | the head does not fit its own labels | A: pi_1 rarely picks the `hold` best although K = 4 and K = 16 agree |
| E4 | Label noise | four rollouts per option are too few | A: the best option with K = 4 differs from the best with K = 16 (flag G4) |
| E5 | Oscillation | too many composition changes, each costing docking time | D: damping the deployed policy's changes, no training, closes the gap (gate G1); C0: more changes cost time within the same mission |

pi_1 means one v3 training replicate's policy exactly as the v3 test deployed it (composition head greedy,
exploration and skill-use fits, the carry-support guard; `r2lib.pi1`, checked in step 0). Replicates r = 0, 1, 2 are
the three v3 training runs.

Checked already, by reading the code: unlimited radio is not mis-encoded. The composition input is `min(R, 5) / 5` and
1 for an unlimited radio (`compose.py`, belief features), the same as any radio of 5 m or more. v3 trained on
unlimited radio as well. So the s-bot unlimited-radio loss has to come from how often decisions are asked and what the
policy answers (C0, section 4b) or from the explanations above.

## 3. Experiment A: the label audit (no training)

`r2_audit.py collect`: pi_1 runs dev missions (multi-set: MASCOT 2 and 3 sets, s-bot 2 sets; radios 1, 2, 3 m and
unlimited in turn). At up to 3 of each mission's composition decisions (uniform), every option is played to the end
16 times under each of four continuations, with the same random numbers across options and continuations:

- `hold`: v3's labels (the base policy hold, B0's exploration and skill use),
- `hold_x`: hold for composition, pi_1's exploration and skill use,
- `keep_x`: the set keeps the composition it chose to the end (hold answers only when staying is not offered: B0's
  regroup), pi_1's exploration and skill use. This is the "one-step versus persistent role" rollout comparison,
- `pi1`: pi_1 whole.

Sample: per replicate 16 missions per team size (MASCOT) or 32 (s-bot): about 290 decisions per system.

Read in `results/<system>/audit_report.txt` (per team size and radio class, then the gate lines):

- **room** (G2): pi_1's regret under its own continuation, cross-fitted: the best option picked on rollouts 1-8,
  pi_1's loss to it measured on rollouts 9-16 (no max bias); mid-mission decisions; bootstrap 95 % interval;
- **differs hold vs pi1** (G2): how often the best option under `hold` is not the best under `pi1`;
- **persistence** (G3): at each decision where staying is offered, the seconds a switch to the option that is best
  when kept saves under `keep_x`, minus what the same switch saves under `hold_x` (cross-fitted as above);
- **K = 4 vs K = 16** (G4): how often the best option under `hold` with the first 4 rollouts is not the best with 16;
- **fit** (descriptive): how often pi_1 picks the best option under `hold`.

## 4. Experiment D: damped deployment on dev worlds (no training)

`r2_deploy.py run`: pi_1 with only its composition chooser changed, on all 96 dev worlds per team size, env seeds 0
and 1 (the missions of the rule rows in `results/v3/dev_map_<system>.jsonl`, so every mission pairs with the
dev-selected rule's), radios 1, 2, 3 m and unlimited, replicates 0-2. Never on test worlds.

4.2 The variants (fixed; `r2lib.VARIANTS`). Margin: seconds of predicted gain needed to leave the default answer (v3: 1 s).
Anchor: the default answer (`hold`: the base policy's answer, as in v3, which re-docks; `stay`: the composition the set
has now). Cooldown: seconds after one of its own changes during which the set keeps its composition.

| | margin | anchor | cooldown | |
|---|---|---|---|---|
| V0 | 1 s | hold | 0 | pi_1 as deployed in v3 |
| V1 | 60 s | hold | 0 | a higher threshold (towards the base policy) |
| V2 | 1 s | stay | 0 | ties go to staying |
| V3 | 30 s | stay | 0 | |
| V4 | 120 s | stay | 0 | |
| V5 | 1 s | hold | 120 s | |
| V6 | 1 s | hold | 300 s | |

`results/<system>/deploy_report.txt`: per team size and radio, each variant's mean time, its difference with V0 and
with the dev-selected rule, failures and changes per mission; then gate G1.

## 4b. C0: what the v3 test records already say (no simulation)

`r2_logs.py` reads the composition records of the learned arms in `results/v3/test_map_<system>.jsonl.gz` and pairs
each mission with the dev-selected rule's on the same world, env seed and radio
(`results/<system>/logs_report.txt`):

1. per team size and radio: composition decisions asked per mission and per 100 s, changes, splits (mid-mission),
   re-docks, failures, time over the rule;
2. does changing more cost time? Across missions (Spearman) and, the stronger reading, within the same mission across
   the three replicates (the world's difficulty cancels): seconds per extra change with a 95 % interval;
3. unlimited radio against 3 m: are decisions asked more often, and is each answer a change more often?

C0 explains; it selects nothing on its own. It reads the test results that already exist (no new test run, no tuning).

## 5. How to run

### 5.1 Environment

- Linux, **Python 3.12** (3.13 also works; not 3.14: the scripts replace functions in memory and rely on the `fork`
  start of `multiprocessing`, which 3.14 no longer uses by default on Linux).
- Packages, the versions v3 used: `pip install numpy==2.5.3 scipy==1.17.1` and torch 2.14.1 for CPU
  (`pip install torch==2.14.1 --index-url https://download.pytorch.org/whl/cpu`). Nothing else is needed.
- No GPU (the script sets `CUDA_VISIBLE_DEVICES=""`).
- `git clone` the repository and `git checkout main` (this file's commit or later). Everything is in it: the frozen v3
  code and its checkpoints (`research/fastsim_v2/runs/v3_*`, `research/sbot_v2/runs/v3_*`), the train and dev layouts
  (`research/fastsim_v2/layouts/v2_{train,dev}_*.json`), the dev rule rows and selections (`results/v3`), the v3 test
  records. We ran steps 0, 1 (A and D, a few missions each) and 3 (one update) on a fresh clone of `main`; C0 was
  checked on a slice of the records; step 4 on one dev world with stand-in heads (equal to v3's: the round-2 arms then
  equal L0 mission for mission); step 5's export, check, prediction and s-bot path the same way, and `r2_trial.sh`
  with DRY=1 (a live MASCOT MuJoCo trial was not run here). Step 5 is set up separately (section 8b).
- `run_round2.sh` sets the working directory (`research/fastsim_v2`) and every environment variable itself.

### 5.2 Step 0: check (both systems)

```
PY=<python> bash research/round2/run_round2.sh check mascot
PY=<python> bash research/round2/run_round2.sh check sbot
```
It verifies the frozen v3 files against their hash list, then runs `r2_selftest.py`. Expected (our machine):

```
mascot: frozen v3 files intact (results/v3/freeze.sha256)
        1 copy of head_train.episode: same (t 1597.0 / 1597.0 s, ...)
        2 pi1 = the deployed v3 policy: same (mission 1589.0 s, test_v2.one 1589.0 s)
        3 pi1 continuation: mission 1416.0 s, ...
sbot:   frozen v3 files intact (results/v3/sbot_freeze.sha256)
        1 ... same (t 1605.0 / 1605.0 s, ...)
        2 ... same (mission 1250.0 s, test_v2.one 1250.0 s)
```
Lines 1 and 2 must say `same` with these times. If not (other library versions can change the numbers), stop and send
us `research/round2/results/<system>/selftest.txt` and `pip freeze`.

### 5.3 Step 1: diagnose

```
PY=<python> bash research/round2/run_round2.sh audit  mascot 28
PY=<python> bash research/round2/run_round2.sh deploy mascot 28
PY=<python> bash research/round2/run_round2.sh logs   mascot
PY=<python> bash research/round2/run_round2.sh audit  sbot 28
PY=<python> bash research/round2/run_round2.sh deploy sbot 28
PY=<python> bash research/round2/run_round2.sh logs   sbot
```
The number is the worker count: about the hardware threads minus 4, and at most RAM (GB) / 1.5. Run one at a time,
or two at once with half the workers each. Results do not depend on the worker count. Every command resumes when rerun.

### 5.4 Step 2: the gates

```
PY=<python> bash research/round2/run_round2.sh gates mascot
PY=<python> bash research/round2/run_round2.sh gates sbot
```
Writes `audit_report.txt` and `deploy_report.txt` and prints the lines `GATES <system>` (G2, G3, G4) and
`GATE G1 <system>`. Section 6 turns them into the training plan. Push the reports (section 7) before training.

### 5.5 Step 3: training (only the arms section 6 selects)

```
PY=<python> bash research/round2/run_round2.sh train SYSTEM ARM REP 5
```
ARM: `I`, `Q`, `P`, `S:Vk` (with the variant G1 named, e.g. `S:V3`) or `K`; REP: 0, 1 and 2 (every arm is trained
for all three); 5 workers per run, as v3. Six runs (two arms, three replicates) fit on 32 threads at once:

```
for r in 0 1 2; do
  PY=<python> nohup bash research/round2/run_round2.sh train mascot I $r 5 > /dev/null 2>&1 &
  PY=<python> nohup bash research/round2/run_round2.sh train mascot Q $r 5 > /dev/null 2>&1 &
done
```
Each run trains the composition head for 60 more updates from the v3 head of its replicate (v3's settings: 24 missions
per update, 2 branched decisions per mission, K rollouts per option, an ensemble of 5, seed REP + 300). The training
missions run pi_1's exploration and skill use (the deployed state distribution) in every arm, so arms differ only in
how an option is played on (or in K). Output: `runs/r2_<ARM>_s<REP>/head_60.pt` (MASCOT under `research/fastsim_v2/`,
s-bot under `research/sbot_v2/`) and the log `research/round2/results/<system>/train_<ARM>_s<REP>.out`. A run stopped
in the middle restarts from the beginning when rerun; a finished run is skipped. The exploration and skill-use fits are
not retrained (v1: refitting skill use under a learned continuation made it overconfident and slower with 3 sets).

## 6. The gates, and the training they select (per system)

All gates are computed over the multi-set team sizes (MASCOT 2 and 3 sets, s-bot 2 sets). A needs at least 100
mid-mission decisions per system, else its report says to collect more (rerun `audit` with more missions: tell us).

| Gate | From | Passes when | Why this level |
|---|---|---|---|
| **G1** oscillation | D | a variant, in every multi-set team size, pooled over radios, worlds, env seeds and replicates: mean time minus V0's at most -30 s, the 95 % interval (bootstrap over worlds) below 0, failures at most V0's + 1 % of the missions. The passing variant with the lowest mean time is the **stabilised pi_1** | 30 s is about 2 % of a multi-set mission and half the learned-vs-rule gap; the pooled paired standard error is a few seconds |
| **G2** room for a policy-iteration step | A | pi_1's cross-fitted regret under its own continuation at least 15 s per decision with the interval above 0, or the best option differs between `hold` and `pi1` in at least 25 % of the mid-mission decisions | with 5-12 composition decisions per multi-set mission, 15 s each is the size of the gap (50-110 s); a quarter of the answers changing moves a greedy head |
| **G3** persistent role undervalued | A | the persistence measure at least 15 s per decision with the interval above 0 | the same scale as G2 |
| **G4** label noise (a flag) | A | the best option under `hold` with K = 4 differs from the best with K = 16 in at least 30 % of the decisions | at that rate a third of v3's labels pointed the wrong way |

| Gate outcome for the system | Train (3 replicates each) | Tests |
|---|---|---|
| G2 PASS | **I**: options played on by pi_1 | E1: one more improvement step against the policy that is deployed |
| G3 PASS | **P**: options played on by `keep_x` (the role kept) | E1p: labels that credit a persistent role |
| G1 PASS with Vk | **S:Vk**: options played on by the stabilised pi_1 (deployed with the same damping) | E5 + E1: the step on top of a policy that does not oscillate |
| G2 FAIL, G3 FAIL and G4 FLAG | **K**: `hold` as v3, 16 rollouts per option | E4: the same labels with less noise |
| anything above | **Q**: `hold` as v3 (the control; once per system) | every trained arm is compared with Q: same extra updates, same missions; only the continuation or K differs |
| nothing passes and no flag | no training; push the reports | the diagnosis is the result (E2 or E3, read from A) |

Several rows can apply: train all the arms they select, Q and I first, then P, S, K. One system at a time, MASCOT first.

## 7. What to send back

Work on a branch: `git checkout -b round2-runs`. After each step, commit and push:

- `research/round2/results/<system>/`: everything in it (selftest, rows, reports, logs, training logs),
- the checkpoints `research/fastsim_v2/runs/r2_*/head_60.pt` and `log.jsonl`, `research/sbot_v2/runs/r2_*/...`
  (the `.gitignore` lets exactly these through),
- `research/round2/results/STATUS.md`: date; machine (CPU, threads, RAM, OS, Python version, the versions of numpy,
  scipy and torch); steps done; the gate lines as printed; anything that went differently from this document.

Do not change any other file. Do not change thresholds, variants or arms after a result. Generate the test worlds only
at step 4, after training, and do not open them before the test.

## 8. Step 4: the test on fresh worlds

Pre-registered in `research/round2/ROUND2_PREREG.md` (hypothesis H4, statistic, Holm, secondary reports; fixed now).

```
PY=<python> bash research/round2/run_round2.sh worlds mascot 24        # 192 new worlds per team size (offset 384), once
PY=<python> bash research/round2/run_round2.sh freeze mascot [Vk]       # after training; Vk only if G1 passed
PY=<python> bash research/round2/run_round2.sh test mascot 28
PY=<python> bash research/round2/run_round2.sh test-report mascot
(the same four lines for sbot, without `worlds`)
```
`freeze` writes which families were trained (`results/r2/<p>families.json`, from the checkpoints that exist) and the
hash list of everything the test depends on (v3's frozen files, round 2's code and pre-registration, the round-2
checkpoints, the test worlds); `test` refuses to start if any of them changed. Arms: every rule of the v3 test, v3's
L0-L2, each trained family (RI, RQ, RP, RK, RS; three replicates each) and RV (v3 with the stabilised damping, if
G1 passed): about 1.3 times the v3 test. The report gives H4 (each trained family against RQ, Holm), H2 per family,
each family against v3, mean times, failures and composition changes per mission. Gzip `test_map_<system>.jsonl`
before pushing (as v3: the raw file passes GitHub's 100 MB limit).

## 8b. Step 5: MuJoCo sim2sim and the five videos (on your machine)

Only for a system whose round-2 family passes H4; the winner is the passing family with the lowest pooled multi-set
time (ROUND2_PREREG.md). The robot stack has no damping, so a winning S family cannot run in MuJoCo (tell us).

1. **Set up now, while step 3 trains:** the robot stack as in the repository's `README.md` (conda env from
   `environment.yml`, `colcon build`), plus `pip install warp-lang==1.18.0` in that env for the GPU camera, and for the
   videos `sudo apt install ffmpeg fonts-noto-cjk` (`mj_video.py` calls `/usr/bin/ffmpeg` and the Noto CJK font). Check it
   without running anything: `DRY=1 GPU=1 MJ_ANALYSIS=1 bash research/round2/mj/r2_trial.sh 2 720001 L0` prints the
   env, the trial runner, the arm file, MuJoCo and Warp versions. Then one smoke trial: `GPU=1 bash
   research/round2/mj/r2_trial.sh 1 710006 L0` (about an hour; it must end with a result file, no error, no danger).
2. **Predictions and video worlds (fixed before any trial):** `run_round2.sh mj-pred SYSTEM WINNER` (WINNER = RI, RP,
   RK). Prints, per team size, the fast simulator's times of the winner's replicate 0, v3's L0 and the selected rule on
   the 6 MuJoCo worlds, the predicted directions, and the video world.
3. **MASCOT trials:** `run_round2.sh mj-export mascot FAM` (FAM = I, P or K: the winner's letter; it must print
   `check ... PASS`), then for every team size n = 1, 2, 3, world i = 0-5 and arm in R<FAM>0, L0, named:
   `MJ_ANALYSIS=1 GPU=1 setsid nohup bash research/round2/mj/r2_trial.sh n $((700000 + 10000 * n + i)) ARM &`
   (several at once; `r2_trial.sh` header: memory, ROS domains, scopes). Results in `research/round2/mj/runs/`.
4. **s-bot trials:** `run_round2.sh mj-sbot sbot n i ARM` for n = 1, 2, i = 0-5, ARM in R<FAM>0, L0, named.
5. **Read:** classify every failure in `research/round2/mj/fail_layers.json` (`{"<run folder or s-bot key>":
   "exec" | "decision"}`, the v3 rules: `research/v2_20261123/v3/PREREG_MJ_V3_KO.md` 4), then `run_round2.sh
   mj-report mascot`: completions, exceptions, dangers, failure layers, and the directions of winner - L0 and
   winner - rule against the predictions.
6. **Videos (5):** MASCOT 1, 2, 3 sets and s-bot 1, 2 sets, the winner on each video world, with
   `research/v2_20261123/v3/mj/mj_video.py` in the robot stack's env (`--gl egl`; MASCOT: the trial's `state/state_<seed>`
   with `--events <run>/trial`; s-bot: the state log beside `mj/sbot/rows.jsonl`; `--title`, `--out` as v3's in
   `research/v2_20261123/v3/mj/out/`). Check the first, a middle and the last frame (subtitles, labels, the trial-end
   line). Videos stay out of git: tell us where they are.

## 9. Where this goes in the paper

RSS 2027 Stage 1 (due 2026-12-04) asks for full hypotheses and methodology; experiments may be preliminary. It states
this hypothesis and this design; if steps 1-2 have results by 2026-12-03 they go in as preliminary evidence. Stage 2
(due 2027-04-16) reports A, D, C0, the selected training arms, the test and (if it runs) the MuJoCo stage as they
turn out, negative or not.

## 10. Our predictions (before any run, for the record)

Low confidence; the gates, not these guesses, decide what is trained.

- A: G2 PASS for both systems (in a one-state check the `hold` and `pi1` labels disagreed; v1 found mid-mission changes
  mostly losing under a learned continuation). G3 PASS for MASCOT (FIXsplit, a persistent split, is the best rule).
  G4 FLAG likely: two rollouts of the same option from one mission start ended 2123 s and 2716 s.
- D: G1 FAIL for MASCOT (a damped "stay" resembles v1's commitment option, which lost); s-bot uncertain.
- C0: more changes cost time within a mission (positive seconds per change); at unlimited radio s-bot decisions are
  asked more often per 100 s.
- Training and test: I - Q and P - Q below 0 but under 30 s for MASCOT, larger for s-bot with 2 sets; the MASCOT H2
  gap narrowed, not closed.

## 11. Files

| File | What |
|---|---|
| `run_round2.sh` | the runner: every command of this document |
| `r2lib.py` | pi_1 as deployed; the continuations (`hold`, `hold_x`, `keep_x`, `pi1`, `pi1:Vk`); the round-2 training episode; the damped chooser and its variants |
| `r2_selftest.py` | step 0: the copy of `head_train.episode` is exact, pi_1 is the deployed policy, the pi_1 continuation runs |
| `r2_audit.py` | experiment A (collect; report with gates G2, G3, G4) |
| `r2_deploy.py` | experiment D (run; report with gate G1) |
| `r2_logs.py` | C0: the v3 test records |
| `r2_train.py` | training: `head_train.py` with the round-2 episode |
| `r2_test.py` | step 4 (worlds, freeze, run, report) and step 5's fast-simulator predictions (mjpred) |
| `ROUND2_PREREG.md` | the pre-registration of steps 4 and 5 |
| `r2_mj.py` | step 5: MASCOT export and check, s-bot MuJoCo missions, the MuJoCo report |
| `mj/r2_trial.sh` | step 5: one MASCOT MuJoCo trial on any machine (v3's runner with this repository's paths) |

Nothing in `research/fastsim_v2`, `research/sbot_v2` or `research/v2_20261123` is modified: round 2 replaces the
learner's functions in memory, as `research/sbot_v2/sbot_run.py` does for s-bot, and step 0 checks the frozen files'
hashes.
