#!/bin/bash
# Round 2 runner: every command of research/round2/ROUND2_PLAN.md with its exact arguments. From any directory:
#   bash research/round2/run_round2.sh check  SYSTEM               step 0: frozen v3 files intact + r2_selftest.py
#   bash research/round2/run_round2.sh audit  SYSTEM PROCS         step 1, experiment A (label audit, 3 replicates)
#   bash research/round2/run_round2.sh deploy SYSTEM PROCS         step 1, experiment D (damped deployment on dev)
#   bash research/round2/run_round2.sh logs   SYSTEM               step 1, the v3 test records (no simulation)
#   bash research/round2/run_round2.sh gates  SYSTEM               step 2: the reports with gates G1-G4
#   bash research/round2/run_round2.sh train  SYSTEM ARM REP PROCS step 3, experiment B; ARM = I | Q | P | S:Vk | K
#   bash research/round2/run_round2.sh worlds mascot PROCS         step 4: the fresh test worlds
#   bash research/round2/run_round2.sh freeze SYSTEM [Vk]          step 4: families and the freeze list
#   bash research/round2/run_round2.sh test   SYSTEM PROCS         step 4: the test;  test-report SYSTEM: its statistics
#   bash research/round2/run_round2.sh mj-pred SYSTEM WINNER [P]   step 5: predictions and video worlds
#   bash research/round2/run_round2.sh mj-export mascot FAM        step 5: MASCOT plug-ins (then mj/r2_trial.sh)
#   bash research/round2/run_round2.sh mj-sbot sbot SETS LI ARM    step 5: one s-bot MuJoCo mission;  mj-report SYSTEM
# SYSTEM = mascot | sbot. PY = the python to use (default: python3 on PATH; Python 3.12, ROUND2_PLAN.md 5.1).
# Outputs: research/round2/results/<system>/ (reports, rows, logs); checkpoints: research/fastsim_v2/runs/r2_* (MASCOT)
# and research/sbot_v2/runs/r2_* (s-bot); test rows research/fastsim_v2/results/r2/; MuJoCo research/round2/mj/.
# Every step resumes where it stopped (rerun the same command).
set -e
R=$(cd "$(dirname "$0")" && pwd);cd "$R/../fastsim_v2"
PY=${PY:-python3};cmd=${1:-};sy=${2:-};shift 2 || true
case $sy in mascot) export FASTSIM_SENSE=b0;; sbot) export FASTSIM_SENSE=sbot;; *) grep "^# " "$R/run_round2.sh";exit 1;; esac
export R2_SYSTEM=$sy FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
O=$R/results/$sy;mkdir -p $O
RA=1,2,3,inf
if [ $sy = mascot ]; then        # (research/fastsim_v2/scripts/v3_train.sh)
  TR="layouts/v2_train_1set.json@$RA@1 layouts/v2_train_2set.json@$RA@2 layouts/v2_train_3set.json@$RA@2"
  DEV="layouts/v2_dev_1set.json@$RA layouts/v2_dev_2set.json@$RA layouts/v2_dev_3set.json@$RA"
  RARMS=P0,B0,S1,MIX,MIX2;RULES=runs/v3_rules2_3877d594934c.json;RUNS=runs;RUN=;SETS=1,2,3
  ADEV="layouts/v2_dev_2set.json@$RA layouts/v2_dev_3set.json@$RA";AM=16;FREEZE=results/v3/freeze.sha256
else                             # (research/sbot_v2/scripts/v3_sbot_train.sh)
  TR="layouts/v2_train_1set.json@$RA@1 layouts/v2_train_2set.json@$RA@2"
  DEV="layouts/v2_dev_1set.json@$RA layouts/v2_dev_2set.json@$RA"
  RARMS=P0,S1,MIX,D3,SDF;RULES=../sbot_v2/runs/v3_rules2_e5710911.json;RUNS=../sbot_v2/runs;RUN=../../sbot_v2/runs/;SETS=1,2
  ADEV="layouts/v2_dev_2set.json@$RA";AM=32;FREEZE=results/v3/sbot_freeze.sha256
fi
case $cmd in
  check)
    sha256sum -c --quiet $FREEZE && echo "frozen v3 files intact ($FREEZE)"
    $PY -B ../round2/r2_selftest.py 2>&1 | tee $O/selftest.txt
    ;;
  audit)
    P=${1:?PROCS}
    for r in 0 1 2; do
      $PY -B ../round2/r2_audit.py collect --rep $r --dev $ADEV --missions $AM --per-ep 3 --k 16 --procs $P --seed $((100 + r)) \
        --out $O/audit_r$r.jsonl 2>&1 | tee -a $O/audit.log
    done
    ;;
  deploy)
    P=${1:?PROCS}
    $PY -B ../round2/r2_deploy.py run --sets $SETS --radios $RA --reps 0,1,2 --worlds 0:96 --procs $P --out $O/deploy.jsonl \
      2>&1 | tee -a $O/deploy.log
    ;;
  logs)
    $PY -B ../round2/r2_logs.py $sy 2>&1 | tee $O/logs_report.txt
    ;;
  gates)
    $PY -B ../round2/r2_audit.py report $O/audit_r0.jsonl $O/audit_r1.jsonl $O/audit_r2.jsonl | tee $O/audit_report.txt
    $PY -B ../round2/r2_deploy.py report $O/deploy.jsonl | tee $O/deploy_report.txt
    ;;
  train)
    arm=${1:?ARM};r=${2:?REP};P=${3:?PROCS};K=4
    case $arm in
      I) cont=pi1;name=I;;
      Q) cont=hold;name=Q;;
      P) cont=keep_x;name=P;;
      S:V[0-9]) cont=pi1:${arm#S:};name=S${arm#S:};;
      K) cont=hold;name=K;K=16;;
      *) echo "ARM: I | Q | P | S:Vk | K";exit 1;;
    esac
    run=${RUN}r2_${name}_s$r
    [ -s $RUNS/r2_${name}_s$r/head_60.pt ] && { echo "$RUNS/r2_${name}_s$r/head_60.pt exists: done";exit 0; }
    $PY -B ../round2/r2_train.py --cont $cont --rep $r --run $run --init $RUNS/v3_comp_s$r/head_60.pt --train $TR --dev $DEV \
      --updates 60 --seed $((r + 300)) --episodes 24 --branch 2 --k $K --eval-every 10 --eval-layouts 24 --procs $P \
      --arms $RARMS --ens 5 --base hold --rules $RULES > $O/train_${name}_s$r.out 2>&1
    ls -la $RUNS/r2_${name}_s$r/head_60.pt
    ;;
  worlds)                          # step 4: the fresh test worlds (both systems use them; SYSTEM is ignored)
    $PY -B ../round2/r2_test.py worlds --procs ${1:?PROCS} 2>&1 | tee -a $O/../worlds.log
    ;;
  freeze)                          # step 4: families + freeze list (after training, before the test); [Vk] if G1 passed
    $PY -B ../round2/r2_test.py freeze --system $sy ${1:+--stabilised $1} | tee $O/freeze.txt
    ;;
  test)
    R2_FINAL_TEST=1 $PY -B ../round2/r2_test.py run --system $sy --procs ${1:?PROCS} 2>&1 | tee -a $O/test.log
    ;;
  test-report)
    $PY -B ../round2/r2_test.py report --system $sy | tee $O/test_report.txt
    ;;
  mj-pred)                         # step 5: the fast simulator on the MuJoCo worlds; WINNER = RI | RP | RK | RQ
    $PY -B ../round2/r2_test.py mjpred --system $sy --winner ${1:?WINNER} --procs ${2:-8} | tee $O/mj_pred.txt
    ;;
  mj-export)                       # step 5, MASCOT: the winner's replicate-0 head as numpy plug-ins, and its check
    $PY -B ../round2/r2_mj.py export ${1:?FAM} 0 && $PY -B ../round2/r2_mj.py check $1 0 | tee $O/mj_export_check.txt
    ;;
  mj-sbot)                         # step 5, s-bot: one MuJoCo mission (SETS LI ARM)
    $PY -B ../round2/r2_mj.py sbot --sets ${1:?SETS} --li ${2:?LI} --arm ${3:?ARM}
    ;;
  mj-report)
    $PY -B ../round2/r2_mj.py report | tee $R/results/mj_report.txt
    ;;
  *) grep "^# " "$R/run_round2.sh";exit 1;;
esac
