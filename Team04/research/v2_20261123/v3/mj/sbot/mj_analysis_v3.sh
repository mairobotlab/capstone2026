#!/bin/bash
# v3 s-bot MuJoCo analysis (V3_DESIGN_KO.md 4.5; NOTES_V3_KO.md): the 48 missions of fast_pred_v3.sh in MuJoCo with state
# logs -- {1, 2 sets} x analysis worlds p9/worlds/v2mj_{1,2}set.json 0-5 x {L0 = v3 learned r0 with CarrySupport, the
# v3 selected rule (named), H1split, H1none}, radio unlimited, env seed 0. Two lanes of one python each (lane A worlds
# 0, 2, 4; lane B 1, 3, 5; both set counts), each in its own memory-capped scope, outputs runs/v3_analysis/{A,B}/
# (rows.jsonl, <stem>.json + .npz, lane.log). A lane skips missions whose state log exists (rerun = resume).
#   bash mj_analysis_v3.sh          starts both lanes (only after v3/logs/pipeline.done; launched by hand after the
#                                   MuJoCo pre-registration)
#   bash mj_analysis_v3.sh lane A   one lane in the foreground (what the scope runs)
S=$(cd "$(dirname "$0")" && pwd);O=$S/runs/v3_analysis
if [ "$1" != lane ]; then
  [ -f $S/../../logs/pipeline.done ] || { echo "refused: waits for v3/logs/pipeline.done";exit 1; }
  for X in A B; do
    mkdir -p $O/$X
    nohup systemd-run --user --scope -p MemoryMax=6G --unit=sbotmj-v3-$X-$(date +%H%M%S) nice -n 10 bash $S/mj_analysis_v3.sh lane $X \
      >> $O/$X/lane.log 2>&1 &
  done
  echo "lanes A, B started: $O/{A,B}/lane.log";exit 0
fi
cd $S/../../../../fastsim_v2 || exit 1
export FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B";X=$2;case $X in A) LIS="0 2 4" ;; B) LIS="1 3 5" ;; *) exit 1 ;; esac
echo "$(date +%m-%d_%H:%M:%S) lane $X start (worlds $LIS)"
for n in 1 2; do
  for li in $LIS; do
    for arm in "--v3 0|L0" "--arm named|named" "--arm H1split|H1split" "--arm H1none|H1none"; do
      [ -f $O/$X/v2mj_${n}set_w${li}_${arm#*|}_rinf_s0.json ] && continue
      echo "$(date +%m-%d_%H:%M:%S) $n set(s) world $li ${arm#*|}"
      $PY $S/sbot_mjrun.py --world p9/worlds/v2mj_${n}set.json --sets $n --li $li --radio inf --seed 0 ${arm%|*} --out $O/$X \
        || echo "$(date +%m-%d_%H:%M:%S) FAILED (exit $?)"
    done
  done
done
echo "$(date +%m-%d_%H:%M:%S) lane $X done"
