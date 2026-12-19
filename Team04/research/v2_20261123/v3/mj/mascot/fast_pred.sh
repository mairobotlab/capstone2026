#!/bin/bash
# v3 MJ: the fast simulator's result on the MuJoCo worlds (fast_pred_v3.py): 1, 2, 3 sets x the worlds x {L0, named,
# H1split, H1none}, radio unlimited, env seed 0, then the table and the video world per set count.
#   fast_pred.sh [mj|smoke] [PROCS]      (default mj, PROCS 1: one python; PROCS > 1: a pool, PROCS + 1 python)
# The analysis worlds (mj) only once the s-bot test is over (v3/logs/pipeline.done) unless FORCE=1.
# Output research/v2_20261123/v3/mj/mascot/fast_pred/<split>.jsonl, <split>_report.txt, <split>.log
SPLIT=${1:-mj}; PROCS=${2:-1}
M=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj/mascot
if [ $SPLIT = mj ] && [ ! -f $M/../../logs/pipeline.done ] && [ -z "$FORCE" ]; then echo "no pipeline.done yet"; exit 1; fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B"
mkdir -p $M/fast_pred
$PY $M/fast_pred_v3.py run $SPLIT --procs $PROCS >> $M/fast_pred/$SPLIT.log 2>&1 && $PY $M/fast_pred_v3.py report $SPLIT > $M/fast_pred/${SPLIT}_report.txt 2>&1
tail -n 30 $M/fast_pred/${SPLIT}_report.txt
