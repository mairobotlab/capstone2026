#!/bin/bash
# The v3 s-bot MuJoCo smoke (dev world 0, env seed 0, radio unlimited): H1none, H1split and the composition-only learned
# arm (sbot_v2/runs/v2_comp1_s0/head_60.pt; plumbing only) at 1 and 2 sets (v3: s-bot has 1 and 2 sets), in two lanes
# of one python each:
#   systemd-run --user --scope -p MemoryMax=6G --unit=sbotmj-smoke-A nice -n 10 bash smoke.sh A   (and B)
cd "$(dirname "$0")/../../../../fastsim_v2" || exit 1
export FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B";R=../v2_20261123/v3/mj/sbot/sbot_mjrun.py;O=../v2_20261123/v3/mj/sbot/runs/smoke
G="--arm Gcomp1 --comp ../sbot_v2/runs/v2_comp1_s0/head_60.pt"
case $1 in
  A) jobs=("1|--arm H1none" "1|--arm H1split" "1|$G") ;;
  B) jobs=("2|--arm H1none" "2|--arm H1split" "2|$G") ;;
esac
for j in "${jobs[@]}"; do
  $PY $R --sets "${j%%|*}" --li 0 --radio inf --seed 0 ${j#*|} --out $O
done
