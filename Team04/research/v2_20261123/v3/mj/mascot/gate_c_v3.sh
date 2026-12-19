#!/bin/bash
# v3 MJ gate (c), parity (as research/fastsim_v2/p9/gate_c.sh for v2, V2_LOG_KO.md 22-23): the v3 learned arm's numpy
# plug-ins (npz/learned_v3_r<R>.npz: what the mission node runs, CarrySupport inside) answer as its torch heads -- same
# choice, |q torch - q numpy| within staged_mj.TOL (v2 failed only on the composition's 1e-5 by float32 rounding: 23.1) --
# on every decision with 2 or more options recorded (a) by the bridge in the 2D world (1-set dev worlds) and (b) in the
# fast simulator with the numpy plug-ins on v2/v3 dev missions (the simulator's states through both); plus the carry
# bound still support.bound of the replicate's records. One python at a time (py1.sh until v3/logs/pipeline.done).
#   gate_c_v3.sh TAG "R ..." "2D_WORLDS" "FAST_JOBS" [NEED]
#   small (now):  gate_c_v3.sh small 0 "0" "layouts/v2_dev_1set.json:0:inf layouts/v2_dev_2set.json:7:inf layouts/v2_dev_3set.json:4:inf layouts/v2_dev_2set.json:6:2" 50
#   full (later): gate_c_v3.sh full "0 1 2" R FULL         (2D worlds R and R+3; FULL: gate_c.sh's 14 missions, in the script)
# Outputs research/v2_20261123/v3/mj/mascot/gate_c/<TAG>/ (check_r<R>.log: the last line PASS/FAIL). Exit 0 iff all pass.
TAG=$1; REPS=$2; W2D=$3; JOBS=$4; NEED=${5:-100}
M=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj/mascot; F=/home/leesg17/Github/MASCOT/research/fastsim_v2; OUT=$M/gate_c/$TAG
PYL="/home/leesg17/mascot_work/venv-learn/bin/python -B"; PYM="/home/leesg17/miniconda3/envs/mascot/bin/python -B"
P1=; [ -f $M/../../logs/pipeline.done ] || P1="bash $M/../py1.sh"
export CUDA_VISIBLE_DEVICES="" FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 P9_PROCS=1
cd $F && mkdir -p $OUT
set +u; source /home/leesg17/Github/MASCOT/software/ros2/install/setup.bash; set -u
FULL="layouts/v2_dev_1set.json:R:inf layouts/v2_dev_2set.json:R:2 layouts/v2_dev_2set.json:R+3:1 layouts/v2_dev_3set.json:R:3
  layouts/v2_dev_2set.json:6:2 layouts/v2_dev_2set.json:7:inf layouts/v2_dev_2set.json:8:1 layouts/v2_dev_2set.json:9:3
  layouts/v2_dev_2set.json:10:2 layouts/v2_dev_2set.json:11:inf layouts/v2_dev_3set.json:3:2 layouts/v2_dev_3set.json:4:inf
  layouts/v2_dev_3set.json:5:1 layouts/v2_dev_3set.json:6:3"      # (gate_c.sh's: dev 2-set 6-11, 3-set 3-6 carry docked: D1)
[ "$JOBS" = FULL ] && JOBS=$FULL
bad=0
for r in $REPS; do
  npz=$M/npz/learned_v3_r$r.npz; w=$W2D; [ "$W2D" = R ] && w="$r $((r + 3))"
  jobs=$(echo $JOBS | sed "s/:R+3:/:$((r + 3)):/g; s/:R:/:$r:/g")
  [ -n "$w" ] && [ ! -s $OUT/r$r.jsonl ] && $P1 $PYM p9/bridge_v2.py run2d $npz $OUT/r$r.jsonl $w > $OUT/run2d_r$r.log 2>&1
  [ -n "$JOBS" ] && [ ! -s $OUT/fastsim_r$r.done ] && $P1 $PYL $M/export_v3.py fastsim $npz $OUT/fs_r$r $jobs > $OUT/fastsim_r$r.log 2>&1 \
    && touch $OUT/fastsim_r$r.done
  $P1 $PYL $M/export_v3.py check $npz $(ls $OUT/r${r}_w*.npz $OUT/fs_r${r}_*.npz 2>/dev/null) --need $NEED > $OUT/check_r$r.log 2>&1 || bad=1
  tail -n 1 $OUT/check_r$r.log
done
exit $bad
