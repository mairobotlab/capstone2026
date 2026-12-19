#!/bin/bash
# A one-set mission for video 28 (no furniture): the v3 learned arm L0 (run_trial.sh's settings) on the paper's code (the
# e86cf4e worktree's ROS install), in a smoke world of research/fastsim_v2/p9/worlds/v2smoke_1set.json with its furniture
# taken out (vtrials.mission_free). CPU camera (osmesa) unless GPU=1.
#   run_mission.sh SEED      e.g. run_mission.sh 710007      Start detached: setsid nohup bash run_mission.sh 710007 &
# Out: runs/video_1215/missions/1set_<SEED>_free/{result.jsonl, trial.log, monitor.txt, state/ (20 Hz), decisions/, trial/}
SEED=$1
R=/home/leesg17/Github/MASCOT; V=$R/research/video_1215; WT=$R/runs/video_1215/wt; F=$R/research/fastsim_v2
M=$R/research/v2_20261123/v3/mj/mascot
OUT=$R/runs/video_1215/missions/1set_${SEED}_free
if [ -z "$VID_SCOPE" ]; then
  [ -s $OUT/result.jsonl ] && { echo "$OUT/result.jsonl exists"; exit 0; }
  mkdir -p $OUT
  echo "$(date '+%F %T') scope mascot-vid-mission-$SEED, out $OUT" >> $OUT/monitor.txt
  exec systemd-run --user --scope -p MemoryMax=16G --unit=mascot-vid-mission-$SEED env VID_SCOPE=1 bash "$0" "$@"
fi
source /home/leesg17/miniconda3/etc/profile.d/conda.sh && conda activate mascot
set +u; source $WT/software/ros2/install/local_setup.bash
if [ -n "$GPU" ]; then
  export PYTHONPATH=/home/leesg17/mascot_work/speedfix/pylib:$PYTHONPATH MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
else
  export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa CUDA_VISIBLE_DEVICES="" LP_NUM_THREADS=2
fi
export TMPDIR=$OUT/tmp; mkdir -p $TMPDIR
export MASCOT_DOMAIN_LOCKS=/home/leesg17/mascot_work/sim2sim/tmp/mascot_domains
export MASCOT_SIM_DIR=$WT/software/simulation OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MASCOT_DIRECT_RUN=1
export MASCOT_FASTSIM=$F MASCOT_RADIO=-1 MASCOT_SELECTED=v3 FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0
export MASCOT_LAYOUTS=$F/p9/worlds/v2smoke_1set.json MASCOT_STATE_LOG=$OUT/state MASCOT_KEEP_TRIALS=1
export MASCOT_STAGED_V2_FILE=$M/npz/learned_v3_r0.npz MASCOT_STAGED_LOG_DIR=$OUT/decisions PYTHONPATH=$V:$PYTHONPATH
unset MASCOT_STAGED MASCOT_STAGED_FILE MASCOT_STAGED_V2 MASCOT_LEARNED MASCOT_LEARNED_HEAD MASCOT_RULE MASCOT_TIERS MASCOT_RECORD
( w0=$(date +%s); while sleep 300; do
    f=$(ls $OUT/state/state_*.f32 2>/dev/null | head -1); n=$([ -n "$f" ] && stat -c %s $f || echo 0)
    echo "$(date '+%F %T') wall $(( $(date +%s) - w0 )) s, state log $n bytes" >> $OUT/monitor.txt; done ) & MON=$!
cd $OUT && $WT/software/ros2/install/mascot_sim/lib/mascot_sim/trials vtrials:mission_free --seeds $SEED --workers 1 \
  --camera --stall 90000 --out $OUT/result.tmp > $OUT/trial.log 2>&1
echo "exit $?" >> $OUT/trial.log
kill $MON
[ -s $OUT/result.tmp ] && mv $OUT/result.tmp $OUT/result.jsonl
k=$(grep -o '"kept": "[^"]*"' $OUT/result.jsonl 2>/dev/null | cut -d'"' -f4)
[ -n "$k" ] && [ -d "$k" ] && mv "$k" $OUT/trial
echo "$(date '+%F %T') end: $(cut -c1-300 $OUT/result.jsonl 2>/dev/null)" >> $OUT/monitor.txt
