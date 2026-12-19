#!/bin/bash
# One video scene's MuJoCo trials (vtrials.py), on the paper's code (the e86cf4e worktree's own ROS install).
#   run_scene.sh SCENE SEEDS [WORKERS]     e.g. run_scene.sh dock_ha 0,1 2
# Out: runs/video_1215/skills/SCENE/{result.jsonl, trial.log, state/ (60 Hz state log), tmp/ (kept trial folders)}.
# CPU camera (osmesa) unless GPU=1. In its own memory-capped scope. Start detached: setsid nohup bash run_scene.sh ... &
SCENE=$1; SEEDS=$2; WORKERS=${3:-1}
V=/home/leesg17/Github/MASCOT/research/video_1215
WT=/home/leesg17/Github/MASCOT/runs/video_1215/wt
OUT=/home/leesg17/Github/MASCOT/runs/video_1215/skills/$SCENE
if [ -z "$VID_SCOPE" ]; then
  [ -s $OUT/result.jsonl ] && { echo "$OUT/result.jsonl exists"; exit 0; }
  mkdir -p $OUT
  exec systemd-run --user --scope -p MemoryMax=12G --unit=mascot-vid-$SCENE-$$ env VID_SCOPE=1 bash "$0" "$@"
fi
source /home/leesg17/miniconda3/etc/profile.d/conda.sh && conda activate mascot
set +u; source $WT/software/ros2/install/local_setup.bash
if [ -n "$GPU" ]; then
  export PYTHONPATH=/home/leesg17/mascot_work/speedfix/pylib:$PYTHONPATH MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
else
  export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa CUDA_VISIBLE_DEVICES="" LP_NUM_THREADS=4
fi
export TMPDIR=$OUT/tmp; mkdir -p $TMPDIR
export MASCOT_DOMAIN_LOCKS=/home/leesg17/mascot_work/sim2sim/tmp/mascot_domains
export MASCOT_SIM_DIR=$WT/software/simulation OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MASCOT_DIRECT_RUN=1
export MASCOT_STATE_LOG=$OUT/state MASCOT_STATE_LOG_HZ=60 MASCOT_KEEP_TRIALS=1 PYTHONPATH=$V:$PYTHONPATH
cd $OUT && $WT/software/ros2/install/mascot_sim/lib/mascot_sim/trials vtrials:$SCENE --seeds $SEEDS --workers $WORKERS \
  --camera --stall 200000 --out $OUT/result.tmp > $OUT/trial.log 2>&1
echo "exit $?" >> $OUT/trial.log
[ -s $OUT/result.tmp ] && mv $OUT/result.tmp $OUT/result.jsonl
