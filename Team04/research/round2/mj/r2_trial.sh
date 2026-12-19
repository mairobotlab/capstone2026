#!/bin/bash
# Round 2, step 5: ONE MASCOT MuJoCo trial on any machine. v3's runner (research/v2_20261123/v3/mj/mascot/run_trial.sh,
# the record of the v3 measurement, unchanged) with the paths taken from this repository and the environment:
#   r2_trial.sh SETS SEED ARM [OUT]
#     SETS 1, 2 or 3; SEED a world of research/fastsim_v2/p9/worlds: v2mj_<SETS>set.json (analysis worlds
#       7<SETS>0000-7<SETS>0005, MJ_ANALYSIS=1 needed) or v2smoke_<SETS>set.json (7<SETS>0006 on: smoke trials)
#     ARM  L0, L1, L2: v3's learned policy (research/v2_20261123/v3/mj/mascot/npz/learned_v3_r<r>.npz)
#          R<FAM><r>: a round-2 head (research/round2/mj/npz/r2_<FAM>_r<r>.npz: r2_mj.py export FAM r), e.g. RI0
#          named: the condition's selected rule (results/v3); H1split, H1none, H1apart, FIXsplit, P0, S1: that rule
#     OUT  default research/round2/mj/runs/<SETS>set_<SEED>_<ARM>: result.jsonl, trial.log, state/ (the video's state
#          log), decisions/, trial/ (every node's log), monitor.txt
#   Environment: MASCOT_ENV (the conda env of README.md Setup, default mascot; software/ros2 built in it);
#     GPU=1: EGL rendering and the Warp camera (pip install warp-lang==1.18.0 in that env); default the CPU (osmesa);
#     WARP_PYLIB: a folder to put before PYTHONPATH if warp is installed there instead;
#     MASCOT_DOMAIN_LOCKS: one folder shared by every trial running at once (ROS domains; default research/round2/mj/.domains);
#     SCOPE=0: no systemd scope (default: a user scope capped at 16 GB when systemd-run is available);
#     DRY=1: check the environment and the paths, print them, create and start nothing.
#   Several trials at once: start each detached (setsid nohup bash r2_trial.sh ... &); each needs ~6-8 cores at full
#   speed with 2-3 sets, one core for the simulator itself.
SETS=$1; SEED=$2; ARM=$3
H=$(cd "$(dirname "$0")" && pwd); R=$(cd "$H/../../.." && pwd); F=$R/research/fastsim_v2
OUT=${4:-$H/runs/${SETS}set_${SEED}_${ARM}}
if [ -z "$MJ_SCOPE" ]; then
  case $SETS in 1|2|3) ;; *) sed -n 2,20p "$H/r2_trial.sh"; exit 2;; esac
  i=$((SEED - 700000 - 10000 * SETS))
  if [ $i -lt 0 ] || [ $i -gt 99 ]; then echo "seed $SEED is not a $SETS-set MuJoCo world (7${SETS}00xx)"; exit 2; fi
  if [ $i -lt 6 ] && [ "$MJ_ANALYSIS" != 1 ]; then echo "seed $SEED is an analysis world: MJ_ANALYSIS=1"; exit 2; fi
  [ -s $OUT/result.jsonl ] && { echo "$OUT/result.jsonl exists"; exit 0; }
  [ -n "$DRY" ] || mkdir -p $OUT
  U=r2-mj-${SETS}s-${SEED}-${ARM}
  [ -n "$DRY" ] || echo "$(date '+%F %T') trial $U, out $OUT" | tee -a $OUT/monitor.txt
  if [ -z "$DRY" ] && [ "${SCOPE:-1}" = 1 ] && command -v systemd-run > /dev/null && systemd-run --user --scope -q true 2> /dev/null; then
    exec systemd-run --user --scope -p MemoryMax=16G --unit=$U env MJ_SCOPE=$U bash "$0" "$@"
  fi
  export MJ_SCOPE=$U
fi
i=$((SEED - 700000 - 10000 * SETS)); [ $i -lt 6 ] && W=v2mj || W=v2smoke
source "$(conda info --base)/etc/profile.d/conda.sh" && conda activate ${MASCOT_ENV:-mascot} || { echo "no conda env ${MASCOT_ENV:-mascot}"; exit 1; }
set +u; source $R/software/ros2/install/local_setup.bash || { echo "software/ros2 is not built (README.md Setup)"; exit 1; }
if [ -n "$GPU" ]; then
  export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl ${WARP_PYLIB:+PYTHONPATH=$WARP_PYLIB:$PYTHONPATH}
else
  export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa CUDA_VISIBLE_DEVICES=""
fi
export TMPDIR=$OUT/tmp; [ -n "$DRY" ] || mkdir -p $TMPDIR
export MASCOT_DOMAIN_LOCKS=${MASCOT_DOMAIN_LOCKS:-$H/.domains}; mkdir -p $MASCOT_DOMAIN_LOCKS
export MASCOT_SIM_DIR=$R/software/simulation OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MASCOT_FASTSIM=$F MASCOT_RADIO=-1 MASCOT_SELECTED=v3 FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0
export MASCOT_LAYOUTS=$F/p9/worlds/${W}_${SETS}set.json MASCOT_STATE_LOG=$OUT/state MASCOT_KEEP_TRIALS=1
unset MASCOT_STAGED MASCOT_STAGED_FILE MASCOT_STAGED_V2 MASCOT_STAGED_V2_FILE MASCOT_LEARNED MASCOT_LEARNED_HEAD MASCOT_RULE MASCOT_TIERS MASCOT_RECORD
case $ARM in
  L[012]) TRIAL=staged_sets_v2; export MASCOT_STAGED_V2_FILE=$R/research/v2_20261123/v3/mj/mascot/npz/learned_v3_r${ARM#L}.npz;;
  R[IQPK][012]) TRIAL=staged_sets_v2; export MASCOT_STAGED_V2_FILE=${R2_NPZ:-$H/npz}/r2_${ARM:1:1}_r${ARM:2:1}.npz;;
  named|H1none|H1split|H1apart|FIXsplit|P0|S1) TRIAL=plan_sets_v2; export MASCOT_RULE=$ARM;;
  *) echo "unknown arm $ARM"; exit 1;;
esac
if [ -n "$MASCOT_STAGED_V2_FILE" ]; then
  [ -s $MASCOT_STAGED_V2_FILE ] || { echo "no $MASCOT_STAGED_V2_FILE (r2_mj.py export)"; exit 1; }
  export MASCOT_STAGED_LOG_DIR=$OUT/decisions
fi
export MASCOT_DIRECT_RUN=1; RUN=$R/software/ros2/install/mascot_sim/lib/mascot_sim/trials   # (what `ros2 run` starts)
if [ -n "$DRY" ]; then              # DRY=1: print what would run and stop (checks the paths and the env)
  echo "env $CONDA_DEFAULT_ENV, python $(command -v python), ros2 $(command -v ros2), trial runner $(ls $RUN), arm file ${MASCOT_STAGED_V2_FILE:-(a rule: $MASCOT_RULE)}, worlds $MASCOT_LAYOUTS, GL $MUJOCO_GL"
  python -c "import mujoco; print(\"mujoco\", mujoco.__version__)"; [ -n "$GPU" ] && python -c "import warp; print(\"warp\", warp.config.version)"; exit 0
fi
monitor() {                                       # every 60 s: the state log's last time, sim s per wall s
  local w0=$(date +%s) tp=0 wp=$(date +%s)
  while sleep 60; do
    local f=$(ls $OUT/state/state_*.f32 2>/dev/null | head -1) t=0 w=$(date +%s)
    if [ -n "$f" ]; then
      local row=$((4 * ($(grep -o '"nq": [0-9]*' ${f%.f32}.json | grep -o '[0-9]*$') + 1))) n=$(stat -c %s $f)
      [ $n -ge $row ] && t=$(od -An -t f4 -N 4 -j $(( (n / row - 1) * row )) $f | tr -d ' ')
    fi
    echo "$(date '+%F %T') wall $((w - w0)) s, sim $t s, x$(awk -v a=$t -v b=$tp -v c=$((w - wp)) 'BEGIN{printf "%.3f", (a - b) / c}') (last)" >> $OUT/monitor.txt
    tp=$t; wp=$w
  done
}
monitor & MON=$!
cd $OUT && $RUN mascot_mission.trials:$TRIAL --seeds $SEED --workers 1 --camera --stall 90000 --out $OUT/result.tmp > $OUT/trial.log 2>&1
kill $MON
[ -s $OUT/result.tmp ] && mv $OUT/result.tmp $OUT/result.jsonl
k=$(grep -o '"kept": "[^"]*"' $OUT/result.jsonl 2>/dev/null | cut -d'"' -f4)
[ -n "$k" ] && [ -d "$k" ] && mv "$k" $OUT/trial && rmdir $(dirname "$k") $OUT/tmp 2>/dev/null
echo "$(date '+%F %T') end: $(cut -c1-240 $OUT/result.jsonl 2>/dev/null)" >> $OUT/monitor.txt
