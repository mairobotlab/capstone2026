#!/bin/bash
# v3 MJ: ONE MASCOT MuJoCo trial (V3_DESIGN_KO.md 5): radio unlimited, the v2 time limit (trials.V2_LIMIT 4200 s; the
# runner stops it at 4800 s), the sim_bridge state log on (the videos: v3/mj/mj_video.py), the trial folder kept (every
# node's log: the mission event log is the mission node's), in its own memory-capped scope (MemoryMax 16G).
#   run_trial.sh SETS SEED ARM [OUT]
#     SETS 1, 2 or 3; SEED a world of research/fastsim_v2/p9/worlds: v2mj_<SETS>set.json (analysis, 7<SETS>0000-7<SETS>0005:
#       refused unless MJ_ANALYSIS=1, i.e. after the MuJoCo pre-registration) or v2smoke_<SETS>set.json (7<SETS>0006 on)
#     ARM L0, L1, L2: the v3 learned arm, replicate r (npz/learned_v3_r<r>.npz: export_v3.py; CarrySupport inside)
#         named: the condition's selected rule (results/v3, MASCOT_SELECTED=v3: 1 set H1apart theta 0.5, 2-3 sets FIXsplit)
#         H1split, H1none, H1apart, FIXsplit, P0, S1: that rule (mission_node.rule_choose; theta from results/v3)
#     OUT default runs/<SETS>set_<SEED>_<ARM>; results OUT/result.jsonl (+ trial.log), OUT/state (state_<seed>.json/.f32),
#       OUT/decisions (the learned arm's, staged_<head>.npz: export_v3.py check), OUT/trial (the kept trial folder: every
#       node's log, the mission nodes' event lines '[mission]', '[m2.mission]', '[m3.mission]'; while it runs OUT/tmp),
#       OUT/monitor.txt (every 60 s: sim s, sim s per wall s, python processes and memory of the scope)
#   GPU=1: the GPU camera (EGL rendering + the Warp camera model, as runs/mj_eval*: speedfix/pylib on PYTHONPATH); refused
#     while the GPU has GPU_BUSY_MB (2000) MiB or more in use or any compute app, unless FORCE=1. Default: the CPU (osmesa).
#   DIRECT=0: nodes through `ros2 run` (two python each) instead of MASCOT_DIRECT_RUN (the installed executable, one).
#   UNIT: the scope's name (default mascot-mj-<SETS>s-<SEED>-<ARM>). Start it detached:  setsid nohup bash run_trial.sh ... &
SETS=$1; SEED=$2; ARM=$3
M=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$M/../../../../.." && pwd)
OUT=${4:-$M/runs/${SETS}set_${SEED}_${ARM}}
if [ -z "$MJ_SCOPE" ]; then
  case $SETS in 1|2|3) ;; *) echo "SETS 1, 2 or 3"; exit 2;; esac
  i=$((SEED - 700000 - 10000 * SETS))
  if [ $i -lt 0 ] || [ $i -gt 99 ]; then echo "seed $SEED is not a $SETS-set MuJoCo world (7${SETS}00xx)"; exit 2; fi
  if [ $i -lt 6 ] && [ "$MJ_ANALYSIS" != 1 ]; then echo "seed $SEED is an analysis world: MJ_ANALYSIS=1 (after the pre-registration)"; exit 2; fi
  if [ -n "$GPU" ] && [ -z "$FORCE" ]; then
    used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits | head -1)
    apps=$(nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader | grep -v '^$')
    if [ "${used:-99999}" -ge "${GPU_BUSY_MB:-2000}" ] || [ -n "$apps" ]; then
      echo "GPU: $used MiB in use, compute apps: ${apps:-none}: not started (FORCE=1)"; exit 1
    fi
  fi
  [ -s $OUT/result.jsonl ] && { echo "$OUT/result.jsonl exists"; exit 0; }
  mkdir -p $OUT
  if [ "${USE_SYSTEMD_SCOPE:-0}" = "1" ] && command -v systemd-run >/dev/null 2>&1; then
    U=${UNIT:-mascot-mj-${SETS}s-${SEED}-${ARM}}
    echo "$(date '+%F %T') scope $U.scope, out $OUT" | tee -a $OUT/monitor.txt
    exec systemd-run --user --scope -p MemoryMax=16G --unit=$U env MJ_SCOPE=$U bash "$0" "$@"
  fi
fi
F=$R/research/fastsim_v2
i=$((SEED - 700000 - 10000 * SETS)); [ $i -lt 6 ] && W=v2mj || W=v2smoke
if [ -z "$CONDA_PREFIX" ] || [ "$(basename "$CONDA_PREFIX")" != "mascot" ]; then
  for c in "$HOME/miniconda3/etc/profile.d/conda.sh" "$HOME/anaconda3/etc/profile.d/conda.sh" "/opt/conda/etc/profile.d/conda.sh"; do
    [ -f "$c" ] && source "$c" && conda activate mascot && break
  done
fi
set +u; [ -f "$R/software/ros2/install/local_setup.bash" ] && source "$R/software/ros2/install/local_setup.bash"
if [ -n "$GPU" ]; then
  export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
else
  export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa CUDA_VISIBLE_DEVICES=""
fi
export TMPDIR=$OUT/tmp; mkdir -p $TMPDIR
export MASCOT_DOMAIN_LOCKS=${MASCOT_DOMAIN_LOCKS:-/tmp/mascot_domains}; mkdir -p "$MASCOT_DOMAIN_LOCKS"
export MASCOT_SIM_DIR=$R/software/simulation OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MASCOT_FASTSIM=$F MASCOT_RADIO=-1 MASCOT_SELECTED=v3 FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0
export MASCOT_LAYOUTS=$F/p9/worlds/${W}_${SETS}set.json MASCOT_STATE_LOG=$OUT/state MASCOT_KEEP_TRIALS=1
unset MASCOT_STAGED MASCOT_STAGED_FILE MASCOT_STAGED_V2 MASCOT_STAGED_V2_FILE MASCOT_LEARNED MASCOT_LEARNED_HEAD MASCOT_RULE MASCOT_TIERS MASCOT_RECORD
case $ARM in
  L[012]) TRIAL=staged_sets_v2; export MASCOT_STAGED_V2_FILE=$M/npz/learned_v3_r${ARM#L}.npz MASCOT_STAGED_LOG_DIR=$OUT/decisions
          [ -s $MASCOT_STAGED_V2_FILE ] || { echo "no $MASCOT_STAGED_V2_FILE (export_v3.py export ${ARM#L})"; exit 1; };;
  named|H1none|H1split|H1apart|FIXsplit|P0|S1) TRIAL=plan_sets_v2; export MASCOT_RULE=$ARM;;
  *) echo "unknown arm $ARM"; exit 1;;
esac
if [ "${DIRECT:-1}" = 1 ]; then
  export MASCOT_DIRECT_RUN=1; RUN=$R/software/ros2/install/mascot_sim/lib/mascot_sim/trials   # (what `ros2 run` starts)
else
  RUN="ros2 run mascot_sim trials"
fi
monitor() {                                       # no python: the state log's last whole row, the scope's processes
  local cg=/sys/fs/cgroup$(cut -d: -f3 /proc/$$/cgroup) w0=$(date +%s) tp=0 wp=$(date +%s)
  while sleep 60; do
    local f=$(ls $OUT/state/state_*.f32 2>/dev/null | head -1) t=0 w=$(date +%s) py=0 all=0
    if [ -n "$f" ]; then
      local row=$((4 * ($(grep -o '"nq": [0-9]*' ${f%.f32}.json | grep -o '[0-9]*$') + 1))) n=$(stat -c %s $f)
      [ $n -ge $row ] && t=$(od -An -t f4 -N 4 -j $(( (n / row - 1) * row )) $f | tr -d ' ')
    fi
    for p in $(cat $cg/cgroup.procs 2>/dev/null); do
      all=$((all + 1)); case $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -d' ' -f1) in *python*) py=$((py + 1));; esac
    done
    echo "$(date '+%F %T') wall $((w - w0)) s, sim $t s, x$(awk -v a=$t -v b=$tp -v c=$((w - wp)) 'BEGIN{printf "%.3f", (a - b) / c}') (last), x$(awk -v a=$t -v c=$((w - w0)) 'BEGIN{printf "%.3f", a / c}') (all), python $py of $all processes, memory $(( $(cat $cg/memory.current) / 1048576 )) MiB" >> $OUT/monitor.txt
    tp=$t; wp=$w
  done
}
monitor & MON=$!
cd $OUT && $RUN mascot_mission.trials:$TRIAL --seeds $SEED --workers 1 --camera --stall 90000 --out $OUT/result.tmp > $OUT/trial.log 2>&1
kill $MON
[ -s $OUT/result.tmp ] && mv $OUT/result.tmp $OUT/result.jsonl
k=$(grep -o '"kept": "[^"]*"' $OUT/result.jsonl 2>/dev/null | cut -d'"' -f4)
[ -n "$k" ] && [ -d "$k" ] && mv "$k" $OUT/trial && rmdir $(dirname "$k") $OUT/tmp 2>/dev/null   # (stopped: OUT/tmp/mascot_trials_*/trial*)
echo "$(date '+%F %T') end: $(cut -c1-240 $OUT/result.jsonl 2>/dev/null)" >> $OUT/monitor.txt
