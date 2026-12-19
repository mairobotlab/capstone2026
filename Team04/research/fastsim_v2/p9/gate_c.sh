#!/bin/bash
# v2 P9 gate (c), parity (research/v2_20261123/V2_LOG_KO.md 22): the learned arm's numpy plug-ins (what the mission node
# runs) answer as its torch heads -- same choice, scores within staged_mj.TOL -- on every decision with 2 or more options
# recorded (a) by the v2 bridge running the arm in the 2D world (1-set dev worlds R and R+3: 2D has no two-set runner) and
# (b) in the fast simulator with the numpy plug-ins on 14 v2 dev missions of 1, 2 and 3 sets (staged_mj.check's way: the
# simulator's states through both); per replicate at least 100 decisions with 2 or more options and every kind among them
# (composition, exploration, trip plan, D1's look-on). A replicate whose r<R>.jsonl and fs_r<R>_13.npz exist is not run
# again (delete the TAG folder to start afresh).
#   p9/gate_c.sh                         the final checkpoints, replicates 0 1 2
#   p9/gate_c.sh TAG "R ..." [NPZ_DIR]   NPZ_DIR/learned_rR.npz already exported (development: the stage-1 heads)
# Per replicate: export (venv-learn: np_v2.py export --final R -> p9/npz/learned_rR.npz), the 2D runs (mascot conda env:
# bridge_v2.py run2d, 2 workers + parent), the fast-simulator runs (venv-learn: np_v2.py fastsim, 2 workers + parent),
# the check (venv-learn: np_v2.py check). Outputs research/v2_20261123/p9b/gate_c/<TAG>/. Exit 0 iff every replicate
# passes. Runs itself in a memory-capped scope.
if [ -z "$P9_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryMax=8G --unit=p9-gate-c-$(date +%H%M%S) env P9_SCOPE=1 bash "$0" "$@"
fi
TAG=${1:-final}; REPS=${2:-"0 1 2"}; NPZ=${3:-}
F=/home/leesg17/Github/MASCOT/research/fastsim_v2; OUT=$F/../v2_20261123/p9b/gate_c/$TAG
PYL="/home/leesg17/mascot_work/venv-learn/bin/python -B"; PYM="/home/leesg17/miniconda3/envs/mascot/bin/python -B"
export CUDA_VISIBLE_DEVICES="" FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
cd $F && mkdir -p $OUT p9/npz
set +u; source /home/leesg17/Github/MASCOT/software/ros2/install/setup.bash; set -u
bad=0
for r in $REPS; do
  if [ -z "$NPZ" ]; then npz=$F/p9/npz/learned_r$r.npz; $PYL p9/np_v2.py export $npz --final $r > $OUT/export_r$r.log 2>&1 || { bad=1; continue; }
  else npz=$NPZ/learned_r$r.npz; fi
  [ -s $OUT/r$r.jsonl ] || P9_PROCS=2 $PYM p9/bridge_v2.py run2d $npz $OUT/r$r.jsonl $r $((r + 3)) > $OUT/run2d_r$r.log 2>&1
  [ -s $OUT/fs_r${r}_13.npz ] || $PYL p9/np_v2.py fastsim $npz layouts/v2_dev_1set.json:$r:inf layouts/v2_dev_2set.json:$r:2 \
    layouts/v2_dev_2set.json:$((r + 3)):1 layouts/v2_dev_3set.json:$r:3 layouts/v2_dev_2set.json:6:2 layouts/v2_dev_2set.json:7:inf \
    layouts/v2_dev_2set.json:8:1 layouts/v2_dev_2set.json:9:3 layouts/v2_dev_2set.json:10:2 layouts/v2_dev_2set.json:11:inf \
    layouts/v2_dev_3set.json:3:2 layouts/v2_dev_3set.json:4:inf layouts/v2_dev_3set.json:5:1 layouts/v2_dev_3set.json:6:3 \
    --out $OUT/fs_r$r --procs 2 > $OUT/fastsim_r$r.log 2>&1   # (dev 2-set 6-11, 3-set 3-6: docked trains carrying, D1)
  $PYL p9/np_v2.py check $npz $OUT/r${r}_w*.npz $OUT/fs_r${r}_*.npz > $OUT/check_r$r.log 2>&1 || bad=1
  tail -n 1 $OUT/check_r$r.log
done
exit $bad
