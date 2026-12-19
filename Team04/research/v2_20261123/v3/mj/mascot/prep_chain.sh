#!/bin/bash
# v3 MJ preparation checks, one python at a time through v3/mj/py1.sh (the process rule while the s-bot test runs), each
# step logged in logs/; a step that exists (its .done) is skipped.   setsid nohup bash prep_chain.sh > logs/prep_chain.out 2>&1 &
M=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj/mascot; R=/home/leesg17/Github/MASCOT; F=$R/research/fastsim_v2
P1="bash $M/../py1.sh"; PYL="/home/leesg17/mascot_work/venv-learn/bin/python -B"; PYM="/home/leesg17/miniconda3/envs/mascot/bin/python -B"
export CUDA_VISIBLE_DEVICES="" FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
set +u; source $R/software/ros2/install/setup.bash
L=$M/logs; mkdir -p $L
step() {                                          # name command...: once, timed
  local n=$1; shift
  [ -f $L/$n.done ] && return 0
  echo "$(date '+%F %T') start $n"; local t=$(date +%s)
  "$@" > $L/$n.log 2>&1; local e=$?
  echo "$(date '+%F %T') end $n: exit $e, $(( $(date +%s) - t )) s; $(tail -n 1 $L/$n.log | cut -c1-200)"
  [ $e = 0 ] && touch $L/$n.done
  return 0
}
cd $F
step rules_v3 $P1 $PYM $M/test_rules_v3.py
step unit_tests $P1 bash -c "cd $R/software/ros2/src/mascot_mission/test && $PYM -m pytest -q -p no:cacheprovider --ignore=test_localize_mujoco.py ."
step gen3 $P1 $PYL $M/gen_worlds3.py 7
step verify_conda $P1 bash -c "for f in v2mj_1set v2mj_2set v2smoke_1set v2smoke_2set v2mj_3set v2smoke_3set; do $PYM p9/worlds_v2.py verify p9/worlds/\$f.json || exit 1; done"
step spawn3 $P1 $PYM $M/spawn_check.py p9/worlds/v2smoke_3set.json p9/worlds/v2smoke_2set.json p9/worlds/v2smoke_1set.json   # (smoke worlds only)
step gate_c_small bash $M/gate_c_v3.sh small 0 "0" "layouts/v2_dev_1set.json:0:inf layouts/v2_dev_2set.json:7:inf layouts/v2_dev_3set.json:4:inf layouts/v2_dev_2set.json:6:2" 50
step fast_pred_smoke $P1 bash $M/fast_pred.sh smoke 1
echo "$(date '+%F %T') chain ended"
