#!/bin/bash
# v3 preparation queue (V3_DESIGN_KO.md 4), one job at a time with 3 workers (process cap 22 with training's 18), in the
# order the tests need them: (0) the s-bot one-set 1-3 m tuning started by prep_chain.sh at 02:56 (its bash stopped 03:1x,
# the python left to finish), (1) MASCOT one-set 1-3 m dev map (rest of the other session's rows) + selection + v3 merge,
# (2) v3 test worlds, (3) s-bot one-set dev map, selection, v3 merge (s-bot stays at one and two sets: V2_LOG 30).
# Each step leaves logs/q_<step>.done and is skipped when restarted. Log v3/logs/prep_queue.log.
if [ -z "$V3Q_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryHigh=8G -p MemoryMax=10G --unit=mascot-v3queue env V3Q_SCOPE=1 nice -n 5 bash "$0" "$@"
fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
V=../v2_20261123/v3;LOG=$V/logs/prep_queue.log;O=results/v3/radio1
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B"
say() { echo "$(date +%m-%d_%H:%M:%S) $*" >> $LOG; }
step() { n=$1;shift;[ -f $V/logs/q_$n.done ] && return 0;say "start $n";"$@" >> $V/logs/q_$n.log 2>&1 || { say "FAILED $n";echo "$n failed" > $V/logs/prep_queue.stop;exit 1; };touch $V/logs/q_$n.done;say "done $n"; }
worlds() {
  set +u;source /home/leesg17/Github/MASCOT/software/ros2/install/local_setup.bash
  for k in 1 2 3; do
    out=layouts/v3_test_${k}set.json;g=$V/logs/gen_v3_test_${k}set.txt
    [ -s $out ] || $PY worlds.py --v2 --split test --sets $k --n 192 --offset 192 --procs 3 --out $out > $g 2>&1
    grep -q "192/192 accepted" $g || return 1
  done
  sha256sum layouts/v3_test_*set.json > $V/v3_test_worlds.sha256
}
say "queue start; waiting for the running s-bot one-set tuning"
while pgrep -f "radio1_rules.py tune --system sbot" > /dev/null; do sleep 60; done
[ -s $O/sbot_apart_selected.json ] || step sbot1_tune $PY $V/radio1_rules.py tune --system sbot --procs 3
step mascot1_dev $PY $V/radio1_rules.py dev --system mascot --procs 3
step mascot1_name $PY $V/radio1_rules.py name --system mascot
step mascot_merge $PY $V/test_v3.py merge --system mascot
step worlds worlds
step sbot1_dev $PY $V/radio1_rules.py dev --system sbot --procs 3
step sbot_name $PY $V/radio1_rules.py name --system sbot
step sbot_merge $PY $V/test_v3.py merge --system sbot
say "queue done";touch $V/logs/prep_queue.done
