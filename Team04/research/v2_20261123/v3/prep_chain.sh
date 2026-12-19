#!/bin/bash
# v3 preparation chain (V3_DESIGN_KO.md 4.2-4.3), in a capped scope: waits until the other session's MASCOT 1-set radio
# preparation (scope mascot-radio1-prep, research/v2_radio1_20261127) has ended so the process count stays at the cap, then
# (1) s-bot's rule side for one set at 1, 2, 3 m (radio1_rules.py tune, dev, name; 4 workers) and (2) the new v3 test
# worlds (worlds.py --v2 --split test --offset 192: the next 192 seeds after v2's, strata balanced; 2 workers), never opened
# here beyond the generator's own acceptance count. Steps skip when their output exists. Log: v3/logs/prep_chain.log.
# Start: setsid nohup research/v2_20261123/v3/prep_chain.sh > /dev/null 2>&1 &
if [ -z "$V3P_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryHigh=8G -p MemoryMax=10G --unit=mascot-v3prep env V3P_SCOPE=1 nice -n 5 bash "$0" "$@"
fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
V=../v2_20261123/v3;LOG=$V/logs/prep_chain.log
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B"
echo "$(date +%m-%d_%H:%M:%S) waiting for mascot-radio1-prep" >> $LOG
while systemctl --user is-active -q mascot-radio1-prep.scope; do sleep 60; done
O=results/v3/radio1
[ -s $O/sbot_apart_selected.json ] || { echo "$(date +%m-%d_%H:%M:%S) s-bot tune" >> $LOG; $PY $V/radio1_rules.py tune --system sbot --procs 4 >> $V/logs/sbot_tune.log 2>&1 || { echo "tune failed" >> $LOG; exit 1; }; }
echo "$(date +%m-%d_%H:%M:%S) s-bot dev" >> $LOG
$PY $V/radio1_rules.py dev --system sbot --procs 4 >> $V/logs/sbot_dev.log 2>&1 || { echo "dev failed" >> $LOG; exit 1; }
$PY $V/radio1_rules.py name --system sbot > $V/logs/sbot_name.log 2>&1 || { echo "name failed" >> $LOG; exit 1; }
echo "$(date +%m-%d_%H:%M:%S) s-bot rule side done" >> $LOG
set +u; source /home/leesg17/Github/MASCOT/software/ros2/install/local_setup.bash
for n in 1 2 3; do
  out=layouts/v3_test_${n}set.json;glog=$V/logs/gen_v3_test_${n}set.txt
  [ -s $out ] || $PY worlds.py --v2 --split test --sets $n --n 192 --offset 192 --procs 2 --out $out > $glog 2>&1
  grep -q "192/192 accepted" $glog || { echo "$(date +%m-%d_%H:%M:%S) world generation $n: not 192/192 accepted" >> $LOG; exit 1; }
done
sha256sum layouts/v3_test_*set.json > $V/v3_test_worlds.sha256
echo "$(date +%m-%d_%H:%M:%S) test worlds done" >> $LOG
touch $V/logs/prep_chain.done
