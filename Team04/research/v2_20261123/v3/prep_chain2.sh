#!/bin/bash
# v3 preparation, second part (V3_DESIGN_KO.md 4.3): after prep_chain.sh (s-bot one-set 1-3 m rules, v3 test worlds),
# the MASCOT one-set 1-3 m dev map is completed (radio1_rules.py dev: the 2326 rule rows of the stopped other-session run
# are in results/v3/radio1/dev_map_mascot.jsonl, reproduced 24/24 by radio1_repro.py; the rest is run), named, and the v3
# selections and dev rows of both systems are merged (test_v3.py merge). Low priority (nice 15). Log v3/logs/prep_chain2.log.
if [ -z "$V3Q_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryHigh=8G -p MemoryMax=10G --unit=mascot-v3prep2 env V3Q_SCOPE=1 nice -n 15 bash "$0" "$@"
fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
V=../v2_20261123/v3;LOG=$V/logs/prep_chain2.log
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B"
echo "$(date +%m-%d_%H:%M:%S) waiting for prep_chain.sh" >> $LOG
while systemctl --user is-active -q mascot-v3prep.scope; do sleep 60; done
[ -f $V/logs/prep_chain.done ] || { echo "prep_chain.sh ended without its done file" >> $LOG; exit 1; }
echo "$(date +%m-%d_%H:%M:%S) MASCOT dev" >> $LOG
$PY $V/radio1_rules.py dev --system mascot --procs 4 >> $V/logs/mascot_dev.log 2>&1 || { echo "dev failed" >> $LOG; exit 1; }
$PY $V/radio1_rules.py name --system mascot > $V/logs/mascot_name.log 2>&1 || { echo "name failed" >> $LOG; exit 1; }
for sy in mascot sbot; do $PY $V/test_v3.py merge --system $sy > $V/logs/merge_$sy.log 2>&1 || { echo "merge $sy failed" >> $LOG; exit 1; }; done
echo "$(date +%m-%d_%H:%M:%S) done" >> $LOG
touch $V/logs/prep_chain2.done
