#!/bin/bash
# v3 end-to-end (V3_DESIGN_KO.md 4): MASCOT training (running, scope mascot-v3train) -> gate (code unchanged) -> waits
# for the MASCOT predictions fixed (PREREG_V3.sha256, written by hand from the dev map), the v3 selections and the test
# worlds (prep_queue.sh) -> freeze -> the single MASCOT test (16 workers) -> report -> s-bot training
# -> gate -> waits for the s-bot predictions (PREREG_V3_SBOT.sha256) and selections
# -> freeze -> the single s-bot test (18 workers) -> report. Any failure stops here with logs/pipeline.stop (no retry).
# MuJoCo follows separately (design 4.7). Log v3/logs/pipeline.log.
if [ -z "$V3O_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryHigh=26G -p MemoryMax=30G --unit=mascot-v3pipe env V3O_SCOPE=1 nice -n 5 bash "$0" "$@"
fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
V=../v2_20261123/v3;LOG=$V/logs/pipeline.log;SB=../sbot_v2
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B"
say() { echo "$(date +%m-%d_%H:%M:%S) $*" >> $LOG; }
halt() { say "STOP: $*";echo "$*" > $V/logs/pipeline.stop;exit 1; }
need() { until eval "$1"; do [ -f $V/logs/prep_queue.stop ] && halt "prep queue stopped: $(cat $V/logs/prep_queue.stop)";sleep 120;done; }
train_wait() {  # $1 log dir, $2 scope
  until [ -f $1/train.done ]; do
    ls $1/*.stop > /dev/null 2>&1 && halt "training stopped: $(cat $1/*.stop)"
    systemctl --user is-active -q $2 || [ -f $1/train.done ] || halt "$2 ended without train.done"
    sleep 120
  done
}
say "pipeline start"
if [ ! -f $V/logs/p_mascot_test.done ]; then
  train_wait logs/v3 mascot-v3train.scope;say "MASCOT training done"
  [ "$($PY -c 'import head_train; print(head_train.code_hash())')" = 3877d594934c ] || halt "MASCOT code hash changed since training start"
  need "[ -s $V/PREREG_V3.sha256 ] && [ -f $V/logs/q_mascot_merge.done ] && [ -f $V/logs/q_worlds.done ]"
  [ -s results/v3/freeze.sha256 ] || bash $V/freeze_v3.sh mascot >> $LOG 2>&1 || halt "MASCOT freeze"
  say "MASCOT test start"
  V3_FINAL_TEST=1 $PY $V/test_v3.py run --system mascot --split test --procs 16 > $V/logs/test_mascot_run.log 2>&1 || halt "MASCOT test run"
  $PY $V/test_v3.py report --system mascot --split test --boot 10000 > $V/test_mascot_report.txt 2>&1 || halt "MASCOT report"
  touch $V/logs/p_mascot_test.done;say "MASCOT test done (v3/test_mascot_report.txt)"
fi
if [ ! -f $SB/logs/v3/train.done ]; then
  say "s-bot training start"
  bash $SB/scripts/v3_sbot_train.sh;sleep 30
fi
train_wait $SB/logs/v3 mascot-v3sbot.scope;say "s-bot training done"
D=$($PY -c "import sys, json, hashlib; sys.path.insert(0, '../sbot_v2'); import sbot_run; print(hashlib.sha1(json.dumps(sbot_run.hashes()).encode()).hexdigest()[:8])")
[ "$D" = e5710911 ] || halt "s-bot code digest changed since training start"
need "[ -s $V/PREREG_V3_SBOT.sha256 ] && [ -f $V/logs/q_sbot_merge.done ]"
[ -s results/v3/sbot_freeze.sha256 ] || bash $V/freeze_v3.sh sbot >> $LOG 2>&1 || halt "s-bot freeze"
say "s-bot test start"
V3_FINAL_TEST=1 $PY $V/test_v3.py run --system sbot --split test --procs 18 > $V/logs/test_sbot_run.log 2>&1 || halt "s-bot test run"
$PY $V/test_v3.py report --system sbot --split test --boot 10000 > $V/test_sbot_report.txt 2>&1 || halt "s-bot report"
say "s-bot test done (v3/test_sbot_report.txt)";touch $V/logs/pipeline.done
