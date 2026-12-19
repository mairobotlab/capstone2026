#!/bin/bash
# v3 MJ smoke (after v3/logs/pipeline.done; lead 11-29: the GPU path, one trial at a time): the learned arm L0 on the
# SMOKE worlds only (710006, 720006, 730006; never the analysis worlds). First a probe of PROBE_S (default 720) s of each
# set count -- speed, processes, memory (OUT/monitor.txt), then the probe's scope stopped -- then the three smoke trials to
# their ends, one after the other. Detached:  setsid nohup bash smoke_queue.sh > logs/smoke_queue.out 2>&1 < /dev/null &
# Stop: touch runs/STOP (no next trial), systemctl --user stop <unit>.scope (the running one; units in logs/smoke_queue.out).
M=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj/mascot; export GPU=${GPU-1}
[ -f $M/../../logs/pipeline.done ] || { echo "no pipeline.done"; exit 1; }
gpu_free() {
  local used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits | head -1)
  local apps=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -v '^$')
  [ -z "$GPU" ] || { [ "${used:-99999}" -lt 2000 ] && [ -z "$apps" ]; }
}
for p in "1 710006" "2 720006" "3 730006"; do
  set -- $p; u=mascot-mj-probe-${1}s-$2; o=$M/runs/probe_${1}set_$2_L0
  [ -f $M/runs/STOP ] && exit 0
  [ -s $o/monitor.txt ] && grep -q 'probe stopped' $o/monitor.txt && continue
  gpu_free || { echo "$(date '+%F %T') GPU not free: stop"; nvidia-smi; exit 1; }
  echo "$(date '+%F %T') probe $u -> $o"
  UNIT=$u bash $M/run_trial.sh $1 $2 L0 $o & pid=$!
  sleep ${PROBE_S:-720}
  systemctl --user stop $u.scope; wait $pid
  echo "$(date '+%F %T') probe stopped after ${PROBE_S:-720} s" >> $o/monitor.txt; tail -n 3 $o/monitor.txt
done
for p in "1 710006" "2 720006" "3 730006"; do
  set -- $p
  [ -f $M/runs/STOP ] && exit 0
  gpu_free || { echo "$(date '+%F %T') GPU not free: stop"; nvidia-smi; exit 1; }
  echo "$(date '+%F %T') smoke mascot-mj-${1}s-$2-L0 -> $M/runs/${1}set_$2_L0"
  bash $M/run_trial.sh $1 $2 L0
  echo "$(date '+%F %T') end: $(tail -n 1 $M/runs/${1}set_$2_L0/monitor.txt | cut -c1-300)"
done
