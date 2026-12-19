#!/bin/bash
# v3 MJ, MASCOT continuation (V2_LOG 42, 44, 46): mj_queue_v3c.sh with the GPU shared (gpu_free). The smoke queue ended early (12:36:57; a stopped 2-set trial
# still held the GPU), so mj_queue_v3.sh saw only the 1-set smoke and started the 1-set trials. This script:
#   1. waits until mj_queue_v3.sh has stopped its MASCOT part (mascot/runs/STOP, touched by hand, after the running trial),
#   2. removes STOP, runs the 2-set re-smoke (720006, after the bridge fix, PREREG 8) and the 3-set smoke (730006),
#   3. then the order of PREREG 3 for every set count whose smoke passed: video trials, then the analysis arms
#      (finished trials are skipped by run_trial.sh), the same GPU wait and the 12-03 12:00 stop rule.
#  Detached:  setsid nohup bash research/v2_20261123/v3/mj/mj_queue_v3d.sh > research/v2_20261123/v3/mj/queue_d.out 2>&1 < /dev/null &
H=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj; M=$H/mascot; MR=$M/runs
VID="bash $H/py1.sh /home/leesg17/miniconda3/envs/mascot/bin/python $H/mj_video.py"
STOP_AT=$(date -d '2026-12-03 12:00' +%s)
log() { echo "$(date '+%F %T') $*"; }
(cd $H/.. && grep PREREG_MJ_V3_KO.md PREREG_MJ_V3.sha256 | sha256sum -c --quiet) || { log "pre-registration changed: nothing started"; exit 1; }
gpu_free() {   # v3d (user 11-29 20:xx "진행해"): beside the user's own GPU jobs (vLLM): >= 2500 MiB free and none of
  # our MASCOT simulators (envs/mascot) still on the GPU (the 12:36 race), whatever else runs
  local free=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1) p
  for p in $(nvidia-smi --query-compute-apps=pid --format=csv,noheader); do
    readlink /proc/$p/exe 2>/dev/null | grep -q 'envs/mascot/' && return 1
  done
  [ "${free:-0}" -ge 2500 ]
}
run() {   # SETS SEED ARM [ENV...] -> 0 ran (or done before), 1 stop
  while :; do
    [ $(date +%s) -ge $STOP_AT ] && { log "stop rule (12-03 12:00): no more trials"; return 1; }
    [ -f $MR/STOP ] && { log "runs/STOP: no more trials"; return 1; }
    gpu_free && break; log "GPU in use: waiting 2 min"; sleep 120
  done
  [ -s $MR/${1}set_$2_$3/result.jsonl ] && return 0
  log "trial $1 set(s) $2 $3"; MJ_ANALYSIS=1 GPU=1 FORCE=1 bash $M/run_trial.sh $1 $2 $3
  log "end: $(tail -n 1 $MR/${1}set_$2_$3/monitor.txt | cut -c1-240)"
}
smoke_ok() { local r=$MR/${1}set_$((700006 + 10000 * $1))_L0/result.jsonl
  [ -s $r ] && head -n 1 $r | jq -e 'has("error") | not' > /dev/null && head -n 1 $r | jq -e '(.dangers // []) | length == 0' > /dev/null; }

# v3c (V2_LOG 44): the same as v3b from here on, in another order: per set count, its smoke and, if it passed, its video
# trial at once (2-set video ~3 h sooner; the 3-set smoke gates only 3-set runs). Then the analysis arms as before.
log "v3d: replaces mj_queue_v3c.sh (stopped by PID while it waited): the GPU shared with the user's jobs"
OK=""
for n in 1 2 3; do
  run $n $((700006 + 10000 * n)) L0 || break          # (done before: skipped; the running 2-set smoke: waits for the GPU)
  smoke_ok $n || { log "smoke $n set(s) did not pass: its measured trials not started"; continue; }
  OK="$OK $n"; log "smoke $n set(s) passed"
  seed=$(grep "video world ($n set" $M/fast_pred/mj_report.txt | sed 's/.*seed \([0-9]*\).*/\1/'); o=$MR/${n}set_${seed}_L0
  [ -s $o/result.jsonl ] && continue          # (1 set: run and drawn by mj_queue_v3.sh)
  run $n $seed L0 || break
  ( log "MASCOT video $n set(s): $o"
    $VID $o/state/state_$seed --events $o/trial --gl egl --title "MASCOT · $n sets · learned policy" \
      --out $H/out/mascot_${n}set.mp4 > $H/out/mascot_${n}set.log 2>&1; log "MASCOT video $n set(s) exit $? (out/mascot_${n}set.log)" ) &
done
log "smoke passed for set count(s):${OK:- none}"
for n in $OK; do
  for i in 0 1 2 3 4 5; do
    for a in L0 named H1split H1none; do run $n $((700000 + 10000 * n + i)) $a || break 3; done
  done
done
log "MASCOT queue over; waiting for the videos"; wait; log "all done"
