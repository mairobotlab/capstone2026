#!/bin/bash
# v3 MJ, MASCOT in two lanes (user 11-30 02:1x "1번 진행해", V2_LOG 49): replaces mj_queue_v3d.sh (stopped by PID; its
# running 2-set video trial 720001 goes on in its own scope). Two trials at a time; what each trial measures is unchanged.
#   lane B at once: the 3-set smoke (730006); if it passes (PREREG 8), the 3-set video trial (730003) and its video.
#   lane A: waits for the 2-set video trial (720001) and draws its video.
#   then both lanes take the analysis arms from one list in the order of PREREG 3 (1, 2, 3 sets; world by world;
#   L0 named H1split H1none): finished trials skipped, a trial whose scope is still running waited for, 3-set arms only
#   once the 3-set smoke has passed.
# Before every trial: the stop rule (12-03 12:00: running trials finish), runs/STOP, >= 2500 MiB free on the GPU,
# >= 12 GiB RAM available (each trial's scope stays capped at 16 GB by run_trial.sh).
#  Detached:  setsid nohup bash research/v2_20261123/v3/mj/mj_queue_v3e.sh > research/v2_20261123/v3/mj/queue_e.out 2>&1 < /dev/null &
H=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj; M=$H/mascot; MR=$M/runs
VID="bash $H/py1.sh /home/leesg17/miniconda3/envs/mascot/bin/python $H/mj_video.py"
STOP_AT=$(date -d '2026-12-03 12:00' +%s)
ITEMS=$MR/v3e_items.txt; NEXT=$MR/v3e_next; LOCK=$MR/.v3e.lock
log() { echo "$(date '+%F %T') $*"; }
(cd $H/.. && grep PREREG_MJ_V3_KO.md PREREG_MJ_V3.sha256 | sha256sum -c --quiet) || { log "pre-registration changed: nothing started"; exit 1; }
for n in 1 2 3; do for i in 0 1 2 3 4 5; do for a in L0 named H1split H1none; do
  echo "$n $((700000 + 10000 * n + i)) $a"; done; done; done > $ITEMS
echo 0 > $NEXT; rm -f $MR/v3e_B_smoke_done

ready() {   # free GPU memory and RAM for one more trial
  local free=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
  local ram=$(awk '/MemAvailable/{print int($2 / 1048576)}' /proc/meminfo)
  [ "${free:-0}" -ge 2500 ] && [ "${ram:-0}" -ge 12 ]
}
running() { systemctl --user is-active --quiet mascot-mj-$1s-$2-$3.scope; }
run() {   # LANE SETS SEED ARM -> 0 ran (or done before), 1 stop
  local L=$1; shift
  while running $1 $2 $3; do sleep 60; done       # (started elsewhere: the 2-set video trial)
  [ -s $MR/${1}set_$2_$3/result.jsonl ] && return 0
  while :; do
    [ $(date +%s) -ge $STOP_AT ] && { log "$L: stop rule (12-03 12:00): no more trials"; return 1; }
    [ -f $MR/STOP ] && { log "$L: runs/STOP: no more trials"; return 1; }
    ready && break; log "$L: GPU memory or RAM short: waiting 2 min"; sleep 120
  done
  log "$L: trial $1 set(s) $2 $3"; MJ_ANALYSIS=1 GPU=1 FORCE=1 bash $M/run_trial.sh $1 $2 $3
  log "$L: end $1 set(s) $2 $3: $(tail -n 1 $MR/${1}set_$2_$3/monitor.txt | cut -c1-240)"
}
smoke_ok() { local r=$MR/${1}set_$((700006 + 10000 * $1))_L0/result.jsonl
  [ -s $r ] && head -n 1 $r | jq -e 'has("error") | not' > /dev/null && head -n 1 $r | jq -e '(.dangers // []) | length == 0' > /dev/null; }
video() {   # SETS SEED: draw the video trial's video (in the background)
  local o=$MR/${1}set_${2}_L0
  [ -s $o/result.jsonl ] || { log "MASCOT video $1 sets: no result in $o"; return; }
  ( log "MASCOT video $1 sets: $o"
    $VID $o/state/state_$2 --events $o/trial --gl egl --title "MASCOT · $1 sets · learned policy" \
      --out $H/out/mascot_${1}set.mp4 > $H/out/mascot_${1}set.log 2>&1; log "MASCOT video $1 sets exit $? (out/mascot_${1}set.log)" ) &
}
claim() {   # the next analysis arm of the list, or nothing
  ( flock 8; k=$(cat $NEXT); x=$(sed -n "$((k + 1))p" $ITEMS); [ -n "$x" ] && echo $((k + 1)) > $NEXT; echo "$x" ) 8> $LOCK
}
analysis() {   # LANE
  local x n s a
  while x=$(claim) && [ -n "$x" ]; do
    read n s a <<< "$x"
    if [ $n = 3 ]; then
      until [ -f $MR/v3e_B_smoke_done ]; do sleep 60; done   # (lane B touches it once the 3-set smoke has ended)
      smoke_ok 3 || { log "$1: 3-set smoke did not pass: $x not started"; continue; }
    fi
    run $1 $n $s $a || return
  done
  log "$1: list done"
}

log "v3e: two lanes (replaces mj_queue_v3d.sh, stopped by PID; the 2-set video trial 720001 runs on in its scope)"
smoke_ok 1 && smoke_ok 2 || { log "1- or 2-set smoke result missing or not passed: nothing started"; exit 1; }
seed2=$(grep "video world (2 set" $M/fast_pred/mj_report.txt | sed 's/.*seed \([0-9]*\).*/\1/')
seed3=$(grep "video world (3 set" $M/fast_pred/mj_report.txt | sed 's/.*seed \([0-9]*\).*/\1/')
( run B 3 730006 L0; touch $MR/v3e_B_smoke_done
  if smoke_ok 3; then log "B: smoke 3 set(s) passed"; run B 3 $seed3 L0 && video 3 $seed3
  else log "B: smoke 3 set(s) did not pass: its measured trials not started"; fi
  analysis B; wait ) &
( while running 2 $seed2 L0; do sleep 60; done; log "A: the 2-set video trial ended"; video 2 $seed2
  analysis A; wait ) &
wait; log "MASCOT queue over (both lanes)"
