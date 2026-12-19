#!/bin/bash
# v3 MJ measured runs, in the order of PREREG_MJ_V3_KO.md 3 (V2_LOG 41). Refuses unless the pre-registration is fixed.
#  s-bot: both CPU lanes (sbot/mj_analysis_v3.sh, 48 trials) at once; each of the two video trials drawn when its state log appears.
#  MASCOT (GPU, one trial at a time): after the smoke queue (mascot/after_pipeline.sh) ends, per set count whose smoke passed
#    (PREREG 8: result file, no error, no danger): the video trial (L0 on the picked world), drawn when it ends; then the
#    analysis arms world by world (L0 named H1split H1none; run_trial.sh skips the finished video trial).
#    No trial starts after 12-03 12:00 KST (stop rule) or once mascot/runs/STOP exists. Waits while the GPU is taken by others.
#  Detached:  setsid nohup bash research/v2_20261123/v3/mj/mj_queue_v3.sh > research/v2_20261123/v3/mj/queue.out 2>&1 < /dev/null &
H=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj; M=$H/mascot; S=$H/sbot; MR=$M/runs
VID="bash $H/py1.sh /home/leesg17/miniconda3/envs/mascot/bin/python $H/mj_video.py"
STOP_AT=$(date -d '2026-12-03 12:00' +%s)
log() { echo "$(date '+%F %T') $*"; }
(cd $H/.. && sha256sum -c --quiet PREREG_MJ_V3.sha256) || { log "pre-registration not fixed (or changed): nothing started"; exit 1; }
mkdir -p $H/out

# s-bot
bash $S/mj_analysis_v3.sh
for n in 1 2; do
  li=$(jq -r ".\"$n\".li" $S/runs/v3_fastpred/video_pick.json); X=$([ $((li % 2)) = 0 ] && echo A || echo B)
  f=$S/runs/v3_analysis/$X/v2mj_${n}set_w${li}_L0_rinf_s0
  ( until [ -f $f.json ]; do sleep 60; done; log "s-bot video $n set(s): $f"
    $VID $f --gl egl --title "s-bot · $n set$([ $n = 1 ] || echo s) · learned policy" --out $H/out/sbot_${n}set.mp4 \
      > $H/out/sbot_${n}set.log 2>&1; log "s-bot video $n set(s) exit $? (out/sbot_${n}set.log)" ) &
done

# MASCOT
gpu_free() {
  local used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits | head -1)
  local apps=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader | grep -v '^$')
  [ "${used:-99999}" -lt 2000 ] && [ -z "$apps" ]
}
run() {   # SETS SEED ARM -> 0 ran (or done before), 1 stop
  while :; do
    [ $(date +%s) -ge $STOP_AT ] && { log "stop rule (12-03 12:00): no more trials"; return 1; }
    [ -f $MR/STOP ] && { log "runs/STOP: no more trials"; return 1; }
    gpu_free && break; log "GPU in use by others: waiting 10 min"; sleep 600
  done
  [ -s $MR/${1}set_$2_$3/result.jsonl ] && return 0
  log "trial $1 set(s) $2 $3"; MJ_ANALYSIS=1 GPU=1 FORCE=1 bash $M/run_trial.sh $1 $2 $3
  log "end: $(tail -n 1 $MR/${1}set_$2_$3/monitor.txt | cut -c1-240)"
}
smoke_ok() { local r=$MR/${1}set_$((700006 + 10000 * $1))_L0/result.jsonl
  [ -s $r ] && head -n 1 $r | jq -e 'has("error") | not' > /dev/null && head -n 1 $r | jq -e '(.dangers // []) | length == 0' > /dev/null; }
until grep -q 'smoke queue ended' $M/logs/after_pipeline.out; do sleep 60; done
OK=""; for n in 1 2 3; do smoke_ok $n && OK="$OK $n" || log "smoke $n set(s) did not pass: its measured trials not started"; done
log "smoke passed for set count(s):${OK:- none}"
for n in $OK; do
  seed=$(grep "video world ($n set" $M/fast_pred/mj_report.txt | sed 's/.*seed \([0-9]*\).*/\1/'); o=$MR/${n}set_${seed}_L0
  run $n $seed L0 || break
  ( log "MASCOT video $n set(s): $o"
    $VID $o/state/state_$seed --events $o/trial --gl egl --title "MASCOT · $n set$([ $n = 1 ] || echo s) · learned policy" \
      --out $H/out/mascot_${n}set.mp4 > $H/out/mascot_${n}set.log 2>&1; log "MASCOT video $n set(s) exit $? (out/mascot_${n}set.log)" ) &
done
for n in $OK; do
  for i in 0 1 2 3 4 5; do
    for a in L0 named H1split H1none; do run $n $((700000 + 10000 * n + i)) $a || break 3; done
  done
done
log "MASCOT queue over; waiting for the videos"; wait; log "all done"
