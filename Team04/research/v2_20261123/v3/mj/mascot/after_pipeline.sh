#!/bin/bash
# v3 MJ: once v3/logs/pipeline.done exists (the s-bot test over): the fast simulator's predictions on the analysis worlds
# (fast_pred.sh mj 1: one python, about 3 min), then the MuJoCo smoke queue (smoke_queue.sh: GPU path, one trial at a time).
# Nothing starts if pipeline.stop appears instead.   setsid nohup bash after_pipeline.sh > logs/after_pipeline.out 2>&1 < /dev/null &
M=/home/leesg17/Github/MASCOT/research/v2_20261123/v3/mj/mascot; L=$M/../../logs
until [ -f $L/pipeline.done ]; do [ -f $L/pipeline.stop ] && { echo "$(date '+%F %T') pipeline.stop: nothing started"; exit 1; }; sleep 30; done
echo "$(date '+%F %T') pipeline.done; fast_pred mj"
bash $M/fast_pred.sh mj 1
echo "$(date '+%F %T') smoke queue"
bash $M/smoke_queue.sh
echo "$(date '+%F %T') smoke queue ended"
