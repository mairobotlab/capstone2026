#!/bin/bash
# 12-13 after the batch: (1) the train fix (no_imu) on train3 and load3 with CHEST's IMU dead, before (MASCOT_NO_IMU= :
# the agents not told) and after; (2) docking with and without the dead sensors side by side (the same CPU load).
cd "$(dirname "$0")"
D=head:lidar,chest:imu
[ -s fix_train3_before.jsonl ] || MASCOT_DEAD=$D MASCOT_NO_IMU= ./run_trials.sh train_trials:train3 0:16 3 fix_train3_before.jsonl false > fix_train3_before.log 2>&1
[ -s fix_train3_after.jsonl ] || MASCOT_DEAD=$D ./run_trials.sh train_trials:train3 0:16 3 fix_train3_after.jsonl false > fix_train3_after.log 2>&1
[ -s fix_load3_after.jsonl ] || MASCOT_DEAD=$D ./run_trials.sh load_trials:load3 0:16 3 fix_load3_after.jsonl false > fix_load3_after.log 2>&1
for s in dock_pair dock; do
    [ -s ab_dead_$s.jsonl ] || MASCOT_DEAD=$D ./run_trials.sh $s 0:16 2 ab_dead_$s.jsonl false > ab_dead_$s.log 2>&1 &
    [ -s ab_base_$s.jsonl ] || ./run_trials.sh $s 0:16 2 ab_base_$s.jsonl false > ab_base_$s.log 2>&1 &
    wait
done
touch fix_done
