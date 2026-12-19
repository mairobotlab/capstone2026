#!/bin/bash
# 12-13: the pull-test fix (whole-image search, sightings dropped after the pull): docking dead vs base side by side.
cd "$(dirname "$0")"
D=head:lidar,chest:imu
for s in dock dock_pair dock_join; do
    [ -s pf_dead_$s.jsonl ] || MASCOT_DEAD=$D ./run_trials.sh $s 0:16 2 pf_dead_$s.jsonl false > pf_dead_$s.log 2>&1 &
    [ -s pf_base_$s.jsonl ] || ./run_trials.sh $s 0:16 2 pf_base_$s.jsonl false > pf_base_$s.log 2>&1 &
    wait
done
[ -s pf_dead_undock_hc.jsonl ] || MASCOT_DEAD=$D ./run_trials.sh undock_hc 0:16 3 pf_dead_undock_hc.jsonl false > pf_dead_undock_hc.log 2>&1
touch pf_done
