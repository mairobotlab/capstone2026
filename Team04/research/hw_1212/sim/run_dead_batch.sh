#!/bin/bash
# The pre-registered fault-condition batch (README_KO.md, 2026-12-13): the real robots' dead sensors first (docking, then
# load/unload, then undock), then the same seeds without them. A step whose result file exists is skipped (restartable).
cd "$(dirname "$0")"
for s in dock dock_pair load_trials:load3 load_trials:load2 load_trials:unload3 load_trials:unload2 undock_hc; do
    n=${s#*:}; [ -s dead_$n.jsonl ] || MASCOT_DEAD=head:lidar,chest:imu ./run_trials.sh $s 0:16 3 dead_$n.jsonl false > dead_$n.log 2>&1
done
for s in load_trials:load3 load_trials:load2 load_trials:unload3 load_trials:unload2; do
    n=${s#*:}; [ -s base_$n.jsonl ] || ./run_trials.sh $s 0:16 3 base_$n.jsonl false > base_$n.log 2>&1
done
touch batch_done
