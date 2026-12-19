#!/bin/bash
# usage: [MASCOT_DEAD=head:lidar,chest:imu] run_trials.sh <suite or module:suite> <seeds a:b> <workers> <out.jsonl> [hook_pot true|false]
source /home/leesg17/miniconda3/etc/profile.d/conda.sh && conda activate mascot
source /home/leesg17/Github/MASCOT/software/ros2/install/setup.bash
export MASCOT_HOOK_POT=${5:-false}
case $1 in *:*) S=mascot_skills.$1 ;; *) S=mascot_skills.trials:$1 ;; esac
exec ros2 run mascot_sim trials $S --seeds $2 --workers $3 --camera --stress nominal --stall 200000 --out $4
