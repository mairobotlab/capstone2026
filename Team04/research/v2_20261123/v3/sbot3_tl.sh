#!/bin/bash
if [ -z "$V3L_SCOPE" ]; then exec systemd-run --user --scope -p MemoryMax=6G --unit=mascot-v3sbot3tl env V3L_SCOPE=1 nice -n 10 bash "$0" "$@"; fi
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
/home/leesg17/mascot_work/venv-learn/bin/python -B ../v2_20261123/v3/time_limit_sbot3.py 3 > ../v2_20261123/v3/logs/time_limit_sbot3.log 2>&1
echo "exit $?" >> ../v2_20261123/v3/logs/time_limit_sbot3.log
