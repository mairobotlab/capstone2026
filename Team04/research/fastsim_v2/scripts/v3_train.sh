#!/bin/bash
# v3 training of MASCOT (research/v2_20261123/v3/V3_DESIGN_KO.md 1): v2_train.sh with ONE change, the radio ranges of
# stage 2 and of the exploration / allocation records: every set count 1, 2, 3 m and unlimited (v2: one set unlimited
# only, two and three sets 1, 2, 3 m). Stage 1 (two sets, 1/2/3 m, 60 updates) is unchanged, so v2's stage-1 heads
# (runs/v2_comp1_s<r>/head_60.pt, code hash 3877d594934c = this code) are used as they are. Outputs v3_* / logs/v3.
# Workers (11-27 03:0x, compute only): stage 2 --procs 5 (v2: 4), exploration records --procs 3 (v2: 2), allocation
# records 2 as v2. Results do not depend on them: every job's seed is drawn in the parent and Pool.map / imap keep the
# order (head_train.py 264-265, explore_rpi.py 139-147, alloc_rpi.py 148-156); v2's records phase ran with 6 of 16 cores busy.
# Start: setsid nohup research/fastsim_v2/scripts/v3_train.sh > /dev/null 2>&1 &   (runs itself in a capped scope)
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
FAST_DIR=$(cd "$SCRIPT_DIR/.." && pwd)
if [ -z "$V3T_SCOPE" ] && [ "${USE_SYSTEMD_SCOPE:-0}" = "1" ] && command -v systemd-run >/dev/null 2>&1; then
  exec systemd-run --user --scope -p MemoryHigh=24G -p MemoryMax=28G --unit=mascot-v3train env V3T_SCOPE=1 nice -n 5 bash "$0" "$@"
fi
cd "$FAST_DIR" || exit 1
PY="${PYTHON:-python3} -B"
export FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES=""
L=logs/v3;mkdir -p $L results/v3/train
RA=1,2,3,inf
TR="layouts/v2_train_1set.json@$RA@1 layouts/v2_train_2set.json@$RA@2 layouts/v2_train_3set.json@$RA@2"
DEV="layouts/v2_dev_1set.json@$RA layouts/v2_dev_2set.json@$RA layouts/v2_dev_3set.json@$RA"
COMMON="--episodes 24 --branch 2 --k 4 --eval-every 10 --eval-layouts 24 --procs ${PROCS:-5} --arms P0,B0,S1,MIX,MIX2 --ens 5 --base hold"
D=$($PY -c "import head_train; print(head_train.code_hash())")
echo "code $D $(date)" > $L/train_code.txt;rm -rf runs/v3_rules*.lock

rules_turn() {   # the first replicate computes the dev monitor's rule runs; the others wait for the file (at most 6 h)
  if mkdir runs/$1.lock 2>/dev/null; then return 0; fi
  for n in $(seq 720); do [ -s runs/$1.json ] && return 0;sleep 30;done
  echo "waited 6 h for $1" > $L/train_wait.stop;return 1
}

replicate() {
  r=$1;C1=runs/v2_comp1_s$r/head_60.pt;C=runs/v3_comp_s$r/head_60.pt
  if [ ! -s $C1 ] && [ ! -s $C ]; then
    # Stage 1 from scratch (2 sets, radio 1/2/3 m, 60 updates) when v2 stage-1 head is not present
    $PY head_train.py --run v2_comp1_s$r --train layouts/v2_train_2set.json@1,2,3 --dev layouts/v2_dev_2set.json@1,2,3 \
      --updates 60 --seed $((r + 100)) $COMMON > $L/comp1_s$r.out 2>&1
  fi
  if [ ! -s $C ]; then
    rules_turn v3_rules2_$D || return 1
    $PY head_train.py --run v3_comp_s$r --init $C1 --train $TR --dev $DEV --updates 60 --seed $((r + 200)) $COMMON \
      --rules runs/v3_rules2_$D.json > $L/comp_s$r.out 2>&1
  fi
  [ -s $C ] || { echo "stage 2 failed" > $L/train_r$r.stop; return 1; }
  X=results/v3/train/x_r$r.npz;A=results/v3/train/a_r$r.npz
  [ -s $X ] || $PY explore_rpi.py collect --layer explore --tfeats --tower --base none --comp $C --train $TR --episodes 300 --per-ep 4 \
    --p-rec .35 --eps .1 --k 4 --procs 3 --seed $((10 + r)) --out $X > $L/x_collect_r$r.txt 2>&1 &
  [ -s $A ] || $PY alloc_rpi.py collect --comp $C --train $TR --episodes 400 --per-ep 4 --p-rec .5 --eps .1 --k 4 --procs 2 \
    --seed $((20 + r)) --out $A > $L/a_collect_r$r.txt 2>&1 &
  wait
  for f in 0 1 2; do
    [ -s runs/v3_explore_r${r}_f$f/explore.pt ] || $PY explore_rpi.py fit --records $X --out runs/v3_explore_r${r}_f$f/explore.pt --seed $f --epochs 60 > $L/x_fit_r${r}_f$f.txt 2>&1
    [ -s runs/v3_alloc_r${r}_f$f/alloc.pt ] || $PY explore_rpi.py fit --records $A --out runs/v3_alloc_r${r}_f$f/alloc.pt --seed $f --epochs 60 > $L/a_fit_r${r}_f$f.txt 2>&1
  done
  for f in 0 1 2; do [ -s runs/v3_explore_r${r}_f$f/explore.pt ] && [ -s runs/v3_alloc_r${r}_f$f/alloc.pt ] || { echo "fit failed" > $L/train_r$r.stop; return 1; }; done
  touch $L/train_r$r.done
}

for r in 0 1 2; do replicate $r & sleep 5; done
wait
touch $L/train.done
