#!/bin/bash
# v3 training of s-bot (research/v2_20261123/v3/V3_DESIGN_KO.md 1): v2_sbot_train.sh with ONE change, the radio ranges of
# stage 2 and of the exploration / allocation records: one and two sets (1 : 2, as v2; s-bot stays at one and two sets,
# V2_LOG 30), each 1, 2, 3 m and unlimited (v2: one set unlimited only).
# Stage 1 (two sets, 1/2/3 m) is unchanged: v2's stage-1 heads (sbot_v2/runs/v2_comp1_s<r>/head_60.pt, code digest e5710911
# = this code, checked at start) are used as they are. Outputs v3_* / logs/v3.
# Workers (compute only, results unchanged: seeds drawn in the parent, ordered maps): stage 2 5 (v2 4), exploration records 3 (v2 2).
# Start: setsid nohup research/sbot_v2/scripts/v3_sbot_train.sh > /dev/null 2>&1 &   (runs itself in a capped scope)
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
FAST_DIR=$(cd "$SCRIPT_DIR/../../fastsim_v2" && pwd)
if [ -z "$V3S_SCOPE" ] && [ "${USE_SYSTEMD_SCOPE:-0}" = "1" ] && command -v systemd-run >/dev/null 2>&1; then
  exec systemd-run --user --scope -p MemoryHigh=20G -p MemoryMax=24G --unit=mascot-v3sbot env V3S_SCOPE=1 nice -n 5 bash "$0" "$@"
fi
cd "$FAST_DIR" || exit 1
PY_BIN="${PYTHON:-python3}"
PY="$PY_BIN -B ../sbot_v2/sbot_run.py"
B=../sbot_v2;L=$B/logs/v3;R=../../sbot_v2/runs     # (head_train writes to fastsim_v2/runs/<--run>)
mkdir -p $L $B/runs $B/results/v3/train
export FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES=""
RA=1,2,3,inf
TR="layouts/v2_train_1set.json@$RA@1 layouts/v2_train_2set.json@$RA@2"
DEV="layouts/v2_dev_1set.json@$RA layouts/v2_dev_2set.json@$RA"
COMMON="--episodes 24 --branch 2 --k 4 --eval-every 10 --eval-layouts 24 --procs ${PROCS:-5} --arms P0,S1,MIX,D3,SDF --ens 5 --base hold"
# the rules' cache is named by a digest of s-bot's code and the fastsim modules it imports (sbot_run.hashes)
D=$($PY_BIN -B -c "import sys, json, hashlib; sys.path.insert(0, '../sbot_v2'); import sbot_run; print(hashlib.sha1(json.dumps(sbot_run.hashes()).encode()).hexdigest()[:8])")
echo "code digest $D $(date)" > $L/train_digest.txt;rm -rf $B/runs/v3_rules*.lock

rules_turn() {   # the first replicate at a stage computes the rules' runs; the others wait for the file (at most 6 h)
  if mkdir $B/runs/$1.lock 2>/dev/null; then return 0; fi
  for n in $(seq 720); do [ -s $B/runs/$1.json ] && return 0;sleep 30;done
  echo "waited 6 h for $1" > $L/train_wait.stop;return 1
}

replicate() {
  r=$1;C1=$B/runs/v2_comp1_s$r/head_60.pt;C=$B/runs/v3_comp_s$r/head_60.pt
  if [ ! -s $C1 ] && [ ! -s $C ]; then
    $PY head_train --run $R/v2_comp1_s$r --train layouts/v2_train_2set.json@1,2,3 --dev layouts/v2_dev_2set.json@1,2,3 \
      --updates 60 --seed $((r + 100)) $COMMON > $L/comp1_s$r.out 2>&1
  fi
  if [ ! -s $C ]; then
    rules_turn v3_rules2_$D || return 1
    $PY head_train --run $R/v3_comp_s$r --init $C1 --train $TR --dev $DEV --updates 60 --seed $((r + 200)) $COMMON \
      --rules $B/runs/v3_rules2_$D.json > $L/comp_s$r.out 2>&1
  fi
  [ -s $C ] || { echo "stage 2 failed" > $L/train_r$r.stop; return 1; }
  X=$B/results/v3/train/x_r$r.npz;A=$B/results/v3/train/a_r$r.npz
  [ -s $X ] || $PY explore_rpi collect --layer explore --tfeats --tower --base none --comp $C --train $TR --episodes 300 --per-ep 4 \
    --p-rec .35 --eps .1 --k 4 --procs 3 --seed $((10 + r)) --out $X > $L/x_collect_r$r.txt 2>&1 &
  [ -s $A ] || $PY alloc_rpi collect --comp $C --train $TR --episodes 400 --per-ep 4 --p-rec .5 --eps .1 --k 4 --procs 2 \
    --seed $((20 + r)) --out $A > $L/a_collect_r$r.txt 2>&1 &
  wait
  for f in 0 1 2; do
    [ -s $B/runs/v3_explore_r${r}_f$f/explore.pt ] || $PY explore_rpi fit --records $X --out $B/runs/v3_explore_r${r}_f$f/explore.pt --seed $f --epochs 60 > $L/x_fit_r${r}_f$f.txt 2>&1
    [ -s $B/runs/v3_alloc_r${r}_f$f/alloc.pt ] || $PY explore_rpi fit --records $A --out $B/runs/v3_alloc_r${r}_f$f/alloc.pt --seed $f --epochs 60 > $L/a_fit_r${r}_f$f.txt 2>&1
  done
  for f in 0 1 2; do [ -s $B/runs/v3_explore_r${r}_f$f/explore.pt ] && [ -s $B/runs/v3_alloc_r${r}_f$f/alloc.pt ] || { echo "fit failed" > $L/train_r$r.stop; return 1; }; done
  touch $L/train_r$r.done
}

for r in 0 1 2; do replicate $r & sleep 5; done
wait
touch $L/train.done
