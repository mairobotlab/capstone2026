#!/bin/bash
# v3 s-bot MuJoCo predictions (V3_DESIGN_KO.md 4.5; NOTES_V3_KO.md): the analysis missions in the fast simulator
# (sbot_mjrun.py --fast): {1, 2 sets} x worlds x {L0 = v3 learned r0 with CarrySupport, the v3 selected rule (named),
# H1split, H1none}, radio unlimited, env seed 0, one python at a time -> OUT/rows.jsonl; then the video world per set count
# (V2_LOG 40: the lower median of the learned r0's fast-simulator times over the worlds) -> OUT/video_pick.json.
#   bash fast_pred_v3.sh                               the analysis worlds p9/worlds/v2mj_{1,2}set.json 0-5 -> runs/v3_fastpred
#   bash fast_pred_v3.sh layouts/v2_dev "0 1 2 3" OUT  other worlds (the dev equality check: NOTES_V3_KO.md 3)
# The analysis worlds only after the s-bot test (v3/logs/pipeline.done; process limit).
cd "$(dirname "$0")/../../../../fastsim_v2" || exit 1
export FASTSIM_SENSE=sbot FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1
PY="/home/leesg17/mascot_work/venv-learn/bin/python -B";S=../v2_20261123/v3/mj/sbot;R=$S/sbot_mjrun.py
W=${1:-p9/worlds/v2mj};LIS=${2:-0 1 2 3 4 5};O=${3:-$S/runs/v3_fastpred}
case $W in
  layouts/v2_dev) ;;
  *) [ -f ../v2_20261123/v3/logs/pipeline.done ] || { echo "refused: $W waits for v3/logs/pipeline.done";exit 1; } ;;
esac
[ -e $O/rows.jsonl ] && { echo "refused: $O/rows.jsonl exists";exit 1; }
mkdir -p $O
for n in 1 2; do
  for li in $LIS; do
    for arm in "--v3 0" "--arm named" "--arm H1split" "--arm H1none"; do
      $PY $R --world ${W}_${n}set.json --sets $n --li $li --radio inf --seed 0 $arm --fast --out $O || exit 1
    done
  done
done
$PY - $O <<'EOF'
import json, sys
R = [json.loads(L) for L in open(f'{sys.argv[1]}/rows.jsonl')]
pick = {}
for n in (1, 2):
    L0 = sorted((x['t'], x['li']) for x in R if x['sets'] == n and x['arm'] == 'L0')
    pick[n] = dict(li=L0[(len(L0) - 1) // 2][1], t=L0[(len(L0) - 1) // 2][0], world=next(x['world'] for x in R if x['sets'] == n), L0_t_li=L0)
json.dump(pick, open(f'{sys.argv[1]}/video_pick.json', 'w'), indent=1)
print('video world (lower median of L0 fast times):', {n: (p['li'], p['t']) for n, p in pick.items()})
EOF
