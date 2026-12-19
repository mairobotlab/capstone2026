#!/bin/bash
# v3 freeze before the single test (V3_DESIGN_KO.md 4): checks/freeze_v2.sh's list with the v3 files -> results/v3/{,sbot_}
# freeze.sha256 (paths relative to research/fastsim_v2, where test_v3.py runs; test_v3 run --split test checks it before
# it reads a test world). Usage: freeze_v3.sh mascot|sbot   (refuses to overwrite a list)
cd /home/leesg17/Github/MASCOT/research/fastsim_v2 || exit 1
sy=$1;[ "$sy" = mascot ] && P= || P=sbot_
[ "$sy" = mascot ] || [ "$sy" = sbot ] || { echo "usage: $0 mascot|sbot"; exit 1; }
F=results/v3/${P}freeze.sha256;[ -e $F ] && { echo "$F exists: not overwritten"; exit 1; }
V=../v2_20261123/v3
PR=$V/PREREG_V3.sha256;[ "$sy" = sbot ] && PR=$V/PREREG_V3_SBOT.sha256      # (each system's predictions fixed before its test)
[ -s $PR ] || { echo "the pre-registration is not fixed ($PR)"; exit 1; }
sha256sum -c --quiet $PR || { echo "a pre-registered file changed after it was fixed ($PR)"; exit 1; }
B0=../../software/ros2/src/mascot_mission/mascot_mission/compose.py      # (planned._b0: B0's own time estimates)
L="*.py diag/k1k2.py diag/k2v2.py systems/*.json $B0 results/v3/${P}k2_selected.json results/v3/${P}apart_selected.json
   results/v3/${P}named.json ../v2_20261123/checks/test_v2.py ../v2_20261123/checks/dev_map.py $V/test_v3.py $V/support.py $V/V3_DESIGN_KO.md $V/PREREG_V3_*_KO.md"
if [ "$sy" = mascot ]; then
  L="$L layouts/v3_test_1set.json layouts/v3_test_2set.json layouts/v3_test_3set.json runs/v3_comp_s*/head_60.pt
     runs/v3_explore_r*_f*/explore.pt runs/v3_alloc_r*_f*/alloc.pt"
else
  L="$L layouts/v3_test_1set.json layouts/v3_test_2set.json ../sbot_v2/*.py ../sbot_v2/systems/*.json
     ../sbot_v2/runs/v3_comp_s*/head_60.pt ../sbot_v2/runs/v3_explore_r*_f*/explore.pt ../sbot_v2/runs/v3_alloc_r*_f*/alloc.pt"
fi
n=$(ls $L 2>/dev/null | wc -l);ck=$(ls $L 2>/dev/null | grep -c '\.pt$')
[ "$ck" -eq 21 ] || { echo "expected 21 checkpoints (3 heads + 18 fits), found $ck"; exit 1; }
sha256sum $L > $F && echo "$F: $n files ($ck checkpoints); list sha256 $(sha256sum $F | cut -c1-16)"
