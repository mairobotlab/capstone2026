#!/bin/bash
# All skill scenes, one after another (two seeds each, both at once). Log: runs/video_1215/skills/queue.log
V=/home/leesg17/Github/MASCOT/research/video_1215
Q=/home/leesg17/Github/MASCOT/runs/video_1215/skills/queue.log
for s in dock_join undock_ha undock_hc_a load_t1 load_t2 load_t3 load_second unload_2 unload_3 drive_h drive_c drive_a drive_2 drive_3 carry_2 carry_3; do
  echo "$(date '+%F %T') start $s" >> $Q
  bash $V/run_scene.sh $s 0,1 2
  echo "$(date '+%F %T') end $s: $(grep -c '"ok": true' /home/leesg17/Github/MASCOT/runs/video_1215/skills/$s/result.jsonl 2>/dev/null) ok" >> $Q
done
echo "$(date '+%F %T') all done" >> $Q
touch /home/leesg17/Github/MASCOT/runs/video_1215/skills/queue.done
