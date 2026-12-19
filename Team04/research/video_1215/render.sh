#!/bin/bash
# Render scene videos one after another in a memory-capped scope: research/video_1215/render.sh SCENE [SCENE ...]
# Output research/video_1215/out/NN_<scene>.mp4; log runs/video_1215/render.log.
R=$(cd "$(dirname "$0")/../.." && pwd)
if [ -z "$IN_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryMax=8G --unit=mascot-render-$$ env IN_SCOPE=1 "$0" "$@"
fi
source ~/miniconda3/etc/profile.d/conda.sh 2>/dev/null || source ~/anaconda3/etc/profile.d/conda.sh
conda activate mascot
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa LP_NUM_THREADS=4
cd $R
for s in "$@"; do
  echo "$(date '+%F %T') render $s" >> runs/video_1215/render.log
  python research/video_1215/scene_video.py "$s" > runs/video_1215/render_$s.log 2>&1
  echo "$(date '+%F %T') done $s ($?): $(tail -1 runs/video_1215/render_$s.log)" >> runs/video_1215/render.log
done
