#!/bin/bash
# The real robots' videos of 2026-12-13 (IMG_8128-8130: iPhone 15 Pro, 3840x2160 at 59.94 fps, HDR HLG), each one
# continuous take holding several tests, split into one clip per scene: research/video_1215/out_real/NN_<scene>.mp4,
# 1920x1080 at 29.97 fps, tone-mapped to SDR (BT.709), sound kept. Left out: only stretches where no robot moves
# (IMG_8128 25.0-62.5 s and 81.5-85.0 s, IMG_8129 30.0-43.0 s and 102.0-109.0 s, IMG_8130 37.0-37.5 s: a lens switch).
# Modules told apart on the robots: C carries the Pi 5 (CanaKit case), H is the black chassis, A the grey one.
# Sources: runs/real_video_1215/zip*/IMG_*.MOV (the two Drive zips, unzipped). Usage: real_split.sh [NN ...] (all if none).
R=$(cd "$(dirname "$0")/../.." && pwd)
if [ -z "$IN_SCOPE" ]; then
  exec systemd-run --user --scope -p MemoryMax=8G --unit=mascot-realsplit-$$ env IN_SCOPE=1 "$0" "$@"
fi
OUT=$R/research/video_1215/out_real; mkdir -p "$OUT"
TM="fps=30000/1001,zscale=w=1920:h=1080:t=linear:npl=100,format=gbrpf32le,zscale=p=bt709,tonemap=tonemap=hable:desat=0,zscale=t=bt709:m=bt709:r=tv,format=yuv420p"
# NN  scene        source    start  end (s, in the source)   what it shows
while read -r nn scene src a b; do
  [ $# -gt 0 ] && [[ " $* " != *" $nn "* ]] && continue
  in=$(ls "$R"/runs/real_video_1215/zip*/"$src".MOV)
  nice ffmpeg -nostdin -hide_banner -loglevel error -y -ss "$a" -i "$in" -t "$(echo "$b - $a" | bc)" -map 0:v:0 -map 0:a:0 \
    -vf "$TM" -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p \
    -color_primaries bt709 -color_trc bt709 -colorspace bt709 -c:a aac -b:a 160k -movflags +faststart \
    "$OUT/${nn}_${scene}.mp4" && echo "$nn $scene: $(ffprobe -v error -show_entries format=duration -of csv=p=0 "$OUT/${nn}_${scene}.mp4") s"
done <<'EOF'
01 dock_h_a     IMG_8128  85.0 125.48
02 dock_hc_a_1  IMG_8128   0.0  25.0
03 dock_hc_a_2  IMG_8130   0.0  37.0
04 undock_ha    IMG_8129 109.0 118.05
05 undock_hca   IMG_8128  62.5  71.5
06 load_2       IMG_8129  13.0  30.0
07 load_3       IMG_8130  61.0 107.5
08 unload_2     IMG_8129  90.5 102.0
09 unload_3     IMG_8130 150.5 191.18
10 drive_c      IMG_8128  71.5  81.5
11 drive_2      IMG_8129   0.0  13.0
12 drive_3      IMG_8130  37.5  61.0
13 carry_2      IMG_8129  43.0  90.5
14 carry_3      IMG_8130 107.5 150.5
EOF
# 01 Docking two modules: H + A. After the split H drives over to A; they dock (~110 s) and drive off together.
# 02 Docking three modules: H-C + A (run 1). A drives up behind the docked H-C and docks (~22 s).
# 03 Docking three modules: H-C + A (run 2). A docks behind H-C (~13 s); ends on a close look at the three joints.
# 04 Undocking two modules: H-A into H + A. Parked next to C, the pair separates (~112 s).
# 05 Undocking all three: H-C-A into H, C and A. A backs off first (~65 s), then H and C part (~68 s).
# 06 Loading a box: two modules (H-A). H-A pushes the standing red box over (~17 s) and drives over it until it is aboard (~28 s).
# 07 Loading a box: three modules (H-C-A). A first push leaves the box standing and the train backs off (~64-77 s);
#    a close look at the front follows; the second push tips it (~95 s) and the train takes it aboard (~107 s).
# 08 Unloading a box: two modules (H-A). Next to the yellow figure the pair turns, the box comes out (~93-98 s), the pair leaves.
# 09 Unloading a box: three modules (H-C-A). By the yellow figure the train turns about, the box comes out (~172 s), it drives off and turns.
# 10 Driving: C alone. After the split C drives up to the pink box.
# 11 Driving: two docked modules (H-A). The pair turns and drives to the red box.
# 12 Driving: three docked modules (H-C-A). The train turns on the spot and drives to the red box.
# 13 Transport: two modules (H-A) carrying a box. Box aboard, the pair turns away from the wall and drives to the yellow figure.
# 14 Transport: three modules (H-C-A) carrying a box. Box aboard, the train turns about by the wall and drives to the yellow figure.
