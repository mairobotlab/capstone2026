# s-bot gripper timing measured from published videos

Date: 2026-11-19. Every number below comes from frame counts in video files saved in `sources/videos/` (git-ignored). Frame indices are decoded-frame indices (ffmpeg, passthrough, first frame = 0). The cropped frames of every measured event are in `sources/videos/events/<event>/` with the tracking tables (CSV) and the scripts that made them (`events/_scripts/`). Nothing here is taken from memory.

## Bottom line

1. **Gripper opening time: not measured.** No published video I could find shows the jaws of an s-bot opening at a resolution where the jaws can be seen. The two videos in which the jaws are resolved (a TV close-up and an EPFL close-up) show only closing. In the rescue videos, where real robots detach, the gripper is about 10 px wide and its jaws cannot be resolved.
2. **Disconnect-and-clear time, measured with an LED proxy, real-time video, 3 events, 2 videos.** From the moment the detaching robot changes its LEDs from red to blue (the visible sign of the detach decision in this controller) to the moment its body has moved 3 cm away: **12.7 s mean, range 9.0 to 16.9 s**. Almost all of this is waiting before the robot moves (8.4 to 15.3 s, mean 11.6 s). Once the robot moves, it covers the first 3 cm in 0.6 to 1.6 s (mean 1.1 s) and retreats at 3.6 to 4.3 cm/s. The waiting time is controller behaviour, not gripper mechanics.
3. **Gripper closing time, measured, 2 events, 2 videos of unknown time base.** Main jaw travel from the first frame of jaw motion to the frame where the jaws rest on the ring: **0.40 s in both close-ups (10 frames at 25 fps, ±2 frames)**. In one of them the jaws keep tightening slowly up to 1.08 s, and an up-and-down motion of the gripper follows before the LEDs switch.
4. **Robot stops in front of the ring until its LEDs signal the connection, 9 events, 4 videos.** 2.0 to 5.5 s depending on the definition of "stopped" (real-time rescue videos, 5 events, mean 2.8 s by the "settled" rule and 4.1 s by the "end of forward progress" rule), 3.6 and 3.7 s (hill video, ×2 corrected, 2 events), 2.9 and 3.3 s (the two close-ups, time base unknown). This interval contains the closing, the up-and-down motion and the connection check.
5. **Inference, not measurement.** In 2 of the 3 rescue detach events the turret of the detaching robot starts to rotate 0.22 s (event A) and 0.54 s (event B) after its LEDs change. A rotation of the turret is not possible while the gripper still clamps the other robot's ring and both bodies stay in place, so the jaws had released the ring within about 0.2 to 0.5 s of the LED change. This bounds the time to release, not the time to full aperture.

How this compares with the two model values given by the coordinator (ARGoS 2 s-bot interface: 1.75 s from gripped to fully open at 0.4 rad/s; Swarmbot3D IDSIA-21-03: 0.7 s at 1 rad/s): the video does not measure opening, so neither value is confirmed or refuted. What the video does show is a closing travel of about 0.4 s (if the close-ups are real time) and a release within about 0.2 to 0.5 s of the detach LED change (inferred). Both are shorter than 1.75 s. A 1.75 s full opening is still not excluded, because the jaws may release the ring long before they reach full aperture.

## (a) Event tables

Frame rate of every video below: 25 fps (ffprobe `r_frame_rate = avg_frame_rate = 25/1`, progressive H.264 or WMV3, 720×576). One frame = 0.04 s of video time.

### A. Disconnect and clear (rescue task, O'Grady et al., IridiaSupp2009-011)

Videos: `iridia2009-011_reconfiguration_h264.avi` (events A, B) and `iridia2009-011_deadlock_resolution_h264.avi` (event C). URLs in section (c). Real-time status: reconfiguration video **real time, verified** (see the method, section (b)3); deadlock video **real time, inferred** (same arena, camera and driving speed as the verified video).

Situation: a rescue s-bot that waits for help with red LEDs (state Wait For Help) detaches after a probabilistic time-out. The controller description says "A detached robot returns to state Random Walk and thus turns blue" (O'Grady et al., IRIDIA TR 2009-011, PDF p. 7). In the video the LED change happens in two steps: first the ring turns blue except two LEDs on the gripper side, which stay red ("LED 1"), later these two turn blue too ("LED 2").

| Quantity | A (reconfiguration) | B (reconfiguration) | C (deadlock) | Mean | Uncertainty |
|---|---|---|---|---|---|
| LED 1, red to blue (frame) | 5916 (mixed transition frame) | 10389 (mixed transition frame) | 6547 (mixed transition frame) | | ±1 frame |
| Turret starts to rotate (frame) | ≈5921.5 | ≈10402.5 | no rotation seen | | ±2 frames |
| LED 2, gripper-side LEDs turn blue (frame) | 6104 (transition) | 10589.5 | 6908 (transition) | | ±1 frame |
| Body displaced ≥1 cm, i.e. starts to move away (frame) | 6197 | 10599 | 6929 | | ±3 frames |
| Displaced ≥3 cm (frame) | 6222 | 10614 | 6969 | | ±3 frames |
| Displaced ≥6 cm (frame) | 6242 | 10635 | 6986 | | ±3 frames |
| **LED 1 to ≥3 cm ("detach and clear")** | 306 fr = **12.24 s** | 225 fr = **9.00 s** | 422 fr = **16.88 s** | **12.71 s** | ±0.16 s |
| LED 1 to ≥6 cm | 326 fr = 13.04 s | 246 fr = 9.84 s | 439 fr = 17.56 s | 13.48 s | ±0.16 s |
| LED 1 to start of motion (≥1 cm), waiting | 281 fr = 11.24 s | 210 fr = 8.40 s | 382 fr = 15.28 s | 11.64 s | ±0.16 s |
| LED 2 to ≥3 cm | 118 fr = 4.72 s | 24.5 fr = 0.98 s | 61 fr = 2.44 s | 2.71 s | ±0.16 s |
| Start of motion (≥1 cm) to ≥3 cm | 1.00 s | 0.60 s | 1.60 s | 1.07 s | ±0.24 s |
| Retreat speed between 3 and 12 cm | 3.81 cm/s | 3.63 cm/s | 4.33 cm/s | 3.92 cm/s | ±10 % (scale) |
| LED 1 to turret rotation (inferred release bound, see bottom line 5) | 5.5 fr = 0.22 s | 13.5 fr = 0.54 s | | | ±2 frames |

Clearance was defined by displacement, not by a visible gap, because the robots are seen from above at an angle and their rings overlap in the image while they are still centimetres apart. The scale is the main-body diameter of 116 mm (report 2, row A1) divided by the width of the robot's own blue LED ring in pixels (57, 63 and 67.5 px for A, B and C). How far a robot must back off before its jaws are free of the other ring is not known from any source, so the table gives 1, 3 and 6 cm. Event A shows a small sideways drift (about 1 cm) between frames 6178 and 6200 before the retreat, which is why its "start of motion" is less sharp.

### B. Gripper closing (jaws visible)

| Event | Video, local file | Time base | Jaw motion start | Main travel ends | Main closing | Further motion | LED signals connection |
|---|---|---|---|---|---|---|---|
| TV close-up | `iridia2008-016_quarks_and_co_h264.avi` (WDR "Quarks & Co" extract, side view) | **unknown** (TV programme, no statement) | frame 2817.5 (still 2814 to 2817, jaws move from 2818) | 2827.5 (upper jaw); lower jaw at rest from 2825 | 10 fr = **0.40 s** (±2 fr) | slow tightening until 2844.5 (27 fr = 1.08 s from start); gripper moves at 2866 to 2872 and back at 2881 to 2885 | yellow-green to red at 2885 (transition frame), 67.5 fr = 2.70 s after jaw motion start |
| EPFL close-up | `swarmbots_mov661_pulling_child.avi` ("Transport of a child by swarm-bots", side view, frames 1635 to 1913) | **unknown** (no statement on the page or in the video) | 1800.5 (forward approach ends at 1799 to 1800) | 1810.5 (upper jaw count reaches plateau) | 10 fr = **0.40 s** (±1.5 fr); 14 fr = 0.56 s with settling to 1814 | small gripper motions at 1826 to 1829, 1850 to 1853, 1863 to 1867 | yellow-green to red at 1883 (transition frame), 82.5 fr = 3.30 s after jaw motion start |

Jaw motion was measured as the number of red jaw pixels above and below the target ring (upper jaw count falls from 2230 to 1106 px, TV, and from 929 to 337 px, EPFL) and as the mean frame-to-frame grey-level change in the gripper region with LED pixels masked (`motion_track.csv`). The T-RO paper says "While closing, the gripper is slightly moved up and down several times to facilitate a tight connection" (Gross et al. 2006, p. 1122). The gripper motions after the main closing in both close-ups fit that description, but I cannot tell from the image whether each one is an elevation movement.

### C. Robot stops at the ring until its LEDs signal the connection

| Event | Video | Time base | "Stopped" frame | LED change | Interval | Rule |
|---|---|---|---|---|---|---|
| D0 | deadlock_resolution_h264 | real time (inferred) | 1744 / 1767 | blue to green, 1840.5 | 3.86 s / 2.94 s | end of forward progress / settled |
| R1 | reconfiguration_h264 | real time (verified) | 2810 / 2826 | 2904.5 | 3.78 s / 3.14 s | same |
| R2 | reconfiguration_h264 | real time (verified) | 7021 / 7069 | 7118.5 | 3.90 s / 1.98 s | same |
| R3 | reconfiguration_h264 | real time (verified) | 11640 / 11691 | 11776.5 | 5.46 s / 3.42 s | same |
| D2 | deadlock_resolution_h264 | real time (inferred) | 8625 / 8649 | 8711.5 | 3.46 s / 2.50 s | same |
| H1 | `iridia2008-016_sup3_6sbots_basic_hill.wmv` | "Speed: x2" on the title card | 993 (video frame) | green to red, 1039.5 | 46.5 video fr ×2 = 3.72 s | last frame moving > 0.5 px per video frame |
| H2 | same | ×2 | 1326 | 1370.5 | 44.5 video fr ×2 = 3.56 s | same |
| TV | quarks_and_co | unknown | 2813.5 | 2885 | 2.86 s | last frame of approach motion |
| EPFL | mov661 | unknown | 1799.5 | 1883 | 3.34 s | gripper disk stops advancing |

Rules: "end of forward progress" is the frame of maximum progress of the smoothed LED-ring centroid along the approach direction; "settled" is the first frame after which the smoothed centroid stays within 1 px of its final rest position. The rescue robots turn green (state Pull Towards Light) once the grip is detected, the hill and child-transport robots turn red (connected). The two rules bracket the true value; the spread (2.0 to 5.5 s) is larger than the frame uncertainty because the robots slow down gradually and jiggle in place.

## (b) Method

1. **Finding videos.** Wayback CDX index of `swarm-bots.org*` (2734 URLs, 126 movie links), the archived project pages that link them (55 pages), the IRIDIA supplement index `https://iridia.ulb.ac.be/supp/` and the supplement pages of the leads given, Christensen's archived home page, and two web searches for YouTube copies. Every file was checked with `file` and ffprobe before use. No downloaded program was run.
2. **Finding events.** Contact sheets with the decoded frame index burned in (`_scripts/sheet.sh`), then LED colour counts per frame (HSV thresholds, `ledtrack.py`), which locate every red/blue/green switch to one frame. Each candidate was then inspected frame by frame on zoomed crops, and the frames are kept in `events/`.
3. **Real-time check of the rescue video.** IridiaSupp2008-016 contains the same rescue trial as `reconfiguration_h264.avi` in a WMV version whose title card reads "Speed: x4" (`events/speed_check_sup10_x4/`). The same LED events occur in both: LED 1 of A to LED 1 of B is 4473 frames in the h264 video and 1118 frames in the ×4 video (ratio 4.001), and LED 1 to LED 2 is 188 vs 46 frames (4.09) for A and 200.5 vs 50 frames (4.01) for B. The h264 video therefore runs at real time, as far as the "x4" label is exact. The deadlock video has no labelled counterpart. It shows the same arena from the same camera, and the rescue robot drives at 0.76 to 1.14 px per frame there against 0.82 to 0.85 px per frame in the verified video in the same image bands, so a factor of 2 in time base is excluded, but this is an inference. The x2 version of the parallel-transport trial is not a clean ×2 copy (interval ratios 1.24 and 2.07), so it was not used.
4. **Departure.** Centroid of the detaching robot's blue LEDs, smoothed over 5 frames, displacement from its mean position during a rest window just before the departure, converted to cm with the ring-width scale (`departure.py`, `events/detach_*/departure.csv`).
5. **Turret rotation.** Position of the two gripper-side red LEDs on the detaching robot's ring, frame by frame (`led_rotation_crop.csv`, zoomed frames in the event folders). In A and B the pair moves around the ring by an estimated 30° to 90° over about 0.3 to 0.5 s, with motion blur, while the robot body and the gripped robot stay in place. Two clamped rings at fixed centres cannot turn, so I infer the jaws were no longer clamping when the rotation started. This assumes the LED change marks the command to detach and the moving LEDs are a physical rotation, not a software pattern.
6. **Closing.** Red jaw pixels in fixed boxes above and below the target ring (`jaws.py`, `jaws661.py`) and LED-masked frame differences (`motion.py`).

## (c) Videos used, with frame rates

| Local file (`sources/videos/`) | URL | ffprobe | Speed statement | Used for |
|---|---|---|---|---|
| iridia2009-011_reconfiguration_h264.avi | https://iridia.ulb.ac.be/supp/IridiaSupp2009-011/movies/reconfiguration_h264.avi (redirects to permalink.ulb.be and mycloud.ulb.be) | 720×576, 25 fps, 592.96 s | none; real time by comparison with the ×4 version | detach A, B; grip R1 to R3 |
| iridia2009-011_deadlock_resolution_h264.avi | https://iridia.ulb.ac.be/supp/IridiaSupp2009-011/movies/deadlock_resolution_h264.avi | 720×576, 25 fps, 445.56 s | none; real time inferred | detach C; grip D0, D2 |
| iridia2008-016_sup10_2sbots_rescue_reconfiguration.wmv | https://iridia.ulb.ac.be/supp/IridiaSupp2008-016/movies/sup10_2sbots_rescue_1_large_broken_swarmbot_reconfiguration.wmv | 720×576, 25 fps, 145.36 s | "Speed: x4" (title card) | time-base check |
| iridia2008-016_sup3_6sbots_basic_hill.wmv | https://iridia.ulb.ac.be/supp/IridiaSupp2008-016/movies/sup3_6sbots_basic_self_assembly_response_difficult_hill.wmv | 720×576, 25 fps, 72.17 s | "Speed: x2" (title card) | grip H1, H2 |
| iridia2008-016_quarks_and_co_h264.avi | https://iridia.ulb.ac.be/supp/IridiaSupp2008-016/movies/quarks_and_co_adaptive_self_assembly_h264.avi | 720×576, 25 fps, 149.16 s | none (TV extract) | closing, TV |
| swarmbots_mov661_pulling_child.avi | https://web.archive.org/web/20100628003027id_/http://www.swarm-bots.org/dllink.php?id=661&type=movies | 720×576, 25 fps, 183.84 s | none | closing, EPFL |

Inspected (contact sheets, and LED tracking where useful), no usable event: the other three IridiaSupp2009-011 rescue videos (parallel_execution, overcoming_individual_limitations, efficient_resource_allocation: the end-of-transport detaches happen at the far end of the arena, robots about 20 px wide, and the rescuers do not drive away before the clips end); IridiaSupp2008-016 sup0, sup1, sup2, sup4, sup7, sup8, sup9 (hill and hole crossing, ×2 and ×4; the swarm-bots do not disconnect before the clips end, sup4 ends with all LEDs switched off); IridiaSupp2010-002 bridge_hole (640×480, 25 fps, no speed statement, robots about 40 px wide; frames 2300 to 2659 show LED signalling between a pair, the disconnection after the bridge was not located); IridiaSupp2008-012 `sync_and_fd_iros2008.mp4` (synchronisation and fault detection, no connect/disconnect cycles); IridiaSupp2008-004 star-line-square (23.976 fps, "speeded up 8x", robots about 20 px wide); IridiaSupp2007-009 lines-of-3 and minisquare (captioned "x25", one frame = 1 s); swarm-bots.org movies 285 (EPFL gap crossing, 24 fps: the clip ends while the two s-bots are still connected), 288, 662, 736 to 738; two s-bot disassembly clips from Christensen's archived page.

Downloaded but not inspected (possible further leads for closing or stop-to-LED events, not for opening): IridiaSupp2010-002 bridge.mp4 and hole.mp4, swarm-bots.org movies 172, 584 to 586, 588, 589 (self-assembly and transport, 784×576, nominal 16.67 fps with variable frame timing) and 743. All 38 files and their URLs are listed in `sources/videos/urls.tsv`.

## (d) What could not be measured, and URLs that gave nothing

- **Jaw opening, all events.** Not visible in any video found. The two jaw-resolving close-ups show closing only. In the real-time rescue videos the gripper is about 10 px across.
- **Christensen's connect/wait 10 s/disconnect cycles** (fault-detection thesis). Not found as video. IridiaSupp2008-012 has only an overview video without these cycles (its second video, `fireflyfaulttolerance.mp4`, is described on the page as synchronisation experiments and was not downloaded). The AAAI-07 video on his archived page (`http://iridia.ulb.ac.be/~alyhne/aaai-07/vids/aaai07-morphogensis-iridia-h264.avi`): the live URL redirects to a GitLab sign-in, the Wayback copy returns 404.
- `http://iridia.ulb.ac.be/supp/IridiaSupp2008-015` (Nouyan TEVC 2009): live 404; the IRIDIA index lists it only inside an HTML comment, "Reserved to Shervin Nouyan ... Content coming soon". Wayback holds only redirects.
- `http://swarm-bots.org/selfassembly/`: live 404; Wayback holds only three 301 redirects (2022), no content.
- `http://iridia.ulb.ac.be/~rgross/...`: no Wayback captures.
- EPFL gap passing with disconnection: the archived clip (movie 285) ends before the two s-bots disconnect.
- YouTube or Vimeo copies: two web searches found none.
- The real-time status of the two close-ups (TV and EPFL). Their stop-to-LED intervals (2.9 and 3.3 s) lie inside the range seen in the real-time rescue videos (2.0 to 5.5 s), which is weak support for real time, because the controllers differ.

## (e) What is inferred, kept apart

- That the LED 1 change marks the detach decision (from the controller description, not from a log).
- The release bound of 0.22 s and 0.54 s after LED 1 (bottom line 5).
- That the deadlock video runs at real time.
- That the waiting of 8.4 to 15.3 s before the robot moves comes from the controller (for example a delay or a check), not from the gripper. The cause is not visible.

## (f) Event folders (`sources/videos/events/`)

Each folder holds cropped PNG frames named `f<frame>.png` (decoded frame index of the source video; every 5th frame plus every frame around the measured instants, or every frame for the close-ups) and the tracking tables used above.

| Folder | Event |
|---|---|
| `detach_A_reconfiguration_f5917`, `detach_B_reconfiguration_f10389`, `detach_C_deadlock_f6547` | detach events A, B, C (`led_track.csv`, `departure.csv`, `led_rotation_crop.csv`) |
| `close_TV_quarks_f2818` | TV close-up, closing (`jaw_track.csv`, `motion_track.csv`, `led_switch.csv`) |
| `close_child_mov661_f1800` | EPFL close-up, closing (`jaw_track.csv`, `motion_track.csv`, `led_switch.csv`) |
| `grip_D0_deadlock_f1841`, `grip_R1_reconfiguration_f2905`, `grip_R2_reconfiguration_f7119`, `grip_R3_reconfiguration_f11777`, `grip_D2_deadlock_f8712` | stop-to-LED events in the rescue videos (`led_track.csv`) |
| `grip_H1_hill6_x2_f1040`, `grip_H2_hill6_x2_f1371` | stop-to-LED events in the ×2 hill video (`blob_track.csv`, title card with "Speed: x2") |
| `speed_check_sup10_x4` | the ×4 copy of the reconfiguration trial: title card, frames at the LED events, LED tracks |
| `_scripts` | the analysis scripts (Python 3 with OpenCV and NumPy, ffmpeg 4.4) |
