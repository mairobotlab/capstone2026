# Printing

**현재 먼저 사용할 파일 — 2026-11-07 (R4):** [14개 맞춤 시험 한 판 3MF](assembly-trials-r4/MASCOT_R4_TRIALS_220mm.3mf), [STL ZIP](assembly-trials-r4/MASCOT_R4_TRIALS.zip), [시험 방법과 보고 양식](assembly-trials-r4/README.md). 그다음 [R4 출력판 6장](r4-plates/)(현재 CAD 값, 시험 결과로 갱신). 출력판 6장에는 큰 부품 24개만 있고, 와셔(04)·키퍼 링(14)·축 튜브(13)는 시험팩에만 있어 로봇에 그대로 씁니다. R4는 좁은 틈에 너트를 밀어 넣는 곳이 없고 (모터 캡 볼트는 바닥 아래에서, 기둥은 지붕에 매달림, M2.5 너트는 지붕 아랫면 압입), 서보는 LEGO 핀, 게이트는 판+힌지입니다. [R4 부품·검증·조립 순서·살 것](../cad/prototypes/easy-assembly-r4/README.md). R3 시험팩과 아래 7개 팩은 R4로 대체되었습니다.

**화물 상자·랜드마크 (2026-11-07):** [색상별 4판](lightweight-scene-props/README.md): 빨강 1단 상자 2개, 노랑 2단, 파랑 3단(세 조각), 초록 랜드마크 탑. 색이 달라 시험팩·로봇 부품과 따로 뽑고, 시험팩 결과와 상관없습니다. 가장 높은 조각 120 mm.

이전 7개 팩: [최신 모터·기둥 시험품 7개 ZIP](easy-assembly-trials/MASCOT_EASY_ASSEMBLY_TRIALS_7.zip), [한 판 3MF](easy-assembly-trials/MASCOT_EASY_ASSEMBLY_TRIALS_7_220mm.3mf), [시험 순서](easy-assembly-trials/README.md). 새 받침은 실제 너트 슬롯 입구와 로더 경로를 포함합니다. 기둥은 수나사 아래 방향입니다. 이 팩은 무전원 맞춤 시험용이며 최종 로봇 출력 승인본이 아닙니다.

**이전 기록(R4로 대체) — R2 검토 후보:** [R2 22개 CAD/STL](../cad/prototypes/easy-assembly-r2/README.md), [조립도와 순서](easy-assembly/README.md), [남은 체결품·동봉 서보 장착부품 확인](../parts/Assembly-Next-Actions-KO.md). R2는 H/C 후크 축에 보유 M3×10 소켓머리 2개를 쓰도록 좌면을 수정했습니다. 새 상판과 새 하판은 짝으로 사용하며, 일체형 게이트의 서포트·실물 맞춤/구동 검증은 아직 남아 있습니다.

[R2 전체 CAD 검토 ZIP](MASCOT_EASY_ASSEMBLY_R2_REVIEW.zip)은 22개 STL·STEP·검증 기록을 묶은 파일입니다. [파일·해시 기록](../current-assembly-review.json)에서 시험팩과 R2를 구분합니다.

[이전 24개 출력 패키지 ZIP](MASCOT_arrival_fit_latest.zip)은 보관본입니다. 파일명에 `latest`가 있지만 위의 22개 개선안이나 최신 7개 시험품을 포함하지 않습니다. [이전 패키지 추적 기록](../latest-arrival-fit-package.json). 그 ZIP의 기둥 시험품과 현재 시험품을 혼용하지 마세요. [경량 화물·랜드마크](../cad/prototypes/lightweight-scene-props/README.md)는 별도 후보로 유지합니다.

**Earlier arrival-fit context:** [combined candidate and changes](../cad/prototypes/arrival-fit-candidate/README.md), [24-part candidate layouts](arrival-fit-candidate/README.md), [camera-tape 24-part layouts](arrival-fit-tape-camera/README.md), and [superseded six-part trials](arrival-fit-trials/README.md). The seven-part trials above were for the old stud-down column design (superseded by R4). The modified motor mount uses a new printed can clamp in place of the bundled white bracket. C1 sensor attachment uses candidate M2.5×6 screws; purchased M2.5×12 screws are unsuitable for those sensor holes. These files do not qualify the baseline plates below.

Earlier baseline samples: [three column-interface coupons](fit-coupons/README.md) preserve the original geometry; they are not the current stud-down tests or final parts. [Material selection notes](../parts/research/20261106/print-material-evidence.md) provisionally favour unfilled PETG for first trials, conditional on verified printer support.

Two plates per robot for a **220 × 220 mm** bed, 6 plates and 24 parts in total (R36J). The parts are already placed and oriented in the 3MF files. The 3MF files are **not sliced**: open one in your slicer, choose the verified printer and material profile after fit qualification, then slice. These baseline plates are currently on hold for the arrival-fit revision. Each part keeps 5 mm from the plate edge; the longest part (upper base, 206 mm) needs the full 220 mm. The tallest part is 63 mm (the rails, on their side).

| Plate | Parts |
|---|---|
| [`MASCOT_HEAD_1_220mm.3mf`](MASCOT_HEAD_1_220mm.3mf) | HEAD 1/2: upper base, gate flap, gate hinge, direct hook, 2 motor caps |
| [`MASCOT_HEAD_2_220mm.3mf`](MASCOT_HEAD_2_220mm.3mf) | HEAD 2/2: lower L/R, lidar top plate |
| [`MASCOT_CHEST_1_220mm.3mf`](MASCOT_CHEST_1_220mm.3mf) | CHEST 1/2: upper base, direct hook, 2 motor caps |
| [`MASCOT_CHEST_2_220mm.3mf`](MASCOT_CHEST_2_220mm.3mf) | CHEST 2/2: lower L/R, lidar top plate |
| [`MASCOT_ABDOMEN_1_220mm.3mf`](MASCOT_ABDOMEN_1_220mm.3mf) | ABDOMEN 1/2: upper base, gate flap, gate hinge, 2 motor caps |
| [`MASCOT_ABDOMEN_2_220mm.3mf`](MASCOT_ABDOMEN_2_220mm.3mf) | ABDOMEN 2/2: lower L/R, lidar top plate |

**Supports: only where marked.** Leave automatic supports off and paint supports (slicer "support painting" / "support blocker/enforcer") on these faces only; everything else prints without them. `source/check_supports.py` checks this layer by layer (45° rule, bridges up to 20 mm) and `Print-Preview.html` shows the faces in red.

| Part | Support needed | Where |
|---|---:|---|
| HEAD_lower_L | 3,376 mm² | funnel slopes, motor-block face beside the axle (510), gate-servo bracket pockets (2 × 340), rear rod-block underside (340), round the hook (425) |
| HEAD_lower_R | 2,303 mm² | funnel slopes, motor-block face (510), rear rod-block underside (345) |
| HEAD_gate_hinge | 304 mm² | under the tube, the journals, the collars, the horn disc and the stop arm |
| HEAD_upper_base | 84 mm² | camera-plate bottom edge (a 25 mm bridge between the camera posts) and small pocket edges |
| CHEST_lower_L | 2,146 mm² | front docking-block underside (600 + 125), motor-block face (510), rear rod-block underside (340), round the hook (410) |
| CHEST_lower_R | 1,612 mm² | front docking-block underside (600), motor-block face (510), rear rod-block underside (345) |
| CHEST_upper_base | 87 mm² | camera-plate bottom edge and small pocket edges |
| ABDOMEN_lower_L | 1,952 mm² | front docking-block underside (600 + 125), motor-block face (510), gate-servo bracket pockets (2 × 325) |
| ABDOMEN_lower_R | 1,195 mm² | front docking-block underside (600), motor-block face (510) |
| ABDOMEN_gate_hinge | 294 mm² | under the tube, the journals, the collars and the horn disc |
| ABDOMEN_upper_base | 83 mm² | camera-plate bottom edge and small pocket edges |
| Everything else (13 parts: flaps, motor caps, lidar plates, hooks) | 0 | |

In total 13,436 mm² need support, against 58,833 mm² for the R36D plates (same check). The rocker skids under the rails (two per rail since R36G) need none: their inner face rises at 45° from the base plate. The R36H docking-entry collar stands on the passage wall and props the front 7 mm of the docking block, so it removed about 1,700 mm² of support.

The check was corrected on 2026-09-27: faces at odd whole-mm heights sat exactly on voxel centres, and a 1e-7 mm export difference decided which layer they fell in. Wide ceilings such as the docking-block underside were then sometimes missed, so earlier totals were too low (8,263 mm² reported for R36F/R36G, 15,137 mm² with the corrected check).

- Upper bases print flat on the roof underside; flaps flat; hinges on the spine's bottom face; rails on their passage wall; lidar top plates (0.82° wedges since R36I) on their flat underside. Since R36J the upper bases carry the Pi and lidar-plate bosses on top, so the Pi and the lidar plate need no spacers or standoffs.
- Each gate is a flap and a hinge: join them with four M3×8 countersunk screws (from the flap's outer face) and M3 thin nuts (in the hinge's hex pockets).
- Parts are at least 8 mm apart and 5 mm from the plate edge. No printer profile is assumed.
- Baseline calculation: PLA with 60 % effective infill. This is not the selected material or slicing profile for the arrival-fit revision. Printer identification, material selection and test prints are pending.
- Individual STLs for each part are in [`../cad/stl`](../cad/stl).

[`Print-Preview.html`](Print-Preview.html) shows each plate in a browser, layer by layer: plate contact, overhangs that need support, and a per-part table.

[`Assembly-Guide.html`](Assembly-Guide.html) shows how the printed parts go together, step by step in 3D for each robot: the order, the parts and fasteners of each step (with the plate each printed part is on), and the path each part comes in along. Every path is checked on the CAD solids: the part is moved back along it and must not overlap a part already in place. The few that only fit with zero clearance, a sub-0.2 mm graze or a tilt are marked on the page. Since R36F every part goes in, including the ABDOMEN gate cross bolts (now fitted from behind the robot).

## Docking tags

Print the two AprilTag36h11 markers in [`markers/`](markers/) at **100 % scale**: 11.25 mm square, 9 mm black code.
- `HEAD-inset-AprilTag36h11-ID10-11p25mm.svg` goes on the HEAD.
- `CHEST-…-ID20-…svg` goes on the CHEST.

Stick each one on the rear inset face, centred at module-local (66.05, 34, 74.5) mm (`markers/marker-manifest.json`). The follower's camera uses them for docking. ABDOMEN has no tag.

## Files

| Path | What |
|---|---|
| `layout/layout-checks.json` | For each part: placement, rotation, bounds, STL hash, and mesh checks after reading the 3MF back |
| `layout/preliminary-fit.json` | Which parts go on which plate, and where |
| `layout/*-layout.png` | Top view of each plate |
| `source/check_plate_fit.py` | Packs each robot's parts onto as few plates as possible. The bed size is `BED` at the top (220 mm) |
| `source/build_layouts.py` | Writes the 3MF files, the PNGs and `layout-checks.json` from `cad/stl` |
| `source/check_supports.py` | Layer-by-layer support check of the plates; writes `layout/support-check.json` |
| `source/build_preview.py` | Refreshes `Print-Preview.html` from the 3MF files and the support check |
| `source/build_assembly.py`, `source/assembly_template.html` | Builds `Assembly-Guide.html`: the assembly order, each part's checked insertion path and the meshes (needs `cad/cache`, about 10 min) |

To rebuild, from the repository root:

```bash
python hardware/print/source/check_plate_fit.py
python hardware/print/source/build_layouts.py
python hardware/print/source/check_supports.py     # about 10 min
python hardware/print/source/build_preview.py
python hardware/print/source/build_assembly.py     # assembly guide, about 10 min
```

## Bundled motor/servo accessories (2026-09-27)

See [accessory review](../parts/Included-Accessories-KO.md) before printing. Servo kit wheels, centre screws and clamps are bought parts, not extra prints. The motor package photo shows a bracket that may replace each printed cap, but its mounting dimensions are not published. **Keep the six motor caps in the current 24-part set until a revised mount is qualified.** The two clamp types and assumed wheel thickness also remain supplier-fit checks.
