# MASCOT bill of materials (R36J baseline; accessory review 2026-09-27)

> **R4 (2026-11-07):** fasteners, small parts and the current buy list follow [the R4 README](../cad/prototypes/easy-assembly-r4/README.md) (사야 할 것). The fastener tables below are the R36J baseline: R4 needs, for example, 48 regular M3 nuts, M3×8 socket ×18 and no thin nuts, washers, steel sleeves or M4 hardware.

Everything to buy for **three robots** (HEAD, CHEST, ABDOMEN). Printed parts are listed in [../print](../print/README.md).
The same list with per-robot quantities and links is in [BOM.csv](BOM.csv), which you can open in a spreadsheet.

- Fastener quantities are counted from the CAD part index (`cad/model-index.json`), so they match the model exactly. Buy a few spares.
- Prices are DeviceMart listings from 2026-09-22/23 (KRW, VAT included, shipping excluded). An empty price means it was not confirmed.
- Priced items alone total **730,808 KRW**, including six motors at the 2026-09-27 Eleparts VAT-inclusive price. Other listed prices retain their 2026-09-22/23 dates. Pi 4, unpriced parts, fasteners, wiring and the charger are excluded. This is not a complete order total.
- [Included accessories and assembly changes (Korean)](Included-Accessories-KO.md): kit wheels/screws/leads are not extra purchases. Motor brackets are a possible six-print reduction, not yet dimensionally qualified.

## Electronics, drive and power

| Item | HEAD | CHEST | ABDOMEN | Total | Unit price (KRW) | Notes |
|---|---:|---:|---:|---:|---:|---|
| Raspberry Pi 4 Model B | 1 | 1 | 1 | 3 | – | RAM size is not constrained by the design |
| [SLAMTEC RPLIDAR C1](https://www.devicemart.co.kr/goods/view?no=15274068) | 1 | 1 | 1 | 3 | 99,000 | Keep the factory USB adapter; it sits on the −y side of the C1 |
| [Arducam B0176 OV5647 motorized-focus camera](https://www.devicemart.co.kr/goods/view?no=12231992) | 1 | 1 | 1 | 3 | 25,520 | Plus one 15-pin FFC, 200 mm, per robot |
| [Cytron MDD3A dual DC motor driver](https://www.devicemart.co.kr/goods/view?no=13179309) | 1 | 1 | 1 | 3 | 14,410 | Fed straight from the battery (VB 4–16 V) |
| [Waveshare DCGM-N20-12V-EN-200RPM](https://eleparts.co.kr/goods/view?no=13887908) | 2 | 2 | 2 | 6 | 19,008 | Eleparts EPY8F8AC, VAT included (2026-09-27). Confirm package contents for this order |
| Motor 6-pin encoder pigtail (included) | 2 used | 2 used | 2 used | **0 extra ordered** | included | Official package photo shows open-wire leads. Confirm domestic bundle and cable length before ordering extras |
| [Pololu 1420 wheel 60×8 mm, pair](https://www.devicemart.co.kr/goods/view?no=15855486) | 1 pair | 1 pair | 1 pair | 3 pairs | 11,880 / pair | 3 mm D-shaft, same as the N20 |
| [M5Stack A076-B servo kit](https://www.devicemart.co.kr/goods/view?no=15775915) (2 servos per kit) | 2 servos | 1 servo | 1 servo | **2 kits** | 25,300 / kit | HEAD gate + hook, CHEST hook, ABDOMEN gate |
| [Hobbywing UBEC 5A (30607000)](https://www.devicemart.co.kr/goods/view?no=15692295) | 1 | 1 | 1 | 3 | 19,910 | 5 V for Pi and servos. Check the output jumper is on 5 V |
| [VEGA 3S 650 mAh LiPo, XT30](https://www.rcbank.co.kr/m2/goods/view.php?goodsno=65133) | 1 | 1 | 1 | 3 | 18,000 | 57×32×17 mm, 60 g. You also need a 3S balance charger |
| RGB LED module (common cathode, resistors on board) | 1 | 1 | 1 | 3 | – | Status LED on GPIO 18/24/25 |
| Electrolytic capacitor 1000 µF 16 V | 1 | 1 | 1 | 3 | – | Across the servo 5 V branch |
| GY-521 (MPU-6050) IMU module | 1 | 1 | 1 | 3 | – | I2C bus 1: SDA pin 3, SCL pin 5, GND pin 6, VCC shares pin 1. Taped flat on the roof, X arrow forward |
| 3S LiPo voltage alarm (balance-plug buzzer) | 1 | 1 | 1 | 3 | – | |
| ADS1115 16-bit ADC module (I2C 0x48) | 1 | 1 | – | 2 | – | Hook servo potentiometer: dock latch confirmation (`mascot_robot/adc.py`). I2C bus 1 beside the IMU, 3.3 V. Added 2026-11-02 (missing since the 09-29 pot decision) |
| Resistor 10 kΩ 1 % | 4 | 4 | – | 8 | – | Two 10k/10k dividers per hook: pot wiper → AIN0, servo supply → AIN1. Needs a wire soldered to the servo's pot wiper (open the servo) |
| microSD card, 32 GB, A1/A2 | 1 | 1 | 1 | 3 | – | Ubuntu 22.04 Server (arm64) |
| Raspberry Pi 4 heatsink | 1 | 1 | 1 | 3 | – | HEAD runs the mission and the camera work: it throttles at 80 °C without one |

## Wiring consumables

These come from the purchase list in [../wiring/Wiring-Assembly.html](../wiring/Wiring-Assembly.html).

| Item | Total for 3 robots |
|---|---|
| XT30 male pigtail | 3 |
| Inline mini blade fuse holder | 3 |
| 7.5 A mini blade fuse | 6 (3 spare) |
| USB-C male to wire pigtail (UBEC → Pi 4) | 3 |
| Dupont F-F jumper 20 cm | 15 |
| Dupont female housings and crimp pins | 40, plus a crimper |
| Dupont 1-to-2 splitter jumper (Pi pin 1 3.3 V → "motor L" encoder + IMU; on H and C also the ADS1115: 3.3 V 3-way and SDA, SCL shared with the IMU) | 9 (H 4, C 4, A 1), or one small perfboard per robot |
| Double-sided foam tape (IMU mount) | a few cm per robot |
| 20 AWG silicone wire, red and black | 1 m each |
| Heat-shrink tube, ferrules for 20/22 AWG | as needed |

## Fasteners and structure

| Item | HEAD | CHEST | ABDOMEN | Total | Where |
|---|---:|---:|---:|---:|---|
| M3 F-F steel standoff 50 mm, hex 5 mm ([PP-D105](https://parts-parts.co.kr/product/detail.html?product_no=2486), 50 mm option) | 6 | 6 | 6 | 18 | Roof columns. Thread depth must be ≥ 5.5 mm |
| M3×8 socket head | 12 | 12 | 12 | 36 | Columns to lower plates and roof |
| M3×12 socket head | 2 | 1 | 3 | 6 | Gate horn, docking catch |
| M3×20 socket head | 4 | 2 | 2 | 8 | Hook horn, gate bearing cross bolt |
| M3×30 socket head | 4 | 4 | 4 | 12 | Motor caps |
| M3×8 countersunk (ISO 10642) | 4 | – | 4 | 8 | Gate flap to gate hinge |
| M3×10 countersunk | 1 | 1 | – | 2 | Hook axle |
| M3 thin nut (DIN 439, AF 5.5, H 1.8) | 15 | 8 | 13 | 36 | Every M3 nut |
| M3 washer 3.2/7/0.5 | 6 | 8 | 2 | 16 | Hook axle, hook horn bolts (two each), catch spacer |
| Steel sleeve OD5 / ID3 / L5 (M3 unthreaded round spacer) | 1 | 2 | 1 | 4 | Hook axle, docking catch |
| M4×25 button head (ISO 7380) | 4 | 2 | 2 | 8 | Servo brackets |
| M4 nut (AF 7) | 4 | 2 | 2 | 8 | Servo brackets |
| M2.5×12 socket head | 12 | 12 | 12 | 36 | Pi 4, MDD3A, lidar top plate |
| M2.5 nut | 12 | 12 | 12 | 36 | Pi 4, MDD3A, lidar top plate (all captive in the roof) |
| M2×10 + M2 nut | 4 | 4 | 4 | 12 each | Camera |

16 kinds, 258 pieces for the three robots, all standard sizes (ISO 4762 socket head, ISO 7380, ISO 10642, DIN 439, DIN 125) sold in small packs. Since R36J there are no washers except the ones that space a turning part (hook axle, hook horn, catch), the Pi 4 and the lidar top plate stand on bosses printed on the roof instead of spacers and standoffs, every M3 nut is thin and every M2.5 bolt is the same M2.5×12.

Two A076-B kits include four Ø24 wheels, four M2×4 centre screws, four 30 cm extension leads, **two clamp A and two clamp B**. Do not order these again. A/B mounting interchangeability and the wheel thickness remain unqualified. The accessory-pack screws do not replace the separate M3/M4 fasteners.

The official motor package photo also shows a bracket, two screws, two nuts and two cable types per motor. Bracket hole spacing and screw dimensions are not published in the linked motor drawing; keep the six printed caps and their fasteners until the replacement mount is verified.

## Printed parts

24 parts: HEAD 9, CHEST 7, ABDOMEN 8 (each gate is a flap and a hinge). Print two 220 mm plates per robot from [../print](../print/README.md). The mass budget assumes PLA with 60 % infill.

Docking tags: print the two AprilTag markers (HEAD ID 10, CHEST ID 20, 11.25 mm) from [../print/markers](../print/markers/) at 100 % scale on matte label paper.

The IMU is a GY-521 (MPU-6050) board on each robot's roof (CAD parts `*_IMU_GY521`). It gives the yaw rate when the wheels slip, for example when the three robots spin together. Its wiring and mounting are in the wiring guide.

## Check on arrival

- **Waveshare motor:** the encoder length (9 mm) and PCB size (15×13 mm) in the baseline CAD are assumptions. Official motor drawing/STEP are now archived in `research/`, but bracket dimensions remain absent and the STEP is surface-only (zero solids). Measure them, and the direction of the 6-pin plug. There is reserved space behind each motor for this.
- **Standoffs:** the thread depth of the 50 mm M3 standoffs must be at least 5.5 mm (upper screw) and 4.1 mm (lower screw).
- **A076-B servo wheel:** measure its thickness before tightening the horn bolts.
- **Steel sleeve OD5 / ID3 / L5:** the printed hook turns on it in a Ø5.5 bore, and the claw passes the catch sleeve with 0.6 mm to spare. A sleeve longer than 5.0 mm pinches the hook between its washers (0.4 mm a side is designed in).
- **Docking rod and slot:** the printed rod is Ø8 and the slot 8.8 mm wide. Try each follower on its leader after printing: the rod must slide in by hand.
