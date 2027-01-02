# masqiller: shopping list (updated 31 Dec 2026)

Parts that the current simulation, URDF, hardware config and firmware use. The rover is **not built yet**, so none of this is tested on hardware. If you already own an item, cross it off.

**Status:** *Used* = in the sim or firmware now. *Assumed* = picked as a placeholder; confirm before buying.

*Updated 31 Dec 2026 to add the partner's one-leg plan as option B (below), because it was chosen as the plan to implement. Nothing is removed: replaced entries are flagged, and older lists are kept under "History".*

Prices are the 24 Dec rough Indian retail figures; "—" means no price has been checked.

## Drive and power

| # | Part | Qty | Approx. each | Status | Notes |
|---|------|-----|--------------|--------|-------|
| 1 | TT Motor GM37-555PM 12 V 1:19 (~250 rpm) gearmotor with Hall encoder | 4 (+1 spare) | ₹1,200–1,800 | Used (not bench-tested) | Bench-test one before ordering the rest. Cheaper: JGB37-520 107 rpm (~₹700–900). Premium: Pololu 37D 50:1 (~₹5,000–6,000) |
| 2 | Pololu Dual VNH5019 motor driver board | 2 | — | Used | 12 A continuous per channel. Firmware limit 3.7 A sustained, 5.5 A for 0.5 s (**updated 1 Jan 2027 from ~6.5 A**: that was 1.8x the gearbox rating). Wire VDD to 3.3 V |
| 3 | Wheel, 40 mm radius (80 mm diameter), **on its own 8 mm axle, belt-driven** (updated 1 Jan 2027: the CAD has no hub on the motor shaft; see D1–D4) | 4 | — | Used | |
| 4 | 3S LiPo 5000 mAh, 20C or more, XT60 | 1 | ₹3,500–5,000 | Used | 2200 mAh fits the centre pocket if a smaller pack is wanted |
| 5 | 30 A slow-blow blade fuse + holder, XT60 leads, 12 AWG silicone wire | 1 set | ~₹400 | **Superseded 31 Dec by P1** (current budget reaches about 40 A) | Holder, XT60 leads and wire still needed. Keep 30 A if the firmware has no 6.5 A limit. 18 AWG for motor leads |
| 6 | E-stop mushroom button (normally closed) + contactor or relay | 1 each | — | Used | Cuts motor and stepper power only |
| 7 | INA226 battery monitor with a **2 mΩ** shunt | 1 | — | Used | Common R100 modules read only 0.8 A |

## Steering, lift and width

| # | Part | Qty | Approx. each | Status | Notes |
|---|------|-----|--------------|--------|-------|
| 8 | NEMA17 stepper (PR42HS40-1504, 1.5 A) | 9 | — | Used | 4 steering (5:1 gear since 31 Dec, was 3:1), 4 lifts, 1 width. **Option B (31 Dec): the 4 lift steppers are superseded by L1** (cheaper, lighter DC gear motor); width goes to 3:1 |
| 9 | TMC2209 stepper driver | 9 | — | **Assumed** | A4988 or DRV8825 also work. Option B: 5 needed (lift 4 superseded, see L2); partner's plan names DRV8825 for steering |
| 10 | AS5600 magnetic encoder module + magnet | 8 | — | Used | 4 steering, 4 lifts. Option B: 4 (lift 4 superseded: the DC motor has its own encoder) |
| 11 | TCA9548A I2C multiplexer | 1 | — | Used | For the 8 AS5600 |
| 12 | T8 x 2 mm lead screw and nut | 4 | — | Used | 80 mm lift travel |
| 13 | GT2 belt and 20-tooth pulley set (width) | 1 | — | **Assumed** | Length and pulley still to be measured from CAD |
| 14 | 3:1 steering reduction and bearings (**superseded by row L5, 5:1**) | 4 | — | Used | **Superseded 31 Dec 2026: do not buy, use 5:1 (16 to 80 teeth).** In the stepper model 3:1 lost steps and 5:1 lost none |
| 15 | Coil spring / coil-over, 11 N/mm | 4 | — | Used | Value used in the sim suspension |

## Option B: one-leg plan with DC lift motors (added 31 Dec 2026)

Opt-in in the sim (`motor_profile:=oneleg`); without it the sim still uses the table above. Not built, not bench-tested.

| # | Part | Qty | Approx. each | Replaces | Notes |
|---|------|-----|--------------|----------|-------|
| L1 | 25GA-370 12 V DC gear motor **with Hall encoder**, about 400 rpm | 4 | ₹450–610 (listings; encoder version not checked) | 4 lift steppers (row 8) | No datasheet, sellers disagree (stall 1.2 to 2 A). Bench-test one first (docs/LIFT_MOTOR_LOAD.md). **400 rpm gives only about 8 mm/s** of lift speed under load (stepper lift: 12 mm/s); about 600 rpm would be needed for 12 mm/s |
| L2 | Small H-bridge for each lift motor (2 A or more, with a current limit): DRV8871 (row P8) | 4 | — | 4 lift stepper drivers | Partner's one-leg rig uses a BTS7960 instead |
| L3 | Extra microcontroller for the lift motors (partner's plan: ESP32) | 1 | — | — | The Teensy has no spare edge pins; lift firmware for our rover is not written |
| L4 | Bottom limit switch (normally closed) + top hard stop + thrust bearing | 4 sets | — | stall-seek homing | From the partner's plan |
| L5 | 5:1 steering belt reduction (16 to 80 teeth), **needed for both options since 31 Dec** | 4 | — | 3:1 (row 14) | Real-robot firmware and hardware.yaml still assume 3:1. Sim: 1.72 N·m holding at 1.4 A (computed from 0.41 N·m listing figure). **2 Jan (change 70):** firmware and hardware.yaml are 5:1 now, so "still assume 3:1" is out of date. To fit the CAD: 16-tooth GT2 pinion (6 mm D bore), 188 mm 6 mm belt, printed `cad_new/steer5_pulley80.stl`; only about 5 teeth in mesh, not printed or fitted. |
| L6 | 3:1 reduction for the width stepper | 1 | — | direct belt | About 45 N per arm, estimated, not measured. Firmware `WIDTH_USTEPS_PER_M` must then be 3x |

## Power and protection (added 31 Dec 2026, from docs/POWER_AND_WIRING.md)

Paper design, nothing built or measured. No prices checked.

| # | Part | Qty | Notes |
|---|------|-----|-------|
| P1 | 40 A main blade fuse (replaces the 30 A of row 5) | 1 | Only valid with the per-motor firmware limit (555 build, the default since 1 Jan 2027). XT60 is rated 30 A continuous: check its temperature, or use XT90 |
| P2 | Branch fuses: 20 A x2 (motor driver boards), 10 A x2 (stepper rail, lift drivers), 7.5 A (Jetson), 3 A (LiDAR), with holders | 6 | |
| P3 | Boost converter, 19 V, 4 A or more | 1 | Jetson supply; set with a meter first |
| P4 | Buck-boost converter, 12 V, 2 A or more | 1 | Unitree L2 supply |
| P5 | LiPo buzzer alarm on the balance lead, 3.5 V per cell | 1 | |
| P6 | Low-voltage disconnect module, about 9.6 V | 1 | Optional: stops the Jetson and LiDAR draining the pack |
| P7 | 1000 uF / 25 V capacitor | 4 | At the motor driver boards and the stepper rail |
| P8 | DRV8871 motor driver (option B, row L2; current limit about 2 A with a 32 kohm resistor) | 4 | For the DC lift motors |
| P9 | ESP32 dev board as lift board (option B, row L3) | 1 | Second ESP32; skeleton firmware `firmware/lift_board/`, not compiled for ESP32 |

## Computers and sensors

| # | Part | Qty | Approx. each | Status | Notes |
|---|------|-----|--------------|--------|-------|
| 16 | NVIDIA Jetson Orin Nano (Super) developer kit | 1 | — | Used | Main computer |
| 17 | Teensy 4.1 | 1 | ₹3,500–4,500 | Used | Motors, steppers, encoders, IMUs |
| 18 | ESP32 dev board | 1 | — | Used (firmware is an untested outline) | Reads the 8 distance sensors |
| 19 | VL53L1X time-of-flight sensor | 8 | — | Used | 4 obstacle, 4 cliff |
| 20 | BMI088 IMU breakout | 3 | — | Used | SPI, on one rigid plate |
| 21 | Intel RealSense D435i depth camera | 1 | — | Used | Front, pitched 30 degrees down |
| 22 | Unitree L2 3D LiDAR | 1 | — | Used (sim default since 24 Dec) | Cheaper alternative: RPLIDAR A1M8 2D |
| 23 | IMX219 CSI camera, 160 degree lens | 1 | — | Used | Rear view |
| 24 | 500 mm draw-wire (string potentiometer) width sensor, e.g. Micro-Epsilon WPS-500-MK30 | 1 | — | Added 31 Dec (opt-in in sim, not wired in firmware) | ±1.25 mm linearity (catalogue). IP20: needs a dust cover |
| 25 | ADS1115 16-bit I2C ADC board | 1 | — | Added 31 Dec | Reads the width sensor on the Teensy's INA226 I2C bus |
| 26 | 100 mm linear slide potentiometer, leg height sensor | 4 | — | Added 31 Dec (opt-in in sim, not wired in firmware) | Accuracy in the sim is assumed (±0.5 mm), no part chosen yet |
| 27 | ADS1115 16-bit I2C ADC board (second one, address 0x49) | 1 | — | Added 31 Dec | Reads the 4 leg height sensors |

## Small electronics

| Part | Qty | Notes |
|------|-----|-------|
| 74HC595 shift register + 100 nF capacitor each | 3 | Stepper direction, motor direction, IMU select |
| 10 kΩ resistors | about 20 | Pull-downs and pull-ups in the wiring table |
| 1 kΩ resistor + BAT54S clamp | 4 each | Motor current-sense inputs |
| 33 kΩ and 10 kΩ resistors | 1 each | Battery voltage divider |
| 1 MΩ resistor | 1 | Pull-down so a broken width-sensor lead reads zero |
| 2.2 kΩ and 4.7 kΩ resistors | a few | I2C pull-ups |
| USB cables, connectors, perfboard, standoffs | — | |

Wiring details: `ros2_ws/src/masqiller_hardware/firmware/masqiller_teensy/BRINGUP.md`.

## Added 1 Jan 2027 (hardware audit): parts that were missing

| # | Part | Qty | Why / notes |
|---|------|-----|-------------|
| D1 | Drive belt, 2MGT (GT2 2 mm), **9 mm wide** if the pulleys allow | 4 (+spares) | The CAD drive train was not on the list. A 6 mm belt on 20 teeth is rated about 1.0 N·m at 200 rpm (Gates), below the motor's peak. Length: from CAD centre distance 82 mm (about 204 mm for 1:1 with 20 teeth) |
| D2 | Drive pulleys, 2MGT, motor (6 mm D shaft) and wheel axle, **1:1** (the encoder scale assumes it) | 8 | Take tooth count from CAD; a larger pair lowers belt load |
| D3 | Wheel axle, 8 mm steel | 4 | |
| D4 | Bearings 608 size (8 x 22 x 7 mm; width to be confirmed in CAD) | 8 | |
| D5 | CSI cable 15-pin to 22-pin for the IMX219 on the Orin Nano | 1 | |
| D6 | microSD card or NVMe drive for the Jetson | 1 | Check what the kit includes |
| D7 | Extra E-stop contact block(s), NC | 1-2 | Contactor coil and controller sense need separate contacts |
| D8 | Aluminium tube 16 mm (LiDAR posts, 2 x 171 mm), M3 pinch bolts, soft IMU grommets 4 | 1 set | For the printed parts in `meshes/cad_new/` |
| D9 | NC stop button for the one-leg rig (ESP32 GPIO4) | 1 | |

Lead screw (row 12): buy **single-start, 2 mm lead**. The common "T8" has 2 mm pitch but 8 mm lead.

## Added 2 Jan 2027: side-drop sensing and a level front camera (change 66)

Updated because nothing sensed a drop beside the rover, and the only front camera (tilted 30 degrees down) saw furniture too late.

| No. | Part | Qty | Note |
|---|---|---|---|
| S1 | VL53L1X time-of-flight breakout (same as row 19) | 4 more, 12 in all | Row 19's 8 is superseded |
| S2 | IMX219 CSI camera, about 62 degree lens (standard, not wide) | 1 | Level, second CSI port of the Orin Nano |
| S3 | CSI cable 15-pin to 22-pin, about 30 cm | 1 | As D5 |
| S4 | 4-wire cable for each side sensor (3V3, GND, SDA, SCL) plus one XSHUT wire | 4 | Same bus as the other eight; keep the bus short or add an I2C buffer |

## Not included
Chassis, arms, brackets and fork parts (made from CAD), screws and fasteners.

## Check before buying
1. The LiDAR, Jetson and depth camera are likely the most expensive items; confirm the budget for them first.
2. Check the supply voltage of the LiDAR and Jetson against a 3S pack (about 9.9–12.6 V); a DC-DC converter may be needed. This has not been designed.
3. Some software still assumes older parts: `hardware.yaml` and the default firmware use the 330 rpm motor encoder count (827; the 555 1:19 gives 836 with an 11 PPR encoder). Updated 31 Dec: firmware build `teensy41_555` uses 836, a 6.5 A limit and 555 over-current settings (host-tested only); set the `hardware.yaml` wheel scale to 133.0535 with it. Also the real-robot bring-up still defaults to the RPLIDAR. **Updated 1 Jan 2027:** the 555 (133.0535, 836 counts) and 5:1 steering (2546.479) are now the firmware and `hardware.yaml` defaults; the old motor is `teensy41_520` / `drive_motor:=520`.
4. Measure the motor-mount length: the 555 is about 15–20 mm longer than the 520.

## Why new drive motors
The sim's motor model (calibrated JGB37-520 12 V 330 rpm, gearbox eff. 0.30, 1.2 A stall) gives a **climb limit of ~3° at 0.1 m/s** for the 15.6 kg rover. That is why it crawls on the earth bank and stalls in meadow grass (grass drag ~9 N is more than the motors push).
Need: ~15° slope + grass at ~0.5 m/s means about **5 kg·cm continuous torque per wheel at ~150 rpm (~8 W out per wheel)**. A 520-size motor (3–5 W) cannot do this at any gear ratio; a 555-size (37 mm, ~15–25 W) can.

## Chosen drive motor (decided 24 Dec 2026): 555-size, 1:19, ~250 rpm
From 24 Dec the **simulation uses only this motor** (`motor_model.yaml` default `gm37_555pm_12v_250rpm_enc`).

**The numbers below are UNVERIFIED until one motor has been bench-tested.** They come from a datasheet and have not been measured (`a5/BENCH_PROCEDURE.md`, then `fit_motor.py`).

- **Model:** TT Motor **GM37-555PM**, 12 V, gear ratio **1:19** (3 stages), with a Hall encoder. Robu links this datasheet for its "GM37-555PM" listing.
- **Datasheet:** https://www.ttmotor.com/uploads/GM37-555PM.pdf (the same page as Robu's `26-GM37-555PM.pdf`).

**Spec numbers used in the sim (12 V):**

| Item | Value |
|------|-------|
| No-load | 250 rpm, 0.25 A (the 0.25 A is the bare motor's figure) |
| Rated | 225 rpm at 2.7 kg·cm, 1.4 A (8.8 W) |
| Stall | 8.5 A. Torque extrapolated to 19.3 kg·cm: 1.43 kg·cm motor stall × 19 × 0.71 gear efficiency |
| Gearbox limits | 8 kg·cm rated maximum, 15 kg·cm momentary |
| Mass | ~330 g without the encoder (the JGB37-520 is ~150 g) |
| Length | 57 mm motor + 21.5 mm gearbox + 21 mm shaft. The encoder adds more length |

**Why 1:19 and not 1:30 (160 rpm):** the demo speed of 0.75 m/s needs about 19 rad/s at the wheel.
- 1:19 reaches 0.97 m/s with no load on a 3S pack. It can still climb about 12° at 0.75 m/s and about 27° at 0.5 m/s.
- 1:30 tops out at about 0.62 m/s, which is below the 15 rad/s cap.
- Below 0.3 m/s both ratios are limited by wheel grip, not by the motor.

**On the robot:**
- ~~Set a firmware current limit of about 6.5 A per motor so the gearbox stays under 15 kg·cm.~~ **Updated 1 Jan 2027:** 3.7 A sustained (8 kg·cm rated), 5.5 A for 0.5 s (about 12 kg·cm).
- **Power budget at full stall:** 4 × 8.5 A = 34 A for the motors, plus ~3 A for the electronics.
  - Sim battery model (3S 5000 mAh, 0.04 Ω pack + wiring, 0.015 Ω / 20 s polarisation), all four wheels stalled at full duty:
    - The pack sags from 12.3 V to ~10.8 V at once (~1.4 V), and to ~10.3 V after 60 s.
    - At 50 % charge, the 9.9 V low-voltage cut is reached after ~24 s of continuous stall; at 30 % charge, after ~8 s.
  - The ~6.5 A firmware limit caps the worst case at ~26 A + 3 A. That is also why the main fuse is 30 A.

## History: entries from earlier lists (kept on purpose)

The 31 Dec rewrite dropped these from the 24 Dec list. They are kept for reference; do not buy from this table.

| Old entry (24 Dec) | Old qty / price | Superseded because |
|---|---|---|
| GA37 / GB37-555 12 V, 150–220 rpm, encoder ("recommended") | 4 (+1), ₹1,200–1,800 | Replaced the same day by the GM37-555PM 1:19, the only listing with a full datasheet |
| Pololu 37D 50:1 with 64 CPR encoder (premium) | 4, ~₹5,000–6,000 | Over budget; still noted as the premium alternative in row 1 |
| JGB37-520 107 rpm with encoder (budget) | 4, ~₹700–900 | Top speed 0.45 m/s; still noted as the cheaper alternative in row 1 |
| Motor driver for 555 motors, e.g. Cytron MDD10A | 2, ~₹1,800–2,500 | The VNH5019 boards already chosen are enough |
| 15–20 A blade fuse | 1 set, ~₹300 | Raised to 30 A slow-blow after the stall-current sizing |
| VL53L5CX 8x8 ToF breakout, rear sensing | 2, ~₹1,500–2,500 | The 360 degree 3D LiDAR covers the rear |
| Not needed: new chassis / gearbox standard, rear depth camera | — | Still true |
