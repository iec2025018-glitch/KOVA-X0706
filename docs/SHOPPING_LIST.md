# masqiller: shopping list (updated 31 Dec 2026)

Parts that the current simulation, URDF, hardware config and firmware use. The rover is **not built yet**, so none of this is tested on hardware. If you already own an item, cross it off.

**Status:** *Used* = in the sim or firmware now. *Assumed* = picked as a placeholder; confirm before buying.

Prices are the 24 Dec rough Indian retail figures; "—" means no price has been checked.

## Drive and power

| # | Part | Qty | Approx. each | Status | Notes |
|---|------|-----|--------------|--------|-------|
| 1 | TT Motor GM37-555PM 12 V 1:19 (~250 rpm) gearmotor with Hall encoder | 4 (+1 spare) | ₹1,200–1,800 | Used (not bench-tested) | Bench-test one before ordering the rest. Cheaper: JGB37-520 107 rpm (~₹700–900). Premium: Pololu 37D 50:1 (~₹5,000–6,000) |
| 2 | Pololu Dual VNH5019 motor driver board | 2 | — | Used | 12 A continuous per channel; set a ~6.5 A firmware limit |
| 3 | Wheel, 40 mm radius (80 mm diameter), with hub for the motor shaft | 4 | — | Used | |
| 4 | 3S LiPo 5000 mAh, 20C or more, XT60 | 1 | ₹3,500–5,000 | Used | 2200 mAh fits the centre pocket if a smaller pack is wanted |
| 5 | 30 A slow-blow blade fuse + holder, XT60 leads, 12 AWG silicone wire | 1 set | ~₹400 | Used | 18 AWG for motor leads |
| 6 | E-stop mushroom button (normally closed) + contactor or relay | 1 each | — | Used | Cuts motor and stepper power only |
| 7 | INA226 battery monitor with a **2 mΩ** shunt | 1 | — | Used | Common R100 modules read only 0.8 A |

## Steering, lift and width

| # | Part | Qty | Approx. each | Status | Notes |
|---|------|-----|--------------|--------|-------|
| 8 | NEMA17 stepper (PR42HS40-1504, 1.5 A) | 9 | — | Used | 4 steering (3:1 gear), 4 lifts, 1 width |
| 9 | TMC2209 stepper driver | 9 | — | **Assumed** | A4988 or DRV8825 also work |
| 10 | AS5600 magnetic encoder module + magnet | 8 | — | Used | 4 steering, 4 lifts |
| 11 | TCA9548A I2C multiplexer | 1 | — | Used | For the 8 AS5600 |
| 12 | T8 x 2 mm lead screw and nut | 4 | — | Used | 80 mm lift travel |
| 13 | GT2 belt and 20-tooth pulley set (width) | 1 | — | **Assumed** | Length and pulley still to be measured from CAD |
| 14 | 3:1 steering reduction and bearings | 4 | — | Used | Exact part to be taken from CAD |
| 15 | Coil spring / coil-over, 11 N/mm | 4 | — | Used | Value used in the sim suspension |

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

## Not included
Chassis, arms, brackets and fork parts (made from CAD), screws and fasteners.

## Check before buying
1. The LiDAR, Jetson and depth camera are likely the most expensive items; confirm the budget for them first.
2. Check the supply voltage of the LiDAR and Jetson against a 3S pack (about 9.9–12.6 V); a DC-DC converter may be needed. This has not been designed.
3. Some software still assumes older parts: `hardware.yaml` and the firmware use the 330 rpm motor encoder count (827; the 555 1:19 gives 836 with an 11 PPR encoder), and the real-robot bring-up still defaults to the RPLIDAR.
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
- Set a firmware current limit of about 6.5 A per motor so the gearbox stays under 15 kg·cm.
- **Power budget at full stall:** 4 × 8.5 A = 34 A for the motors, plus ~3 A for the electronics.
  - Sim battery model (3S 5000 mAh, 0.04 Ω pack + wiring, 0.015 Ω / 20 s polarisation), all four wheels stalled at full duty:
    - The pack sags from 12.3 V to ~10.8 V at once (~1.4 V), and to ~10.3 V after 60 s.
    - At 50 % charge, the 9.9 V low-voltage cut is reached after ~24 s of continuous stall; at 30 % charge, after ~8 s.
  - The ~6.5 A firmware limit caps the worst case at ~26 A + 3 A. That is also why the main fuse is 30 A.
