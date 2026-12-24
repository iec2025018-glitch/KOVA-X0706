# masqiller: shopping list (24 Dec 2026)

Prices are approximate Indian retail (Zbotic / Probots / Robu / Quartz, incl. GST). Check the listing's torque and stall current before buying: sellers' specs often disagree.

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
- The VNH5019 boards (12 A) are enough.
- **Power budget at full stall:** 4 × 8.5 A = 34 A for the motors, plus ~3 A for the electronics.
  - Sim battery model (3S 5000 mAh, 0.04 Ω pack + wiring, 0.015 Ω / 20 s polarisation), all four wheels stalled at full duty:
    - The pack sags from 12.3 V to ~10.8 V at once (~1.4 V), and to ~10.3 V after 60 s.
    - At 50 % charge, the 9.9 V low-voltage cut is reached after ~24 s of continuous stall; at 30 % charge, after ~8 s.
  - The ~6.5 A firmware limit caps the worst case at ~26 A + 3 A. That is also why the main fuse is 30 A.
- With the encoder on the motor shaft, the counts per wheel revolution become PPR × 4 × 19. That is 836 for an 11 PPR encoder; the JGB37-520 1:18.8 gave 827. Update `masqiller_bringup/config/hardware.yaml` and the firmware `COUNTS_PER_REV` when the motors are fitted.

## What to buy

| # | Item | Qty | Approx. each | Notes |
|---|------|-----|--------------|-------|
| 1 | **GM37-555PM 12 V 1:19 (~250 rpm) gearmotor with Hall encoder** (chosen, see above; sim default) | 4 (+1 spare) | ₹1,200–1,800 | Same 37 mm gearbox size, likely fits the current mounts (check the motor length: the 555 is ~15–20 mm longer). If buying another 555 listing, compare against the numbers above (12 V: no-load ~250 rpm, stall ~8.5 A); retail GA37/JGB37-555 specs often disagree |
| 1-alt | Pololu 37D 50:1 12 V with 64 CPR encoder (premium) | 4 | ~₹5,000–6,000 | 200 rpm, 21 kg·cm stall, 5.5 A stall; best documented, over most budgets |
| 1-cheap | JGB37-520 12 V **107 rpm with encoder** (same motor family) | 4 | ~₹700–900 | Bolt-in swap, ~11° climb at 0.1 m/s but top speed 0.45 m/s. Use only if the budget is very tight |
| 3 | 3S LiPo 5000 mAh (or larger), **≥ 20C**, XT60 | 1 | ~₹3,500–5,000 | Peak draw ~37 A (4 motors stalled + electronics). Rule: C rating ≥ 2 × peak A / capacity Ah, so 5000 mAh needs ≥ 15C; buy 20C or more |
| 4 | **30 A** blade fuse (slow-blow ATO/ATC) + holder, XT60 leads, 12 AWG silicone wire | 1 set | ~₹400 | Main fuse between the pack and the drivers. 12 AWG from the pack to the fuse and the VNH5019 boards (14 AWG only for runs under 0.5 m). 18 AWG is enough for each motor lead (8.5 A stall). XT60 is rated 30 A continuous / 60 A burst, so it is fine |
| 5 | Teensy 4.1 (already in DEFERRED.md as a user action) | 1 | ~₹3,500–4,500 | Motor/encoder real-time loop |
| 6 | Rear sensing, only if the 3D lidar is **not** on the real robot: VL53L5CX 8×8 ToF breakout | 2 | ~₹1,500–2,500 | Rear obstacle and drop-off sensing so the rover reverses without turning. If the 360° 3D lidar is fitted, nothing to buy: it is a software change |

## Not needed
- A new chassis or gearbox standard: the 37 mm gearbox family stays.
- A rear depth camera: the 3D lidar or the ToF sensors cover reversing more cheaply.

## Before buying
1. Measure the motor-mount length available (555 motors are ~10–15 mm longer than 520).
2. Drivers: the 2 × VNH5019 already fitted (12 A continuous, 30 A peak) handle 555 motors, so no new driver is needed.
3. Bench-test one motor first (stall current, rpm under load), then order the rest. The sim numbers above stay unverified until this is done.
