# masqiller: shopping list (24 Dec 2026)

Prices are approximate Indian retail (Zbotic / Probots / Robu / Quartz, incl. GST). Check the listing's torque and stall current before buying: sellers' specs often disagree.

## Why new drive motors
The sim's motor model (calibrated JGB37-520 12 V 330 rpm, gearbox eff. 0.30, 1.2 A stall) gives a **climb limit of ~3° at 0.1 m/s** for the 15.6 kg rover. That is why it crawls on the earth bank and stalls in meadow grass (grass drag ~9 N is more than the motors push).
Need: ~15° slope + grass at ~0.5 m/s means about **5 kg·cm continuous torque per wheel at ~150 rpm (~8 W out per wheel)**. A 520-size motor (3–5 W) cannot do this at any gear ratio; a 555-size (37 mm, ~15–25 W) can.

| # | Item | Qty | Approx. each | Notes |
|---|------|-----|--------------|-------|
| 1 | **GA37 / GB37-555 12 V gearmotor, 150–220 rpm, with Hall encoder** (recommended) | 4 (+1 spare) | ₹1,200–1,800 | Same 37 mm gearbox size, likely fits the current mounts (check the motor length: the 555 is longer). Check: rated torque ≥ 3 kg·cm, stall ≥ 15 kg·cm |
| 1-alt | Pololu 37D 50:1 12 V with 64 CPR encoder (premium) | 4 | ~₹5,000–6,000 | 200 rpm, 21 kg·cm stall, 5.5 A stall; best documented, over most budgets |
| 1-cheap | JGB37-520 12 V **107 rpm with encoder** (same motor family) | 4 | ~₹700–900 | Bolt-in swap, ~11° climb at 0.1 m/s but top speed 0.45 m/s. Use only if the budget is very tight |
| 2 | Motor driver for 555 motors (dual, ≥ 10 A peak), e.g. Cytron MDD10A | 2 | ~₹1,800–2,500 | The current driver may not take 5 A stall currents. Check what is fitted now |
| 3 | 3S LiPo 5000 mAh (or larger), XT60 | 1 | ~₹3,500–5,000 | Bigger motors draw ~4× the current |
| 4 | 15–20 A blade fuse + holder, XT60 leads | 1 set | ~₹300 | Protection for the higher current |
| 5 | Teensy 4.1 (already in DEFERRED.md as a user action) | 1 | ~₹3,500–4,500 | Motor/encoder real-time loop |
| 6 | Rear sensing, only if the 3D lidar is **not** on the real robot: VL53L5CX 8×8 ToF breakout | 2 | ~₹1,500–2,500 | Rear obstacle and drop-off sensing so the rover reverses without turning. If the 360° 3D lidar is fitted, nothing to buy: it is a software change |

## Not needed
- A new chassis or gearbox standard: the 37 mm gearbox family stays.
- A rear depth camera: the 3D lidar or the ToF sensors cover reversing more cheaply.

## Before buying
1. Measure the motor-mount length available (555 motors are ~10–15 mm longer than 520).
2. Check the current motor driver's continuous / peak current.
3. Bench-test one motor first (stall current, rpm under load), then order the rest.
