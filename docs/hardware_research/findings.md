# Hardware research (done by Claude on 2 Jan 2027, in place of the partner's task list)

Source list of tasks: `partner/PARTNER_HARDWARE_TASKS_20270102.pdf`. Desk research only: **nothing bought, fitted or measured.**
Source types: MAKER (maker datasheet/manual), DIST (distributor), SELLER (shop listing), FORUM. Web prices change; check before ordering.

## Task 1. Drive belt: DONE (pulley space in CAD not checked)

**Answer: do not use the 20-tooth, 6 mm drive as it is. Use 30-tooth pulleys at both ends (still 1:1) with a Gates 6 mm GT3 belt.**

Load, from the audit's 1.43 N·m at 6.5 A, scaled in proportion to current (ignores no-load current):

| Motor current | Wheel torque | Belt pull, 20-tooth (r 6.37 mm) | Belt pull, 30-tooth (r 9.55 mm) |
|---|---|---|---|
| 5.5 A (0.5 s burst) | 1.21 N·m | 190 N | 127 N |
| 3.7 A (sustained) | 0.81 N·m | 128 N | 85 N |

Gates 2MGT GT3 rated torque on the small pulley, 6 mm belt [MAKER]: 20 grooves 1.51 N·m at 10 rpm, 1.00 at 200 rpm;
30 grooves 2.26 at 10 rpm, 1.50 at 200 rpm. Width multiplier 9 mm = 1.64. Gates recommends a service factor of 1.5 to 2.0
for small-pitch drives. Source: [Gates Light Power and Precision Drives manual](https://www.maxiparts.com.au/Documents/Supplier/Gates/light-power-and-precision-manual.pdf), pages 12 and 17-18.

Margins (rating x 0.95 length factor / load), with an 82 mm centre distance (`change_reasons/59`, from CAD):

| Option | Belt length | At 5.5 A (10 rpm rating) | At 3.7 A, 200 rpm | Verdict |
|---|---|---|---|---|
| 20T, 6 mm (now) | 204 mm | 1.19 | 1.17 | too low |
| 20T, 9 mm | 204 mm | 1.94 | 1.92 | good; needs wider pulleys |
| **30T, 6 mm** | 224 mm (112 teeth) | **1.77** | **1.77** | **recommended** |
| 30T, 9 mm | 224 mm | 2.9 | 2.9 | most margin |

- **These ratings are for genuine Gates GT3 only.** Cheap rubber GT2 belts have no published rating, so their margin is unknown.
- **Check in CAD first:** a 30-tooth pulley is about 19 mm pitch diameter (about 21 mm outside [SELLER]) against about 12 mm now. The belt length assumes the 82 mm centre distance.
- Buy: Gates **224-2MGT-06**. No Indian listing or price for this exact part was found (searched Industrybuying, Moglix, IndiaMART); ask a Gates distributor.
  Generic 224 mm belts exist on [Amazon.com](https://www.amazon.com/dp/B0G6SN66XC) [SELLER] (bench use only).
- Pulleys: 30T, 8 mm bore (wheel axle) about ₹118 ([Robocraze](https://robocraze.com/products/gt2-6mm-belt-width-30-teeth-5mm-bore-timing-pulley-1)) [SELLER].
  The motor end needs a **6 mm** bore; no 30T 6 mm-bore listing was found in India (5 and 8 mm are common), so bore out a 5 mm one.
