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

## Task 2. Lift motor: DONE (Indian price seen only in search summaries; confirm variant)

**Answer: buy one Pololu 25D 20.4:1 HP 12 V with 48 CPR encoder (item 4843) for the bench test, then three more if it passes.**

| | Pololu 4843 (20.4:1) | Pololu 4844 (34:1) | Cheap "25GA-370" about 21:1 |
|---|---|---|---|
| Source | MAKER | MAKER | SELLER only; listings disagree |
| No-load speed / current | 500 rpm / 0.30 A | 300 rpm / 0.30 A | 280-300 rpm / about 0.07 A |
| Stall torque / current | 7.4 kg·cm / 5.0 A | 11 kg·cm / 5.0 A | 1.7-2.7 kg·cm / 1.5-3 A |
| Rated (continuous) | advised at most 25 % of stall: 1.85 kg·cm | 2.75 kg·cm | not found |
| Encoder, counts per output turn | 979.6 | about 1632 (48 x 34.014) | not reliable |
| Meets 400-600 rpm | **yes** | no | no |

- Links: [4843 specs](https://www.pololu.com/product/4843/specs), [4844 specs](https://www.pololu.com/product/4844/specs),
  [dimension drawing](https://www.pololu.com/file/0J1634/25d-metal-gearmotor-dimension-diagram.pdf) [MAKER]; 25GA-370 listing figures:
  [NFP](https://precisionminidrives.com/product/25mm-gear-motor-with-encoder-48mm-type-model-nfp-jga25-370-en) [SELLER].
- Size: 25 mm diameter, 65 mm long with encoder, 98 g, 4 mm D shaft 12.5 mm long (needs a coupler to the T8 screw),
  two M3 holes 17 mm apart, 6 mm deep [MAKER].
- Price: US$56.95 each ([maker page](https://www.pololu.com/product/4843)); India about ₹3,816 at
  [Fab.to.Lab](https://www.fabtolab.com/pololu-4840-4841-4842-4843-4844-4845-4846-4847-metal-gearmotor-25D-hp-12V-48-cpr-encoder-dc-brushed-motor)
  or ₹3,001 at [The Engineer Store](https://www.theengineerstore.in/products/pololu-4840-4841-4842-4843-4844-4845-4846-4847-metal-gearmotor-25d-hp-12v-with-48-cpr-encoder) (family listings) [DIST/SELLER].
  Four cost about ₹12,000-15,000.
- Need is at least 0.7 kg·cm continuous (`LIFT_MOTOR_LOAD.md`): 1.85 gives 2.6 times that.
- The DRV8871 set to about 2 A caps stall torque well below 7.4 kg·cm (about 2.7), which protects the screw and driver.
- The design's assumed 2.8 kg·cm, 400 rpm "25GA-370" has **no datasheet**; no 25GA-370 with a maker datasheet in 400-600 rpm was found.
- Not checked: fit of the 65 mm body in the leg CAD.
