# Motor datasheets: GM37-555 12 V, 1:19, about 250 rpm, with encoder

**Result:** the sim's motor matches the manufacturer's sheet. Two sim limits are not backed by it: 3.5 A continuous
(the sheet rates the motor at 1.4 A) and 7.0 A peak (slightly above the gearbox's momentary limit). The name
"GM37-555PM 1:19" is also sold with other windings, so the part ordered must be the 250 rpm (-1250) one.

## Sources

| | A. TT Motor sheet, winding -1250 | B. TT Motor listing, windings -1233 / -1260 | C. OYO Stepper GM37-555 | D. DFRobot FIT0186 (similar motor, not a GM37-555) |
|---|---|---|---|---|
| Gear ratio | 1:19 | 1:19 | 1:19 offered | 43.8:1 |
| No-load speed, output | **250 rpm** | 160 / 300 rpm | not given per ratio | 251 rpm |
| No-load current | 0.25 A (motor) | 0.20 / 0.30 A (motor) | not given | 0.35 A |
| Rated speed, output | 225 rpm | 150 / 275 rpm | not given per ratio | not given |
| Rated torque, output | 2.7 kg·cm | 2.7 / 3.8 kg·cm | 10 kg·cm (no ratio given) | not given |
| Rated current | 1.4 A | 1.0 / 2.4 A | 1.4 A | not given |
| Stall torque, motor only | 1430 g·cm | 1150 / 2200 g·cm | not given | 18 kg·cm at the output |
| Stall current | 8.5 A | 5.5 / 15 A | not given | 7 A |
| Winding R (12 V / stall current) | 1.41 Ω | 2.18 / 0.80 Ω | not given | 1.71 Ω |
| Gearbox momentary limit | 15 kg·cm | 15 kg·cm | 20 kg·cm | not given |
| Encoder | none on the sheet | 11 PPR | 11 PPR | 16 counts per motor turn |

- A: https://www.ttmotor.com/uploads/GM37-555PM.pdf (read directly from the sheet)
- B: https://ttmotor.en.made-in-china.com/product/ZXFmgvSKNdcB/China-GM37-555PM-DC-Gear-Motors-with-Encoders-Low-noise.html
- C: https://www.oyostepper.com/goods-1309-12V-24V-Brushed-DC-Gear-Motor-Reduction-DC-Motor-10kgcm-37-57mm.html
- D: https://www.dfrobot.com/product-634.html

B to D were read with an automatic page extractor, so check them by eye before citing them in the paper.
A and B are the same maker. No independent source with full numbers for this exact motor was found.

## Compared with the sim

| Value | Sim | Sources | Verdict |
|---|---|---|---|
| Winding R | 1.41 Ω | 1.41 (A); 0.80 to 2.18 over the other windings | matches A |
| Gearbox limit | 15 kg·cm | 15 (A, B); 20 (C) | matches; 15 is the safe choice |
| Firmware limit | 6.5 A | gives about 14.6 kg·cm | OK, just under 15 |
| Peak current | 7.0 A | gives about 15.8 kg·cm | slightly above the gearbox limit |
| Continuous current | 3.5 A | rated 1.4 A (A, C) | 2.5 x the rating; needs a heat test on the bench |

Torques use the sim's own line: 19.3 kg·cm at 8.5 A, 0.25 A at no load. They are calculated, not measured.

**Encoder:** 11 PPR x 4 x 19 = 836 counts per wheel turn holds if the motor bought has the 11 PPR encoder.

**Suggested motor range for the sim (1:19, 12 V):** no-load 160 to 300 rpm, stall 5.5 to 15 A, R 0.80 to 2.18 Ω.
If the -1250 winding is confirmed on the label, a much narrower range around A is enough.
