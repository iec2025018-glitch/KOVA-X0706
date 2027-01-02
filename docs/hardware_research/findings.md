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

## Task 3. Missing datasheets: PARTLY (no encoder data and no PR42 maker sheet found)

**Steering motor: PARTLY.** No maker datasheet for PR42HS40-1504; sellers only (4.2 kg·cm at 1.5 A, about 2.4 ohm / 3.7 mH, listings disagree) [SELLER,
[Robu](https://stg.robu.in/product/42hs40-1504-nema17-4-2-kg-cm-stepper-motor-d-type-shaft/)].
Replacement with a maker sheet: **StepperOnline 17HS19-2004S1**: 2.0 A/phase, 1.6 ohm, 3.0 mH, 0.59 N·m, rotor 82 g·cm², 42.3 x 42.3 x **48** mm, 5 mm D shaft [MAKER,
[sheet](https://static.maritex.eu/file/display/5sXxpHH1SP-JwnhJEZ0lhfX-xdYKZRi3/17HS19-2004S1_Full_Datasheet.pdf), distributor copy]. About US$9.62
([maker page](https://omc-stepperonline.com/nema-17-bipolar-59ncm-84oz-in-2a-42x48mm-4-wires-w-1m-cable-and-connector.html)). At 1.4 A it gives about 0.41 N·m, no stronger than the PR42.
It is 8 mm longer than the 40 mm motor in the CAD: check fit. Torque-speed curve not retrieved.

**GM37-555PM encoder: PARTLY.** The maker sheet ([TT Motor](https://www.ttmotor.com/uploads/GM37-555PM.pdf)) has **no encoder data**. It confirms 12 V 1:19 = 250 rpm no-load, 225 rpm and 2.7 kg·cm rated,
motor 1.4 A rated / 8.5 A stall, 37 mm diameter, gearbox 21.5 mm + motor 57 mm, 6 mm D output shaft 7 mm off centre, six M3 on a 31 mm circle, 330 g [MAKER].
- Pulses per motor turn: 11 in most listings, 17 in one variant. **Verify:** turn the output shaft one revolution and count.
- Supply 3.3 to 5 V [SELLER, [NFP](https://precisionminidrives.com/product/37mm-metal-dc-brush-encoder-motor-65mm-type-model-nfp-rs-555-en)]. Never 12 V.
- Wire colours: **listings contradict each other. Do not trust any**; follow the labels on the encoder board (M1, GND, C1, C2, VCC, M2).
- Extra length from the encoder: **not found**. Measure the real part.

**Unitree L2: DONE.** 12 V DC; 10 W at 25 °C; up to 13 W while self-heating (no point cloud until warm); IP54; 230 g [MAKER,
[manual](https://oss-global-cdn.unitree.com/static/Unitree%204D%20LiDAR%20L2%20User%20Manual.pdf), spec table and note 8]. Start-up inrush and voltage tolerance: **not stated**.
Set the buck-boost to 12.0 V; at 13 W the 3 A fuse and 2 A converter are enough.

**Jetson Orin Nano dev kit: DONE.** DC jack 9 to 20 V, 19 V adapter supplied [MAKER, [carrier board specification v1.0](https://cdn-reichelt.de/documents/datenblatt/A300/JETSON_ORIN_NANO_DEVKIT_CARRIER_BOARD_SPECIFICATION_SP-11324-001_V1.0.pdf)].
Adapter current (19 V / 2.37 A) is the figure already in `POWER_AND_WIRING.md`, not found again in that specification.
The pack (9.9 to 12.6 V) is inside the range but only 0.9 V above the minimum when empty, so keeping the 19 V boost is sensible.

## Task 4. Boards to buy: PARTLY (19 V boost has seller data only; several Indian prices not found)

| Item | Choice | Size, mounting holes | Price | Source |
|---|---|---|---|---|
| 12 V buck-boost (LiDAR) | **Pololu S18V20F12** (3-30 V in, 12 V, about 2 A typical) | 21.0 x 43.2 mm; 4 holes 2.18 mm at **16.6 x 38.9 mm** | US$29.95; India not found | [page](https://www.pololu.com/product/2577), [drawing](https://www.pololu.com/file/0J1417/s18v20x-step-up-step-down-voltage-regulator-dimensions.pdf) MAKER |
| 19 V boost (Jetson) | XL4016 "150 W" module, 10-32 V in, 12-35 V out | about 65 x 56.5 x 23 mm; holes **not published** | price not retrieved | [Robocraze](https://robocraze.com/products/150w-dc-dc-boost-adjustable-power-converter) SELLER |
| Side sensors (4) | **Pololu 3415 VL53L1X carrier** | 12.7 x 17.8 mm; 2 holes 2.2 mm, **12.7 mm apart** | US$22.95; India ₹2,839 ([MGSL](https://mgsl.in/products/pololu-3415)) | [drawing](https://www.pololu.com/file/0J1194/vl53l0x-vl53l1x-vl53l3cx-vl53l4cd-carrier-dimension-diagram.pdf) MAKER |
| Level camera | **Raspberry Pi Camera Module 2** (IMX219, 62 degrees) + 15-to-22-pin cable | 25 x 23.86 mm; 4 holes 2.2 mm at **21 x 12.5 mm** | ₹1,439 + GST ([Thingbits](https://www.thingbits.in/products/raspberry-pi-camera-v2-8mp)) | [drawing](https://datasheets.raspberrypi.com/camera/camera-module-2-mechanical-drawing.pdf) MAKER |
| 40 A relay / contactor | Picker PC792A 12 V socketable automotive relay | not read | ₹187 ([DigiKey India](https://www.digikey.in/en/products/detail/picker-components/PC792A-1AA-C-12S-N-X/12352847)) | DIST |
| 40 A main fuse + holder | Littelfuse holder 0FHJ1001G (40 A, 58 V) **with the fuse style it is made for** | in-line | about ₹1,104 ([DigiKey India](https://www.digikey.in/en/products/detail/littelfuse-commercial-vehicle-products/0FHJ1001G/3427057)) | DIST |

- **Fuse holder trap:** the common in-line ATO blade holders found are rated **30 A**. A 40 A fuse in one is not acceptable. Confirm the holder's rating and fuse style before ordering.
- **Relay:** check its DC contact rating at 12.6 V and that the mushroom button only switches its coil.
- **19 V boost:** at 45 W out from 9.9 V it draws about 5 A; test it under load before trusting the "150 W" label. It has no reverse-polarity protection.
- Camera cable: the Orin Nano has 22-pin connectors, so a 15-pin module needs the conversion cable
  ([NVIDIA user guide](https://developer.nvidia.com/embedded/learn/jetson-orin-nano-devkit-user-guide/howto.html)) MAKER.
- The ToF board takes 2.6 to 5.5 V and includes regulator and level shifting; with VIN at 3.3 V its I2C is safe for the ESP32.

## Task 5. Wiring and manual review: DONE (code not checked line by line)

See [review.md](review.md). Four problems would stop or endanger the one-leg build: the relay contact input, buck input and common ground are
missing from the wiring table, and the manual mounts the wheel on the motor shaft although the CAD drives it by belt.
