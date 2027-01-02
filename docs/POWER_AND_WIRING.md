# masqiller: power, wiring and battery protection (31 Dec 2026)

Paper design. **Nothing here has been built or measured.** Check every voltage with a multimeter before connecting the Jetson or LiDAR.

## 1. Current budget (battery side, 3S LiPo, 9.9 to 12.6 V)

| Load | Basis | Typical | Worst |
|---|---|---|---|
| 4 x 555 drive motors | 1.4 A rated each; 6.5 A firmware limit (only in build `teensy41_555`). Battery current = duty x motor current, about 5.4 A each at a limited stall | 5.6 A | 22 A |
| 4 x 25GA-370 lift motors | sellers' stall figures 1.2 to 2 A, no datasheet | 0 (screw holds) | 8 A |
| 5 x NEMA17 (4 steer + width) | estimate: 2 coils x I^2 x 1.4 ohm at 1.0 to 1.4 A plus driver loss, about 4 to 7 W each | 2.5 A | 3.5 A |
| Jetson Orin Nano + D435i, Teensy, ESP32, sensors on its USB | supplied adapter 19 V / 2.37 A = 45 W; about 25 W assumed typical; 90 % regulator | 2.5 A | 5 A |
| Unitree L2 LiDAR | 10 W typical, 13 W peak (reseller listings); 85 % regulator | 1.1 A | 1.5 A |
| **Total** | | **about 12 A** | **about 40 A** |

With lift steppers instead of DC lifts: four more steppers (about +3 A), no lift motors (-8 A).
Runtime, 5000 mAh with 80 % used: about 20 minutes at 12 A.

## 2. Power tree

```
Battery 3S 5000 mAh (XT60)
 +-- 40 A main fuse, within 10 cm of the battery
      +-- INA226 2 mOhm shunt (>= 5 W)
           +-- master switch -- battery voltage divider (33k/10k)
           |     +-- 7.5 A fuse -- boost converter 19 V, >= 4 A ---------- Jetson barrel jack (centre positive)
           |     +-- 3 A fuse ---- buck-boost 12 V, >= 2 A -------------- Unitree L2 (DC3.5 x 1.35)
           +-- E-stop contactor (coil fed FROM THE MASTER SWITCH output, through the mushroom button;
                 diode across the coil, contacts >= 40 A DC)
                 +-- 20 A fuse -- VNH5019 board A (FL, FR)
                 +-- 20 A fuse -- VNH5019 board B (RL, RR)
                 +-- 10 A fuse -- stepper drivers
                 +-- 10 A fuse -- 4 x DRV8871 (DC lift option)
Battery balance lead -- LiPo buzzer alarm (independent of all the above)
```

**Why the main fuse changes from 30 A to 40 A.** The sim showed 31 to 38 A peaks. Those runs had a 12 A per motor limit, not 6.5 A.
A 30 A ATO blade is not guaranteed to open below 135 % (40 A), so 38 A would probably not blow it at once, but it would run far above its rating with no margin.
A 40 A blade on 12 AWG still opens quickly on a short circuit. The XT60 (30 A continuous, 60 A short) then becomes the warm part: check its temperature in the load test, or use XT90.
This is only right **with** the 6.5 A firmware limit. Without it, keep 30 A and do not stall the wheels.

**Jetson and LiDAR regulators.** The Orin Nano jack is quoted as 9 to 20 V (sources disagree on the lower end), and the pack can sag to 9 V, so do not wire it straight to the battery: use a boost to 19 V.
The L2 wants 12 V and the pack is both above and below that, so a plain buck or boost will not do: use a buck-boost. Set both outputs with a meter before plugging anything in.

**Wire.** Battery, fuse, shunt, contactor: 12 AWG. Each motor driver board: 14 AWG. Stepper and lift rails, motor leads, Jetson, LiDAR: 18 AWG. Signals: 24 to 26 AWG.

**Grounding.** One star point at the battery negative. Motor driver returns go straight to it with their own thick wires, never through the Teensy, ESP32 or Jetson ground. USB already ties the logic grounds together, so run no extra ground loop between boards.
Put 1000 uF / 25 V at each motor driver board and at the stepper rail. Twist each motor's pair and keep encoder wires away from motor wires.

**Battery current reading.** The default INA226 scaling tops out at 32.7 A. Build with `-DMASQ_INA226_40A` to read up to 40.9 A.

**Updated 1 Jan 2027 (audit).**
- The coil used to be fed ahead of the master switch: with the switch off the motor rail stayed live and the coil drained the pack. Feed it from the switched side. The same applies to an optional low-voltage disconnect: the coil must be behind it.
- The voltage divider moved behind the switch, so it no longer back-feeds an unpowered Teensy.
- The firmware motor limit is now 3.7 A sustained with 5.5 A for 0.5 s (was 6.5 A). Worst drive current is therefore about 22 A in a burst and 15 A sustained, even at full duty, and the "about 40 A worst" total above still covers it.

## 3. Low battery: what existed and what was added

Already in the Teensy firmware (per cell): 3.50 V warn, 3.40 V half speed, 3.30 V stop and latch, 3.0 V instant floor. `/battery_state` is published.
Missing: nothing told a person, nothing covered a bench test without the Teensy, and the Jetson and LiDAR keep draining after the motors stop.

Added:
1. **Buzzer on the balance lead** (buy; set 3.5 V per cell). Works for the one-leg test too.
2. **`battery_watch.py`** (opt-in): warns at the same thresholds, publishes `/battery_alarm` and `/diagnostics`, and after 30 s critical runs `shutdown_command` if one is given (empty by default).
   `ros2 run masqiller_hardware battery_watch.py --ros-args -p shutdown_command:="systemctl poweroff"` (check that your user may power off without a password).

The LiDAR stays powered after the Jetson shuts down: switch the master switch off, or add a low-voltage disconnect module (about 9.6 V) before the master switch.

## 4. Which boards for the full rover

A "one ESP32 per leg" layout needs about 12 pins per leg, 48 for four legs; two ESP32s have about 40 usable. So do not scale the one-leg sketch up.

| Board | Does | State |
|---|---|---|
| Teensy 4.1 | 4 drive motors, 9 steppers, 8 AS5600, 3 IMUs, INA226, E-stop. **Covers the whole rover with stepper lifts** (pin map `include/pins.h`, all 42 pins used) | written, host-tested |
| ESP32 no. 1 (sensor board) | 8 VL53L1X | outline |
| ESP32 no. 2 (lift board) | **only for DC lifts**: 4 x 25GA-370 with encoder and bottom switch | new skeleton `firmware/lift_board/` |

With DC lifts the Teensy's lift STEP pins (29, 32, 33, 34) and four lift AS5600 go unused.

### Lift board pin map (ESP32-WROOM-32 DevKit)

| Leg | DRV8871 IN1 / IN2 | Encoder A / B | Bottom switch (NC to GND) |
|---|---|---|---|
| FL | 16 / 17 | 26 / 27 | 34 |
| FR | 18 / 19 | 32 / 33 | 35 |
| RL | 21 / 22 | 13 / 14 | 36 |
| RR | 23 / 25 | 4 / 5 | 39 |

E-stop sense: 15. Pins 34 to 39 need external 10 kOhm pull-ups. Encoders are powered from 3.3 V. DRV8871 ILIM 32 kOhm (about 2 A; check the TI datasheet).

Not done: the sketch has not been compiled for ESP32, gains and counts per mm are placeholders, and the ROS hardware plugin does not talk to this board yet.

## 5. Added 2 Jan 2027 (change 66): side-drop sensors and level front camera

Updated because drops beside the rover were not sensed and furniture was seen too late. Section 4's "8 VL53L1X" is superseded: 12.

| Load | Extra estimate | Basis |
|---|---|---|
| 4 more VL53L1X on the sensor board | about 0.4 W (80 mA at 5 V) | assumes 20 mA each; not measured |
| IMX219 on the Jetson's second CSI port | about 1 W, out of the Jetson's supply | estimate, not measured |

Both are small against the existing margin; no fuse or converter changes. Side sensor XSHUT pins: FL 16, FR 17, BL 18, BR 19
(`firmware/sensor_board/tof_table.h`; 16 and 17 are not available on ESP32-WROVER modules). I2C addresses 0x38 to 0x3B.
Twelve sensors on one bus with half-metre stubs has not been tried.

## Sources
- Jetson: [NVIDIA getting started](https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit), [forum on jack range](https://forums.developer.nvidia.com/t/orin-nano-dev-kit-input-voltage/251158), [RidgeRun wiki](https://developer.ridgerun.com/wiki/index.php/NVIDIA_Jetson_Orin_Nano/Introduction/Carrier_Boards/NVIDIA_developer_kit)
- L2: [Unitree user manual](https://oss-global-cdn.unitree.com/static/Unilidar%202%20User%20Manual.pdf), [reseller specs](https://rcdrone.top/products/unitree-4d-lidar-l2)
- Fuse: [Littelfuse 287 ATOF](https://www.littelfuse.com/products/fuses/automotive-passenger-car/blade-fuses/287.aspx) (figures taken from search summaries of the catalogue)
