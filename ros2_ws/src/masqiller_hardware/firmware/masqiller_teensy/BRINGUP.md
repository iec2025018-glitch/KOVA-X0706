# masqiller Teensy 4.1 firmware: wiring, flashing, bring-up

Stage F, 11 Dec. One Teensy 4.1 runs all of these:

- 4 × GM37-555PM 12 V 1:19 wheel motors (Hall encoders, 836 counts per wheel rev, MEASURE) on 2 × Pololu Dual VNH5019 boards. Wire each board's VDD to 3.3 V, or EN/DIAG has no pull-up. (Updated 1 Jan 2027; the JGB37-520 is superseded: env `teensy41_520`.)
- 9 STEP/DIR steppers: 4 steering, 4 lifts, 1 width belt.
- 8 × AS5600 encoders behind a TCA9548A multiplexer.
- 3 × BMI088 IMUs.
- An INA226 battery monitor.
- The E-stop sense input.

The board is linked to the Jetson over USB using **binary protocol v2**, documented in `masqiller_hardware/include/masqiller_hardware/protocol.hpp`. The ROS side is the `masqiller_hardware/MasqillerSystem` plugin, configured by `masqiller_bringup/config/hardware.yaml`.

| Path | Contents |
|---|---|
| `lib/masq_core/` | All firmware logic, hardware independent (`fw::Firmware`, `fw::Hal`). |
| `src/main.cpp` | Teensy HAL and interrupt wiring. |
| `include/pins.h` | The pin map. |
| `test/host/` | `make` runs the host unit tests (85 core + 9 + 3 motor-protection), the gains.h identity check and the `main.cpp` syntax check against stubs. `make fw_sil` builds the firmware on a pty for software-in-the-loop with the ROS plugin. |
| `tools/fw_console.py` | Bench console, stdlib only. Commands: ping, state, duty, vel, steer, home, calib, imu, clear. |

The firmware links these libraries unmodified, from `../teensy_drive/lib`:

- `masq_safety`: SafetyCore (heartbeat, battery stages, I²t, thermal, latching, re-arm from zero).
- `masq_link`: v1 framing.
- `masq_steer_enc`: As5600Bus and AxisController.

## 1. Pin map and wiring requirements

Teensy 4.1 I/O is **3.3 V and NOT 5 V tolerant**. All 42 edge pins are used. SD-socket pins 42–47 are the expansion/debug reserve; pin 42 is TIMING_PROBE when built with `-DMASQ_TIMING_PROBE`.

| Pin | Function | Wiring requirement |
|---|---|---|
| 0 / 1 | Wheel FL encoder A / B (QuadEncoder ENC1, XBAR) | **Power every encoder from 3.3 V.** The JGB37 Hall board pulls A/B up to its VCC, so at 5 V it would drive 5 V into the Teensy. |
| 2 / 3 | Wheel FR encoder A / B (ENC2) | Same |
| 7 / 8 | Wheel RL encoder A / B (ENC3) | Same |
| 30 / 31 | Wheel RR encoder A / B (ENC4) | Same. wheel_pi's 36/37 were moved here because they share XBAR inputs IN16/IN17 with pins 1/0. |
| 4, 5, 6, 9 | VNH PWM FL, FR, RL, RR (FlexPWM2, 20 kHz, 12 bit) | **10 kΩ pull-down on each**, so the motors are off while the Teensy is in reset or being flashed. |
| 14, 15, 16, 17 | VNH CS FL, FR, RL, RR (A0–A3; 0.14 V/A) | **1 kΩ series resistor + BAT54S clamp to 3.3 V/GND.** CS reaches 4.2 V at 30 A. |
| 36 | EN/DIAG of board A (M1 and M2 EN/DIAG tied together) | Uses the Pololu on-board pull-up. The firmware drives it LOW to disable and releases it to run; LOW while released means a chip fault. |
| 37 | EN/DIAG of board B | Same |
| 22, 26, 27, 28 | STEP, steering FL, FR, RL, RR | Direct |
| 29, 32, 33, 34 | STEP, lifts FL, FR, RL, RR | Direct |
| 35 | STEP, width belt | Direct |
| 10 | Common stepper EN (active low) | **10 kΩ pull-UP to 3.3 V**: every driver stays OFF until the firmware enables it. |
| 38, 39, 40 | 74HC595 DATA, CLK, LATCH (3 chips in a chain) | 74HC595 at 3.3 V, 100 nF per chip |
| 41 | 74HC595 /OE | **10 kΩ pull-UP**: outputs stay Hi-Z until the firmware has latched the all-safe pattern. |
| 11, 12, 13 | SPI0 MOSI, MISO, SCK: 3 × BMI088 | BMI088 at 3.3 V. Keep the runs short (< 10 cm) at 8 MHz. |
| 18, 19 | Wire SDA0 / SCL0: TCA9548A (0x70) → 8 × AS5600 (0x36) | 2.2 kΩ pull-ups on the Teensy side, 4.7 kΩ on each module. AS5600 at 3.3 V with VDD3V3 tied to VDD5V. |
| 23 | TCA9548A RESET | 10 kΩ pull-up |
| 24, 25 | Wire2 SCL2 / SDA2: INA226 (0x40) on its own bus | 2.2 kΩ pull-ups. **Use a 2 mΩ shunt**: the common R100 modules read only 0.8 A. |
| 20 | VBAT (A6): pack through 33 kΩ / 10 kΩ (× 4.3) | **Put the divider on the BATTERY side of the contactor**, so it still reads with the E-stop open. |
| 21 | E-stop SENSE (INPUT_PULLUP) | NC contact to GND. LOW = loop closed (run); HIGH = pressed **or a broken wire** (stop). |
| 42 | TIMING_PROBE (SD socket) | Optional |

74HC595 bits (bit 0 is shifted out last):

| Bits | Function |
|---|---|
| 0–8 | DIR of steer FL/FR/RL/RR, lift FL/FR/RL/RR, width |
| 9 + 2k / 10 + 2k | INA / INB of wheel k |
| 17–22 | BMI088 CS: A accel, A gyro, B accel, B gyro, C accel, C gyro |
| 23 | Status LED: on in READY/DRIVING |

**Add 10 kΩ pull-downs on all 8 INA/INB lines.** The 595 outputs are Hi-Z until /OE goes low, so the pull-downs hold every bridge in brake.

**The E-stop is hardware first.**

- The NC mushroom drops a contactor (or relay) that cuts **VNH VIN and stepper VMOT** (stop category 0). The Teensy, Jetson and sensors stay powered.
- Pin 21 only *senses* the loop. Its interrupt also sets PWM to 0, pulls EN/DIAG low and switches the stepper EN off within microseconds (direct GPIO, never through the 595). If the interrupt is missed, the 1 kHz poll catches it within 1 ms.
- Releasing the mushroom does **not** restart anything. The firmware fault stays latched until `/safety/reset`:
  1. The safety supervisor accepts the reset only from a ~0 command with the loop closed.
  2. The supervisor then publishes `/estop false` and `/safety/hw_reset`.
  3. The plugin sends CLEAR_FAULTS in the next 5 CMD frames.
  4. The firmware clears only from a ~0 command.

  A raw `/estop false` does not clear a firmware fault.

**Stepper drivers: TMC2209 is ASSUMED. Confirm it.**

- Standalone STEP/DIR mode, 1/16 microsteps (MS1 = MS2 = VIO), no UART. Set Vref for about 1.4 A RMS on the steering drivers (5:1 reduction; needs a heatsink and airflow), 1.0 A on the others (PR42HS40-1504: 1.5 A rated). A DRV8825 or A4988 also needs nSLEEP and nRESET tied high. (Updated 1 Jan 2027 from 1.0 A for all.)
- A4988 or DRV8825 drivers also work: their EN is also active low (`STEPPER_EN_ACTIVE_LOW`, in `fw_config.h`). Set their microstep pins to 1/16.

**Required power-up behaviour**, verified by the host test `[power-up]`:

1. The 595 stays Hi-Z.
2. PWM goes to 0, EN/DIAG low and stepper EN off, all through direct GPIO.
3. The safe pattern is clocked in and latched: DIR 0, INA = INB = 0 (brake), every IMU CS high.
4. Only then does /OE go low.

Nothing moves before the first CMD from the host.

## 2. Toolchain (not installed on the Jetson yet)

None of `pio`, `arduino-cli` or `teensy_loader_cli` is installed. Pick one option.

**PlatformIO (recommended):**

```bash
python3 -m venv ~/.venvs/pio && ~/.venvs/pio/bin/pip install -U platformio
ln -s ~/.venvs/pio/bin/pio ~/.local/bin/pio
# PJRC udev rule, so flashing works without root (needs sudo once):
curl -fsSL https://www.pjrc.com/teensy/00-teensy.rules | sudo tee /etc/udev/rules.d/00-teensy.rules
# serial symlink used by hardware.yaml:
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{idProduct}=="0483", SYMLINK+="masq_teensy", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-masq-teensy.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# vendor the hardware quadrature decoder library (not bundled with Teensyduino):
cd ~/ros2_ws/src/masqiller_hardware/firmware/masqiller_teensy
git clone --depth 1 https://github.com/mjs513/Teensy-4.x-Quad-Encoder-Library lib/QuadEncoder
pio run -e teensy41                  # first run downloads the teensy platform + toolchain (~300 MB)
pio run -e teensy41 -t upload        # press the Teensy button if the loader asks
```

Without QuadEncoder, build `pio run -e teensy41_pjrc_encoder`. That uses the interrupt-driven Encoder library bundled with Teensyduino, which costs about 1 µs per edge and about 12 % CPU at full speed.

**Alternative:** use Arduino IDE 2 with Teensyduino (board-manager URL `https://www.pjrc.com/teensy/package_teensy_index.json`). Copy `lib/*` and `../teensy_drive/lib/*` into the sketchbook `libraries/` folder, and `src/main.cpp` with `include/pins.h` into one sketch.

Before every flash, run the host checks:

```bash
make -C test/host
```

Expected output: `85 passed, 0 failed`, `gains.h: identical to wheel_pi` and `src/main.cpp: syntax OK`.

## 3. Multimeter checks (no Teensy, then Teensy without motor power)

1. **Motor power off** (contactor open, or VIN unplugged):
   - Continuity from each Teensy GND to the VNH GND, the stepper-driver GND and the BMI088/AS5600 GND.
   - Resistance PWM→GND ≈ 10 kΩ on pins 4/5/6/9.
   - Resistance INA/INB→GND ≈ 10 kΩ.
   - Resistance pin 10→3.3 V and pin 41→3.3 V ≈ 10 kΩ.
2. **Logic only** (USB powered, no firmware yet, or the Teensy held in reset):
   - Pins 4/5/6/9 read 0 V.
   - Stepper EN reads 3.3 V (drivers off).
   - Every 595 output reads Hi-Z: INA/INB at 0 V through the pull-downs.
3. **Encoder supply:** 3.3 V at every JGB37 Hall board. With a wheel turned by hand, A/B toggle between 0 and 3.3 V, **never 5 V**.
4. **VBAT pin 20:**
   - 12.6 V pack → 2.93 V (× 4.3). Correct `VBAT_DIVIDER` if it differs by more than 1 %.
   - With the E-stop pressed it must still read the pack (divider on the battery side).
5. **CS pins** read about 0 V at rest. **E-stop pin 21:** 0 V with the loop closed, 3.3 V pressed, 3.3 V with a wire unplugged.

## 4. First power-up and one-wheel test (robot ON BLOCKS, wheels free)

```bash
tools/fw_console.py ping                    # PONG: protocol v2, firmware 2.0, 13 axes, board clock
tools/fw_console.py state --secs 2          # fsm, faults, vbat (compare with the multimeter), ibat
tools/fw_console.py imu --secs 2            # 400 Hz, 3 x BMI088 near (0, 0, 9.81) m/s^2 when level
```

- Expected faults at the first boot:
  - `UNCALIBRATED`: no AS5600 zero yet.
  - `NO_SAVED_POS`: no width position saved.
  - `NO_HOST_YET` / `HEARTBEAT` while nothing streams.
- `IMU*`, `INA226` or `ENC` mean a wiring problem.

```bash
tools/fw_console.py duty --wheel 0 --duty 0.15 --secs 2
```

1. The FL wheel turns slowly, and `rad/s` must be **positive** for a forward roll.
2. If the wheel runs backwards, swap the motor leads. If the speed has the wrong sign, flip `WHEEL_ENC_SIGN[k]` in `fw_config.h`.
3. Repeat for wheels 1–3. The right side is mirrored: expect to swap leads or signs there.

A **wrong encoder sign is caught** anyway: duty and speed disagree for 250 ms, so the polarity fault latches and the bridges are disabled. Clear it with `tools/fw_console.py clear` after fixing the sign.

```bash
tools/fw_console.py vel --wheel 0 --rad-s 5 --secs 3   # closed loop (wheel_pi gains): settles at 5.0 rad/s
```

## 5. Steering homing and CALIB

The AS5600 steering axes home at power-up without moving: the absolute angle is read within about 20 ms.

1. Set each steering module straight ahead with the alignment jig, motor power off.
2. Run `tools/fw_console.py calib --mask 0x00F0` (bits 4–7 = steering FL FR RL RR). This stores the four raw readings in EEPROM.
3. `state` must now show all four steering angles within about 0.5° of 0 and no `UNCALIBRATED` for them.
4. Turn a wheel module by hand to about 30° and power-cycle: `state` reports about 0.52 rad.
5. With motor power on:

   ```bash
   tools/fw_console.py steer --axis 4 --rad 0.3
   ```

   The module turns and the reported angle matches a protractor. If it turns the wrong way, flip `STEP_DIR_INVERT[i]`. If it turns the right way but the reading runs backwards, flip `ENC_SIGN[i]`.

**Lifts:**

- With nothing saved, `HOME` (mask `0x0F00`) seeks the bottom stop at 2 mm/s and stops when the AS5600 stalls. The zero is calibrated there if it never was. From 80 mm this takes up to 40 s; homing_timeout is 55 s.
- Afterwards the position is saved to EEPROM while at rest (rate-limited) and invalidated before every move. A normal power-up is then homed from the AS5600 plus the saved turn count without moving.
- **Watch the first seek.** A lead screw driven into a hard stop can jam. Stop it with the E-stop if the carriage does not stop cleanly, and lower `LIFT_SEEK_M_S` if needed.

**Width** is open loop. Its position is restored from EEPROM; if nothing is saved, it is assumed 0 (`NO_SAVED_POS`). Power up at the CAD home the first time.

## 6. Robot on blocks with ROS

```bash
ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=false sensors:=false
python3 ~/ros2_ws/src/masqiller_bringup/tools/mock_selftest.py      # the same 13 checks as the mock
```

Check the following:

- `/diagnostics`, masqiller_hardware status: board0_fsm READY, board0_faults none.
- `/imu/{a,b,c}/data` at 400 Hz, stamped with the board clock mapped to the host.
- `/battery_state`.
- Calibration through ROS: `ros2 topic pub --once /hardware/calib_zero std_msgs/String "data: steer"`.
- Press the mushroom: wheels and steppers stop, and fsm shows ESTOP. Release it, then send `/safety/reset` with the sticks centred.

## 7. On the ground

1. Start in an open area at reduced speed (`max_velocity` in hardware.yaml) with a second person on the mushroom.
2. Check each item:
   - Straight line: odometry against a tape measure.
   - Spin in place.
   - A 1 m square via `/cmd_vel`.
   - The wheel-command watchdog: kill teleop and the wheels stop within cmd_timeout.
   - The firmware heartbeat: unplug USB and the wheels brake within 100 ms.
3. Then tune: `~/swerve_metrics/masqiller_tests/pid/` (bench_identify.py → re-tune → regenerate gains.h → `make -C test/host` checks the copy).

## Timing, rates, budgets (host-measured)

**Interrupts:**

| Interrupt | Source | Priority | Work |
|---|---|---|---|
| E-stop | GPIO | 0 | Stop outputs |
| PIT | 50 kHz | 16 | StepGen DDA: 9 axes, up to 25 kHz each; the lift needs 19.2 kHz. Also the 10 kHz wheel-edge poll. |
| IRQ_SOFTWARE | 1 kHz | 64 | Control: safety core, wheel PI, 9 AxisController planners, FSM |

The control interrupt is a separate IRQ, so it never blocks the step DDA. All IntervalTimers share one PIT IRQ, which is why control does not use one.

**Main loop:**

- USB frames: a CMD arrives at 100 Hz, and each is answered by one STATE2.
- BMI088 × 3 at 400 Hz, stamped at the SPI read.
- One AS5600 every 500 µs: 8 channels at 250 Hz each.
- INA226 at 100 Hz.
- EEPROM writes, at most one every 2 s.

**I2C0 budget:** 41 % at 400 kHz, including STATUS/AGC reads every 16th pass and 1 % retries. That is under the 70 % limit, so all 8 sensors read at 250 Hz.

## Changes of 1 January 2027 (hardware audit): read before powering

- **Current sense** is now read as motor current directly (it used to be divided by duty). **Bench check before trusting any limit:** wheel off the ground, put a multimeter in series with one motor, run `duty` at 0.2, 0.4 and 0.6 with a load by hand, and compare with the reported current. If the meter shows about the reported value x duty, stop: the old formula was right for your board.
- Motor limit 3.7 A sustained, 5.5 A for 0.5 s (was 6.5 A). `stuck_escape` on the real robot needs `stall_current` of 2.8 or less, or it never sees a stall.
- **Steering must be calibrated (`calib`) before the wheels will drive** in velocity mode; uncalibrated steering ignores position targets. The bench `duty` command still works.
- A wrong-polarity fault now brakes the wheels (was coast) and clears only with a zero wheel command.
- **Lift seek:** goes down to the stall, then backs off 3 mm to prove the motor moves. It fails on a dead encoder, an unplugged motor, or a stall that does not match the calibrated zero (within 0.2 mm, modulo the 2 mm lead). Without a calibrated zero nothing is saved: it seeks again each power-up. **To calibrate:** after the seek the lift sits 3 mm up, so command it to 0, check it is on the stop, then `calib`. A jam can still be taken for the bottom; only a bottom switch closes that.
- Steering scale is 2546.479 (5:1). A 3:1 build needs `-DMASQ_STEER_GEAR=3.0` and `scale: 1527.887`.
- Not done: no hardware watchdog on the Teensy (a hung control interrupt holds the last PWM); PONG does not report the motor variant, so check that firmware and `hardware.yaml` match.
