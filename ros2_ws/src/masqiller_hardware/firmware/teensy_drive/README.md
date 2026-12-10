# teensy_drive: drive-motor safety firmware (bench build) + the shared safety core

The robot runs `../masqiller_teensy`, the Stage F firmware with all 13 axes on one Teensy 4.1. It links
`lib/masq_safety` (SafetyCore) and `lib/masq_link` from here unmodified. This directory is the **drive-only
bench build**: 4 × JGB37-520 on 2 × Pololu Dual VNH5019, protocol v1, board 0 axes 0-3. It uses the same pins as
Stage F for every shared signal (`include/pins.h`).

It has **not been compiled for the Teensy yet**: neither PlatformIO nor arduino-cli is installed. What exists:
- Host tests (g++): `make -C test/host` builds and runs `test_safety_core` (44 checks) and `test_link` (223 checks).
  `test_link` checks the codec byte for byte against `masqiller_hardware/src/protocol.cpp`. The same command also
  syntax-checks `src/main.cpp` against Arduino stubs.
- Teensy build: `pio run -e teensy41 -t upload`, or Teensyduino. `Encoder.h` ships with Teensyduino.

## E-stop wiring (hardware first, stop category 0)

- **The cut is in hardware.** The mushroom is a normally-closed contact in the coil circuit of a relay or contactor.
  That relay breaks **motor power only**: VNH5019 VIN (both boards) and every stepper-driver VMOT. No firmware or
  ROS state can keep a motor live.
- **Fail-safe wiring.** A broken wire opens the loop, which means E-stop.
- **Logic stays powered.** Teensy, Jetson, sensors and the drivers' 3.3 V logic side stay on, so the stop can be
  reported.
- **Pin 21 only senses.** A second NC contact (or the relay's auxiliary contact) runs from pin 21 to GND, with
  `INPUT_PULLUP`. LOW means the loop is closed (run); HIGH means pressed or a broken wire. Add an RC filter
  (10 kΩ / 100 nF) against noise; the firmware reacts on the first edge.
- **On the edge**, the ISR also disables both VNH boards (EN/DIAG pulled low, INA = INB = 0) and the stepper drivers
  (EN HIGH). The core then LATCHES the stop, so nothing restarts when the contactor closes again.
- **Release** takes two steps:
  1. Reset the mushroom.
  2. Request a reset on `/safety/reset` (topic `std_msgs/Empty` or service `std_srvs/Trigger`; from the
     keyboard, gamepad or dashboard). `safety_supervisor` accepts it only from a ~0 command with the loop closed.
     It then publishes `/estop false` (releases the plugin's latch) and `/safety/hw_reset`, which makes the plugin
     send CMD `CLEAR_FAULTS`. The firmware clears only when pin 21 reads LOW, and re-arms only from a ~0 command.
- **VBAT divider (pin 20).** Put it on the **battery** side of the contactor. Otherwise an E-stop reads as a 0 V
  pack and latches a battery stop as well.

## Other wiring notes

- Power the VNH5019 boards' VDD (logic) from the Teensy 3.3 V. Teensy 4.1 pins are not 5 V tolerant.
- **Clamp the CS outputs.** On a fault the VNH CS pin rises towards VSENSEH (above 3.3 V). Fit a 1 kΩ series
  resistor plus a BAT54S to 3.3 V / GND on A0-A3, or a divider (then change `CS_V_PER_A`).
- **EN/DIAG is tied per board** (36 = FL + FR, 37 = RL + RR). A DIAG fault on one channel therefore shows on both
  channels of that board.
- **Power-up state.** Stepper EN (pin 10) has a 10 kΩ pull-up, so the TMC2209 drivers start disabled. INA, INB and
  PWM have pull-downs.

## Safety core limits (same numbers as `masqiller_safety/config/safety.yaml`)

| Check | Limit | Action |
|---|---|---|
| Host heartbeat | No valid CMD for min(CONFIG `watchdog_ms`, 100 ms) | Brake all wheels; resume only from a ~0 command |
| E-stop loop | Pin 21 HIGH, or an ISR edge | Latched; VNH outputs disabled |
| VNH EN/DIAG low | The chip's thermal shutdown, short circuit, under- or over-voltage | Latched; outputs disabled |
| Over-current | > 5 A for 20 ms, or I²t above 0.8 A continuous > 2.0 A²s (stall at 1.25 A trips in 2.17 s) | Latched; brake |
| Temperature | First-order I²R estimate. Motor: 10 Ω, 15 K/W, 15 J/K, warn 100 / limit 110 / stop 120 °C. Driver: 36 mΩ, 40 K/W, 2 J/K, 110 / 125 / 140 °C | Limit: speed × 0.5. Stop: latched |
| LiPo, per cell | Sag-filtered loaded voltage: warn 3.5 V, limit 3.4 V, stop 3.3 V; hysteresis 0.05 V, 0.5 s confirmation; floor 3.0 V held 0.3 s | Limit: speed × 0.5. Stop: latched |

Protocol additions (also in `protocol.hpp`):
- CMD bit 2: `CLEAR_FAULTS`.
- STATE status bits: 0x10 `LATCHED`, 0x20 `OVERCURRENT`, 0x40 `OVERTEMP`, 0x80 `LOWBATT`.
- Axis flags: 0x40 `OVERCURRENT`, 0x80 `OVERTEMP`.

**Not yet set:** the PI gains in `src/main.cpp` are placeholders until the one-motor bench test (see
`~/swerve_metrics/masqiller_tests/pid`).
