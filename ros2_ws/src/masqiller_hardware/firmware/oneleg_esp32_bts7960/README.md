# One-leg rig: drive current limit and stall cutoff (ESP32 + BTS7960)

Added 31 Dec 2026 because the partner's one-leg test sketch drives the GM37-555 with no current limit
(stall 8.5 A). **Unverified on hardware.** Only the logic (`current_guard.h`) is host-tested; the Arduino sketch
has not been compiled here (no ESP32 toolchain).

- Logic test: `g++ -std=c++17 -Wall -Wextra -o test_current_guard test_current_guard.cpp && ./test_current_guard`
- Wiring added to the manual: BTS7960 R_IS -> GPIO 36, L_IS -> GPIO 39, each through 1 kohm with a 3.3 V clamp.
  Read the warnings at the top of the sketch (IS resistor value, calibration) before connecting.
- Limits (updated 1 Jan 2027 from a flat 6.5 A, which was 1.8x the gearbox rating): 3.7 A fold-back with 5.5 A for
  0.5 s, 7 A for 20 ms, 3.5 A continuous with I2t 30 A2s, stall 0.5 s. Same numbers as the
  Teensy 555 build and `masqiller_safety` (all assumed, need a bench test). Keep the 10 A fuse and e-stop.

Updated 1 Jan 2027: the sketch now needs an NC stop button from GPIO4 to GND (without it the motor will not run),
stops after 10 s without a typed command, and no longer evaluates `Serial.parseInt()` several times (it always
gave 0, so the motor could not run).
