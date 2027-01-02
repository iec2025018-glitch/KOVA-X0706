# Task 5. Wiring and one-leg manual review (2 Jan 2027)

Desk review of `docs/POWER_AND_WIRING.md` and the Claude Doc "Masqiller: one-leg build manual" (revision 13, read only, **not edited**).
Its test code was not checked for syntax or logic line by line: the text export mangles it. Nothing was tested on hardware.

## One-leg manual: fix before powering (most serious first)

| # | Where | Problem | Why it matters | Fix |
|---|---|---|---|---|
| 1 | Wiring table, "Relay output" | Nothing connects the battery to the relay's contact input | Motors get no power, or someone wires it by guess and bypasses the stop button | Add: fused battery positive to relay COM; relay NO to the drivers |
| 2 | Wiring table | The buck converter's 12 V input is not listed | ESP32 has no supply | Add: fused battery positive (before the relay) to buck IN+ |
| 3 | Wiring table | No common ground row | Signals float; ESP32 resets or motors run erratically | Battery negative to buck, drivers, ESP32 and encoders at one point |
| 4 | Assembly step 2 and parts list | "wheel hub on the motor shaft", but the CAD has the wheel on its own 8 mm axle, belt driven | The leg cannot be built as written; the motor shaft would carry the wheel load | Follow the CAD: axle, two bearings, belt and pulleys (`change_reasons/59`) |
| 5 | BTS7960 VCC = 5 V with 3.3 V signals | The common module buffers inputs with a 74HC244, which at 4.5 V needs 3.15 V to read high ([TI](https://www.ti.com/lit/ds/symlink/sn74hc244.pdf)), about 3.5 V at 5 V | PWM or enable may be read unreliably | Power BTS7960 VCC from 3.3 V (check your board has that buffer), or add a level shifter |
| 6 | Drive driver | No current limit; the IS pins are unused | The 555 draws 8.5 A at stall and can exceed the gearbox's 15 kg·cm momentary limit | Use the repo's `firmware/oneleg_esp32_bts7960/` (current limit and stop input); read its wiring warnings first |
| 7 | Stop button | The ESP32 cannot see it was pressed | A motor can restart on release (the manual relies on typing `x`) | Wire a second contact block to a GPIO (GPIO4 in the repo sketch) |
| 8 | Lift motor, "150 to 300 rpm" | Design now uses 400 to 600 rpm; 150 rpm gives 5 mm/s | Rover leveling is too slow | See task 2. Note: Pololu 20.4:1 is rated 1.85 kg·cm continuous, just under the manual's 2; the 34:1 meets 2.75 but only 300 rpm. Project calculation needs 0.7 |
| 9 | `countsPerMm = 190` | Depends on the motor: about 122 for Pololu 20.4:1 counting one edge of one channel | Wrong height until calibrated | Run the `c` calibration before any long move |
| 10 | Wire sizes | "thick for power" | Undersized wire overheats before a 10 A fuse blows | 16 AWG or thicker for battery, relay and motor power |
| 11 | Parts list | No low-voltage alarm | LiPo can be over-discharged | Add a balance-lead buzzer |
| 12 | Order of assembly | "Mark the straight-ahead wheel position" appears twice | Cosmetic | Delete one |

Checked and OK: DRV8825 reference 0.85 V (about 1.2 A in full step on boards where peak = 2 x Vref); 100 uF on VMOT; pull-downs on the enable
lines and pull-up on the stepper enable; encoder power at 3.3 V; external pull-ups on GPIO 34/35 (which have none inside); normally closed limit switch.

## Full-rover wiring (`POWER_AND_WIRING.md`)

| Check | Result |
|---|---|
| Common ground | OK: one star point at battery negative |
| Relay and converter inputs all connected | OK in the power tree |
| Fuse against wire | OK on paper: 40 A on 12 AWG, 20 A on 14 AWG, 10 / 7.5 / 3 A on 18 AWG |
| E-stop and master switch cut motor power | OK since the 1 Jan change (coil fed from the switched side) |
| 3.3 V only into ESP32 pins | OK for the ToF boards and encoders powered at 3.3 V; **555 encoder must be powered at 3.3 V**, never 5 V or 12 V |
| Main fuse holder | **Problem:** common ATO in-line holders are rated 30 A; buy a 40 A rated one (task 4) |
| XT60 | Rated below the 40 A fuse (the document already says to check temperature or use XT90) |
| Contactor against motor capacitors | Not analysed: 4 x 1000 uF charge through the contact at switch-on; check for contact sticking in the bench test |
