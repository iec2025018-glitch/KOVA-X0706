// Teensy 4.1 pins for the masqiller drive-only BENCH build (teensy_drive). The production firmware is
// ../masqiller_teensy (Stage F, all 13 axes, final 42/42 pin map); every signal shared with it uses the SAME pin
// here, so the bench harness and the robot harness are interchangeable for the drive motors:
//   encoders 0/1, 2/3, 7/8, 30/31; VNH PWM 4, 5, 6, 9; CS A0-A3; EN/DIAG 36 (board A: FL, FR) / 37 (board B: RL, RR);
//   stepper EN 10 (active LOW, 10k pull-UP = disabled at power-up); VBAT 20; E-stop sense 21.
// Only difference: Stage F drives VNH INA/INB through the 74HC595 chain (38-41, /OE on 41); this bench build has
// no steppers, so it puts INA/INB on the free STEP pins (26-29, 32-35) as direct GPIO (pull-downs on all of them).
// Teensy 4.1 I/O is 3.3 V and NOT 5 V tolerant: power the VNH5019 boards' logic (VDD) from the Teensy 3.3 V, so
// the EN/DIAG pull-ups end at 3.3 V, and clamp the CS outputs (they rise towards VSENSEH on a fault).
//
// E-STOP IS HARDWARE: the mushroom's NC contact breaks motor power (VNH VIN, stepper VMOT) through a relay /
// contactor, stop category 0; broken wire = E-stop; logic power stays on. Pin 21 only SENSES the loop.
#pragma once
#include <stdint.h>

namespace pins
{
// channel order FL FR RL RR (= protocol axes 0..3 = hardware.yaml wheel axes)
constexpr uint8_t PWM[4] = {4, 5, 6, 9};        // VNH PWM inputs, 20 kHz
constexpr uint8_t INA[4] = {26, 28, 32, 34};    // bench build only (Stage F: 74HC595)
constexpr uint8_t INB[4] = {27, 29, 33, 35};    // bench build only (Stage F: 74HC595)
constexpr uint8_t DIAG[4] = {36, 36, 37, 37};   // VNH EN/DIAG, M1 + M2 tied per board (open drain, board pull-up):
                                                // low = fault on either channel / disabled by us
constexpr uint8_t CS[4] = {14, 15, 16, 17};     // A0..A3: VNH current sense, 0.14 V/A
constexpr uint8_t ENC_A[4] = {0, 2, 7, 30};
constexpr uint8_t ENC_B[4] = {1, 3, 8, 31};
constexpr uint8_t VBAT = 20;                    // A6: pack voltage through 33k / 10k (x4.3), BATTERY side of the
                                                // contactor (still measured while the E-stop has cut motor power)
constexpr uint8_t ESTOP = 21;                   // E-stop loop SENSE, INPUT_PULLUP: LOW = NC loop closed (run),
                                                // HIGH = mushroom pressed / wire broken (stop). Interrupt on CHANGE.
constexpr uint8_t STEPPER_EN = 10;              // stepper drivers' EN (TMC2209: active LOW; 10k pull-up = off)
}  // namespace pins

namespace hw
{
constexpr float ADC_REF_V = 3.3f;
constexpr float ADC_MAX = 4095.0f;              // analogReadResolution(12)
constexpr float CS_V_PER_A = 0.14f;             // Pololu VNH5019 board (CS through 1.5 kOhm); x divider if one is added
constexpr float VBAT_DIVIDER = 4.3f;            // (33k + 10k) / 10k: MEASURE and correct
constexpr uint32_t PWM_HZ = 20000;              // VNH5019 PWM <= 20 kHz
constexpr int PWM_BITS = 12;
constexpr uint32_t FW_HEARTBEAT_MS = 100;       // the host CONFIG watchdog_ms can only tighten this
constexpr uint32_t CONTROL_US = 1000;           // 1 kHz control + safety tick
}  // namespace hw
