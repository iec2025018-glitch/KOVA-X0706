// Teensy 4.1 pin map for the masqiller drive board (2 x Pololu Dual VNH5019, 4 x JGB37-520 with hall encoders).
// ASSUMED wiring: confirm against the real harness before the first power-up (README.md, "Wiring").
// Teensy 4.1 I/O is 3.3 V and NOT 5 V tolerant: power the VNH5019 boards' logic (VDD) from the Teensy 3.3 V, so
// the EN/DIAG pull-ups end at 3.3 V, and clamp the CS outputs (they rise towards VSENSEH on a fault).
#pragma once
#include <stdint.h>

namespace pins
{
// channel order FL FR RL RR (= protocol axes 0..3 = hardware.yaml wheel axes)
// Kept free: 0/1 (Serial1), 10-13 (SPI0, e.g. the BMI088s), 18/19 (Wire), 23, 26, 27.
constexpr uint8_t PWM[4] = {2, 3, 4, 5};        // VNH PWM inputs, 20 kHz (FlexPWM4.2A/B, 2.0A, 2.1A)
constexpr uint8_t INA[4] = {6, 8, 28, 30};
constexpr uint8_t INB[4] = {7, 9, 29, 31};
constexpr uint8_t DIAG[4] = {32, 33, 34, 35};   // VNH EN/DIAG (open drain, board pull-up): low = fault / disabled
constexpr uint8_t CS[4] = {14, 15, 16, 17};     // A0..A3: VNH current sense, 0.14 V/A
constexpr uint8_t ENC_A[4] = {36, 38, 40, 24};
constexpr uint8_t ENC_B[4] = {37, 39, 41, 25};
constexpr uint8_t VBAT = 20;                    // A6: pack voltage through 33k / 10k (x4.3), BEFORE the contactor
constexpr uint8_t ESTOP = 21;                   // E-stop loop sense, INPUT_PULLUP: LOW = loop closed (run),
                                                // HIGH = mushroom pressed / wire broken (stop). Interrupt on CHANGE.
constexpr uint8_t STEPPER_EN = 22;              // common EN of the stepper drivers (active LOW = enabled)
constexpr uint8_t LED = 13;                     // shares SPI0 SCK: unused when SPI0 is in use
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
