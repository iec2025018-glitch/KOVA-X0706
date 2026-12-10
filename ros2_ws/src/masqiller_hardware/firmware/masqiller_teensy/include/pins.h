// masqiller Teensy 4.1 pin map (ONE board: 4 DC wheels, 9 steppers, 3 x BMI088, 8 x AS5600, INA226, E-stop).
// Checked against the PJRC Teensy 4.1 pinout / PWM table (pjrc.com/teensy/td_pulse.html) and the QuadEncoder
// XBAR pin list. Teensy 4.1 I/O is 3.3 V and NOT 5 V tolerant. Full table + wiring rules: ../BRINGUP.md section 1.
//
// 42 edge pins, 42 used. Expansion / debug reserve: SD-socket pins 42..47 (usable GPIO while no SD card is used;
// reach them with a microSD breakout/sniffer). TIMING_PROBE (pin 42) toggles around the 1 kHz ISR when built with
// -DMASQ_TIMING_PROBE.
#pragma once
#include <stdint.h>

namespace pins
{
// ---- wheels: 2 x Pololu Dual VNH5019 (board A = FL FR, board B = RL RR), channel order FL FR RL RR
// QuadEncoder (hardware ENC1..4 through XBAR). XBAR inputs: 0->IN17 1->IN16 2->IN06 3->IN07 7->IN15 8->IN14
// 30->IN23 31->IN22: all distinct. (wheel_pi.ino's 36/37 shared XBAR IN16/IN17 with pins 1/0: conflict, moved.)
constexpr uint8_t ENC_A[4] = {0, 2, 7, 30};
constexpr uint8_t ENC_B[4] = {1, 3, 8, 31};
constexpr uint8_t PWM[4] = {4, 5, 6, 9};          // FlexPWM2.0 / 2.1 / 2.2 / 2.2 at 20 kHz, 12 bit (10k pull-down each)
constexpr uint8_t CS[4] = {14, 15, 16, 17};       // A0..A3, VNH CS 0.14 V/A (clamp: 1k series + BAT54S to 3.3 V/GND)
constexpr uint8_t ENDIAG[2] = {36, 37};           // EN/DIAG, the two channels of each board tied: A (FL+FR), B (RL+RR)
// ---- steppers: STEP direct (50 kHz DDA ISR), DIR on the 74HC595 chain, common EN direct (active low)
constexpr uint8_t STEP[9] = {22, 26, 27, 28,      // steering FL FR RL RR
                             29, 32, 33, 34,      // lift FL FR RL RR
                             35};                 // width belt
constexpr uint8_t STEPPER_EN = 10;                // all drivers' EN; 10k PULL-UP (drivers OFF until firmware enables)
// ---- 74HC595 x3 (bit-banged): DIR x9, VNH INA/INB x8, BMI088 CS x6, status LED
constexpr uint8_t SR_DATA = 38, SR_CLK = 39, SR_LATCH = 40;
constexpr uint8_t SR_OE = 41;                     // /OE, 10k PULL-UP: outputs Hi-Z until the first all-safe latch
// ---- buses
constexpr uint8_t SPI_MOSI = 11, SPI_MISO = 12, SPI_SCK = 13;   // SPI0: 3 x BMI088 (LED on 13 flickers: SCK)
constexpr uint8_t I2C0_SDA = 18, I2C0_SCL = 19;   // Wire: TCA9548A 0x70 + 8 x AS5600 (masq_steer_enc, agent 106)
constexpr uint8_t MUX_RESET = 23;                 // TCA9548A RESET, driven by masq_steer_enc As5600Bus::reset_mux()
constexpr uint8_t I2C2_SCL = 24, I2C2_SDA = 25;   // Wire2: INA226 0x40 (own bus: an AS5600 fault cannot hide it)
// ---- power / safety
constexpr uint8_t VBAT = 20;                      // A6: pack through 33k / 10k (x4.3), independent of I2C
constexpr uint8_t ESTOP = 21;                     // SENSE ONLY: NC contact to GND, INPUT_PULLUP. LOW = loop closed
                                                  // (run), HIGH = pressed OR broken wire (stop). Interrupt on CHANGE.
// ---- expansion / debug (SD socket)
constexpr uint8_t TIMING_PROBE = 42;
}  // namespace pins

// 74HC595 bit assignment: fw_config.h namespace srbit
