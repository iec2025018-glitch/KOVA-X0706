// masqiller Teensy 4.1 firmware: build-time constants (hardware-independent; used by the host tests and the SIL).
// Everything marked MEASURE must be checked on the bench (BRINGUP.md).
#pragma once
#include <stdint.h>

namespace fw
{
// ------------------------------------------------------------------ protocol axis ids (hardware.yaml board 0)
constexpr uint8_t N_WHEEL = 4, N_STEER = 4, N_LIFT = 4, N_STEPPER = 9, N_AXES = 13;
constexpr uint8_t AX_WHEEL0 = 0;   // 0..3  wheels FL FR RL RR   VELOCITY, counts / counts/s
constexpr uint8_t AX_STEER0 = 4;   // 4..7  steering FL FR RL RR POSITION, microsteps
constexpr uint8_t AX_LIFT0 = 8;    // 8..11 lifts FL FR RL RR    POSITION, microsteps
constexpr uint8_t AX_WIDTH = 12;   // 12    width belt           POSITION, microsteps
// stepper index (0..8) = protocol axis - 4: steer 0..3, lift 4..7, width 8; AS5600 mux channel = stepper index (0..7)

// ------------------------------------------------------------------ task rates
constexpr uint32_t STEP_TICK_HZ = 50000;     // step-pulse ISR (DDA): max 25 kHz per axis (lift needs 19.2 kHz)
constexpr uint32_t POLL_HZ = 10000;          // wheel encoder edge-timestamp poll (wheel_pi M/T method)
constexpr uint32_t CONTROL_HZ = 1000;        // wheel PI + safety + stepper planner + FSM
constexpr uint32_t IMU_HZ = 400;             // 3 x BMI088 read (main loop, stamped at the SPI read)
constexpr uint32_t ENC_POLL_US = 500;        // one AS5600 per slot (106's As5600Bus::poll_next): 8 ch -> 250 Hz each
constexpr uint32_t INA226_PERIOD_US = 10000; // 100 Hz pack voltage / current (Wire2)
constexpr uint32_t STEPPER_STALE_US = 8000;  // no fresh AS5600 reading for this long -> update with valid = false

// ------------------------------------------------------------------ wheels (JGB37-520 12 V 330 rpm, 1:18.8, 11 PPR hall)
#if defined(MOTOR_VARIANT) && MOTOR_VARIANT == 4     // GM37-555PM 1:19 (31 Dec 2026): 836; hardware.yaml wheel scale must then be 133.0535
constexpr float WHEEL_COUNTS_PER_REV = 44.0f * 19.0f;
// 1 Jan 2027: 6.5 A was 14.6 kg.cm, 1.8x the gearbox rated 8 kg.cm (about 3.7 A). Momentary limit 15 kg.cm.
constexpr float WHEEL_I_LIMIT_A = 3.7f;                  // sustained per-motor current limit
constexpr float WHEEL_I_BURST_A = 5.5f;                  // about 12 kg.cm, for WHEEL_BURST_S
constexpr float WHEEL_BURST_S = 0.5f;
#else
constexpr float WHEEL_COUNTS_PER_REV = 44.0f * 18.8f;   // 827.2 x4 counts per wheel rev (= hardware.yaml scale x 2 pi)
constexpr float WHEEL_I_LIMIT_A = 0.0f;                  // 0 = no firmware current limit (JGB37-520 stall 1.25 A)
constexpr float WHEEL_I_BURST_A = 0.0f;
constexpr float WHEEL_BURST_S = 0.0f;
#endif
constexpr int8_t WHEEL_ENC_SIGN[N_WHEEL] = {1, 1, 1, 1};   // MEASURE: + duty must give + counts (fw_console.py duty)
constexpr float WHEEL_MAX_RAD_S = 20.0f;     // hard cap (URDF); CONFIG max_vel (hardware.yaml 15 rad/s) is tighter
constexpr float WHEEL_MAX_ACC = 40.0f;       // rad/s^2 cap of the CONFIG acceleration
constexpr float CS_V_PER_A = 0.14f;          // Pololu VNH5019 CS
constexpr float VBAT_DIVIDER = 4.3f;         // 33k / 10k divider on the VBAT pin: MEASURE and correct
// wrong-polarity detector: |duty| above this while the wheel turns the other way for POLARITY_MS -> latched fault
constexpr float POLARITY_DUTY = 0.35f, POLARITY_RAD_S = 1.0f;
constexpr uint32_t POLARITY_MS = 250;

// ------------------------------------------------------------------ steppers (PR42HS40-1504-D, STEP/DIR driver)
// DRIVER ASSUMED, CONFIRM: TMC2209 in standalone STEP/DIR mode, 1/16 microsteps (MS1 = MS2 = high), no UART.
// A4988 / DRV8825 work the same way (also active-low EN, STEP/DIR); set their microstep pins for 1/16.
#ifndef STEPPER_EN_ACTIVE_LOW
#define STEPPER_EN_ACTIVE_LOW 1      // 1: EN low = driver enabled (TMC2209, A4988, DRV8825); 10k pull-up = off at reset
#endif
#ifndef MASQ_STEER_GEAR
#define MASQ_STEER_GEAR 5.0        // 5:1 since 1 Jan 2027 (3:1 superseded: stalls); -DMASQ_STEER_GEAR=3.0 for a 3:1 build
#endif
constexpr float STEER_USTEPS_PER_RAD = 200.0f * 16.0f * static_cast<float>(MASQ_STEER_GEAR) / 6.28318530718f;   // 2546.48
constexpr float LIFT_USTEPS_PER_M = 200.0f * 16.0f / 0.002f;                      // 1.6e6 (T8x2)
constexpr float WIDTH_USTEPS_PER_M = 80000.0f;   // MEASURE: placeholder (GT2 20T, 1/16) = hardware.yaml width scale
constexpr float WIDTH_MIN_M = -0.120f, WIDTH_MAX_M = 0.108f;
constexpr float WIDTH_MAX_VEL = 0.05f, WIDTH_MAX_ACC = 0.2f;
constexpr int8_t ENC_SIGN[8] = {1, 1, 1, 1, 1, 1, 1, 1};   // MEASURE: AS5600 direction per steer / lift axis
constexpr bool STEP_DIR_INVERT[9] = {false, false, false, false, false, false, false, false, false};   // MEASURE
constexpr bool LIFT_HAS_ENCODER = true;      // false: lifts open loop (persisted position only)
// lift seek homing (first boot / no valid saved position): down at SEEK speed until the encoder stops (bottom stop)
constexpr float LIFT_SEEK_M_S = 0.002f;
constexpr float LIFT_SEEK_TIMEOUT_S = 50.0f;   // 80 mm at 2 mm/s = 40 s
constexpr uint32_t LIFT_STALL_MS = 150;        // encoder moved < LIFT_STALL_FRAC of the commanded travel for this long
constexpr float LIFT_STALL_FRAC = 0.25f;
constexpr int32_t LIFT_SEEK_MIN_SAMPLES = 15;  // fresh encoder readings needed per check (about 37 per 150 ms)
constexpr float LIFT_SEEK_BACKOFF_M = 0.003f;  // travel up that proves the motor really moves after the stall
constexpr int32_t LIFT_ZERO_TOL_COUNTS = 410;  // 0.2 mm of the 2 mm lead; MEASURE. Only checks height modulo 2 mm

// ------------------------------------------------------------------ BMI088 (x3 on SPI0, CS through the 74HC595)
constexpr uint8_t N_IMU = 3;
constexpr uint32_t SPI_HZ = 8000000;         // BMI088 max 10 MHz; 30-42 mm runs
constexpr uint8_t ACC_RANGE = 0x01;          // +/-6 g
constexpr uint8_t ACC_CONF = 0xAA;           // ODR 400 Hz, normal filter (BW 145 Hz)
constexpr uint8_t GYR_RANGE = 0x01;          // +/-1000 dps
constexpr uint8_t GYR_BW = 0x03;             // ODR 400 Hz, filter BW 47 Hz (timing_model.yaml filter_delay)

// ------------------------------------------------------------------ INA226 (Wire2) battery monitor
constexpr uint8_t INA226_ADDR = 0x40;
constexpr float INA226_SHUNT_OHM = 0.002f;   // BUY a 2 mOhm shunt module (the common R100 0.1 Ohm boards read only 0.8 A)
#ifdef MASQ_INA226_40A   // opt-in: sim peaks reach 38 A, which overflows the default +/-32 A current register
constexpr float INA226_I_LSB = 0.00125f;     // CAL = 2048, +/-40.9 A (the shunt input limit with 2 mOhm)
#else
constexpr float INA226_I_LSB = 0.001f;       // A per LSB -> CAL = 0.00512 / (I_LSB * R) = 2560, +/-32 A range
#endif

// ------------------------------------------------------------------ safety / link
constexpr uint32_t HEARTBEAT_MS = 100;       // no valid CMD for this long -> wheels brake, steppers hold (safety core)
constexpr uint8_t FW_MAJOR = 2, FW_MINOR = 0, PROTO_VERSION = 2;
// 74HC595 bit numbers (bit 0 is shifted out LAST, i.e. ends in the first chip's Q0)
namespace srbit
{
constexpr uint8_t DIR0 = 0;          // 0..8: DIR of stepper 0..8 (steer FL FR RL RR, lift FL FR RL RR, width)
constexpr uint8_t INA0 = 9;          // 9 + 2k: INA of wheel k, 10 + 2k: INB of wheel k (k = 0..3)
constexpr uint8_t IMU_CS0 = 17;      // 17..22: BMI088 A acc, A gyro, B acc, B gyro, C acc, C gyro (active low)
constexpr uint8_t LED = 23;
}  // namespace srbit
}  // namespace fw
