// masqiller link protocol v2, firmware side: v1 framing and frames from masq_link (agent 104's lib, unmodified)
// plus the v2 frames. Host reference: masqiller_hardware/include/masqiller_hardware/protocol.hpp (cross-checked by
// test/host/test_core.cpp).
//
//   0x05 CALIB   host->board  u16 axis_mask: store the CURRENT absolute-encoder reading of these axes as their joint
//                             zero (EEPROM) and re-home them. ACK.
//   0x83 IMU     board->host  u8 n, n x {u32 t_us, u8 imu, u8 flags, f32 ax ay az [m/s^2], f32 gx gy gz [rad/s]}
//                             (30 bytes per sample; sent every IMU tick, 3 samples)
//   0x86 STATE2  board->host  reply to every CMD (replaces STATE for v2 boards):
//                             u32 t_us, u8 status, u8 fsm, u32 faults, u16 vbat_mv, i16 ibat_10ma, u8 n,
//                             n x {u8 axis, u8 aflags, f32 pos, f32 vel, f32 effort}   (15 + 14 n bytes; 13 axes 197)
//   0x84 PONG    v2 appends u32 t_us (board clock) to the v1 payload.
//   CMD mode 3 = DUTY (bring-up only): open-loop duty -1..1 on a wheel, only while the board is READY / DRIVING.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "masq_link.h"

namespace fw
{
namespace proto
{
using namespace masq_link;
constexpr uint8_t CALIB = 0x05, IMU = 0x83, STATE2 = 0x86;
constexpr uint8_t MODE_DUTY = 3;
constexpr size_t IMU_SAMPLE_BYTES = 30, STATE2_HEAD = 15, AXIS_BYTES = 14;

// FSM (STATE2 fsm)
enum Fsm : uint8_t { BOOT = 0, UNHOMED = 1, HOMING = 2, READY = 3, DRIVING = 4, FAULT = 5, ESTOP = 6 };
// faults: bits 0..13 = masq::Fault (safety core), plus the system bits below
enum SysFault : uint32_t
{
  SF_IMU0 = 1u << 16, SF_IMU1 = 1u << 17, SF_IMU2 = 1u << 18,   // BMI088 A / B / C not answering
  SF_ENC = 1u << 19,            // an AS5600 in fault (axis runs open loop)
  SF_INA226 = 1u << 20,         // battery monitor not answering (ADC still protects)
  SF_STEP_LOSS = 1u << 21,      // a stepper lost steps (re-synced from its encoder)
  SF_HOMING = 1u << 22,         // homing failed / timed out (lift seek)
  SF_OVERRUN = 1u << 23,        // a 1 kHz control tick took longer than 1 ms
  SF_UNCALIBRATED = 1u << 24,   // an encoder axis has no stored zero (CALIB never done): position offset unknown
  SF_NO_SAVED_POS = 1u << 25,   // lift / width position not restored from EEPROM (width assumed 0)
  SF_POLARITY = 1u << 26,       // wheel turns against its duty: encoder sign wrong (latched, motors disabled)
};

struct State2Head
{
  uint32_t t_us;
  uint8_t status, fsm;
  uint32_t faults;
  uint16_t vbat_mv;
  int16_t ibat_10ma;
};

size_t encode_state2(uint8_t seq, const State2Head & h, const AxisState * ax, uint8_t n, uint8_t * out);
size_t encode_imu(const uint8_t * samples_packed, uint8_t n, uint8_t * out);   // samples already packed (30 B each)
void pack_imu_sample(uint32_t t_us, uint8_t imu, uint8_t flags, const float acc[3], const float gyr[3], uint8_t * p);
size_t encode_pong2(uint8_t seq, uint8_t n_axes, uint32_t t_us, uint8_t * out);
bool decode_calib(const uint8_t * p, size_t len, uint16_t & mask);

}  // namespace proto
}  // namespace fw
