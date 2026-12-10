#include "proto2.h"

#include <string.h>

#include "fw_config.h"

namespace fw
{
namespace proto
{
namespace
{
// little-endian, explicit (independent of the host byte order)
inline void put_u16(uint8_t * p, uint16_t v) {p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8);}
inline void put_u32(uint8_t * p, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {p[i] = static_cast<uint8_t>(v >> (8 * i));}
}
inline void put_f32(uint8_t * p, float f) {uint32_t u; memcpy(&u, &f, 4); put_u32(p, u);}
}  // namespace

size_t encode_state2(uint8_t seq, const State2Head & h, const AxisState * ax, uint8_t n, uint8_t * out)
{
  const size_t len = STATE2_HEAD + AXIS_BYTES * n;
  if (len > MAX_PAYLOAD) {return 0;}
  uint8_t * p = out + HEADER;
  put_u32(p, h.t_us);
  p[4] = h.status;
  p[5] = h.fsm;
  put_u32(p + 6, h.faults);
  put_u16(p + 10, h.vbat_mv);
  put_u16(p + 12, static_cast<uint16_t>(h.ibat_10ma));
  p[14] = n;
  for (uint8_t i = 0; i < n; ++i) {
    uint8_t * e = p + STATE2_HEAD + AXIS_BYTES * i;
    e[0] = ax[i].axis;
    e[1] = ax[i].flags;
    put_f32(e + 2, ax[i].pos);
    put_f32(e + 6, ax[i].vel);
    put_f32(e + 10, ax[i].effort);
  }
  return encode_frame(STATE2, seq, p, len, out);
}

void pack_imu_sample(uint32_t t_us, uint8_t imu, uint8_t flags, const float acc[3], const float gyr[3], uint8_t * p)
{
  put_u32(p, t_us);
  p[4] = imu;
  p[5] = flags;
  for (int i = 0; i < 3; ++i) {put_f32(p + 6 + 4 * i, acc[i]); put_f32(p + 18 + 4 * i, gyr[i]);}
}

size_t encode_imu(const uint8_t * samples_packed, uint8_t n, uint8_t * out)
{
  const size_t len = 1 + IMU_SAMPLE_BYTES * n;
  if (len > MAX_PAYLOAD) {return 0;}
  uint8_t * p = out + HEADER;
  p[0] = n;
  memcpy(p + 1, samples_packed, IMU_SAMPLE_BYTES * n);
  return encode_frame(IMU, 0, p, len, out);
}

size_t encode_pong2(uint8_t seq, uint8_t n_axes, uint32_t t_us, uint8_t * out)
{
  uint8_t p[8] = {PROTO_VERSION, FW_MAJOR, FW_MINOR, n_axes};
  put_u32(p + 4, t_us);
  return encode_frame(PONG, seq, p, 8, out);
}

bool decode_calib(const uint8_t * p, size_t len, uint16_t & mask)
{
  if (len != 2) {return false;}
  mask = static_cast<uint16_t>(p[0] | (p[1] << 8));
  return true;
}

}  // namespace proto
}  // namespace fw
