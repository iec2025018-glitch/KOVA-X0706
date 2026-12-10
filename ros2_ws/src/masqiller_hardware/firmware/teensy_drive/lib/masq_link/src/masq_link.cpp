// masqiller board link, firmware side (see masq_link.h).
#include "masq_link.h"

#include <string.h>

namespace masq_link
{

namespace
{
inline void put_f32(uint8_t * b, float v) {memcpy(b, &v, 4);}      // Teensy 4.x (Cortex-M7) is little-endian
inline float get_f32(const uint8_t * b) {float v; memcpy(&v, b, 4); return v;}
inline uint16_t get_u16(const uint8_t * b) {return static_cast<uint16_t>(b[0] | (b[1] << 8));}
}  // namespace

uint16_t crc16(const uint8_t * d, size_t n, uint16_t crc)
{
  while (n--) {
    crc ^= static_cast<uint16_t>(*d++) << 8;
    for (int i = 0; i < 8; ++i) {crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : crc << 1;}
  }
  return crc;
}

size_t encode_frame(uint8_t type, uint8_t seq, const uint8_t * payload, size_t len, uint8_t * out)
{
  if (len > MAX_PAYLOAD) {return 0;}
  out[0] = SYNC0;
  out[1] = SYNC1;
  out[2] = static_cast<uint8_t>(len);
  out[3] = type;
  out[4] = seq;
  if (len) {memmove(out + HEADER, payload, len);}
  const uint16_t c = crc16(out + 2, 3 + len);
  out[HEADER + len] = static_cast<uint8_t>(c & 0xFF);
  out[HEADER + len + 1] = static_cast<uint8_t>(c >> 8);
  return HEADER + len + TRAILER;
}

size_t encode_state(uint8_t seq, uint8_t status, uint16_t vbat_mv, const AxisState * ax, uint8_t n, uint8_t * out)
{
  if (4u + n * 14u > MAX_PAYLOAD) {return 0;}
  uint8_t * p = out + HEADER;          // build in place, encode_frame's memmove is then a no-op copy
  p[0] = status;
  p[1] = static_cast<uint8_t>(vbat_mv & 0xFF);
  p[2] = static_cast<uint8_t>(vbat_mv >> 8);
  p[3] = n;
  for (uint8_t i = 0; i < n; ++i) {
    uint8_t * e = p + 4 + i * 14;
    e[0] = ax[i].axis;
    e[1] = ax[i].flags;
    put_f32(e + 2, ax[i].pos);
    put_f32(e + 6, ax[i].vel);
    put_f32(e + 10, ax[i].effort);
  }
  return encode_frame(STATE, seq, p, 4u + n * 14u, out);
}

size_t encode_ack(uint8_t seq, uint8_t acked_type, uint8_t code, uint8_t * out)
{
  const uint8_t p[2] = {acked_type, code};
  return encode_frame(ACK, seq, p, 2, out);
}

size_t encode_pong(uint8_t seq, uint8_t fw_major, uint8_t fw_minor, uint8_t n_axes, uint8_t * out)
{
  const uint8_t p[4] = {VERSION, fw_major, fw_minor, n_axes};
  return encode_frame(PONG, seq, p, 4, out);
}

bool decode_cmd(const uint8_t * p, size_t len, uint8_t & flags, AxisCmd * out, uint8_t & n)
{
  if (len < 2) {return false;}
  const uint8_t cnt = p[1];
  if (cnt > MAX_AXES || len != 2u + cnt * 6u) {return false;}
  flags = p[0];
  n = cnt;
  for (uint8_t i = 0; i < cnt; ++i) {
    const uint8_t * e = p + 2 + i * 6;
    out[i].axis = e[0];
    out[i].mode = e[1];
    out[i].value = get_f32(e + 2);
  }
  return true;
}

bool decode_home(const uint8_t * p, size_t len, uint16_t & mask)
{
  if (len != 2) {return false;}
  mask = get_u16(p);
  return true;
}

bool decode_config(const uint8_t * p, size_t len, uint16_t & watchdog_ms, AxisCfg * out, uint8_t & n)
{
  if (len < 3) {return false;}
  const uint8_t cnt = p[2];
  if (cnt > MAX_AXES || len != 3u + cnt * 9u) {return false;}
  watchdog_ms = get_u16(p);
  n = cnt;
  for (uint8_t i = 0; i < cnt; ++i) {
    const uint8_t * e = p + 3 + i * 9;
    out[i].axis = e[0];
    out[i].max_vel = get_f32(e + 1);
    out[i].max_acc = get_f32(e + 5);
  }
  return true;
}

bool Parser::push(uint8_t c)
{
  if (n_ < MAX_FRAME) {buf_[n_++] = c;}
  // resync loop (same rules as protocol::Parser::scan): drop one byte at a time until a valid frame start
  while (n_ > 0) {
    if (buf_[0] != SYNC0 || (n_ >= 2 && buf_[1] != SYNC1) || (n_ >= 3 && buf_[2] > MAX_PAYLOAD)) {drop(1); continue;}
    if (n_ < HEADER) {return false;}
    const size_t len = buf_[2];
    const size_t total = HEADER + len + TRAILER;
    if (n_ < total) {return false;}
    if (crc16(buf_ + 2, 3 + len) == get_u16(buf_ + HEADER + len)) {
      memcpy(frame_, buf_, total);
      drop(total);
      return true;
    }
    ++crc_errors_;
    drop(1);              // corrupted: search for the next SYNC0 inside what was buffered
  }
  return false;
}

void Parser::drop(size_t k)
{
  if (k >= n_) {n_ = 0; return;}
  memmove(buf_, buf_ + k, n_ - k);
  n_ -= k;
}

}  // namespace masq_link
