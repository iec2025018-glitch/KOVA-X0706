#include "masqiller_hardware/protocol.hpp"

namespace masqiller_hardware::protocol
{
namespace
{
void put_u8(std::vector<uint8_t> & b, uint8_t v) {b.push_back(v);}
void put_u16(std::vector<uint8_t> & b, uint16_t v)
{
  b.push_back(static_cast<uint8_t>(v & 0xFF));
  b.push_back(static_cast<uint8_t>(v >> 8));
}
void put_f32(std::vector<uint8_t> & b, float v)
{
  uint32_t u;
  std::memcpy(&u, &v, 4);
  for (int i = 0; i < 4; ++i) {b.push_back(static_cast<uint8_t>((u >> (8 * i)) & 0xFF));}
}
uint16_t get_u16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}
void put_u32(std::vector<uint8_t> & b, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {b.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFF));}
}
uint32_t get_u32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}
float get_f32(const uint8_t * p)
{
  uint32_t u = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  float v;
  std::memcpy(&v, &u, 4);
  return v;
}
}  // namespace

uint16_t crc16(const uint8_t * data, size_t len, uint16_t crc)
{
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::vector<uint8_t> encode_frame(uint8_t type, uint8_t seq, const std::vector<uint8_t> & payload)
{
  std::vector<uint8_t> f;
  f.reserve(HEADER + payload.size() + TRAILER);
  f.push_back(SYNC0);
  f.push_back(SYNC1);
  f.push_back(static_cast<uint8_t>(payload.size()));
  f.push_back(type);
  f.push_back(seq);
  f.insert(f.end(), payload.begin(), payload.end());
  const uint16_t c = crc16(f.data() + 2, f.size() - 2);
  put_u16(f, c);
  return f;
}

std::vector<uint8_t> encode_cmd(uint8_t seq, uint8_t flags, const std::vector<AxisCommand> & cmds)
{
  std::vector<uint8_t> p;
  put_u8(p, flags);
  put_u8(p, static_cast<uint8_t>(cmds.size()));
  for (const auto & c : cmds) {
    put_u8(p, c.axis);
    put_u8(p, c.mode);
    put_f32(p, c.value);
  }
  return encode_frame(CMD, seq, p);
}

std::vector<uint8_t> encode_home(uint8_t seq, uint16_t axis_mask)
{
  std::vector<uint8_t> p;
  put_u16(p, axis_mask);
  return encode_frame(HOME, seq, p);
}

std::vector<uint8_t> encode_config(uint8_t seq, uint16_t watchdog_ms, const std::vector<AxisConfig> & axes)
{
  std::vector<uint8_t> p;
  put_u16(p, watchdog_ms);
  put_u8(p, static_cast<uint8_t>(axes.size()));
  for (const auto & a : axes) {
    put_u8(p, a.axis);
    put_f32(p, a.max_vel);
    put_f32(p, a.max_acc);
  }
  return encode_frame(CONFIG, seq, p);
}

std::vector<uint8_t> encode_ping(uint8_t seq) {return encode_frame(PING, seq, {});}

std::vector<uint8_t> encode_state(const StateMsg & s)
{
  std::vector<uint8_t> p;
  put_u8(p, s.status);
  put_u16(p, s.vbat_mv);
  put_u8(p, static_cast<uint8_t>(s.axes.size()));
  for (const auto & a : s.axes) {
    put_u8(p, a.axis);
    put_u8(p, a.flags);
    put_f32(p, a.pos);
    put_f32(p, a.vel);
    put_f32(p, a.effort);
  }
  return encode_frame(STATE, s.seq, p);
}

std::vector<uint8_t> encode_ack(uint8_t seq, uint8_t acked_type, uint8_t code)
{
  return encode_frame(ACK, seq, {acked_type, code});
}

bool decode_state(const Frame & f, StateMsg & out)
{
  const auto & p = f.payload;
  if (f.type != STATE || p.size() < 4) {return false;}
  const size_t n = p[3];
  if (p.size() != 4 + n * 14) {return false;}
  out.seq = f.seq;
  out.status = p[0];
  out.vbat_mv = get_u16(&p[1]);
  out.axes.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * a = &p[4 + i * 14];
    out.axes[i].axis = a[0];
    out.axes[i].flags = a[1];
    out.axes[i].pos = get_f32(a + 2);
    out.axes[i].vel = get_f32(a + 6);
    out.axes[i].effort = get_f32(a + 10);
  }
  return true;
}

bool decode_cmd(const Frame & f, uint8_t & flags, std::vector<AxisCommand> & out)
{
  const auto & p = f.payload;
  if (f.type != CMD || p.size() < 2) {return false;}
  const size_t n = p[1];
  if (p.size() != 2 + n * 6) {return false;}
  flags = p[0];
  out.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * a = &p[2 + i * 6];
    out[i] = AxisCommand{a[0], a[1], get_f32(a + 2)};
  }
  return true;
}

bool decode_home(const Frame & f, uint16_t & mask)
{
  if (f.type != HOME || f.payload.size() != 2) {return false;}
  mask = get_u16(f.payload.data());
  return true;
}

bool decode_config(const Frame & f, uint16_t & watchdog_ms, std::vector<AxisConfig> & out)
{
  const auto & p = f.payload;
  if (f.type != CONFIG || p.size() < 3) {return false;}
  const size_t n = p[2];
  if (p.size() != 3 + n * 9) {return false;}
  watchdog_ms = get_u16(p.data());
  out.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * a = &p[3 + i * 9];
    out[i] = AxisConfig{a[0], get_f32(a + 1), get_f32(a + 5)};
  }
  return true;
}

void Parser::feed(const uint8_t * data, size_t len)
{
  buf_.insert(buf_.end(), data, data + len);
  scan();
}

std::optional<Frame> Parser::pop()
{
  if (ready_.empty()) {return std::nullopt;}
  Frame f = std::move(ready_.front());
  ready_.pop_front();
  return f;
}

void Parser::scan()
{
  while (true) {
    // resync on SYNC0 SYNC1
    while (!buf_.empty() && buf_.front() != SYNC0) {buf_.pop_front(); ++dropped_;}
    if (buf_.size() < 2) {return;}
    if (buf_[1] != SYNC1) {buf_.pop_front(); ++dropped_; continue;}
    if (buf_.size() < HEADER) {return;}
    const size_t len = buf_[2];
    if (len > MAX_PAYLOAD) {buf_.pop_front(); ++dropped_; continue;}
    const size_t total = HEADER + len + TRAILER;
    if (buf_.size() < total) {return;}
    std::vector<uint8_t> body(buf_.begin() + 2, buf_.begin() + HEADER + len);
    const uint16_t want = static_cast<uint16_t>(buf_[HEADER + len] | (buf_[HEADER + len + 1] << 8));
    if (crc16(body.data(), body.size()) != want) {
      ++crc_errors_;
      buf_.pop_front();   // skip this SYNC0 and search for the next frame start
      ++dropped_;
      continue;
    }
    Frame f;
    f.type = buf_[3];
    f.seq = buf_[4];
    f.payload.assign(buf_.begin() + HEADER, buf_.begin() + HEADER + len);
    buf_.erase(buf_.begin(), buf_.begin() + total);
    ready_.push_back(std::move(f));
  }
}

// ------------------------------------------------------------------------------------------------ v2
const char * fsm_name(uint8_t fsm)
{
  static const char * n[] = {"BOOT", "UNHOMED", "HOMING", "READY", "DRIVING", "FAULT", "ESTOP"};
  return fsm < 7 ? n[fsm] : "?";
}

std::string fault_names(uint32_t faults)
{
  static const char * n[32] = {
    "ESTOP_HW", "ESTOP_SW", "HEARTBEAT", "DISABLED", "VNH_DIAG", "OVERCURRENT", "OT_MOTOR", "OT_DRIVER",
    "LV_STOP", "LV_LIMIT", "LV_WARN", "OT_LIMIT", "OT_WARN", "NO_HOST_YET", "", "",
    "IMU_A", "IMU_B", "IMU_C", "ENCODER", "INA226", "STEP_LOSS", "HOMING_FAIL", "LOOP_OVERRUN",
    "UNCALIBRATED", "NO_SAVED_POS", "WHEEL_POLARITY", "", "", "", "", ""};
  std::string s;
  for (int b = 0; b < 32; ++b) {
    if ((faults & (1u << b)) && n[b][0]) {s += (s.empty() ? "" : ",") + std::string(n[b]);}
  }
  return s;
}

std::vector<uint8_t> encode_state2(const StateMsg & s)
{
  std::vector<uint8_t> p;
  put_u32(p, s.t_us);
  put_u8(p, s.status);
  put_u8(p, s.fsm);
  put_u32(p, s.faults);
  put_u16(p, s.vbat_mv);
  put_u16(p, static_cast<uint16_t>(s.ibat_10ma));
  put_u8(p, static_cast<uint8_t>(s.axes.size()));
  for (const auto & a : s.axes) {
    put_u8(p, a.axis);
    put_u8(p, a.flags);
    put_f32(p, a.pos);
    put_f32(p, a.vel);
    put_f32(p, a.effort);
  }
  return encode_frame(STATE2, s.seq, p);
}

bool decode_state2(const Frame & f, StateMsg & out)
{
  const auto & p = f.payload;
  if (f.type != STATE2 || p.size() < 15) {return false;}
  const size_t n = p[14];
  if (p.size() != 15 + n * 14) {return false;}
  out.v2 = true;
  out.seq = f.seq;
  out.t_us = get_u32(&p[0]);
  out.status = p[4];
  out.fsm = p[5];
  out.faults = get_u32(&p[6]);
  out.vbat_mv = get_u16(&p[10]);
  out.ibat_10ma = static_cast<int16_t>(get_u16(&p[12]));
  out.axes.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * a = &p[15 + i * 14];
    out.axes[i].axis = a[0];
    out.axes[i].flags = a[1];
    out.axes[i].pos = get_f32(a + 2);
    out.axes[i].vel = get_f32(a + 6);
    out.axes[i].effort = get_f32(a + 10);
  }
  return true;
}

std::vector<uint8_t> encode_imu(const std::vector<ImuSample> & samples)
{
  std::vector<uint8_t> p;
  put_u8(p, static_cast<uint8_t>(samples.size()));
  for (const auto & s : samples) {
    put_u32(p, s.t_us);
    put_u8(p, s.imu);
    put_u8(p, s.flags);
    for (float v : s.acc) {put_f32(p, v);}
    for (float v : s.gyr) {put_f32(p, v);}
  }
  return encode_frame(IMU, 0, p);
}

bool decode_imu(const Frame & f, std::vector<ImuSample> & out)
{
  const auto & p = f.payload;
  if (f.type != IMU || p.empty()) {return false;}
  const size_t n = p[0];
  if (p.size() != 1 + n * 30) {return false;}
  out.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const uint8_t * a = &p[1 + i * 30];
    out[i].t_us = get_u32(a);
    out[i].imu = a[4];
    out[i].flags = a[5];
    for (int k = 0; k < 3; ++k) {out[i].acc[k] = get_f32(a + 6 + 4 * k); out[i].gyr[k] = get_f32(a + 18 + 4 * k);}
  }
  return true;
}

std::vector<uint8_t> encode_calib(uint8_t seq, uint16_t axis_mask)
{
  std::vector<uint8_t> p;
  put_u16(p, axis_mask);
  return encode_frame(CALIB, seq, p);
}

bool decode_calib(const Frame & f, uint16_t & mask)
{
  if (f.type != CALIB || f.payload.size() != 2) {return false;}
  mask = get_u16(f.payload.data());
  return true;
}

std::vector<uint8_t> encode_pong(uint8_t seq, uint8_t version, uint8_t fw_major, uint8_t fw_minor, uint8_t n_axes,
  uint32_t t_us)
{
  std::vector<uint8_t> p = {version, fw_major, fw_minor, n_axes};
  if (version >= 2) {put_u32(p, t_us);}
  return encode_frame(PONG, seq, p);
}

}  // namespace masqiller_hardware::protocol
