// masqiller board link, firmware side: protocol v1 of masqiller_hardware/include/masqiller_hardware/protocol.hpp
// (the host reference implementation) with static buffers only (no heap, no STL). Host tests cross-check every
// frame type against the host codec (test/host/test_link.cpp).
//
// v1 additions used by this firmware (backwards compatible: old hosts never set / ignore them):
//   CMD flags   bit2 CLEAR_FAULTS  release latched faults whose cause is gone (only from a ~zero command)
//   STATE status bit4 LATCHED (motors disabled until CLEAR_FAULTS), bit5 OVERCURRENT, bit6 OVERTEMP,
//               bit7 LOWBATT (battery warn / limit stage; UNDERVOLT bit2 = stop stage)
//   STATE aflags bit6 OVERCURRENT, bit7 OVERTEMP (FAULT bit4 = VNH5019 EN/DIAG pulled low by the chip)
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace masq_link
{

constexpr uint8_t SYNC0 = 0xA5, SYNC1 = 0x5A, VERSION = 1;
constexpr size_t MAX_PAYLOAD = 240, HEADER = 5, TRAILER = 2, MAX_FRAME = HEADER + MAX_PAYLOAD + TRAILER;
enum : uint8_t { CMD = 0x01, HOME = 0x02, CONFIG = 0x03, PING = 0x04, STATE = 0x81, ACK = 0x82, PONG = 0x84 };
enum : uint8_t { CMD_ENABLE = 0x01, CMD_SW_ESTOP = 0x02, CMD_CLEAR_FAULTS = 0x04 };
enum : uint8_t { MODE_STOP = 0, MODE_POSITION = 1, MODE_VELOCITY = 2 };
enum : uint8_t {
  ST_HW_ESTOP = 0x01, ST_WATCHDOG = 0x02, ST_UNDERVOLT = 0x04, ST_FAULT = 0x08,
  ST_LATCHED = 0x10, ST_OVERCURRENT = 0x20, ST_OVERTEMP = 0x40, ST_LOWBATT = 0x80
};
enum : uint8_t {
  AX_HOMED = 0x01, AX_HOMING = 0x02, AX_LIMIT_LOW = 0x04, AX_LIMIT_HIGH = 0x08, AX_FAULT = 0x10, AX_STALL = 0x20,
  AX_OVERCURRENT = 0x40, AX_OVERTEMP = 0x80
};
enum : uint8_t { ACK_OK = 0, ACK_BAD_AXIS = 1, ACK_BUSY = 2, ACK_ESTOP = 3, ACK_BAD_LENGTH = 4 };

constexpr uint8_t MAX_AXES = 16;

struct AxisCmd { uint8_t axis; uint8_t mode; float value; };
struct AxisState { uint8_t axis; uint8_t flags; float pos; float vel; float effort; };
struct AxisCfg { uint8_t axis; float max_vel; float max_acc; };

uint16_t crc16(const uint8_t * d, size_t n, uint16_t crc = 0xFFFF);

// Writes a complete frame into out (>= HEADER + len + TRAILER bytes). Returns the frame length (0 if len too big).
size_t encode_frame(uint8_t type, uint8_t seq, const uint8_t * payload, size_t len, uint8_t * out);
size_t encode_state(uint8_t seq, uint8_t status, uint16_t vbat_mv, const AxisState * ax, uint8_t n, uint8_t * out);
size_t encode_ack(uint8_t seq, uint8_t acked_type, uint8_t code, uint8_t * out);
size_t encode_pong(uint8_t seq, uint8_t fw_major, uint8_t fw_minor, uint8_t n_axes, uint8_t * out);

// Payload decoders (payload = frame payload only). Return false on a length mismatch.
bool decode_cmd(const uint8_t * p, size_t len, uint8_t & flags, AxisCmd * out, uint8_t & n);
bool decode_home(const uint8_t * p, size_t len, uint16_t & mask);
bool decode_config(const uint8_t * p, size_t len, uint16_t & watchdog_ms, AxisCfg * out, uint8_t & n);

// Incremental parser (same state machine as protocol::Parser): push() one byte at a time; returns true when a
// complete CRC-checked frame is ready (type(), seq(), payload(), len() valid until the next frame completes).
class Parser
{
public:
  bool push(uint8_t c);
  uint8_t type() const {return frame_[3];}
  uint8_t seq() const {return frame_[4];}
  const uint8_t * payload() const {return frame_ + HEADER;}
  size_t len() const {return frame_[2];}
  uint32_t crc_errors() const {return crc_errors_;}

private:
  void drop(size_t k);
  uint8_t buf_[MAX_FRAME];
  uint8_t frame_[MAX_FRAME];
  size_t n_ = 0;
  uint32_t crc_errors_ = 0;
};

}  // namespace masq_link
