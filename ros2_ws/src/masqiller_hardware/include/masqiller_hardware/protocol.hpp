// Masqiller board link protocol (host <-> boards), version 2 (v1 frames unchanged; v1 boards still accepted).
//
// Binary, little-endian, one frame per message:
//
//   | 0xA5 | 0x5A | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC_L | CRC_H |
//
//   LEN   payload length in bytes (0..240)
//   TYPE  message type (below)
//   SEQ   rolling sequence number (host counts its own frames; a board echoes the SEQ of the CMD it answers)
//   CRC   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0) over LEN, TYPE, SEQ, PAYLOAD
//
// Units on the wire are DEVICE units: counts (encoder counts or stepper microsteps) and counts/s. The host
// plugin converts to joint units with the per-joint `scale` and `offset` parameters, so firmware never needs
// to know gear ratios, wheel radii or lead-screw pitches. Floats are IEEE-754 binary32.
//
// Host -> board
//   0x01 CMD     u8 flags (bit0 ENABLE, bit1 SW_ESTOP, bit2 CLEAR_FAULTS), u8 n, n x {u8 axis, u8 mode, f32 value}
//                CLEAR_FAULTS: release latched board faults whose cause is gone (ignored by boards without latches)
//                mode 0 = STOP/HOLD (DC motor: brake to 0; stepper: hold where it is)
//                mode 1 = POSITION, value in counts (stepper / servo axes)
//                mode 2 = VELOCITY, value in counts/s (drive wheels)
//                The board answers every CMD with one STATE frame. If no valid CMD arrives for
//                watchdog_ms (CONFIG), the board stops every DC motor, holds every stepper and sets
//                STATUS_WATCHDOG until the next valid CMD.
//   0x02 HOME    u16 axis_mask: start the homing routine of these axes (steering: zero switch or absolute
//                encoder; lift: drive down onto the bottom switch, back off, set 0). CMDs for an axis are
//                ignored while it is HOMING. A board ACKs with 0x82.
//   0x03 CONFIG  u16 watchdog_ms, u8 n, n x {u8 axis, f32 max_vel [counts/s], f32 max_acc [counts/s^2]}
//   0x04 PING    empty; the board answers 0x84 PONG.
//
// Board -> host
//   0x81 STATE   u8 status, u16 vbat_mv, u8 n, n x {u8 axis, u8 aflags, f32 pos, f32 vel, f32 effort}
//                status: bit0 HW_ESTOP (E-stop loop open: motor power cut), bit1 WATCHDOG, bit2 UNDERVOLT,
//                        bit3 FAULT (driver fault, overcurrent, I2C/UART error),
//                        bit4 LATCHED (motors off until CLEAR_FAULTS), bit5 OVERCURRENT, bit6 OVERTEMP, bit7 LOWBATT
//                aflags: bit0 HOMED, bit1 HOMING, bit2 LIMIT_LOW, bit3 LIMIT_HIGH, bit4 FAULT, bit5 STALL,
//                        bit6 OVERCURRENT, bit7 OVERTEMP
//                effort: motor current in mA (DC) or 0 (steppers without current sensing)
//   0x82 ACK     u8 acked_type, u8 code (0 = ok, 1 = bad axis, 2 = busy, 3 = estop, 4 = bad length)
//   0x84 PONG    u8 protocol_version, u8 fw_major, u8 fw_minor, u8 n_axes  (v2: + u32 board time [us])
//
// Version 2 additions (Teensy 4.1 single board, firmware/masqiller_teensy; the firmware codec is cross-checked
// against this file by firmware/masqiller_teensy/test/host):
//   CMD mode 3 = DUTY (bring-up only): open-loop duty -1..1 on a wheel.
//   0x05 CALIB   u16 axis_mask: store the current absolute-encoder reading of these axes as joint zero (EEPROM). ACK.
//   0x86 STATE2  reply to every CMD from a v2 board (instead of STATE):
//                u32 t_us (board clock at the sample), u8 status (as STATE), u8 fsm (Fsm), u32 faults (bits 0..13:
//                board safety core, 16..26: SysFault), u16 vbat_mv, i16 ibat [10 mA], u8 n, n x axis (as STATE)
//   0x83 IMU     u8 n, n x {u32 t_us, u8 imu, u8 flags (1 OK, 2 DUP, 4 FAIL), f32 acc[3] m/s^2, f32 gyr[3] rad/s}
//                sent by the board on its own at the IMU rate (400 Hz, 3 samples per frame)
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace masqiller_hardware::protocol
{

constexpr uint8_t SYNC0 = 0xA5;
constexpr uint8_t SYNC1 = 0x5A;
constexpr uint8_t VERSION = 2;
constexpr uint8_t MIN_VERSION = 1;   // oldest board protocol the host still speaks
constexpr size_t MAX_PAYLOAD = 240;
constexpr size_t HEADER = 5;   // SYNC0 SYNC1 LEN TYPE SEQ
constexpr size_t TRAILER = 2;  // CRC

enum MsgType : uint8_t
{
  CMD = 0x01,
  HOME = 0x02,
  CONFIG = 0x03,
  PING = 0x04,
  CALIB = 0x05,
  STATE = 0x81,
  ACK = 0x82,
  IMU = 0x83,
  PONG = 0x84,
  STATE2 = 0x86,
};

enum CmdFlags : uint8_t { CMD_ENABLE = 0x01, CMD_SW_ESTOP = 0x02, CMD_CLEAR_FAULTS = 0x04 };
enum AxisMode : uint8_t { MODE_STOP = 0, MODE_POSITION = 1, MODE_VELOCITY = 2, MODE_DUTY = 3 };
// v2 board state machine (STATE2 fsm)
enum Fsm : uint8_t { FSM_BOOT = 0, FSM_UNHOMED = 1, FSM_HOMING = 2, FSM_READY = 3, FSM_DRIVING = 4, FSM_FAULT = 5,
  FSM_ESTOP = 6 };
// v2 STATE2 faults: bits 0..13 = board safety core (masq::Fault), plus
enum SysFault : uint32_t
{
  SF_IMU0 = 1u << 16, SF_IMU1 = 1u << 17, SF_IMU2 = 1u << 18, SF_ENC = 1u << 19, SF_INA226 = 1u << 20,
  SF_STEP_LOSS = 1u << 21, SF_HOMING = 1u << 22, SF_OVERRUN = 1u << 23, SF_UNCALIBRATED = 1u << 24,
  SF_NO_SAVED_POS = 1u << 25, SF_POLARITY = 1u << 26
};
const char * fsm_name(uint8_t fsm);
std::string fault_names(uint32_t faults);   // comma list of the set bits
enum StatusFlags : uint8_t
{
  STATUS_HW_ESTOP = 0x01, STATUS_WATCHDOG = 0x02, STATUS_UNDERVOLT = 0x04, STATUS_FAULT = 0x08,
  // Teensy drive firmware (firmware/teensy_drive) additions
  STATUS_LATCHED = 0x10, STATUS_OVERCURRENT = 0x20, STATUS_OVERTEMP = 0x40, STATUS_LOWBATT = 0x80
};
enum AxisFlags : uint8_t
{
  AX_HOMED = 0x01, AX_HOMING = 0x02, AX_LIMIT_LOW = 0x04, AX_LIMIT_HIGH = 0x08, AX_FAULT = 0x10, AX_STALL = 0x20,
  AX_OVERCURRENT = 0x40, AX_OVERTEMP = 0x80   // Teensy drive firmware additions
};

struct AxisCommand
{
  uint8_t axis;
  uint8_t mode;
  float value;
};

struct AxisConfig
{
  uint8_t axis;
  float max_vel;
  float max_acc;
};

struct AxisState
{
  uint8_t axis = 0;
  uint8_t flags = 0;
  float pos = 0.f;
  float vel = 0.f;
  float effort = 0.f;
};

struct StateMsg
{
  uint8_t seq = 0;
  uint8_t status = 0;
  uint16_t vbat_mv = 0;
  std::vector<AxisState> axes;
  // v2 (STATE2) only
  bool v2 = false;
  uint32_t t_us = 0;
  uint8_t fsm = 0;
  uint32_t faults = 0;
  int16_t ibat_10ma = 0;
};

struct ImuSample
{
  uint32_t t_us = 0;
  uint8_t imu = 0;
  uint8_t flags = 0;
  float acc[3] = {0.f, 0.f, 0.f};
  float gyr[3] = {0.f, 0.f, 0.f};
};
enum ImuFlags : uint8_t { IMU_OK = 0x01, IMU_DUP = 0x02, IMU_FAIL = 0x04 };

struct Frame
{
  uint8_t type = 0;
  uint8_t seq = 0;
  std::vector<uint8_t> payload;
};

uint16_t crc16(const uint8_t * data, size_t len, uint16_t crc = 0xFFFF);

/// Wrap a payload into a complete frame (sync, header, CRC).
std::vector<uint8_t> encode_frame(uint8_t type, uint8_t seq, const std::vector<uint8_t> & payload);

std::vector<uint8_t> encode_cmd(uint8_t seq, uint8_t flags, const std::vector<AxisCommand> & cmds);
std::vector<uint8_t> encode_home(uint8_t seq, uint16_t axis_mask);
std::vector<uint8_t> encode_config(uint8_t seq, uint16_t watchdog_ms, const std::vector<AxisConfig> & axes);
std::vector<uint8_t> encode_ping(uint8_t seq);
std::vector<uint8_t> encode_state(const StateMsg & s);
std::vector<uint8_t> encode_ack(uint8_t seq, uint8_t acked_type, uint8_t code);

bool decode_state(const Frame & f, StateMsg & out);
bool decode_cmd(const Frame & f, uint8_t & flags, std::vector<AxisCommand> & out);
bool decode_home(const Frame & f, uint16_t & mask);
bool decode_config(const Frame & f, uint16_t & watchdog_ms, std::vector<AxisConfig> & out);

// v2
std::vector<uint8_t> encode_state2(const StateMsg & s);
std::vector<uint8_t> encode_imu(const std::vector<ImuSample> & samples);
std::vector<uint8_t> encode_calib(uint8_t seq, uint16_t axis_mask);
std::vector<uint8_t> encode_pong(uint8_t seq, uint8_t version, uint8_t fw_major, uint8_t fw_minor, uint8_t n_axes,
  uint32_t t_us);
bool decode_state2(const Frame & f, StateMsg & out);
bool decode_imu(const Frame & f, std::vector<ImuSample> & out);
bool decode_calib(const Frame & f, uint16_t & mask);

/// Incremental byte-stream parser: feed() any number of bytes, then pop complete, CRC-checked frames.
/// Garbage and corrupted frames are skipped (counted in crc_errors / dropped_bytes).
class Parser
{
public:
  void feed(const uint8_t * data, size_t len);
  std::optional<Frame> pop();
  uint32_t crc_errors() const {return crc_errors_;}
  uint32_t dropped_bytes() const {return dropped_;}

private:
  std::deque<uint8_t> buf_;
  std::deque<Frame> ready_;
  uint32_t crc_errors_ = 0;
  uint32_t dropped_ = 0;
  void scan();
};

}  // namespace masqiller_hardware::protocol
