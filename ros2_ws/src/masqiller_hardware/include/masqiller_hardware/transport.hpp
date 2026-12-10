// Byte transports to one motor board: a POSIX serial port (USB-CDC or UART) and a mock board.
//
// The mock is a firmware emulator: it receives the SAME encoded frames the real board would get, parses them
// with protocol::Parser, simulates the axes (first-order lag, speed limit, homing, watchdog, E-stop) and answers
// with encoded STATE frames. Mock mode therefore exercises the whole host code path, including the codec.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "masqiller_hardware/protocol.hpp"

namespace masqiller_hardware
{

class Transport
{
public:
  virtual ~Transport() = default;
  virtual bool open() = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  /// Write raw bytes (a complete frame). Returns false on I/O error.
  virtual bool write(const std::vector<uint8_t> & bytes) = 0;
  /// Non-blocking read of whatever bytes are available (appended to out).
  virtual bool read(std::vector<uint8_t> & out) = 0;
  /// Advance simulated time (mock only; no-op for real hardware).
  virtual void advance(double /*dt*/) {}
  virtual std::string describe() const = 0;
};

class SerialTransport : public Transport
{
public:
  SerialTransport(std::string port, int baud);
  ~SerialTransport() override;
  bool open() override;
  void close() override;
  bool is_open() const override {return fd_ >= 0;}
  bool write(const std::vector<uint8_t> & bytes) override;
  bool read(std::vector<uint8_t> & out) override;
  std::string describe() const override {return port_ + " @" + std::to_string(baud_);}

private:
  std::string port_;
  int baud_;
  int fd_ = -1;
};

struct MockAxisParams
{
  double tau = 0.05;          // s, first-order lag (position or velocity loop)
  double initial = 0.0;       // counts at power-up (before homing)
  bool needs_homing = false;  // false: reports HOMED from the start (absolute encoder / DC wheel)
};

class MockTransport : public Transport
{
public:
  explicit MockTransport(std::string name) : name_(std::move(name)) {}
  void add_axis(uint8_t axis, const MockAxisParams & p);
  bool open() override {open_ = true; return true;}
  void close() override {open_ = false;}
  bool is_open() const override {return open_;}
  bool write(const std::vector<uint8_t> & bytes) override;
  bool read(std::vector<uint8_t> & out) override;
  void advance(double dt) override;
  std::string describe() const override {return "mock:" + name_;}
  void set_hw_estop(bool on) {hw_estop_ = on;}
  void set_imu(bool on) {imu_ = on;}   // emit v2 IMU frames (3 x BMI088 at 400 Hz) like the Teensy board

private:
  struct Ax
  {
    MockAxisParams p;
    uint8_t mode = protocol::MODE_STOP;
    double target = 0.0, pos = 0.0, vel = 0.0;
    double max_vel = 1e9, max_acc = 1e9;
    bool homed = false, homing = false;
  };
  std::string name_;
  bool open_ = false;
  bool hw_estop_ = false;
  bool enabled_ = false;
  bool imu_ = false;
  double t_ = 0.0;            // board clock (s)
  double imu_due_ = 0.0;
  double since_cmd_ = 1e9;
  double watchdog_s_ = 0.5;
  std::map<uint8_t, Ax> axes_;
  protocol::Parser rx_;
  std::vector<uint8_t> tx_;
  void handle(const protocol::Frame & f);
};

}  // namespace masqiller_hardware
