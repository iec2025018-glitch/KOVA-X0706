#include "masqiller_hardware/transport.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>

namespace masqiller_hardware
{

// ------------------------------------------------------------------ serial
namespace
{
speed_t baud_const(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    default: return B0;
  }
}
}  // namespace

SerialTransport::SerialTransport(std::string port, int baud) : port_(std::move(port)), baud_(baud) {}

SerialTransport::~SerialTransport() {close();}

bool SerialTransport::open()
{
  close();
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {return false;}
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) {close(); return false;}
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CRTSCTS;
  tio.c_cflag &= ~CSTOPB;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  const speed_t s = baud_const(baud_);
  if (s == B0) {close(); return false;}
  cfsetispeed(&tio, s);
  cfsetospeed(&tio, s);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {close(); return false;}
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialTransport::close()
{
  if (fd_ >= 0) {::close(fd_); fd_ = -1;}
}

bool SerialTransport::write(const std::vector<uint8_t> & bytes)
{
  if (fd_ < 0) {return false;}
  size_t off = 0;
  int spins = 0;
  while (off < bytes.size()) {
    const ssize_t n = ::write(fd_, bytes.data() + off, bytes.size() - off);
    if (n > 0) {off += static_cast<size_t>(n); continue;}
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ++spins < 100) {continue;}
    return false;
  }
  return true;
}

bool SerialTransport::read(std::vector<uint8_t> & out)
{
  if (fd_ < 0) {return false;}
  uint8_t buf[512];
  while (true) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {out.insert(out.end(), buf, buf + n); continue;}
    if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {return true;}
    return false;
  }
}

// ------------------------------------------------------------------ mock board (firmware emulator)
void MockTransport::add_axis(uint8_t axis, const MockAxisParams & p)
{
  Ax a;
  a.p = p;
  a.pos = p.initial;
  a.target = p.initial;
  a.homed = !p.needs_homing;
  axes_[axis] = a;
}

bool MockTransport::write(const std::vector<uint8_t> & bytes)
{
  if (!open_) {return false;}
  rx_.feed(bytes.data(), bytes.size());
  while (auto f = rx_.pop()) {handle(*f);}
  return true;
}

bool MockTransport::read(std::vector<uint8_t> & out)
{
  if (!open_) {return false;}
  out.insert(out.end(), tx_.begin(), tx_.end());
  tx_.clear();
  return true;
}

void MockTransport::handle(const protocol::Frame & f)
{
  using namespace protocol;
  switch (f.type) {
    case CMD: {
        uint8_t flags = 0;
        std::vector<AxisCommand> cmds;
        if (!decode_cmd(f, flags, cmds)) {tx_ = encode_ack(f.seq, f.type, 4); return;}
        since_cmd_ = 0.0;
        enabled_ = (flags & CMD_ENABLE) && !(flags & CMD_SW_ESTOP) && !hw_estop_;
        for (const auto & c : cmds) {
          auto it = axes_.find(c.axis);
          if (it == axes_.end() || it->second.homing) {continue;}
          it->second.mode = c.mode;
          it->second.target = c.value;
        }
        // answer with STATE2 (v2 board; filled after the next advance(), i.e. one cycle of latency like the real
        // link)
        StateMsg s;
        s.seq = f.seq;
        s.status = (hw_estop_ ? STATUS_HW_ESTOP : 0);
        s.vbat_mv = 12600;
        s.v2 = true;
        s.t_us = static_cast<uint32_t>(static_cast<uint64_t>(t_ * 1e6));
        s.ibat_10ma = 150;
        bool homing = false, unhomed = false, moving = false;
        for (const auto & [id, a] : axes_) {
          homing = homing || a.homing;
          unhomed = unhomed || !a.homed;
          moving = moving || std::abs(a.vel) > 1e-3;
        }
        s.fsm = hw_estop_ ? FSM_ESTOP : homing ? FSM_HOMING : unhomed ? FSM_UNHOMED :
          (moving && enabled_) ? FSM_DRIVING : FSM_READY;
        for (const auto & [id, a] : axes_) {
          AxisState st;
          st.axis = id;
          st.flags = static_cast<uint8_t>((a.homed ? AX_HOMED : 0) | (a.homing ? AX_HOMING : 0));
          st.pos = static_cast<float>(a.pos);
          st.vel = static_cast<float>(a.vel);
          st.effort = 0.f;
          s.axes.push_back(st);
        }
        const auto bytes = encode_state2(s);
        tx_.insert(tx_.end(), bytes.begin(), bytes.end());
        break;
      }
    case HOME: {
        uint16_t mask = 0;
        if (!decode_home(f, mask)) {return;}
        for (auto & [id, a] : axes_) {
          if (id < 16 && (mask & (1u << id))) {a.homing = true; a.homed = false; a.mode = MODE_STOP;}
        }
        const auto b = encode_ack(f.seq, HOME, 0);
        tx_.insert(tx_.end(), b.begin(), b.end());
        break;
      }
    case CONFIG: {
        uint16_t wd = 500;
        std::vector<AxisConfig> cfg;
        if (!decode_config(f, wd, cfg)) {return;}
        watchdog_s_ = wd * 1e-3;
        for (const auto & c : cfg) {
          auto it = axes_.find(c.axis);
          if (it != axes_.end()) {it->second.max_vel = c.max_vel; it->second.max_acc = c.max_acc;}
        }
        const auto b = encode_ack(f.seq, CONFIG, 0);
        tx_.insert(tx_.end(), b.begin(), b.end());
        break;
      }
    case PING: {
        const auto b = encode_pong(f.seq, VERSION, 2, 0, static_cast<uint8_t>(axes_.size()),
          static_cast<uint32_t>(static_cast<uint64_t>(t_ * 1e6)));
        tx_.insert(tx_.end(), b.begin(), b.end());
        break;
      }
    case CALIB: {
        uint16_t mask = 0;
        if (!decode_calib(f, mask)) {return;}
        for (auto & [id, a] : axes_) {
          if (id < 16 && (mask & (1u << id))) {a.pos = 0.0; a.target = 0.0; a.homed = true;}
        }
        const auto b = encode_ack(f.seq, CALIB, 0);
        tx_.insert(tx_.end(), b.begin(), b.end());
        break;
      }
    default:
      break;
  }
}

void MockTransport::advance(double dt)
{
  if (dt <= 0.0) {return;}
  since_cmd_ += dt;
  t_ += dt;
  // IMU frames at 400 Hz, 3 samples each (level, at rest: gravity on +z)
  if (imu_) {
    if (imu_due_ < t_ - 0.1) {imu_due_ = t_;}   // no burst after a pause
    while (imu_due_ <= t_) {
      std::vector<protocol::ImuSample> v(3);
      for (uint8_t i = 0; i < 3; ++i) {
        v[i].t_us = static_cast<uint32_t>(static_cast<uint64_t>(imu_due_ * 1e6)) + 30u * i;
        v[i].imu = i;
        v[i].flags = protocol::IMU_OK;
        v[i].acc[2] = 9.80665f;
      }
      const auto b = protocol::encode_imu(v);
      tx_.insert(tx_.end(), b.begin(), b.end());
      imu_due_ += 0.0025;
    }
  }
  const bool watchdog = since_cmd_ > watchdog_s_;
  for (auto & [id, a] : axes_) {
    const double k = 1.0 - std::exp(-dt / std::max(a.p.tau, 1e-4));
    if (a.homing) {
      // homing routine: run towards the switch (count 0) at half speed, then zero
      const double step = 0.5 * a.max_vel * dt;
      const double prev = a.pos;
      a.pos = std::abs(a.pos) <= step ? 0.0 : a.pos - std::copysign(step, a.pos);
      a.vel = (a.pos - prev) / dt;
      if (a.pos == 0.0 && !hw_estop_) {a.homing = false; a.homed = true; a.target = 0.0; a.vel = 0.0;}
      if (hw_estop_) {a.homing = false; a.vel = 0.0;}
      continue;
    }
    const bool stop = !enabled_ || watchdog || hw_estop_ || a.mode == protocol::MODE_STOP;
    if (a.mode == protocol::MODE_POSITION) {
      // stepper / servo axis: follows the target with a lag, at most max_vel; holds in place when stopped
      const double prev = a.pos;
      if (!stop) {
        const double lim = a.max_vel * dt;
        a.pos += std::clamp((a.target - a.pos) * k, -lim, lim);
      }
      a.vel = (a.pos - prev) / dt;
    } else {
      // DC drive axis (velocity mode) or a STOP command: the speed follows the target (0 when stopped) with a lag
      const double want = stop ? 0.0 : std::clamp(a.target, -a.max_vel, a.max_vel);
      a.vel += (want - a.vel) * k;
      if (std::abs(a.vel) < 1e-6) {a.vel = 0.0;}
      a.pos += a.vel * dt;
    }
  }
}

}  // namespace masqiller_hardware
