// fw_sil: the masqiller Teensy firmware logic (fw::Firmware, unmodified) on the SimHal plant, in real time, behind a
// pseudo-terminal. The ROS hardware plugin opens the pty exactly like /dev/masq_teensy (bringup sim:=false
// mock:=false hardware_params:=<yaml with ports: LINK>), so the whole host path (plugin, protocol v2, controllers,
// safety) runs against the real firmware code.
//
//   fw_sil --link /path/ttyMASQ [--persist file.bin] [--calibrated] [--udp 47112] [--log run.csv]
//          [--steer0 a,b,c,d] [--lift0 a,b,c,d]
//
// UDP control (127.0.0.1:<udp>, one text command per datagram, reply "ok ..." / json):
//   estop 1|0     press / release the mushroom (loop opens, contactor drops motor power)
//   vbat V        battery override (V < 0: model)       rxmute 1|0   drop every received byte (link loss)
//   slip AX N     lose N microsteps on stepper AX (0..8) diag B 1|0   VNH board B fault (EN/DIAG low)
//   status        json with fsm, faults, pose, wheels    quit
// Log (CSV, 100 Hz): time, truth pose (swerve kinematics from the plant's wheel speeds and steering angles),
// wheel speeds, steering / lift / width truth, PWM, FSM, faults.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "firmware.h"
#include "sim_hal.h"

namespace
{
volatile sig_atomic_t g_stop = 0;
void on_sig(int) {g_stop = 1;}

std::vector<double> parse_list(const char * s)
{
  std::vector<double> v;
  const char * p = s;
  while (*p) {
    char * e;
    v.push_back(std::strtod(p, &e));
    if (e == p) {break;}
    p = *e == ',' ? e + 1 : e;
  }
  return v;
}

int64_t mono_ns()
{
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

// body twist from the 4 module velocities (least squares), modules FL FR RL RR at (+-L, +-W)
struct Pose
{
  double x = 0, y = 0, yaw = 0, vx = 0, vy = 0, wz = 0, dist = 0;
};
void integrate(Pose & p, const sim::SimHal & h, double dt)
{
  constexpr double R = 0.04, L = 0.1403, W0 = 0.238;
  const double W = W0 + h.stepper_true(8);
  const double mx[4] = {L, L, -L, -L}, my[4] = {W, -W, W, -W};
  // normal equations of [1 0 -y; 0 1 x] [vx vy wz]^T = [ux uy]
  double sux = 0, suy = 0, sw = 0, sxx = 0;
  for (int i = 0; i < 4; ++i) {
    const double v = h.wheel_w(i) * R, d = h.stepper_true(i);
    const double ux = v * std::cos(d), uy = v * std::sin(d);
    sux += ux;
    suy += uy;
    sw += -my[i] * ux + mx[i] * uy;
    sxx += mx[i] * mx[i] + my[i] * my[i];
  }
  // sum(x) = sum(y) = 0 for the symmetric layout: the system decouples
  p.vx = sux / 4;
  p.vy = suy / 4;
  p.wz = sw / sxx;
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  p.x += (c * p.vx - s * p.vy) * dt;
  p.y += (s * p.vx + c * p.vy) * dt;
  p.yaw += p.wz * dt;
  p.dist += std::hypot(p.vx, p.vy) * dt;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string link, persist, log_path;
  int udp_port = 47112;
  bool calibrated = false;
  std::vector<double> steer0 = {0.30, -0.20, 0.10, -0.40}, lift0 = {0.004, 0.006, 0.005, 0.007};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() {return i + 1 < argc ? argv[++i] : "";};
    if (a == "--link") {link = next();}
    else if (a == "--persist") {persist = next();}
    else if (a == "--log") {log_path = next();}
    else if (a == "--udp") {udp_port = std::atoi(next());}
    else if (a == "--calibrated") {calibrated = true;}
    else if (a == "--steer0") {steer0 = parse_list(next());}
    else if (a == "--lift0") {lift0 = parse_list(next());}
    else {std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2;}
  }
  if (link.empty()) {std::fprintf(stderr, "--link PATH is required\n"); return 2;}

  // ---- pty
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {std::perror("posix_openpt"); return 1;}
  const char * sname = ptsname(master);
  const int slave = open(sname, O_RDWR | O_NOCTTY);   // kept open: the master never sees EOF/EIO between clients
  termios t{};
  tcgetattr(slave, &t);
  cfmakeraw(&t);
  tcsetattr(slave, TCSANOW, &t);
  fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
  unlink(link.c_str());
  if (symlink(sname, link.c_str()) != 0) {std::perror("symlink"); return 1;}

  // ---- UDP control
  const int us = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(udp_port));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(us, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {std::perror("bind udp"); return 1;}
  fcntl(us, F_SETFL, fcntl(us, F_GETFL) | O_NONBLOCK);

  // ---- plant + firmware
  sim::SimHal h;
  h.log_events = false;
  for (int i = 0; i < 4; ++i) {
    h.steer0[i] = i < static_cast<int>(steer0.size()) ? steer0[i] : 0;
    h.lift0[i] = i < static_cast<int>(lift0.size()) ? lift0[i] : 0;
    h.enc_zero_true[i] = 517 + 311 * i;         // assembly: magnets glued at arbitrary angles
    h.enc_zero_true[4 + i] = 1201 + 733 * i;
  }
  if (!persist.empty()) {
    h.set_persist_file(persist);
    FILE * pf = std::fopen(persist.c_str(), "rb");
    if (!pf && calibrated) {
      // a robot whose steering zeros were calibrated (CALIB) but that never saved a lift / width position
      fw::PersistRec r;
      r.magic = 0x4D515331;
      r.version = 1;
      r.zero_valid = 0x0F;
      for (int i = 0; i < 8; ++i) {r.enc_zero[i] = static_cast<int16_t>(h.enc_zero_true[i]);}
      uint32_t c = 0xFFFFFFFFu;
      const uint8_t * d = reinterpret_cast<const uint8_t *>(&r);
      for (size_t k = 0; k < offsetof(fw::PersistRec, crc); ++k) {
        c ^= d[k];
        for (int b = 0; b < 8; ++b) {c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));}
      }
      r.crc = ~c;
      h.persist_store(&r, sizeof(r));
    }
    if (pf) {std::fclose(pf);}
  }
  h.set_serial_fd(master);
  fw::Firmware f(h);
  f.begin();

  FILE * logf = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "w");
  if (logf) {
    std::fprintf(logf, "t,x,y,yaw,vx,vy,wz,dist,w0,w1,w2,w3,steer0,steer1,steer2,steer3,lift0,lift1,lift2,lift3,width,"
      "pwm0,pwm1,pwm2,pwm3,fsm,faults,stepper_en,estop,endiag_low,rx_frames,vbat\n");
  }
  std::signal(SIGINT, on_sig);
  std::signal(SIGTERM, on_sig);
  std::printf("fw_sil: %s -> %s, UDP 127.0.0.1:%d, persist %s\n", link.c_str(), sname, udp_port,
    persist.empty() ? "(memory)" : persist.c_str());
  std::fflush(stdout);

  Pose pose;
  int64_t next = mono_ns();
  uint64_t ticks = 0, late = 0;
  char buf[256];
  while (!g_stop) {
    sim::run_us(h, f, 1000);
    integrate(pose, h, 1e-3);
    ++ticks;
    // UDP control
    sockaddr_in from{};
    socklen_t fl = sizeof(from);
    ssize_t n;
    while ((n = recvfrom(us, buf, sizeof(buf) - 1, 0, reinterpret_cast<sockaddr *>(&from), &fl)) > 0) {
      buf[n] = 0;
      char cmd[32] = {};
      double a = 0, b = 0;
      const int k = std::sscanf(buf, "%31s %lf %lf", cmd, &a, &b);
      std::string reply = "ok";
      const std::string c = k >= 1 ? cmd : "";
      if (c == "estop") {h.set_estop(a != 0); if (a != 0) {f.isr_estop();}}   // the GPIO edge interrupt
      else if (c == "vbat") {h.set_vbat_override(a);}
      else if (c == "rxmute") {h.set_rx_mute(a != 0);}
      else if (c == "slip") {h.inject_slip(static_cast<int>(a), static_cast<int32_t>(b));}
      else if (c == "diag") {h.set_chip_fault(static_cast<int>(a), b != 0);}
      else if (c == "quit") {g_stop = 1;}
      else if (c == "status") {
        char js[640];
        std::snprintf(js, sizeof(js),
          "{\"t\":%.3f,\"fsm\":\"%u\",\"faults\":%u,\"x\":%.4f,\"y\":%.4f,\"yaw\":%.4f,\"dist\":%.4f,"
          "\"w\":[%.3f,%.3f,%.3f,%.3f],\"steer\":[%.4f,%.4f,%.4f,%.4f],\"lift\":[%.5f,%.5f,%.5f,%.5f],"
          "\"width\":%.5f,\"pwm\":[%.3f,%.3f,%.3f,%.3f],\"stepper_en\":%d,\"estop\":%d,\"endiag_low\":%d,"
          "\"rx\":%u,\"late\":%llu,\"ctl_us_max\":%u}",
          h.micros() * 1e-6, f.fsm(), f.faults(), pose.x, pose.y, pose.yaw, pose.dist,
          h.wheel_w(0), h.wheel_w(1), h.wheel_w(2), h.wheel_w(3),
          h.stepper_true(0), h.stepper_true(1), h.stepper_true(2), h.stepper_true(3),
          h.stepper_true(4), h.stepper_true(5), h.stepper_true(6), h.stepper_true(7), h.stepper_true(8),
          h.pwm_duty(0), h.pwm_duty(1), h.pwm_duty(2), h.pwm_duty(3), h.stepper_en(), !h.motor_power(),
          h.endiag_low(), f.rx_frames(), static_cast<unsigned long long>(late), f.control_us_max());
        reply = js;
      } else {reply = "error: unknown command";}
      sendto(us, reply.data(), reply.size(), 0, reinterpret_cast<sockaddr *>(&from), fl);
      fl = sizeof(from);
    }
    if (logf && ticks % 10 == 0) {
      std::fprintf(logf, "%.3f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,"
        "%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%u,%u,%d,%d,%d,%u,%.3f\n",
        h.micros() * 1e-6, pose.x, pose.y, pose.yaw, pose.vx, pose.vy, pose.wz, pose.dist,
        h.wheel_w(0), h.wheel_w(1), h.wheel_w(2), h.wheel_w(3),
        h.stepper_true(0), h.stepper_true(1), h.stepper_true(2), h.stepper_true(3),
        h.stepper_true(4), h.stepper_true(5), h.stepper_true(6), h.stepper_true(7), h.stepper_true(8),
        h.pwm_duty(0), h.pwm_duty(1), h.pwm_duty(2), h.pwm_duty(3), f.fsm(), f.faults(), h.stepper_en(),
        !h.motor_power(), h.endiag_low(), f.rx_frames(), h.vbat());
      if (ticks % 1000 == 0) {std::fflush(logf);}
    }
    // real-time pacing (1 ms of firmware time per 1 ms of wall time)
    next += 1000000;
    const int64_t now = mono_ns();
    if (now > next + 50000000) {++late; next = now;}   // > 50 ms behind: resync (counted)
    else if (next > now) {
      timespec ts{static_cast<time_t>(next / 1000000000LL), static_cast<long>(next % 1000000000LL)};
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
    }
  }
  if (logf) {std::fclose(logf);}
  unlink(link.c_str());
  close(slave);
  close(master);
  close(us);
  std::printf("fw_sil: stopped after %.1f s, %llu resyncs\n", ticks * 1e-3, static_cast<unsigned long long>(late));
  return 0;
}
