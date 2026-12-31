// Host unit tests of the masqiller Teensy firmware logic (fw::Firmware and its modules) on the SimHal plant.
// The firmware codec is cross-checked against the ROS plugin's reference codec (masqiller_hardware protocol.cpp):
// every CMD here is encoded by the host codec and every reply decoded by it.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "firmware.h"
#include "masqiller_hardware/protocol.hpp"
#include "sim_hal.h"

namespace P = masqiller_hardware::protocol;
static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) {++g_pass;} else {++g_fail; std::printf("  FAIL %s:%d: %s  ", __FILE__, __LINE__, #cond); \
  std::printf(__VA_ARGS__); std::printf("\n");} } while (0)

static uint32_t rec_crc(const fw::PersistRec & r)
{
  const uint8_t * d = reinterpret_cast<const uint8_t *>(&r);
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < offsetof(fw::PersistRec, crc); ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));}
  }
  return ~c;
}
static fw::PersistRec record(const sim::SimHal & h, bool lifts)
{
  fw::PersistRec r{};
  r.magic = 0x4D515331;                       // firmware.cpp PERSIST_MAGIC, "MQS1"
  r.version = 1;
  r.zero_valid = lifts ? 0xFF : 0x0F;
  for (int i = 0; i < 8; ++i) {r.enc_zero[i] = static_cast<int16_t>(h.enc_zero_true[i]);}
  return r;
}
static void store(sim::SimHal & h, fw::PersistRec r)
{
  r.crc = rec_crc(r);
  h.persist_store(&r, sizeof(r));
}

struct Rig
{
  sim::SimHal h;
  fw::Firmware f{h};
  uint8_t seq = 0;
  P::Parser parser;
  P::StateMsg st;
  std::vector<P::ImuSample> imu;
  uint32_t n_state = 0, n_imu = 0, n_ack = 0;
  uint8_t flags = P::CMD_ENABLE;
  std::vector<P::AxisCommand> axes;   // the command the "host" streams at 100 Hz
  bool host = true;

  // steer_cal: give the board saved steering zeros (an assembled, calibrated robot) unless the test brought EEPROM
  Rig(std::function<void(sim::SimHal &)> setup = nullptr, bool steer_cal = true)
  {
    if (setup) {setup(h);}
    fw::PersistRec have;
    if (steer_cal && !h.persist_load(&have, sizeof(have))) {store(h, record(h, false));}
    f.begin();
    hold_all();
  }
  void hold_all()
  {
    axes.clear();
    for (uint8_t a = 0; a < 4; ++a) {axes.push_back({a, P::MODE_VELOCITY, 0.f});}
    for (uint8_t a = 4; a < 13; ++a) {axes.push_back({a, P::MODE_STOP, 0.f});}
  }
  void set(uint8_t axis, uint8_t mode, float v) {for (auto & c : axes) {if (c.axis == axis) {c.mode = mode; c.value = v;}}}
  void send(const std::vector<uint8_t> & b) {h.rx_push(b.data(), b.size());}
  void drain()
  {
    auto tx = h.tx_take();
    parser.feed(tx.data(), tx.size());
    while (auto fr = parser.pop()) {
      if (fr->type == P::STATE2 && P::decode_state2(*fr, st)) {++n_state;}
      else if (fr->type == P::IMU) {std::vector<P::ImuSample> s; if (P::decode_imu(*fr, s)) {imu = s; ++n_imu;}}
      else if (fr->type == P::ACK) {++n_ack;}
    }
  }
  // run with the host streaming CMD at 100 Hz (when host == true)
  void run(uint32_t ms)
  {
    for (uint32_t i = 0; i < ms; ++i) {
      if (host && (h.micros() / 1000) % 10 == 0) {send(P::encode_cmd(seq++, flags, axes)); flags &= ~P::CMD_CLEAR_FAULTS;}
      sim::run_us(h, f, 1000);
      drain();
    }
  }
  const P::AxisState & ax(int a) {return st.axes.at(a);}
  // HOME the lifts (seek to the bottom stop when nothing is saved); returns ms taken
  uint32_t home_lifts(uint32_t max_ms = 6000)
  {
    send(P::encode_home(seq++, 0x0F00));
    for (uint32_t t = 0; t < max_ms; t += 20) {
      run(20);
      bool ok = st.axes.size() == 13;
      for (int i = 8; ok && i < 12; ++i) {ok = (ax(i).flags & P::AX_HOMED) != 0;}
      if (ok) {return t + 20;}
    }
    return max_ms;
  }
};

static double rad_s(const P::AxisState & a) {return a.vel * 2 * M_PI / fw::WHEEL_COUNTS_PER_REV;}
static float cps(double rad_s) {return static_cast<float>(rad_s * fw::WHEEL_COUNTS_PER_REV / (2 * M_PI));}

// ------------------------------------------------------------------------------------------------ modules
static void test_stepgen()
{
  std::printf("[stepgen]\n");
  fw::StepGen g;
  bool changed = g.load(0, -37, 50);   // 37 pulses in one 1 ms period (50 ticks)
  CHECK(changed, "first negative load flips DIR");
  int pulses = 0, ticks = 0;
  uint16_t prev = 0;
  for (; ticks < 50; ++ticks) {const uint16_t m = g.tick(); if ((m & 1) && !(prev & 1)) {++pulses;} prev = m;}
  CHECK(pulses == 25 && g.pending(0) == -12, "rate capped at 25 per 50 ticks: %d pulses, %d pending", pulses, g.pending(0));
  for (; ticks < 100; ++ticks) {g.tick();}
  CHECK(g.pending(0) == 0 && g.emitted(0) == -37, "carry-over emitted: %lld", static_cast<long long>(g.emitted(0)));
  g.load(1, 19, 50);   // lift peak 19.2 kHz -> 19 per ms
  int p1 = 0;
  prev = 0;
  for (int t = 0; t < 50; ++t) {const uint16_t m = g.tick(); if ((m & 2) && !(prev & 2)) {++p1;} prev = m;}
  CHECK(p1 == 19, "19 pulses within one period: %d", p1);
}

static void test_edge_speed()
{
  std::printf("[edge speed]\n");
  fw::EdgeSpeed e;
  e.reset(1, 0);
  const double cps_true = 2000.0;   // 15 rad/s wheel ~ 1975 counts/s
  int32_t c = 0;
  for (uint32_t t = 100; t < 100000; t += 100) {
    c = static_cast<int32_t>(std::floor(cps_true * t * 1e-6));
    e.poll(t, c);
  }
  const float v = e.speed_cps(100000);
  CHECK(std::fabs(v - cps_true) / cps_true < 0.02, "M/T speed %.1f counts/s (true %.1f)", v, cps_true);
}

// ------------------------------------------------------------------------------------------------ power-up safety
static void test_powerup_safe()
{
  std::printf("[power-up: all outputs safe before the first CMD]\n");
  Rig r;
  // ordering: /OE kept disabled while the safe pattern is clocked; /OE enabled only after that latch
  int i_oe_en = -1, i_safe = -1, i_endiag = -1, i_step_off = -1;
  for (size_t i = 0; i < r.h.events.size(); ++i) {
    const auto & e = r.h.events[i];
    if (e.what == "oe_enable" && i_oe_en < 0) {i_oe_en = static_cast<int>(i);}
    if (e.what == "shift_out" && i_safe < 0) {i_safe = static_cast<int>(i);}
    if (e.what == "endiag_low" && e.value == 1 && i_endiag < 0) {i_endiag = static_cast<int>(i);}
    if (e.what == "stepper_off" && i_step_off < 0) {i_step_off = static_cast<int>(i);}
  }
  const uint32_t first = i_safe >= 0 ? r.h.events[i_safe].value : 0xFFFFFFFF;
  const uint32_t drive_bits = 0xFFu << fw::srbit::INA0;   // INA/INB of the 4 wheels
  CHECK(i_safe >= 0 && i_oe_en > i_safe, "first latch (%d) before /OE enable (%d)", i_safe, i_oe_en);
  CHECK((first & drive_bits) == 0, "first latched pattern has INA = INB = 0: 0x%06x", first);
  CHECK(((first >> fw::srbit::IMU_CS0) & 0x3F) == 0x3F, "every IMU CS high in the first pattern");
  CHECK(i_endiag >= 0 && i_endiag < i_oe_en, "VNH EN/DIAG pulled low before /OE enable");
  // no CMD yet: 300 ms of firmware time
  r.host = false;
  r.run(300);
  // VNH5019 brake to GND = INA = INB = 0 with PWM HIGH (PWM gates the low sides; PWM 0 would float = coast)
  bool pwm_brake = true;
  for (int k = 0; k < 4; ++k) {pwm_brake = pwm_brake && r.h.pwm_duty(k) == 1.0;}
  CHECK(pwm_brake, "PWM high (low sides on) on every wheel before the first CMD");
  CHECK((r.h.shift_bits() & drive_bits) == 0, "INA = INB = 0 (brake) before the first CMD");
  CHECK(!r.h.stepper_en(), "stepper drivers disabled before the first CMD");
  CHECK(r.h.steps_total() == 0, "no STEP pulses before the first CMD (%llu)", (unsigned long long)r.h.steps_total());
  CHECK(r.f.fsm() != P::FSM_DRIVING, "not driving (fsm %s)", P::fsm_name(r.f.fsm()));
  CHECK((r.f.safety().faults & (1u << 13)) != 0, "safety core reports NO_HOST_YET");
}

// ------------------------------------------------------------------------------------------------ homing
static void test_steer_homing_and_move()
{
  std::printf("[steering: AS5600 absolute homing, closed-loop move, step-loss re-sync]\n");
  const double init[4] = {0.30, -0.20, 0.10, -0.40};
  Rig r([&](sim::SimHal & h) {for (int i = 0; i < 4; ++i) {h.steer0[i] = init[i];}});
  r.run(60);
  bool homed = true;
  double err = 0;
  for (int i = 0; i < 4; ++i) {
    const auto & a = r.ax(4 + i);
    homed = homed && (a.flags & P::AX_HOMED);
    err = std::max(err, std::fabs(a.pos / fw::STEER_USTEPS_PER_RAD - init[i]));
  }
  CHECK(homed, "all 4 steering axes HOMED within 60 ms, no motion");
  CHECK(err < 0.0087, "reported = true angle within 0.5 deg (max err %.4f rad)", err);
  CHECK(r.h.steps_total() == 0, "homing moved nothing");
  // move FL to +0.6 rad
  r.set(4, P::MODE_POSITION, static_cast<float>(0.6 * fw::STEER_USTEPS_PER_RAD));
  r.run(600);
  const double t = r.h.stepper_true(0);
  CHECK(std::fabs(t - 0.6) < 0.01, "FL steering at %.4f rad (target 0.6)", t);
  CHECK(std::fabs(r.ax(4).pos / fw::STEER_USTEPS_PER_RAD - t) < 0.01, "reported %.4f vs true %.4f",
    r.ax(4).pos / fw::STEER_USTEPS_PER_RAD, t);
  // lose 2 full steps x 4 (128 microsteps = 4.8 deg) -> detected and corrected
  r.h.inject_slip(0, -128);
  r.run(20);
  const bool stall = r.ax(4).flags & P::AX_STALL;
  r.run(1500);
  CHECK(stall, "step loss flagged (AX_STALL)");
  CHECK(std::fabs(r.h.stepper_true(0) - 0.6) < 0.01, "re-synced and back on target: %.4f rad", r.h.stepper_true(0));
}

static void test_lift_seek_and_persist()
{
  std::printf("[lift: seek homing (no saved position), zero auto-calibration, EEPROM restore]\n");
  std::vector<uint8_t> eeprom;
  {
    Rig r([](sim::SimHal & h) {
        for (int i = 0; i < 4; ++i) {h.lift0[i] = 0.004 + 0.001 * i; h.enc_zero_true[4 + i] = 1000 + 500 * i;}
        store(h, record(h, true));             // lift zeros calibrated (CALIB at assembly)
      });
    r.run(50);
    CHECK(!(r.ax(8).flags & P::AX_HOMED), "lift without a saved position is NOT homed at boot");
    CHECK(r.f.fsm() == P::FSM_UNHOMED, "fsm UNHOMED (%s)", P::fsm_name(r.f.fsm()));
    r.send(P::encode_home(r.seq++, 0x0F00));
    uint32_t t_home = 0;
    for (int i = 0; i < 6000 && !(r.st.axes.size() && (r.ax(8).flags & P::AX_HOMED) && (r.ax(11).flags & P::AX_HOMED)); i += 50) {
      r.run(50);
      t_home = i + 50;
    }
    std::printf("  lift seek homing took %.2f s (from 4..7 mm at 2 mm/s)\n", t_home / 1000.0);
    bool ok = true;
    for (int i = 0; i < 4; ++i) {ok = ok && (r.ax(8 + i).flags & P::AX_HOMED) && std::fabs(r.h.stepper_true(4 + i) - 0.003) < 4e-4;}
    CHECK(ok, "all lifts homed: found the bottom stop, backed off 3 mm");
    CHECK(std::fabs(r.ax(8).pos / fw::LIFT_USTEPS_PER_M - r.h.stepper_true(4)) < 5e-5, "reported lift %.6f m", r.ax(8).pos / fw::LIFT_USTEPS_PER_M);
    // move to 30 mm, rest
    for (int i = 0; i < 4; ++i) {r.set(8 + i, P::MODE_POSITION, static_cast<float>(0.030 * fw::LIFT_USTEPS_PER_M));}
    r.run(4500);
    CHECK(std::fabs(r.h.stepper_true(4) - 0.030) < 5e-5, "lift at %.5f m (target 0.030)", r.h.stepper_true(4));
    r.run(3000);   // at rest -> recorded
    r.h.persist_load(nullptr, 0);
    fw::PersistRec rec;
    CHECK(r.h.persist_load(&rec, sizeof(rec)) && (rec.pos_valid & 0x0F) == 0x0F && std::fabs(rec.lift_m[0] - 0.030) < 1e-4,
      "EEPROM: lift positions valid at rest (%.5f), zero calibrated (0x%x)", rec.lift_m[0], rec.zero_valid);
    eeprom.resize(sizeof(rec));
    std::memcpy(eeprom.data(), &rec, sizeof(rec));
  }
  // reboot at 30 mm: homes from EEPROM turn + encoder, no motion
  Rig r2([&](sim::SimHal & h) {
      for (int i = 0; i < 4; ++i) {h.lift0[i] = 0.030; h.enc_zero_true[4 + i] = 1000 + 500 * i;}
      h.persist_store(eeprom.data(), eeprom.size());
    });
  r2.run(80);
  CHECK((r2.ax(8).flags & P::AX_HOMED) && std::fabs(r2.ax(8).pos / fw::LIFT_USTEPS_PER_M - 0.030) < 5e-5,
    "after reboot: lift homed at %.5f m without moving", r2.ax(8).pos / fw::LIFT_USTEPS_PER_M);
  CHECK(r2.h.steps_total() == 0, "no steps during the reboot homing");
  // first motion after the reboot invalidates the record before the lift moves
  r2.set(8, P::MODE_POSITION, static_cast<float>(0.035 * fw::LIFT_USTEPS_PER_M));
  size_t ev0 = r2.h.events.size();
  r2.run(200);
  int i_store = -1;
  for (size_t i = ev0; i < r2.h.events.size(); ++i) {if (r2.h.events[i].what == "persist_store") {i_store = static_cast<int>(i); break;}}
  CHECK(i_store >= 0, "record invalidated (EEPROM write) when the lift is commanded to move");
}

// ------------------------------------------------------------------------------------------------ wheels, safety
static void test_wheel_drive_and_heartbeat()
{
  std::printf("[wheel PI, heartbeat watchdog]\n");
  Rig r;
  r.run(30);   // the safety core arms only from a ~zero command
  r.home_lifts();
  for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(5.0));}
  r.run(1500);
  double w = r.h.wheel_w(0);
  CHECK(std::fabs(w - 5.0) < 0.15, "wheel at %.3f rad/s (cmd 5.0)", w);
  CHECK(std::fabs(rad_s(r.ax(0)) - w) < 0.25, "reported %.3f vs true %.3f rad/s", rad_s(r.ax(0)), w);
  CHECK(r.f.fsm() == P::FSM_DRIVING, "fsm DRIVING (%s)", P::fsm_name(r.f.fsm()));
  // host goes silent
  r.host = false;
  uint32_t t_brake = 0;
  for (uint32_t i = 1; i <= 500; ++i) {
    sim::run_us(r.h, r.f, 1000);
    if (!t_brake && r.f.wheel_duty(0) == 0.0f && r.h.pwm_duty(0) == 1.0) {t_brake = i;}   // VNH brake: INA = INB = 0, PWM HIGH
  }
  std::printf("  heartbeat: outputs braked %u ms after the last CMD (+ up to 10 ms CMD period)\n", t_brake);
  CHECK(t_brake > 0 && t_brake <= fw::HEARTBEAT_MS + 2, "brake within heartbeat 100 ms + 1 tick (%u ms)", t_brake);
  CHECK(std::fabs(r.h.wheel_w(0)) < 0.05, "wheel stopped after 0.5 s: %.3f rad/s", r.h.wheel_w(0));
}

static void test_estop()
{
  std::printf("[E-stop: GPIO edge -> PWM 0 + EN/DIAG low + stepper EN off; latch; re-arm only from 0]\n");
  for (int variant = 0; variant < 2; ++variant) {
    Rig r;
    r.run(30);
    for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(5.0));}
    r.set(4, P::MODE_POSITION, static_cast<float>(1.0 * fw::STEER_USTEPS_PER_RAD));   // steering moving
    r.run(1200);
    CHECK(r.h.stepper_en() && r.h.pwm_duty(0) > 0, "driving and steppers on before the E-stop");
    // press: loop opens (contactor drops motor power); the GPIO interrupt fires (variant 0) or is missed (1)
    sim::run_us(r.h, r.f, 300);   // mid-tick
    r.h.set_estop(true);
    const uint32_t t0 = r.h.micros();
    if (variant == 0) {r.f.isr_estop();}
    uint32_t lat = 0;
    for (uint32_t us = 0; us <= 2000; us += 20) {
      bool off = !r.h.stepper_en() && r.h.endiag_low();
      for (int k = 0; k < 4; ++k) {off = off && r.h.pwm_duty(k) == 0.0;}
      if (off) {lat = r.h.micros() - t0; break;}
      sim::run_us(r.h, r.f, 20);
      lat = 99999;
    }
    std::printf("  %s: PWM 0, EN/DIAG low, stepper EN off %u us after the edge\n",
      variant == 0 ? "GPIO ISR" : "ISR missed, 1 kHz poll", lat);
    CHECK(lat < 1000, "E-stop latency < 1 ms (%u us)", lat);
    r.run(100);
    CHECK(r.ax(0).flags & P::AX_HOMED, "STATE still flowing");
    CHECK((r.st.status & P::STATUS_HW_ESTOP) && (r.st.status & P::STATUS_LATCHED) && r.st.fsm == P::FSM_ESTOP,
      "STATE2: HW_ESTOP + LATCHED, fsm %s", P::fsm_name(r.st.fsm));
    // release the mushroom: still latched; CLEAR with a non-zero command: still latched
    r.h.set_estop(false);
    r.flags = P::CMD_ENABLE | P::CMD_CLEAR_FAULTS;
    r.run(200);
    CHECK((r.st.status & P::STATUS_LATCHED) && r.h.pwm_duty(0) == 0.0, "CLEAR with a non-zero wheel command is refused");
    CHECK(!(r.st.status & P::STATUS_HW_ESTOP) && r.st.fsm == P::FSM_ESTOP && (r.st.faults & 1u),
      "released loop: HW_ESTOP bit clear (loop closed), latch still reported (fsm ESTOP, fault ESTOP_HW)");
    for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, 0.f);}
    r.flags = P::CMD_ENABLE | P::CMD_CLEAR_FAULTS;
    r.run(200);
    CHECK(!(r.st.status & P::STATUS_LATCHED) && r.st.fsm != P::FSM_ESTOP, "cleared from a zero command (fsm %s)",
      P::fsm_name(r.st.fsm));
    for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(3.0));}
    r.run(1500);
    CHECK(std::fabs(r.h.wheel_w(0) - 3.0) < 0.2 && r.h.stepper_en(), "drives again: %.2f rad/s, steppers on", r.h.wheel_w(0));
    CHECK(std::fabs(r.h.stepper_true(0) - 1.0) < 0.01 && (r.ax(4).flags & P::AX_HOMED),
      "steering interrupted mid-move: re-homed from the AS5600 and finished at %.4f rad (target 1.0)", r.h.stepper_true(0));
  }
}

static void test_polarity_and_battery()
{
  std::printf("[wrong encoder polarity latch; battery cut-off]\n");
  {
    Rig r([](sim::SimHal & h) {h.set_wheel_enc_sign(1, -1);});
    r.run(30);
    r.set(1, P::MODE_VELOCITY, cps(4.0));
    r.run(1000);
    CHECK((r.st.faults & P::SF_POLARITY) && !r.h.endiag_low() && r.h.pwm_duty(1) == 1.0 && r.st.fsm == P::FSM_FAULT,
      "reversed encoder detected, wheels BRAKED (faults %s)", P::fault_names(r.st.faults).c_str());
    r.flags |= P::CMD_CLEAR_FAULTS;
    r.run(100);
    CHECK(r.st.faults & P::SF_POLARITY, "CLEAR with a moving command keeps the polarity latch");
    r.set(1, P::MODE_VELOCITY, 0.f);
    r.run(100);
    r.flags |= P::CMD_CLEAR_FAULTS;
    r.run(100);
    CHECK(!(r.st.faults & P::SF_POLARITY), "cleared from a zero command");
    CHECK(std::fabs(r.h.wheel_w(1)) < 6.0, "no runaway: %.2f rad/s", r.h.wheel_w(1));
  }
  {
    Rig r;
    r.run(30);
    for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(4.0));}
    r.run(800);
    r.h.set_vbat_override(9.6);   // 3.2 V/cell
    uint32_t t = 0;
    for (; t < 5000 && !(r.st.status & P::STATUS_UNDERVOLT); t += 10) {r.run(10);}
    r.run(300);
    std::printf("  battery 9.6 V: LV_STOP latched after %.2f s (sag filter + 0.5 s confirm)\n", t / 1000.0);
    CHECK((r.st.status & P::STATUS_LATCHED) && r.h.pwm_duty(0) == 1.0 && (r.h.shift_bits() & (0x3u << fw::srbit::INA0)) == 0 && !r.h.stepper_en(),
      "battery stop latched: wheels braked, steppers off");
    CHECK(std::fabs(r.st.vbat_mv - 9600) < 50, "vbat from the INA226 %u mV", r.st.vbat_mv);
  }
}

static void test_limit_stage_caps()
{
  // 11 Dec 2026: the LV / OT limit stage CAPS |target| at max_vel x speed_scale (15 x 0.5 = 7.5 rad/s) instead of
  // multiplying it: the Jetson supervisor already halves the command, so a multiplication gave 0.25 x
  std::printf("[battery LIMIT stage: speed_scale caps the wheel target]\n");
  Rig r;
  r.run(30);
  for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(4.0));}
  r.run(800);
  r.h.set_vbat_override(10.1);   // 3.37 V/cell: LIMIT (< 3.40), above the 3.30 stop
  uint32_t t = 0;
  for (; t < 12000 && !(r.st.faults & (1u << 9)); t += 10) {r.run(10);}   // F_LV_LIMIT
  r.run(1500);
  CHECK((r.st.faults & (1u << 9)) && !(r.st.status & P::STATUS_LATCHED), "LIMIT stage after %.2f s, not latched",
    t / 1000.0);
  CHECK(std::fabs(r.h.wheel_w(0) - 4.0) < 0.2, "4 rad/s below the cap is not scaled again: %.2f rad/s",
    r.h.wheel_w(0));
  for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(12.0));}
  r.run(1500);
  CHECK(std::fabs(r.h.wheel_w(0) - 7.5) < 0.3, "12 rad/s capped at max_vel x 0.5 = 7.5: %.2f rad/s", r.h.wheel_w(0));
}

static void test_imu_and_link()
{
  std::printf("[BMI088 x3 at 400 Hz, link, I2C budget]\n");
  Rig r;
  r.run(2000);
  const double sec = 2.0;
  std::printf("  IMU frames %u in %.1f s (%.0f Hz), STATE2 %u, I2C0 %u reads\n", r.n_imu, sec, r.n_imu / sec, r.n_state,
    r.h.i2c0_reads());
  CHECK(std::fabs(r.n_imu / sec - fw::IMU_HZ) < 10, "IMU frames at %.0f Hz", r.n_imu / sec);
  CHECK(r.imu.size() == 3 && std::fabs(r.imu[2].acc[2] - 9.81) < 0.05 && (r.imu[0].flags & P::IMU_OK),
    "3 samples/frame, gravity %.3f m/s^2", r.imu.size() == 3 ? r.imu[2].acc[2] : 0.f);
  CHECK(!(r.st.faults & (P::SF_IMU0 | P::SF_IMU1 | P::SF_IMU2 | P::SF_INA226)), "no sensor faults (%s)",
    P::fault_names(r.st.faults).c_str());
  CHECK(r.n_state >= 195, "one STATE2 per CMD (%u)", r.n_state);
  // I2C (Wire: TCA9548A + 8 AS5600), agent 106's transaction model incl. STATUS/AGC every 16th pass + 1 % retries
  const double util = r.h.i2c0_busy_us() / (sec * 1e6);
  const double per_sensor_hz = r.h.i2c0_reads() / 8.0 / sec;
  std::printf("  I2C0 utilisation %.1f %% at %.0f Hz per AS5600 (limit 70 %%; 400 kHz TCA9548A)\n", util * 100,
    per_sensor_hz);
  CHECK(util < 0.70, "I2C0 utilisation %.1f %% < 70 %%", util * 100);
  CHECK(per_sensor_hz > 240, "each AS5600 read at %.0f Hz", per_sensor_hz);
  // missing IMU: flagged, the others keep streaming
  Rig r2([](sim::SimHal & h) {h.set_imu_present(1, false);});
  r2.run(500);
  CHECK((r2.st.faults & P::SF_IMU1) && r2.imu.size() == 2, "IMU B missing -> SF_IMU1, 2 samples per frame");
}

static void test_link_frames()
{
  std::printf("[link: PING -> PONG v2, CALIB, SW E-stop flag, corrupted frames]\n");
  Rig r([](sim::SimHal & h) {h.steer0[2] = 0.25; h.enc_zero_true[2] = 3000;});
  r.run(50);
  // PONG (decoded by hand with the host parser: version, fw major, minor, n_axes, u32 t_us)
  r.send(P::encode_ping(77));
  sim::run_us(r.h, r.f, 200);
  auto tx = r.h.tx_take();
  P::Parser ps;
  ps.feed(tx.data(), tx.size());
  bool pong = false;
  while (auto fr = ps.pop()) {
    if (fr->type == P::PONG && fr->seq == 77 && fr->payload.size() == 8) {
      const uint32_t t = fr->payload[4] | fr->payload[5] << 8 | fr->payload[6] << 16 | static_cast<uint32_t>(fr->payload[7]) << 24;
      pong = fr->payload[0] == 2 && fr->payload[3] == 13 && t > 50000 && t <= r.h.micros();
    }
  }
  CHECK(pong, "PONG v2: version 2, 13 axes, firmware clock");
  // CALIB steer 2 at the current pose: zero -> reported 0, saved
  r.send(P::encode_calib(r.seq++, 1u << 6));
  const uint32_t ack0 = r.n_ack;
  r.run(60);
  CHECK(r.n_ack == ack0 + 1, "CALIB acknowledged");
  CHECK(std::fabs(r.ax(6).pos) < 0.0087 * fw::STEER_USTEPS_PER_RAD && (r.ax(6).flags & P::AX_HOMED),
    "steer 2 reads %.4f rad after CALIB at its pose", r.ax(6).pos / fw::STEER_USTEPS_PER_RAD);
  r.run(2100);
  fw::PersistRec rec;
  CHECK(r.h.persist_load(&rec, sizeof(rec)) && (rec.zero_valid & 4) && std::abs(rec.enc_zero[2] - (3000 + 163)) < 4,
    "zero stored in EEPROM: %d (expect ~%d)", rec.enc_zero[2], 3000 + 163);
  // SW E-stop flag in the CMD: wheels brake, STATE reports the watchdog/disabled reason
  r.run(30);
  for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(4.0));}
  r.run(1000);
  r.flags = P::CMD_ENABLE | P::CMD_SW_ESTOP;
  r.run(30);
  CHECK(r.f.wheel_duty(0) == 0.0f && (r.st.status & P::STATUS_WATCHDOG), "SW E-stop: braked (status 0x%02x)", r.st.status);
  // corrupted bytes on the link: resync, no spurious command
  r.flags = P::CMD_ENABLE;
  for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, 0.f);}
  const uint32_t rx0 = r.f.rx_frames();
  auto bad = P::encode_cmd(200, P::CMD_ENABLE, {{0, P::MODE_VELOCITY, 9999.f}});
  bad[bad.size() - 3] ^= 0x40;
  r.send(bad);
  const uint8_t junk[] = {0xA5, 0x5A, 0xFF, 0x00, 0x13, 0x37};
  r.h.rx_push(junk, sizeof(junk));
  r.run(200);
  CHECK(r.f.rx_frames() >= rx0 + 19 && std::fabs(r.h.wheel_w(0)) < 0.1, "bad CRC / junk dropped, link resynced (%u frames)",
    r.f.rx_frames() - rx0);
}

static void test_uncalibrated_and_seek_faults()
{
  std::printf("[1 Jan 2027: uncalibrated steering, lift seek faults, current sense, CALIB on a lift]\n");
  {
    Rig r(nullptr, false);                      // brand-new board: nothing saved
    r.run(30);
    for (uint8_t a = 0; a < 4; ++a) {r.set(a, P::MODE_VELOCITY, cps(4.0));}
    r.set(4, P::MODE_POSITION, static_cast<float>(0.6 * fw::STEER_USTEPS_PER_RAD));
    r.run(1000);
    CHECK(std::fabs(r.h.wheel_w(0)) < 0.1, "uncalibrated: no velocity driving (%.2f rad/s)", r.h.wheel_w(0));
    CHECK(std::fabs(r.h.stepper_true(0)) < 0.02, "uncalibrated: steering holds (%.3f rad)", r.h.stepper_true(0));
    r.send(P::encode_home(r.seq++, 0x0F00));
    r.run(7000);
    fw::PersistRec rec{};
    r.h.persist_load(&rec, sizeof(rec));
    CHECK((r.ax(8).flags & P::AX_HOMED) && !(rec.zero_valid & 0x10) && !(rec.pos_valid & 0x0F),
      "uncalibrated lift seek works but saves neither zero (0x%x) nor height (0x%x)", rec.zero_valid, rec.pos_valid);
  }
  auto seek = [](std::function<void(sim::SimHal &)> fault, int32_t zero_error) {
      Rig r([&](sim::SimHal & h) {
          for (int i = 0; i < 4; ++i) {h.lift0[i] = 0.030; h.enc_zero_true[4 + i] = 1000;}
          fw::PersistRec rec = record(h, true);
          rec.enc_zero[4] = static_cast<int16_t>(1000 + zero_error);
          store(h, rec);
        });
      r.run(30);
      fault(r.h);
      r.send(P::encode_home(r.seq++, 0x0F00));
      r.run(20000);
      return (r.ax(8).flags & P::AX_HOMED) != 0;
    };
  CHECK(seek([](sim::SimHal &) {}, 0), "healthy seek from 30 mm succeeds");
  CHECK(!seek([](sim::SimHal & h) {h.stepper_dead[4] = true;}, 0), "unplugged lift motor mid-travel: seek fails");
  CHECK(!seek([](sim::SimHal & h) {h.set_enc_present(4, false);}, 0), "dead encoder: seek fails");
  CHECK(!seek([](sim::SimHal &) {}, 2048), "stall that does not match the calibrated zero: seek fails");
  {
    Rig r([](sim::SimHal & h) {
        for (int i = 0; i < 4; ++i) {h.lift0[i] = 0.030;}
        fw::PersistRec rec = record(h, true);
        rec.pos_valid = 0x0F;
        for (float & m : rec.lift_m) {m = 0.030f;}
        store(h, rec);
      });
    r.run(100);
    r.send(P::encode_calib(r.seq++, 1u << 8));
    r.run(50);
    fw::PersistRec rec{};
    r.h.persist_load(&rec, sizeof(rec));
    CHECK(!(rec.pos_valid & 1) || std::fabs(rec.lift_m[0]) < 1e-4, "CALIB on a lift drops the old saved height (%.4f m)", rec.lift_m[0]);
  }
  {
    Rig r;
    r.run(30);
    r.set(0, P::MODE_VELOCITY, cps(3.0));
    r.run(1500);
    const double cs = r.h.cs_volts(0) / fw::CS_V_PER_A, rep = std::fabs(r.ax(0).effort) * 1e-3;
    CHECK(cs > 0.01 && std::fabs(rep - cs) < 0.05, "reported current %.3f A = CS %.3f A (not divided by duty %.2f)",
      rep, cs, r.f.wheel_duty(0));
  }
}

int main()
{
  test_uncalibrated_and_seek_faults();
  test_stepgen();
  test_edge_speed();
  test_powerup_safe();
  test_steer_homing_and_move();
  test_lift_seek_and_persist();
  test_wheel_drive_and_heartbeat();
  test_estop();
  test_polarity_and_battery();
  test_limit_stage_caps();
  test_imu_and_link();
  test_link_frames();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
