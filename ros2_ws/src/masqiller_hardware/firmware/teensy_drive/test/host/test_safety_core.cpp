// Host unit tests for lib/masq_safety (g++, no framework). make -C test/host
#include <cmath>
#include <cstdio>

#include "safety_core.h"

using namespace masq;

static int fails = 0, checks = 0;
#define CHECK(cond, ...) do { ++checks; if (!(cond)) { ++fails; std::printf("FAIL %s:%d  %s  ", __FILE__, __LINE__, #cond); \
  std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// a small driver around SafetyCore: 1 kHz ticks, host frames at 100 Hz while `host` is true
struct Rig
{
  SafetyCore core;
  SafetyInputs in;
  uint32_t t = 0;
  bool host = true, enable = true, sw_estop = false;
  float cmd = 0.0f;
  explicit Rig(const SafetyConfig & c = SafetyConfig()) : core(c) {in.vbat_v = 3 * 3.9f;}
  const SafetyOutputs & tick(bool clear = false)
  {
    t += 1;
    in.now_ms = t;
    in.host_frame = host && (t % 10 == 0 || clear);
    in.host_enable = enable;
    in.host_sw_estop = sw_estop;
    in.host_clear = clear;
    in.cmd_abs_max = cmd;
    const SafetyOutputs & o = core.step(in);
    in.estop_event = false;
    return o;
  }
  const SafetyOutputs & run(double s) {const SafetyOutputs * o = &core.out(); for (int k = 0; k < s * 1000; ++k) {o = &tick();} return *o;}
};

static void test_boot_and_arm()
{
  Rig r;
  r.host = false;
  auto o = r.run(0.5);
  CHECK(o.state == State::DISARMED && o.mode == OutMode::BRAKE, "boot without host must brake (state %d)", (int)o.state);
  CHECK(o.faults & F_NO_HOST_YET, "no-host flag");
  r.host = true; r.cmd = 500;                      // host appears with a deflected joystick: no arm
  o = r.run(0.2);
  CHECK(o.state != State::ARMED && o.mode == OutMode::BRAKE, "must not arm from a non-zero command");
  r.cmd = 0;
  o = r.run(0.05);
  CHECK(o.state == State::ARMED && o.mode == OutMode::DRIVE && o.speed_scale == 1.0f, "arms from zero");
  r.cmd = 500;
  o = r.run(0.5);
  CHECK(o.state == State::ARMED, "stays armed while driving");
  r.enable = false;
  o = r.run(0.05);
  CHECK(o.state == State::WATCHDOG && o.mode == OutMode::BRAKE && (o.faults & F_DISABLED), "CMD without ENABLE brakes");
  r.enable = true; r.sw_estop = true;
  o = r.run(0.05);
  CHECK(o.mode == OutMode::BRAKE && (o.faults & F_ESTOP_SW), "SW_ESTOP brakes");
}

static void test_heartbeat()
{
  Rig r;
  r.run(0.1);
  r.cmd = 2000;
  r.run(1.0);
  CHECK(r.core.out().state == State::ARMED, "armed before the cut");
  const uint32_t last_frame = r.t - (r.t % 10);   // frames on multiples of 10 ms
  r.host = false;
  uint32_t t_brake = 0;
  for (int k = 0; k < 500 && !t_brake; ++k) {if (r.tick().mode != OutMode::DRIVE) {t_brake = r.t;}}
  const uint32_t latency = t_brake - last_frame;
  std::printf("  heartbeat: brake %u ms after the last frame (timeout %u ms)\n", latency, r.core.config().heartbeat_timeout_ms);
  CHECK(latency > 100 && latency <= 102, "brake at the 100 ms timeout, got %u", latency);
  CHECK(r.core.out().faults & F_HEARTBEAT, "heartbeat flag");
  r.host = true;                                  // frames return, joystick still deflected
  auto o = r.run(0.2);
  CHECK(o.state == State::WATCHDOG && o.mode == OutMode::BRAKE, "no resume with a deflected command");
  r.cmd = 0;
  o = r.run(0.05);
  CHECK(o.state == State::ARMED, "resumes from zero");
}

static void test_estop_latch()
{
  Rig r;
  r.run(0.1);
  r.cmd = 1000;
  r.run(0.2);
  r.in.estop_event = true;                       // a short loop opening seen only by the ISR
  auto o = r.tick();
  CHECK(o.state == State::LATCHED && o.mode == OutMode::DISABLE && (o.latched & F_ESTOP_HW), "E-stop edge latches");
  o = r.run(1.0);
  CHECK(o.state == State::LATCHED, "stays latched with the loop closed again");
  o = r.tick(true);                              // reset while the joystick is deflected
  CHECK(o.state == State::LATCHED, "no clear from a non-zero command");
  r.cmd = 0;
  r.in.estop_open = true;
  r.run(0.02);
  o = r.tick(true);
  CHECK(o.state == State::LATCHED, "no clear while the loop is open");
  r.in.estop_open = false;
  r.run(0.02);
  o = r.tick(true);
  CHECK(o.state != State::LATCHED, "clears from zero with the loop closed (state %d)", (int)o.state);
  o = r.run(0.02);
  CHECK(o.state == State::ARMED, "re-armed");
}

static void test_diag()
{
  Rig r;
  r.run(0.1);
  r.in.diag_ok[2] = false;
  auto o = r.tick();
  CHECK(o.state == State::LATCHED && o.mode == OutMode::DISABLE && (o.latched & F_DIAG) && (o.ch_flags[2] & 0x10),
    "DIAG low latches a fault on channel 2");
  r.in.diag_ok[2] = true;
  r.run(0.1);
  o = r.tick(true);
  CHECK(o.state != State::LATCHED, "DIAG fault cleared by reset once the line is high again");
}

static double trip_time(float amps, double tmax, SafetyConfig c = SafetyConfig())
{
  Rig r(c);
  r.run(0.1);
  r.in.current_a[1] = amps;
  for (int k = 0; k < tmax * 1000; ++k) {
    if (r.tick().latched & F_OVERCURRENT) {return k * 1e-3;}
  }
  return -1;
}

static void test_overcurrent()
{
  const SafetyConfig c;
  const double stall = 1.25;                     // JGB37-520 stall at 12.6 V through the VNH5019
  const double expect = c.i2t_max / (stall * stall - c.i_cont_a * c.i_cont_a);
  const double t = trip_time(stall, 10);
  std::printf("  I2t: stall %.2f A trips after %.3f s (expected %.3f s)\n", stall, t, expect);
  CHECK(std::fabs(t - expect) < 0.01, "stall trip time %.3f vs %.3f", t, expect);
  CHECK(trip_time(0.6f, 600) < 0, "0.6 A (normal load) never trips");
  CHECK(trip_time(6.0f, 0.1) > 0.018 && trip_time(6.0f, 0.1) < 0.022, "6 A peak trips in ~20 ms");
  // 1.25 A for 1 s (an acceleration / kerb) must not trip, and the channel cools again
  Rig r;
  r.run(0.1);
  r.in.current_a[0] = 1.25f;
  auto o = r.run(1.0);
  CHECK(!(o.latched & F_OVERCURRENT), "1 s at stall current is tolerated");
  r.in.current_a[0] = 0.0f;
  r.run(3.0);
  CHECK(r.core.i2t(0) == 0.0f, "I2t decays to 0");
  // a trip, then reset: refused until the I2t has decayed below the re-arm fraction
  r.in.current_a[0] = 1.25f;
  o = r.run(2.5);
  CHECK(o.latched & F_OVERCURRENT, "stall trips");
  r.in.current_a[0] = 0.0f;                     // braked: no current
  o = r.tick(true);
  CHECK(o.latched & F_OVERCURRENT, "no clear right after the trip");
  const double cool = (r.core.i2t(0) - c.i2t_rearm_frac * c.i2t_max) / (c.i_cont_a * c.i_cont_a);
  r.run(cool + 0.05);
  o = r.tick(true);
  CHECK(!(o.latched & F_OVERCURRENT), "clears after %.2f s of cooling", cool);
}

static void test_battery()
{
  SafetyConfig c;
  Rig r(c);
  auto set = [&](float v_cell, float i_cs) {r.in.vbat_v = 3 * v_cell; for (int k = 0; k < 4; ++k) {r.in.current_a[k] = i_cs / 4;}};
  set(3.70f, 0.0f);
  auto o = r.run(5);
  CHECK(o.battery_stage == 0 && o.speed_scale == 1.0f, "3.70 V/cell: ok");
  // a 0.4 s acceleration spike: +8 A, the pack sags by 8 A x R (0.24 V/cell, down to 3.38 V/cell < limit)
  set(3.70f - 8.0f * c.r_pack_ohm / 3, 8.0f);
  o = r.run(0.4);
  set(3.70f, 0.0f);
  o = r.run(0.1);
  CHECK(o.battery_stage == 0, "a sag spike consistent with R_int is ignored (stage %d)", o.battery_stage);
  // slow discharge: 3.70 -> 3.20 V/cell over 100 s with 2 A on the motors; record stage entries
  float v_at[4] = {0, 0, 0, 0};
  for (int k = 0; k < 100000; ++k) {
    const float vc = 3.70f - 0.5f * k / 100000.0f;
    set(vc - 2.0f * c.r_pack_ohm / 3, 2.0f);   // loaded = open-circuit - I R
    const uint8_t before = r.core.out().battery_stage;
    o = r.tick();
    if (o.battery_stage > before) {v_at[o.battery_stage] = vc - 2.0f * c.r_pack_ohm / 3;}
  }
  std::printf("  battery: warn at %.3f, limit at %.3f, stop at %.3f V/cell (loaded)\n", v_at[1], v_at[2], v_at[3]);
  CHECK(v_at[1] < 3.50f && v_at[1] > 3.48f, "warn just under 3.50 (%.3f)", v_at[1]);
  CHECK(v_at[2] < 3.40f && v_at[2] > 3.38f, "limit just under 3.40 (%.3f)", v_at[2]);
  CHECK(v_at[3] < 3.30f && v_at[3] > 3.28f, "stop just under 3.30 (%.3f)", v_at[3]);
  CHECK(o.state == State::LATCHED && (o.latched & F_LV_STOP), "LV stop latches");
  // recovery a little above the stop threshold (inside the hysteresis): no clear
  r.cmd = 0;
  set(3.33f, 0.0f);
  r.run(10);
  o = r.tick(true);
  CHECK(o.latched & F_LV_STOP, "no clear inside the hysteresis band (3.33 < 3.35)");
  set(3.45f, 0.0f);                              // fresh-ish pack: clears to the LIMIT stage
  r.run(10);
  o = r.tick(true);
  r.run(0.1);
  o = r.core.out();
  CHECK(!(o.latched & F_LV_STOP) && o.battery_stage == 2 && o.speed_scale == c.lv_limit_scale,
    "clears to LIMIT (stage %d, scale %.2f)", o.battery_stage, o.speed_scale);
  // hysteresis on LIMIT: 3.42 stays limited, 3.46 releases (>= 3.45)
  set(3.42f, 0.0f);
  o = r.run(5);
  CHECK(o.battery_stage == 2, "3.42 stays in LIMIT (hysteresis)");
  set(3.46f, 0.0f);
  o = r.run(5);
  CHECK(o.battery_stage == 1 && o.speed_scale == 1.0f, "3.46 drops to WARN");
  // deep sag (pack collapsing beyond R_int): floor 3.0 V/cell for 0.3 s -> stop
  Rig f(c);
  f.in.vbat_v = 3 * 3.8f;
  f.run(2);
  f.in.vbat_v = 3 * 2.9f;
  o = f.run(0.25);
  CHECK(!(o.latched & F_LV_STOP), "0.25 s under the floor tolerated");
  o = f.run(0.1);
  CHECK(o.latched & F_LV_STOP, "0.35 s under the floor stops");
}

static void test_thermal()
{
  SafetyConfig c;
  c.i2t_max = 1e9f;                              // isolate the thermal model
  Rig r(c);
  r.run(0.1);
  r.in.current_a[3] = 1.25f;
  double t_warn = -1, t_lim = -1, t_stop = -1;
  for (int k = 0; k < 400000 && t_stop < 0; ++k) {
    const auto & o = r.tick();
    if (t_warn < 0 && (o.faults & F_OT_WARN)) {t_warn = k * 1e-3;}
    if (t_lim < 0 && (o.faults & F_OT_LIMIT)) {t_lim = k * 1e-3; CHECK(o.speed_scale == c.ot_limit_scale, "OT limit scales");}
    if (o.latched & F_OT_MOTOR) {t_stop = k * 1e-3;}
  }
  std::printf("  thermal: motor stalled at 1.25 A: warn %.0f s, limit %.0f s, stop %.0f s (winding %.1f degC)\n",
    t_warn, t_lim, t_stop, r.core.motor_temp(3));
  CHECK(t_warn > 0 && t_lim > t_warn && t_stop > t_lim, "staged thermal");
  // analytic check without tempco: T(t) = Ta + P Rth (1 - exp(-t / (Rth Cth)))
  SafetyConfig c0 = c;
  c0.motor.tempco = 0;
  Rig r0(c0);
  r0.in.current_a[0] = 1.0f;
  r0.run(100.0);
  const double p = 1.0 * 1.0 * c0.motor.r25_ohm, tau = c0.motor.rth_k_per_w * c0.motor.cth_j_per_k;
  const double expect = 25 + p * c0.motor.rth_k_per_w * (1 - std::exp(-100.0 / tau));
  CHECK(std::fabs(r0.core.motor_temp(0) - expect) < 0.2, "first-order model %.2f vs %.2f", r0.core.motor_temp(0), expect);
  // normal load never warns
  Rig r2(c);
  r2.in.current_a[0] = 0.5f;
  auto o = r2.run(1500);
  CHECK(!(o.faults & F_OT_WARN), "0.5 A continuous stays below the warning (%.1f degC)", r2.core.motor_temp(0));
}

int main()
{
  test_boot_and_arm();
  test_heartbeat();
  test_estop_latch();
  test_diag();
  test_overcurrent();
  test_battery();
  test_thermal();
  std::printf("safety_core: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
