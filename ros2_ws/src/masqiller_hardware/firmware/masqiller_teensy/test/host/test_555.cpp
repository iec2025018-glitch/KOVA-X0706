// Host tests of the per-motor protections. Built twice: -DMOTOR_VARIANT=4 (GM37-555) and default (JGB37-520).
#include <cmath>
#include <cstdio>

#include "fw_config.h"
#include "fw_safety.h"
#include "gains.h"
#include "wheel_ctrl.h"

static int g_pass = 0, g_fail = 0;
#define CHECK(c, ...) do {if (c) {++g_pass;} else {++g_fail; std::printf("FAIL: "); std::printf(__VA_ARGS__); std::printf("\n");}} while (0)

// plant: first-order DC motor at the wheel; r_scale = true resistance / model resistance; stalled: w stays 0
struct Res {float i_max, w_end, i_settled;};
static Res drive(float r_scale, bool stalled, float t1, float t2, float tgt2)
{
  fw::WheelPI pi;
  pi.set_slew(40.0f);
  float w = 0, duty = 0, i = 0;
  Res r{0, 0, 0};
  for (float t = 0; t < t2; t += 0.001f) {
    const float cs = std::fabs(i);   // CS = motor current (high side on all period)
    duty = pi.step(t < t1 ? 15.0f : tgt2, w, cs, 12.6f, true);
    i = (duty * (12.6f - MOTOR.Vd0) - MOTOR.Ko * w) / (MOTOR.R * r_scale);
    if (std::fabs(i) > r.i_max) {r.i_max = std::fabs(i);}
    const float tau = MOTOR.Ko * i * MOTOR.eta;
    if (!stalled) {w += 0.001f * (tau - 0.05f * (w > 0 ? 1 : -1)) / 0.02f;}
  }
  r.w_end = w;
  r.i_settled = std::fabs(i);
  return r;
}

static float trip_time(float amps, float max_s)
{
  masq::SafetyConfig c;
  fw::apply_motor_safety(c);
  masq::I2tMonitor m;
  m.configure(c);
  for (float t = 0; t < max_s; t += 0.001f) {if (m.step(0.001f, amps)) {return t;}}
  return -1.0f;
}

int main()
{
  masq::SafetyConfig c, d;
  fw::apply_motor_safety(c);
#if defined(MOTOR_VARIANT) && MOTOR_VARIANT == 4
  CHECK(std::fabs(fw::WHEEL_COUNTS_PER_REV - 836.0f) < 0.01f, "counts/rev %.1f", fw::WHEEL_COUNTS_PER_REV);
  CHECK(trip_time(3.19f, 600) < 0, "a 25 deg hold (3.19 A) must never trip");
  const float ts = trip_time(6.5f, 30), tp = trip_time(10.0f, 1);
  CHECK(ts > 0.8f && ts < 1.3f, "6.5 A stall trips in %.2f s", ts);
  CHECK(tp >= 0.018f && tp < 0.03f, "10 A trips in %.3f s", tp);
  const Res a = drive(1.0f, true, 1.0f, 1.0f, 15.0f);
  CHECK(a.i_max <= 5.55f && a.i_max > 4.5f, "stall burst %.2f A", a.i_max);
  CHECK(a.i_settled <= 3.75f && a.i_settled > 3.3f, "stall sustained %.2f A", a.i_settled);
  const float tl = trip_time(3.7f, 60);
  CHECK(tl > 10.0f && tl < 30.0f, "stall held at the sustained limit trips in %.1f s", tl);
  const Res b = drive(1.0f, false, 2.0f, 4.0f, -15.0f);
  CHECK(b.i_max <= 5.6f && b.w_end < -12.0f, "reversal: peak %.2f A, end %.1f rad/s", b.i_max, b.w_end);
  const Res e = drive(0.7f, true, 1.0f, 1.0f, 15.0f);   // real winding 30 % below the model
  CHECK(e.i_settled < 4.0f, "R-30 %%: settled %.2f A (first-tick peak %.2f)", e.i_settled, e.i_max);
  std::printf("555: stall %.2f A, reversal %.2f A, R-30%% settled %.2f / peak %.2f A, trip 6.5 A %.2f s\n",
    a.i_max, b.i_max, e.i_settled, e.i_max, ts);
#else
  CHECK(std::fabs(fw::WHEEL_COUNTS_PER_REV - 827.2f) < 0.01f, "default counts/rev %.1f", fw::WHEEL_COUNTS_PER_REV);
  CHECK(c.i_cont_a == d.i_cont_a && c.i2t_max == d.i2t_max && c.i_peak_a == d.i_peak_a && c.motor.r25_ohm == d.motor.r25_ohm,
    "default safety settings unchanged");
  CHECK(fw::current_limit_duty(1.0f, -10.0f, 12.0f, 1.0f) == 1.0f && fw::WHEEL_I_LIMIT_A == 0.0f, "no limit by default");
  (void)drive;
  (void)trip_time;
#endif
  std::printf("test_555 (variant %d): %d passed, %d failed\n",
#ifdef MOTOR_VARIANT
    MOTOR_VARIANT,
#else
    0,
#endif
    g_pass, g_fail);
  return g_fail ? 1 : 0;
}
