// Host unit tests for lib/masq_steer_enc (g++, no Teensy toolchain): make -C test/host_steer_enc
//  1. unit tests of the logic (wrap, homing, loss detection / re-sync / slow-down, encoder fault, multi-turn)
//  2. replay of vectors.txt from the Python sim reference (gen_vectors.py): every output must match bit for bit
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <fstream>
#include <sstream>
#include <string>

#include "stepper_encoder.h"

using namespace masq_enc;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                                  \
  do {                                                                            \
    if (c) g_pass++;                                                              \
    else { g_fail++; fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

static const double DEG = M_PI / 180.0;
static int32_t raw_of(double angle_rad, int32_t zero)   // ideal sensor, steering shaft
{
  long r = lround(angle_rad / (2 * M_PI) * ENC_COUNTS + zero);
  return static_cast<int32_t>(((r % ENC_COUNTS) + ENC_COUNTS) % ENC_COUNTS);
}

static void test_wrap()
{
  CHECK(wrap_counts(0) == 0);
  CHECK(wrap_counts(2047) == 2047);
  CHECK(wrap_counts(2048) == -2048);
  CHECK(wrap_counts(-2049) == 2047);
  CHECK(wrap_counts(4095) == -1);
  CHECK(wrap_counts(-4095) == 1);
  CHECK(round_half_even(2.5) == 2 && round_half_even(3.5) == 4 && round_half_even(-2.5) == -2);
}

static void test_homing_absolute()
{
  // module powered up at +37 deg, magnet zero at raw 3000: homed in home_samples cycles, no steps sent
  AxisController a(steer_config(3000));
  const double dt = 0.002;
  int32_t steps = 0;
  for (int i = 0; i < 4; i++) steps += a.update(dt, 0.0, raw_of(37 * DEG, 3000), true);
  CHECK(!(a.flags() & FLAG_HOMED) && (a.flags() & FLAG_HOMING));
  steps += a.update(dt, 0.0, raw_of(37 * DEG, 3000), true);
  CHECK(a.flags() & FLAG_HOMED);
  CHECK(steps == 0 && a.emitted() == 0);
  CHECK(fabs(a.position() - 37 * DEG) < 0.1 * DEG);
  // an inconsistent sample (magnet glitch) delays homing
  AxisController b(steer_config(100));
  for (int i = 0; i < 5; i++) b.update(dt, 0.0, raw_of((i == 2 ? 10 : -20) * DEG, 100), true);
  CHECK(!(b.flags() & FLAG_HOMED));
  for (int i = 0; i < 5; i++) b.update(dt, 0.0, raw_of(-20 * DEG, 100), true);
  CHECK((b.flags() & FLAG_HOMED) && fabs(b.position() + 20 * DEG) < 0.1 * DEG);
  // invalid reads never home
  AxisController c(steer_config(0));
  for (int i = 0; i < 20; i++) c.update(dt, 0.0, 0, false);
  CHECK(!(c.flags() & FLAG_HOMED));
}

static void test_tracking_and_loss()
{
  const int32_t zero = 1234;
  AxisController a(steer_config(zero));
  const double dt = 0.002;
  double rotor = 0.0;        // ideal motor: follows the emitted pulses
  const double cpu = a.config().counts_per_unit;
  for (int i = 0; i < 10; i++) a.update(dt, 0.0, raw_of(rotor, zero), true);
  CHECK(a.flags() & FLAG_HOMED);
  for (int i = 0; i < 500; i++) {             // 1 s towards +45 deg
    a.update(dt, 45 * DEG, raw_of(rotor, zero), true);
    rotor = a.emitted() / cpu;
  }
  CHECK(fabs(rotor - 45 * DEG) < 0.2 * DEG);
  CHECK(a.loss_events() == 0 && (a.flags() & FLAG_CLOSED));
  // the rotor slips back 3 electrical periods (12 full steps = 7.2 deg at the output)
  const double slip = -12.0 * 16 / cpu;
  rotor += slip;
  a.update(dt, 45 * DEG, raw_of(rotor, zero), true);
  CHECK(a.loss_events() == 1 && (a.flags() & FLAG_LOSS));
  CHECK(fabs(a.lost_counts() + 12 * 16) <= 2);                // re-sync corrected ~ -192 microsteps
  CHECK(fabs(a.velocity()) < 1.0);                            // restarted from rest
  CHECK(a.slow_remaining() > 1.9);
  // recovery at half speed back to 45 deg: peak speed <= 1.5 rad/s
  double vmax = 0;
  for (int i = 0; i < 500; i++) {
    const int64_t e0 = a.emitted();
    a.update(dt, 45 * DEG, raw_of(rotor, zero), true);
    const double rotor_new = rotor + (a.emitted() - e0) / cpu;
    vmax = fmax(vmax, fabs(rotor_new - rotor) / dt);
    rotor = rotor_new;
  }
  CHECK(fabs(rotor - 45 * DEG) < 0.2 * DEG);
  CHECK(vmax <= 1.5 + 1.0 / (cpu * dt) + 1e-6);               // + one microstep per cycle of quantisation
  CHECK(a.loss_events() == 1);
  for (int i = 0; i < 600; i++) a.update(dt, 45 * DEG, raw_of(rotor, zero), true);
  CHECK(!(a.flags() & FLAG_LOSS));                            // flag clears after slow_hold_s
  // a 1-step lag (0.6 deg output, load angle) is trimmed, not a loss
  rotor -= 16.0 / cpu;
  for (int i = 0; i < 200; i++) {
    const int64_t e0 = a.emitted();
    a.update(dt, 45 * DEG, raw_of(rotor, zero), true);
    rotor += (a.emitted() - e0) / cpu;
  }
  CHECK(a.loss_events() == 1 && a.trim_counts() != 0);
  CHECK(fabs(rotor - 45 * DEG) < 0.6 * DEG);                  // inside deadband + one encoder LSB
}

static void test_encoder_fault()
{
  AxisController a(steer_config(0));
  const double dt = 0.002;
  for (int i = 0; i < 10; i++) a.update(dt, 0.0, raw_of(0.0, 0), true);
  for (int i = 0; i < 3; i++) a.update(dt, 0.2, 0, false);
  CHECK(a.flags() & FLAG_ENC_FAULT);
  a.update(dt, 0.2, 0, false);
  CHECK(!(a.flags() & FLAG_CLOSED));                          // open loop on the step counter
  for (int i = 0; i < 500; i++) a.update(dt, 0.2, 0, false);
  CHECK(fabs(a.position() - 0.2) < 1e-3);                     // keeps steering open loop
  a.update(dt, 0.2, raw_of(0.2, 0), true);
  CHECK(!(a.flags() & FLAG_ENC_FAULT) && (a.flags() & FLAG_CLOSED));
}

static void test_lift_multiturn()
{
  // lift at 23.4 mm (11.7 screw turns) at power-up; saved position 23.0 mm (0.4 mm off, < half a turn = 1 mm)
  const int32_t zero = 777;
  const double lead = 0.002, x0 = 0.0234;
  auto raw_lift = [&](double x) {
    long r = lround(x / lead * ENC_COUNTS + zero);
    return static_cast<int32_t>(((r % ENC_COUNTS) + ENC_COUNTS) % ENC_COUNTS);
  };
  AxisController a(lift_config(zero), 0.0230);
  const double dt = 0.002;
  for (int i = 0; i < 10; i++) a.update(dt, x0, raw_lift(x0), true);
  CHECK(a.flags() & FLAG_HOMED);
  CHECK(fabs(a.position() - x0) < 2e-6);
  // drive to 60 mm through ~18 turns, the encoder counts them
  double x = x0;
  const double cpu = a.config().counts_per_unit;
  for (int i = 0; i < 2000; i++) {
    const int64_t e0 = a.emitted();
    a.update(dt, 0.060, raw_lift(x), true);
    x += (a.emitted() - e0) / cpu;
  }
  CHECK(fabs(x - 0.060) < 5e-6 && fabs(a.position() - 0.060) < 5e-6);
  // saved position off by more than half a turn -> wrong turn (documented limit: use the bottom switch then)
  AxisController b(lift_config(zero), 0.0234 + 0.0012);
  for (int i = 0; i < 10; i++) b.update(dt, x0, raw_lift(x0), true);
  CHECK(fabs(b.position() - (x0 + lead)) < 2e-6);
}

static void test_i2c_budget()
{
  const double us4 = i2c_sweep_us(4, 400000, true);
  const double us8 = i2c_sweep_us(8, 400000, true);
  printf("I2C sweep at 400 kHz through TCA9548A: 4 sensors %.0f us (max %.0f Hz), 8 sensors %.0f us (max %.0f Hz)\n",
         us4, 1e6 / us4, us8, 1e6 / us8);
  CHECK(us4 > 600 && us4 < 900);
  CHECK(1e6 / us4 > 500.0);                                  // a 500 Hz loop fits 4 steering sensors
}

static int replay(const char * path)
{
  std::ifstream f(path);
  if (!f) { fprintf(stderr, "no %s (run gen_vectors.py)\n", path); return 1; }
  std::string line;
  AxisController * a = nullptr;
  std::string name;
  long lines = 0, bad = 0;
  while (std::getline(f, line)) {
    if (line.rfind("case ", 0) == 0) {
      std::istringstream s(line.substr(5));
      int closed, multi; int32_t zero; double saved; std::string init;
      s >> name >> closed >> multi >> zero >> saved >> init;
      AxisConfig c = multi ? lift_config(zero) : steer_config(zero);
      c.closed_loop = closed != 0;
      delete a;
      a = new AxisController(c, saved);
      if (!closed) a->set_counter_units(strtod(init.c_str(), nullptr));
      continue;
    }
    if (line == "end" || !a) continue;
    double dt, tgt, pos; int32_t raw; int valid; char bar; long n; long long cnt, emi; int flags; unsigned le;
    std::istringstream s(line);
    s >> dt >> tgt >> raw >> valid >> bar >> n >> cnt >> emi >> flags >> pos >> le;
    const int32_t got_n = a->update(dt, tgt, raw, valid != 0);
    lines++;
    if (got_n != n || a->counter() != cnt || a->emitted() != emi || a->flags() != flags || a->position() != pos ||
        a->loss_events() != le) {
      if (bad++ < 5)
        fprintf(stderr, "replay %s line %ld: n %d/%ld counter %lld/%lld emitted %lld/%lld flags %d/%d pos %.17g/%.17g "
                "loss %u/%u\n", name.c_str(), lines, got_n, n, (long long)a->counter(), cnt, (long long)a->emitted(),
                emi, a->flags(), flags, a->position(), pos, a->loss_events(), le);
    }
  }
  delete a;
  printf("replay of the Python reference: %ld cycles, %ld mismatches\n", lines, bad);
  CHECK(lines > 1000 && bad == 0);
  return 0;
}

int main(int argc, char ** argv)
{
  test_wrap();
  test_homing_absolute();
  test_tracking_and_loss();
  test_encoder_fault();
  test_lift_multiturn();
  test_i2c_budget();
  replay(argc > 1 ? argv[1] : "vectors.txt");
  printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
