// masq_steer_enc: see stepper_encoder.h. Mirror of swerve_sim_env/scripts/roboterrain/stepper_axis.py.
#include "stepper_encoder.h"

#include <math.h>

namespace masq_enc
{
int32_t wrap_counts(int32_t d)
{
  int32_t m = (d + 2048) % ENC_COUNTS;
  if (m < 0) m += ENC_COUNTS;                 // Python % is never negative
  return m - 2048;
}

int64_t round_half_even(double x) { return static_cast<int64_t>(nearbyint(x)); }   // default FE_TONEAREST

static double fmin_(double a, double b) { return a < b ? a : b; }
static double fmax_(double a, double b) { return a > b ? a : b; }

AxisConfig steer_config(int32_t enc_zero, int32_t enc_sign)
{
  AxisConfig c;                                // defaults are the steering axis
  c.enc_zero = enc_zero;
  c.enc_sign = enc_sign;
  return c;
}

AxisConfig lift_config(int32_t enc_zero, int32_t enc_sign)
{
  AxisConfig c;
  c.counts_per_unit = 200.0 * 16.0 / 0.002;    // microsteps per m (T8x2)
  c.units_per_enc_rev = 0.002;
  c.enc_zero = enc_zero;
  c.enc_sign = enc_sign;
  c.multiturn = true;
  c.min_pos = 0.0;
  c.max_pos = 0.080;
  c.max_vel = 0.012;
  c.max_acc = 0.1;
  c.deadband = 0.00002;
  c.loss_threshold = 0.00006;                  // 1.5 electrical periods (0.04 mm each)
  c.home_tol = 0.00001;
  return c;
}

AxisController::AxisController(const AxisConfig & cfg, double saved_pos) : c_(cfg), saved_pos_(saved_pos)
{
  if (c_.home_samples > HOME_MAX) c_.home_samples = HOME_MAX;
  if (c_.home_samples < 1) c_.home_samples = 1;
  if (!c_.closed_loop) flags_ = FLAG_HOMED;    // open loop: homed by a switch (or assumed) before use
}

double AxisController::decode(int32_t raw)
{
  const double u = c_.units_per_enc_rev / ENC_COUNTS;
  if (!c_.multiturn) return static_cast<double>(c_.enc_sign * wrap_counts(raw - c_.enc_zero)) * u;
  acc_ += wrap_counts(raw - last_raw_);        // needs < half a turn between two reads
  last_raw_ = raw;
  return static_cast<double>(c_.enc_sign * (acc_ - c_.enc_zero)) * u;
}

void AxisController::seed_multiturn(int32_t raw)
{
  const double u = c_.units_per_enc_rev / ENC_COUNTS;
  const double want = saved_pos_ / (c_.enc_sign * u) + c_.enc_zero;   // accumulated counts at saved_pos
  const int64_t k = round_half_even((want - raw) / ENC_COUNTS);
  acc_ = raw + k * ENC_COUNTS;
  last_raw_ = raw;
  has_last_raw_ = true;
}

void AxisController::set_counter_units(double pos)
{
  counter_ = round_half_even(pos * c_.counts_per_unit);
  frac_ = 0.0;
}

void AxisController::request_rehome()
{
  if (!c_.closed_loop) return;
  flags_ &= static_cast<uint8_t>(~FLAG_HOMED);
  home_n_ = 0;
  vel_ = 0.0;
}

double AxisController::position() const
{
  if ((flags_ & FLAG_CLOSED) && has_enc_) return enc_pos_;
  return static_cast<double>(counter_) / c_.counts_per_unit;
}

int32_t AxisController::update(double dt, double target, int32_t raw, bool valid)
{
  if (slow_t_ <= 0) flags_ &= static_cast<uint8_t>(~FLAG_LOSS);
  if (c_.closed_loop) {
    if (valid) {
      if (c_.multiturn && !has_last_raw_) seed_multiturn(raw);
      enc_pos_ = decode(raw);
      has_enc_ = true;
      fail_ = 0;
      flags_ &= static_cast<uint8_t>(~FLAG_ENC_FAULT);
    } else {
      if (fail_ < 255) fail_++;
      if (fail_ >= c_.enc_fail_limit) flags_ |= FLAG_ENC_FAULT;
    }
  }
  if (!(flags_ & FLAG_HOMED)) {
    flags_ |= FLAG_HOMING;
    if (valid && has_enc_) {
      if (home_n_ == c_.home_samples) {        // keep the newest home_samples, oldest first (same sum order)
        for (uint8_t i = 1; i < home_n_; i++) home_[i - 1] = home_[i];
        home_n_--;
      }
      home_[home_n_++] = enc_pos_;
      double s = 0.0;
      for (uint8_t i = 0; i < home_n_; i++) s += home_[i];
      const double m = s / home_n_;
      bool ok = home_n_ == c_.home_samples;
      for (uint8_t i = 0; ok && i < home_n_; i++) ok = fabs(home_[i] - m) <= c_.home_tol;
      if (ok) {
        set_counter_units(m);
        flags_ = static_cast<uint8_t>((flags_ | FLAG_HOMED) & ~FLAG_HOMING);
      }
    }
    return 0;                                  // no steps until homed
  }
  const bool closed = c_.closed_loop && !(flags_ & FLAG_ENC_FAULT) && has_enc_;
  flags_ = closed ? static_cast<uint8_t>(flags_ | FLAG_CLOSED) : static_cast<uint8_t>(flags_ & ~FLAG_CLOSED);
  if (closed && valid) {
    const double err = enc_pos_ - static_cast<double>(counter_) / c_.counts_per_unit;
    if (fabs(err) > c_.loss_threshold) {
      const int64_t corr = round_half_even(enc_pos_ * c_.counts_per_unit) - counter_;
      lost_counts_ += corr;
      loss_events_++;
      set_counter_units(enc_pos_);
      trim_acc_ = 0.0;
      vel_ = 0.0;                              // the rotor stalled: restart the ramp from rest
      slow_t_ = c_.slow_hold_s;
      flags_ |= FLAG_LOSS;
    } else if (fabs(err) > c_.deadband) {
      trim_acc_ += (err - copysign(c_.deadband, err)) * fmin_(1.0, c_.corr_gain * dt) * c_.counts_per_unit;
      const int64_t n = round_half_even(trim_acc_);
      trim_acc_ -= static_cast<double>(n);
      counter_ += n;
      trim_counts_ += n;
    }
  }
  // ---- step generator (trapezoidal; the counter moves, every whole microstep is a STEP pulse)
  const double vmax = c_.max_vel * (slow_t_ > 0 ? c_.slow_factor : 1.0);
  slow_t_ = fmax_(0.0, slow_t_ - dt);
  const double tgt = fmin_(c_.max_pos, fmax_(c_.min_pos, target));
  const double d = tgt - (static_cast<double>(counter_) + frac_) / c_.counts_per_unit;
  const double v_des = fabs(d) > 0.5 / c_.counts_per_unit ? copysign(fmin_(vmax, sqrt(2.0 * c_.max_acc * fabs(d))), d)
                                                          : 0.0;
  const double dv = c_.max_acc * dt;
  vel_ = fmax_(vel_ - dv, fmin_(vel_ + dv, v_des));
  double inc = vel_ * dt * c_.counts_per_unit + frac_;
  if (v_des == 0.0 && fabs(vel_) <= dv) {
    vel_ = 0.0;
    inc = static_cast<double>(round_half_even(tgt * c_.counts_per_unit) - counter_);   // snap the last fraction
  }
  const int64_t n = round_half_even(inc);
  frac_ = v_des != 0.0 ? inc - static_cast<double>(n) : 0.0;
  counter_ += n;
  emitted_ += n;
  return static_cast<int32_t>(n);
}

double i2c_sweep_us(uint8_t n_sensors, double bus_hz, bool mux, double overhead_us)
{
  const double bit_us = 1e6 / bus_hz;
  const double sel = 1 + 9 + 9 + 1;                          // S, addr, channel byte, P
  const double read = 1 + 9 + 9 + 1 + 9 + 18 + 1;            // S, addr, reg, Sr, addr, 2 data bytes, P
  const double per = (mux ? sel : 0.0) + read;
  return n_sensors * (per * bit_us + (mux ? 2 : 1) * overhead_us);
}
}  // namespace masq_enc
