#include "wheel_ctrl.h"

#include <math.h>
#include <stdlib.h>

#include "fw_config.h"
#include "gains.h"

namespace fw
{
namespace
{
inline float clampf(float v, float lo, float hi) {return v < lo ? lo : (v > hi ? hi : v);}
constexpr int MIN_COUNTS = 4;
constexpr uint32_t MIN_SPAN_US = 8000, MAX_AGE_US = 250000;
constexpr float T = 1.0f / LOOP_HZ;
constexpr float A_REF_TAU = 0.02f;   // s, acceleration feed-forward filter (wheel_pi.ino)
inline float i_for_torque(float tau, float w)   // gearbox: eta while driving, 1/eta while back-driven
{
  return (tau * w >= 0) ? tau / (MOTOR.Ko * MOTOR.eta) : tau * MOTOR.eta / MOTOR.Ko;
}
}  // namespace

float current_limit_duty(float duty, float w, float vbat, float trim, float limit_a)
{
  if (WHEEL_I_LIMIT_A <= 0.0f) {return duty;}
  if (limit_a < 0.0f) {limit_a = WHEEL_I_LIMIT_A;}
  const float v_av = fmaxf(vbat - MOTOR.Vd0, 1.0f);
  const float e = MOTOR.Ko * w, v = limit_a * trim * MOTOR.R;
  return clampf(duty, clampf((e - v) / v_av, -1.0f, 1.0f), clampf((e + v) / v_av, -1.0f, 1.0f));
}

float current_limit_trim(float trim, float i_meas_abs, float limit_a)
{
  if (WHEEL_I_LIMIT_A <= 0.0f) {return 1.0f;}
  const float over = i_meas_abs - (limit_a < 0.0f ? WHEEL_I_LIMIT_A : limit_a);
  return clampf(trim + (over > 0 ? -0.02f * over : 0.002f), 0.3f, 1.0f);   // per 1 kHz tick
}

void EdgeSpeed::reset(uint32_t t_us, int32_t count)
{
  for (int j = 0; j < REC; ++j) {t_[j] = 0; c_[j] = count;}
  head_ = 0;
  t_[0] = t_us;
  c_[0] = count;
  last_ = count;
}

void EdgeSpeed::poll(uint32_t t_us, int32_t count)
{
  if (count != last_) {
    const uint32_t h = (head_ + 1) % REC;
    t_[h] = t_us;
    c_[h] = count;
    head_ = h;
    last_ = count;
  }
}

void EdgeSpeed::copy_from(const EdgeSpeed & o)
{
  for (int j = 0; j < REC; ++j) {t_[j] = o.t_[j]; c_[j] = o.c_[j];}
  head_ = o.head_;
  last_ = o.last_;
}

float EdgeSpeed::speed_cps(uint32_t t_now) const
{
  const uint32_t h = head_;
  const uint32_t tl = t_[h];
  const int32_t cl = c_[h];
  const uint32_t age = t_now - tl;
  if (age > MAX_AGE_US) {return 0.0f;}
  int ref = -1, oldest = -1;
  for (int n = 1; n < REC; ++n) {
    const int j = static_cast<int>((h + REC - n) % REC);
    const uint32_t span = tl - t_[j];
    if (span > MAX_AGE_US || t_[j] == 0) {break;}
    if (span > 0) {oldest = j;}
    const int32_t dc = abs(cl - c_[j]);
    if (dc >= MIN_COUNTS && (dc & 3) == 0 && span >= MIN_SPAN_US) {ref = j; break;}
  }
  if (ref < 0) {ref = oldest;}
  if (ref < 0) {return 0.0f;}
  float w = static_cast<float>(cl - c_[ref]) / (static_cast<float>(tl - t_[ref]) * 1e-6f);
  if (age > 0) {
    const float bound = 1.25f / (static_cast<float>(age) * 1e-6f);   // widest uneven Hall gap ~1.11 counts
    if (fabsf(w) > bound) {w = copysignf(bound, w);}
  }
  return w;
}

float WheelPI::step(float target, float w, float cs_amps, float vbat, bool enable)
{
  // battery filter (20 ms) for the voltage compensation
  if (!vinit_) {vbat_f_ = vbat; vinit_ = true;}
  vbat_f_ += T / (0.02f + T) * (vbat - vbat_f_);
  const float v_av = fmaxf((VCOMP ? vbat_f_ : V_NOM) - MOTOR.Vd0, 1.0f);
  const float acc = (w - w_prev_) / T;
  // current sense: the high side is on all period, so CS = |I| (no division by duty, 1 Jan 2027); sign of the drive
  i_meas_ = (fabsf(duty_) > 0.05f) ? copysignf(cs_amps, duty_) : 0.0f;
  const float i_mod = (duty_ * fmaxf(vbat_f_ - MOTOR.Vd0, 0.0f) - MOTOR.Ko * w) / MOTOR.R;
  const float i_use = (DRIVER_VNH5019 && i_mod * duty_ > 0) ? i_meas_ : i_mod;
  const float tm = MOTOR.Ko * i_use * ((i_use * w >= 0) ? MOTOR.eta : 1.0f / MOTOR.eta);
  tau_hat_ += T / (DOB_TAU + T) * (tm - MOTOR.J * acc - tau_hat_);
  if (!enable) {
    I_ = 0; duty_ = 0; ref_s_ = 0; a_ref_ = 0; u_ = 0; w_prev_ = w;
    return 0.0f;
  }
  const float r_prev = ref_s_;
  ref_s_ += clampf(target - ref_s_, -slew_ * T, slew_ * T);
  a_ref_ += T / (A_REF_TAU + T) * ((ref_s_ - r_prev) / T - a_ref_);
  const float sgn = ref_s_ > 1e-3f ? 1.0f : (ref_s_ < -1e-3f ? -1.0f : 0.0f);
  const float tau_ff = sgn * TAU_ROLL_FF + MOTOR.J * a_ref_;
  float u = MOTOR.Ko * ref_s_ + MOTOR.R * (MOTOR.I0 * sgn + i_for_torque(tau_ff, ref_s_));
  if (DOB_GAIN > 0 && sgn != 0) {
    u += DOB_GAIN * MOTOR.R * sgn * fmaxf(sgn * tau_hat_ - TAU_ROLL_FF, 0.0f) / (MOTOR.Ko * MOTOR.eta);
  }
  const float x = clampf((fabsf(ref_s_) - W_BLEND_LO) / (W_BLEND_HI - W_BLEND_LO), 0.0f, 1.0f);
  const float Kp = GAINS_LO.Kp + x * (GAINS_HI.Kp - GAINS_LO.Kp);
  const float Ki = GAINS_LO.Ki + x * (GAINS_HI.Ki - GAINS_LO.Ki);
  const float e = ref_s_ - w;
  float g = 1.0f;
  if (BRAKE_SCALE != 1.0f) {
    const float i_est = (u_ - MOTOR.Ko * w) / MOTOR.R;
    if (i_est * w < 0 && fabsf(w) > 0.2f) {g = BRAKE_SCALE;}
  }
  u += g * Kp * e + I_;
  const float duty = u / v_av;
  // short burst above the sustained limit; the budget comes back only once the current is well below it
  if (fabsf(i_meas_) > 1.05f * WHEEL_I_LIMIT_A) {
    burst_used_ += T;
  } else if (fabsf(i_meas_) < 0.8f * WHEEL_I_LIMIT_A) {
    burst_used_ = fmaxf(burst_used_ - 0.25f * T, 0.0f);
  }
  const float lim = burst_used_ < WHEEL_BURST_S ? WHEEL_I_BURST_A : WHEEL_I_LIMIT_A;
  i_trim_ = current_limit_trim(i_trim_, fabsf(i_meas_), lim);
  const float ds = current_limit_duty(clampf(duty, -1.0f, 1.0f), w, vbat_f_, i_trim_, lim);
  if (!((duty > ds && e > 0) || (duty < ds && e < 0))) {I_ += T * g * Ki * e;}
  duty_ = ds;
  u_ = ds * v_av;
  w_prev_ = w;
  return ds;
}

}  // namespace fw
