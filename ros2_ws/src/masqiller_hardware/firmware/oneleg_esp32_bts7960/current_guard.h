// Drive-motor current limit and stall cutoff for the one-leg test rig (ESP32 + BTS7960, GM37-555), 31 Dec 2026.
// Portable (no Arduino calls): host-tested by test_current_guard.cpp. UNVERIFIED ON HARDWARE.
// Numbers follow the project's 555 profile (1 Jan 2027): limit 3.7 A (gearbox rated 8 kg.cm) with a 5.5 A burst for
// 0.5 s (was a flat 6.5 A = 14.6 kg.cm), 3.5 A I2t threshold, I2t 30 A^2 s, peak 7 A.
// A test-rig guard, not a safety system: keep the 10 A fuse and the e-stop.
#pragma once
#include <stdint.h>

struct GuardConfig {
  float limit_a = 3.7f;      // fold the PWM back above this (sustained)
  float burst_a = 5.5f;      // allowed for burst_ms
  uint32_t burst_ms = 500;
  float peak_a = 7.0f;       // trip if above this for peak_ms
  uint32_t peak_ms = 20;
  float cont_a = 3.5f;       // I2t above this current
  float i2t_max = 30.0f;     // A^2 s
  float stall_duty = 0.25f;  // stall check only above this |duty|
  long stall_counts = 5;     // fewer encoder counts than this ...
  uint32_t stall_ms = 500;   // ... for this long = stalled
  bool has_encoder = true;
};

enum GuardFault : uint8_t { GUARD_OK = 0, GUARD_PEAK = 1, GUARD_I2T = 2, GUARD_STALL = 3 };

class CurrentGuard {
public:
  explicit CurrentGuard(const GuardConfig & c = GuardConfig()) : c_(c) {}

  // call every dt_ms (1..10 ms). duty_cmd -1..1 (wanted), amps = |measured|, counts = encoder. Returns duty to apply.
  float step(uint32_t dt_ms, float duty_cmd, float amps, long counts) {
    const float dt = dt_ms * 0.001f;
    float e = i2t_ + (amps * amps - c_.cont_a * c_.cont_a) * dt;
    i2t_ = e > 0 ? e : 0;
    if (fault_ != GUARD_OK) {
      // latched: leaves only with a zero command and a cooled I2t
      if (duty_cmd == 0.0f && i2t_ <= 0.5f * c_.i2t_max) {reset_timers(); fault_ = GUARD_OK;}
      return 0.0f;
    }
    peak_t_ = amps > c_.peak_a ? peak_t_ + dt_ms : 0;
    if (peak_t_ >= c_.peak_ms) {fault_ = GUARD_PEAK; return 0.0f;}
    if (i2t_ > c_.i2t_max) {fault_ = GUARD_I2T; return 0.0f;}
    if (amps > 1.05f * c_.limit_a) {burst_t_ += dt_ms;} else if (amps < 0.8f * c_.limit_a && burst_t_ > 0) {burst_t_ -= 1;}
    const float lim = burst_t_ < c_.burst_ms ? c_.burst_a : c_.limit_a;
    scale_ += amps > lim ? -0.05f * (amps - lim) * dt_ms : 0.001f * dt_ms;
    if (scale_ > 1.0f) {scale_ = 1.0f;}
    if (scale_ < 0.05f) {scale_ = 0.05f;}
    const float out = duty_cmd * scale_;
    const float mag = duty_cmd < 0 ? -duty_cmd : duty_cmd;
    if (c_.has_encoder && mag >= c_.stall_duty) {
      stall_t_ += dt_ms;
      const long moved = counts - ref_;
      if (moved >= c_.stall_counts || moved <= -c_.stall_counts) {ref_ = counts; stall_t_ = 0;}
      if (stall_t_ >= c_.stall_ms) {fault_ = GUARD_STALL; return 0.0f;}
    } else {
      stall_t_ = 0;
      ref_ = counts;
    }
    return out;
  }
  GuardFault fault() const {return fault_;}
  float scale() const {return scale_;}

private:
  void reset_timers() {peak_t_ = stall_t_ = 0; scale_ = 1.0f;}
  GuardConfig c_;
  GuardFault fault_ = GUARD_OK;
  float i2t_ = 0, scale_ = 1.0f;
  uint32_t peak_t_ = 0, stall_t_ = 0, burst_t_ = 0;
  long ref_ = 0;
};
