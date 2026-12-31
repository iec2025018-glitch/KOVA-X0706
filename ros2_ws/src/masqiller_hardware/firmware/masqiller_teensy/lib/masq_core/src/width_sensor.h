// Draw-wire width sensor check (31 Dec). Same rules and numbers as masqiller_description/scripts/width_sensor_core.py.
// NOT WIRED INTO THE FIRMWARE: no ADS1115 driver, no protocol field, never run on hardware.
#pragma once
#include <math.h>

namespace width_sensor {
constexpr float RANGE_M = 0.500f, EXT_AT_ZERO = 0.266f, TRACK_MINUS_EXT = 0.210f;
constexpr float EXT_MIN = 0.026f, EXT_MAX = 0.482f, RANGE_MARGIN = 0.008f;
constexpr float MAX_SPEED = 0.10f, JUMP_MARGIN = 0.004f, TOL = 0.005f, TOL_TIME = 0.30f, STALE = 0.25f;
constexpr int SETTLE = 5;
enum Fault { OK = 0, BAD_ADC, OUT_OF_RANGE, STALE_SENSOR, JUMP, DISAGREES };

struct Checker {
  Fault fault = OK;
  int good = 0;
  float prev_ext = 0, t_prev = 0, t_bad = 0;
  bool have_prev = false, disagreeing = false;

  // wiper_counts / supply_counts from the ADC, step_width = qL + qR from the step count, t in seconds.
  // true only when track_m holds a trusted measurement; otherwise track_m is left untouched.
  bool sample(float wiper_counts, float supply_counts, float step_width, float t, float &track_m) {
    if (fault != OK) return false;
    if (!(supply_counts > 0) || !isfinite(wiper_counts)) { fault = BAD_ADC; return false; }
    const float ext = wiper_counts / supply_counts * RANGE_M;
    if (!(ext >= EXT_MIN - RANGE_MARGIN && ext <= EXT_MAX + RANGE_MARGIN)) { fault = OUT_OF_RANGE; return false; }
    if (have_prev) {
      if (t - t_prev > STALE) { fault = STALE_SENSOR; return false; }
      if (fabsf(ext - prev_ext) > MAX_SPEED * (t - t_prev) + JUMP_MARGIN) { fault = JUMP; return false; }
    }
    prev_ext = ext; t_prev = t; have_prev = true;
    if (!(fabsf(ext - (EXT_AT_ZERO + step_width)) <= TOL)) {
      good = 0;
      if (!disagreeing) { disagreeing = true; t_bad = t; }
      if (t - t_bad >= TOL_TIME) fault = DISAGREES;
      return false;
    }
    disagreeing = false;
    if (good < SETTLE) good++;
    if (good < SETTLE) return false;
    track_m = ext + TRACK_MINUS_EXT;
    return true;
  }
};
}  // namespace width_sensor
