// Step-pulse generator for the 9 stepper axes: one DDA (phase accumulator) per axis, clocked by ONE hardware timer
// ISR at STEP_TICK_HZ (50 kHz). Chosen instead of TeensyStep: TeensyStep v2 does not support the Teensy 4 (the
// Teensy 4 rewrite is an unreleased beta), and its move-oriented controllers do not fit 9 independent axes whose
// targets are re-planned every few ms. Here the planner (masq_steer_enc AxisController, run per encoder sample)
// hands over "n pulses for the next period" and the DDA spreads them evenly; pulses not emitted carry over.
// A STEP pulse is one tick high, at least one tick low: max 25 kHz per axis (lift peak: 19.2 kHz).
// DIR: load() reports a direction change; the caller sets the DIR bit (74HC595) BEFORE the next tick can step
// (both happen inside one critical section; TMC2209 DIR set-up time is 20 ns).
#pragma once
#include <stdint.h>

namespace fw
{

class StepGen
{
public:
  static constexpr int MAX_AXES = 9;
  static constexpr uint32_t ONE = 1u << 16;          // Q16: one step per tick
  // Add n pulses (signed) to emit over the next period_ticks DDA ticks. Returns true if the direction changed
  // (caller: set DIR = dir(ax) before leaving the critical section).
  bool load(int ax, int32_t n, uint32_t period_ticks);
  // One DDA tick: returns the STEP levels (bit k = axis k high). ISR.
  uint16_t tick();
  void flush(int ax);                                // drop pending pulses (E-stop, disable)
  int dir(int ax) const {return dir_[ax];}
  int32_t pending(int ax) const {return pending_[ax];}
  int64_t emitted(int ax) const {return emitted_[ax];}
  uint32_t max_backlog() const {return max_backlog_;}

private:
  int32_t pending_[MAX_AXES] = {};
  uint32_t acc_[MAX_AXES] = {};
  uint32_t rate_[MAX_AXES] = {};
  int8_t dir_[MAX_AXES] = {};                         // 0 = unknown: the first load() always sets DIR
  int64_t emitted_[MAX_AXES] = {};
  uint16_t high_ = 0;
  uint32_t max_backlog_ = 0;
};

}  // namespace fw
