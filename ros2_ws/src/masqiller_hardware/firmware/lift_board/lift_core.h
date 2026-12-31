// Hardware-independent control of one DC lift leg (25GA-370 + Hall encoder + T8x2 screw + NC bottom switch).
// NOT TESTED ON HARDWARE. Gains, counts_per_mm and duties are placeholders until the one-leg bench test.
#pragma once
#include <math.h>
#include <stdint.h>

namespace lift
{
struct Config
{
  float counts_per_mm = 200.0f;   // PLACEHOLDER: encoder CPR x gear ratio x 4 / 2 mm lead. Measure it.
  float travel_mm = 80.0f;
  float kp = 0.8f, ki = 0.5f;     // duty per mm, duty per mm*s. PLACEHOLDER
  float max_duty = 0.9f, home_duty = 0.4f;
  float deadband_mm = 0.2f;
  float release_mm = 3.0f;        // switch must open within this much travel when leaving the bottom
  float stall_min_duty = 0.3f, stall_mm = 0.3f, stall_s = 0.3f;
  float home_timeout_s = 30.0f;
  float debounce_s = 0.01f;        // the switch must read open this long to count
  float switch_zone_mm = 5.0f;     // open this far above zero while lowering = broken wire / glitch -> fault
};

enum class State : uint8_t { UNHOMED, RELEASING, HOMING, READY, FAULT };
enum class Fault : uint8_t { NONE, STALL, SWITCH_STUCK, HOME_TIMEOUT, SWITCH_EARLY };

class Leg
{
public:
  explicit Leg(const Config & c = Config()) : c_(c) {}
  State state() const {return st_;}
  Fault fault() const {return fault_;}
  float mm() const {return mm_;}
  float target() const {return tgt_;}

  // NC switch to GND with pull-up: switch_open = pin HIGH = pressed OR broken wire.
  void home(bool switch_open)
  {
    if (st_ == State::FAULT) {return;}
    st_ = switch_open ? State::RELEASING : State::HOMING;
    t_ = 0; restart_stall(); start_mm_ = mm_;
  }
  void set_target(float mm) {tgt_ = mm < 0 ? 0 : (mm > c_.travel_mm ? c_.travel_mm : mm);}
  void clear() {if (st_ == State::FAULT) {st_ = State::UNHOMED; fault_ = Fault::NONE;}}

  // enable = E-stop loop closed AND host heartbeat fresh. Returns duty -1..1 (+ = raise).
  float step(float dt, long counts, bool switch_open, bool enable)
  {
    if (!seen_) {seen_ = true; last_counts_ = counts;}     // whatever the counter starts at is not travel
    const long d = counts - last_counts_;
    last_counts_ = counts;
    mm_ += d / c_.counts_per_mm;
    if (!enable) {i_ = 0; restart_stall(); return 0.0f;}   // T8x2 screw holds position without power
    open_s_ = switch_open ? open_s_ + dt : 0.0f;
    const bool pressed = open_s_ >= c_.debounce_s;     // debounced "at the bottom"
    float u = 0.0f;
    switch (st_) {
      case State::RELEASING:
        u = c_.home_duty;
        if (!switch_open) {st_ = State::HOMING; t_ = 0; restart_stall();} else if (mm_ - start_mm_ > c_.release_mm) {
          return fail(Fault::SWITCH_STUCK);          // still open after moving up: broken wire or jammed switch
        }
        break;
      case State::HOMING:
        t_ += dt;
        if (pressed) {mm_ = 0; tgt_ = 0; i_ = 0; st_ = State::READY; return 0.0f;}
        if (switch_open) {return 0.0f;}             // wait out the debounce without pushing
        if (t_ > c_.home_timeout_s) {return fail(Fault::HOME_TIMEOUT);}
        u = -c_.home_duty;
        break;
      case State::READY: {
          const float e = tgt_ - mm_;
          if (fabsf(e) <= c_.deadband_mm) {i_ = 0; break;}
          const float p = c_.kp * e + i_;
          if (fabsf(p) < c_.max_duty || p * e < 0) {i_ += c_.ki * e * dt;}   // anti-windup
          u = clamp(c_.kp * e + i_);
          if (switch_open && u < 0) {                                        // never drive into the bottom stop
            if (pressed) {
              if (mm_ > c_.switch_zone_mm) {return fail(Fault::SWITCH_EARLY);}
              mm_ = 0;
            }
            i_ = 0; u = 0;
          }
          break;
        }
      default: return 0.0f;
    }
    if (fabsf(u) >= c_.stall_min_duty) {
      ts_ += dt;
      if (ts_ >= c_.stall_s) {
        // signed progress in the commanded direction: also catches swapped encoder or motor wires
        if ((mm_ - stall_ref_) * (u > 0 ? 1.0f : -1.0f) < c_.stall_mm) {return fail(Fault::STALL);}
        restart_stall();
      }
    } else {restart_stall();}
    return u;
  }

private:
  float clamp(float u) const {return u > c_.max_duty ? c_.max_duty : (u < -c_.max_duty ? -c_.max_duty : u);}
  void restart_stall() {ts_ = 0; stall_ref_ = mm_;}
  float fail(Fault f) {st_ = State::FAULT; fault_ = f; i_ = 0; return 0.0f;}
  Config c_;
  State st_ = State::UNHOMED;
  Fault fault_ = Fault::NONE;
  long last_counts_ = 0;
  bool seen_ = false;
  float mm_ = 0, tgt_ = 0, i_ = 0, t_ = 0, ts_ = 0, stall_ref_ = 0, start_mm_ = 0, open_s_ = 0;
};
}  // namespace lift
