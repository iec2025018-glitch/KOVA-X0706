// Per-drive-motor safety settings (31 Dec 2026, change_reasons "555 protections"). Selected by MOTOR_VARIANT:
// 0..3 (JGB37-520) keep the safety-core defaults unchanged; 4 (GM37-555PM 1:19) gets the values below.
// Datasheet (TT Motor GM37-555PM): rated 1.4 A, stall 8.5 A at 12 V. UNTESTED ON HARDWARE, thermal numbers assumed.
#pragma once
#include "safety_core.h"

namespace fw
{
inline void apply_motor_safety(masq::SafetyConfig & c)
{
#if defined(MOTOR_VARIANT) && MOTOR_VARIANT == 4
  // same numbers as masqiller_safety safety_core.MOTOR_PROFILES['gm37_555'] (all assumed, need a bench test)
  c.i_cont_a = 3.5f;    // above a 25 deg hold at 16.31 kg (3.19 A); a stall detector, not a winding-heat limit
  c.i2t_max = 30.0f;    // A^2 s: a stall held at the 6.5 A limit trips in ~1 s
  c.i_peak_a = 7.0f;    // above the 6.5 A limiter, below the 8.5 A stall
  c.i_peak_ms = 20;
  c.motor.r25_ohm = 1.41f;
#else
  (void)c;
#endif
}
}  // namespace fw
