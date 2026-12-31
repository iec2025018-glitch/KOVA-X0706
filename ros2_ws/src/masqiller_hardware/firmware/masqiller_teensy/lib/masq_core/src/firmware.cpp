#include "firmware.h"
#include "fw_safety.h"

#include <math.h>
#include <string.h>

namespace fw
{
using namespace masq_link;
namespace
{
constexpr uint32_t PERSIST_MAGIC = 0x4D515331;   // "MQS1"
constexpr uint16_t PERSIST_VERSION = 1;
constexpr float TWO_PI = 6.28318530718f;
constexpr float RAD_PER_COUNT = TWO_PI / WHEEL_COUNTS_PER_REV;
constexpr uint32_t TICKS_PER_MS = STEP_TICK_HZ / 1000;
inline float clampf(float v, float lo, float hi) {return v < lo ? lo : (v > hi ? hi : v);}
inline bool due(uint32_t now, uint32_t t) {return static_cast<int32_t>(now - t) >= 0;}
constexpr uint32_t IMU_CS_ALL = 0x3Fu << srbit::IMU_CS0;
inline uint32_t dir_bit(int i) {return 1u << (srbit::DIR0 + i);}
inline uint32_t ina_bit(int k) {return 1u << (srbit::INA0 + 2 * k);}
inline uint32_t inb_bit(int k) {return 1u << (srbit::INA0 + 2 * k + 1);}
}  // namespace

Firmware::Firmware(Hal & hal)
: hal_(hal), core_(scfg_)
{
  scfg_.heartbeat_timeout_ms = HEARTBEAT_MS;
  apply_motor_safety(scfg_);
}

// ------------------------------------------------------------------------------------------------ outputs
void Firmware::outputs_safe()
{
  // direct GPIO only: never depends on the 74HC595 chain
  for (int k = 0; k < N_WHEEL; ++k) {hal_.pwm(k, 0.0f);}
  hal_.endiag_drive_low(true);
  hal_.stepper_enable(false);
  vnh_disabled_ = true;
  steppers_on_ = false;
}

void Firmware::sr_set(uint32_t mask, uint32_t bits)
{
  Crit c(hal_);
  const uint32_t s = (shadow_ & ~mask) | (bits & mask);
  if (s != shadow_) {shadow_ = s; hal_.shift_out(shadow_);}
}

void Firmware::xfer(uint8_t dev, uint8_t * buf, size_t n)
{
  const uint32_t cs = 1u << (srbit::IMU_CS0 + dev);
  sr_set(cs, 0);                 // CS low
  hal_.spi_transfer(buf, n);
  sr_set(cs, cs);                // CS high
}

void Firmware::delay_ms(uint32_t ms) {hal_.delay_us(ms * 1000u);}

// ------------------------------------------------------------------------------------------------ boot
void Firmware::begin()
{
  // 1. power-up: everything off through direct GPIO, 595 outputs still Hi-Z (/OE pulled up)
  hal_.shift_oe(false);
  outputs_safe();
  // 2. clock the all-safe pattern (DIR 0, INA = INB = 0 -> brake, every IMU CS high, LED off), latch, THEN /OE low
  shadow_ = IMU_CS_ALL;
  hal_.shift_out(shadow_);
  hal_.shift_oe(true);
  const uint32_t now = hal_.micros();
  for (int k = 0; k < N_WHEEL; ++k) {wheel_[k].ring.reset(now, hal_.enc_count(k) * WHEEL_ENC_SIGN[k]);}
  // 3. persisted calibration / positions
  PersistRec r;
  if (hal_.persist_load(&r, sizeof(r)) && r.magic == PERSIST_MAGIC && r.version == PERSIST_VERSION &&
    r.crc == crc32(reinterpret_cast<const uint8_t *>(&r), offsetof(PersistRec, crc)))
  {
    rec_ = r;
  } else {
    rec_ = PersistRec{};
    rec_.magic = PERSIST_MAGIC;
    rec_.version = PERSIST_VERSION;
  }
  build_axes();
  // 4. sensors
  for (uint8_t i = 0; i < N_IMU; ++i) {imu_[i].begin(*this, i, ACC_CONF, ACC_RANGE, GYR_BW, GYR_RANGE);}
  ina_.begin(hal_, INA226_ADDR, INA226_SHUNT_OHM, INA226_I_LSB);
  const uint32_t t = hal_.micros();
  last_ctl_us_ = t;
  next_imu_us_ = next_ina_us_ = next_enc_us_ = t;
  booted_ = true;
}

void Firmware::build_axes()
{
  for (int i = 0; i < N_STEPPER; ++i) {
    StepAxis & a = ax_[i];
    a = StepAxis{};
    if (i < 4) {
      const int32_t z = (rec_.zero_valid & (1u << i)) ? rec_.enc_zero[i] : 0;
      a.ctl = masq_enc::AxisController(masq_enc::steer_config(z, ENC_SIGN[i]), 0.0);
      a.has_enc = true;
    } else if (i < 8) {
      masq_enc::AxisConfig c = masq_enc::lift_config((rec_.zero_valid & (1u << i)) ? rec_.enc_zero[i] : 0, ENC_SIGN[i]);
      const bool saved = rec_.pos_valid & (1u << (i - 4));
      c.closed_loop = LIFT_HAS_ENCODER;
      a.ctl = masq_enc::AxisController(c, saved ? rec_.lift_m[i - 4] : 0.0);
      if (!LIFT_HAS_ENCODER) {a.ctl.set_counter_units(saved ? rec_.lift_m[i - 4] : 0.0);}
      a.has_enc = LIFT_HAS_ENCODER;
      a.need_seek = LIFT_HAS_ENCODER && !saved;
      a.may_move = !saved;      // a valid at-rest record must be invalidated before the first motion
    } else {
      masq_enc::AxisConfig c;
      c.counts_per_unit = WIDTH_USTEPS_PER_M;
      c.units_per_enc_rev = 1.0;
      c.min_pos = WIDTH_MIN_M;
      c.max_pos = WIDTH_MAX_M;
      c.max_vel = WIDTH_MAX_VEL;
      c.max_acc = WIDTH_MAX_ACC;
      c.closed_loop = false;
      a.ctl = masq_enc::AxisController(c, 0.0);
      const bool saved = rec_.pos_valid & (1u << 4);
      a.ctl.set_counter_units(saved ? rec_.width_m : 0.0);
      a.may_move = !saved;
      width_unref_ = !saved;
    }
    a.cpu = a.ctl.config().counts_per_unit;
    a.target = static_cast<double>(a.ctl.counter()) / a.cpu;
  }
}

void Firmware::flush_steps()
{
  for (int i = 0; i < N_STEPPER; ++i) {lost_[i] += sg_.pending(i); sg_.flush(i);}
}

// ------------------------------------------------------------------------------------------------ ISRs
void Firmware::isr_estop()
{
  if (hal_.estop_open()) {   // loop open: pressed or broken wire. Direct GPIO, microseconds.
    for (int k = 0; k < N_WHEEL; ++k) {hal_.pwm(k, 0.0f);}
    hal_.endiag_drive_low(true);
    hal_.stepper_enable(false);
    flush_steps();             // the step ISR has a lower priority: cannot interleave
    vnh_disabled_ = true;
    steppers_on_ = false;
    estop_event_ = true;
  }
}

void Firmware::isr_step()
{
  hal_.step_pins(sg_.tick());
}

void Firmware::isr_poll()
{
  const uint32_t t = hal_.micros();
  for (int k = 0; k < N_WHEEL; ++k) {wheel_[k].ring.poll(t, hal_.enc_count(k) * WHEEL_ENC_SIGN[k]);}
}

void Firmware::isr_control()
{
  if (!booted_) {return;}
  hal_.timing_probe(true);
  const uint32_t t0 = hal_.micros();
  const uint32_t dus = t0 - last_ctl_us_;
  last_ctl_us_ = t0;
  const float dt = clampf(dus * 1e-6f, 1e-4f, 0.05f);
  ms_frac_ += dus;                       // own ms clock (micros()/1000 would jump at the 71.6 min wrap)
  ms_ += ms_frac_ / 1000;
  ms_frac_ %= 1000;
  const uint32_t ms = ms_;

  // ---- battery ADC (independent of I2C)
  const float vb = hal_.vbat_pin_volts() * VBAT_DIVIDER;
  vbat_adc_ = vbat_adc_ <= 0 ? vb : vbat_adc_ + 0.05f * (vb - vbat_adc_);

  // ---- safety core (agent 104)
  masq::SafetyInputs in;
  {
    Crit c(hal_);
    in = sin_;
    sin_.host_frame = false;
    sin_.host_clear = false;
    in.estop_event = estop_event_;
    estop_event_ = false;
  }
  in.now_ms = ms;
  in.estop_open = hal_.estop_open();
  for (int k = 0; k < N_WHEEL; ++k) {
    in.diag_ok[k] = vnh_disabled_ ? true : hal_.endiag_high(k / 2);   // only meaningful while we release it
    in.current_a[k] = fabsf(wheel_[k].i_a);
  }
  in.vbat_v = vbat_adc_;
  if (ina_fresh_) {
    in.i_pack_a = fmaxf(ibat_, 0.0f);          // measured by the shunt (reads 0 = no compensation = early stop, safe)
  } else {
    in.i_pack_a = core_.config().base_load_a;
    for (int k = 0; k < N_WHEEL; ++k) {in.i_pack_a += fabsf(wheel_[k].duty * wheel_[k].i_a);}
  }
  if (in.host_clear && polarity_latched_ && in.cmd_abs_max <= core_.config().rearm_cmd_abs) {
    polarity_latched_ = false;                 // re-arm from zero only, like every other latched fault
  }
  const masq::SafetyOutputs & o = core_.step(in);
  host_run_ = have_cmd_ && (t0 - last_cmd_us_) <= core_.config().heartbeat_timeout_ms * 1000u &&
    in.host_enable && !in.host_sw_estop;

  // ---- stepper enable: off on E-stop / any latched fault (direct GPIO), on again only from a fresh ENABLE CMD
  const bool latched = o.latched != 0 || polarity_latched_;
  if (in.estop_open || (o.latched & masq::F_ESTOP_HW) || latched) {stepper_armed_ = false;}
  else if (host_run_) {stepper_armed_ = true;}
  const bool on = stepper_armed_ && !latched && !in.estop_open;
  if (!on) {
    Crit c(hal_);
    flush_steps();
  }
  int32_t lost[N_STEPPER];
  {
    Crit c(hal_);
    for (int i = 0; i < N_STEPPER; ++i) {lost[i] = lost_[i]; lost_[i] = 0;}
  }
  for (int i = 0; i < N_STEPPER; ++i) {
    // pulses dropped by a flush were already counted by the planner: take them back off the step counter.
    // (An axis moved by hand / by load while the drivers were off is corrected by the closed-loop encoder trim and
    // loss re-sync of masq_steer_enc; the open-loop width relies on this count.)
    StepAxis & a = ax_[i];
    if (lost[i] != 0) {a.ctl.set_counter_units(static_cast<double>(a.ctl.counter() - lost[i]) / a.cpu);}
  }
  if (on != steppers_on_) {
    hal_.stepper_enable(on);
    steppers_on_ = on;
  }

  wheels_tick(dt, t0);
  for (int i = 0; i < N_STEPPER; ++i) {stepper_tick(i, t0, host_run_);}
  update_fsm(ms);
  fill_snapshot(t0);

  const uint32_t used = hal_.micros() - t0;
  if (used > ctl_us_max_) {ctl_us_max_ = used;}
  if (used > 1000000u / CONTROL_HZ) {++overruns_;}
  hal_.timing_probe(false);
}

// ------------------------------------------------------------------------------------------------ wheels
void Firmware::wheels_tick(float dt, uint32_t now_us)
{
  (void)dt;
  const masq::SafetyOutputs & o = core_.out();
  EdgeSpeed snap[N_WHEEL];
  {
    Crit c(hal_);
    for (int k = 0; k < N_WHEEL; ++k) {snap[k].copy_from(wheel_[k].ring);}
  }
  const bool estop_open = hal_.estop_open();
  const bool disable = o.mode == masq::OutMode::DISABLE || estop_open;   // polarity fault BRAKES, never coasts
  // EN/DIAG: pull low (bridges off) on DISABLE; release otherwise (the chip pulls it low itself on a fault)
  if (disable && !vnh_disabled_) {
    for (int k = 0; k < N_WHEEL; ++k) {hal_.pwm(k, 0.0f);}
    hal_.endiag_drive_low(true);
    vnh_disabled_ = true;
  } else if (!disable && vnh_disabled_) {
    hal_.endiag_drive_low(false);
    vnh_disabled_ = false;
  }
  const bool fsm_ok = fsm_ == proto::READY || fsm_ == proto::DRIVING || fsm_ == proto::UNHOMED;
  // without a saved zero the steering angle is unknown: no velocity driving (bench DUTY mode still works)
  const bool steer_cal = (rec_.zero_valid & 0x0Fu) == 0x0Fu;
  const bool drive = o.mode == masq::OutMode::DRIVE && !disable && !polarity_latched_ && fsm_ok;
  uint32_t bits = 0;
  for (int k = 0; k < N_WHEEL; ++k) {
    Wheel & w = wheel_[k];
    w.cps = snap[k].speed_cps(now_us);
    w.w = w.cps * RAD_PER_COUNT;
    w.cs_a = hal_.cs_volts(k) / CS_V_PER_A;
    float duty = 0.0f;
    if (drive && steer_cal && w.mode == MODE_VELOCITY) {
      // speed_scale CAPS the target (LV / OT limit stage: last line of defence) instead of scaling it: the Jetson
      // supervisor's speed_scale is the planned limit and already slows the robot through swerve_driver, so a
      // multiplication here compounded both (0.5 x 0.5 = 0.25 x). 11 Dec 2026.
      const float cap = w.max_vel * o.speed_scale;
      const float tgt = clampf(w.target, -cap, cap);
      duty = w.pi.step(tgt, w.w, w.cs_a, vbat_adc_, true);
    } else if (drive && w.mode == proto::MODE_DUTY) {
      w.pi.step(0.0f, w.w, w.cs_a, vbat_adc_, false);
      duty = current_limit_duty(clampf(w.target, -1.0f, 1.0f) * (o.speed_scale > 0 ? 1.0f : 0.0f), w.w, vbat_adc_, 1.0f);
    } else {
      w.pi.step(0.0f, w.w, w.cs_a, vbat_adc_, false);
    }
    w.duty = duty;
    // Motor current (1 Jan 2027): CS mirrors the high side, which stays ON all PWM period (only the low side is
    // switched), so CS = motor current. The old CS / |duty| over-read it by 1/duty (1.4 A at duty 0.2 -> 7 A).
    // VNH5019 datasheet Fig. 11 + Pololu's library; CONFIRM with a multimeter on one motor (BRINGUP.md).
    w.i_a = fabsf(duty) > 0.05f ? copysignf(w.cs_a, duty) : w.cs_a;
    // wrong encoder polarity: the wheel runs against a large duty -> positive feedback -> latch, disable
    if (fabsf(duty) > POLARITY_DUTY && w.w * duty < 0 && fabsf(w.w) > POLARITY_RAD_S) {
      w.pol_ms += 1;
      if (w.pol_ms >= POLARITY_MS) {polarity_latched_ = true;}
    } else {
      w.pol_ms = 0;
    }
    if (duty > 0) {bits |= ina_bit(k);} else if (duty < 0) {bits |= inb_bit(k);}   // 0: INA = INB = 0
    // VNH5019: PWM gates the low-side switches. INA = INB = 0 with PWM LOW floats the outputs (coast); a real brake
    // to GND needs PWM HIGH. 11 Dec 2026: every safety "brake" used to coast (sim: 1.9 s / 29 cm vs 0.9 s / 10 cm
    // from 7.5 rad/s). Brake = the wheel is not actively driven (board BRAKE, or the wheel disarmed to MODE_STOP).
    w.brake = !(drive && ((w.mode == MODE_VELOCITY && steer_cal) || w.mode == proto::MODE_DUTY));
  }
  // direction bits first, then the PWM magnitude
  uint32_t mask = 0;
  for (int k = 0; k < N_WHEEL; ++k) {mask |= ina_bit(k) | inb_bit(k);}
  sr_set(mask, bits);
  for (int k = 0; k < N_WHEEL; ++k) {
    hal_.pwm(k, vnh_disabled_ ? 0.0f : (wheel_[k].brake ? 1.0f : fabsf(wheel_[k].duty)));
  }
}

// ------------------------------------------------------------------------------------------------ steppers
void Firmware::stepper_tick(int i, uint32_t now, bool run)
{
  StepAxis & a = ax_[i];
  const double cpu = a.cpu;
  auto load = [&](int32_t n, uint32_t ticks) {
      if (n == 0 || !steppers_on_) {return;}
      Crit c(hal_);
      if (sg_.load(i, n, ticks)) {
        const bool up = (sg_.dir(i) > 0) != STEP_DIR_INVERT[i];
        const uint32_t s = (shadow_ & ~dir_bit(i)) | (up ? dir_bit(i) : 0);
        if (s != shadow_) {shadow_ = s; hal_.shift_out(shadow_);}
      }
    };
  if (a.home_req) {
    if (a.need_seek) {
      if (steppers_on_ && run) {
        a.seeking = true; a.seek_failed = false; a.seek_t = 0; a.stall_t = 0; a.seek_frac = 0;
        a.seek_phase = 0; a.seek_samples = 0; a.seek_enc_acc = 0;
        a.seek_cmd = a.seek_cmd_win = 0; a.seek_enc_win = 0; a.seek_last_raw = -1;
        a.home_req = false;
      }
    } else {
      // an axis that is already referenced (absolute encoder / EEPROM) and healthy keeps its reference: HOME is
      // then a no-op, so a host homing sequence never sees HOMED drop and re-start itself
      const uint8_t f = a.ctl.flags();
      if (!(f & masq_enc::FLAG_HOMED) || (f & (masq_enc::FLAG_LOSS | masq_enc::FLAG_ENC_FAULT))) {a.ctl.request_rehome();}
      a.home_req = false;
    }
  }
  const bool fresh = i < 8 && enc_seq_[i] != a.seen_seq;
  if (a.seeking) {
    if (fresh) {a.seen_seq = enc_seq_[i];}
    lift_seek_tick(i, 1.0f / CONTROL_HZ, fresh, enc_raw_[i], enc_valid_[i]);
    if (a.seeking) {
      const int32_t n = static_cast<int32_t>(a.seek_frac);
      a.seek_frac -= static_cast<float>(n);
      if (steppers_on_ && run) {load(n, TICKS_PER_MS); a.seek_cmd += n; a.seek_cmd_win += n;}
    }
    return;
  }
  if (a.need_seek) {return;}               // unhomed lift without a saved position: no motion until HOME
  double dt;
  uint16_t raw = 0;
  bool valid = false;
  if (a.has_enc) {
    const bool stale = static_cast<uint32_t>(now - a.last_us) >= STEPPER_STALE_US;
    if (!fresh && !stale) {return;}
    dt = static_cast<double>(now - a.last_us) * 1e-6;
    if (dt < 0.0005) {dt = 0.0005;}
    if (dt > 0.05) {dt = 0.05;}
    raw = enc_raw_[i];
    valid = fresh && enc_valid_[i];
    a.seen_seq = enc_seq_[i];
  } else {
    dt = 1.0 / CONTROL_HZ;
  }
  a.last_us = now;
  const auto & c = a.ctl.config();
  const double here = static_cast<double>(a.ctl.counter()) / cpu;
  const bool uncal = i < 4 && !(rec_.zero_valid & (1u << i));   // uncalibrated steering never takes a target
  const bool allow = run && steppers_on_ && a.may_move && !a.hold && !uncal;
  const double tgt = allow ? a.target : here;
  a.limit_flags = 0;
  if (!a.hold && a.target <= c.min_pos) {a.limit_flags |= AX_LIMIT_LOW;}
  if (!a.hold && a.target >= c.max_pos) {a.limit_flags |= AX_LIMIT_HIGH;}
  const int32_t n = a.ctl.update(dt, tgt, raw, valid);
  load(n, static_cast<uint32_t>(dt * STEP_TICK_HZ + 0.5));
}

void Firmware::lift_seek_tick(int i, float dt, bool fresh, uint16_t raw, bool valid)
{
  StepAxis & a = ax_[i];
  if (!(steppers_on_ && host_run_)) {return;}           // paused (watchdog / disabled): resumes with the CMD stream
  a.seek_t += dt;
  const float dir = a.seek_phase == 0 ? -1.0f : 1.0f;
  a.seek_frac += static_cast<float>(dir * LIFT_SEEK_M_S * a.cpu * dt);
  if (fresh && valid) {
    if (a.seek_last_raw >= 0) {
      const int32_t d = masq_enc::wrap_counts(raw - a.seek_last_raw);
      a.seek_enc_win += d;
      a.seek_enc_acc += d;
    }
    a.seek_last_raw = raw;
    ++a.seek_samples;
  }
  const double ust_per_enc = a.cpu * a.ctl.config().units_per_enc_rev / masq_enc::ENC_COUNTS;
  auto fail = [&]() {sg_.flush(i); a.seeking = false; a.seek_failed = true;};
  if (a.seek_t > LIFT_SEEK_TIMEOUT_S) {fail(); return;}
  a.stall_t += dt;
  if (a.seek_phase == 0) {
    if (a.stall_t * 1000.0f < LIFT_STALL_MS) {return;}
    // a dead encoder must not look like a stall
    if (a.seek_samples < LIFT_SEEK_MIN_SAMPLES) {fail(); return;}
    const double expected = fabs(static_cast<double>(a.seek_cmd_win));
    const double moved = fabs(static_cast<double>(a.seek_enc_win)) * ust_per_enc;
    if (expected > 0 && moved < LIFT_STALL_FRAC * expected) {
      sg_.flush(i);
      a.seek_bottom_raw = a.seek_last_raw;
      a.seek_phase = 1;
      a.seek_cmd_win = 0;
      a.seek_enc_acc = 0;
      a.seek_frac = 0;
      a.seek_samples = 0;
    } else {
      a.seek_cmd_win = 0;
      a.seek_samples = 0;
    }
    a.stall_t = 0;
    a.seek_enc_win = 0;
    return;
  }
  // phase 1: the motor must move the carriage UP, else the "stall" was a dead motor, blown fuse or jam
  if (static_cast<double>(a.seek_cmd_win) < LIFT_SEEK_BACKOFF_M * a.cpu) {return;}
  const double up = static_cast<double>(a.seek_enc_acc) * ENC_SIGN[i];
  if (a.seek_samples < LIFT_SEEK_MIN_SAMPLES || up * ust_per_enc < 0.5 * static_cast<double>(a.seek_cmd_win)) {
    fail();
    return;
  }
  const bool calibrated = rec_.zero_valid & (1u << i);
  if (calibrated && abs(masq_enc::wrap_counts(a.seek_bottom_raw - rec_.enc_zero[i])) > LIFT_ZERO_TOL_COUNTS) {
    fail();                                             // stalled somewhere that is not the calibrated bottom
    return;
  }
  sg_.flush(i);
  // not calibrated: the bottom is used for this power cycle only (never saved; CALIB stores it)
  const int32_t z = calibrated ? rec_.enc_zero[i] : a.seek_bottom_raw;
  const double here_m = up * a.ctl.config().units_per_enc_rev / masq_enc::ENC_COUNTS;
  a.ctl = masq_enc::AxisController(masq_enc::lift_config(z, ENC_SIGN[i]), here_m);
  a.need_seek = false;
  a.seeking = false;
  a.hold = true;
  a.may_move = true;
}

// ------------------------------------------------------------------------------------------------ FSM
void Firmware::update_fsm(uint32_t now_ms)
{
  (void)now_ms;
  const masq::SafetyOutputs & o = core_.out();
  uint32_t sys = 0;
  bool homing = false, unhomed = false, moving = false;
  for (int i = 0; i < N_STEPPER; ++i) {
    const StepAxis & a = ax_[i];
    const uint8_t f = a.ctl.flags();
    if (a.seeking || (f & masq_enc::FLAG_HOMING) || a.home_req) {homing = true;}
    if (!(f & masq_enc::FLAG_HOMED) || a.need_seek) {unhomed = true;}
    if (f & masq_enc::FLAG_ENC_FAULT) {sys |= proto::SF_ENC;}
    if (f & masq_enc::FLAG_LOSS) {sys |= proto::SF_STEP_LOSS;}
    if (a.seek_failed) {sys |= proto::SF_HOMING;}
    if (a.ctl.velocity() != 0.0 || sg_.pending(i) != 0) {moving = true;}
    if (i < 8 && a.has_enc && !(rec_.zero_valid & (1u << i))) {sys |= proto::SF_UNCALIBRATED;}
  }
  if (width_unref_) {sys |= proto::SF_NO_SAVED_POS;}
  for (int k = 0; k < N_WHEEL; ++k) {
    if (wheel_[k].duty != 0.0f || fabsf(wheel_[k].w) > 0.2f) {moving = true;}
  }
  for (uint8_t i = 0; i < N_IMU; ++i) {if (!imu_[i].ok()) {sys |= proto::SF_IMU0 << i;}}
  if (!ina_.ok() || ina_fail_ > 10) {sys |= proto::SF_INA226;}
  if (overruns_) {sys |= proto::SF_OVERRUN;}
  if (polarity_latched_) {sys |= proto::SF_POLARITY;}
  faults_ = o.faults | sys;

  uint8_t s;
  if (!booted_) {s = proto::BOOT;}
  else if ((o.latched & masq::F_ESTOP_HW) || hal_.estop_open()) {s = proto::ESTOP;}
  else if (o.latched || polarity_latched_ || (sys & proto::SF_HOMING)) {s = proto::FAULT;}
  else if (homing) {s = proto::HOMING;}
  else if (unhomed) {s = proto::UNHOMED;}
  else if (moving && o.mode == masq::OutMode::DRIVE) {s = proto::DRIVING;}
  else {s = proto::READY;}
  if (s != fsm_) {fsm_ = s; ++fsm_transitions_;}
  // status LED on the 595: on = READY / DRIVING, off otherwise
  const uint32_t led = 1u << srbit::LED;
  sr_set(led, (s == proto::READY || s == proto::DRIVING) ? led : 0);
}

void Firmware::fill_snapshot(uint32_t now_us)
{
  using namespace masq;
  const SafetyOutputs & o = core_.out();
  Snap s;
  uint8_t st = 0;
  // HW_ESTOP = the loop is open NOW (pressed / broken wire). After release the latch is reported by LATCHED (+ fault
  // ESTOP_HW, fsm ESTOP) only: the safety supervisor accepts /safety/reset once the loop reads closed.
  if (hal_.estop_open()) {st |= ST_HW_ESTOP;}
  if (o.faults & (F_HEARTBEAT | F_DISABLED | F_ESTOP_SW | F_NO_HOST_YET)) {st |= ST_WATCHDOG;}
  if (o.faults & F_LV_STOP) {st |= ST_UNDERVOLT;}
  if ((o.faults & F_DIAG) || polarity_latched_) {st |= ST_FAULT;}
  if (o.latched || polarity_latched_) {st |= ST_LATCHED;}
  if (o.faults & F_OVERCURRENT) {st |= ST_OVERCURRENT;}
  if (o.faults & (F_OT_MOTOR | F_OT_DRIVER | F_OT_LIMIT)) {st |= ST_OVERTEMP;}
  if (o.faults & (F_LV_WARN | F_LV_LIMIT)) {st |= ST_LOWBATT;}
  s.head.t_us = now_us;
  s.head.status = st;
  s.head.fsm = fsm_;
  s.head.faults = faults_;
  const float v = ina_fresh_ ? vbat_ina_ : vbat_adc_;
  s.head.vbat_mv = static_cast<uint16_t>(clampf(v * 1000.0f, 0.0f, 65535.0f));
  s.head.ibat_10ma = static_cast<int16_t>(clampf(ibat_ * 100.0f, -32767.0f, 32767.0f));
  for (int k = 0; k < N_WHEEL; ++k) {
    const Wheel & w = wheel_[k];
    AxisState & a = s.ax[k];
    a.axis = static_cast<uint8_t>(AX_WHEEL0 + k);
    a.flags = static_cast<uint8_t>(AX_HOMED | o.ch_flags[k] | (polarity_latched_ ? AX_FAULT : 0));
    a.pos = static_cast<float>(w.ring.last_count());
    a.vel = w.cps;
    a.effort = 1000.0f * w.i_a;          // mA, signed with the drive
  }
  for (int i = 0; i < N_STEPPER; ++i) {
    const StepAxis & x = ax_[i];
    AxisState & a = s.ax[AX_STEER0 + i];
    const uint8_t f = x.ctl.flags();
    a.axis = static_cast<uint8_t>(AX_STEER0 + i);
    uint8_t af = 0;
    if ((f & masq_enc::FLAG_HOMED) && !x.need_seek) {af |= AX_HOMED;}
    if ((f & masq_enc::FLAG_HOMING) || x.seeking) {af |= AX_HOMING;}
    if (f & masq_enc::FLAG_LOSS) {af |= AX_STALL;}
    if ((f & masq_enc::FLAG_ENC_FAULT) || x.seek_failed) {af |= AX_FAULT;}
    a.flags = static_cast<uint8_t>(af | x.limit_flags);
    a.pos = static_cast<float>(x.ctl.position() * x.cpu);
    if (x.seeking || x.need_seek) {a.pos = static_cast<float>(x.ctl.counter() + sg_.emitted(i));}
    a.vel = static_cast<float>(x.ctl.velocity() * x.cpu);
    a.effort = 0.0f;
  }
  Crit c(hal_);
  snap_ = s;
}

// ------------------------------------------------------------------------------------------------ main loop
void Firmware::loop()
{
  uint8_t buf[256];
  size_t n;
  while ((n = hal_.serial_read(buf, sizeof(buf))) > 0) {
    for (size_t i = 0; i < n; ++i) {
      if (parser_.push(buf[i])) {handle_frame();}
    }
  }
  const uint32_t now = hal_.micros();
  // AS5600: one mux channel per slot (agent 106's As5600Bus::poll_next on the Teensy)
  if (booted_ && due(now, next_enc_us_)) {
    next_enc_us_ += ENC_POLL_US;
    if (!due(next_enc_us_, now - 4 * ENC_POLL_US)) {next_enc_us_ = now + ENC_POLL_US;}   // no burst after a stall
    const uint8_t ch = hal_.enc_poll_next();
    const masq_enc::EncReading r = hal_.enc_reading(ch);
    if (ch < 8) {
      Crit c(hal_);
      enc_raw_[ch] = r.raw;
      enc_valid_[ch] = r.valid;
      ++enc_seq_[ch];
    }
    ++enc_reads_;
  }
  imu_tick(hal_.micros());
  if (booted_ && due(hal_.micros(), next_ina_us_)) {
    next_ina_us_ = hal_.micros() + INA226_PERIOD_US;
    if (!ina_.ok()) {
      if (++ina_retry_ % 100 == 0) {ina_.begin(hal_, INA226_ADDR, INA226_SHUNT_OHM, INA226_I_LSB);}
      ina_fresh_ = false;
    } else if (ina_.read(hal_)) {
      vbat_ina_ = ina_.volts();
      ibat_ = ina_.amps();
      ina_fresh_ = true;
      ina_fail_ = 0;
    } else {
      ina_fresh_ = ++ina_fail_ < 10;
    }
  }
  persist_tick(hal_.micros());
}

void Firmware::imu_tick(uint32_t now)
{
  if (!booted_ || !due(now, next_imu_us_)) {return;}
  next_imu_us_ += 1000000u / IMU_HZ;
  if (due(now, next_imu_us_)) {next_imu_us_ = now + 1000000u / IMU_HZ;}   // fell behind: no burst
  uint8_t packed[N_IMU * proto::IMU_SAMPLE_BYTES];
  uint8_t n = 0;
  for (uint8_t i = 0; i < N_IMU; ++i) {
    if (!imu_[i].ok()) {continue;}
    ImuSample s;
    const uint32_t t = hal_.micros();
    imu_[i].read(*this, s);
    proto::pack_imu_sample(t, i, s.flags, s.acc, s.gyr, packed + n * proto::IMU_SAMPLE_BYTES);
    ++n;
  }
  // a sensor that failed at boot (or later): re-initialise every 5 s while the robot is not driving
  if (due(now, imu_retry_us_) && fsm_ != proto::DRIVING) {
    imu_retry_us_ = now + 5000000u;
    for (uint8_t i = 0; i < N_IMU; ++i) {
      if (!imu_[i].ok()) {imu_[i].begin(*this, i, ACC_CONF, ACC_RANGE, GYR_BW, GYR_RANGE);}
    }
  }
  if (n == 0) {return;}
  const size_t len = proto::encode_imu(packed, n, tx_);
  if (len && hal_.serial_room() >= len) {hal_.serial_write(tx_, len); ++imu_frames_;}
}

// ------------------------------------------------------------------------------------------------ link
void Firmware::handle_frame()
{
  const uint8_t type = parser_.type(), seq = parser_.seq();
  const uint8_t * p = parser_.payload();
  const size_t len = parser_.len();
  ++rx_frames_;
  auto ack = [&](uint8_t t, uint8_t code) {
      const size_t m = encode_ack(seq, t, code, tx_);
      hal_.serial_write(tx_, m);
    };
  switch (type) {
    case CMD:
      on_cmd(p, len, seq);
      break;
    case HOME: {
        uint16_t mask = 0;
        if (!decode_home(p, len, mask)) {ack(HOME, ACK_BAD_LENGTH); break;}
        {
          Crit c(hal_);
          for (int i = 0; i < 8; ++i) {
            if (mask & (1u << (AX_STEER0 + i))) {ax_[i].home_req = true;}
          }
        }
        ack(HOME, ACK_OK);
        break;
      }
    case CONFIG: {
        uint16_t wd = 0;
        uint8_t m = 0;
        AxisCfg ac[MAX_AXES];
        if (!decode_config(p, len, wd, ac, m)) {ack(CONFIG, ACK_BAD_LENGTH); break;}
        uint32_t hb = wd > 0 && wd < HEARTBEAT_MS ? wd : HEARTBEAT_MS;   // the host can only tighten it
        if (hb < 20) {hb = 20;}
        {
        Crit c(hal_);
        core_.set_heartbeat_timeout(hb);
        for (uint8_t i = 0; i < m; ++i) {
          if (ac[i].axis < N_WHEEL) {
            Wheel & w = wheel_[ac[i].axis];
            w.max_vel = clampf(ac[i].max_vel * RAD_PER_COUNT, 0.0f, WHEEL_MAX_RAD_S);
            w.pi.set_slew(clampf(ac[i].max_acc * RAD_PER_COUNT, 1.0f, WHEEL_MAX_ACC));
          }
          // stepper speed / acceleration limits are the masq_steer_enc presets (= hardware.yaml)
        }
        }
        ack(CONFIG, ACK_OK);
        break;
      }
    case PING: {
        const size_t m = proto::encode_pong2(seq, N_AXES, hal_.micros(), tx_);
        hal_.serial_write(tx_, m);
        break;
      }
    case proto::CALIB: {
        uint16_t mask = 0;
        if (!proto::decode_calib(p, len, mask)) {ack(proto::CALIB, ACK_BAD_LENGTH); break;}
        uint8_t code = ACK_OK;
        {
          Crit c(hal_);
          for (int i = 0; i < 8; ++i) {
            if (!(mask & (1u << (AX_STEER0 + i)))) {continue;}
            if (!enc_valid_[i]) {code = ACK_BAD_AXIS; continue;}
            rec_.enc_zero[i] = static_cast<int16_t>(enc_raw_[i]);
            rec_.zero_valid |= static_cast<uint16_t>(1u << i);
            StepAxis & a = ax_[i];
            if (i < 4) {
              a.ctl = masq_enc::AxisController(masq_enc::steer_config(enc_raw_[i], ENC_SIGN[i]), 0.0);
            } else {
              a.ctl = masq_enc::AxisController(masq_enc::lift_config(enc_raw_[i], ENC_SIGN[i]), 0.0);
              a.need_seek = false;
              a.seeking = false;
              rec_.pos_valid &= static_cast<uint8_t>(~(1u << (i - 4)));   // the saved height used the old zero
              a.may_move = true;
            }
            a.hold = true;
          }
        }
        persist_save();                        // now, not rate limited: a power cut must not keep the old height
        ack(proto::CALIB, code);
        break;
      }
    default:
      break;
  }
}

void Firmware::on_cmd(const uint8_t * p, size_t len, uint8_t seq)
{
  uint8_t flags = 0, n = 0;
  AxisCmd cmds[MAX_AXES];
  if (!decode_cmd(p, len, flags, cmds, n)) {
    hal_.serial_write(tx_, encode_ack(seq, CMD, ACK_BAD_LENGTH, tx_));
    return;
  }
  float cmd_max = 0.0f;
  {
    Crit c(hal_);
    for (uint8_t i = 0; i < n; ++i) {
      const uint8_t id = cmds[i].axis;
      if (id < N_WHEEL) {
        Wheel & w = wheel_[id];
        w.mode = cmds[i].mode;
        if (w.mode == MODE_VELOCITY) {
          w.target = cmds[i].value * RAD_PER_COUNT;
          cmd_max = fmaxf(cmd_max, fabsf(cmds[i].value));
        } else if (w.mode == proto::MODE_DUTY) {
          w.target = clampf(cmds[i].value, -1.0f, 1.0f);
          cmd_max = fmaxf(cmd_max, fabsf(w.target) * 1000.0f);
        } else {
          w.target = 0.0f;
        }
      } else if (id >= AX_STEER0 && id < AX_STEER0 + N_STEPPER) {
        StepAxis & a = ax_[id - AX_STEER0];
        if (cmds[i].mode == MODE_POSITION && isfinite(cmds[i].value)) {
          a.target = cmds[i].value / a.cpu;
          a.hold = false;
        } else {
          a.hold = true;
        }
      }
    }
    sin_.host_frame = true;
    sin_.host_enable = flags & CMD_ENABLE;
    sin_.host_sw_estop = flags & CMD_SW_ESTOP;
    sin_.host_clear = sin_.host_clear || (flags & CMD_CLEAR_FAULTS);
    sin_.cmd_abs_max = cmd_max;
    last_cmd_us_ = hal_.micros();
    have_cmd_ = true;
  }
  send_state2(seq);
}

void Firmware::send_state2(uint8_t seq)
{
  Snap s;
  {
    Crit c(hal_);
    s = snap_;
  }
  const size_t m = proto::encode_state2(seq, s.head, s.ax, N_AXES, tx_);
  hal_.serial_write(tx_, m);
}

// ------------------------------------------------------------------------------------------------ persistence
uint32_t Firmware::crc32(const uint8_t * d, size_t n)
{
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));}
  }
  return ~c;
}

void Firmware::persist_save()
{
  rec_.crc = crc32(reinterpret_cast<const uint8_t *>(&rec_), offsetof(PersistRec, crc));
  hal_.persist_store(&rec_, sizeof(rec_));
  last_save_us_ = hal_.micros();
  save_pending_ = false;
}

void Firmware::persist_tick(uint32_t now)
{
  if (!booted_) {return;}
  // 1. before a lift / width moves away from a position recorded as "valid at rest": invalidate that record
  //    (a power cut during the motion must not restore a stale turn count). Motion waits for this write.
  bool invalidate = false;
  for (int i = 4; i < N_STEPPER; ++i) {
    StepAxis & a = ax_[i];
    const uint8_t bit = static_cast<uint8_t>(1u << (i - 4));
    if (a.may_move || a.hold || !steppers_on_ || !host_run_) {continue;}
    const double here = static_cast<double>(a.ctl.counter()) / a.cpu;
    if (fabs(a.target - here) * a.cpu > 2.0) {
      rec_.pos_valid &= static_cast<uint8_t>(~bit);
      invalidate = true;
    }
  }
  if (invalidate) {
    persist_save();
    Crit c(hal_);
    for (int i = 4; i < N_STEPPER; ++i) {
      if (!(rec_.pos_valid & (1u << (i - 4)))) {ax_[i].may_move = true;}
    }
  }
  // 2. at rest for 1 s (this axis homed and still, the whole robot still): record the position as valid
  bool robot_still = true;
  for (int k = 0; k < N_WHEEL; ++k) {if (wheel_[k].duty != 0.0f || fabsf(wheel_[k].w) > 0.2f) {robot_still = false;}}
  for (int i = 0; i < N_STEPPER; ++i) {if (ax_[i].ctl.velocity() != 0.0 || sg_.pending(i) != 0) {robot_still = false;}}
  for (int i = 4; i < N_STEPPER; ++i) {
    StepAxis & a = ax_[i];
    const uint8_t bit = static_cast<uint8_t>(1u << (i - 4));
    const bool homed = (a.ctl.flags() & masq_enc::FLAG_HOMED) && !a.need_seek && !a.seeking;
    const bool uncal_lift = i < 8 && a.has_enc && !(rec_.zero_valid & (1u << i));   // nothing worth restoring
    if (!homed || uncal_lift || !robot_still || (rec_.pos_valid & bit)) {a.still_us = now; continue;}
    if (now - a.still_us < 1000000u) {continue;}
    const float pos = static_cast<float>(static_cast<double>(a.ctl.counter()) / a.cpu);
    if (i < 8) {rec_.lift_m[i - 4] = pos;} else {rec_.width_m = pos;}
    rec_.pos_valid |= bit;
    a.may_move = false;
    save_pending_ = true;
  }
  // at most one write per 2 s (EEPROM wear; a flash erase can stall the ISRs for a few ms)
  if (save_pending_ && now - last_save_us_ >= 2000000u) {persist_save();}
}

}  // namespace fw
