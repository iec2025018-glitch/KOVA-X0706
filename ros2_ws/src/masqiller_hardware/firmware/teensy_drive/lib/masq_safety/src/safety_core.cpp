// masqiller drive-board safety core, see safety_core.h.
#include "safety_core.h"

namespace masq
{

namespace
{
inline float maxf(float a, float b) {return a > b ? a : b;}
inline float minf(float a, float b) {return a < b ? a : b;}
inline float absf(float a) {return a < 0 ? -a : a;}
constexpr uint8_t AX_FAULT = 0x10, AX_OVERCURRENT = 0x40, AX_OVERTEMP = 0x80;   // protocol.hpp AxisFlags
}  // namespace

// ------------------------------------------------------------------ battery
uint8_t BatteryMonitor::step(float dt, float v_pack, float i_pack)
{
  const SafetyConfig & c = *c_;
  const float ns = c.cells > 0 ? static_cast<float>(c.cells) : 1.0f;
  const float v_oc = v_pack + i_pack * c.r_pack_ohm;            // sag-compensated: what the pack would read at rest
  if (!init_) {v_oc_f_ = v_oc; i_f_ = i_pack; init_ = true;}
  const float a = dt / (c.v_filter_tau_s + dt);
  v_oc_f_ += a * (v_oc - v_oc_f_);
  i_f_ += a * (i_pack - i_f_);
  // loaded voltage at the AVERAGE load: a short acceleration spike (high i, low v) moves neither filter much
  v_eff_ = (v_oc_f_ - i_f_ * c.r_pack_ohm) / ns;

  // instantaneous floor (a pack so weak that it collapses under load)
  t_floor_ = (v_pack / ns < c.v_floor_cell) ? t_floor_ + dt : 0.0f;
  if (t_floor_ >= c.v_floor_s) {floor_trip_ = true;}

  const float th[4] = {0.0f, c.v_warn, c.v_limit, c.v_stop};
  uint8_t up = 0;
  for (uint8_t k = 1; k <= 3; ++k) {
    if (v_eff_ < th[k]) {up = k;}
  }
  uint8_t keep = stage_;
  while (keep > 0 && keep < 3 && v_eff_ >= th[keep] + c.v_hyst) {--keep;}   // stop (3) only via clear()
  const uint8_t cand = floor_trip_ ? 3 : (up > keep ? up : keep);
  if (cand == stage_) {
    pending_ = stage_;
    t_pending_ = 0.0f;
  } else {
    if (cand == pending_) {t_pending_ += dt;} else {pending_ = cand; t_pending_ = dt;}
    if (t_pending_ >= c.v_confirm_s || floor_trip_) {stage_ = cand; t_pending_ = 0.0f;}
  }
  return stage_;
}

bool BatteryMonitor::clear()
{
  if (stage_ < 3) {return true;}
  const SafetyConfig & c = *c_;
  if (v_eff_ < c.v_stop + c.v_hyst) {return false;}
  floor_trip_ = false;
  t_floor_ = 0.0f;
  // back to the stage the hysteresis band puts it in (coming from above: LIMIT until v_limit + hyst)
  stage_ = v_eff_ < c.v_limit + c.v_hyst ? 2 : v_eff_ < c.v_warn + c.v_hyst ? 1 : 0;
  pending_ = stage_;
  t_pending_ = 0.0f;
  return true;
}

// ------------------------------------------------------------------ over-current
bool I2tMonitor::step(float dt, float i_abs)
{
  const SafetyConfig & c = *c_;
  e_ = maxf(0.0f, e_ + (i_abs * i_abs - c.i_cont_a * c.i_cont_a) * dt);
  t_peak_ = i_abs > c.i_peak_a ? t_peak_ + dt : 0.0f;
  if (e_ > c.i2t_max || t_peak_ * 1000.0f >= static_cast<float>(c.i_peak_ms)) {trip_ = true;}
  return trip_;
}

bool I2tMonitor::clear()
{
  if (trip_ && e_ <= c_->i2t_rearm_frac * c_->i2t_max) {trip_ = false; t_peak_ = 0.0f;}
  return !trip_;
}

// ------------------------------------------------------------------ thermal
float ThermalModel::step(float dt, float i_abs)
{
  const ThermalParams & p = *p_;
  const float r = p.r25_ohm * (1.0f + p.tempco * (t_ - 25.0f));
  const float pw = i_abs * i_abs * r;
  t_ += dt * (pw - (t_ - ta_) / p.rth_k_per_w) / p.cth_j_per_k;
  return t_;
}

// ------------------------------------------------------------------ core
SafetyCore::SafetyCore(const SafetyConfig & c)
: c_(c)
{
  bat_.configure(c_);
  for (int k = 0; k < N_CH; ++k) {
    i2t_[k].configure(c_);
    motor_t_[k].configure(c_.motor, c_.ambient_c);
    driver_t_[k].configure(c_.driver, c_.ambient_c);
  }
}

const SafetyOutputs & SafetyCore::step(const SafetyInputs & in)
{
  float dt = 0.0f;
  if (have_time_) {dt = static_cast<float>(static_cast<uint32_t>(in.now_ms - last_ms_)) * 1e-3f;}
  dt = minf(maxf(dt, 0.0f), 0.1f);
  last_ms_ = in.now_ms;
  have_time_ = true;

  if (in.host_frame) {
    last_host_ms_ = in.now_ms;
    host_seen_ = true;
    host_enable_ = in.host_enable;
    host_sw_estop_ = in.host_sw_estop;
    cmd_abs_ = absf(in.cmd_abs_max);
  }
  const bool hb_ok = host_seen_ &&
    static_cast<uint32_t>(in.now_ms - last_host_ms_) <= c_.heartbeat_timeout_ms;

  uint32_t transient = 0;
  // ---- E-stop (level or the ISR's edge flag)
  if (in.estop_open || in.estop_event) {latched_ |= F_ESTOP_HW;}

  // ---- per channel: DIAG, I^2t, temperatures
  float i_sum = 0.0f;
  for (int k = 0; k < N_CH; ++k) {
    const float i = absf(in.current_a[k]);
    i_sum += i;
    if (!in.diag_ok[k]) {diag_latched_[k] = true;}
    if (i2t_[k].step(dt, i)) {latched_ |= F_OVERCURRENT;}
    const float tm = motor_t_[k].step(dt, i);
    const float td = driver_t_[k].step(dt, i);
    if (tm >= c_.motor.t_stop) {latched_ |= F_OT_MOTOR; ot_latched_[k] = true;}
    if (td >= c_.driver.t_stop) {latched_ |= F_OT_DRIVER; ot_latched_[k] = true;}
    if (tm >= c_.motor.t_limit || td >= c_.driver.t_limit) {transient |= F_OT_LIMIT;}
    if (tm >= c_.motor.t_warn || td >= c_.driver.t_warn) {transient |= F_OT_WARN;}
  }
  for (int k = 0; k < N_CH; ++k) {
    if (diag_latched_[k]) {latched_ |= F_DIAG;}
  }

  // ---- battery (current estimate: the four CS channels + the base load)
  // Motor current is NOT battery current (battery = duty x motor): callers pass i_pack_a. The sum of motor
  // currents over-states it, which makes a low pack look healthy and delays the 3.3 V/cell stop (1 Jan 2027).
  const float i_pack = in.i_pack_a >= 0.0f ? in.i_pack_a : i_sum + c_.base_load_a;
  const uint8_t stage = bat_.step(dt, in.vbat_v, i_pack);
  if (stage >= 3) {latched_ |= F_LV_STOP;}
  if (stage == 2) {transient |= F_LV_LIMIT;}
  if (stage >= 1) {transient |= F_LV_WARN;}

  // ---- CLEAR_FAULTS from the host: release every cause that is gone, only from a ~zero command
  if (in.host_frame && in.host_clear && latched_ && cmd_abs_ <= c_.rearm_cmd_abs) {
    uint32_t keep = 0;
    if (in.estop_open) {keep |= F_ESTOP_HW;}
    for (int k = 0; k < N_CH; ++k) {
      diag_latched_[k] = false;     // re-latches on the next step if the chip still pulls DIAG low
      if (!i2t_[k].clear()) {keep |= F_OVERCURRENT;}
      if (ot_latched_[k]) {
        if (motor_t_[k].temp() < c_.motor.t_limit && driver_t_[k].temp() < c_.driver.t_limit) {
          ot_latched_[k] = false;
        } else {
          keep |= (latched_ & (F_OT_MOTOR | F_OT_DRIVER));
        }
      }
    }
    if (!bat_.clear()) {keep |= F_LV_STOP;}
    latched_ &= keep;
  }

  // ---- state machine
  OutMode mode = OutMode::BRAKE;
  if (latched_) {
    state_ = State::LATCHED;
    mode = (latched_ & (F_ESTOP_HW | F_DIAG)) ? OutMode::DISABLE : OutMode::BRAKE;
  } else if (!host_seen_) {
    state_ = State::DISARMED;
    transient |= F_NO_HOST_YET;
  } else if (!hb_ok) {
    state_ = State::WATCHDOG;
    transient |= F_HEARTBEAT;
  } else if (!host_enable_ || host_sw_estop_) {
    state_ = State::WATCHDOG;
    transient |= host_sw_estop_ ? F_ESTOP_SW : F_DISABLED;
  } else if (state_ == State::ARMED || cmd_abs_ <= c_.rearm_cmd_abs) {
    state_ = State::ARMED;          // (re-)armed only from a ~zero command
    mode = OutMode::DRIVE;
  } else if (state_ == State::BOOT || state_ == State::LATCHED) {
    state_ = State::DISARMED;       // waiting for a zero command
  }

  float scale = state_ == State::ARMED ? 1.0f : 0.0f;
  if (transient & F_LV_LIMIT) {scale = minf(scale, c_.lv_limit_scale);}
  if (transient & F_OT_LIMIT) {scale = minf(scale, c_.ot_limit_scale);}

  out_.state = state_;
  out_.mode = mode;
  out_.speed_scale = scale;
  out_.latched = latched_;
  out_.faults = latched_ | transient;
  out_.battery_stage = stage;
  out_.v_cell_filtered = bat_.v_eff();
  for (int k = 0; k < N_CH; ++k) {
    uint8_t f = 0;
    if (diag_latched_[k]) {f |= AX_FAULT;}
    if (i2t_[k].tripped()) {f |= AX_OVERCURRENT;}
    if (ot_latched_[k] || motor_t_[k].temp() >= c_.motor.t_limit || driver_t_[k].temp() >= c_.driver.t_limit) {
      f |= AX_OVERTEMP;
    }
    out_.ch_flags[k] = f;
  }
  return out_;
}

}  // namespace masq
