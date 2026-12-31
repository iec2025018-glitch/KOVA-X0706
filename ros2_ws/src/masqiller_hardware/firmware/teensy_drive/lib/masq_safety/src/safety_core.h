// masqiller drive-board safety core: hardware-independent (no Arduino, no heap, no STL), unit-tested on the host
// with g++ (test/host). The Teensy glue (src/main.cpp) only samples pins / ADCs into SafetyInputs, calls step()
// every control tick and applies SafetyOutputs to the VNH5019 pins.
//
// E-STOP IS HARDWARE (stop category 0, IEC 60204-1): the mushroom's normally-closed contact drives a relay /
// contactor that breaks MOTOR power (VNH5019 VIN and stepper VMOT). A broken wire opens the loop = E-stop. Logic power
// (Teensy, Jetson, sensors) stays on. Firmware and ROS only SENSE the loop (a second NC contact or the coil side on
// the E-stop sense pin) and report / latch it; they never switch motor power back on.
//
// Authority (highest first):
//   0. Hardware E-stop loop: motor power cut by the contactor (not software)
//   1. E-stop loop sensed open                              -> LATCHED, outputs also disabled (EN/DIAG low) so the
//                                                              motors stay off when the contactor closes again
//   2. VNH5019 EN/DIAG pulled low by the chip (thermal shutdown, short, under/over-voltage) -> LATCHED, disabled
//   3. over-current (peak or I^2t), over-temperature estimate (motor winding / driver junction), battery cut-off
//                                                             -> LATCHED, motors braked (low-side brake)
//   4. host heartbeat lost (no valid CMD frame for heartbeat_timeout_ms), CMD without ENABLE, CMD with SW_ESTOP
//                                                             -> WATCHDOG, motors braked; resumes by itself once
//                                                                frames are back AND the commanded speed is ~0
//   5. battery LIMIT / temperature LIMIT stage                -> speed_scale < 1 (still driving): the glue caps every
//                                                                |velocity target| at max_vel x speed_scale (the
//                                                                host supervisor's own limit is the planned one)
// LATCHED is left only by a host CLEAR_FAULTS request when every cause is gone and the command is ~0 (re-arm on
// zero: the robot never lurches when the joystick is still deflected).
// API stability: masqiller_teensy (Stage F, all 13 axes) links this module unmodified; keep the API unchanged.
#pragma once
#include <stdint.h>

namespace masq
{

constexpr int N_CH = 4;  // drive channels FL FR RL RR (2 x Pololu dual VNH5019)

// fault / reason bits (SafetyOutputs::faults); also reported to the host (STATE status + aflags)
enum Fault : uint32_t
{
  F_ESTOP_HW = 1u << 0,     // E-stop loop open
  F_ESTOP_SW = 1u << 1,     // host CMD with SW_ESTOP
  F_HEARTBEAT = 1u << 2,    // no host frame for heartbeat_timeout_ms
  F_DISABLED = 1u << 3,     // host CMD without ENABLE
  F_DIAG = 1u << 4,         // a VNH EN/DIAG line low (chip fault)
  F_OVERCURRENT = 1u << 5,  // peak or I^2t trip on a channel
  F_OT_MOTOR = 1u << 6,     // motor winding estimate above t_stop
  F_OT_DRIVER = 1u << 7,    // driver junction estimate above t_stop
  F_LV_STOP = 1u << 8,      // battery below v_stop per cell (sag-filtered) or below the instantaneous floor
  F_LV_LIMIT = 1u << 9,     // battery below v_limit: speed limited
  F_LV_WARN = 1u << 10,     // battery below v_warn
  F_OT_LIMIT = 1u << 11,    // a temperature estimate above t_limit: speed limited
  F_OT_WARN = 1u << 12,
  F_NO_HOST_YET = 1u << 13, // never armed since boot
};

enum class State : uint8_t { BOOT = 0, DISARMED = 1, ARMED = 2, WATCHDOG = 3, LATCHED = 4 };
enum class OutMode : uint8_t { DRIVE = 0, BRAKE = 1, DISABLE = 2 };

struct ThermalParams
{
  float r25_ohm;      // conduction resistance at 25 degC (motor winding, or 2 x RDS(on) of the bridge path)
  float tempco;       // 1/K
  float rth_k_per_w;  // to ambient
  float cth_j_per_k;
  float t_warn, t_limit, t_stop;  // degC
};

struct SafetyConfig
{
  // ---- host heartbeat
  uint32_t heartbeat_timeout_ms = 100;
  // ---- battery (3S LiPo): thresholds per cell, applied to the sag-filtered loaded voltage
  uint8_t cells = 3;
  float v_warn = 3.50f, v_limit = 3.40f, v_stop = 3.30f;
  float v_hyst = 0.05f;          // a stage clears only this far above its threshold
  float v_confirm_s = 0.5f;      // a stage must persist this long before it engages
  float r_pack_ohm = 0.09f;      // pack internal resistance (motor model: r0 0.06 + r1 0.03)
  float base_load_a = 2.0f;      // current not seen by the CS pins (Jetson, sensors, steppers)
  float v_filter_tau_s = 2.0f;   // low-pass of the sag-compensated (open-circuit) voltage and of the current
  float v_floor_cell = 3.0f;     // instantaneous per-cell floor: deep sag below this for v_floor_s -> stop
  float v_floor_s = 0.3f;
  float lv_limit_scale = 0.5f;
  // ---- over-current per channel (I^2t above the continuous rating + an instantaneous peak)
  float i_cont_a = 0.8f;         // JGB37-520 stall is ~1.25 A at 12.6 V; VNH5019 itself is good for 12 A
  float i2t_max = 2.0f;          // A^2 s above i_cont^2 -> a stall (1.25 A) trips in ~2.2 s
  float i_peak_a = 5.0f;         // short / wiring fault
  uint32_t i_peak_ms = 20;
  float i2t_rearm_frac = 0.5f;   // the channel may be re-armed once its I^2t has decayed below this fraction
  // ---- thermal (first-order, I^2 R heating; uncalibrated: datasheet / placeholder)
  float ambient_c = 25.0f;
  ThermalParams motor = {10.0f, 0.00393f, 15.0f, 15.0f, 100.0f, 110.0f, 120.0f};   // JGB37 winding
  ThermalParams driver = {0.036f, 0.006f, 40.0f, 2.0f, 110.0f, 125.0f, 140.0f};    // VNH5019 (TSD >= 150 degC)
  float ot_limit_scale = 0.5f;
  // ---- re-arm
  float rearm_cmd_abs = 1.0f;    // |commanded wheel speed| (device units, counts/s) below which a re-arm is allowed
};

struct SafetyInputs
{
  uint32_t now_ms = 0;
  bool estop_open = false;       // E-stop loop open now (pin level)
  bool estop_event = false;      // the ISR saw the loop open since the last step (catches short glitches)
  bool diag_ok[N_CH] = {true, true, true, true};   // EN/DIAG line high (only meaningful while not disabled)
  float current_a[N_CH] = {0, 0, 0, 0};            // |motor current| from CS (0.14 V/A)
  float vbat_v = 12.0f;
  float i_pack_a = -1.0f;        // battery current if known (shunt, or sum of |duty * I| + base); < 0: sum of current_a + base
  bool host_frame = false;       // a valid CMD frame arrived since the last step
  bool host_enable = false;      // ENABLE flag of the newest CMD
  bool host_sw_estop = false;    // SW_ESTOP flag of the newest CMD
  bool host_clear = false;       // CLEAR_FAULTS flag of the newest CMD
  float cmd_abs_max = 0.0f;      // largest |velocity target| of the newest CMD (counts/s)
};

struct SafetyOutputs
{
  State state = State::BOOT;
  OutMode mode = OutMode::BRAKE;
  float speed_scale = 0.0f;      // cap |velocity target| at max_vel x this (0 when not ARMED)
  uint32_t faults = 0;           // active reasons (Fault bits)
  uint32_t latched = 0;          // reasons that hold LATCHED until CLEAR_FAULTS
  uint8_t ch_flags[N_CH] = {0, 0, 0, 0};   // AX_FAULT (DIAG), AX_OVERCURRENT, AX_OVERTEMP per channel
  uint8_t battery_stage = 0;     // 0 ok, 1 warn, 2 limit, 3 stop
  float v_cell_filtered = 0.0f;  // sag-filtered loaded cell voltage
};

// ------------------------------------------------------------------ building blocks (also used by the tests)
class BatteryMonitor
{
public:
  void configure(const SafetyConfig & c) {c_ = &c;}
  // dt in s; v_pack measured; i_pack estimated discharge current (A). Returns stage 0..3.
  uint8_t step(float dt, float v_pack, float i_pack);
  bool clear();                       // release a latched stop if the voltage has recovered; true if released
  uint8_t stage() const {return stage_;}
  float v_eff() const {return v_eff_;}
  bool floor_tripped() const {return floor_trip_;}

private:
  const SafetyConfig * c_ = nullptr;
  bool init_ = false;
  float v_oc_f_ = 0, i_f_ = 0, v_eff_ = 0;
  uint8_t stage_ = 0;
  float t_pending_ = 0;     // time the candidate stage has persisted
  uint8_t pending_ = 0;
  float t_floor_ = 0;
  bool floor_trip_ = false;
};

class I2tMonitor
{
public:
  void configure(const SafetyConfig & c) {c_ = &c;}
  bool step(float dt, float i_abs);   // returns tripped (latched until clear())
  bool clear();                       // true if released (energy below the re-arm fraction)
  bool tripped() const {return trip_;}
  float energy() const {return e_;}

private:
  const SafetyConfig * c_ = nullptr;
  float e_ = 0, t_peak_ = 0;
  bool trip_ = false;
};

class ThermalModel
{
public:
  void configure(const ThermalParams & p, float ambient) {p_ = &p; t_ = ambient; ta_ = ambient;}
  float step(float dt, float i_abs);  // returns the temperature estimate (degC)
  float temp() const {return t_;}

private:
  const ThermalParams * p_ = nullptr;
  float t_ = 25, ta_ = 25;
};

class SafetyCore
{
public:
  explicit SafetyCore(const SafetyConfig & c = SafetyConfig());
  const SafetyOutputs & step(const SafetyInputs & in);
  const SafetyOutputs & out() const {return out_;}
  const SafetyConfig & config() const {return c_;}
  void set_heartbeat_timeout(uint32_t ms) {c_.heartbeat_timeout_ms = ms;}
  float motor_temp(int ch) const {return motor_t_[ch].temp();}
  float driver_temp(int ch) const {return driver_t_[ch].temp();}
  float i2t(int ch) const {return i2t_[ch].energy();}

private:
  SafetyConfig c_;
  SafetyOutputs out_;
  BatteryMonitor bat_;
  I2tMonitor i2t_[N_CH];
  ThermalModel motor_t_[N_CH], driver_t_[N_CH];
  uint32_t last_ms_ = 0, last_host_ms_ = 0;
  bool have_time_ = false, host_seen_ = false;
  bool host_enable_ = false, host_sw_estop_ = false;
  float cmd_abs_ = 0;
  uint32_t latched_ = 0;
  bool diag_latched_[N_CH] = {false, false, false, false};
  bool ot_latched_[N_CH] = {false, false, false, false};
  State state_ = State::BOOT;
};

}  // namespace masq
