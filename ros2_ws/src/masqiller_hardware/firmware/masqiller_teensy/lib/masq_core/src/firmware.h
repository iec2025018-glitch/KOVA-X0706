// masqiller Teensy 4.1 firmware logic: ONE class that owns every module and is driven by the board's interrupts.
// Hardware-independent (talks to the board only through fw::Hal), so the same object runs on the Teensy
// (src/main.cpp) and on the host (test/host: unit tests, SIL against the ROS hardware plugin over a pty).
//
// Contexts (Teensy NVIC priorities in src/main.cpp):
//   isr_estop()    GPIO CHANGE on the E-stop sense pin (highest): PWM 0, EN/DIAG low, stepper EN off. Direct GPIO.
//   isr_step()     50 kHz PIT: StepGen DDA -> STEP pins
//   isr_poll()     10 kHz, every 5th PIT tick: wheel encoder edge timestamps (wheel_pi M/T speed)
//   isr_control()  1 kHz IRQ_SOFTWARE (pended every 50th PIT tick, lower priority than the step tick): ADC, safety core (agent 104), wheel PI, stepper planners (agent 106
//                  AxisController, one update per fresh AS5600 sample), FSM, 74HC595 refresh, STATE snapshot
//   loop()         main: USB frames (CMD -> STATE2 reply), BMI088 x3 at 400 Hz, AS5600 round robin (2 kHz -> 250 Hz
//                  per sensor), INA226 100 Hz, EEPROM persistence
// FSM: BOOT -> UNHOMED -> HOMING -> READY <-> DRIVING; FAULT and ESTOP (latched; CLEAR_FAULTS from a ~0 command).
#pragma once
#include <stdint.h>

#include "bmi088.h"
#include "fw_config.h"
#include "hal.h"
#include "ina226.h"
#include "proto2.h"
#include "safety_core.h"
#include "step_gen.h"
#include "stepper_encoder.h"
#include "wheel_ctrl.h"

namespace fw
{

struct PersistRec
{
  uint32_t magic = 0;
  uint16_t version = 0;
  uint16_t zero_valid = 0;      // bit i: enc_zero[i] calibrated (CALIB / lift seek)
  int16_t enc_zero[8] = {};     // raw AS5600 reading at joint zero, steer 0..3, lift 4..7
  uint8_t pos_valid = 0;        // bit 0..3 lift, bit 4 width: written AT REST, cleared before every motion
  uint8_t pad[3] = {};
  float lift_m[4] = {};
  float width_m = 0;
  uint32_t crc = 0;
};

class Firmware : public SpiBus
{
public:
  explicit Firmware(Hal & hal);
  void begin();
  void isr_estop();
  void isr_step();
  void isr_poll();
  void isr_control();
  void loop();

  // SpiBus (BMI088 CS through the 74HC595)
  void xfer(uint8_t dev, uint8_t * buf, size_t n) override;
  void delay_ms(uint32_t ms) override;

  // ---- introspection (tests, SIL log)
  uint8_t fsm() const {return fsm_;}
  uint32_t faults() const {return faults_;}
  const masq::SafetyOutputs & safety() const {return core_.out();}
  float wheel_rad_s(int k) const {return wheel_[k].w;}
  float wheel_duty(int k) const {return wheel_[k].duty;}
  double stepper_pos(int i) const {return ax_[i].ctl.position();}
  uint8_t stepper_flags(int i) const {return ax_[i].ctl.flags();}
  bool steppers_enabled() const {return steppers_on_;}
  uint32_t shadow() const {return shadow_;}
  uint32_t control_us_max() const {return ctl_us_max_;}
  uint32_t overruns() const {return overruns_;}
  uint32_t fsm_transitions() const {return fsm_transitions_;}
  const StepGen & stepgen() const {return sg_;}
  uint32_t imu_frames() const {return imu_frames_;}
  uint32_t rx_frames() const {return rx_frames_;}
  uint32_t enc_reads() const {return enc_reads_;}
  float vbat() const {return vbat_adc_;}

private:
  struct Wheel
  {
    EdgeSpeed ring;             // written by isr_poll
    WheelPI pi;
    uint8_t mode = masq_link::MODE_STOP;
    float target = 0;           // rad/s (host), duty in MODE_DUTY
    float max_vel = 15.0f;      // rad/s (CONFIG)
    float w = 0, cps = 0, duty = 0, cs_a = 0, i_a = 0;
    uint32_t pol_ms = 0;
    bool brake = true;          // not actively driven: INA = INB = 0 with PWM HIGH (VNH5019 brake to GND)
  };
  struct StepAxis
  {
    masq_enc::AxisController ctl{masq_enc::AxisConfig{}};
    double cpu = 1;             // microsteps per joint unit
    bool has_enc = false;
    double target = 0;          // joint units
    bool hold = true;           // no host target yet / watchdog / disabled: hold where it is
    uint32_t last_us = 0;
    uint32_t seen_seq = 0;
    bool home_req = false;
    bool need_seek = false;     // lift without a valid saved position: seek the bottom stop on HOME
    bool seeking = false, seek_failed = false;
    float seek_t = 0, seek_frac = 0, stall_t = 0;
    int64_t seek_cmd = 0, seek_cmd_win = 0;   // commanded microsteps (total / this stall window)
    int32_t seek_enc_acc = 0, seek_enc_win = 0, seek_last_raw = -1;
    uint8_t seek_phase = 0;                   // 0: down to the stall, 1: back off and prove the motor really moves
    int32_t seek_samples = 0, seek_bottom_raw = 0;
    bool may_move = true;       // lift/width: the EEPROM no longer claims a stale "valid at rest" position
    uint32_t still_us = 0;
    uint8_t limit_flags = 0;
  };

  void outputs_safe();
  void flush_steps();                               // ISR context or critical section
  void sr_set(uint32_t mask, uint32_t bits);        // 595 shadow update + refresh (critical section)
  void handle_frame();
  void on_cmd(const uint8_t * p, size_t len, uint8_t seq);
  void send_state2(uint8_t seq);
  void build_axes();
  void stepper_tick(int i, uint32_t now, bool run);
  void lift_seek_tick(int i, float dt, bool fresh, uint16_t raw, bool valid);
  void wheels_tick(float dt, uint32_t now_us);
  void update_fsm(uint32_t now_ms);
  void fill_snapshot(uint32_t now_us);
  void imu_tick(uint32_t now);
  void persist_tick(uint32_t now);
  void persist_save();
  static uint32_t crc32(const uint8_t * d, size_t n);

  Hal & hal_;
  uint32_t shadow_ = 0;
  bool booted_ = false;
  // safety (agent 104, unmodified)
  masq::SafetyConfig scfg_;
  masq::SafetyCore core_;
  masq::SafetyInputs sin_;      // host fields written by loop() (critical section), consumed by isr_control()
  volatile bool estop_event_ = false;
  bool vnh_disabled_ = true;
  bool polarity_latched_ = false;
  // wheels
  Wheel wheel_[N_WHEEL];
  float vbat_adc_ = 0;
  // steppers
  StepAxis ax_[N_STEPPER];
  StepGen sg_;
  int32_t lost_[N_STEPPER] = {};   // pulses dropped by flush_steps() (planner already counted them)
  bool steppers_on_ = false;
  bool stepper_armed_ = false;  // a CMD with ENABLE has arrived since boot / the last E-stop
  bool host_run_ = false;       // newest CMD: ENABLE and not SW_ESTOP, heartbeat fresh
  uint32_t last_cmd_us_ = 0;
  bool have_cmd_ = false;
  // AS5600 readings (loop -> isr_control)
  uint16_t enc_raw_[8] = {};
  bool enc_valid_[8] = {};
  uint32_t enc_seq_[8] = {};
  uint32_t enc_reads_ = 0;
  // FSM / status
  uint8_t fsm_ = proto::BOOT;
  uint32_t faults_ = 0, fsm_transitions_ = 0;
  uint32_t ctl_us_max_ = 0, overruns_ = 0;
  uint32_t last_ctl_us_ = 0, ms_ = 0, ms_frac_ = 0;
  bool width_unref_ = false;   // width position not restored (assumed 0)
  // link
  masq_link::Parser parser_;
  uint8_t tx_[masq_link::MAX_FRAME];
  uint32_t rx_frames_ = 0;
  struct Snap
  {
    proto::State2Head head{};
    masq_link::AxisState ax[N_AXES]{};
  } snap_;
  // IMU / battery
  Bmi088 imu_[N_IMU];
  uint32_t next_imu_us_ = 0, imu_frames_ = 0, imu_retry_us_ = 0;
  Ina226 ina_;
  uint32_t next_ina_us_ = 0, next_enc_us_ = 0, ina_fail_ = 0, ina_retry_ = 0;
  float vbat_ina_ = 0, ibat_ = 0;
  bool ina_fresh_ = false;
  // persistence
  PersistRec rec_;
  bool save_pending_ = false;
  uint32_t last_save_us_ = 0;
};

}  // namespace fw
