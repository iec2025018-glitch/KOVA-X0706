// Host implementation of fw::Hal with a plant: 4 DC wheel drives (VNH5019 + JGB37-520 330 rpm, encoder), 9 steppers
// (step counting, lift hard stops, optional slip), 8 AS5600 behind the mux, 3 BMI088 (register-level SPI fake on the
// 74HC595 chip selects), INA226, battery, E-stop loop + motor-power contactor, EEPROM. Used by the unit tests and by
// fw_sil (the firmware logic in the loop with the ROS hardware plugin over a pty).
#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "hal.h"

namespace sim
{

struct Event
{
  uint32_t t_us;
  std::string what;
  uint32_t value;
};

class SimHal : public fw::Hal
{
public:
  SimHal();
  // ---- fw::Hal
  uint32_t micros() override {return t_us_;}
  void crit_enter() override {++crit_depth_;}
  void crit_exit() override {--crit_depth_;}
  int32_t enc_count(int k) override;
  float cs_volts(int k) override {return cs_v_[k];}
  float vbat_pin_volts() override {return vbat_pin_;}
  bool endiag_high(int b) override {return !endiag_low_ && !chip_fault_[b];}
  void endiag_drive_low(bool low) override;
  void pwm(int k, float d) override;
  void shift_out(uint32_t bits) override;
  void shift_oe(bool en) override;
  void step_pins(uint16_t mask) override;
  void stepper_enable(bool on) override;
  bool estop_open() override {return estop_open_;}
  void spi_transfer(uint8_t * buf, size_t n) override;
  uint8_t enc_poll_next() override;
  masq_enc::EncReading enc_reading(uint8_t ch) override {return enc_r_[ch];}
  bool i2c2_write(uint8_t addr, const uint8_t * d, size_t n) override;
  bool i2c2_read_reg(uint8_t addr, uint8_t reg, uint8_t * d, size_t n) override;
  size_t serial_read(uint8_t * buf, size_t max) override;
  size_t serial_write(const uint8_t * d, size_t n) override;
  size_t serial_room() override {return 1 << 16;}
  bool persist_load(void * d, size_t n) override;
  void persist_store(const void * d, size_t n) override;
  void delay_us(uint32_t us) override {t_us_ += us; advance_plant(us * 1e-6);}

  // ---- plant / test control
  void advance_plant(double dt);                  // integrate wheels + battery
  void set_time(uint32_t t) {t_us_ = t;}
  void add_time(uint32_t dt) {t_us_ += dt;}
  void set_estop(bool open);                      // mushroom pressed (loop open, contactor drops motor power)
  void set_chip_fault(int board, bool f) {chip_fault_[board] = f;}
  void set_vbat_override(double v) {vbat_override_ = v;}
  void set_enc_present(int ch, bool p) {enc_present_[ch] = p;}
  bool stepper_dead[9] = {};                    // unplugged motor / blown fuse: its step pulses do nothing
  void set_imu_present(int i, bool p) {imu_present_[i] = p;}
  void set_wheel_enc_sign(int k, int s) {wheel_enc_sign_[k] = s;}
  void inject_slip(int ax, int32_t usteps) {step_pos_[ax] += usteps;}
  void rx_push(const uint8_t * d, size_t n) {rx_.insert(rx_.end(), d, d + n);}
  std::vector<uint8_t> tx_take() {std::vector<uint8_t> t; t.swap(tx_); return t;}
  void set_serial_fd(int fd) {fd_ = fd;}          // SIL: pty master
  void set_persist_file(const std::string & f) {persist_file_ = f;}
  void set_rx_mute(bool m) {rx_mute_ = m;}

  // ---- truth (joint units; device convention: + counts = + joint)
  double wheel_w(int k) const {return w_[k];}
  double wheel_theta(int k) const {return th_[k];}
  double stepper_true(int ax) const;              // rad (steer) / m (lift, width)
  int32_t step_pos(int ax) const {return step_pos_[ax];}
  double pwm_duty(int k) const {return pwm_[k];}
  bool stepper_en() const {return stepper_en_;}
  bool endiag_low() const {return endiag_low_;}
  bool oe() const {return oe_;}
  uint32_t shift_bits() const {return sr_;}
  bool motor_power() const {return !estop_open_;}
  double vbat() const {return vbat_;}
  double i_total() const {return i_total_;}
  uint64_t steps_total() const {return steps_total_;}
  double i2c0_busy_us() const {return i2c0_busy_us_;}
  uint32_t i2c0_reads() const {return i2c0_reads_;}
  int crit_depth() const {return crit_depth_;}
  std::vector<Event> events;                      // output changes (ordering tests)
  bool log_events = true;
  // initial true positions (before begin())
  double steer0[4] = {0, 0, 0, 0}, lift0[4] = {0, 0, 0, 0};
  int32_t enc_zero_true[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // raw AS5600 reading at joint zero (assembly)
  double i2c_retry_rate = 0.01;                   // modelled I2C retry probability per AS5600 read
  double enc_noise_counts = 0.6;

private:
  void ev(const char * w, uint32_t v) {if (log_events) {events.push_back({t_us_, w, v});}}
  uint16_t as5600_raw(int ch);
  uint32_t t_us_ = 0;
  int crit_depth_ = 0;
  // wheels
  double w_[4] = {}, th_[4] = {}, pwm_[4] = {}, cs_v_[4] = {};
  int wheel_enc_sign_[4] = {1, 1, 1, 1};
  bool endiag_low_ = false, chip_fault_[2] = {false, false};
  double vbat_ = 12.3, vbat_pin_ = 12.3 / 4.3, vbat_override_ = -1, i_total_ = 0;
  bool estop_open_ = false;
  // 595
  uint32_t sr_ = 0xFFFFFFu;                       // undefined at power-up: model "all ones" (the worst case)
  bool oe_ = false;
  // steppers
  uint16_t step_level_ = 0;
  bool stepper_en_ = false;
  int32_t step_pos_[9] = {};
  uint64_t steps_total_ = 0;
  // encoders
  masq_enc::EncReading enc_r_[8];
  bool enc_present_[8] = {true, true, true, true, true, true, true, true};
  uint8_t enc_next_ = 0;
  double i2c0_busy_us_ = 0;
  uint32_t i2c0_reads_ = 0, rng_ = 12345;
  double noise();
  // IMU fakes
  bool imu_present_[3] = {true, true, true};
  uint8_t acc_regs_[3][128] = {}, gyr_regs_[3][64] = {};
  bool acc_spi_mode_[3] = {};
  // INA226
  uint16_t ina_cfg_ = 0x4127, ina_cal_ = 0;
  // serial
  std::deque<uint8_t> rx_;
  std::vector<uint8_t> tx_;
  int fd_ = -1;
  bool rx_mute_ = false;
  std::vector<uint8_t> persist_;
  std::string persist_file_;
};

// Runs the firmware contexts on simulated time: 50 kHz step ISR, 10 kHz poll, 1 kHz control, loop every 100 us.
template<class FW>
void run_us(SimHal & h, FW & f, uint32_t us)
{
  for (uint32_t t = 0; t < us; t += 20) {
    h.add_time(20);
    h.advance_plant(20e-6);
    f.isr_step();
    const uint32_t now = h.micros();
    if (now % 100 == 0) {f.isr_poll(); f.loop();}
    if (now % 1000 == 0) {f.isr_control();}
  }
}

}  // namespace sim
