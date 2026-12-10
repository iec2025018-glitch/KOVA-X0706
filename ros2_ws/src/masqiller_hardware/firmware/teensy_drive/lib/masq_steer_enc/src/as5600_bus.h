// masq_steer_enc: AS5600 sensors behind a TCA9548A I2C multiplexer (Teensy 4.1, Arduino Wire).
// Wiring (ASSUMED, see ~/swerve_metrics/research/steer_encoders/REPORT.md "Wiring"):
//   Teensy pin 18 SDA0 / 19 SCL0 (Wire; kept free by include/pins.h) -> TCA9548A SDA/SCL, 2.2 kOhm pull-ups to 3.3 V
//   on the Teensy side; TCA9548A A0..A2 = GND (address 0x70); RESET -> pin 23 (kept free), 10 kOhm pull-up.
//   Channels 0..3: steering FL FR RL RR; 4..7: lifts FL FR RL RR (optional). Each channel: AS5600 at 3.3 V
//   (VDD3V3 and VDD5V tied together for 3.3 V operation), 4.7 kOhm pull-ups on the module side, DIR pin to GND
//   (clockwise = increasing when viewed from the magnet side; set enc_sign to match the joint axis).
// Each read: select channel, read STATUS (0x0B: MD/ML/MH) every 16th cycle, RAW ANGLE (0x0C..0x0D) every cycle.
// A read is valid when the I2C transfer succeeded and the last STATUS had MD = 1 and ML = MH = 0.
#pragma once
#include <stdint.h>

namespace masq_enc
{
namespace pins
{
constexpr uint8_t I2C_SDA = 18;   // Wire (SDA0)
constexpr uint8_t I2C_SCL = 19;   // Wire (SCL0)
constexpr uint8_t MUX_RESET = 23; // TCA9548A RESET (active low)
}  // namespace pins

constexpr uint8_t TCA9548A_ADDR = 0x70;
constexpr uint8_t AS5600_ADDR = 0x36;
constexpr uint8_t REG_CONF_HI = 0x07, REG_CONF_LO = 0x08, REG_STATUS = 0x0B, REG_RAW_ANGLE = 0x0C, REG_AGC = 0x1A;
constexpr uint8_t STATUS_MH = 0x08, STATUS_ML = 0x10, STATUS_MD = 0x20;

struct EncReading
{
  uint16_t raw = 0;
  bool valid = false;
  uint8_t status = 0;
  uint8_t agc = 0;
  uint32_t i2c_errors = 0;
};

#ifdef ARDUINO
class As5600Bus
{
public:
  // n channels (1..8) starting at channel 0; bus clock 400 kHz (TCA9548A max).
  bool begin(uint8_t n_channels, uint32_t bus_hz = 400000);
  // Read every channel once (blocking, ~0.19 ms per sensor at 400 kHz): start-up / homing only.
  void sweep();
  // Read the NEXT channel only (~0.19 ms) and return its index: call once per 1 kHz control tick, so each of 4
  // steering sensors is read at 250 Hz (8 sensors: 125 Hz) and the tick budget stays bounded. Then call that
  // axis' AxisController::update(dt = n_channels / 1 kHz, ...) with this reading.
  uint8_t poll_next();
  const EncReading & reading(uint8_t ch) const { return r_[ch]; }
  void reset_mux();

private:
  void read_channel(uint8_t ch, bool status_cycle);
  bool select(uint8_t ch);
  bool read_regs(uint8_t reg, uint8_t * buf, uint8_t n);
  bool write_reg(uint8_t reg, uint8_t v);
  uint8_t n_ = 0;
  uint32_t cycle_ = 0;
  uint8_t next_ = 0;
  EncReading r_[8];
};
#endif
}  // namespace masq_enc
