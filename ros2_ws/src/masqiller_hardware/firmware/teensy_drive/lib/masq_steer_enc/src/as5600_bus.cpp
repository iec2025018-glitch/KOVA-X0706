// masq_steer_enc: AS5600 + TCA9548A driver (Arduino only; the host tests do not compile this file's body).
#include "as5600_bus.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>

namespace masq_enc
{
void As5600Bus::reset_mux()
{
  pinMode(pins::MUX_RESET, OUTPUT);
  digitalWriteFast(pins::MUX_RESET, LOW);
  delayMicroseconds(10);
  digitalWriteFast(pins::MUX_RESET, HIGH);
  delayMicroseconds(10);
}

bool As5600Bus::begin(uint8_t n_channels, uint32_t bus_hz)
{
  n_ = n_channels > 8 ? 8 : n_channels;
  reset_mux();
  Wire.begin();
  Wire.setClock(bus_hz);
  bool ok = true;
  for (uint8_t ch = 0; ch < n_; ch++) {
    if (!select(ch)) { ok = false; continue; }
    // CONF: hysteresis off (HYST=00), slow filter 2x (SF=11), fast filter threshold 6 LSB (FTH=011) -> ~0.29 ms
    // step response, ~0.03 deg rms noise; PM = normal; OUTS unused (I2C only); watchdog off.
    ok &= write_reg(REG_CONF_HI, 0x0F);       // WD=0, FTH=011, SF=11
    ok &= write_reg(REG_CONF_LO, 0x00);       // PWMF=00, OUTS=00, HYST=00, PM=00
    uint8_t st = 0;
    ok &= read_regs(REG_STATUS, &st, 1);
    r_[ch].status = st;
  }
  return ok;
}

bool As5600Bus::select(uint8_t ch)
{
  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(static_cast<uint8_t>(1u << ch));
  return Wire.endTransmission() == 0;
}

bool As5600Bus::read_regs(uint8_t reg, uint8_t * buf, uint8_t n)
{
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;        // repeated start
  if (Wire.requestFrom(AS5600_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool As5600Bus::write_reg(uint8_t reg, uint8_t v)
{
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

void As5600Bus::read_channel(uint8_t ch, bool status_cycle)
{
  EncReading & r = r_[ch];
  uint8_t b[2];
  bool ok = select(ch);
  if (ok && status_cycle) {
    ok = read_regs(REG_STATUS, b, 1);
    if (ok) r.status = b[0];
    if (ok) ok = read_regs(REG_AGC, &r.agc, 1);
  }
  if (ok) ok = read_regs(REG_RAW_ANGLE, b, 2);
  if (ok) r.raw = static_cast<uint16_t>(((b[0] & 0x0F) << 8) | b[1]);
  else r.i2c_errors++;
  r.valid = ok && (r.status & STATUS_MD) && !(r.status & (STATUS_ML | STATUS_MH));
}

void As5600Bus::sweep()
{
  const bool status_cycle = (cycle_++ & 15) == 0;
  for (uint8_t ch = 0; ch < n_; ch++) read_channel(ch, status_cycle);
  Wire.beginTransmission(TCA9548A_ADDR);       // all channels off: the bus is free for other devices
  Wire.write(static_cast<uint8_t>(0));
  Wire.endTransmission();
}

uint8_t As5600Bus::poll_next()
{
  const uint8_t ch = next_;
  if (ch == 0) cycle_++;
  read_channel(ch, (cycle_ & 15) == 0);       // STATUS + AGC every 16th pass of each channel
  next_ = static_cast<uint8_t>((next_ + 1) % (n_ ? n_ : 1));
  return ch;
}
}  // namespace masq_enc
#endif
