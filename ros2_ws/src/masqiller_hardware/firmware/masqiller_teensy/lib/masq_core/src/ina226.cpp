#include "ina226.h"

namespace fw
{

bool Ina226::write16(Hal & hal, uint8_t reg, uint16_t v)
{
  const uint8_t b[3] = {reg, static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v & 0xFF)};
  return hal.i2c2_write(addr_, b, 3);
}

bool Ina226::read16(Hal & hal, uint8_t reg, uint16_t & v)
{
  uint8_t b[2];
  if (!hal.i2c2_read_reg(addr_, reg, b, 2)) {return false;}
  v = static_cast<uint16_t>((b[0] << 8) | b[1]);
  return true;
}

bool Ina226::begin(Hal & hal, uint8_t addr, float shunt_ohm, float i_lsb)
{
  addr_ = addr;
  i_lsb_ = i_lsb;
  uint16_t mfg = 0, die = 0;
  ok_ = read16(hal, REG_MFG, mfg) && read16(hal, REG_DIE, die) && mfg == 0x5449 && (die & 0xFFF0) == 0x2260;
  if (!ok_) {return false;}
  // AVG 16, VBUS 1.1 ms, VSH 1.1 ms, shunt + bus continuous -> a new average every ~35 ms
  ok_ = write16(hal, REG_CONFIG, 0x4527) &&
    write16(hal, REG_CAL, static_cast<uint16_t>(0.00512f / (i_lsb * shunt_ohm) + 0.5f));
  return ok_;
}

bool Ina226::read(Hal & hal)
{
  uint16_t vb = 0, ic = 0;
  if (!read16(hal, REG_BUS, vb) || !read16(hal, REG_CURRENT, ic)) {++errors_; return false;}
  v_ = vb * 1.25e-3f;
  i_ = static_cast<int16_t>(ic) * i_lsb_;
  return true;
}

}  // namespace fw
