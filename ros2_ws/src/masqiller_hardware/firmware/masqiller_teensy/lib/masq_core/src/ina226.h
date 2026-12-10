// INA226 pack voltage / current monitor on Wire2 (hardware-independent: register I/O through the Hal).
#pragma once
#include <stdint.h>

#include "hal.h"

namespace fw
{

class Ina226
{
public:
  static constexpr uint8_t REG_CONFIG = 0x00, REG_BUS = 0x02, REG_CURRENT = 0x04, REG_CAL = 0x05;
  static constexpr uint8_t REG_MFG = 0xFE, REG_DIE = 0xFF;
  bool begin(Hal & hal, uint8_t addr, float shunt_ohm, float i_lsb);
  bool read(Hal & hal);                 // updates volts() / amps(); false on an I2C error
  float volts() const {return v_;}
  float amps() const {return i_;}       // + = discharge (shunt IN+ on the battery side)
  bool ok() const {return ok_;}
  uint32_t errors() const {return errors_;}

private:
  bool write16(Hal & hal, uint8_t reg, uint16_t v);
  bool read16(Hal & hal, uint8_t reg, uint16_t & v);
  uint8_t addr_ = 0x40;
  float i_lsb_ = 0.001f, v_ = 0, i_ = 0;
  bool ok_ = false;
  uint32_t errors_ = 0;
};

}  // namespace fw
