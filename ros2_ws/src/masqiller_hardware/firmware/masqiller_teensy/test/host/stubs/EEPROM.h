#pragma once
#include <stdint.h>
class EEPROMClass
{
public:
  uint8_t read(int idx);
  void update(int idx, uint8_t v);
};
extern EEPROMClass EEPROM;
