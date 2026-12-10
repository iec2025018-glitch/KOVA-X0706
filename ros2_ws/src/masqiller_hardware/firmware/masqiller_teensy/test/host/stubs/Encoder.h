#pragma once
#include <stdint.h>
class Encoder
{
public:
  Encoder(uint8_t a, uint8_t b);
  int32_t read();
};
