// QuadEncoder (mjs513/Teensy-4.x-Quad-Encoder-Library) API subset.
#pragma once
#include <stdint.h>
typedef struct
{
  bool enableReverseDirection;
  uint16_t filterCount;
  uint16_t filterSamplePeriod;
} enc_config_t;
class QuadEncoder
{
public:
  QuadEncoder(uint8_t encoder_ch = 255, uint8_t PhaseA_pin = 255, uint8_t PhaseB_pin = 255, uint8_t pin_pus = 0,
    uint8_t index_pin = 255, uint8_t home_pin = 255, uint8_t trigger_pin = 255);
  void setInitConfig();
  void init();
  int32_t read();
  enc_config_t EncConfig;
};
