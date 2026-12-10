#pragma once
#include <stddef.h>
#include <stdint.h>
#define MSBFIRST 1
#define SPI_MODE0 0
class SPISettings
{
public:
  SPISettings(uint32_t clock, uint8_t order, uint8_t mode);
};
class SPIClass
{
public:
  void begin();
  void beginTransaction(SPISettings);
  void transfer(void * buf, size_t n);
  void endTransaction();
};
extern SPIClass SPI;
