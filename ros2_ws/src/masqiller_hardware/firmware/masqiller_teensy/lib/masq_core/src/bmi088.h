// BMI088 (accelerometer + gyroscope, separate SPI chip selects) driver, hardware-independent.
// dev = 2 * imu + 0 (accel CS) / + 1 (gyro CS); the transfer callback selects the CS (74HC595) and clocks SPI.
// Accel SPI reads return one dummy byte after the address byte; gyro reads do not.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace fw
{

class SpiBus
{
public:
  virtual ~SpiBus() = default;
  virtual void xfer(uint8_t dev, uint8_t * buf, size_t n) = 0;   // full duplex, CS low for the whole transfer
  virtual void delay_ms(uint32_t ms) = 0;
};

namespace bmi088
{
constexpr uint8_t ACC_CHIP_ID = 0x00, ACC_ID = 0x1E, ACC_DATA = 0x12, ACC_CONF = 0x40, ACC_RANGE = 0x41;
constexpr uint8_t ACC_PWR_CONF = 0x7C, ACC_PWR_CTRL = 0x7D, ACC_SOFTRESET = 0x7E;
constexpr uint8_t GYR_CHIP_ID = 0x00, GYR_ID = 0x0F, GYR_DATA = 0x02, GYR_RANGE = 0x0F, GYR_BW = 0x10;
constexpr uint8_t GYR_LPM1 = 0x11, GYR_SOFTRESET = 0x14;
constexpr uint8_t SOFTRESET_CMD = 0xB6;
}  // namespace bmi088

struct ImuSample
{
  uint32_t t_us = 0;
  uint8_t id = 0;
  uint8_t flags = 0;       // IMU_OK, IMU_DUP (no new data since the last read), IMU_FAIL
  float acc[3] = {0, 0, 0};   // m/s^2, sensor frame
  float gyr[3] = {0, 0, 0};   // rad/s
};
enum : uint8_t { IMU_OK = 0x01, IMU_DUP = 0x02, IMU_FAIL = 0x04 };

class Bmi088
{
public:
  // Configure; returns true when both chip IDs answer. acc_range 0..3 (+/-3,6,12,24 g), gyr_range 0..4
  // (+/-2000,1000,500,250,125 dps).
  bool begin(SpiBus & bus, uint8_t imu, uint8_t acc_conf, uint8_t acc_range, uint8_t gyr_bw, uint8_t gyr_range);
  bool read(SpiBus & bus, ImuSample & out);      // one burst of accel + gyro data
  bool ok() const {return ok_;}
  uint32_t errors() const {return errors_;}

private:
  uint8_t acc_reg(SpiBus & bus, uint8_t reg);
  void acc_write(SpiBus & bus, uint8_t reg, uint8_t v);
  uint8_t gyr_reg(SpiBus & bus, uint8_t reg);
  void gyr_write(SpiBus & bus, uint8_t reg, uint8_t v);
  uint8_t imu_ = 0;
  bool ok_ = false;
  float acc_lsb_ = 0, gyr_lsb_ = 0;
  int16_t last_[6] = {};
  uint32_t errors_ = 0, bad_run_ = 0;
};

}  // namespace fw
