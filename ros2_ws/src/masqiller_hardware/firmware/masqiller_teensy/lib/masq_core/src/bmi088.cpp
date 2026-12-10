#include "bmi088.h"

namespace fw
{
using namespace bmi088;
namespace
{
constexpr float G = 9.80665f;
constexpr float DEG = 0.017453292519943295f;
inline int16_t le16(const uint8_t * p) {return static_cast<int16_t>(p[0] | (p[1] << 8));}
}  // namespace

uint8_t Bmi088::acc_reg(SpiBus & bus, uint8_t reg)
{
  uint8_t b[3] = {static_cast<uint8_t>(reg | 0x80), 0, 0};
  bus.xfer(static_cast<uint8_t>(2 * imu_), b, 3);
  return b[2];
}
void Bmi088::acc_write(SpiBus & bus, uint8_t reg, uint8_t v)
{
  uint8_t b[2] = {static_cast<uint8_t>(reg & 0x7F), v};
  bus.xfer(static_cast<uint8_t>(2 * imu_), b, 2);
}
uint8_t Bmi088::gyr_reg(SpiBus & bus, uint8_t reg)
{
  uint8_t b[2] = {static_cast<uint8_t>(reg | 0x80), 0};
  bus.xfer(static_cast<uint8_t>(2 * imu_ + 1), b, 2);
  return b[1];
}
void Bmi088::gyr_write(SpiBus & bus, uint8_t reg, uint8_t v)
{
  uint8_t b[2] = {static_cast<uint8_t>(reg & 0x7F), v};
  bus.xfer(static_cast<uint8_t>(2 * imu_ + 1), b, 2);
}

bool Bmi088::begin(SpiBus & bus, uint8_t imu, uint8_t acc_conf, uint8_t acc_range, uint8_t gyr_bw,
  uint8_t gyr_range)
{
  imu_ = imu;
  // accel: a rising CS edge after power-up selects SPI mode -> one dummy read first
  (void)acc_reg(bus, ACC_CHIP_ID);
  acc_write(bus, ACC_SOFTRESET, SOFTRESET_CMD);
  bus.delay_ms(2);
  (void)acc_reg(bus, ACC_CHIP_ID);
  const bool acc_ok = acc_reg(bus, ACC_CHIP_ID) == ACC_ID;
  acc_write(bus, ACC_PWR_CONF, 0x00);     // active
  bus.delay_ms(1);
  acc_write(bus, ACC_PWR_CTRL, 0x04);     // accelerometer on
  bus.delay_ms(5);
  acc_write(bus, ACC_CONF, acc_conf);
  acc_write(bus, ACC_RANGE, acc_range);
  // gyro
  gyr_write(bus, GYR_SOFTRESET, SOFTRESET_CMD);
  bus.delay_ms(30);
  const bool gyr_ok = gyr_reg(bus, GYR_CHIP_ID) == GYR_ID;
  gyr_write(bus, GYR_RANGE, gyr_range);
  gyr_write(bus, GYR_BW, static_cast<uint8_t>(0x80 | gyr_bw));
  gyr_write(bus, GYR_LPM1, 0x00);         // normal mode
  // scales: accel mg = raw / 32768 * 1000 * 2^(range + 1) * 1.5; gyro full scale 2000 >> range dps
  acc_lsb_ = static_cast<float>(1 << (acc_range + 1)) * 1.5f * G / 32768.0f;
  gyr_lsb_ = (2000.0f / static_cast<float>(1 << gyr_range)) * DEG / 32768.0f;
  ok_ = acc_ok && gyr_ok && acc_reg(bus, ACC_RANGE) == acc_range && gyr_reg(bus, GYR_RANGE) == gyr_range;
  return ok_;
}

bool Bmi088::read(SpiBus & bus, ImuSample & out)
{
  uint8_t a[8] = {static_cast<uint8_t>(ACC_DATA | 0x80)};
  bus.xfer(static_cast<uint8_t>(2 * imu_), a, 8);           // addr, dummy, 6 data bytes
  uint8_t g[7] = {static_cast<uint8_t>(GYR_DATA | 0x80)};
  bus.xfer(static_cast<uint8_t>(2 * imu_ + 1), g, 7);       // addr, 6 data bytes
  int16_t r[6];
  bool all_ff = true, all_00 = true, same = true;
  for (int i = 0; i < 3; ++i) {
    r[i] = le16(a + 2 + 2 * i);
    r[3 + i] = le16(g + 1 + 2 * i);
  }
  for (int i = 0; i < 6; ++i) {
    if (r[i] != -1) {all_ff = false;}
    if (r[i] != 0) {all_00 = false;}
    if (r[i] != last_[i]) {same = false;}
    last_[i] = r[i];
  }
  out.id = imu_;
  // a missing / unpowered sensor reads all 0xFF (MISO pulled up) or all 0x00; 20 in a row -> FAIL
  const bool bad = all_ff || all_00 || !ok_;
  bad_run_ = bad ? bad_run_ + 1 : 0;
  if (bad) {++errors_;}
  out.flags = static_cast<uint8_t>(bad_run_ >= 20 || !ok_ ? IMU_FAIL : (bad ? 0 : IMU_OK));
  if (same && !bad) {out.flags |= IMU_DUP;}
  for (int i = 0; i < 3; ++i) {
    out.acc[i] = r[i] * acc_lsb_;
    out.gyr[i] = r[3 + i] * gyr_lsb_;
  }
  return !bad;
}

}  // namespace fw
