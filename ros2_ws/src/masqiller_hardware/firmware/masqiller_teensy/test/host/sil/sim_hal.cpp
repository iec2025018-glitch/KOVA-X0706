#include "sim_hal.h"

#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "fw_config.h"
#include "stepper_encoder.h"

namespace sim
{
namespace
{
// plant: JGB37-520 12 V 330 rpm through the VNH5019 (output-side constants, cf. gains.h MOTOR variant 0; the plant
// uses a somewhat different efficiency and inertia than the controller model on purpose)
constexpr double KO = 0.32410, R = 10.05, ETA = 0.35, J = 0.0080, TAU_LOAD = 0.045;
constexpr double CPR = fw::WHEEL_COUNTS_PER_REV, TWO_PI = 6.283185307179586;
constexpr double R_PACK = 0.09, V_OC = 12.3, BASE_A = 1.5;
inline bool bit(uint32_t s, int b) {return (s >> b) & 1u;}
double cpu_of(int ax)
{
  return ax < 4 ? fw::STEER_USTEPS_PER_RAD : ax < 8 ? fw::LIFT_USTEPS_PER_M : fw::WIDTH_USTEPS_PER_M;
}
}  // namespace

SimHal::SimHal()
{
  for (int i = 0; i < 3; ++i) {
    acc_regs_[i][0x00] = 0x1E;
    gyr_regs_[i][0x00] = 0x0F;
  }
}

double SimHal::noise()
{
  rng_ = rng_ * 1103515245u + 12345u;
  return ((rng_ >> 8) & 0xFFFF) / 65535.0 - 0.5;   // uniform -0.5 .. 0.5
}

// ------------------------------------------------------------------ outputs
void SimHal::endiag_drive_low(bool low)
{
  if (low != endiag_low_) {ev("endiag_low", low);}
  endiag_low_ = low;
}

void SimHal::pwm(int k, float d)
{
  if ((d > 0) != (pwm_[k] > 0)) {ev(d > 0 ? "pwm_on" : "pwm_off", static_cast<uint32_t>(k));}
  pwm_[k] = d;
}

void SimHal::shift_out(uint32_t bits)
{
  ev("shift_out", bits);
  sr_ = bits & 0xFFFFFFu;
}

void SimHal::shift_oe(bool en)
{
  if (en != oe_) {ev(en ? "oe_enable" : "oe_disable", 0);}
  oe_ = en;
}

void SimHal::stepper_enable(bool on)
{
  if (on != stepper_en_) {ev(on ? "stepper_on" : "stepper_off", 0);}
  stepper_en_ = on;
}

void SimHal::set_estop(bool open)
{
  ev(open ? "estop_open" : "estop_closed", 0);
  estop_open_ = open;
}

void SimHal::step_pins(uint16_t mask)
{
  const uint16_t rise = static_cast<uint16_t>(mask & ~step_level_);
  step_level_ = mask;
  if (!rise) {return;}
  if (!stepper_en_ || estop_open_ || !oe_) {return;}       // driver off / no motor power: pulses do nothing
  for (int k = 0; k < 9; ++k) {
    if (!(rise & (1u << k))) {continue;}
    const int d = bit(sr_, fw::srbit::DIR0 + k) ? 1 : -1;
    if (stepper_dead[k]) {continue;}
    if (k >= 4 && k < 8) {   // lift: hard stops at 0 and 80 mm (the steps are lost there)
      const double p = lift0[k - 4] + (step_pos_[k] + d) / cpu_of(k);
      if (p < -1e-9 || p > 0.0805) {continue;}
    }
    step_pos_[k] += d;
    ++steps_total_;
  }
}

double SimHal::stepper_true(int ax) const
{
  const double p = step_pos_[ax] / cpu_of(ax);
  if (ax < 4) {return steer0[ax] + p;}
  if (ax < 8) {return lift0[ax - 4] + p;}
  return p;
}

// ------------------------------------------------------------------ wheel plant
int32_t SimHal::enc_count(int k)
{
  return wheel_enc_sign_[k] * static_cast<int32_t>(std::floor(th_[k] / TWO_PI * CPR));
}

void SimHal::advance_plant(double dt)
{
  double p_total = 0;
  for (int k = 0; k < 4; ++k) {
    const int b = k / 2;
    const bool power = !estop_open_ && !endiag_low_ && !chip_fault_[b];
    const bool ina = oe_ && bit(sr_, fw::srbit::INA0 + 2 * k);
    const bool inb = oe_ && bit(sr_, fw::srbit::INA0 + 2 * k + 1);
    double i = 0, v = 0;
    if (power) {
      if (ina && !inb) {
        v = pwm_[k] * vbat_; i = (v - KO * w_[k]) / R;
      } else if (!ina && inb) {
        v = -pwm_[k] * vbat_; i = (v - KO * w_[k]) / R;
      } else if (ina && inb) {
        i = -KO * w_[k] / R;           // brake to VCC through the high sides (not PWM-gated)
      } else {
        // INA = INB = 0: brake to GND only while PWM gates the low sides on (VNH5019); PWM 0 = outputs float, coast
        i = -pwm_[k] * KO * w_[k] / R;
      }
    }
    const double tm = KO * i * ((i * w_[k] >= 0) ? ETA : 1.0 / ETA);
    const double load = TAU_LOAD;
    if (std::fabs(w_[k]) < 1e-3 && std::fabs(tm) <= load) {
      w_[k] = 0;
    } else {
      const double tl = w_[k] != 0 ? std::copysign(load, w_[k]) : std::copysign(load, tm);
      const double w_new = w_[k] + (tm - tl) / J * dt;
      w_[k] = (w_[k] != 0 && w_new * w_[k] < 0 && std::fabs(tm) <= load) ? 0.0 : w_new;
    }
    th_[k] += w_[k] * dt;
    // CS mirrors the high-side current: the high side is on all period, so ~ |I| while driving, ~0 while braking
    const double ihs = (v != 0 && i * v > 0) ? std::fabs(i) : 0.0;
    cs_v_[k] = std::min(0.14 * ihs, 3.3);
    p_total += v * i;
  }
  i_total_ = BASE_A + (stepper_en_ ? 1.0 : 0.0) + std::max(p_total, 0.0) / std::max(vbat_, 1.0);
  vbat_ = vbat_override_ > 0 ? vbat_override_ : V_OC - R_PACK * i_total_;
  vbat_pin_ = vbat_ / fw::VBAT_DIVIDER;
}

// ------------------------------------------------------------------ AS5600 behind the mux
uint16_t SimHal::as5600_raw(int ch)
{
  const double turns = ch < 4 ? stepper_true(ch) / TWO_PI : stepper_true(ch) / 0.002;
  const double c = fw::ENC_SIGN[ch] * turns * masq_enc::ENC_COUNTS + enc_zero_true[ch] + noise() * 2 * enc_noise_counts;
  long r = std::lround(c) % 4096;
  if (r < 0) {r += 4096;}
  return static_cast<uint16_t>(r);
}

uint8_t SimHal::enc_poll_next()
{
  const uint8_t ch = enc_next_;
  enc_next_ = static_cast<uint8_t>((enc_next_ + 1) % 8);
  // bus time of one read (agent 106's budget model: select + pointer + 2 bytes), STATUS/AGC every 16th pass,
  // plus modelled retries
  const double base = masq_enc::i2c_sweep_us(1, 400000.0, true);
  const double status = (i2c0_reads_ / 8) % 16 == 0 ? 2 * (39 * 2.5 + 10) : 0.0;
  i2c0_busy_us_ += (base + status) * (1.0 + i2c_retry_rate);
  ++i2c0_reads_;
  masq_enc::EncReading & r = enc_r_[ch];
  if (enc_present_[ch]) {
    r.raw = as5600_raw(ch);
    r.status = 0x20;
    r.valid = true;
  } else {
    r.valid = false;
    ++r.i2c_errors;
  }
  return ch;
}

// ------------------------------------------------------------------ BMI088 fakes
void SimHal::spi_transfer(uint8_t * buf, size_t n)
{
  int dev = -1, low = 0;
  for (int d = 0; d < 6; ++d) {
    if (oe_ && !bit(sr_, fw::srbit::IMU_CS0 + d)) {dev = d; ++low;}
  }
  if (low != 1 || n == 0) {std::memset(buf, 0xFF, n); return;}   // no / several CS low: bus garbage
  const int imu = dev / 2;
  const bool acc = (dev % 2) == 0;
  if (!imu_present_[imu]) {std::memset(buf, 0xFF, n); return;}
  const uint8_t a = buf[0] & 0x7F;
  const bool rd = buf[0] & 0x80;
  // fresh data registers (gravity on z, small noise, so consecutive reads differ)
  const double g = 9.80665;
  auto put16 = [](uint8_t * r, int v) {r[0] = static_cast<uint8_t>(v & 0xFF); r[1] = static_cast<uint8_t>((v >> 8) & 0xFF);};
  const uint8_t ar = acc_regs_[imu][0x41];
  const double acc_lsb = (1 << (ar + 1)) * 1.5 * g / 32768.0;
  put16(&acc_regs_[imu][0x12], static_cast<int>(noise() * 20));
  put16(&acc_regs_[imu][0x14], static_cast<int>(noise() * 20));
  put16(&acc_regs_[imu][0x16], static_cast<int>(std::lround(g / acc_lsb + noise() * 20)));
  for (int i = 0; i < 3; ++i) {put16(&gyr_regs_[imu][0x02 + 2 * i], static_cast<int>(noise() * 8));}
  if (acc) {
    if (!acc_spi_mode_[imu]) {acc_spi_mode_[imu] = true; std::memset(buf, 0xFF, n); return;}   // first CS edge
    if (rd) {
      buf[1] = 0x00;   // dummy
      for (size_t i = 2; i < n; ++i) {buf[i] = acc_regs_[imu][(a + i - 2) & 0x7F];}
    } else if (n >= 2) {
      if (a == 0x7E && buf[1] == 0xB6) {
        std::memset(acc_regs_[imu], 0, sizeof(acc_regs_[imu]));
        acc_regs_[imu][0x00] = 0x1E;
        acc_regs_[imu][0x41] = 0x01;
        acc_spi_mode_[imu] = false;
      } else {
        acc_regs_[imu][a] = buf[1];
      }
    }
  } else {
    if (rd) {
      for (size_t i = 1; i < n; ++i) {buf[i] = gyr_regs_[imu][(a + i - 1) & 0x3F];}
    } else if (n >= 2) {
      if (a == 0x14 && buf[1] == 0xB6) {
        std::memset(gyr_regs_[imu], 0, sizeof(gyr_regs_[imu]));
        gyr_regs_[imu][0x00] = 0x0F;
      } else {
        gyr_regs_[imu][a & 0x3F] = buf[1];
      }
    }
  }
}

// ------------------------------------------------------------------ INA226 (Wire2)
bool SimHal::i2c2_write(uint8_t addr, const uint8_t * d, size_t n)
{
  if (addr != fw::INA226_ADDR || n != 3) {return false;}
  const uint16_t v = static_cast<uint16_t>((d[1] << 8) | d[2]);
  if (d[0] == 0x00) {ina_cfg_ = v;}
  if (d[0] == 0x05) {ina_cal_ = v;}
  return true;
}

bool SimHal::i2c2_read_reg(uint8_t addr, uint8_t reg, uint8_t * d, size_t n)
{
  if (addr != fw::INA226_ADDR || n != 2) {return false;}
  int v = 0;
  switch (reg) {
    case 0xFE: v = 0x5449; break;
    case 0xFF: v = 0x2260; break;
    case 0x00: v = ina_cfg_; break;
    case 0x05: v = ina_cal_; break;
    case 0x02: v = static_cast<int>(std::lround(vbat_ / 1.25e-3)); break;
    case 0x04: v = ina_cal_ ? static_cast<int>(std::lround(i_total_ / fw::INA226_I_LSB)) : 0; break;
    default: v = 0;
  }
  d[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
  d[1] = static_cast<uint8_t>(v & 0xFF);
  return true;
}

// ------------------------------------------------------------------ serial / persistence
size_t SimHal::serial_read(uint8_t * buf, size_t max)
{
  size_t n = 0;
  if (fd_ >= 0) {
    const ssize_t r = ::read(fd_, buf, max);
    n = r > 0 ? static_cast<size_t>(r) : 0;
  } else {
    while (n < max && !rx_.empty()) {buf[n++] = rx_.front(); rx_.pop_front();}
  }
  return rx_mute_ ? 0 : n;
}

size_t SimHal::serial_write(const uint8_t * d, size_t n)
{
  if (fd_ >= 0) {
    size_t off = 0;
    int spins = 0;
    while (off < n && spins < 1000) {
      const ssize_t w = ::write(fd_, d + off, n - off);
      if (w > 0) {off += static_cast<size_t>(w);} else {++spins; if (errno != EAGAIN) {break;}}
    }
    return off;
  }
  tx_.insert(tx_.end(), d, d + n);
  return n;
}

bool SimHal::persist_load(void * d, size_t n)
{
  if (!persist_file_.empty()) {
    FILE * f = std::fopen(persist_file_.c_str(), "rb");
    if (!f) {return false;}
    const size_t r = std::fread(d, 1, n, f);
    std::fclose(f);
    return r == n;
  }
  if (persist_.size() != n) {return false;}
  std::memcpy(d, persist_.data(), n);
  return true;
}

void SimHal::persist_store(const void * d, size_t n)
{
  ev("persist_store", static_cast<uint32_t>(n));
  if (!persist_file_.empty()) {
    FILE * f = std::fopen(persist_file_.c_str(), "wb");
    if (f) {std::fwrite(d, 1, n, f); std::fclose(f);}
    return;
  }
  persist_.assign(static_cast<const uint8_t *>(d), static_cast<const uint8_t *>(d) + n);
}

}  // namespace sim
