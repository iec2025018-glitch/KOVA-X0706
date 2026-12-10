// masqiller Teensy 4.1 firmware entry point: TeensyHal (the board side of fw::Hal) + interrupt wiring.
// All logic is in lib/masq_core (fw::Firmware), unit-tested on the host (test/host) and run in the SIL.
//
// Interrupt priorities (lower number = higher priority on the i.MX RT1062 NVIC, steps of 16):
//   E-stop GPIO CHANGE     IRQ_GPIO6789   0    PWM 0, EN/DIAG low, stepper EN off (direct GPIO)
//   tick 50 kHz            IRQ_PIT        16   StepGen DDA -> STEP pins; every 5th tick the 10 kHz wheel-encoder
//                                              poll; every 50th tick pends the control interrupt
//   control 1 kHz          IRQ_SOFTWARE   64   safety, wheel PI, stepper planners, FSM, STATE snapshot
//   USB / loop()           thread              frames, BMI088 x3, AS5600, INA226, EEPROM
// Why one PIT channel + a software IRQ: all IntervalTimers share IRQ_PIT on the Teensy 4 (one NVIC priority), so a
// separate 1 kHz IntervalTimer would block the step DDA for the whole control pass (~100 us). The control pass runs
// in IRQ_SOFTWARE (the Teensy Audio library's pattern) at a lower priority, preempted by the step tick.
#include <Arduino.h>
#include <EEPROM.h>
#include <IntervalTimer.h>
#include <SPI.h>
#include <Wire.h>

#include "as5600_bus.h"
#include "firmware.h"
#include "pins.h"

#ifndef MASQ_USE_PJRC_ENCODER
#include <QuadEncoder.h>   // vendored into lib/QuadEncoder (see BRINGUP.md: not bundled with Teensyduino)
#else
#include <Encoder.h>       // fallback: interrupt-driven PJRC Encoder (bundled with Teensyduino), ~1 us per edge
#endif

namespace
{

class TeensyHal : public fw::Hal
{
public:
  void begin()
  {
    // ---- outputs into their safe state FIRST (the external pull-ups / pull-downs held them until here)
    for (uint8_t k = 0; k < 4; ++k) {
      pinMode(pins::PWM[k], OUTPUT);
      digitalWriteFast(pins::PWM[k], LOW);
    }
    pinMode(pins::STEPPER_EN, OUTPUT);
    digitalWriteFast(pins::STEPPER_EN, STEPPER_EN_ACTIVE_LOW ? HIGH : LOW);   // drivers off
    for (uint8_t b = 0; b < 2; ++b) {
      pinMode(pins::ENDIAG[b], OUTPUT);
      digitalWriteFast(pins::ENDIAG[b], LOW);                                     // bridges off
    }
    pinMode(pins::SR_OE, OUTPUT);
    digitalWriteFast(pins::SR_OE, HIGH);                                          // 595 outputs Hi-Z
    pinMode(pins::SR_DATA, OUTPUT);
    pinMode(pins::SR_CLK, OUTPUT);
    pinMode(pins::SR_LATCH, OUTPUT);
    digitalWriteFast(pins::SR_CLK, LOW);
    digitalWriteFast(pins::SR_LATCH, LOW);
    for (uint8_t i = 0; i < 9; ++i) {
      pinMode(pins::STEP[i], OUTPUT);
      digitalWriteFast(pins::STEP[i], LOW);
      step_set_[i] = portSetRegister(pins::STEP[i]);
      step_clr_[i] = portClearRegister(pins::STEP[i]);
      step_mask_[i] = digitalPinToBitMask(pins::STEP[i]);
    }
    pinMode(pins::ESTOP, INPUT_PULLUP);
#ifdef MASQ_TIMING_PROBE
    pinMode(pins::TIMING_PROBE, OUTPUT);
#endif
    // ---- PWM: 20 kHz, 12 bit (pins 4, 5, 6, 9 are FlexPWM2: one frequency for the submodules used)
    analogWriteResolution(12);
    for (uint8_t k = 0; k < 4; ++k) {
      analogWriteFrequency(pins::PWM[k], 20000);
      analogWrite(pins::PWM[k], 0);
    }
    analogReadResolution(12);
    analogReadAveraging(4);
    // ---- wheel encoders
#ifndef MASQ_USE_PJRC_ENCODER
    for (uint8_t k = 0; k < 4; ++k) {
      enc_[k].setInitConfig();
      enc_[k].EncConfig.filterCount = 3;          // ~ 3 x 13 ns glitch filter on A/B
      enc_[k].EncConfig.filterSamplePeriod = 2;
      enc_[k].init();
    }
#endif
    // ---- buses
    SPI.begin();
    Wire2.begin();                                // INA226 (pins 24 SCL2 / 25 SDA2)
    Wire2.setClock(400000);
    as_ok_ = as_.begin(8, 400000);                // Wire (18/19) + TCA9548A reset (23): masq_steer_enc
  }

  // ---- fw::Hal
  uint32_t micros() override {return ::micros();}
  void crit_enter() override
  {
    uint32_t pm;
    __asm__ volatile("mrs %0, primask" : "=r"(pm)::"memory");
    __disable_irq();
    primask_ = pm;
  }
  void crit_exit() override
  {
    if (!(primask_ & 1)) {__enable_irq();}
  }
  int32_t enc_count(int k) override
  {
#ifndef MASQ_USE_PJRC_ENCODER
    return enc_[k].read();
#else
    return enc_[k].read();
#endif
  }
  float cs_volts(int k) override {return analogRead(pins::CS[k]) * (3.3f / 4095.0f);}
  float vbat_pin_volts() override {return analogRead(pins::VBAT) * (3.3f / 4095.0f);}
  bool endiag_high(int b) override
  {
    return endiag_released_ && digitalReadFast(pins::ENDIAG[b]) == HIGH;
  }
  void endiag_drive_low(bool low) override
  {
    for (uint8_t b = 0; b < 2; ++b) {
      if (low) {
        pinMode(pins::ENDIAG[b], OUTPUT);
        digitalWriteFast(pins::ENDIAG[b], LOW);
      } else {
        pinMode(pins::ENDIAG[b], INPUT);         // released: the Pololu board pulls EN/DIAG up, the VNH pulls it
      }                                          // low itself on a fault (read back by endiag_high)
    }
    endiag_released_ = !low;
  }
  void pwm(int k, float d) override
  {
    if (d < 0) {d = 0;}
    if (d > 1) {d = 1;}
    analogWrite(pins::PWM[k], static_cast<int>(d * 4095.0f + 0.5f));
  }
  void shift_out(uint32_t bits) override
  {
    // 24 bits MSB first into 3 x 74HC595 (bit 23 is the first one clocked, ends in the last chip's QH).
    // 74HC595 at 3.3 V: t_su / t_w ~ 25 ns -> 40 ns spacing.
    for (int b = 23; b >= 0; --b) {
      digitalWriteFast(pins::SR_DATA, (bits >> b) & 1u);
      delayNanoseconds(40);
      digitalWriteFast(pins::SR_CLK, HIGH);
      delayNanoseconds(40);
      digitalWriteFast(pins::SR_CLK, LOW);
    }
    digitalWriteFast(pins::SR_LATCH, HIGH);
    delayNanoseconds(40);
    digitalWriteFast(pins::SR_LATCH, LOW);
  }
  void shift_oe(bool en) override {digitalWriteFast(pins::SR_OE, en ? LOW : HIGH);}
  void step_pins(uint16_t m) override
  {
    for (uint8_t i = 0; i < 9; ++i) {
      if (m & (1u << i)) {*step_set_[i] = step_mask_[i];} else {*step_clr_[i] = step_mask_[i];}
    }
  }
  void stepper_enable(bool on) override
  {
    digitalWriteFast(pins::STEPPER_EN, (on != static_cast<bool>(STEPPER_EN_ACTIVE_LOW)) ? HIGH : LOW);
  }
  bool estop_open() override {return digitalReadFast(pins::ESTOP) == HIGH;}
  void spi_transfer(uint8_t * buf, size_t n) override
  {
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));   // BMI088: 10 MHz max, mode 0/3
    SPI.transfer(buf, n);
    SPI.endTransaction();
  }
  uint8_t enc_poll_next() override {return as_.poll_next();}
  masq_enc::EncReading enc_reading(uint8_t ch) override {return as_.reading(ch);}
  bool i2c2_write(uint8_t addr, const uint8_t * d, size_t n) override
  {
    Wire2.beginTransmission(addr);
    for (size_t i = 0; i < n; ++i) {Wire2.write(d[i]);}
    return Wire2.endTransmission() == 0;
  }
  bool i2c2_read_reg(uint8_t addr, uint8_t reg, uint8_t * d, size_t n) override
  {
    Wire2.beginTransmission(addr);
    Wire2.write(reg);
    if (Wire2.endTransmission(false) != 0) {return false;}
    if (Wire2.requestFrom(addr, static_cast<uint8_t>(n)) != n) {return false;}
    for (size_t i = 0; i < n; ++i) {d[i] = static_cast<uint8_t>(Wire2.read());}
    return true;
  }
  size_t serial_read(uint8_t * buf, size_t max) override
  {
    const int a = Serial.available();
    if (a <= 0) {return 0;}
    const size_t n = static_cast<size_t>(a) < max ? static_cast<size_t>(a) : max;
    return Serial.readBytes(reinterpret_cast<char *>(buf), n);
  }
  size_t serial_write(const uint8_t * d, size_t n) override {return Serial.write(d, n);}
  size_t serial_room() override
  {
    const int r = Serial.availableForWrite();
    return r > 0 ? static_cast<size_t>(r) : 0;
  }
  bool persist_load(void * d, size_t n) override
  {
    uint8_t * p = static_cast<uint8_t *>(d);
    for (size_t i = 0; i < n; ++i) {p[i] = EEPROM.read(static_cast<int>(i));}
    return true;                                  // validity: magic + CRC32 checked by the firmware
  }
  void persist_store(const void * d, size_t n) override
  {
    const uint8_t * p = static_cast<const uint8_t *>(d);
    for (size_t i = 0; i < n; ++i) {EEPROM.update(static_cast<int>(i), p[i]);}   // only changed bytes are written
  }
  void timing_probe(bool on) override
  {
#ifdef MASQ_TIMING_PROBE
    digitalWriteFast(pins::TIMING_PROBE, on ? HIGH : LOW);
#else
    (void)on;
#endif
  }
  void delay_us(uint32_t us) override {delayMicroseconds(us);}

  bool as5600_ok() const {return as_ok_;}

private:
#ifndef MASQ_USE_PJRC_ENCODER
  QuadEncoder enc_[4] = {
    QuadEncoder(1, pins::ENC_A[0], pins::ENC_B[0], 1), QuadEncoder(2, pins::ENC_A[1], pins::ENC_B[1], 1),
    QuadEncoder(3, pins::ENC_A[2], pins::ENC_B[2], 1), QuadEncoder(4, pins::ENC_A[3], pins::ENC_B[3], 1)};
#else
  Encoder enc_[4] = {
    Encoder(pins::ENC_A[0], pins::ENC_B[0]), Encoder(pins::ENC_A[1], pins::ENC_B[1]),
    Encoder(pins::ENC_A[2], pins::ENC_B[2]), Encoder(pins::ENC_A[3], pins::ENC_B[3])};
#endif
  masq_enc::As5600Bus as_;
  bool as_ok_ = false;
  bool endiag_released_ = false;
  uint32_t primask_ = 0;
  volatile uint32_t * step_set_[9] = {};
  volatile uint32_t * step_clr_[9] = {};
  uint32_t step_mask_[9] = {};
};

TeensyHal g_hal;
fw::Firmware g_fw(g_hal);
IntervalTimer g_tick_timer;
constexpr uint32_t POLL_DIV = fw::STEP_TICK_HZ / fw::POLL_HZ;       // 5
constexpr uint32_t CTL_DIV = fw::STEP_TICK_HZ / fw::CONTROL_HZ;     // 50
uint32_t g_tick = 0;

void on_estop() {g_fw.isr_estop();}
void on_tick()
{
  g_fw.isr_step();
  ++g_tick;
  if (g_tick % POLL_DIV == 0) {g_fw.isr_poll();}
  if (g_tick % CTL_DIV == 0) {NVIC_SET_PENDING(IRQ_SOFTWARE);}
}
void on_control() {g_fw.isr_control();}

}  // namespace

void setup()
{
  g_hal.begin();          // safe pin states, buses
  Serial.begin(921600);   // USB CDC: the baud rate is ignored
  g_fw.begin();           // 595 safe latch -> /OE, EEPROM, axes, BMI088 x3, INA226
  attachInterrupt(digitalPinToInterrupt(pins::ESTOP), on_estop, CHANGE);
  NVIC_SET_PRIORITY(IRQ_GPIO6789, 0);
  attachInterruptVector(IRQ_SOFTWARE, on_control);
  NVIC_SET_PRIORITY(IRQ_SOFTWARE, 64);
  NVIC_ENABLE_IRQ(IRQ_SOFTWARE);
  g_tick_timer.priority(16);
  g_tick_timer.begin(on_tick, 1000000.0f / fw::STEP_TICK_HZ);
  if (g_hal.estop_open()) {g_fw.isr_estop();}   // pressed at power-up
}

void loop()
{
  g_fw.loop();
}
