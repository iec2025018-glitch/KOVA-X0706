// masqiller firmware hardware abstraction. The whole firmware logic (firmware.cpp and everything it uses) talks to
// the board only through this interface, so the SAME code runs on the Teensy (src/main.cpp: TeensyHal) and on the
// host (test/host: unit tests, sil/fw_sil: software-in-the-loop against the ROS hardware plugin over a pty).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "as5600_bus.h"   // masq_enc::EncReading (agent 106's library, host-safe part)

namespace fw
{

class Hal
{
public:
  virtual ~Hal() = default;
  // ---- time / concurrency
  virtual uint32_t micros() = 0;
  virtual void crit_enter() = 0;            // disable interrupts (nesting not needed: never nested in firmware.cpp)
  virtual void crit_exit() = 0;
  // ---- wheels (VNH5019)
  virtual int32_t enc_count(int k) = 0;     // raw quadrature count of wheel k (hardware counter)
  virtual float cs_volts(int k) = 0;        // CS pin voltage
  virtual float vbat_pin_volts() = 0;       // VBAT pin voltage (before the divider factor)
  virtual bool endiag_high(int board) = 0;  // EN/DIAG line of VNH board 0 (FL FR) / 1 (RL RR): low = fault/disabled
  virtual void endiag_drive_low(bool low) = 0;   // true: pull both EN/DIAG lines low (bridges off); false: release
  virtual void pwm(int k, float duty01) = 0;     // PWM magnitude 0..1 on wheel k's PWM pin
  // ---- 74HC595 chain (DIR, INA/INB, IMU CS, LED): shift 24 bits and latch; /OE
  virtual void shift_out(uint32_t bits) = 0;
  virtual void shift_oe(bool enable) = 0;   // true: /OE low (outputs driven); false: Hi-Z (pull-ups / pull-downs)
  // ---- steppers
  virtual void step_pins(uint16_t high_mask) = 0;   // STEP level of the 9 axes for this DDA tick (1 = high)
  virtual void stepper_enable(bool on) = 0;         // common EN (polarity handled by the HAL, STEPPER_EN_ACTIVE_LOW)
  // ---- E-stop sense (NC loop: true = open = stop)
  virtual bool estop_open() = 0;
  // ---- SPI0 (CS is selected by the caller through the 595)
  virtual void spi_transfer(uint8_t * buf, size_t n) = 0;
  // ---- AS5600 x8 behind the TCA9548A (masq_steer_enc As5600Bus on the Teensy)
  virtual uint8_t enc_poll_next() = 0;               // read the next mux channel, return its index
  virtual masq_enc::EncReading enc_reading(uint8_t ch) = 0;
  // ---- Wire2: INA226
  virtual bool i2c2_write(uint8_t addr, const uint8_t * d, size_t n) = 0;
  virtual bool i2c2_read_reg(uint8_t addr, uint8_t reg, uint8_t * d, size_t n) = 0;
  // ---- USB serial
  virtual size_t serial_read(uint8_t * buf, size_t max) = 0;
  virtual size_t serial_write(const uint8_t * d, size_t n) = 0;
  virtual size_t serial_room() = 0;
  // ---- persistence (EEPROM emulation on the Teensy, a file in the SIL)
  virtual bool persist_load(void * d, size_t n) = 0;
  virtual void persist_store(const void * d, size_t n) = 0;
  // ---- debug
  virtual void timing_probe(bool) {}
  virtual void delay_us(uint32_t) {}
};

// RAII critical section
class Crit
{
public:
  explicit Crit(Hal & h) : h_(h) {h_.crit_enter();}
  ~Crit() {h_.crit_exit();}
  Crit(const Crit &) = delete;
  Crit & operator=(const Crit &) = delete;

private:
  Hal & h_;
};

}  // namespace fw
