// Minimal Teensyduino (Teensy 4.1) API stubs for the host syntax check of src/main.cpp: declarations only,
// never linked. Signatures follow cores/teensy4.
#pragma once
#include <stddef.h>
#include <stdint.h>
#define LOW 0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 4
#define IRQ_GPIO6789 157
#define IRQ_SOFTWARE 70
void pinMode(uint8_t pin, uint8_t mode);
void digitalWriteFast(uint8_t pin, uint8_t v);
uint8_t digitalReadFast(uint8_t pin);
int analogRead(uint8_t pin);
void analogWrite(uint8_t pin, int v);
void analogWriteFrequency(uint8_t pin, float hz);
void analogWriteResolution(unsigned bits);
void analogReadResolution(unsigned bits);
void analogReadAveraging(unsigned n);
uint32_t micros();
void delayMicroseconds(uint32_t us);
void delayNanoseconds(uint32_t ns);
volatile uint32_t * portSetRegister(uint8_t pin);
volatile uint32_t * portClearRegister(uint8_t pin);
uint32_t digitalPinToBitMask(uint8_t pin);
int digitalPinToInterrupt(uint8_t pin);
void attachInterrupt(uint8_t pin, void (*fn)(), int mode);
void attachInterruptVector(int irq, void (*fn)());
void NVIC_SET_PRIORITY(int irq, uint8_t prio);
void NVIC_ENABLE_IRQ(int irq);
void NVIC_SET_PENDING(int irq);
void __disable_irq();
void __enable_irq();
class usb_serial_class
{
public:
  void begin(uint32_t);
  int available();
  size_t readBytes(char * buf, size_t n);
  size_t write(const uint8_t * d, size_t n);
  int availableForWrite();
};
extern usb_serial_class Serial;
