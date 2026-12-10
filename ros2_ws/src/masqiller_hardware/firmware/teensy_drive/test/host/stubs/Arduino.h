// Minimal Arduino / Teensyduino stand-in so src/main.cpp can be syntax-checked on the host (g++ -fsyntax-only).
// It is NOT an emulator: nothing here runs.
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <algorithm>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 4
using std::max;
using std::min;
template<class T> T constrain(T v, T lo, T hi) {return v < lo ? lo : (v > hi ? hi : v);}
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWriteFast(uint8_t, uint8_t) {}
inline int digitalReadFast(uint8_t) {return 0;}
inline void analogWrite(uint8_t, int) {}
inline void analogWriteFrequency(uint8_t, float) {}
inline void analogWriteResolution(int) {}
inline void analogReadResolution(int) {}
inline void analogReadAveraging(int) {}
inline int analogRead(uint8_t) {return 0;}
inline uint32_t millis() {return 0;}
inline uint32_t micros() {return 0;}
inline void noInterrupts() {}
inline void interrupts() {}
inline int digitalPinToInterrupt(uint8_t p) {return p;}
inline void attachInterrupt(int, void (*)(), int) {}
struct SerialStub
{
  void begin(long) {}
  int available() {return 0;}
  int read() {return -1;}
  size_t write(const uint8_t *, size_t n) {return n;}
};
static SerialStub Serial;
