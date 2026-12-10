// Minimal Arduino stubs for the host syntax check of as5600_bus.cpp (types only, never linked).
#pragma once
#include <stdint.h>
#define OUTPUT 1
#define LOW 0
#define HIGH 1
void pinMode(uint8_t, uint8_t);
void digitalWriteFast(uint8_t, uint8_t);
void delayMicroseconds(uint32_t);
