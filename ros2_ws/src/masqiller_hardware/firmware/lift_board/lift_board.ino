// masqiller lift board SKELETON: ESP32-WROOM-32 DevKit (not WROVER: GPIO16/17 are used), 4 DC lift legs.
// NOT TESTED ON HARDWARE, NOT COMPILED FOR ESP32 (no toolchain on the dev laptop); lift_core.h is host-tested.
// Needs Arduino-ESP32 core 3.x and the ESP32Encoder library. Only for the 25GA-370 lift option; with NEMA17 lifts
// the Teensy does the lifts and this board is not needed. The ros2_control plugin does NOT speak this board's
// protocol yet.
//
// Drivers: 4 x DRV8871 (IN1/IN2), motor supply from the contactor (E-stop) rail, ILIM about 2 A (32 kOhm).
// Serial 115200, newline ended:  H = home all | P a b c d = targets mm (FL FR RL RR) | C = clear faults | K = keepalive
// Any line keeps the board alive; 500 ms of silence stops the motors.
#include <ESP32Encoder.h>
#include "lift_core.h"

const uint8_t IN1[4] = {16, 18, 21, 23};
const uint8_t IN2[4] = {17, 19, 22, 25};
const uint8_t ENC_A[4] = {26, 32, 13, 4};
const uint8_t ENC_B[4] = {27, 33, 14, 5};
const uint8_t LIMIT[4] = {34, 35, 36, 39};   // input-only pins: EXTERNAL 10 kOhm pull-up to 3.3 V each, NC to GND
const uint8_t ESTOP = 15;                    // sense only, NC to GND, LOW = run
ESP32Encoder enc[4];
lift::Leg leg[4];
uint32_t last_rx = 0, last_us = 0, last_tx = 0;
bool seen = false;

void drive(int k, float u)
{
  const int d = static_cast<int>(fabsf(u) * 1023);
  if (u > 0) {ledcWrite(IN1[k], d); ledcWrite(IN2[k], 0);} else if (u < 0) {ledcWrite(IN1[k], 0); ledcWrite(IN2[k], d);}
  else {ledcWrite(IN1[k], 1023); ledcWrite(IN2[k], 1023);}   // brake
}

void setup()
{
  Serial.begin(115200);
  pinMode(ESTOP, INPUT_PULLUP);
  for (int k = 0; k < 4; ++k) {
    ledcAttach(IN1[k], 20000, 10); ledcAttach(IN2[k], 20000, 10);
    drive(k, 0);
    pinMode(LIMIT[k], INPUT);
    enc[k].attachFullQuad(ENC_A[k], ENC_B[k]);
  }
  last_us = micros();
}

void loop()
{
  static String line;
  bool got = false;
  while (Serial.available() && !got) {          // never block: collect characters until a newline
    const char ch = Serial.read();
    if (ch == '\n') {got = true;} else if (line.length() < 64) {line += ch;}
  }
  if (got) {
    const String s = line;
    line = "";
    last_rx = millis(); seen = true;
    if (s.startsWith("H")) {for (int k = 0; k < 4; ++k) {leg[k].home(digitalRead(LIMIT[k]));}}
    if (s.startsWith("C")) {for (auto & l : leg) {l.clear();}}
    float t[4];
    if (sscanf(s.c_str(), "P %f %f %f %f", &t[0], &t[1], &t[2], &t[3]) == 4) {
      for (int k = 0; k < 4; ++k) {leg[k].set_target(t[k]);}
    }
  }
  const uint32_t now = micros();
  if (now - last_us < 2000) {return;}
  const float dt = (now - last_us) * 1e-6f;
  last_us = now;
  const bool en = seen && millis() - last_rx < 500 && digitalRead(ESTOP) == LOW;
  for (int k = 0; k < 4; ++k) {
    drive(k, leg[k].step(dt, static_cast<long>(enc[k].getCount()), digitalRead(LIMIT[k]), en));
  }
  if (millis() - last_tx >= 100) {
    last_tx = millis();
    for (auto & l : leg) {Serial.printf("%.1f,%u,%u ", l.mm(), static_cast<unsigned>(l.state()), static_cast<unsigned>(l.fault()));}
    Serial.println();
  }
}
