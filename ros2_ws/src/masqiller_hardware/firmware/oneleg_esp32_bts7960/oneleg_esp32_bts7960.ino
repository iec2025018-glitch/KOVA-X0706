// One-leg rig: DRIVE motor current-limit / stall-cutoff TEST sketch (ESP32 + BTS7960 + GM37-555). 31 Dec 2026.
// Our own test code, separate from the partner's manual sketch; pins for drive / encoder are the manual's.
// UNVERIFIED ON HARDWARE. Wheel OFF THE GROUND for the first runs. Serial 115200:
//   f <percent> forward | r <percent> reverse | s stop | a  print raw IS voltages
// BEFORE WIRING R_IS / L_IS to the ESP32:
//   1. Measure the module's IS resistor to GND (power off). This sketch assumes 1 kohm (IS_OHM).
//      A 10 kohm module would put up to 7 V on the pin: add 1.1 kohm from IS to GND first.
//   2. On a protection fault the BTS7960 drives IS with a few mA: put 1 kohm in series and clamp to 3.3 V.
//   3. Calibrate KILIS: hold a known current (multimeter in series, 1 to 2 A) and set KILIS = I_meter * IS_OHM / V_IS.
//      The data sheet typical is 8500 with a very wide spread (roughly +-40 %), so this step is required.
#include "current_guard.h"

const int RPWM = 25, LPWM = 26, DRIVE_EN = 19;
const int ENC_A = 34, ENC_B = 35;
const int R_IS = 36, L_IS = 39;          // ADC1 pins the manual leaves free
const int ESTOP = 4;                     // NC push button from GPIO4 (free in the manual) to GND: LOW = run, open/pressed/broken = stop
const uint32_t CMD_TIMEOUT_MS = 10000;   // motor stops if nothing is typed for this long (type the command again)
const float IS_OHM = 1000.0f;            // MEASURE
const float KILIS = 8500.0f;             // CALIBRATE
const int MAX_PERCENT = 50;

volatile long driveCount = 0;
void IRAM_ATTR onEnc() {driveCount += digitalRead(ENC_B) ? -1 : 1;}

CurrentGuard guard;
float cmd = 0.0f, amps = 0.0f;
uint32_t lastMs = 0, printMs = 0, lastCmdMs = 0;

float readAmps(int pin) {return analogReadMilliVolts(pin) * 0.001f / IS_OHM * KILIS;}

void apply(float duty) {
  const int pwm = (int)(fabsf(duty) * 255.0f);
  ledcWrite(RPWM, duty > 0 ? pwm : 0);
  ledcWrite(LPWM, duty < 0 ? pwm : 0);
}

void setup() {
  pinMode(DRIVE_EN, OUTPUT);
  digitalWrite(DRIVE_EN, LOW);
  pinMode(ESTOP, INPUT_PULLUP);
  ledcAttach(RPWM, 20000, 8);
  ledcAttach(LPWM, 20000, 8);
  apply(0);
  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A), onEnc, RISING);
  Serial.begin(115200);
  digitalWrite(DRIVE_EN, HIGH);
  Serial.println("guard ready: f <pct> | r <pct> | s | a");
}

void loop() {
  if (Serial.available()) {
    const char ch = Serial.read();
    lastCmdMs = millis();
    if (ch == 's') {cmd = 0;}
    if (ch == 'f' || ch == 'r') {
      const long n = Serial.parseInt();             // constrain() is a macro: parse once, into a variable
      const int p = constrain(n, 0, MAX_PERCENT);
      cmd = (ch == 'f' ? p : -p) / 100.0f;
    }
    if (ch == 'a') {Serial.printf("R_IS %u mV, L_IS %u mV\n", analogReadMilliVolts(R_IS), analogReadMilliVolts(L_IS));}
  }
  const uint32_t now = millis();
  if (digitalRead(ESTOP) != LOW || now - lastCmdMs > CMD_TIMEOUT_MS) {cmd = 0;}
  if (now - lastMs >= 2) {
    const uint32_t dt = now - lastMs;
    lastMs = now;
    amps = max(readAmps(R_IS), readAmps(L_IS));     // IS sees the high-side current of the driven half
    const GuardFault before = guard.fault();
    apply(guard.step(dt, cmd, amps, driveCount));
    if (guard.fault() != before && guard.fault() != GUARD_OK) {
      Serial.printf("TRIP %d (1 peak, 2 I2t, 3 stall) at %.1f A: send s\n", guard.fault(), amps);
    }
  }
  if (now - printMs >= 500 && cmd != 0) {
    printMs = now;
    Serial.printf("duty %.2f  %.2f A  scale %.2f  count %ld  fault %d\n", cmd, amps, guard.scale(), driveCount, guard.fault());
  }
}
