// masqiller wheel-speed controller, 4 wheels, Teensy 4.1 (i.MX RT1062) + 2 x Pololu Dual VNH5019.
//
// *** REFERENCE CODE, UNTESTED ON HARDWARE. *** Written against Teensyduino 1.59 + QuadEncoder (mjs513) +
// micro_ros_arduino (humble). It mirrors WheelPI in ../../wheelsim.py, where the gains were tuned offline
// (../../tune.py, ../../RESULTS.md). Bench-check every pin, sign and scale before the wheels touch the floor.
//
// Per wheel:   hardware quadrature decoder (ENC1..4, x4, no ISR load), polled at 10 kHz for edge timestamps
//              -> M/T speed over >= 4 counts (one Hall cycle; cancels uneven Hall edges)
//              -> PI on speed + feed-forward (back-EMF + R * (I0 + friction + J * accel)) + clamping
//                 anti-windup, battery-voltage compensation, braking-branch gain schedule, low/high-speed gain sets
//              -> VNH5019 INA / INB (direction) + PWM (20 kHz, 12 bit), CS (current sense), EN/DIAG (fault)
// Brake vs coast: the PWM pin drives the VNH5019 in sign-magnitude with BRAKE-TO-GND in the PWM off phase
//   (INA != INB, PWM low -> both low-side MOSFETs on). Why: the average motor voltage is then duty * V_batt
//   whatever the current (the linear plant the gains were tuned on); the current stays continuous; the motor can
//   brake (decelerating, driving downhill) without a mode switch. Coast (fast decay through the body diodes)
//   makes the duty -> voltage gain load-dependent and gives no braking. Zero command / timeout: INA = INB = 0
//   (brake to GND: dynamic braking, the robot creeps instead of rolling away on a slope). EN/DIAG is used only as
//   the fault input (and could be pulled low for a deliberate coast, e.g. pushing the robot by hand).
//
// Wiring notes (verify!):
//   - Teensy 4.1 pins are 3.3 V only, NOT 5 V tolerant: power the VNH5019 logic (VDD) and the JGB37 Hall encoders
//     from 3.3 V so the EN/DIAG pull-ups and the encoder pull-ups do not put 5 V on the Teensy.
//   - Encoder pins must be XBAR-capable for QuadEncoder (check the table in the QuadEncoder README for T4.1).
//   - CS: 0.14 V/A; add ~1 uF from CS to GND (with the board's 1.5 k ~1.5 ms) to average the 20 kHz PWM.
//     CS mirrors the HIGH-SIDE current only: it reads ~|duty * I| while driving and ~0 while the motor brakes.
//   - Battery: divider 100k / 33k (12.6 V -> 3.13 V) into VBAT_PIN.

#include <Arduino.h>
#include <IntervalTimer.h>
#include <QuadEncoder.h>
#include "gains.h"

#ifndef USE_MICRO_ROS
#define USE_MICRO_ROS 0          // 1: micro-ROS over USB serial (needs micro_ros_arduino); 0: text protocol stub
#endif
#if USE_MICRO_ROS
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float64_multi_array.h>
#endif

// ------------------------------------------------------------------------------------------------ configuration
static const int NW = 4;                       // FL FR RL RR (same order as /wheel_controller/commands)
struct WheelPins { uint8_t encA, encB, ina, inb, pwm, cs, endiag; int8_t dir; };
static const WheelPins PINS[NW] = {
  // encA encB  INA  INB  PWM  CS   EN/DIAG  dir (+1 / -1: make + = forward for this wheel)
  {   0,   1,   24,  25,   4,  A0,  38,  +1 },
  {   2,   3,   26,  27,   5,  A1,  39,  -1 },
  {  30,  31,   28,  29,   6,  A2,  40,  +1 },
  {  36,  37,   34,  35,   9,  A3,  41,  -1 },
};
static const uint8_t VBAT_PIN = A8;            // pin 22
static const float VBAT_DIV = (100.0f + 33.0f) / 33.0f;
static const float CS_V_PER_A = 0.14f;
static const int PWM_BITS = 12;                // 20 kHz on FlexPWM (150 MHz / 20 kHz = 7500 counts > 4096)
static const float PWM_HZ = 20000.0f;
static const float POLL_HZ = 10000.0f;         // encoder counter polling for edge timestamps (MT method)
static const float SLEW = 18.75f;              // rad/s^2: firmware slew of the command (1.25 x the Nav2 0.6 m/s^2)
static const float CMD_TIMEOUT_S = 0.5f;
static const float A_REF_TAU = 0.02f;          // s, acceleration feed-forward filter
static const float VBAT_CUTOFF = 9.9f;         // 3.3 V/cell, held 1 s -> latch off
static const float W_LIMIT = 9.0f;             // rad/s command clamp (0.36 m/s)

// ------------------------------------------------------------------------------------------------ encoders
QuadEncoder enc0(1, PINS[0].encA, PINS[0].encB, 0);
QuadEncoder enc1(2, PINS[1].encA, PINS[1].encB, 0);
QuadEncoder enc2(3, PINS[2].encA, PINS[2].encB, 0);
QuadEncoder enc3(4, PINS[3].encA, PINS[3].encB, 0);
QuadEncoder *ENC[NW] = {&enc0, &enc1, &enc2, &enc3};

// edge records written by the 10 kHz poll ISR: (time [us], count) each time a counter changed
static const int REC = 64;                     // > counts in the 8 ms window at top speed (107 rpm: ~24)
struct EdgeRing { volatile uint32_t t[REC]; volatile int32_t c[REC]; volatile uint32_t head; volatile int32_t last; };
static EdgeRing ring[NW];

static inline uint32_t now_us() { return micros(); }

void poll_isr() {                                // ~0.3 us per wheel
  uint32_t t = now_us();
  for (int k = 0; k < NW; k++) {
    int32_t c = ENC[k]->read();
    if (c != ring[k].last) {
      uint32_t h = (ring[k].head + 1) % REC;
      ring[k].t[h] = t; ring[k].c[h] = c; ring[k].head = h; ring[k].last = c;
    }
  }
}

// M/T speed [rad/s at the wheel]: counts over the window between the newest record and the newest older
// record that is a whole number of Hall cycles (multiple of 4 counts: cancels the uneven Hall edges), >= MIN_COUNTS
// and >= MIN_SPAN_US away (8 ms: the 100 us timestamp quantum stays ~1 %); bounded by 1 count / age when edges stop.
static const int MIN_COUNTS = 4;
static const uint32_t MIN_SPAN_US = 8000, MAX_AGE_US = 250000;
float speed_mt(int k, uint32_t t_now) {
  uint32_t ts[REC]; int32_t cs[REC]; uint32_t h;
  noInterrupts();                                // copy the ring (the poll ISR has higher priority)
  h = ring[k].head;
  for (int j = 0; j < REC; j++) { ts[j] = ring[k].t[j]; cs[j] = ring[k].c[j]; }
  interrupts();
  uint32_t tl = ts[h]; int32_t cl = cs[h];
  uint32_t age = t_now - tl;
  if (age > MAX_AGE_US) return 0.0f;
  int ref = -1, oldest = -1;
  for (int n = 1; n < REC; n++) {
    int j = (int)((h + REC - n) % REC);
    uint32_t span = tl - ts[j];
    if (span > MAX_AGE_US || ts[j] == 0) break;
    if (span > 0) oldest = j;
    int32_t dc = abs(cl - cs[j]);
    if (dc >= MIN_COUNTS && (dc & 3) == 0 && span >= MIN_SPAN_US) { ref = j; break; }
  }
  if (ref < 0) ref = oldest;
  if (ref < 0) return 0.0f;
  const float rad_per_count = 2.0f * PI / (44.0f * MOTOR.ratio);
  float w = (float)(cl - cs[ref]) * rad_per_count / ((float)(tl - ts[ref]) * 1e-6f);
  if (age > 0) {
    float bound = 1.25f * rad_per_count / ((float)age * 1e-6f);   // 1.25: widest uneven Hall gap ~1.11 counts
    if (fabsf(w) > bound) w = copysignf(bound, w);
  }
  return w;
}

// ------------------------------------------------------------------------------------------------ controller
struct WheelState {
  float ref_s = 0, a_ref = 0, I = 0, u = 0, duty = 0, w = 0, w_prev = 0, i_meas = 0, tau_hat = 0;
  bool fault = false;
};
static WheelState W[NW];
static volatile float cmd[NW] = {0, 0, 0, 0};
static volatile uint32_t cmd_ms = 0;
static volatile float duty_override[NW] = {NAN, NAN, NAN, NAN};   // ID mode: open-loop duty
static float vbat_f = 11.1f; static uint32_t low_since = 0; static bool latched_off = false;
static const float T = 1.0f / LOOP_HZ;

static inline float i_for_torque(float tau, float w) {   // gearbox: eta while driving, 1/eta while back-driven
  return (tau * w >= 0) ? tau / (MOTOR.Ko * MOTOR.eta) : tau * MOTOR.eta / MOTOR.Ko;
}

void set_output(int k, float duty) {
  const WheelPins &p = PINS[k];
  float d = duty * p.dir;
  uint32_t q = (uint32_t)lroundf(fminf(fabsf(d), 1.0f) * ((1 << PWM_BITS) - 1));
  if (q == 0) {                                  // brake to GND
    digitalWriteFast(p.ina, LOW); digitalWriteFast(p.inb, LOW); analogWrite(p.pwm, 0); return;
  }
  digitalWriteFast(p.ina, d > 0 ? HIGH : LOW);
  digitalWriteFast(p.inb, d > 0 ? LOW : HIGH);
  analogWrite(p.pwm, q);                         // PWM low phase = brake to GND (slow decay)
}
// L298N comparison build (DRIVER_VNH5019 0): wire IN1 -> INA pin, IN2 -> INB pin, ENA -> PWM pin. Caveat: with
// PWM on ENA the L298N off phase is COAST (fast decay through the external diodes), not brake: the duty -> voltage
// gain then depends on the load (discontinuous current at light load). For the linear, brake-mode behaviour the
// gains assume, tie ENA high and PWM IN1 (forward, IN2 low) or IN2 (reverse, IN1 low) instead (not implemented).

void control_isr() {
  uint32_t t_now = now_us();
  // battery (ADC 12 bit, 20 ms filter); cut-off latch
  float vb = analogRead(VBAT_PIN) * (3.3f / 4095.0f) * VBAT_DIV;
  vbat_f += T / (0.02f + T) * (vb - vbat_f);
  if (vbat_f < VBAT_CUTOFF) { if (!low_since) low_since = millis(); else if (millis() - low_since > 1000) latched_off = true; }
  else low_since = 0;
  bool timeout = (millis() - cmd_ms) > (uint32_t)(CMD_TIMEOUT_S * 1000);
  float v_av = fmaxf((VCOMP ? vbat_f : V_NOM) - MOTOR.Vd0, 1.0f);
  for (int k = 0; k < NW; k++) {
    WheelState &s = W[k];
    s.w = speed_mt(k, t_now) * PINS[k].dir;
    float acc = (s.w - s.w_prev) / T;
    // current sense: CS ~ |duty * I| while driving -> |I| = CS / |duty|, sign of the drive. The CS mirrors the
    // high-side MOSFET only: while the model says the motor brakes (current against the drive) use the model current
    float cs = analogRead(PINS[k].cs) * (3.3f / 4095.0f) / CS_V_PER_A;
    s.i_meas = (fabsf(s.duty) > 0.05f) ? copysignf(cs / fabsf(s.duty), s.duty) : 0.0f;
    float i_mod = (s.duty * fmaxf(vbat_f - MOTOR.Vd0, 0.0f) - MOTOR.Ko * s.w) / MOTOR.R;
    float i_use = (DRIVER_VNH5019 && i_mod * s.duty > 0) ? s.i_meas : i_mod;   // L298N build: model only
    float tm = MOTOR.Ko * i_use * ((i_use * s.w >= 0) ? MOTOR.eta : 1.0f / MOTOR.eta);
    s.tau_hat += T / (DOB_TAU + T) * (tm - MOTOR.J * acc - s.tau_hat);   // load torque estimate (published)
    s.fault = digitalReadFast(PINS[k].endiag) == LOW;
    if (latched_off || s.fault) { s.I = 0; s.duty = 0; s.ref_s = 0; set_output(k, 0); continue; }
    if (!isnan(duty_override[k])) { s.duty = duty_override[k]; set_output(k, s.duty); s.w_prev = s.w; continue; }
    // command: timeout -> 0; slew limiter -> acceleration feed-forward
    float target = timeout ? 0.0f : constrain(cmd[k], -W_LIMIT, W_LIMIT);
    float r_prev = s.ref_s;
    s.ref_s += constrain(target - s.ref_s, -SLEW * T, SLEW * T);
    // acceleration FF from the slew, low-passed over ~2 command periods (20 ms at 100 Hz commands): the command
    // staircase makes the raw slew rate alternate between the limit and 0
    s.a_ref += T / (A_REF_TAU + T) * ((s.ref_s - r_prev) / T - s.a_ref);
    float a_ref = s.a_ref;
    float sgn = s.ref_s > 1e-3f ? 1.0f : (s.ref_s < -1e-3f ? -1.0f : 0.0f);
    // feed-forward [V]: back-EMF + R * (I0 + (rolling friction + J * accel) / (Ko eta))
    float tau_ff = sgn * TAU_ROLL_FF + MOTOR.J * a_ref;
    float u = MOTOR.Ko * s.ref_s + MOTOR.R * (MOTOR.I0 * sgn + i_for_torque(tau_ff, s.ref_s));
    // current-sense load feed-forward, only for loads that oppose the commanded motion (uphill, kerb); assisting
    // loads (downhill) back-drive the motor, where the CS is blind and the 1/eta jump made it chatter in the sim
    if (DOB_GAIN > 0 && sgn != 0) u += DOB_GAIN * MOTOR.R * sgn * fmaxf(sgn * s.tau_hat - TAU_ROLL_FF, 0.0f) / (MOTOR.Ko * MOTOR.eta);
    // PI gains: low-speed set below W_BLEND_LO, high-speed set above W_BLEND_HI (|ref|), linear blend between
    // (the integrator is in volts, so the blend is bumpless)
    float x = constrain((fabsf(s.ref_s) - W_BLEND_LO) / (W_BLEND_HI - W_BLEND_LO), 0.0f, 1.0f);
    float Kp = GAINS_LO.Kp + x * (GAINS_HI.Kp - GAINS_LO.Kp);
    float Ki = GAINS_LO.Ki + x * (GAINS_HI.Ki - GAINS_LO.Ki);
    // braking-branch schedule: while the motor is back-driven (model current opposes the speed) the gearbox
    // multiplies the motor torque by 1/eta instead of eta -> loop gain x 1/eta^2: scale the PI by eta^2
    float e = s.ref_s - s.w;
    float g = 1.0f;
    if (BRAKE_SCALE != 1.0f) {
      float i_est = (s.u - MOTOR.Ko * s.w) / MOTOR.R;
      if (i_est * s.w < 0 && fabsf(s.w) > 0.2f) g = BRAKE_SCALE;
    }
    u += g * Kp * e + s.I;                       // setpoint weight b = 1 (FF carries the reference)
    float duty = u / v_av;
    float ds = constrain(duty, -1.0f, 1.0f);
    // anti-windup by conditional integration (clamping): freeze I while the duty is saturated and the error
    // pushes further into saturation (beat back-calculation with Tt = Kp/Ki in the simulator, RESULTS.md)
    if (!((duty > 1.0f && e > 0) || (duty < -1.0f && e < 0))) s.I += T * g * Ki * e;
    s.duty = ds; s.u = ds * v_av; s.w_prev = s.w;
    set_output(k, ds);
  }
}

// ------------------------------------------------------------------------------------------------ comms
IntervalTimer pollTimer, ctrlTimer;

#if USE_MICRO_ROS
rcl_subscription_t sub; rcl_publisher_t pub; rclc_executor_t exec_; rclc_support_t support; rcl_allocator_t alloc;
rcl_node_t node; std_msgs__msg__Float64MultiArray msg_in, msg_out;
static double in_buf[NW], out_buf[4 * NW + 2];
void cmd_cb(const void *m) {
  const std_msgs__msg__Float64MultiArray *a = (const std_msgs__msg__Float64MultiArray *)m;
  if (a->data.size < NW) return;
  noInterrupts(); for (int k = 0; k < NW; k++) cmd[k] = (float)a->data.data[k]; cmd_ms = millis(); interrupts();
}
void comms_setup() {
  set_microros_transports();                     // USB serial
  alloc = rcl_get_default_allocator();
  while (rclc_support_init(&support, 0, NULL, &alloc) != RCL_RET_OK) delay(500);   // wait for the agent
  rclc_node_init_default(&node, "masqiller_wheels", "", &support);
  msg_in.data.data = in_buf; msg_in.data.capacity = NW; msg_in.data.size = 0;
  msg_out.data.data = out_buf; msg_out.data.capacity = 4 * NW + 2; msg_out.data.size = 4 * NW + 2;
  rclc_subscription_init_default(&sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/wheel_controller/commands");
  rclc_publisher_init_best_effort(&pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/wheel_controller/feedback");
  rclc_executor_init(&exec_, &support.context, 1, &alloc);
  rclc_executor_add_subscription(&exec_, &sub, &msg_in, &cmd_cb, ON_NEW_DATA);
}
void comms_loop() {
  static uint32_t last = 0;
  rclc_executor_spin_some(&exec_, RCL_MS_TO_NS(1));
  if (millis() - last >= 20) {                   // 50 Hz feedback: speed x4, duty x4, current x4, load torque x4, vbat, flags
    last = millis();
    noInterrupts();
    for (int k = 0; k < NW; k++) { out_buf[k] = W[k].w; out_buf[NW + k] = W[k].duty; out_buf[2 * NW + k] = W[k].i_meas; out_buf[3 * NW + k] = W[k].tau_hat; }
    out_buf[4 * NW] = vbat_f;
    out_buf[4 * NW + 1] = (latched_off ? 1 : 0) + 2 * (W[0].fault || W[1].fault || W[2].fault || W[3].fault);
    interrupts();
    rcl_publish(&pub, &msg_out, NULL);
  }
}
#else
// text protocol stub (USB serial, 115200):  "c w0 w1 w2 w3"  speed commands [rad/s]
//   "D duty"    open-loop duty on all wheels (ID mode, on-ground step-duty test; "D" alone ends it)
//   "d k duty"  open-loop duty on wheel k ("d k" ends it)      "l 1" / "l 0": 1 kHz CSV log of wheel 0
static bool log_on = false;
void comms_setup() { Serial.begin(115200); }
void comms_loop() {
  static char line[96]; static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || n >= 95) {
      line[n] = 0; n = 0;
      float a[4]; int k;
      if (line[0] == 'c' && sscanf(line + 1, "%f %f %f %f", &a[0], &a[1], &a[2], &a[3]) == 4) {
        noInterrupts(); for (int j = 0; j < NW; j++) cmd[j] = a[j]; cmd_ms = millis(); interrupts();
      } else if (line[0] == 'D') {             // "D duty": all four wheels open-loop (on-ground ID test); "D" alone ends it
        float dd = NAN; sscanf(line + 1, "%f", &dd);
        for (int j = 0; j < NW; j++) duty_override[j] = dd;
      } else if (line[0] == 'd' && sscanf(line + 1, "%d %f", &k, &a[0]) == 2 && k >= 0 && k < NW) {
        duty_override[k] = a[0];
      } else if (line[0] == 'd' && sscanf(line + 1, "%d", &k) == 1 && k >= 0 && k < NW) {
        duty_override[k] = NAN;
      } else if (line[0] == 'l') {
        log_on = line[2] == '1';
        if (log_on) Serial.println("time,duty,vbatt,wheel_speed,current");
      }
    } else if (ch != '\r') line[n++] = ch;
  }
  static uint32_t last = 0;
  if (log_on && micros() - last >= 1000) {     // ~1 kHz CSV of wheel 0 (bench_identify.py input)
    last = micros();
    noInterrupts(); float d = W[0].duty, w = W[0].w, i = W[0].i_meas, v = vbat_f; interrupts();
    Serial.printf("%.4f,%.4f,%.3f,%.4f,%.4f\n", last * 1e-6f, d, v, w, i);
  }
}
#endif

void setup() {
  analogReadResolution(12);
  analogReadAveraging(1);                        // 5 blocking reads per control tick: keep each one short (~2-3 us);
                                                 // for averaging use the ADC library in continuous / DMA mode instead
  for (int k = 0; k < NW; k++) {
    pinMode(PINS[k].ina, OUTPUT); pinMode(PINS[k].inb, OUTPUT); pinMode(PINS[k].endiag, INPUT);
    analogWriteFrequency(PINS[k].pwm, PWM_HZ);
    digitalWriteFast(PINS[k].ina, LOW); digitalWriteFast(PINS[k].inb, LOW);
    ENC[k]->setInitConfig(); ENC[k]->init();
    ring[k].last = ENC[k]->read(); ring[k].head = 0; ring[k].t[0] = micros(); ring[k].c[0] = ring[k].last;
  }
  analogWriteResolution(PWM_BITS);
  for (int k = 0; k < NW; k++) analogWrite(PINS[k].pwm, 0);
  comms_setup();
  pollTimer.priority(32);                        // higher priority (lower number) than the control loop
  ctrlTimer.priority(64);
  pollTimer.begin(poll_isr, 1e6f / POLL_HZ);
  ctrlTimer.begin(control_isr, 1e6f / LOOP_HZ);
}

void loop() { comms_loop(); }
