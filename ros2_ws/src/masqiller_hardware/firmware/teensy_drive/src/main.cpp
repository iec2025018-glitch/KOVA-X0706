// masqiller drive board: Teensy 4.1 + 2 x Pololu Dual VNH5019 + 4 x JGB37-520 (hall encoders).
// NOT YET RUN ON HARDWARE (no Teensy toolchain on the dev machine); the safety logic (lib/masq_safety) and the
// link codec (lib/masq_link) are unit-tested on the host: test/host (make -C test/host).
//
// Link: protocol v1 over USB serial (masqiller_hardware/include/masqiller_hardware/protocol.hpp), board 0 of
// masqiller_bringup/config/hardware.yaml, axes 0..3 = wheels FL FR RL RR in VELOCITY mode (counts/s).
// Every valid CMD frame is the heartbeat; the board answers each CMD with one STATE frame.
//
// Safety (independent of ROS), see lib/masq_safety/src/safety_core.h:
//   * heartbeat watchdog: no valid CMD for min(CONFIG watchdog_ms, 100 ms) -> brake all four motors
//   * E-STOP IS HARDWARE (stop category 0): the mushroom's NC contact drops a relay / contactor that breaks MOTOR
//     power (VNH5019 VIN, stepper VMOT); broken wire = E-stop; logic power stays on. Pin 21 only SENSES the loop
//     (second NC contact / aux contact to GND, INPUT_PULLUP). On the edge the ISR additionally disables both VNH5019
//     boards (EN/DIAG low, INA = INB = 0) and the stepper drivers (EN high), and the main loop latches the stop until
//     CLEAR_FAULTS, so nothing restarts when the contactor closes again
//   * drive-only BENCH build: the robot runs ../masqiller_teensy (Stage F, 13 axes), which links the same
//     lib/masq_safety and lib/masq_link; pins here match its map (include/pins.h)
//   * VNH EN/DIAG monitoring (chip thermal shutdown / short / UV / OV): latched FAULT
//   * current sense (0.14 V/A): per-channel peak + I^2t limits, I^2R thermal estimates (motor, driver)
//   * battery ADC: staged 3.5 / 3.4 / 3.3 V per cell with sag filter and hysteresis
//   * motor-disable state machine with latching; re-arm only from a ~zero command
#include <Arduino.h>
#include <Encoder.h>

#include "masq_link.h"
#include "pins.h"
#include "safety_core.h"

using namespace masq_link;

static constexpr uint8_t FW_MAJOR = 1, FW_MINOR = 0, N_AXES = 4;

// ------------------------------------------------------------------ state
static Encoder enc0(pins::ENC_A[0], pins::ENC_B[0]);
static Encoder enc1(pins::ENC_A[1], pins::ENC_B[1]);
static Encoder enc2(pins::ENC_A[2], pins::ENC_B[2]);
static Encoder enc3(pins::ENC_A[3], pins::ENC_B[3]);
static Encoder * const enc[4] = {&enc0, &enc1, &enc2, &enc3};

struct Wheel
{
  uint8_t mode = MODE_STOP;
  float target = 0;                 // counts/s (host), before the safety speed scale
  float max_vel = 20000, max_acc = 60000;
  float ref = 0;                    // acceleration-limited reference
  int32_t last_count = 0;
  float vel = 0;                    // counts/s, filtered
  float integ = 0;                  // PI integrator (duty)
  float duty = 0;                   // -1..1
  float current_a = 0;              // |I| from CS, filtered
};
static Wheel wh[4];

// PI on wheel speed (duty per counts/s). Pre-tune: ~/swerve_metrics/masqiller_tests/pid (MEASURE on the bench).
static float KP = 0.00015f, KI = 0.0030f;

static masq::SafetyConfig cfg;
static masq::SafetyCore * safety = nullptr;
static masq::SafetyInputs sin_;
static Parser parser;
static uint32_t heartbeat_ms = hw::FW_HEARTBEAT_MS;
static volatile bool estop_event = false;     // set by the ISR, consumed by the control tick
static bool outputs_disabled = true;
static float vbat_v = 0;

// ------------------------------------------------------------------ VNH5019 output stage
static inline void vnh_disable_all_fast()
{
  // EN/DIAG low = both half-bridges off (high impedance). Called from the E-stop ISR: register writes only.
  for (int k = 0; k < 4; ++k) {
    digitalWriteFast(pins::INA[k], LOW);
    digitalWriteFast(pins::INB[k], LOW);
    pinMode(pins::DIAG[k], OUTPUT);
    digitalWriteFast(pins::DIAG[k], LOW);
  }
}

static void vnh_release_enable()
{
  // EN/DIAG back to input: the board pull-up enables the chip; the chip itself pulls it low on a fault
  for (int k = 0; k < 4; ++k) {pinMode(pins::DIAG[k], INPUT);}
}

static void vnh_brake(int k)
{
  digitalWriteFast(pins::INA[k], LOW);       // INA = INB = 0, PWM high: brake to GND (low-side switches on)
  digitalWriteFast(pins::INB[k], LOW);
  analogWrite(pins::PWM[k], (1 << hw::PWM_BITS) - 1);
}

static void vnh_drive(int k, float duty)
{
  duty = constrain(duty, -1.0f, 1.0f);
  digitalWriteFast(pins::INA[k], duty >= 0 ? HIGH : LOW);
  digitalWriteFast(pins::INB[k], duty >= 0 ? LOW : HIGH);
  analogWrite(pins::PWM[k], static_cast<int>(fabsf(duty) * ((1 << hw::PWM_BITS) - 1)));
}

// ------------------------------------------------------------------ E-stop interrupt
static void estop_isr()
{
  if (digitalReadFast(pins::ESTOP) == HIGH) {     // loop opened (pressed or broken wire)
    vnh_disable_all_fast();
    digitalWriteFast(pins::STEPPER_EN, HIGH);     // stepper drivers off (lead screws are self-locking)
    estop_event = true;
  }
}

// ------------------------------------------------------------------ sampling
static float adc_volts(uint8_t pin) {return analogRead(pin) * (hw::ADC_REF_V / hw::ADC_MAX);}

static void sample(float dt)
{
  for (int k = 0; k < 4; ++k) {
    const int32_t c = enc[k]->read();
    const float v = (c - wh[k].last_count) / dt;
    wh[k].last_count = c;
    wh[k].vel += 0.2f * (v - wh[k].vel);                      // ~5 ms smoothing at 1 kHz
    const float i = adc_volts(pins::CS[k]) / hw::CS_V_PER_A;
    wh[k].current_a += 0.1f * (i - wh[k].current_a);          // ~10 ms (PWM ripple)
  }
  const float vb = adc_volts(pins::VBAT) * hw::VBAT_DIVIDER;
  vbat_v = vbat_v <= 0 ? vb : vbat_v + 0.05f * (vb - vbat_v);
}

// ------------------------------------------------------------------ link
static uint8_t txbuf[MAX_FRAME];

static uint8_t status_bits(const masq::SafetyOutputs & o)
{
  using namespace masq;
  uint8_t s = 0;
  // HW_ESTOP = loop open NOW (live pin), not the latch: the latch is reported by ST_LATCHED / F_ESTOP_HW, and the
  // host refuses /safety/reset while HW_ESTOP is set, so mirroring the latch here would make reset impossible.
  if (digitalReadFast(pins::ESTOP) == HIGH) {s |= ST_HW_ESTOP;}
  if (o.faults & (F_HEARTBEAT | F_DISABLED | F_ESTOP_SW | F_NO_HOST_YET)) {s |= ST_WATCHDOG;}
  if (o.faults & F_LV_STOP) {s |= ST_UNDERVOLT;}
  if (o.faults & F_DIAG) {s |= ST_FAULT;}
  if (o.latched) {s |= ST_LATCHED;}
  if (o.faults & F_OVERCURRENT) {s |= ST_OVERCURRENT;}
  if (o.faults & (F_OT_MOTOR | F_OT_DRIVER | F_OT_LIMIT)) {s |= ST_OVERTEMP;}
  if (o.faults & (F_LV_WARN | F_LV_LIMIT)) {s |= ST_LOWBATT;}
  return s;
}

static void send_state(uint8_t seq)
{
  const masq::SafetyOutputs & o = safety->out();
  AxisState ax[N_AXES];
  for (uint8_t k = 0; k < N_AXES; ++k) {
    ax[k].axis = k;
    ax[k].flags = static_cast<uint8_t>(AX_HOMED | o.ch_flags[k]);      // DC wheels need no reference
    ax[k].pos = static_cast<float>(enc[k]->read());
    ax[k].vel = wh[k].vel;
    // effort = motor current in mA, signed with the drive direction (CS itself is unsigned)
    ax[k].effort = (wh[k].duty < 0 ? -1000.0f : 1000.0f) * wh[k].current_a;
  }
  const uint16_t mv = static_cast<uint16_t>(constrain(vbat_v * 1000.0f, 0.0f, 65535.0f));
  const size_t n = encode_state(seq, status_bits(o), mv, ax, N_AXES, txbuf);
  Serial.write(txbuf, n);
}

static void handle_frame()
{
  const uint8_t type = parser.type(), seq = parser.seq();
  const uint8_t * p = parser.payload();
  const size_t len = parser.len();
  switch (type) {
    case CMD: {
      uint8_t flags = 0, n = 0;
      AxisCmd cmds[MAX_AXES];
      if (!decode_cmd(p, len, flags, cmds, n)) {Serial.write(txbuf, encode_ack(seq, CMD, ACK_BAD_LENGTH, txbuf)); return;}
      float cmd_max = 0;
      for (uint8_t i = 0; i < n; ++i) {
        if (cmds[i].axis >= N_AXES) {continue;}
        Wheel & w = wh[cmds[i].axis];
        w.mode = cmds[i].mode;
        w.target = w.mode == MODE_VELOCITY ? constrain(cmds[i].value, -w.max_vel, w.max_vel) : 0.0f;
        cmd_max = max(cmd_max, fabsf(w.target));
      }
      sin_.host_frame = true;                     // consumed by the next control tick
      sin_.host_enable = flags & CMD_ENABLE;
      sin_.host_sw_estop = flags & CMD_SW_ESTOP;
      sin_.host_clear = sin_.host_clear || (flags & CMD_CLEAR_FAULTS);
      sin_.cmd_abs_max = cmd_max;
      send_state(seq);
      break;
    }
    case HOME: {
      uint16_t mask = 0;
      const bool ok = decode_home(p, len, mask);
      Serial.write(txbuf, encode_ack(seq, HOME, ok ? ACK_OK : ACK_BAD_LENGTH, txbuf));   // wheels: always homed
      break;
    }
    case CONFIG: {
      uint16_t wd = 0;
      uint8_t n = 0;
      AxisCfg ac[MAX_AXES];
      if (!decode_config(p, len, wd, ac, n)) {Serial.write(txbuf, encode_ack(seq, CONFIG, ACK_BAD_LENGTH, txbuf)); return;}
      heartbeat_ms = wd > 0 ? min<uint32_t>(wd, hw::FW_HEARTBEAT_MS) : hw::FW_HEARTBEAT_MS;   // only tighter
      heartbeat_ms = max<uint32_t>(heartbeat_ms, 20);
      for (uint8_t i = 0; i < n; ++i) {
        if (ac[i].axis < N_AXES) {wh[ac[i].axis].max_vel = ac[i].max_vel; wh[ac[i].axis].max_acc = ac[i].max_acc;}
      }
      safety->set_heartbeat_timeout(heartbeat_ms);
      Serial.write(txbuf, encode_ack(seq, CONFIG, ACK_OK, txbuf));
      break;
    }
    case PING:
      Serial.write(txbuf, encode_pong(seq, FW_MAJOR, FW_MINOR, N_AXES, txbuf));
      break;
    default:
      break;
  }
}

static void poll_serial()
{
  while (Serial.available()) {
    if (parser.push(static_cast<uint8_t>(Serial.read()))) {handle_frame();}
  }
}

// ------------------------------------------------------------------ control tick (1 kHz)
static void control_tick(float dt)
{
  sample(dt);
  noInterrupts();
  const bool ev = estop_event;
  estop_event = false;
  interrupts();
  sin_.now_ms = millis();
  sin_.estop_open = digitalReadFast(pins::ESTOP) == HIGH;
  sin_.estop_event = ev;
  for (int k = 0; k < 4; ++k) {
    // DIAG is only meaningful while we are not pulling it low ourselves
    sin_.diag_ok[k] = outputs_disabled ? true : digitalReadFast(pins::DIAG[k]) == HIGH;
    sin_.current_a[k] = wh[k].current_a;
  }
  sin_.i_pack_a = safety->config().base_load_a;   // battery current = duty x motor current (1 Jan 2027)
  for (int k = 0; k < 4; ++k) {sin_.i_pack_a += fabsf(wh[k].duty) * wh[k].current_a;}
  sin_.vbat_v = vbat_v;
  const masq::SafetyOutputs & o = safety->step(sin_);
  sin_.host_frame = false;
  sin_.host_clear = false;

  if (o.mode == masq::OutMode::DISABLE) {
    if (!outputs_disabled) {vnh_disable_all_fast(); outputs_disabled = true;}
  } else if (outputs_disabled && !sin_.estop_open) {
    vnh_release_enable();
    outputs_disabled = false;
  }
  digitalWriteFast(pins::STEPPER_EN, (o.latched & masq::F_ESTOP_HW) ? HIGH : LOW);

  for (int k = 0; k < 4; ++k) {
    Wheel & w = wh[k];
    if (o.mode != masq::OutMode::DRIVE || w.mode != MODE_VELOCITY) {
      w.ref = 0; w.integ = 0; w.duty = 0;
      if (!outputs_disabled) {vnh_brake(k);}
      continue;
    }
    // speed_scale caps |target| (limit stage = last line of defence; the host's supervisor limit is the planned
    // one and already scaled the command: multiplying here compounded both to 0.25 x). 11 Dec 2026.
    const float cap = w.max_vel * o.speed_scale;
    const float tgt = constrain(w.target, -cap, cap);
    const float step = w.max_acc * dt;
    w.ref += constrain(tgt - w.ref, -step, step);
    const float err = w.ref - w.vel;
    w.integ = constrain(w.integ + KI * err * dt, -1.0f, 1.0f);
    w.duty = constrain(KP * err + w.integ, -1.0f, 1.0f);
    vnh_drive(k, w.duty);
  }
}

void setup()
{
  // outputs safe before anything else
  for (int k = 0; k < 4; ++k) {
    pinMode(pins::INA[k], OUTPUT);
    pinMode(pins::INB[k], OUTPUT);
    pinMode(pins::PWM[k], OUTPUT);
    analogWriteFrequency(pins::PWM[k], hw::PWM_HZ);
  }
  analogWriteResolution(hw::PWM_BITS);
  vnh_disable_all_fast();
  outputs_disabled = true;
  pinMode(pins::STEPPER_EN, OUTPUT);
  digitalWriteFast(pins::STEPPER_EN, HIGH);
  pinMode(pins::ESTOP, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pins::ESTOP), estop_isr, CHANGE);
  analogReadResolution(12);
  analogReadAveraging(4);
  static masq::SafetyCore core(cfg);   // static storage: no heap
  safety = &core;
  Serial.begin(921600);   // USB CDC: the baud rate is ignored, 480 Mbit/s
}

void loop()
{
  static uint32_t last_us = micros();
  poll_serial();
  const uint32_t now = micros();
  if (now - last_us >= hw::CONTROL_US) {
    const float dt = (now - last_us) * 1e-6f;
    last_us = now;
    control_tick(dt);
  }
}
