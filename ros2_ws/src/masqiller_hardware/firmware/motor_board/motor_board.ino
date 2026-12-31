// OBSOLETE (marked 1 Jan 2027): superseded by firmware/masqiller_teensy. Do not flash. Known fault: GPIO34 has no
// internal pull-up, so INPUT_PULLUP does nothing and a broken E-stop wire floats.
// masqiller motor board firmware OUTLINE (ESP32, Arduino core 3.x). NOT TESTED ON HARDWARE.
// One sketch for all three boards; select the role with BOARD_ROLE. Wire protocol: see
// masqiller_hardware/include/masqiller_hardware/protocol.hpp (host side, the reference implementation)
// and masqiller_hardware/README.md.
//
//   ROLE_DRIVE : axes 0..3 = JGB37-520 DC motors (H-bridge PWM + DIR), quadrature encoders on PCNT units,
//                current sense (optional, ADC) -> effort in mA. Velocity mode, PI loop at 1 kHz.
//   ROLE_STEER : axes 0..3 = NEMA17 steering (TMC2209 STEP/DIR, 3:1), zero switch (or AS5600) per axis;
//                axis 4 = width belt motor (stepper). Position mode (FastAccelStepper library).
//   ROLE_LIFT  : axes 0..3 = NEMA17 + T8x2 lead screw (TMC2209), bottom switch per axis. Position mode.
//
// Safety, in this order of authority:
//   1. The E-stop mushroom opens the MOTOR POWER contactor in hardware. Firmware only SENSES it
//      (ESTOP_SENSE pin, pulled up, low = loop closed) and reports STATUS_HW_ESTOP; it never "enables" power.
//   2. Watchdog: no valid CMD frame for watchdog_ms (CONFIG, default 500) -> DC motors brake to 0, steppers hold,
//      STATUS_WATCHDOG set until the next valid CMD.
//   3. CMD without the ENABLE flag, or with SW_ESTOP -> same as 2.
//   4. Limit switches: a position axis never moves past LIMIT_LOW / LIMIT_HIGH, whatever the host says.
//   5. Brown-out (vbat < 10.5 V on a 3S pack) -> STATUS_UNDERVOLT, motors stopped.
#include <Arduino.h>

#define ROLE_DRIVE 0
#define ROLE_STEER 1
#define ROLE_LIFT 2
#ifndef BOARD_ROLE
#define BOARD_ROLE ROLE_DRIVE
#endif

static const uint8_t SYNC0 = 0xA5, SYNC1 = 0x5A, PROTO_VERSION = 1;
enum : uint8_t { CMD = 0x01, HOME = 0x02, CONFIG = 0x03, PING = 0x04, STATE = 0x81, ACK = 0x82, PONG = 0x84 };
enum : uint8_t { MODE_STOP = 0, MODE_POSITION = 1, MODE_VELOCITY = 2 };
enum : uint8_t { ST_HW_ESTOP = 1, ST_WATCHDOG = 2, ST_UNDERVOLT = 4, ST_FAULT = 8 };
enum : uint8_t { AX_HOMED = 1, AX_HOMING = 2, AX_LIM_LO = 4, AX_LIM_HI = 8, AX_FAULT = 16, AX_STALL = 32 };

#if BOARD_ROLE == ROLE_STEER
static const uint8_t N_AXES = 5;
#else
static const uint8_t N_AXES = 4;
#endif

struct Axis {
  uint8_t mode = MODE_STOP;
  float target = 0;          // counts or counts/s
  float pos = 0, vel = 0, effort = 0;
  float max_vel = 1000, max_acc = 10000;
  uint8_t flags = 0;
  // homing state machine: 0 idle, 1 seek switch, 2 back off, 3 re-approach slowly, 4 done
  uint8_t home_state = 0;
};
Axis ax[N_AXES];
uint16_t watchdog_ms = 500;
uint32_t last_cmd_ms = 0;
bool enabled = false;

// ---------------------------------------------------------------- CRC-16/CCITT-FALSE
uint16_t crc16(const uint8_t *d, size_t n, uint16_t c = 0xFFFF) {
  while (n--) { c ^= (uint16_t)(*d++) << 8; for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1; }
  return c;
}

void send_frame(uint8_t type, uint8_t seq, const uint8_t *p, uint8_t len) {
  uint8_t h[5] = {SYNC0, SYNC1, len, type, seq};
  uint16_t c = crc16(h + 2, 3);
  c = crc16(p, len, c);
  Serial.write(h, 5);
  Serial.write(p, len);
  uint8_t t[2] = {(uint8_t)(c & 0xFF), (uint8_t)(c >> 8)};
  Serial.write(t, 2);
}

void put_f32(uint8_t *b, float v) { memcpy(b, &v, 4); }   // ESP32 is little-endian
float get_f32(const uint8_t *b) { float v; memcpy(&v, b, 4); return v; }

// ---------------------------------------------------------------- hardware hooks (fill in per board)
bool estop_loop_open() { return digitalRead(/*ESTOP_SENSE*/ 34) == HIGH; }
uint16_t vbat_mv() { return (uint16_t)(analogReadMilliVolts(/*VBAT_DIV*/ 35) * 5.7f); }  // divider ratio: MEASURE
bool limit_low(uint8_t i) { return false; /* read the bottom/zero switch of axis i */ }
bool limit_high(uint8_t i) { return false; }
void hw_drive(uint8_t i, float counts_per_s) { /* DRIVE: PI on encoder speed -> PWM; STEPPER: setSpeed */ }
void hw_goto(uint8_t i, float counts) { /* STEPPER: stepper[i]->moveTo(counts) with max_vel / max_acc */ }
void hw_hold(uint8_t i) { /* DC: brake (both low-side on); STEPPER: stopMove(), keep coils energised */ }
void hw_set_zero(uint8_t i) { /* STEPPER: setCurrentPosition(0); DC encoder: PCNT clear */ }
void hw_sample(uint8_t i) { /* update ax[i].pos (counts), ax[i].vel (counts/s), ax[i].effort (mA) */ }

// ---------------------------------------------------------------- homing (steer: zero switch; lift: bottom switch)
// Absolute-encoder steering: read the AS5600 once, set pos, mark HOMED immediately.
void homing_step(uint8_t i) {
  Axis &a = ax[i];
  switch (a.home_state) {
    case 1: hw_drive(i, -0.5f * a.max_vel); if (limit_low(i)) { hw_hold(i); a.home_state = 2; } break;
    case 2: hw_drive(i, +0.1f * a.max_vel); if (!limit_low(i)) { hw_hold(i); a.home_state = 3; } break;
    case 3: hw_drive(i, -0.05f * a.max_vel); if (limit_low(i)) { hw_hold(i); hw_set_zero(i); a.home_state = 4; } break;
    case 4: a.flags = (a.flags | AX_HOMED) & ~AX_HOMING; a.home_state = 0; a.mode = MODE_STOP; break;
    default: break;
  }
  // Steering zero switches are in the MIDDLE of the range (0 = rolling along +x): seek towards the switch from
  // the side the switch flag says you are on (two-state flag/vane), never across the +/-90 deg hard stop.
}

// ---------------------------------------------------------------- frame handling
void handle(uint8_t type, uint8_t seq, const uint8_t *p, uint8_t len) {
  switch (type) {
    case CMD: {
      if (len < 2 || len != 2 + p[1] * 6) { uint8_t r[2] = {CMD, 4}; send_frame(ACK, seq, r, 2); return; }
      last_cmd_ms = millis();
      enabled = (p[0] & 1) && !(p[0] & 2);
      for (uint8_t k = 0; k < p[1]; k++) {
        const uint8_t *e = p + 2 + k * 6;
        if (e[0] >= N_AXES || ax[e[0]].home_state) continue;      // ignore commands while homing
        ax[e[0]].mode = e[1];
        ax[e[0]].target = get_f32(e + 2);
      }
      // reply STATE
      uint8_t b[4 + N_AXES * 14];
      uint8_t st = (estop_loop_open() ? ST_HW_ESTOP : 0) | (vbat_mv() < 10500 ? ST_UNDERVOLT : 0);
      b[0] = st; uint16_t mv = vbat_mv(); b[1] = mv & 0xFF; b[2] = mv >> 8; b[3] = N_AXES;
      for (uint8_t i = 0; i < N_AXES; i++) {
        uint8_t *e = b + 4 + i * 14;
        e[0] = i; e[1] = ax[i].flags | (limit_low(i) ? AX_LIM_LO : 0) | (limit_high(i) ? AX_LIM_HI : 0);
        put_f32(e + 2, ax[i].pos); put_f32(e + 6, ax[i].vel); put_f32(e + 10, ax[i].effort);
      }
      send_frame(STATE, seq, b, sizeof(b));
      break;
    }
    case HOME: {
      uint16_t mask = p[0] | (p[1] << 8);
      for (uint8_t i = 0; i < N_AXES; i++)
        if (mask & (1u << i)) { ax[i].flags = (ax[i].flags & ~AX_HOMED) | AX_HOMING; ax[i].home_state = 1; }
      uint8_t r[2] = {HOME, (uint8_t)(estop_loop_open() ? 3 : 0)}; send_frame(ACK, seq, r, 2);
      break;
    }
    case CONFIG: {
      watchdog_ms = p[0] | (p[1] << 8);
      for (uint8_t k = 0; k < p[2]; k++) {
        const uint8_t *e = p + 3 + k * 9;
        if (e[0] < N_AXES) { ax[e[0]].max_vel = get_f32(e + 1); ax[e[0]].max_acc = get_f32(e + 5); }
      }
      uint8_t r[2] = {CONFIG, 0}; send_frame(ACK, seq, r, 2);
      break;
    }
    case PING: { uint8_t r[4] = {PROTO_VERSION, 0, 1, N_AXES}; send_frame(PONG, seq, r, 4); break; }
  }
}

// byte-stream parser (same state machine as protocol::Parser)
uint8_t rx[5 + 240 + 2]; size_t rxn = 0;
void poll_serial() {
  while (Serial.available()) {
    uint8_t c = Serial.read();
    if (rxn == 0 && c != SYNC0) continue;
    if (rxn == 1 && c != SYNC1) { rxn = (c == SYNC0); continue; }
    rx[rxn++] = c;
    if (rxn >= 3 && rx[2] > 240) { rxn = 0; continue; }
    if (rxn >= 5 && rxn == (size_t)(5 + rx[2] + 2)) {
      uint16_t want = rx[rxn - 2] | (rx[rxn - 1] << 8);
      if (crc16(rx + 2, 3 + rx[2]) == want) handle(rx[3], rx[4], rx + 5, rx[2]);
      rxn = 0;
    }
  }
}

void setup() {
  Serial.begin(921600);      // USB-CDC / UART to the robot computer
  pinMode(34, INPUT_PULLUP);
  // init PCNT encoders (DRIVE) or FastAccelStepper + TMC2209 UART current setup (STEER/LIFT)
  for (uint8_t i = 0; i < N_AXES; i++) {
#if BOARD_ROLE == ROLE_DRIVE
    ax[i].flags = AX_HOMED;  // DC wheels need no reference
#endif
  }
}

void loop() {
  poll_serial();
  const bool wd = millis() - last_cmd_ms > watchdog_ms;
  const bool stop = wd || !enabled || estop_loop_open() || vbat_mv() < 10500;
  for (uint8_t i = 0; i < N_AXES; i++) {
    Axis &a = ax[i];
    hw_sample(i);
    if (a.home_state) { if (estop_loop_open()) { hw_hold(i); a.home_state = 0; a.flags &= ~AX_HOMING; } else homing_step(i); continue; }
    if (stop || a.mode == MODE_STOP) { hw_hold(i); continue; }
    if (a.mode == MODE_VELOCITY) hw_drive(i, constrain(a.target, -a.max_vel, a.max_vel));
    else if (a.mode == MODE_POSITION) {
      if ((limit_low(i) && a.target < a.pos) || (limit_high(i) && a.target > a.pos)) hw_hold(i);
      else hw_goto(i, a.target);
    }
  }
}
