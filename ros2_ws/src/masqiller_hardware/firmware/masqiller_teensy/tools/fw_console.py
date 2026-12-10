#!/usr/bin/env python3
"""fw_console.py: bring-up console for the masqiller Teensy firmware (protocol v2), stdlib only (termios).

Use it on the bench BEFORE ROS (BRINGUP.md steps 3-5). The CMD stream it sends is the heartbeat: stop the script
(Ctrl-C) and the firmware brakes within 100 ms.

  fw_console.py [--port /dev/masq_teensy] ping                 protocol / firmware version, board clock
  fw_console.py state [--secs 5]                                FSM, faults, battery, every axis (10 Hz print)
  fw_console.py duty --wheel 0 --duty 0.15 [--secs 2]           open-loop duty on ONE wheel (robot on blocks!)
  fw_console.py vel --wheel 0 --rad-s 3 [--secs 3]              closed-loop wheel speed (wheel PI)
  fw_console.py steer --axis 4 --rad 0.2 [--secs 3]             steering position (needs the axis HOMED)
  fw_console.py home --mask 0x0F00                              HOME (lifts: bottom-stop seek if nothing saved)
  fw_console.py calib --mask 0x00F0                             CALIB: store the current AS5600 readings as zero
                                                                (steering at the alignment jig: 0x00F0)
  fw_console.py imu [--secs 2]                                  IMU frame rate and mean accel / gyro per BMI088
  fw_console.py clear                                           CLEAR_FAULTS (with zero commands)
Axis ids: wheels 0-3 (FL FR RL RR), steering 4-7, lifts 8-11, width 12.
"""
import argparse
import math
import os
import select
import struct
import sys
import termios
import time
import tty

CMD, HOME, CONFIG, PING, CALIB = 0x01, 0x02, 0x03, 0x04, 0x05
STATE, ACK, IMU, PONG, STATE2 = 0x81, 0x82, 0x83, 0x84, 0x86
ENABLE, SW_ESTOP, CLEAR = 1, 2, 4
M_STOP, M_POS, M_VEL, M_DUTY = 0, 1, 2, 3
FSM = ['BOOT', 'UNHOMED', 'HOMING', 'READY', 'DRIVING', 'FAULT', 'ESTOP']
STATUS = ['HW_ESTOP', 'WATCHDOG', 'UNDERVOLT', 'FAULT', 'LATCHED', 'OVERCURRENT', 'OVERTEMP', 'LOWBATT']
FAULTS = {0: 'ESTOP_HW', 1: 'ESTOP_SW', 2: 'HEARTBEAT', 3: 'DISABLED', 4: 'DIAG', 5: 'OVERCURRENT', 6: 'OT_MOTOR',
          7: 'OT_DRIVER', 8: 'OT_LIMIT', 9: 'LV_WARN', 10: 'LV_LIMIT', 11: 'LV_STOP', 12: 'LV_SENSOR',
          13: 'NO_HOST_YET', 16: 'IMU0', 17: 'IMU1', 18: 'IMU2', 19: 'ENC', 20: 'INA226', 21: 'STEP_LOSS',
          22: 'HOMING', 23: 'OVERRUN', 24: 'UNCALIBRATED', 25: 'NO_SAVED_POS', 26: 'POLARITY'}
COUNTS_PER_REV = 44 * 18.8          # JGB37-520 330 rpm: 11 PPR x 4 x 18.8
STEER_USTEPS_PER_RAD = 200 * 16 * 3 / (2 * math.pi)


def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def frame(t, seq, payload=b''):
    body = bytes([len(payload), t, seq & 0xFF]) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))


class Link:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        a = termios.tcgetattr(self.fd)
        a[4] = a[5] = termios.B921600
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.buf = bytearray()
        self.seq = 0

    def send(self, t, payload=b''):
        self.seq += 1
        os.write(self.fd, frame(t, self.seq, payload))

    def frames(self, timeout=0.0):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            try:
                self.buf += os.read(self.fd, 65536)
            except BlockingIOError:
                pass
        out = []
        while True:
            i = self.buf.find(b'\xa5\x5a')
            if i < 0:
                self.buf = self.buf[-1:]
                break
            del self.buf[:i]
            if len(self.buf) < 7:
                break
            n = self.buf[2]
            if len(self.buf) < 7 + n:
                break
            body = bytes(self.buf[2:5 + n])
            if struct.unpack('<H', self.buf[5 + n:7 + n])[0] == crc16(body):
                out.append((body[1], body[2], body[3:]))
                del self.buf[:7 + n]
            else:
                del self.buf[:1]
        return out

    def cmd(self, flags, axes):
        p = bytes([flags, len(axes)]) + b''.join(struct.pack('<BBf', a, m, v) for a, m, v in axes)
        self.send(CMD, p)


def decode_state2(p):
    t_us, status, fsm, faults, vbat, ibat, n = struct.unpack_from('<IBBIHhB', p, 0)
    axes, o = [], 15
    for _ in range(n):
        axes.append(struct.unpack_from('<BBfff', p, o))
        o += 14
    return dict(t_us=t_us, status=status, fsm=fsm, faults=faults, vbat=vbat / 1000, ibat=ibat / 100, axes=axes)


def names(bits, table):
    return ','.join(table[i] if isinstance(table, list) else table.get(i, str(i))
                    for i in range(32) if bits >> i & 1 and (not isinstance(table, list) or i < len(table))) or '-'


def show(s):
    print(f"t={s['t_us'] / 1e6:9.3f}s fsm={FSM[s['fsm']] if s['fsm'] < 7 else s['fsm']:8s} "
          f"status={names(s['status'], STATUS)} faults={names(s['faults'], FAULTS)} "
          f"vbat={s['vbat']:.2f}V ibat={s['ibat']:.2f}A")
    for a, f, pos, vel, eff in s['axes']:
        if a < 4:
            print(f"  wheel {a}: {vel * 2 * math.pi / COUNTS_PER_REV:7.3f} rad/s  count {pos:9.0f}  "
                  f"I {eff / 1000:6.3f} A  flags 0x{f:02x}")
        elif a < 8:
            print(f"  steer {a}: {pos / STEER_USTEPS_PER_RAD:8.4f} rad  flags 0x{f:02x}")
        elif a < 12:
            print(f"  lift  {a}: {pos / 1.6e6 * 1000:8.3f} mm   flags 0x{f:02x}")
        else:
            print(f"  width {a}: {pos / 80000 * 1000:8.3f} mm   flags 0x{f:02x}")


def stream(link, secs, axes_fn, flags=ENABLE, every=0.01, printer=None):
    """CMD at 100 Hz for secs; returns the last STATE2."""
    last, t0, nxt, pr = None, time.monotonic(), 0.0, 0.0
    while time.monotonic() - t0 < secs:
        now = time.monotonic() - t0
        if now >= nxt:
            link.cmd(flags, axes_fn(now))
            nxt += every
        for t, _, p in link.frames(0.002):
            if t == STATE2:
                last = decode_state2(p)
        if printer and last and now >= pr:
            printer(last)
            pr += 0.1
    return last


def zero_axes():
    return [(a, M_VEL, 0.0) for a in range(4)] + [(a, M_STOP, 0.0) for a in range(4, 13)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=['ping', 'state', 'duty', 'vel', 'steer', 'home', 'calib', 'imu', 'clear'])
    ap.add_argument('--port', default='/dev/masq_teensy')
    ap.add_argument('--secs', type=float, default=3.0)
    ap.add_argument('--wheel', type=int, default=0)
    ap.add_argument('--axis', type=int, default=4)
    ap.add_argument('--duty', type=float, default=0.15)
    ap.add_argument('--rad-s', type=float, default=3.0)
    ap.add_argument('--rad', type=float, default=0.0)
    ap.add_argument('--mask', type=lambda s: int(s, 0), default=0)
    a = ap.parse_args()
    link = Link(a.port)
    try:
        if a.what == 'ping':
            link.send(PING)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0:
                for t, _, p in link.frames(0.05):
                    if t == PONG:
                        extra = f", board clock {struct.unpack_from('<I', p, 4)[0] / 1e6:.3f} s" if len(p) >= 8 else ''
                        print(f'PONG: protocol v{p[0]}, firmware {p[1]}.{p[2]}, {p[3]} axes{extra}')
                        return 0
            print('no PONG (port? firmware flashed? see BRINGUP.md)')
            return 1
        if a.what == 'state':
            stream(link, a.secs, lambda t: zero_axes(), printer=lambda s: (show(s), print()))
        elif a.what in ('duty', 'vel'):
            # 0.5 s of zero first: the safety core arms only from a ~zero command
            def ax(t):
                z = zero_axes()
                if t > 0.5:
                    v = a.duty if a.what == 'duty' else a.rad_s * COUNTS_PER_REV / (2 * math.pi)
                    z[a.wheel] = (a.wheel, M_DUTY if a.what == 'duty' else M_VEL, v)
                return z
            last = stream(link, a.secs + 0.5, ax,
                          printer=lambda s: print(f"wheel {a.wheel}: "
                                                  f"{s['axes'][a.wheel][3] * 2 * math.pi / COUNTS_PER_REV:7.3f} rad/s "
                                                  f"I {s['axes'][a.wheel][4] / 1000:6.3f} A  fsm {FSM[s['fsm']]}"))
            stream(link, 0.5, lambda t: zero_axes())
            if last:
                show(last)
        elif a.what == 'steer':
            def ax(t):
                z = zero_axes()
                z[a.axis] = (a.axis, M_POS, a.rad * STEER_USTEPS_PER_RAD)
                return z
            last = stream(link, a.secs, ax)
            show(last)
        elif a.what in ('home', 'calib'):
            link.send(HOME if a.what == 'home' else CALIB, struct.pack('<H', a.mask))
            last = stream(link, a.secs, lambda t: zero_axes())
            show(last)
        elif a.what == 'clear':
            last = stream(link, 0.2, lambda t: zero_axes(), flags=ENABLE | CLEAR)
            last = stream(link, 0.3, lambda t: zero_axes())
            show(last)
        elif a.what == 'imu':
            n, acc, gyr, cnt = 0, [[0.0] * 3 for _ in range(3)], [[0.0] * 3 for _ in range(3)], [0, 0, 0]
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.secs:
                link.cmd(ENABLE, zero_axes())
                for t, _, p in link.frames(0.01):
                    if t != IMU:
                        continue
                    n += 1
                    for k in range(p[0]):
                        _, i, fl, *v = struct.unpack_from('<IBB6f', p, 1 + 30 * k)
                        if fl & 1:
                            cnt[i] += 1
                            for j in range(3):
                                acc[i][j] += v[j]
                                gyr[i][j] += v[3 + j]
            print(f'IMU frames: {n / a.secs:.0f} Hz')
            for i in range(3):
                c = max(cnt[i], 1)
                print(f"  BMI088 {'abc'[i]}: {cnt[i] / a.secs:5.0f} Hz  acc {[round(x / c, 3) for x in acc[i]]} m/s^2  "
                      f"gyr {[round(x / c, 4) for x in gyr[i]]} rad/s")
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.cmd(0, zero_axes())   # disable
        except OSError:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
