#!/usr/bin/env python3
"""Actuator fault detector -> failed_wheels bridge for the fault-tolerant 3-wheel mode (swerve_driver.py and
swerve_odometry.py with fault_mode:=aware). Opt-in node (launch fault_detector:=true); latency target < 0.5 s.

Per module, at `rate` Hz, from signals the real robot also has (Teensy 4.1: encoders, VNH5019 current sense):
  free (open circuit)   the wheel is driven (|requested| > drive_min) but the motor current stays under i_open
                        for t_open: a healthy motor always draws at least its no-load current (0.08 A) while turning
  locked                driven, but the wheel turns at < lock_ratio of its request while the other driven wheels
                        follow theirs (median ratio > others_ratio) for t_lock; with current sensing it must also
                        draw > i_lock (a jammed / shorted motor at stall), which rules out a free-spinning encoder
  steer_stuck           steering error |commanded - measured| > steer_err while the other modules track
                        (< steer_ok) for t_steer; the stuck angle is the measured one
Terrain veto: if terrain_proprioception.py (masqiller_recovery) is running, /terrain/wheel_states with two or more
wheels STUCK / BLOCKED / HANGING means the terrain is holding the robot, not a motor: no locked verdict. A single
BLOCKED wheel agrees with a locked verdict and is reported as corroboration. Detections latch until
/fault_detector/reset; /fault_detector/enable (Bool) switches the bridge on / off at runtime (param enabled).

Topics in : /joint_states, /wheel_controller/commands, steer_cmd_topic (/steering_controller/commands; the driver's
            own output: /steering_controller/commands_raw when the sim fault injector relays it),
            /motor_model/state (String JSON i_motor; sim stand-in for the current sense), /terrain/wheel_states
Topics out: /fault/failed_wheels (String "corner:mode[:angle],...", latched), /fault_detector/events (String JSON)
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']


class FaultDetector(Node):
    def __init__(self):
        super().__init__('fault_detector')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.enabled = P('enabled', True)
        self.rate = P('rate', 50.0)
        self.drive_min = P('drive_min', 2.0)          # rad/s requested = the wheel is being driven
        self.i_open = P('i_open', 0.03)               # A
        self.t_open = P('t_open', 0.15)               # s
        self.lock_ratio = P('lock_ratio', 0.25)
        self.others_ratio = P('others_ratio', 0.6)
        self.i_lock = P('i_lock', 0.3)                # A
        self.t_lock = P('t_lock', 0.20)
        self.steer_err = P('steer_err', 0.20)         # rad
        self.steer_ok = P('steer_ok', 0.10)
        self.t_steer = P('t_steer', 0.25)
        self.current_timeout = P('current_timeout', 0.5)
        self.terrain_timeout = P('terrain_timeout', 0.5)
        steer_topic = P('steer_cmd_topic', '/steering_controller/commands')
        self.js = self.req = self.scmd = None
        self.cur = None; self.t_cur = -1e9
        self.terrain = None; self.t_terrain = -1e9
        self.timers = {}                              # (idx, mode) -> onset time
        self.found = {}                               # idx -> (mode, angle)
        self.pub = self.create_publisher(String, '/fault/failed_wheels', 10)
        self.pub_ev = self.create_publisher(String, '/fault_detector/events', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Float64MultiArray, '/wheel_controller/commands', self.on_req, 10)
        self.create_subscription(Float64MultiArray, steer_topic, self.on_scmd, 10)
        self.create_subscription(String, '/motor_model/state', self.on_motor, 10)
        self.create_subscription(String, '/terrain/wheel_states', self.on_terrain, 10)
        self.create_subscription(Empty, '/fault_detector/reset', self.on_reset, 10)
        self.create_subscription(Bool, '/fault_detector/enable', self.on_enable, 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(0.5, self.publish)          # re-publish the latched verdict (late joiners)
        self.get_logger().info(f'fault detector on (steering commands from {steer_topic})')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- inputs
    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        try:
            self.js = dict(w=[m.velocity[idx[f'{c}_wheel_joint']] for c in NAMES],
                           steer=[m.position[idx[f'{c}_steer_joint']] for c in NAMES])
        except (KeyError, IndexError):
            pass

    def on_req(self, m):
        if len(m.data) == 4:
            self.req = list(m.data)

    def on_scmd(self, m):
        if len(m.data) == 4:
            self.scmd = list(m.data)

    def on_motor(self, m):
        try:
            d = json.loads(m.data)
            self.cur = [float(v) for v in d['i_motor']]
            self.t_cur = self.now()
        except (ValueError, KeyError, TypeError):
            pass

    def on_terrain(self, m):
        try:
            d = json.loads(m.data)
            self.terrain = [w.get('state', 'OK') for w in d.get('wheels', [])]
            self.t_terrain = self.now()
        except (ValueError, AttributeError, TypeError):
            pass

    def on_reset(self, _m):
        self.found, self.timers = {}, {}
        self.get_logger().info('reset: no failed wheels')
        self.publish()

    def on_enable(self, m):
        self.enabled = bool(m.data)
        self.timers = {}
        self.get_logger().info(f'enabled={self.enabled}')
        self.publish(force=True)

    # ---------------- detection
    def hold(self, key, cond, t, need):
        if not cond:
            self.timers.pop(key, None)
            return False
        t0 = self.timers.setdefault(key, t)
        return t - t0 >= need

    def tick(self):
        if not self.enabled or self.js is None or self.req is None:
            return
        t = self.now()
        cur = self.cur if t - self.t_cur < self.current_timeout else None
        ter = self.terrain if t - self.t_terrain < self.terrain_timeout else None
        terrain_hold = ter is not None and sum(s in ('STUCK', 'BLOCKED', 'HANGING') for s in ter) >= 2
        w, req = self.js['w'], self.req
        driven = [abs(r) > self.drive_min for r in req]
        ratio = [(w[i] / req[i]) if driven[i] else None for i in range(4)]
        for i in range(4):
            if i in self.found:
                continue
            others = sorted(ratio[j] for j in range(4) if j != i and ratio[j] is not None and j not in self.found)
            others_ok = len(others) >= 2 and others[len(others) // 2] > self.others_ratio
            # free (open circuit): current sense only
            braking = abs(req[i]) < abs(w[i]) - 0.3       # a healthy motor can read ~0 A while it brakes
            if cur is not None and self.hold((i, 'free'), driven[i] and not braking and abs(cur[i]) < self.i_open,
                                             t, self.t_open):
                self.declare(i, 'free', None, t, dict(i_motor=cur[i], req=req[i], w=w[i]))
                continue
            # locked: wheel does not follow while the others do
            lk = driven[i] and ratio[i] is not None and ratio[i] < self.lock_ratio and others_ok and not terrain_hold
            if cur is not None:
                lk = lk and abs(cur[i]) > self.i_lock
            if self.hold((i, 'locked'), lk, t, self.t_lock):
                self.declare(i, 'locked', None, t, dict(i_motor=None if cur is None else cur[i], ratio=ratio[i],
                                                        terrain=None if ter is None else ter[i]))
                continue
            # steering stuck
            if self.scmd is not None:
                err = [abs(math.atan2(math.sin(self.scmd[j] - self.js['steer'][j]), math.cos(self.scmd[j] - self.js['steer'][j])))
                       for j in range(4)]
                oth = [err[j] for j in range(4) if j != i and j not in self.found]
                st = err[i] > self.steer_err and oth and max(oth) < self.steer_ok
                if self.hold((i, 'steer'), st, t, self.t_steer):
                    self.declare(i, 'steer_stuck', self.js['steer'][i], t, dict(err=err[i]))

    def declare(self, i, mode, ang, t, info):
        self.found[i] = (mode, ang)
        onset = min(v for (k, _), v in self.timers.items() if k == i) if any(k == i for k, _ in self.timers) else t
        ev = dict(t=round(t, 4), onset=round(onset, 4), wheel=NAMES[i], mode=mode,
                  angle=None if ang is None else round(ang, 4), **info)
        self.get_logger().warning(f'FAULT DETECTED t={t:.3f}: {NAMES[i]} {mode} {json.dumps(info)}')
        self.pub_ev.publish(String(data=json.dumps(ev)))
        self.timers = {k: v for k, v in self.timers.items() if k[0] != i}
        self.publish()

    def publish(self, force=False):
        if not (self.enabled or force):
            return
        spec = ','.join(f'{NAMES[i]}:{m}' + (f':{a:.4f}' if a is not None else '') for i, (m, a) in sorted(self.found.items()))
        self.pub.publish(String(data=spec))


def main():
    rclpy.init()
    n = FaultDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
