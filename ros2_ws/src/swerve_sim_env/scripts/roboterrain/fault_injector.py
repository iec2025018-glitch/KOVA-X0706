#!/usr/bin/env python3
"""Sim-only actuator fault injection for masqiller (3-wheel fault-tolerance study). Opt-in: started only by
spawn_masqiller.launch.py fault_injection:=true (default false); needs motor_model:=true for drive faults.

Fault modes (per corner front_left | front_right | rear_left | rear_right):
  free         drive motor dead, open circuit: no torque, the wheel rolls freely. The sim wheel joint is a velocity
               servo, so the wheel is commanded (through motor_model.py) to its free-rolling speed: the contact-point
               velocity of the rigid-body twist given by the other wheels (least squares over their encoders and
               steering angles, as in swerve_odometry.py), projected on the wheel's rolling direction. Sideways scrub
               stays real physics. No rolling drag (an open-circuit 1:18.8 spur gearbox is light to back-drive).
  locked       drive dead and locked (gearbox jam / shorted motor, high drag): wheel held at 0 rad/s by the servo,
               whose 1.5 N m effort cap equals the sliding torque mu N r: the wheel skids.
  steer_stuck  steering motor stuck at an angle (default: where it is at the moment of the fault; or given), drive
               still works. The driver's steering commands are relayed (launch remaps the driver output to
               steer_in) with the stuck module's entry replaced by the stuck angle.

Topics
  in   /fault_injector/command  std_msgs/String  "front_left:free" | "rear_right:locked" |
                                                 "front_right:steer_stuck[:angle_rad]" | "clear" (comma lists ok)
  in   steer_in (/steering_controller/commands_raw), /joint_states
  out  /steering_controller/commands (relayed), /fault_injector/state (String JSON, 100 Hz: faults with onset time,
       free-rolling speeds; motor_model.py fault_topic input and the ground truth for the evaluation)
Parameters: faults (same syntax as the command, applied at fault_time), fault_time (sim s, < 0 = at start),
            wheel_radius, half_wheelbase, half_track_home, steer_in, steer_out, rate.
"""
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
MODES = ('free', 'locked', 'steer_stuck')


def parse(spec):
    """'front_left:free,rear_right:steer_stuck:0.3' -> {idx: (mode, angle or None)}; raises ValueError."""
    out = {}
    for part in [p.strip() for p in (spec or '').split(',') if p.strip()]:
        f = part.split(':')
        if f[0] not in NAMES or len(f) < 2 or f[1] not in MODES:
            raise ValueError(f'bad fault spec {part!r}')
        out[NAMES.index(f[0])] = (f[1], float(f[2]) if len(f) > 2 and f[2] else None)
    return out


class FaultInjector(Node):
    def __init__(self):
        super().__init__('fault_injector')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.r = P('wheel_radius', 0.040)
        self.hx = P('half_wheelbase', 0.1403)
        self.hy0 = P('half_track_home', 0.238)
        self.spec0 = P('faults', '')
        self.t_fault = P('fault_time', -1.0)
        steer_in = P('steer_in', '/steering_controller/commands_raw')
        steer_out = P('steer_out', '/steering_controller/commands')
        rate = P('rate', 100.0)
        self.faults = {}                     # idx -> dict(mode, angle, t0)
        self.js = None
        self.free = {}
        self.pub_s = self.create_publisher(Float64MultiArray, steer_out, 10)
        self.pub_state = self.create_publisher(String, '/fault_injector/state', 10)
        self.create_subscription(Float64MultiArray, steer_in, self.on_steer, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(String, '/fault_injector/command', self.on_command, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'fault injector ready (steering {steer_in} -> {steer_out}); scheduled: '
                               f'{self.spec0 or "none"} at t={self.t_fault}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def apply(self, spec):
        if spec.strip().lower() in ('', 'clear', 'none'):
            if self.faults:
                self.get_logger().warning('faults cleared')
            self.faults = {}
            return
        try:
            new = parse(spec)
        except ValueError as e:
            self.get_logger().warning(str(e))
            return
        t = self.now()
        for k, (mode, ang) in new.items():
            if mode == 'steer_stuck' and ang is None:
                ang = self.js['steer'][k] if self.js else 0.0
            self.faults[k] = dict(mode=mode, angle=ang, t0=t)
            self.get_logger().warning(f'FAULT INJECTED t={t:.3f}: {NAMES[k]} {mode}' +
                                      (f' at {ang:.3f} rad' if ang is not None else ''))

    def on_command(self, m):
        self.apply(m.data)

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(f'{c}_wheel_joint' in idx and f'{c}_steer_joint' in idx for c in NAMES) or len(m.velocity) < len(m.name):
            return
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        self.js = dict(w=[m.velocity[idx[f'{c}_wheel_joint']] for c in NAMES],
                       steer=[m.position[idx[f'{c}_steer_joint']] for c in NAMES],
                       xy=[(sx * self.hx, sy * (self.hy0 + (wl if sy > 0 else wr))) for sx, sy in SIGNS])
        free = [k for k, f in self.faults.items() if f['mode'] == 'free']
        if not free:
            self.free = {}
            return
        drive_dead = {k for k, f in self.faults.items() if f['mode'] in ('free', 'locked')}
        A, b = [], []
        for i in range(4):
            if i in drive_dead:
                continue
            (x, y), th, v = self.js['xy'][i], self.js['steer'][i], self.js['w'][i] * self.r
            A += [[1.0, 0.0, -y], [0.0, 1.0, x]]
            b += [v * math.cos(th), v * math.sin(th)]
        if len(A) < 4:
            return
        (vx, vy, wz), *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
        for k in free:
            (x, y), th = self.js['xy'][k], self.js['steer'][k]
            self.free[k] = ((vx - wz * y) * math.cos(th) + (vy + wz * x) * math.sin(th)) / self.r

    def on_steer(self, m):
        d = list(m.data)
        for k, f in self.faults.items():
            if f['mode'] == 'steer_stuck' and k < len(d):
                d[k] = f['angle']
        self.pub_s.publish(Float64MultiArray(data=d))

    def tick(self):
        if self.spec0 and self.t_fault is not None and self.now() >= max(self.t_fault, 1e-3):
            self.apply(self.spec0)
            self.spec0 = ''
        st = dict(t=round(self.now(), 4),
                  faults={NAMES[k]: dict(mode=f['mode'], t0=round(f['t0'], 4),
                                         **({'angle': round(f['angle'], 4)} if f['angle'] is not None else {}))
                          for k, f in self.faults.items()},
                  free_speed={NAMES[k]: round(float(v), 4) for k, v in self.free.items()})
        self.pub_state.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    n = FaultInjector()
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
