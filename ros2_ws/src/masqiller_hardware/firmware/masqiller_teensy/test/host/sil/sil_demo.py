#!/usr/bin/env python3
"""SIL demo: the ROS stack (bringup sim:=false, real hardware plugin) against fw_sil (the firmware on a pty).

Run by sil_run.sh. Talks ROS (cmd_vel, estop, safety reset, joint_states, diagnostics, odom) and fw_sil's UDP port
(truth pose, fault injection). Prints measured numbers and writes them as JSON (argv[1]).

Scenarios: homing (steer absolute + lift bottom-stop seek), square (1 m legs, 90 deg turns in place), SW E-stop,
HW E-stop (mushroom) with the latched release, cmd_vel topic timeout, firmware heartbeat (link muted).
"""
import json
import math
import socket
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty

UDP = int(sys.argv[2]) if len(sys.argv) > 2 else 47112


class Demo(Node):
    def __init__(self):
        super().__init__('fw_sil_demo')
        self.diag, self.js, self.odom, self.n_imu = {}, {}, None, 0
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Imu, '/imu/a/data', self.on_imu, qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        rel = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop = self.create_publisher(Bool, '/estop', rel)
        self.reset = self.create_publisher(Empty, '/safety/reset', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.u.settimeout(0.5)
        self.imu_stamp_lag = []

    def on_diag(self, m):
        for s in m.status:
            if s.name.startswith('masqiller_hardware'):
                self.diag = {kv.key: kv.value for kv in s.values}
                self.diag['_msg'] = s.message

    def on_js(self, m):
        for i, n in enumerate(m.name):
            self.js[n] = (m.position[i], m.velocity[i] if m.velocity else 0.0)

    def on_imu(self, m):
        self.n_imu += 1
        if self.n_imu % 40 == 0:
            now = self.get_clock().now().nanoseconds
            st = m.header.stamp.sec * 1e9 + m.header.stamp.nanosec
            self.imu_stamp_lag.append((now - st) * 1e-6)

    def fw(self, cmd='status'):
        self.u.sendto(cmd.encode(), ('127.0.0.1', UDP))
        r = self.u.recv(4096).decode()
        return json.loads(r) if r.startswith('{') else r

    def spin(self, t, twist=None):
        end = time.monotonic() + t
        nxt = 0.0
        while time.monotonic() < end:
            if twist is not None and time.monotonic() >= nxt:
                m = Twist()
                m.linear.x, m.linear.y, m.angular.z = twist
                self.cmd.publish(m)
                nxt = time.monotonic() + 0.05     # 20 Hz teleop
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_until(self, cond, tmax, twist=None, dt=0.02):
        t0 = time.monotonic()
        while time.monotonic() - t0 < tmax:
            self.spin(dt, twist)
            if cond():
                return time.monotonic() - t0
        return None

    def wheels_max(self):
        return max(abs(w) for w in self.fw()['w'])


def main():
    out_path = sys.argv[1]
    rclpy.init()
    n = Demo()
    R = {}
    # ---------------------------------------------------------------- homing
    t_home = n.wait_until(lambda: n.diag.get('homing') == 'done', 90)
    s = n.fw()
    R['homing'] = dict(done_after_s=t_home, fsm=n.diag.get('board0_fsm'), faults=n.diag.get('board0_faults'),
                       steer_true=s['steer'], steer_reported=[n.js.get(f'{c}_steer_joint', (math.nan,))[0] for c in
                                                             ('front_left', 'front_right', 'rear_left', 'rear_right')],
                       lift_true_mm=[1000 * x for x in s['lift']])
    print('HOMING', json.dumps(R['homing']), flush=True)
    n.spin(2.0, (0.0, 0.0, 0.0))
    # ---------------------------------------------------------------- square: 4 x (1 m at 0.2 m/s, 90 deg turn)
    s0 = n.fw()
    o0 = n.odom
    corners = []
    for leg in range(4):
        n.spin(5.0, (0.2, 0.0, 0.0))
        n.spin(1.0, (0.0, 0.0, 0.0))
        n.spin(math.pi / 2 / 0.5, (0.0, 0.0, 0.5))
        n.spin(1.0, (0.0, 0.0, 0.0))
        s = n.fw()
        corners.append((round(s['x'] - s0['x'], 3), round(s['y'] - s0['y'], 3), round(math.degrees(s['yaw'] - s0['yaw']), 1)))
    s1 = n.fw()
    o1 = n.odom
    close = math.hypot(s1['x'] - s0['x'], s1['y'] - s0['y'])
    odo = None
    if o0 and o1:
        odo = dict(dx=o1.pose.pose.position.x - o0.pose.pose.position.x, dy=o1.pose.pose.position.y - o0.pose.pose.position.y)
    R['square'] = dict(truth_corners=corners, truth_distance_m=round(s1['dist'] - s0['dist'], 3),
                       truth_closure_m=round(close, 3),
                       truth_yaw_deg=round(math.degrees(s1['yaw'] - s0['yaw']), 1), odom_closure=odo)
    print('SQUARE', json.dumps(R['square']), flush=True)
    # ---------------------------------------------------------------- SW E-stop while driving
    n.spin(2.0, (0.2, 0.0, 0.0))
    t0 = time.monotonic()
    n.estop.publish(Bool(data=True))
    t_stop = n.wait_until(lambda: n.wheels_max() < 0.3, 5, (0.2, 0.0, 0.0))
    s = n.fw()
    n.spin(1.0, (0.2, 0.0, 0.0))
    restart = n.wheels_max()
    n.reset.publish(Empty())                        # supervisor: refused while commanding non-zero
    n.spin(1.0, (0.2, 0.0, 0.0))
    still = n.wheels_max()
    n.spin(1.0, (0.0, 0.0, 0.0))
    n.reset.publish(Empty())                        # accepted from zero -> /estop false + /safety/hw_reset
    n.spin(1.0, (0.0, 0.0, 0.0))
    t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
    R['sw_estop'] = dict(wheels_below_0p3_after_s=t_stop, fsm_at_stop=s['fsm'], stepper_en=s['stepper_en'],
                         moving_while_engaged=restart, after_reset_with_nonzero_cmd=still,
                         drives_again_after_zero_and_reset_s=t_go)
    print('SW_ESTOP', json.dumps(R['sw_estop']), flush=True)
    # ---------------------------------------------------------------- HW E-stop (mushroom: loop opens, contactor)
    n.spin(1.0, (0.2, 0.0, 0.0))
    n.fw('estop 1')
    s_hw = n.fw()
    t_stop = n.wait_until(lambda: n.wheels_max() < 0.3, 5, (0.2, 0.0, 0.0))
    t_diag = n.wait_until(lambda: n.diag.get('hw_estop') == 'true', 3, (0.2, 0.0, 0.0))
    n.fw('estop 0')                                  # mushroom released: nothing may restart
    n.spin(1.5, (0.2, 0.0, 0.0))
    s_rel = n.fw()
    latched = n.diag.get('latched', '')
    n.spin(1.0, (0.0, 0.0, 0.0))
    n.reset.publish(Empty())
    n.spin(1.0, (0.0, 0.0, 0.0))
    t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
    s_go = n.fw()
    R['hw_estop'] = dict(pwm_at_press=s_hw['pwm'], stepper_en_at_press=s_hw['stepper_en'],
                         endiag_low_at_press=s_hw['endiag_low'], wheels_below_0p3_after_s=t_stop,
                         ros_diag_hw_estop_after_s=t_diag, after_release_wheels=max(abs(w) for w in s_rel['w']),
                         after_release_fsm=s_rel['fsm'], latched_diag=latched,
                         drives_again_after_reset_s=t_go, fsm_after=s_go['fsm'])
    print('HW_ESTOP', json.dumps(R['hw_estop']), flush=True)
    # ---------------------------------------------------------------- cmd_vel timeout (teleop dies)
    n.spin(2.0, (0.2, 0.0, 0.0))
    t_stop = n.wait_until(lambda: n.wheels_max() < 0.3, 5, None)
    n.spin(1.0)
    t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
    if t_go is None:                                  # supervisor latched the timeout: reset from zero
        n.spin(1.0, (0.0, 0.0, 0.0))
        n.reset.publish(Empty())
        n.spin(1.0, (0.0, 0.0, 0.0))
        t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
        t_go = None if t_go is None else -t_go          # negative: needed a reset
    R['cmd_timeout'] = dict(wheels_below_0p3_after_s=t_stop, drives_again_s=t_go)
    print('CMD_TIMEOUT', json.dumps(R['cmd_timeout']), flush=True)
    # ---------------------------------------------------------------- firmware heartbeat: host link muted 0.6 s
    n.spin(2.0, (0.2, 0.0, 0.0))
    fw0 = n.fw()['t']
    n.fw('rxmute 1')
    samples = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.6:
        s = n.fw()
        samples.append((s['t'] - fw0, max(s['pwm']), max(abs(w) for w in s['w'])))
        n.spin(0.005, (0.2, 0.0, 0.0))
    n.fw('rxmute 0')
    pwm_off = next((t for t, p, _ in samples if p == 0.0), None)
    n.spin(1.0, (0.0, 0.0, 0.0))
    t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
    if t_go is None:
        n.reset.publish(Empty())
        n.spin(1.0, (0.0, 0.0, 0.0))
        t_go = n.wait_until(lambda: n.wheels_max() > 4.0, 5, (0.2, 0.0, 0.0))
        t_go = None if t_go is None else -t_go
    R['fw_heartbeat'] = dict(pwm_zero_after_mute_s=pwm_off, wheel_speed_at_end=samples[-1][2] if samples else None,
                             drives_again_s=t_go)
    print('FW_HEARTBEAT', json.dumps(R['fw_heartbeat']), flush=True)
    n.spin(1.0, (0.0, 0.0, 0.0))
    s = n.fw()
    R['end'] = dict(fsm=s['fsm'], faults=s['faults'], fw_resyncs=s['late'], diag=n.diag,
                    imu_a_msgs=n.n_imu, imu_stamp_age_ms_median=sorted(n.imu_stamp_lag)[len(n.imu_stamp_lag) // 2]
                    if n.imu_stamp_lag else None)
    print('END', json.dumps(R['end']), flush=True)
    with open(out_path, 'w') as f:
        json.dump(R, f, indent=1)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
