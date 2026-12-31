#!/usr/bin/env python3
"""Sim check of chassis_feedback: free width changes, a lift raise, then two static walls that block widening."""
import json
import os
import subprocess
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Empty, Float64, String

WORLD = os.environ.get('WORLD', 'flat')


class T(Node):
    def __init__(self):
        super().__init__('chassis_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pw = self.create_publisher(Float64, '/track_width_offset', 10)
        self.ph = self.create_publisher(Float64, '/ride_height', 10)
        self.pr = self.create_publisher(Empty, '/chassis/reset', 10)
        self.pa = self.create_publisher(String, '/chassis/ack', 10)
        self.st = None
        self.reports = []
        self.create_subscription(String, '/chassis/status', lambda m: setattr(self, 'st', json.loads(m.data)), 10)
        self.create_subscription(String, '/chassis/report', lambda m: self.reports.append(json.loads(m.data)), 20)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def run(self, seconds, w=None, h=None, label=''):
        t0, last, states = None, 0.0, set()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            t = self.now()
            if t <= 0:
                continue
            t0 = t0 or t
            if t - last >= 0.2:
                last = t
                if w is not None:
                    self.pw.publish(Float64(data=w))
                if h is not None:
                    self.ph.publish(Float64(data=h))
            if self.st:
                states.add(self.st['width_state'])
            if t - t0 >= seconds:
                break
        s = self.st or {}
        meas = s.get('width_measured')
        print(f"{label}: target_w={w} measured_w={None if meas is None else round(meas, 4)} states={sorted(states)} "
              f"stopped={s.get('rover_stopped')} legs={[round(x, 4) for x in (s.get('leg_height') or [])]} "
              f"problems={[p['part'] for p in s.get('problems', [])]}", flush=True)
        return s


def wall(name, y):
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>0 {y} 0.2 0 0 0</pose><link name="l">'
           '<collision name="c"><geometry><box><size>0.8 0.04 0.4</size></box></geometry></collision>'
           '<visual name="v"><geometry><box><size>0.8 0.04 0.4</size></box></geometry></visual></link></model></sdf>')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/create', '--reqtype', 'gz.msgs.EntityFactory',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '10000', '--req', f"sdf: '{sdf}'"],
                       capture_output=True, text=True, timeout=30)
    print('wall', name, y, r.stdout.strip(), r.stderr.strip()[:200], flush=True)


def main():
    rclpy.init()
    n = T()
    n.run(8, label='settle')
    n.run(10, w=0.08, label='widen 0.08')
    n.run(10, w=-0.08, label='narrow -0.08')
    n.run(10, w=0.0, label='home')
    n.run(12, w=0.0, h=0.06, label='lift 60 mm')
    n.run(12, w=0.0, h=0.0, label='lift 0')
    false_reports = len(n.reports)
    print('reports before blocking:', false_reports, [r['message'] for r in n.reports], flush=True)
    # outer extent at home is about y = +-0.36 m; inner face of each wall at +-0.39
    wall('wall_l', 0.41)
    wall('wall_r', -0.41)
    n.run(30, w=0.10, label='widen into walls')
    for r in n.reports[false_reports:]:
        print('REPORT', r['state'], '|', r['message'], '|', r['action'], flush=True)
    n.pa.publish(String(data='ignore width'))
    s = n.run(6, w=0.10, label='after ignore width')
    print('ignored', s.get('ignored'), 'stopped', s.get('rover_stopped'), 'width cmd', s.get('width_cmd'), flush=True)
    n.pr.publish(Empty())
    n.run(10, w=0.0, label='after reset, home')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
