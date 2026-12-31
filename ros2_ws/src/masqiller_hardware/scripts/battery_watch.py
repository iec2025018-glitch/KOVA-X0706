#!/usr/bin/env python3
"""Watch /battery_state, publish /battery_alarm and /diagnostics, optionally run a shutdown command.

The Teensy already limits speed and stops the motors; nothing warned a person, and the Jetson and LiDAR keep
draining the pack after that stop. Off unless started:
  ros2 run masqiller_hardware battery_watch.py --ros-args -p shutdown_command:="systemctl poweroff"
shutdown_command is empty by default (warn only).
"""
import shlex
import subprocess

import rclpy
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from battery_watch_core import NAMES, OK, BatteryWatch


class Watch(Node):
    def __init__(self):
        super().__init__('battery_watch')
        cells = self.declare_parameter('cells', 3).value
        self.cmd = self.declare_parameter('shutdown_command', '').value
        self.w = BatteryWatch(cells=cells)
        self.last, self.volts, self.done = None, 0.0, False
        self.alarm = self.create_publisher(String, '/battery_alarm', 10)
        self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(BatteryState, '/battery_state', self.on_bat, 10)
        self.create_timer(2.0, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_bat(self, m):
        t, self.volts = self.now(), m.voltage
        dt = 0.0 if self.last is None else min(t - self.last, 1.0)
        self.last = t
        level, due = self.w.step(m.voltage, dt)
        if due and self.cmd and not self.done:
            self.done = True
            self.get_logger().error('battery critical: running shutdown command')
            subprocess.Popen(shlex.split(self.cmd))

    def report(self):
        if self.last is None or self.now() - self.last > 3.0:
            level, text = 1, 'NO DATA: battery voltage is not being reported'
        else:
            level, text = self.w.level, f'{NAMES[self.w.level]}: {self.volts:.2f} V'
        if level != OK:
            self.get_logger().warning(text)
        self.alarm.publish(String(data=text))
        d = DiagnosticArray()
        d.header.stamp = self.get_clock().now().to_msg()
        sev = DiagnosticStatus.OK if level == OK else DiagnosticStatus.WARN if level < 3 else DiagnosticStatus.ERROR
        d.status = [DiagnosticStatus(level=sev, name='masqiller: battery', message=text)]
        self.diag.publish(d)


def main():
    rclpy.init()
    try:
        rclpy.spin(Watch())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # only swallow errors raised while shutting down
            raise


if __name__ == '__main__':
    main()
