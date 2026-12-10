#!/usr/bin/env python3
"""lift_arbiter: the single writer of /lift_controller/commands when the reconfiguration stack runs.

Why: corner_leveler.py publishes all four lift targets at 20 Hz; anything else that wants a corner (the stuck-wheel
extraction of the behaviour tree, a future step-climbing posture) would fight it on the same topic. The reconfig
launch therefore remaps the leveler's output to /corner_leveler/lift_commands (its code is unchanged) and this node
merges, per corner, by priority:
  1. override   /reconfig/corner_override (Float64MultiArray FL FR RL RR, NaN = no override for that corner),
                valid for override_ttl s after each message (the owner must keep publishing)
  2. leveler    /corner_leveler/lift_commands, while fresher than leveler_timeout s
  3. base       base_topic (/reconfig/ride_height: the policy's common lift; the leveler's base too)
Height requests from the policy never bypass the leveler: they go to its base (the reconfig launch remaps the leveler's
/ride_height input to /reconfig/ride_height, so swerve_driver.py, which writes all four lifts on /ride_height, stays
out of it), and the leveler
and adds its lean / load-balance corrections on top (corrections only raise corners above the base).
Every output is clamped to 0..0.080 m. /lift_arbiter/state (String JSON) reports the source per corner.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String

LIFT_MAX = 0.080


class LiftArbiter(Node):
    def __init__(self):
        super().__init__('lift_arbiter')
        self.ttl = self.declare_parameter('override_ttl', 1.0).value
        self.lev_timeout = self.declare_parameter('leveler_timeout', 0.5).value
        rate = self.declare_parameter('rate', 20.0).value
        self.base = self.declare_parameter('base_height', 0.0).value
        self.lev = None; self.t_lev = None
        self.ovr = None; self.t_ovr = None
        self.pub = self.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        self.pub_s = self.create_publisher(String, '/lift_arbiter/state', 10)
        self.create_subscription(Float64MultiArray, '/corner_leveler/lift_commands', self.on_lev, 10)
        self.create_subscription(Float64MultiArray, '/reconfig/corner_override', self.on_ovr, 10)
        self.create_subscription(Float64, self.declare_parameter('base_topic', '/reconfig/ride_height').value,
                                 self.on_base, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.last_src = None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lev(self, m):
        if len(m.data) == 4:
            self.lev, self.t_lev = list(m.data), self.now()

    def on_ovr(self, m):
        if len(m.data) == 4:
            self.ovr, self.t_ovr = list(m.data), self.now()

    def on_base(self, m):
        self.base = min(max(m.data, 0.0), LIFT_MAX)

    def tick(self):
        t = self.now()
        lev_ok = self.lev is not None and t - self.t_lev < self.lev_timeout
        ovr_ok = self.ovr is not None and t - self.t_ovr < self.ttl
        out, src = [], []
        for i in range(4):
            if ovr_ok and self.ovr[i] is not None and math.isfinite(self.ovr[i]):
                out.append(self.ovr[i]); src.append('override')
            elif lev_ok:
                out.append(self.lev[i]); src.append('leveler')
            else:
                out.append(self.base); src.append('base')
        out = [min(max(float(v), 0.0), LIFT_MAX) for v in out]
        self.pub.publish(Float64MultiArray(data=out))
        if src != self.last_src or int(t * 2) % 2 == 0:
            self.pub_s.publish(String(data=json.dumps(dict(src=src, lifts=[round(v, 4) for v in out]))))
            self.last_src = src


def main():
    rclpy.init()
    n = LiftArbiter()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
