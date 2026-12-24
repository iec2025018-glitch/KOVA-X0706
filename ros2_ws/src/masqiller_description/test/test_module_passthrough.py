#!/usr/bin/env python3
"""swerve_driver module passthrough (opt-in, 24 Dec RL bridge): python3 -m pytest -q test_module_passthrough.py

1 ModulePassthrough alone: clamps, NaN handling, steering slew, watchdog.
2 the real SwerveDriver.step() on a node with a fake clock and recording publishers (no ROS graph traffic, no spin):
  default = off (no subscription, twist driving unchanged); on: module commands drive the controllers; > 0.2 s without
  a command -> back to /cmd_vel driving from rest; hard stop still wins.
"""
import math
import os
import sys

os.environ.setdefault('ROS_DOMAIN_ID', '91'); os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
import swerve_driver as D  # noqa: E402


# ------------------------------------------------------------------ 1 the pure class
def test_clamp_nan_and_lengths():
    p = D.ModulePassthrough(timeout=0.2, steer_rate=2.7, max_wheel=15.0)
    assert not p.command([0.0] * 5, 0.0) and p.t_last is None          # wrong length ignored
    assert p.command([3.0, -3.0, float('nan'), 0.2, 40.0, -40.0, float('nan'), 1.0], 0.0)
    assert p.steer[:2] == [math.pi / 2, -math.pi / 2] and math.isnan(p.steer[2]) and p.steer[3] == 0.2
    assert p.wheel == [15.0, -15.0, 0.0, 1.0] and p.lift is None and p.width is None
    p.command([0.0] * 8 + [0.1, 0.02, 0.04, -1.0] + [0.2, 0.0], 0.1)
    assert p.lift == [0.08, 0.02, 0.04, 0.0] and abs(p.width - 0.1) < 1e-12     # width = mean of L R, clamped
    p.command([0.0] * 8 + [float('nan')] * 4 + [float('nan'), -0.5], 0.2)
    assert p.lift is None and p.width == -0.120


def test_slew_and_hold():
    p = D.ModulePassthrough(steer_rate=2.7)
    p.command([1.0, -1.0, float('nan'), 0.0, 0, 0, 0, 0], 0.0)
    a = [0.0, 0.0, 0.3, 0.0]
    for _ in range(10):
        a, _ = p.step(a, 0.02)
    assert abs(a[0] - 0.54) < 1e-9 and abs(a[1] + 0.54) < 1e-9 and a[2] == 0.3 and a[3] == 0.0   # NaN holds
    a, _ = p.step(a, 0.02, rate_scale=[0.5, 1, 1, 1])
    assert abs(a[0] - 0.567) < 1e-9


def test_watchdog():
    p = D.ModulePassthrough(timeout=0.2)
    assert not p.active(0.0)
    p.command([0.0] * 8, 1.0)
    assert p.active(1.0) and p.active(1.2) and not p.active(1.21)


# ------------------------------------------------------------------ 2 the driver
class T:
    """rclpy Time stand-in: nanoseconds and subtraction."""
    def __init__(self, ns):
        self.nanoseconds = int(ns)

    def __sub__(self, o):
        return T(self.nanoseconds - o.nanoseconds)


class Clock:
    def __init__(self):
        self.t = 100.0

    def now(self):
        return T(self.t * 1e9)


class Rec:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(list(m.data))


def make(topic=''):
    """a real SwerveDriver; the topic comes through the env default MASQ_DRIVER_MODULE_PASSTHROUGH (None = unset),
    then the clock and the publishers are swapped for fakes."""
    if not rclpy.ok():
        rclpy.init()
    os.environ.pop('MASQ_DRIVER_MODULE_PASSTHROUGH', None)
    if topic:
        os.environ['MASQ_DRIVER_MODULE_PASSTHROUGH'] = topic
    n = D.SwerveDriver()
    os.environ.pop('MASQ_DRIVER_MODULE_PASSTHROUGH', None)
    clk = Clock()
    n.get_clock = lambda: clk
    n.last = T(0)                                                 # /cmd_vel stale
    n.steer_pos = [0.0] * 4; n.widths = [0.0, 0.0]
    n.pub_s, n.pub_w, n.pub_l, n.pub_t = Rec(), Rec(), Rec(), Rec()
    return n, clk


def run(n, clk, secs, dt=0.02, cmd=None, twist=None):
    for _ in range(int(round(secs / dt))):
        clk.t += dt
        if cmd is not None:
            n.pt.command(cmd, clk.t)
        if twist is not None:
            m = Twist(); m.linear.x = twist; n.cmd = m; n.last = clk.now()
        n.step()


def test_default_off_unchanged():
    n, clk = make(None)
    assert n.pt is None
    run(n, clk, 1.0, twist=0.2)
    assert n.pub_w.msgs[-1][0] > 4.0                               # normal twist driving (0.2 m/s / 0.04 m)
    n.destroy_node()


def test_passthrough_drives_then_watchdog_falls_back():
    n, clk = make('/rl_skill/module_cmd')
    assert n.pt is not None
    cmd = [0.4, 0.4, -0.4, -0.4, 6.0, 6.0, 6.0, 6.0]
    run(n, clk, 0.5, cmd=cmd, twist=0.0)                           # a zero twist arrives too: passthrough wins
    assert n.pub_w.msgs[-1] == [6.0] * 4 and abs(n.pub_s.msgs[-1][0] - 0.4) < 1e-9 and n.pt_on
    run(n, clk, 0.1)                                               # 0.1 s silence: still passthrough (watchdog 0.2)
    assert n.pt_on and n.pub_w.msgs[-1] == [6.0] * 4
    run(n, clk, 0.16)                                              # > 0.2 s: back to /cmd_vel (stale -> wheels 0)
    assert not n.pt_on and n.pub_w.msgs[-1] == [0.0] * 4 and n.v == [0.0, 0.0, 0.0]
    run(n, clk, 1.0, twist=0.2)                                    # normal driving resumes, from rest (ramped)
    assert n.pub_w.msgs[-1][0] > 4.0
    n.destroy_node()


def test_hard_stop_wins():
    n, clk = make('/rl_skill/module_cmd')
    n.hard_stop = True
    run(n, clk, 0.2, cmd=[0.0] * 4 + [8.0] * 4)
    assert n.pub_w.msgs[-1] == [0.0] * 4
    n.destroy_node()


def test_width_through_ramp():
    n, clk = make('/rl_skill/module_cmd')
    n.w_js = True; n.width = 0.0
    run(n, clk, 0.4, cmd=[0.0] * 8 + [float('nan')] * 4 + [0.06, 0.06])
    assert n.w_target == 0.06 and n.pub_t.msgs and 0.0 < n.pub_t.msgs[-1][0] <= 0.06   # ramped at width_cmd_rate
    n.destroy_node()


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main(['-q', __file__]))
