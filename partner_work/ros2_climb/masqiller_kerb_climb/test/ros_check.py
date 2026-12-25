#!/usr/bin/env python3
"""ros_check.py refuse|stops|hold|climb: sends requests to a running kerb_climb node and checks what it publishes. 'refuse' needs no robot; the others need
ros_fake_robot.py, swerve_driver.py (passthrough on) and lift_arbiter.py running. Prints one line per check."""
import json, math, sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


class Check(Node):
    def __init__(s):
        super().__init__('ros_check'); s.st = {}; s.mod = []; s.ovr = []; s.lift = []; s.wheel = []; s.truth = {}; s.bad = 0; F = Float64MultiArray
        s.req = s.create_publisher(String, '/kerb_climb/request', 10); s.fault = s.create_publisher(String, '/sim_fault', 10); S = s.create_subscription
        S(String, '/kerb_climb/status', lambda m: setattr(s, 'st', json.loads(m.data)), 10); S(String, '/sim_truth', lambda m: setattr(s, 'truth', json.loads(m.data)), 10)
        for tp, l in (('/lift_controller/commands', s.lift), ('/wheel_controller/commands', s.wheel)): S(F, tp, lambda m, l=l: l.append((time.time(), list(m.data))), 10)
    def listen(s):                                   # only in tests with a real driver: the node counts listeners before it starts
        S = s.create_subscription; S(Float64MultiArray, '/rl_skill/module_cmd', lambda m: s.mod.append((time.time(), list(m.data))), 10); S(Float64MultiArray, '/reconfig/corner_override', lambda m: s.ovr.append((time.time(), list(m.data))), 10)
    def wait(s, f, sec):
        t = time.time()
        while time.time() - t < sec:
            rclpy.spin_once(s, timeout_sec=.05)
            if f and f(): return True
        return False
    def send(s, **k): s.req.publish(String(data=json.dumps(k)))
    def state(s, x, sec): return s.wait(lambda: s.st.get('state') == x, sec)
    def ok(s, name, c, extra=''): s.bad += not c; print('ok  ' if c else 'FAIL', name, extra, flush=True)
    def handed_back(s): m, o = s.mod[-1][1], s.ovr[-1][1]; return all(map(math.isnan, m[:4] + m[8:] + o)) and m[4:8] == [0.] * 4


def main():
    rclpy.init(); c = Check(); w = sys.argv[1]; c.ok('status arrives', c.wait(lambda: c.st and c.req.get_subscription_count(), 15), c.st)
    if w == 'refuse':
        c.wait(None, 1); c.send(start=True); c.state('failed', 3); c.ok('start refused', c.st.get('state') == 'failed', c.st.get('reason'))
        c.req.publish(String(data='not json')); c.wait(None, 1); c.ok('bad text ignored', c.st.get('state') == 'failed')
    else: c.listen(); c.ok('robot runs', c.wait(lambda: c.truth, 20)); c.wait(None, 1); c.ok('silent before a request', not c.mod and not c.ovr)
    if w == 'stops':
        c.send(start=True); c.ok('starts', c.state('running', 6), c.st); c.ok('wheels turn', c.wait(lambda: c.wheel and max(map(abs, c.wheel[-1][1])) > .1, 40), c.st.get('phase')); a, n = c.st['t'], len(c.mod); c.wait(lambda: c.st['t'] > a + 3, 20); f = (len(c.mod) - n) / (c.st['t'] - a); c.ok('about 20 commands per second of ROS time', 17 < f < 23, f'{f:.1f}')
        c.send(cancel=True); c.ok('cancel ends it', c.state('failed', 1), c.st.get('reason')); c.wait(None, .6); c.ok('hands back', c.handed_back()); n = len(c.mod); c.wait(None, 1.5); c.ok('silent after', len(c.mod) == n); c.ok('wheels stopped', max(map(abs, c.wheel[-1][1])) < .01)
        for f, lim in (('no_camera', 3), ('no_imu', 2), ('no_joints', 2)):
            c.send(start=True); a = c.state('running', 6); c.wait(None, 2); c.fault.publish(String(data=f)); t = time.time(); b = c.state('failed', lim); c.ok(f'{f} stops it', a and b, f'{c.st.get("reason")} after {time.time() - t:.1f} s'); c.wait(None, .5); c.ok('hands back', c.handed_back()); c.fault.publish(String(data='')); c.wait(None, 1)
    if w == 'hold':
        c.send(start=True); c.ok('starts', c.state('running', 6)); c.ok('a wheel goes up', c.wait(lambda: c.st.get('phase') in ('carry', 'down'), 150), c.st); c.fault.publish(String(data='no_imu')); c.ok('lost IMU half way: holds', c.state('holding', 2), c.st.get('reason'))
        c.wait(None, .5); l = c.lift[-1][1]; c.fault.publish(String(data='')); c.wait(None, 4); c.ok('lifts frozen', c.lift[-1][1] == l, l); c.ok('wheels 0', max(map(abs, c.wheel[-1][1])) < .01); c.send(start=True); c.wait(None, .5); c.ok('start refused while holding', c.st.get('state') == 'holding')
        c.send(release=True); c.ok('release', c.state('failed', 1)); c.wait(None, 1.5); c.ok('hands back', c.handed_back()); c.ok('arbiter has the lifts again', c.lift[-1][1] != l, c.lift[-1][1])
    if w == 'climb':
        c.send(start=True); c.ok('starts', c.state('running', 6)); t = time.time(); c.wait(lambda: c.st.get('state') != 'running', 900); c.wait(None, 1.5); c.ok('climbed', c.st.get('state') == 'succeeded', c.st); c.ok('really on top (simulator)', c.truth.get('on_top'), f'{time.time() - t:.0f} s, longest pause of this computer {c.truth.get("longest_wall_gap")} s'); c.ok('hands back', c.handed_back())
    print('checks failed:', c.bad); rclpy.try_shutdown(); sys.exit(bool(c.bad))


main()
