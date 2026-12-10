#!/usr/bin/env python3
"""C1 slope ladder on the validation_courses world, every angle in one sim (robot teleported to each start).
Profile per angle (C1_std): settle 4 s, vx 0.3 for 6 s (1 m run-up, ~0.8 m up), hold 5 s, vx -0.3 for 6 s.
Measures progress up the board (x - 1.0 along the slope, from gz model pose), outcome, creep in the hold,
max pitch, mean battery current if /battery_state exists. Env SLOPES (default 5,10,15,20,25).
classify() is the outcome rule on its own (no ROS), so regress/offline.py can test it on synthetic traces."""
import json, math, os, re, subprocess, time
W = 'validation_courses'
Y = {5: 2.5, 10: 5.0, 15: 7.5, 20: 10.0, 25: 12.5}


def classify(a, up, p1, p2, hold_log, cur=()):
    """a: slope deg; up: poses [x y z roll pitch yaw] every 0.5 s sim during the drive; p1 / p2: pose at the start /
    end of the 5 s hold; hold_log: poses every 0.5 s during the hold; cur: |battery current| samples (A)."""
    ca = math.cos(math.radians(a))
    prog = max(0.0, (p1[0] - 1.0) / ca) if p1 else None          # distance up the incline at the hold (robot centre)
    ph = hold_log[2] if len(hold_log) > 2 else p1                  # ~1 s into the hold: after the 0.6 m/s^2 ramp-down
    creep = (math.hypot(p2[0] - ph[0], p2[2] - ph[2]) * 1e3) if ph and p2 else None
    slid_back = p1 and p2 and p2[0] < p1[0] - 0.02
    # climb speed over the last ~2 s of the drive (samples every 0.5 s sim). 'slow' needs a steady climb: every one of
    # the last 4 half-second steps must gain ground (a robot rocking in place on a steep board gives a noisy +v_end)
    v_end = ((up[-1][0] - up[-5][0]) / ca / 2.0) if len(up) >= 5 else None
    steady = len(up) >= 5 and all(up[k][0] - up[k - 1][0] > 0.005 for k in range(len(up) - 4, len(up)))
    return dict(v_end_mps=round(v_end, 3) if v_end is not None else None, progress_m=round(prog, 3) if prog is not None else None, creep_mm=round(creep, 1) if creep is not None else None,
                max_pitch_deg=round(max(abs(math.degrees(p[4])) for p in up), 1) if up else None,
                outcome='success' if prog and prog >= 0.70 else ('slide' if slid_back else ('slow' if steady and v_end and v_end > 0.03 else 'stall')),
                mean_batt_a=round(sum(cur) / len(cur), 2) if cur else None)


def pose(tries=4):
    # retry: under load `gz model -p` sometimes returns no pose (service request timeout); p1 / p2 must not be None
    for _ in range(tries):
        try:
            out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
        except subprocess.TimeoutExpired:
            out = ''
        rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        if len(rows) >= 2:
            return rows[-2] + rows[-1]
    return None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import BatteryState
    rclpy.init(); n = Node('slope_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from cmd_keepalive import CmdKeepAlive
    ka = CmdKeepAlive(pub)   # keeps /cmd_vel alive while pose() blocks (see cmd_keepalive.py)
    bat = {'i': []}
    n.create_subscription(BatteryState, '/battery_state', lambda m: bat['i'].append(m.current), 10)
    now = lambda: n.get_clock().now().nanoseconds * 1e-9
    end = time.time() + 120
    while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)

    def hold(s, vx, log=None):
        ka.set(vx); t0 = now(); last = -1
        while now() - t0 < s:
            rclpy.spin_once(n, timeout_sec=0.02)
            if log is not None and now() - last > 0.5:
                last = now(); p = pose()
                if p: log.append(p)
    rep = {}
    for a in [int(v) for v in os.environ.get('SLOPES', '5,10,15,20,25').split(',')]:
        q = f'name: "masqiller", position: {{x: 0.0, y: {Y[a]}, z: 0.15}}, orientation: {{w: 1.0}}'
        subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', q], capture_output=True)
        hold(4.0, 0.0); bat['i'].clear()
        up = []; hold(6.0, 0.3, up)
        p1 = pose(); hold_log = []; hold(5.0, 0.0, hold_log); p2 = pose()
        cur = [abs(c) for c in bat['i']]
        hold(6.0, -0.3); hold(2.0, 0.0)
        rep[a] = classify(a, up, p1, p2, hold_log, cur)
        print(a, rep[a], flush=True)
    print('REPORT ' + json.dumps(dict(case=os.environ.get('CASE', ''), slopes=rep)))


if __name__ == '__main__':
    main()
