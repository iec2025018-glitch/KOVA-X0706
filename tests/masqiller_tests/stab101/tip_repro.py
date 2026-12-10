#!/usr/bin/env python3
"""Reproduce and instrument the Rubicon tip-over seen in dof_demo steps 27-28.

CASE (env):
  full      run dof_demo.py unchanged (subprocess) and log alongside it
  isolated  only step 27 (forward 0.2 m/s + expand to +108 mm) and 28 (crab 0.2 m/s + compress to -120 mm), from spawn
  separate  same moves, but the width changes while stopped, then drive
  nowidth   same drives with the width left at home
Logs IMU roll/pitch, width, springs, steer at ~20 Hz; prints the peak tilt per step and a REPORT line.
Writes the full trace to results/tip_<CASE>.csv.
"""
import csv, json, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Float64

L = ['front_left', 'front_right', 'rear_left', 'rear_right']
CASE = os.environ.get('CASE', 'isolated')
V = 0.2
HERE = os.path.dirname(os.path.abspath(__file__))


class Log(Node):
    def __init__(s):
        super().__init__('tip_repro', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.js, s.rp, s.step, s.rows = None, (0.0, 0.0), 'start', []
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.wid = s.create_publisher(Float64, '/track_width_offset', 10)
        s.create_subscription(JointState, '/joint_states', s.on_js, 20)
        s.create_subscription(Imu, '/imu/data', s.on_imu, 50)
        s.last = 0.0

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_imu(s, m):
        q = m.orientation
        s.rp = (math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))),
                math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))))

    def on_js(s, m):
        s.js = dict(zip(m.name, m.position))
        t = s.now()
        if t - s.last < 0.05:
            return
        s.last = t
        j = s.js
        g = lambda k: j.get(k, float('nan'))
        s.rows.append(dict(t=round(t, 3), step=s.step, roll=round(s.rp[0], 2), pitch=round(s.rp[1], 2),
                           wl_mm=round(1e3 * g('width_left_joint'), 1), wr_mm=round(1e3 * g('width_right_joint'), 1),
                           **{f'susp_{l}': round(1e3 * g(f'{l}_suspension_joint'), 1) for l in L},
                           **{f'steer_{l}': round(math.degrees(g(f'{l}_steer_joint')), 1) for l in L}))

    def drive(s, name, secs, vel=(0, 0, 0), width=None):
        s.step = name
        t0 = s.now()
        while s.now() - t0 < secs:
            t = Twist(); t.linear.x, t.linear.y, t.angular.z = map(float, vel)
            s.cmd.publish(t)
            if width is not None:
                s.wid.publish(Float64(data=float(width)))
            rclpy.spin_once(s, timeout_sec=0.02)


def main():
    rclpy.init(); n = Log()
    end = time.time() + 120
    while (n.count_subscribers('/cmd_vel') == 0 or n.js is None or n.now() < 1.0) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.drive('settle', 3.0)
    if CASE == 'full':
        p = subprocess.Popen([sys.executable, os.path.join(HERE, 'dof_demo.py')], stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, bufsize=1)

        def reader():
            for line in p.stdout:
                if line.startswith('>>>'):
                    n.step = line[3:].strip()[:40]
        th = threading.Thread(target=reader, daemon=True); th.start()
        while p.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.05)
    elif CASE == 'isolated':
        n.drive('27 fwd+expand', 5, (V, 0, 0), 0.108)
        n.drive('28 crab+compress', 6, (0, V, 0), -0.12)
        n.drive('29 home', 4, (0, 0, 0), 0.0)
    elif CASE == 'separate':
        n.drive('27a expand (stopped)', 3, (0, 0, 0), 0.108)
        n.drive('27b fwd', 5, (V, 0, 0), 0.108)
        n.drive('28a compress (stopped)', 4, (0, 0, 0), -0.12)
        n.drive('28b crab', 6, (0, V, 0), -0.12)
        n.drive('29 home', 4, (0, 0, 0), 0.0)
    elif CASE == 'nowidth':
        n.drive('27 fwd', 5, (V, 0, 0), 0.0)
        n.drive('28 crab', 6, (0, V, 0), 0.0)
        n.drive('29 stop', 4, (0, 0, 0), 0.0)
    n.drive('end', 1.0)
    rows = n.rows
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    with open(os.path.join(HERE, 'results', f'tip_{CASE}.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    steps, rep = [], {}
    for r in rows:
        if r['step'] not in steps:
            steps.append(r['step'])
    for st in steps:
        rs = [r for r in rows if r['step'] == st]
        k = max(rs, key=lambda r: max(abs(r['roll']), abs(r['pitch'])))
        susp = [r[f'susp_{l}'] for r in rs for l in L]
        rep[st] = dict(max_roll=max(abs(r['roll']) for r in rs), max_pitch=max(abs(r['pitch']) for r in rs),
                       at_t=k['t'], width_at_peak=[k['wl_mm'], k['wr_mm']],
                       susp_range=[min(susp), max(susp)], tipped=any(max(abs(r['roll']), abs(r['pitch'])) > 45 for r in rs))
        print(f"{st:42s} roll {rep[st]['max_roll']:6.1f}  pitch {rep[st]['max_pitch']:6.1f}  width {k['wl_mm']},{k['wr_mm']} mm"
              f"  susp {rep[st]['susp_range']}  {'TIPPED' if rep[st]['tipped'] else ''}", flush=True)
    print('REPORT ' + json.dumps(dict(case=CASE, tipped=any(v['tipped'] for v in rep.values()),
                                      worst=max(rep.items(), key=lambda kv: max(kv[1]['max_roll'], kv[1]['max_pitch']))[0])))


if __name__ == '__main__':
    main()
