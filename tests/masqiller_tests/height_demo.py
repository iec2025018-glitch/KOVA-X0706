#!/usr/bin/env python3
"""Ride-height demonstration for masqiller in a running, visible world.

1. whole chassis up/down through /ride_height (the driver's interface, all four lead screws together):
   0 -> 80 mm -> 0 -> 40 mm (mid height);
2. single-axis posture with per-corner lifts on /lift_controller/commands: nose up, nose down, roll left,
   roll right, then back level, then home (0).
Prints lift positions, body height (gz model pose z) and body pitch/roll after each step; JSON REPORT at the end.
Env: ROS_DOMAIN_ID / GZ_PARTITION of the session. Lifts move at 12 mm/s (lead screw), so 80 mm takes ~7 s sim.
"""
import json, math, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Float64, Float64MultiArray

L = ['front_left', 'front_right', 'rear_left', 'rear_right']


def body_pose():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return rows[-2] + rows[-1] if len(rows) >= 2 else None    # x y z roll pitch yaw


class Demo(Node):
    def __init__(s):
        super().__init__('height_demo', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.rh = s.create_publisher(Float64, '/ride_height', 10)
        s.lift = s.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        s.js = {}
        s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(dict(zip(m.name, m.position))), 20)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def camera(s):
        subprocess.Popen(['gz', 'service', '-s', '/gui/move_to', '--reqtype', 'gz.msgs.StringMsg', '--reptype',
                          'gz.msgs.Boolean', '--timeout', '3000', '--req', 'data: "masqiller"'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def lifts(s):
        return [s.js.get(f'{c}_lift_joint', float('nan')) for c in L]

    def go(s, name, ride=None, corners=None, settle=1.5, timeout=25.0):
        print(f'\n>>> {name}', flush=True)
        s.camera()
        target = [ride] * 4 if ride is not None else corners
        t0 = s.now(); k = 0
        while s.now() - t0 < timeout:
            if k % 25 == 0:      # re-send now and then; the actuator keeps the last target
                if ride is not None: s.rh.publish(Float64(data=float(ride)))
                else: s.lift.publish(Float64MultiArray(data=[float(v) for v in corners]))
            rclpy.spin_once(s, timeout_sec=0.02); k += 1
            if k % 50 == 0:
                print('    lifts mm', [round(1e3 * v, 1) for v in s.lifts()], flush=True)
            if all(abs(a - b) < 0.0015 for a, b in zip(s.lifts(), target)):
                break
        t1 = s.now()
        while s.now() - t1 < settle: rclpy.spin_once(s, timeout_sec=0.02)
        p = body_pose()
        r = dict(step=name, target_mm=[round(1e3 * v, 1) for v in target], lifts_mm=[round(1e3 * v, 1) for v in s.lifts()],
                 took_s=round(t1 - t0, 1),
                 body_z=round(p[2], 4) if p else None,
                 roll_deg=round(math.degrees(p[3]), 1) if p else None, pitch_deg=round(math.degrees(p[4]), 1) if p else None)
        print(f"    reached {r['lifts_mm']} in {r['took_s']} s | body z {r['body_z']} m, roll {r['roll_deg']} deg, "
              f"pitch {r['pitch_deg']} deg", flush=True)
        s.camera()
        return r


def main():
    rclpy.init(); d = Demo()
    end = time.time() + 180
    while (not d.js or d.now() < 1.0 or d.count_subscribers('/lift_controller/commands') == 0) and time.time() < end:
        rclpy.spin_once(d, timeout_sec=0.1)
    print('=== masqiller ride-height demo: watch the Gazebo window ===', flush=True)
    p0 = body_pose(); z0 = p0[2] if p0 else None
    rep = {'start_body_z': z0, 'steps': []}
    S = rep['steps'].append
    S(d.go('WHOLE CHASSIS UP to 80 mm (all four lead screws)', ride=0.08))
    S(d.go('WHOLE CHASSIS DOWN to 0 mm', ride=0.0))
    S(d.go('WHOLE CHASSIS UP to 80 mm again', ride=0.08))
    S(d.go('mid height 40 mm', ride=0.04))
    S(d.go('NOSE UP: front lifts 70 mm, rear 10 mm', corners=[0.07, 0.07, 0.01, 0.01]))
    S(d.go('NOSE DOWN: front 10 mm, rear 70 mm', corners=[0.01, 0.01, 0.07, 0.07]))
    S(d.go('ROLL: left side 70 mm, right side 10 mm', corners=[0.07, 0.01, 0.07, 0.01]))
    S(d.go('ROLL: right side 70 mm, left side 10 mm', corners=[0.01, 0.07, 0.01, 0.07]))
    S(d.go('LEVEL at 40 mm', ride=0.04))
    S(d.go('HOME: chassis down to 0 mm', ride=0.0))
    ups = [s['body_z'] for s in rep['steps'] if s['body_z'] is not None]
    if ups: rep['body_z_range_m'] = [min(ups), max(ups)]
    print('\nDEMO DONE', flush=True)
    print('REPORT ' + json.dumps(rep), flush=True)
    d.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
