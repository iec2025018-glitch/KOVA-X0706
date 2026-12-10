"""Physics check for masqiller in one world (headless). Prints one JSON report.

Measures, against Gazebo ground truth (gz model -p) and /joint_states:
  rest: real-time factor, body jitter, suspension sag, tilt
  moves: forward, reverse, sideways, diagonal 45 deg, spin, full-speed sprint:
         achieved body velocity vs command, wheel slip, tilt, suspension travel, wheel/steer rates vs motor limits
"""
import json, math, os, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

WORLD = os.environ['WORLD']
R_WHEEL = 0.040
LEGS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def gt():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw, wall=time.time())


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Rec(Node):
    def __init__(s):
        super().__init__('physics_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.pub = s.create_publisher(Twist, '/cmd_vel', 10)
        import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from cmd_keepalive import CmdKeepAlive
        s.ka = CmdKeepAlive(s.pub)   # keeps /cmd_vel alive while gt() blocks at the sample marks
        s.log = []
        s.create_subscription(JointState, '/joint_states', s.on_js, 100)

    def on_js(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        s.log.append((t, dict(zip(m.name, m.position)), dict(zip(m.name, m.velocity))))

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_for(s, wall):
        end = time.time() + wall
        while time.time() < end:
            rclpy.spin_once(s, timeout_sec=0.02)

    def drive(s, vx, vy, wz, sim_s):
        """publish for sim_s sim-seconds; ground truth at 40 % and 95 % of the run"""
        s.ka.set(vx, vy, wz)
        t0 = s.now(); i0 = len(s.log); marks = [0.4, 0.95]; samples = []; tilt = 0.0
        while s.now() - t0 < sim_s:
            rclpy.spin_once(s, timeout_sec=0.02)
            if marks and s.now() - t0 >= marks[0] * sim_s:
                marks.pop(0); g = gt(); g['sim'] = s.now(); samples.append(g)
                tilt = max(tilt, abs(g['roll']), abs(g['pitch']))
        s.ka.set(); t1 = s.now()
        while s.now() - t1 < 1.0:
            rclpy.spin_once(s, timeout_sec=0.02)
        return samples, s.log[i0:], tilt


def body_vel(a, b):
    dt = b['sim'] - a['sim']; c, s_ = math.cos(a['yaw']), math.sin(a['yaw'])
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    return (c * dx + s_ * dy) / dt, (-s_ * dx + c * dy) / dt, wrap(b['yaw'] - a['yaw']) / dt, (b['z'] - a['z']) / dt, dt


def main():
    rclpy.init(); n = Rec()
    end = time.time() + 60
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.spin_for(float(os.environ.get('SETTLE', '3')))   # wall seconds before the rest measurement
    rep = {'world': WORLD}
    # ---------------- rest ----------------
    w0, s0 = time.time(), n.now(); poses = []
    for _ in range(6):
        poses.append(gt()); n.spin_for(0.6)
    w1, s1 = time.time(), n.now()
    zs = [p['z'] for p in poses]; xs = [p['x'] for p in poses]; ys = [p['y'] for p in poses]
    last = n.log[-1]
    rep['rest'] = dict(
        rtf=round((s1 - s0) / (w1 - w0), 3),
        z_jitter_mm=round(1000 * (max(zs) - min(zs)), 2),
        xy_creep_mm=round(1000 * math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]), 2),
        roll_deg=round(math.degrees(poses[-1]['roll']), 2), pitch_deg=round(math.degrees(poses[-1]['pitch']), 2),
        suspension_mm={l: round(1000 * last[1].get(f'{l}_suspension_joint', float('nan')), 1) for l in LEGS})
    # ---------------- moves ----------------
    V = 0.3
    moves = [('forward', V, 0, 0, 6), ('reverse', -V, 0, 0, 5), ('sideways_left', 0, V, 0, 5),
             ('diagonal_45', V * 0.7071, V * 0.7071, 0, 5), ('spin_ccw', 0, 0, 0.8, 5), ('sprint_0.8', 0.8, 0, 0, 5)]
    rep['moves'] = {}
    wall0, sim0 = time.time(), n.now()
    for name, vx, vy, wz, d in moves:
        smp, log, tilt = n.drive(vx, vy, wz, d)
        bvx, bvy, bwz, vz, dt = body_vel(smp[0], smp[1])
        win = [e for e in log if smp[0]['sim'] <= e[0] <= smp[1]['sim']] or log[-20:]
        wheel = [sum(abs(e[2].get(f'{l}_wheel_joint', 0.0)) for e in win) / len(win) for l in LEGS]
        rim = R_WHEEL * sum(wheel) / 4
        trans = math.hypot(bvx, bvy)
        slip = (1 - trans / rim) if (wz == 0 and rim > 1e-3) else None
        susp = [e[1].get(f'{l}_suspension_joint', 0.0) for e in log for l in LEGS]
        slew = 0.0
        for a, b in zip(log, log[1:]):
            if b[0] > a[0]:
                for l in LEGS:
                    k = f'{l}_steer_joint'
                    if k in a[1] and k in b[1]:
                        slew = max(slew, abs(b[1][k] - a[1][k]) / (b[0] - a[0]))
        cmd_speed = math.hypot(vx, vy)
        steer_end = {l: round(log[-1][1].get(f'{l}_steer_joint', float('nan')), 3) for l in LEGS} if log else {}
        rep['moves'][name] = dict(
            cmd=dict(vx=vx, vy=vy, wz=wz),
            achieved=dict(vx=round(bvx, 3), vy=round(bvy, 3), wz=round(bwz, 3)),
            tracking_pct=round(100 * (trans / cmd_speed if cmd_speed else bwz / wz), 1),
            wheel_rad_s=[round(w, 2) for w in wheel], wheel_slip_pct=round(100 * slip, 1) if slip is not None else None,
            climb_rate_mm_s=round(1000 * vz, 1), max_tilt_deg=round(math.degrees(tilt), 1),
            suspension_range_mm=[round(1000 * min(susp), 1), round(1000 * max(susp), 1)] if susp else None,
            max_steer_rate_rad_s=round(slew, 2), window_sim_s=round(dt, 2), steer_end_rad=steer_end)
    rep['rtf_while_driving'] = round((n.now() - sim0) / (time.time() - wall0), 3)
    try:
        o = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/terrain/wheels'], capture_output=True, text=True, timeout=8).stdout
        rep['terrain_wheels'] = o.strip()[:600] or None
    except Exception:
        rep['terrain_wheels'] = None
    print('REPORT ' + json.dumps(rep))


if __name__ == '__main__':
    main()
