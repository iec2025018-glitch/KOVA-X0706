"""Scripted teleop test: chassis width expand/compress while driving, belt-cascade stages, springs over bumps.

World: tele_world.sdf (flat floor + 15 mm full-width bump at x=-0.4, 25 mm left-only bump at x=0.5), robot at
x=-1.2 facing +x; or any terrain (Yosemite) - then the 'bumps' are the natural ground. Prints one JSON report.
"""
import json, math, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Float64

LEGS = ['front_left', 'front_right', 'rear_left', 'rear_right']
SUSP_LO, SUSP_HI = -0.025, 0.0095
CASCADE = {f'{s}_width_stage{n}_joint': (f'width_{s}_joint', k)
           for s in ('left', 'right') for n, k in ((1, .25), (2, .5), (3, .75), (5, .25), (6, .5))}
ARMS = {f'{l}_{a}_arm_joint': (f'{l}_suspension_joint', 18.1818 if l.startswith('front') else -18.1818)
        for l in LEGS for a in ('upper', 'lower')}


def gt():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw)


class T(Node):
    def __init__(s):
        super().__init__('tele_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.wid = s.create_publisher(Float64, '/track_width_offset', 10)
        s.js, s.imu, s.phase = [], [], 'boot'
        s.create_subscription(JointState, '/joint_states', s.on_js, 200)
        s.create_subscription(Imu, '/imu/data', s.on_imu, 200)
        s.v = (0.0, 0.0, 0.0); s.w = None

    def on_js(s, m):
        s.js.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, s.phase, dict(zip(m.name, m.position))))

    def on_imu(s, m):
        q = m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        s.imu.append((s.phase, math.degrees(roll), math.degrees(pitch)))

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def run(s, phase, sim_s, v=None, width=None, until=None):
        s.phase = phase
        if v is not None: s.v = v
        if width is not None: s.w = width
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist(); t.linear.x, t.linear.y, t.angular.z = map(float, s.v)
            s.cmd.publish(t)
            if s.w is not None: s.wid.publish(Float64(data=float(s.w)))
            rclpy.spin_once(s, timeout_sec=0.02)
            if until and s.js and until(s.js[-1][2]): break
        return s.now() - t0


def main():
    rclpy.init(); n = T()
    end = time.time() + 90
    while (n.count_subscribers('/cmd_vel') == 0 or n.count_publishers('/follower_controller/commands') == 0) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    rep = {'follower_node_up': n.count_publishers('/follower_controller/commands') > 0}
    n.run('settle', 2.0)
    rep['followers_in_joint_states'] = len([k for k in list(CASCADE) + list(ARMS) if n.js and k in n.js[-1][2]])
    n.run('rest', 2.0)
    g0 = gt()
    w0 = n.now()
    n.run('expand_static', 8.0, v=(0, 0, 0), width=0.108,
          until=lambda p: p.get('width_left_joint', 0) > 0.1075 and p.get('width_right_joint', 0) > 0.1075)
    rep['expand_time_sim_s'] = round(n.now() - w0, 2)
    n.run('hold_wide', 1.0)
    n.run('drive_wide_bump15', 4.0, v=(0.25, 0, 0))
    g1 = gt()
    n.run('drive_compress_bump25L', 5.0, v=(0.25, 0, 0), width=-0.12)
    g2 = gt()
    n.run('stop_rebound', 2.0, v=(0, 0, 0))
    n.run('crab_narrow', 3.0, v=(0, 0.2, 0))
    n.run('spin_narrow', 3.0, v=(0, 0, 0.6))
    n.run('spin_to_home_width', 4.0, v=(0, 0, 0.6), width=0.0)
    n.run('final_rest', 2.0, v=(0, 0, 0))
    g3 = gt()

    js = n.js
    phases = []
    for _, ph, _ in js:
        if ph not in phases: phases.append(ph)
    cas = {}
    for f, (m, k) in CASCADE.items():
        e = [abs(p[f] - k * p[m]) for _, ph, p in js if f in p and m in p and ph != 'boot']
        r = [p[f] for _, ph, p in js if f in p]
        cas[f] = dict(ratio=k, max_err_mm=round(1e3 * max(e), 2) if e else None,
                      travel_mm=[round(1e3 * min(r), 1), round(1e3 * max(r), 1)] if r else None)
    rep['cascade'] = cas

    def at(ph, key):
        r = [p.get(key) for _, q, p in js if q == ph]
        return round(1e3 * r[-1], 1) if r and r[-1] is not None else None
    rep['width_mm_end_of'] = {ph: {'left': at(ph, 'width_left_joint'), 'right': at(ph, 'width_right_joint')} for ph in phases}
    sus = {}
    for l in LEGS:
        j = f'{l}_suspension_joint'
        out = {}
        for ph in phases:
            r = [p[j] for _, q, p in js if q == ph and j in p]
            if r: out[ph] = [round(1e3 * min(r), 1), round(1e3 * max(r), 1)]
        allr = [p[j] for _, q, p in js if j in p and q not in ('boot', 'settle')]
        out['hits_top_stop'] = sum(1 for v in allr if v > SUSP_HI - 0.0005)
        out['hits_bottom_stop'] = sum(1 for v in allr if v < SUSP_LO + 0.0005)
        reb = [(t, p[j]) for t, q, p in js if q == 'stop_rebound' and j in p]
        if reb:
            fin = reb[-1][1]; t0 = reb[0][0]
            late = [t for t, v in reb if abs(v - fin) > 0.001]
            out['rebound_settle_s'] = round((late[-1] - t0) if late else 0.0, 2)
            sg = [v - fin for _, v in reb]
            out['rebound_crossings'] = sum(1 for a, b in zip(sg, sg[1:]) if a * b < 0 and abs(a - b) > 0.0005)
        sus[l] = out
    rep['suspension_mm'] = sus
    arms = {}
    for a, (m, k) in ARMS.items():
        e = sorted(abs(p[a] - k * p[m]) for _, ph, p in js if a in p and m in p and ph != 'boot')
        r = [p[a] for _, ph, p in js if a in p]
        arms[a] = dict(max_err_deg=round(math.degrees(e[-1]), 2) if e else None,
                       p95_err_deg=round(math.degrees(e[int(.95 * len(e))]), 2) if e else None,
                       angle_range_deg=[round(math.degrees(min(r)), 1), round(math.degrees(max(r)), 1)] if r else None)
    rep['arms'] = arms
    tilt = {}
    for ph in phases:
        r = [(ro, pi) for q, ro, pi in n.imu if q == ph]
        if r: tilt[ph] = dict(roll=[round(min(x for x, _ in r), 2), round(max(x for x, _ in r), 2)],
                             pitch=[round(min(y for _, y in r), 2), round(max(y for _, y in r), 2)])
    rep['tilt_deg_imu'] = tilt
    ser, last = [], -1.0
    for t, ph, p in js:
        if ph in ('drive_compress_bump25L', 'stop_rebound', 'crab_narrow') and t - last >= 0.5:
            last = t; ser.append((round(t, 1), ph[:6], round(1e3 * p.get('width_left_joint', 0), 1), round(1e3 * p.get('width_right_joint', 0), 1)))
    rep['width_series'] = ser
    rep['ground_truth'] = {'rest': g0, 'after_wide_drive': g1, 'after_compress_drive': g2, 'final': g3}
    rep['dist_wide_drive_m'] = round(math.hypot(g1['x'] - g0['x'], g1['y'] - g0['y']), 3)
    rep['dist_compress_drive_m'] = round(math.hypot(g2['x'] - g1['x'], g2['y'] - g1['y']), 3)
    rep['heading_drift_deg_drive'] = round(math.degrees(g2['yaw'] - g0['yaw']), 2)
    print('REPORT', json.dumps(rep))
    n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
