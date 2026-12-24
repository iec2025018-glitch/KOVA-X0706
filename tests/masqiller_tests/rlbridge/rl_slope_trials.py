#!/usr/bin/env python3
"""RL slope policy vs the scripted BT in Gazebo (rl_slope.sdf, run inside harness_w.sh), 24 Dec 2026.

Per angle (ANGLES, default 10,15) and trial (TRIALS, default 3; start offsets y, yaw ~ U(-0.3, 0.3) as in training, the
same for every mode), per mode (MODES, default rl,rl_map,bt):
  rl      rl_skill_runner 'slope_climb', board angle from the IMU (latched max, clipped to the trained 3-12 deg)
  rl_map  same, angle given as a request param (what a map / the operator supplies)
  bt      mission_bt (follow backend, default params: v_nominal 0.2, stuck -> recovery) with one waypoint 2.6 m up
  bt_rl   mission_bt with rl_recovery:=true (RLSkill('slope_climb') when stuck on a slope)
Ground truth: `gz model -p` (x up the board, y vs the lane). Success = (x - 1) / cos(a) >= 2.5 m inside the 4 m board,
the env's own rule. Max sim time per trial 40 s (the env's max_time). Prints RESULT lines and a REPORT JSON."""
import json, math, os, re, subprocess, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

W = os.environ.get('WORLD', 'rl_slope')
LANES = {10: 0.0, 15: 6.0}
ANGLES = [int(v) for v in os.environ.get('ANGLES', '10,15').split(',')]
TRIALS = int(os.environ.get('TRIALS', '3'))
MODES = os.environ.get('MODES', 'rl,rl_map,bt').split(',')
TMAX = float(os.environ.get('TMAX', '40'))
MY = []                                       # PIDs this script started (killed at the end, nothing else)


def gz_pose():
    try:
        out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    except subprocess.TimeoutExpired:
        return None
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return rows[-2] + rows[-1] if len(rows) >= 2 else None


def teleport(x, y, z, yaw):
    q = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
         f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                    'gz.msgs.Boolean', '--timeout', '3000', '--req', q], capture_output=True)


def spawn(args, log):
    p = subprocess.Popen(args, stdout=open(log, 'a'), stderr=subprocess.STDOUT, start_new_session=True)
    MY.append(p.pid); return p


def kill(p):
    if p and p.poll() is None:
        try:
            os.killpg(p.pid, 2); p.wait(8)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(p.pid, 9)
            except Exception:  # noqa: BLE001
                pass


class Probe(Node):
    def __init__(self):
        super().__init__('rl_slope_trials', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.req = self.create_publisher(String, '/rl_skill/request', 10)
        self.status = None; self.odom = None; self.bt = []
        self.create_subscription(String, '/rl_skill/status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.create_subscription(String, '/bt/status', lambda m: self.bt.append(json.loads(m.data)), 50)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, dt, twist=None):
        t0 = self.t(); w0 = time.time()
        while self.t() - t0 < dt and time.time() - w0 < 20 * dt + 30:
            if twist is not None:
                m = Twist(); m.linear.x = twist; self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)

    def odom_pose(self):
        o = self.odom.pose.pose; q = o.orientation
        return o.position.x, o.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init(); n = Probe()
    logd = os.path.expanduser('~/swerve_metrics/masqiller_tests/logs')
    tag = os.environ.get('TAG', 'rlbridge')
    runner = spawn(['ros2', 'run', 'masqiller_reconfig', 'rl_skill_runner.py', '--ros-args', '-p', 'use_sim_time:=true'],
                   f'{logd}/rl_runner_{tag}.log')
    n.spin_for(3.0)
    import random
    rnd = random.Random(1224)
    offs = [(rnd.uniform(-0.3, 0.3), rnd.uniform(-0.3, 0.3)) for _ in range(TRIALS)]
    res = []
    for a in ANGLES:
        lane = LANES[a]; ca = math.cos(math.radians(a))
        for k, (yo, yawo) in enumerate(offs):
            for mode in MODES:
                teleport(0.0, lane + yo, 0.15, yawo); n.spin_for(4.0, 0.0)
                gt = []; stop = threading.Event()
                def poll():
                    while not stop.is_set():
                        p = gz_pose()
                        if p: gt.append((n.t(), p))
                        time.sleep(0.5)
                th = threading.Thread(target=poll, daemon=True); th.start()
                t0 = n.t(); outcome = None; bt = None; n.status = None; n.bt = []
                if mode.startswith('rl'):
                    params = dict(axis_yaw_rel=-yawo, pos0=[0.0, yo])
                    if mode == 'rl_map':
                        params['angle_deg'] = a
                    n.req.publish(String(data=json.dumps(dict(skill='slope_climb', params=params))))
                    while n.t() - t0 < TMAX + 3:
                        n.spin_for(0.5)
                        s = n.status
                        if s and s.get('skill') == 'slope_climb' and s.get('state') in ('succeeded', 'failed') and s.get('t', 0) > t0 + 0.3:
                            outcome = f"{s['state']}: {s.get('reason')}"; break
                    if outcome is None:
                        n.req.publish(String(data=json.dumps(dict(cancel=True)))); outcome = 'harness_timeout'
                else:
                    ox, oy, oyaw = n.odom_pose(); axis = oyaw - yawo
                    gx, gy = 1.0 + 2.6 * ca, 0.0                           # goal in the board frame (x up, y lane)
                    dx, dy = gx - 0.0, gy - yo
                    wx = ox + math.cos(axis) * dx - math.sin(axis) * dy; wy = oy + math.sin(axis) * dx + math.cos(axis) * dy
                    extra = ['-p', 'rl_recovery:=true'] if mode == 'bt_rl' else []
                    bt = spawn(['ros2', 'run', 'masqiller_reconfig', 'mission_bt.py', '--ros-args', '-p', 'use_sim_time:=true',
                                '-p', f'waypoints:=["{wx:.3f},{wy:.3f}"]'] + extra, f'{logd}/rl_bt_{tag}.log')
                    while n.t() - t0 < TMAX:
                        n.spin_for(0.5)
                        ev = [e.get('event', {}).get('e') for e in n.bt]
                        if 'mission_failed' in ev or 'goal_reached' in ev:
                            break
                        if gt and (gt[-1][1][0] - 1.0) / ca >= 2.5:
                            break
                    kill(bt); MY.remove(bt.pid)
                    ev = [e.get('event', {}).get('e') for e in n.bt]
                    outcome = 'events ' + ','.join(sorted(set(e for e in ev if e)))
                stop.set(); th.join(25); n.spin_for(1.0, 0.0)
                p = gz_pose()
                if p: gt.append((n.t(), p))
                ups = [((q[0] - 1.0) / ca, q[1] - lane, q) for _, q in gt]
                up_max = max([u for u, dy, _ in ups if abs(dy) <= 2.0] or [0.0])
                tipped = any(abs(q[3]) > 0.8 or abs(q[4]) > 0.9 for _, _, q in ups)
                fell = any(abs(dy) > 2.0 and u > 0 for u, dy, _ in ups)
                t_succ = next((t - t0 for (t, q), (u, dy, _) in zip(gt, ups) if u >= 2.5 and abs(dy) <= 2.0), None)
                r = dict(angle=a, trial=k, mode=mode, y0=round(yo, 3), yaw0=round(yawo, 3), success=up_max >= 2.5 and not tipped,
                         up_max_m=round(up_max, 3), t_success_s=None if t_succ is None else round(t_succ, 1), tipped=tipped,
                         off_board=fell, outcome=outcome, final=[round(v, 3) for v in (p or [])])
                res.append(r); print('RESULT ' + json.dumps(r), flush=True)
    summ = {}
    for a in ANGLES:
        for mode in MODES:
            rr = [r for r in res if r['angle'] == a and r['mode'] == mode]
            summ[f'{a}deg_{mode}'] = dict(success=f"{sum(r['success'] for r in rr)}/{len(rr)}",
                                          mean_up_m=round(sum(r['up_max_m'] for r in rr) / max(len(rr), 1), 2))
    print('REPORT ' + json.dumps(summ), flush=True)
    kill(runner)
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
