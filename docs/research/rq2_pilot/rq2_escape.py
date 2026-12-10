#!/usr/bin/env python3
"""RQ2 pilot: escape strategies for a geometrically trapped wheel (masqiller, validation_courses world).

Run inside rq2_harness.sh (one sim; every course / strategy is a trial: the robot is teleported to the course start).
The swerve driver is stopped at the start (killed by PID after checking /proc/<pid>/environ for our
ROS_DOMAIN_ID and GZ_PARTITION) and this node publishes the per-module commands itself:
  /steering_controller/commands  (rad, slewed here at 2.7 rad/s like swerve_driver.py)
  /wheel_controller/commands     (rad/s; with motor_model:=true this goes through motor_model.py)
  /lift_controller/commands      (m; lift_actuator.py applies the 12 mm/s lead-screw speed)
  /width_controller/commands     (m arm travel per side, both sides the same value)
Ground truth: model pose + link poses from gz /world/<w>/pose/info (wheel centres in the world).

Env: TRIALS  comma list course:strategy, e.g. C8:S0r,C8:S3,C5:S2  (or PROBE=1 for the static lift probe)
     BUDGET  s of sim time per trial (30)      OUT  csv to append to      MOTOR  label for the csv
     TRACE   directory for per-trial traces (csv, 10 Hz)
"""
import csv, json, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState, BatteryState
from std_msgs.msg import Float64MultiArray
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

WORLD = os.environ.get('WORLD', 'validation_courses')
BUDGET = float(os.environ.get('BUDGET', '30'))
OUT = os.environ.get('OUT', os.path.expanduser('~/swerve_metrics/research/rq2_pilot/results.csv'))
MOTOR = os.environ.get('MOTOR', 'ideal')
TRACE = os.environ.get('TRACE', os.path.expanduser('~/swerve_metrics/research/rq2_pilot/traces'))
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
HX, HY0, R = 0.1403, 0.238, 0.040
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
DOM, PART = os.environ.get('ROS_DOMAIN_ID', ''), os.environ.get('GZ_PARTITION', '')

# ---------------------------------------------------------------- courses
COURSES = {
    # C8: deck top z 0.075, hole x 0.9..1.1, y -27.362..-27.162 (75 mm deep); FL wheel starts in it
    'C8': dict(start=(0.860, -27.500, 0.195, 0.0), deck=0.075, trapped=[0],
               hole=(0.9, 1.1, -27.362, -27.162)),
    # C5: decks 60 mm high, ditch x 1.0..1.25 (60 mm deep, floor = ground), front axle starts in it
    'C5': dict(start=(0.985, -15.000, 0.180, 0.0), deck=0.060, trapped=[0, 1],
               hole=(1.0, 1.25, -15.61, -14.39)),
}


def kill_driver():
    """Stop swerve_driver.py of OUR sim only (environ must hold our domain and partition)."""
    killed = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            cmd = open(f'/proc/{d}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
            if 'swerve_driver.py' not in cmd or 'python' not in cmd:
                continue
            env = open(f'/proc/{d}/environ', 'rb').read().split(b'\0')
        except OSError:
            continue
        if f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env and DOM and PART:
            os.kill(int(d), 9); killed.append(int(d))
    return killed


def q2rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def qrot(q, v):
    """rotate vector v by quaternion q (w, x, y, z)."""
    w, x, y, z = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


class Rig(Node):
    def __init__(self):
        super().__init__('rq2_escape', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.js = {}
        self.bat = None
        self.t_js = None
        self.e_mech = 0.0             # J, wheel motoring work (sum of positive effort x velocity)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(BatteryState, '/battery_state', self.on_bat, 20)
        self.p_s = self.create_publisher(Float64MultiArray, '/steering_controller/commands', 10)
        self.p_w = self.create_publisher(Float64MultiArray, '/wheel_controller/commands', 10)
        self.p_l = self.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        self.p_t = self.create_publisher(Float64MultiArray, '/width_controller/commands', 10)
        self.gz = GzNode()
        self.lock = threading.Lock()
        self.pose = None
        self.links = {}
        self.names_seen = set()
        self.gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', self.on_pose)
        # command state
        self.steer_cmd = [0.0] * 4
        self.v_cmd = [0.0] * 4        # rim speed actually commanded (ramped), m/s
        self.t_last = None
        self.e_bat = 0.0              # J, integrated battery power
        self.t_bat = None

    def on_js(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.t_js is not None and 0 < t - self.t_js < 0.5 and len(m.effort) == len(m.name):
            dt = t - self.t_js
            for i, nm in enumerate(m.name):
                if nm.endswith('_wheel_joint'):
                    self.e_mech += max(0.0, m.effort[i] * m.velocity[i]) * dt   # motoring work at the wheels
        self.t_js = t
        for i, nm in enumerate(m.name):
            self.js[nm] = (m.position[i], m.velocity[i] if i < len(m.velocity) else 0.0,
                           m.effort[i] if i < len(m.effort) else float('nan'))

    def on_bat(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.t_bat is not None and 0 < t - self.t_bat < 0.5:
            self.e_bat += m.voltage * (-m.current) * (t - self.t_bat)      # ROS: negative current = discharging
        self.t_bat = t; self.bat = m

    def on_pose(self, msg):
        links = {}
        mp = None
        for p in msg.pose:
            self.names_seen.add(p.name)
            if p.name == 'masqiller':
                mp = p
            elif p.name.endswith('_wheel'):
                links[p.name] = ((p.position.x, p.position.y, p.position.z),)
        if mp is None:
            return
        with self.lock:
            q = mp.orientation
            self.pose = dict(x=mp.position.x, y=mp.position.y, z=mp.position.z, q=(q.w, q.x, q.y, q.z),
                             rpy=q2rpy(q))
            self.links = links

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wheels(self):
        """world wheel centres FL FR RL RR (link pose in pose/info is relative to the model)."""
        with self.lock:
            p, links = self.pose, dict(self.links)
        if p is None:
            return None
        out = []
        for c in C:
            lp = links.get(f'{c}_wheel')
            if lp is None:
                return None
            v = qrot(p['q'], lp[0])
            out.append((p['x'] + v[0], p['y'] + v[1], p['z'] + v[2]))
        return out

    def spin(self, dt):
        t0 = self.now(); w0 = time.time()
        while self.now() - t0 < dt and time.time() - w0 < 60 * dt + 30:
            rclpy.spin_once(self, timeout_sec=0.005)

    def send(self, steer, v, lifts, width, dt):
        """steer targets (rad), rim speeds (m/s), lift targets (m), width (m); steering slew + wheel gate + ramp."""
        sp = [self.js.get(f'{c}_steer_joint', (0.0,))[0] for c in C]
        out_w = []
        for i in range(4):
            a = max(-math.pi / 2, min(math.pi / 2, steer[i]))
            st = 2.7 * dt
            self.steer_cmd[i] += max(-st, min(st, a - self.steer_cmd[i]))
            err = abs(a - sp[i])
            tgt = 0.0 if err > 0.3 else v[i] * math.cos(err)
            dv = 0.6 * dt
            self.v_cmd[i] += max(-dv, min(dv, tgt - self.v_cmd[i]))
            out_w.append(self.v_cmd[i] / R)
        self.p_s.publish(Float64MultiArray(data=list(self.steer_cmd)))
        self.p_w.publish(Float64MultiArray(data=out_w))
        self.p_l.publish(Float64MultiArray(data=[float(x) for x in lifts]))
        self.p_t.publish(Float64MultiArray(data=[float(width), float(width)]))

    def hold(self, sec, lifts, steer=(0.0,) * 4, width=0.0, v=(0.0,) * 4, cb=None):
        t0 = self.now(); tl = t0; w0 = time.time()
        while self.now() - t0 < sec and time.time() - w0 < 60 * sec + 30:
            rclpy.spin_once(self, timeout_sec=0.005)
            t = self.now()
            if t - tl >= 0.02:
                self.send(steer, v, lifts, width, t - tl); tl = t
                if cb: cb(t - t0)

    def set_pose(self, x, y, z, yaw):
        req = Pose(); req.name = 'masqiller'
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.w, req.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        ok, rep = self.gz.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 3000)
        return ok and rep.data

    def lifts(self):
        return [self.js.get(f'{c}_lift_joint', (0.0,))[0] for c in C]

    def susp(self):
        return [self.js.get(f'{c}_suspension_joint', (0.0,))[0] for c in C]


# ---------------------------------------------------------------- strategies
def dir_cmd(theta, speed):
    """module steering angle and signed rim speed to travel in world-ish direction theta (body frame)."""
    a, s = theta, speed
    if a > math.pi / 2: a, s = a - math.pi, -s
    if a < -math.pi / 2: a, s = a + math.pi, -s
    return a, s


def strategy(name, course, t, rig, st):
    """returns (steer[4], v[4], lifts[4], width). st: per-trial dict for internal state."""
    tr = COURSES[course]['trapped']
    L0 = [0.04] * 4
    V = 0.2
    if name == 'S0r':                       # naive full reverse, all wheels, straight
        return [0.0] * 4, [-0.3] * 4, L0, 0.0
    if name == 'S0f':                       # naive full forward
        return [0.0] * 4, [0.3] * 4, L0, 0.0
    if name == 'S1':                        # push-pull rocking: 1.2 s back, 0.8 s forward, 0.3 m/s
        ph = t % 2.0
        return [0.0] * 4, [-0.3 if ph < 1.2 else 0.3] * 4, L0, 0.0
    # lift postures
    if name in ('S2',):                     # trapped corner(s) 40 -> 0 mm, others stay 40
        lifts = [0.0 if i in tr else 0.04 for i in range(4)]
    elif name in ('S2b', 'S3', 'S4', 'S3r'):   # trapped 0, others 80: 80 mm differential
        lifts = [0.0 if i in tr else 0.08 for i in range(4)]
    elif name in ('S2u', 'S3u', 'S4u'):     # unload by levelling: trapped corner(s) extend to 80, others retract to 0
        lifts = [0.08 if i in tr else 0.0 for i in range(4)]
    elif name in ('S3t', 'S4t'):            # tripod posture: trapped 0, diagonal opposite 0, the other two 80
        opp = {0: 3, 1: 2, 2: 1, 3: 0}[tr[0]]
        lifts = [0.0 if i in tr or i == opp else 0.08 for i in range(4)]
    else:
        raise ValueError(name)
    # drive once the trapped lift is near its target (or after 4 s)
    lf = rig.lifts()
    if name.endswith('u'):                  # wait for the whole posture (40 -> 0/80 mm takes 3.3 s)
        ready = st.get('ready') or t > 8.0 or all(abs(lf[i] - lifts[i]) < 0.006 for i in range(4))
    else:
        ready = st.get('ready') or t > 4.0 or all(abs(lf[i] - lifts[i]) < 0.006 for i in tr)
    if ready and not st.get('ready'):
        st['ready'] = True; st['t_ready'] = t
    if not ready:
        return [0.0] * 4, [0.0] * 4, lifts, 0.0
    if name in ('S2', 'S2b', 'S3r', 'S2u'):        # straight reverse (S3r: trapped wheel gentle)
        v = [-V] * 4
        if name == 'S3r':
            v = [-V * (0.5 if i in tr else 1.0) for i in range(4)]
        return [0.0] * 4, v, lifts, 0.0
    if name in ('S3', 'S3t', 'S3u'):
        # traction vector: free wheels steered to pull along the direction from the trapped corner through the
        # body centre (away from the trap); trapped wheel steered the same way, driven at half speed
        if course == 'C8':
            sx, sy = SIGNS[tr[0]]
            theta = math.atan2(-sy * HY0, -sx * HX)
        else:
            theta = math.pi                 # front axle trapped: straight back
        a, s = dir_cmd(theta, V)
        k = 1.0 if name == 'S3u' else 0.5   # S3u: trapped wheel driven at full speed (it climbs the wall by friction)
        return [a] * 4, [s * (k if i in tr else 1.0) for i in range(4)], lifts, 0.0
    if name in ('S4', 'S4t', 'S4u'):
        # S3 + sideways inching with the telescopic width (both arms move together, one belt):
        # phase A (narrow to -0.10): right wheels braked (anchor), left wheels roll sideways (-y) with the arm
        # phase B (widen to +0.10): left wheels braked, right wheels roll -y; net: robot walks to -y (away from a
        # left-side trap). Wheels steered to -90 deg (rolling along -y); the trapped wheel follows its side.
        # first the diagonal pull for 3 s (as S3), then inching cycles of 2 x 4 s
        tt = t - st['t_ready']
        if tt < 3.0 and course == 'C8':
            sx, sy = SIGNS[tr[0]]
            a, s = dir_cmd(math.atan2(-sy * HY0, -sx * HX), V)
            return [a] * 4, [s * (0.5 if i in tr else 1.0) for i in range(4)], lifts, 0.0
        ph = ((tt - 3.0) % 8.0) if course == 'C8' else (tt % 8.0)
        if course == 'C8':
            ang = -math.pi / 2               # wheels point to -y; positive rim speed rolls toward -y
            arm = 0.05                       # m/s arm speed per side (width actuator)
            if ph < 4.0:                     # narrow: left side moves -y relative to body at 0.05, body anchored
                return [ang] * 4, [2 * arm, 0.0, 2 * arm, 0.0], lifts, -0.10
            return [ang] * 4, [0.0, 2 * arm, 0.0, 2 * arm], lifts, 0.10
        else:                                # C5: same walk but along -x is impossible with width; inch sideways
            return [0.0] * 4, [-V] * 4, lifts, (-0.10 if ph < 4.0 else 0.10)
    raise ValueError(name)


def escaped(course, wh, rpy):
    cfg = COURSES[course]
    x0, x1, y0, y1 = cfg['hole']
    zmin = cfg['deck'] + R - 0.015
    if abs(math.degrees(rpy[0])) > 25 or abs(math.degrees(rpy[1])) > 25:
        return False
    for (x, y, z) in wh:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return False                     # a wheel centre over the hole / ditch
        if z < zmin:
            return False                     # a wheel below deck level (in the hole or off the deck)
    return True


def trial(rig, course, name, writer):
    cfg = COURSES[course]
    x, y, z, yaw = cfg['start']
    L0 = [0.04] * 4
    # reset: wheels stopped, steering 0, width 0, lifts to 40 mm, then teleport, settle
    rig.hold(1.0, rig.lifts())
    rig.hold(7.5, L0)
    rig.set_pose(x, y, z + 0.04, yaw)
    rig.hold(1.0, L0)
    rig.set_pose(x, y, z + 0.04, yaw)       # twice: the first one can land while joints still move
    e0 = rig.e_bat; t0 = rig.now()
    rig.hold(4.0, L0)
    p_idle = (rig.e_bat - e0) / max(1e-3, rig.now() - t0)
    p = rig.pose; wh0 = rig.wheels()
    st = dict(r0=round(math.degrees(p['rpy'][0]), 1), p0=round(math.degrees(p['rpy'][1]), 1),
              z0=round(wh0[0][2], 3) if wh0 else None); log = []; res = dict(success=False, t_escape=None)
    peak = dict(roll=0.0, pitch=0.0, eff=0.0)
    rig.e_bat = 0.0; rig.e_mech = 0.0
    t0 = rig.now(); tl = t0; w0 = time.time(); t_ok = None; last_log = -1
    while rig.now() - t0 < BUDGET and time.time() - w0 < 60 * BUDGET + 60:
        rclpy.spin_once(rig, timeout_sec=0.005)
        t = rig.now()
        if t - tl < 0.02:
            continue
        rel = t - t0
        steer, v, lifts, width = strategy(name, course, rel, rig, st)
        rig.send(steer, v, lifts, width, t - tl); tl = t
        p = rig.pose; wh = rig.wheels()
        if p is None or wh is None:
            continue
        r_, p_, _ = p['rpy']
        peak['roll'] = max(peak['roll'], abs(math.degrees(r_)))
        peak['pitch'] = max(peak['pitch'], abs(math.degrees(p_)))
        for c in C:
            e = rig.js.get(f'{c}_wheel_joint', (0, 0, float('nan')))[2]
            if e == e: peak['eff'] = max(peak['eff'], abs(e))
        ok = escaped(course, wh, p['rpy'])
        if ok and t_ok is None: t_ok = rel
        if not ok: t_ok = None
        if t_ok is not None and rel - t_ok >= 0.5:
            res.update(success=True, t_escape=round(t_ok, 2)); break
        if rel - last_log >= 0.1:
            last_log = rel
            log.append([round(rel, 2), round(p['x'], 4), round(p['y'], 4), round(p['z'], 4),
                        round(math.degrees(r_), 2), round(math.degrees(p_), 2)]
                       + [round(c, 4) for w in wh for c in w] + [round(l, 4) for l in rig.lifts()]
                       + [round(s, 4) for s in rig.susp()] + [round(rig.js.get('width_left_joint', (0,))[0], 4)]
                       + [round(x_, 3) for x_ in v] + [round(rig.e_bat, 2)])
    dur = rig.now() - t0
    # stop, then report
    rig.hold(0.5, rig.lifts())
    p = rig.pose; wh = rig.wheels()
    e = rig.e_bat if rig.bat is not None else None
    row = dict(motor=MOTOR, course=course, strategy=name, success=int(res['success']), t_escape_s=res['t_escape'],
               budget_s=BUDGET, peak_roll_deg=round(peak['roll'], 1), peak_pitch_deg=round(peak['pitch'], 1),
               peak_wheel_effort_nm=round(peak['eff'], 2),
               energy_j=round(e, 1) if e is not None else None,
               energy_above_idle_j=round(e - p_idle * dur, 1) if e is not None else None,
               wheel_work_j=round(rig.e_mech, 1),
               dx=round(p['x'] - x, 3), dy=round(p['y'] - y, 3),
               fl_wheel_z_end=round(wh[0][2], 3) if wh else None,
               start_roll_deg=st.get('r0'), start_pitch_deg=st.get('p0'), start_fl_z=st.get('z0'))
    row['wall_s'] = round(time.time() - w0, 1)
    print('ROW ' + json.dumps(row), flush=True)
    new = not os.path.exists(OUT)
    with open(OUT, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new: w.writeheader()
        w.writerow(row)
    os.makedirs(TRACE, exist_ok=True)
    with open(os.path.join(TRACE, f'{MOTOR}_{course}_{name}.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'z', 'roll', 'pitch'] + [f'{c}_{k}' for c in ('fl', 'fr', 'rl', 'rr') for k in 'xyz']
                   + [f'lift_{c}' for c in ('fl', 'fr', 'rl', 'rr')] + [f'susp_{c}' for c in ('fl', 'fr', 'rl', 'rr')]
                   + ['width'] + [f'v_{c}' for c in ('fl', 'fr', 'rl', 'rr')] + ['e_bat'])
        w.writerows(log)
    return row


def probe(rig, course):
    """static: how far does the trapped wheel come up with lift postures (no driving)."""
    cfg = COURSES[course]; x, y, z, yaw = cfg['start']
    rig.hold(7.5, [0.04] * 4); rig.set_pose(x, y, z + 0.04, yaw); rig.hold(1.0, [0.04] * 4); rig.set_pose(x, y, z + 0.04, yaw)
    tr = cfg['trapped']
    seq = [('L40', [0.04] * 4, 4.0),
           ('trap0', [0.0 if i in tr else 0.04 for i in range(4)], 5.0),
           ('trap0_oth80', [0.0 if i in tr else 0.08 for i in range(4)], 5.0)]
    if course == 'C8':
        seq.append(('tripod', [0.0, 0.08, 0.08, 0.0], 8.0))
        seq.append(('tripod_w+', [0.0, 0.08, 0.08, 0.0], 4.0))
    for lab, L, d in seq:
        wd = 0.10 if lab.endswith('w+') else 0.0
        rig.hold(d, L, width=wd)
        p = rig.pose; wh = rig.wheels()
        print('PROBE', course, lab, 'pose', [round(p[k], 3) for k in ('x', 'y', 'z')],
              'rpy', [round(math.degrees(a), 1) for a in p['rpy']],
              'wheels', [[round(c, 3) for c in w] for w in wh] if wh else None,
              'lifts', [round(l, 3) for l in rig.lifts()], 'susp', [round(s, 4) for s in rig.susp()], flush=True)


def main():
    rclpy.init()
    rig = Rig()
    w0 = time.time()
    while (rig.now() < 1 or rig.pose is None or not rig.js) and time.time() - w0 < 120:
        rclpy.spin_once(rig, timeout_sec=0.1)
    rig.spin(3.0)
    print('killed driver pids:', kill_driver(), flush=True)
    rig.spin(0.5)
    print('pose names (wheels):', sorted(n for n in rig.names_seen if 'wheel' in n), flush=True)
    print('wheels at spawn:', rig.wheels(), 'pose', rig.pose and {k: rig.pose[k] for k in ('x', 'y', 'z')}, flush=True)
    print('battery:', rig.bat is not None, flush=True)
    rig.hold(8.0, [0.04] * 4)
    lf = rig.lifts()
    print('lift check (target 0.04):', [round(l, 4) for l in lf], flush=True)
    if not all(abs(l - 0.04) < 0.006 for l in lf):
        print('ABORT: lift controller not following (controllers failed to start?)', flush=True)
        sys.stdout.flush(); os._exit(3)
    if os.environ.get('PROBE'):
        for c in os.environ.get('PROBE').split(','):
            probe(rig, c)
    for tr in [s for s in os.environ.get('TRIALS', '').split(',') if s]:
        course, name = tr.split(':')
        trial(rig, course, name, None)
    sys.stdout.flush(); os._exit(0)


if __name__ == '__main__':
    main()
