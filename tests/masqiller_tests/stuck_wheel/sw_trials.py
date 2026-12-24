#!/usr/bin/env python3
"""Stuck-wheel escape trials (24 Dec 2026). Run inside sw_harness.sh (world stuck_wheel, ROS_DOMAIN_ID 43, GZ_PARTITION
stuckwheel). The full robot stack of the spawn runs (swerve_driver, motor model if enabled); this script adds
lift_arbiter (base 40 mm, the single lift writer, as in the reconfig stack) and drives through /cmd_vel and
/reconfig/corner_override exactly like mission_bt does.

Per trial (TRIALS=course:strategy,...): teleport to the lane start, settle, drive forward at V_APPROACH until the
StuckDetector (stuck_escape.py) reports a trapped corner (body motion source = ground truth here: on the robot this is
the IMU observer / visual odometry, never wheel odometry), then run the strategy:
  base    the CURRENT mission_bt extraction chain (Extract leaves, same budgets / speeds / postures):
          reverse 5 s -> push_pull 10 s -> unload_reverse 14 s -> traction_vector 14 s
  escape  EscapeCore (stuck_escape.py): lean -> tripod -> check -> pull -> place -> restore -> verify
Success (ground truth, the same test for both): every wheel centre outside the trap and on the deck
(|z_centre - deck - R| < 12 mm) for 1 s, |roll|, |pitch| < 6 deg.
Env: TRIALS, MOTOR (label), OUT (csv), TRACE (dir), V_APPROACH (0.12)
"""
import csv, json, math, os, signal, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, BatteryState
from std_msgs.msg import Float64MultiArray, String
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import stuck_escape as se  # noqa: E402

WORLD = os.environ.get('WORLD', 'stuck_wheel')
HERE = os.path.dirname(os.path.realpath(__file__))
OUT = os.environ.get('OUT', os.path.join(HERE, 'results', 'results.csv'))
TRACE = os.environ.get('TRACE', os.path.join(HERE, 'traces'))
MOTOR = os.environ.get('MOTOR', 'm330')
V_APP = float(os.environ.get('V_APPROACH', '0.12'))
DOM, PART = os.environ.get('ROS_DOMAIN_ID', ''), os.environ.get('GZ_PARTITION', '')
C = se.CORNERS
R = 0.040
HY = 0.238
# course: lane y, trap rect (world), deck z of the trap floor, start x
COURSES = {
    'P30': dict(y=0.0, rect=(0.40, 0.60, 0.158, 0.318)),
    'P45': dict(y=3.0, rect=(0.40, 0.60, 3.158, 3.318)),
    'P60': dict(y=6.0, rect=(0.40, 0.60, 6.158, 6.318)),
    'SOFT': dict(y=9.0, rect=(0.35, 0.65, 9.158, 9.318)),
    'P80': dict(y=12.0, rect=(0.40, 0.60, 12.158, 12.318)),
}
# strategies: chain = mission_bt Extract leaves (current BT); core = stuck_escape classes (+ ablation parameters)
CHAINS = {'base': None, 'reverse': [('reverse', 15.0)]}
# v3.1: the trap lanes are open floor (3 m apart, nothing beside the robot) -> known corridor 2.0 m = 'wide' (side exits
# allowed, as in v3); escape_narrow = lane unknown -> straight exits only (the mission_bt default)
OPEN = {'lane_width': 2.0}
CORES = {'escape': ('EscapeCore', dict(OPEN)), 'select': ('SelectCore', dict(OPEN)),
         'escape_noorient': ('EscapeCore', dict(OPEN, orient_timeout=0.0)),
         'escape_nogate': ('EscapeCore', dict(OPEN, gate=False)),
         'escape_narrow': ('EscapeCore', {}), 'select_narrow': ('SelectCore', {})}


def _stamp():
    import hashlib
    def sh(*a):
        try:
            return subprocess.run(list(a), capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:  # noqa: BLE001
            return ''
    repo = os.path.expanduser('~/KOVA-X0706')
    files = [os.path.expanduser(p) for p in ('~/ros2_ws/src/masqiller_reconfig/scripts/stuck_escape.py',
                                             '~/ros2_ws/src/masqiller_reconfig/scripts/mission_bt.py',
                                             os.path.join(HERE, 'sw_trials.py'), os.path.join(HERE, 'dc_trials.py'))]
    h = hashlib.sha1()
    for f in files:
        try:
            h.update(open(f, 'rb').read())
        except OSError:
            pass
    if os.environ.get('SW_GIT_HEAD'):                     # laptop 2 has no repo: stamp computed on the main laptop
        return dict(git_head=os.environ['SW_GIT_HEAD'], git_dirty=int(os.environ.get('SW_GIT_DIRTY', '0')),
                    src_hash=h.hexdigest()[:10])
    return dict(git_head=sh('git', '-C', repo, 'rev-parse', '--short', 'HEAD'),
                git_dirty=int(bool(sh('git', '-C', repo, 'status', '--porcelain'))), src_hash=h.hexdigest()[:10])


STAMP = _stamp()
NAN = float('nan')


def q2rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def qrot(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def ours(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return bool(DOM and PART) and f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env


class Rig(Node):
    def __init__(self):
        super().__init__('sw_trials', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.js = {}; self.jv = {}
        self.bat = None; self.t_bat = None; self.e_bat = 0.0
        self.motor = None
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(BatteryState, '/battery_state', self.on_bat, 20)
        self.create_subscription(String, '/motor_model/state', self.on_motor, 20)
        self.p_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.p_ovr = self.create_publisher(Float64MultiArray, '/reconfig/corner_override', 10)
        self.gz = GzNode(); self.lock = threading.Lock()
        self.pose = None; self.links = {}
        self.gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', self.on_pose)

    def on_js(self, m):
        for i, nm in enumerate(m.name):
            self.js[nm] = m.position[i]
            if i < len(m.velocity):
                self.jv[nm] = m.velocity[i]

    def on_bat(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.t_bat is not None and 0 < t - self.t_bat < 0.5:
            self.e_bat += m.voltage * (-m.current) * (t - self.t_bat)
        self.t_bat = t; self.bat = m

    def on_motor(self, m):
        try:
            self.motor = json.loads(m.data)
        except ValueError:
            pass

    def on_pose(self, msg):
        links = {}; mp = None
        for p in msg.pose:
            if p.name == 'masqiller':
                mp = p
            elif p.name.endswith('_wheel'):
                links[p.name] = (p.position.x, p.position.y, p.position.z)
        if mp is None:
            return
        q = mp.orientation
        with self.lock:
            self.pose = dict(x=mp.position.x, y=mp.position.y, z=mp.position.z, q=(q.w, q.x, q.y, q.z),
                             rpy=q2rpy((q.w, q.x, q.y, q.z)))
            self.links = links

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wheels(self):
        with self.lock:
            p, links = self.pose, dict(self.links)
        if p is None or any(f'{c}_wheel' not in links for c in C):
            return None
        out = []
        for c in C:
            v = qrot(p['q'], links[f'{c}_wheel'])
            out.append((p['x'] + v[0], p['y'] + v[1], p['z'] + v[2]))
        return out

    def cmd(self, vx=0.0, vy=0.0, wz=0.0):
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.p_cmd.publish(m)

    def override(self, lifts):
        self.p_ovr.publish(Float64MultiArray(data=[NAN] * 4 if lifts is None else [float(v) for v in lifts]))

    def spin_for(self, sec, every=None):
        t0 = self.now(); tl = t0; w0 = time.time()
        while self.now() - t0 < sec and time.time() - w0 < 80 * sec + 30:
            rclpy.spin_once(self, timeout_sec=0.005)
            t = self.now()
            if every and t - tl >= 0.05:
                every(t - t0); tl = t

    def set_pose(self, x, y, z, yaw):
        req = Pose(); req.name = 'masqiller'
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.w, req.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        ok, rep = self.gz.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 3000)
        return ok and rep.data


def deck_ok(course, wh, rpy):
    x0, x1, y0, y1 = COURSES[course]['rect']
    if abs(math.degrees(rpy[0])) > 6 or abs(math.degrees(rpy[1])) > 6:
        return False
    for (x, y, z) in wh:
        if x0 - 0.005 <= x <= x1 + 0.005 and y0 - 0.005 <= y <= y1 + 0.005:
            return False
        if abs(z - R) > 0.012:
            return False
    return True


# ---------------------------------------------------------------- baseline: mission_bt Extract chain (unchanged logic)
BASE = [('reverse', 5.0), ('push_pull', 10.0), ('unload_reverse', 14.0), ('traction_vector', 14.0)]


def base_cmd(t, corner, back_body, rig, chain=None):
    """mission_bt Extract.update for the chain, body frame (heading held at 0 offset: the trials start at yaw 0)."""
    V = 0.2
    acc = 0.0
    for name, b in (chain or BASE):
        if t < acc + b:
            tt = t - acc; break
        acc += b
    else:
        return None, None, 'end'
    lifts = None
    if name == 'reverse':
        th = back_body
    elif name == 'push_pull':
        th = back_body if tt % 2.0 < 1.2 else back_body + math.pi
    else:
        lifts = [0.0 if i == corner else 0.08 for i in range(4)]
        ready = tt > 5.0 or all(abs(rig.js.get(f'{C[i]}_lift_joint', 0) - lifts[i]) < 0.008 for i in range(4))
        if not ready:
            return (0.0, 0.0, 0.0), lifts, name
        if name == 'unload_reverse':
            th = back_body
        else:
            sx, sy = se.SIGNS[corner]
            th = math.atan2(-sy * 0.238, -sx * 0.1403)
    return (V * math.cos(th), V * math.sin(th), 0.0), lifts, name


def trial(rig, course, strat, rep=0):
    cfg = COURSES[course]; ly = cfg['y']
    import random
    seed = (sum(map(ord, f'{course}:{strat}')) * 1000 + rep) if rep else 0
    rnd = random.Random(seed)
    dx, dy, dyaw = (rnd.uniform(-0.01, 0.01), rnd.uniform(-0.01, 0.01), math.radians(rnd.uniform(-1, 1))) if rep else (0, 0, 0)
    w0 = time.time()
    # reset: stop, nominal lifts, teleport twice, settle
    rig.override(None)
    rig.spin_for(1.0, lambda _: (rig.cmd(), rig.override(None)))
    rig.spin_for(5.0, lambda _: (rig.cmd(), rig.override([0.04] * 4)))
    rig.set_pose(-0.05 + dx, ly + dy, 0.17, dyaw); rig.spin_for(1.0, lambda _: rig.cmd())
    rig.set_pose(-0.05 + dx, ly + dy, 0.17, dyaw); rig.spin_for(3.0, lambda _: rig.cmd())
    rig.override(None)
    soc0 = rig.bat.percentage if rig.bat is not None else None
    rig.e_bat = 0.0
    log = []; det = se.StuckDetector(); found = None
    yaw0 = rig.pose['rpy'][2]
    t0 = rig.now(); tl = t0; peak = dict(roll=0.0, pitch=0.0, i=0.0)
    row = dict(seed=seed, rep=rep, **STAMP, ver=se.VERSION, variant=os.environ.get('MOTOR_VARIANT_USED'), yaml_default=os.environ.get('MOTOR_YAML_DEFAULT'), motor=MOTOR, course=course, strategy=strat, trapped=0, t_detect=None, corner=None, depth_est=None,
               success=0, t_escape=None, sub=None, peak_roll=None, peak_pitch=None, peak_i_motor=None, energy_j=None,
               h_rel_max=None, exit=None, phases=None, reason=None, bms_cut=None, wall_s=None, yaw_dev_max=None,
               heading_trips=None)
    stage = 'approach'; ts = None; core = None; t_ok = None; cmd = (V_APP, 0.0, 0.0); sub = None
    while True:
        rclpy.spin_once(rig, timeout_sec=0.005)
        t = rig.now()
        if t - tl < 0.05:
            continue
        tl = t; rel = t - t0
        p = rig.pose; wh = rig.wheels()
        if p is None or wh is None:
            continue
        roll, pitch, yaw = p['rpy']
        xy = (p['x'], p['y'])
        mot = rig.motor
        if mot:
            peak['i'] = max(peak['i'], max(abs(v) for v in (mot.get('i_motor') or [0])))
        if stage != 'approach':
            peak['yaw'] = max(peak.get('yaw', 0.0), abs(math.degrees(se.wrap(yaw - yaw0))))
            peak['roll'] = max(peak['roll'], abs(math.degrees(roll))); peak['pitch'] = max(peak['pitch'], abs(math.degrees(pitch)))
        lifts = None
        if stage == 'approach':
            cmd = (V_APP, 0.0, -1.0 * se.wrap(yaw - yaw0))
            found = det.update(t, cmd[:2], xy, yaw, roll, pitch, rig.js)
            if found:
                row.update(trapped=1, t_detect=round(rel, 2), corner=C[found['corner']], depth_est=round(found['depth'], 3))
                print(f'DETECT {course} {strat} t={rel:.2f} {found}', flush=True)
                stage = 'base' if strat in CHAINS else 'escape'; ts = t; cmd = (0.0, 0.0, 0.0)
                if strat in CORES:
                    cls, prm = CORES[strat]
                    core = getattr(se, cls)(found['corner'], found['approach'], found['travel_since_drop'], params=prm,
                                            log=lambda s: print(f'  [{t - t0:6.2f}] {s}', flush=True))
            elif rel > 14.0 or p['x'] > 1.2:
                print(f'NOT TRAPPED {course} x={p["x"]:.3f}', flush=True)
                row['reason'] = 'not_trapped'; break
        elif stage == 'base':
            c = found['corner']
            back = math.atan2(-found['approach'][1], -found['approach'][0])
            tw, lifts, sub_ = base_cmd(t - ts, c, back, rig, CHAINS[strat])
            if sub_ != sub:
                print(f'  [{rel:6.2f}] base -> {sub_}', flush=True); sub = sub_
            if tw is None:
                row['reason'] = 'chain_exhausted'; break
            cmd = tw
        elif stage == 'escape':
            out = core.step(t, xy, yaw, roll, pitch, rig.js, mot)
            cmd, lifts = out['twist'], out['lifts']
            sub = out['phase']
            if core.done and t_ok is None:
                # give the ground-truth check 1.5 s after the core finished
                if not hasattr(core, 't_end'):
                    core.t_end = t
                if t - core.t_end > 1.5:
                    row['reason'] = core.reason; break
        rig.cmd(*cmd)
        rig.override(lifts)
        if stage != 'approach':
            ok = deck_ok(course, wh, p['rpy'])
            if ok and t_ok is None:
                t_ok = t
            if not ok:
                t_ok = None
            settled = stage == 'base' or (core is not None and core.done)
            if t_ok is not None and t - t_ok >= 1.0 and settled:
                row.update(success=1, t_escape=round(t_ok - ts, 2)); row['reason'] = row['reason'] or (core.reason if core else sub)
                break
            if t - ts > 80.0:
                row['reason'] = 'timeout'; break
        log.append([round(rel, 2), stage, sub, round(p['x'], 4), round(p['y'], 4), round(p['z'], 4),
                    round(math.degrees(roll), 2), round(math.degrees(pitch), 2)]
                   + [round(v, 4) for w in wh for v in w]
                   + [round(rig.js.get(f'{c}_lift_joint', 0), 4) for c in C]
                   + [round(rig.js.get(f'{c}_suspension_joint', 0), 4) for c in C]
                   + [round(se.h_rel(rig.js, k), 4) for k in range(4)]
                   + [round(v, 3) for v in cmd]
                   + ([round(v, 3) for v in (mot.get('i_motor') or [0] * 4)] if mot else [None] * 4))
    rig.spin_for(0.5, lambda _: (rig.cmd(), rig.override(None)))
    if core:
        row.update(h_rel_max=round(core.stats['h_rel_max'] or -1.0, 3), exit=core.stats['exit_used'],
                   heading_trips=core.stats.get('heading_trips'),
                   phases='|'.join(f'{a}:{b}' for a, b in core.stats['phases']))
    if stage == 'base':
        row['sub'] = sub
    row.update(yaw_dev_max=round(peak.get('yaw', 0.0), 1), peak_roll=round(peak['roll'], 1), peak_pitch=round(peak['pitch'], 1), peak_i_motor=round(peak['i'], 2),
               energy_j=round(rig.e_bat, 1), bms_cut=(rig.motor or {}).get('bms_cut'), wall_s=round(time.time() - w0, 1))
    if soc0 is not None and rig.bat is not None:
        row['soc_start'] = round(soc0, 3)
    print('ROW ' + json.dumps(row), flush=True)
    out = OUT
    if os.path.exists(out) and open(out).readline().strip().split(',') != list(row.keys()):
        out = OUT.replace('.csv', f'_{se.VERSION}.csv')        # new columns: own file, never misaligned rows
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()), extrasaction='ignore')
        if new:
            w.writeheader()
        w.writerow(row)
    os.makedirs(TRACE, exist_ok=True)
    with open(os.path.join(TRACE, f'{MOTOR}_{course}_{strat}' + (f'_r{rep}' if rep else '') + '.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'stage', 'sub', 'x', 'y', 'z', 'roll', 'pitch'] + [f'{c}_{k}' for c in ('fl', 'fr', 'rl', 'rr') for k in 'xyz']
                   + [f'lift_{c}' for c in ('fl', 'fr', 'rl', 'rr')] + [f'susp_{c}' for c in ('fl', 'fr', 'rl', 'rr')]
                   + [f'hrel_{c}' for c in ('fl', 'fr', 'rl', 'rr')] + ['vx', 'vy', 'wz'] + [f'i_{c}' for c in ('fl', 'fr', 'rl', 'rr')])
        w.writerows(log)
    return row


def main():
    rclpy.init()
    rig = Rig()
    w0 = time.time()
    while (rig.now() < 1 or rig.pose is None or not rig.js) and time.time() - w0 < 180:
        rclpy.spin_once(rig, timeout_sec=0.1)
    arb = subprocess.Popen(['ros2', 'run', 'masqiller_reconfig', 'lift_arbiter.py', '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', 'base_height:=0.04'], stdout=open(os.path.join(HERE, 'logs', f'arbiter_{MOTOR}.log'), 'w'),
                           stderr=subprocess.STDOUT, start_new_session=True)
    try:
        rig.spin_for(8.0, lambda _: rig.cmd())
        lf = [rig.js.get(f'{c}_lift_joint', -1) for c in C]
        print('lift check (0.04):', [round(v, 4) for v in lf], 'motor state:', rig.motor is not None, flush=True)
        if not all(abs(v - 0.04) < 0.006 for v in lf):
            print('ABORT: lifts do not follow the arbiter', flush=True); return 3
        for tr in [s for s in os.environ.get('TRIALS', '').split(',') if s]:
            f = tr.split(':')
            trial(rig, f[0], f[1], int(f[2]) if len(f) > 2 else 0)
        return 0
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            for pid in [arb.pid] + [int(d) for d in os.listdir('/proc') if d.isdigit() and _ppid(int(d)) == arb.pid]:
                if ours(pid):
                    try:
                        os.kill(pid, sig)
                    except OSError:
                        pass
            time.sleep(2)


def _ppid(pid):
    try:
        return int(open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()[1])
    except (OSError, ValueError, IndexError):
        return -1


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush(); os._exit(rc or 0)
