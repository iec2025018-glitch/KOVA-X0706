"""Leveller while driving (Rubicon slope). Env:
  LEV  = off | on        on: this script starts corner_leveler.py itself with LEVP params (launch with leveler:=false)
  LEVP = "name:=value ..." extra leveller params, e.g. "drive_level_speed:=0.0" for the old hold-while-moving
  CASE = slow | sprint | width
Phases: settle 25 s (leveller levels at rest) -> drive -> stop 10 s. During the drive it samples spring spread
(max-min of the 4 spring deflections), IMU roll/pitch, lift commands and leveller mode; ground truth (gz model -p)
gives speed tracking and a tip check. Prints one 'REPORT {json}' line.
"""
import json, math, os, re, signal, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Float64, Float64MultiArray, String

L = ['front_left', 'front_right', 'rear_left', 'rear_right']
LEV = os.environ.get('LEV', 'off'); LEVP = os.environ.get('LEVP', '').split(); CASE = os.environ.get('CASE', 'slow')
V = float(os.environ.get("V", "0.10"))   # slow-drive speed (m/s)
# (name, vx, vy, wz, sim seconds, width target or None)
PHASES = {'slow': [('along', V, 0, 0, 15, None), ('across', 0, V, 0, 15, None)],
          'sprint': [('sprint', 0.8, 0, 0, 2, None)],
          'width': [('along_compress', V, 0, 0, 15, -0.06), ('across_expand', 0, V, 0, 15, 0.0)]}[CASE]


def gt():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw)


rclpy.init(); n = Node('lev_drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {'js': None, 'rp': (0.0, 0.0), 'mode': '', 'lcmd': None}
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', dict(zip(m.name, m.position))), 20)
def imu(m):
    q = m.orientation
    st['rp'] = (math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))),
                math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))))
n.create_subscription(Imu, '/imu/data', imu, 20)
n.create_subscription(String, '/corner_leveler/mode', lambda m: st.__setitem__('mode', m.data), 20)
n.create_subscription(Float64MultiArray, '/lift_controller/commands', lambda m: st.__setitem__('lcmd', list(m.data)), 20)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
wpub = n.create_publisher(Float64, '/track_width_offset', 10)
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or st['js'] is None) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)

lev = None
if LEV == 'on':
    args = ['ros2', 'run', 'masqiller_description', 'corner_leveler.py', '--ros-args', '-p', 'use_sim_time:=true']
    for p in LEVP: args += ['-p', p]
    lev = subprocess.Popen(args, stdout=open(os.path.expanduser(f"~/swerve_metrics/masqiller_tests/logs/lev_{os.environ.get('TAG', 'x')}.log"), 'w'),
                           stderr=subprocess.STDOUT, start_new_session=True)

now = lambda: n.get_clock().now().nanoseconds * 1e-9
def susp(): return [1e3 * st['js'][f'{l}_suspension_joint'] for l in L]
def snap():
    j = st['js']; s = susp()
    return dict(susp_mm=[round(x, 1) for x in s], spread_mm=round(max(s) - min(s), 1),
                lift_mm=[round(1e3 * j[f'{l}_lift_joint'], 1) for l in L],
                width_mm=round(1e3 * j.get('width_left_joint', 0.0), 1), roll=round(st['rp'][0], 2), pitch=round(st['rp'][1], 2))
def run(sec, vx=0.0, vy=0.0, wz=0.0, width=None, rec=None):
    t = Twist(); t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz); t0 = now(); last = -1
    while now() - t0 < sec:
        pub.publish(t)
        if width is not None and now() - t0 >= 2.0: wpub.publish(Float64(data=float(width)))
        rclpy.spin_once(n, timeout_sec=0.02)
        if rec is not None and now() - last >= 0.05:
            last = now(); s = susp()
            rec.append(dict(t=now() - t0, spread=max(s) - min(s), roll=st['rp'][0], pitch=st['rp'][1], mode=st['mode'],
                            lcmd=st['lcmd'], lift=[1e3 * st['js'][f'{l}_lift_joint'] for l in L]))

def stats(rec):
    if not rec: return {}
    f = lambda k: [abs(r[k]) for r in rec]
    modes = {}
    for r in rec: modes[r['mode'] or 'none'] = modes.get(r['mode'] or 'none', 0) + 1
    lc = [r['lcmd'] for r in rec if r['lcmd']]
    lift_cmd_change = round(1e3 * max(max(c[i] for c in lc) - min(c[i] for c in lc) for i in range(4)), 1) if lc else None
    hs = [max(abs(x - y) for x, y in zip(r1['lcmd'], r0['lcmd'])) for r0, r1 in zip(rec, rec[1:])
          if r0['lcmd'] and r1['lcmd'] and r0['mode'].startswith('hold') and r1['mode'].startswith('hold')]
    lift_move = round(max(max(r['lift'][i] for r in rec) - min(r['lift'][i] for r in rec) for i in range(4)), 1)
    return dict(spread_mean=round(sum(f('spread')) / len(rec), 1), spread_max=round(max(f('spread')), 1),
                roll_mean=round(sum(f('roll')) / len(rec), 2), roll_max=round(max(f('roll')), 2),
                pitch_mean=round(sum(f('pitch')) / len(rec), 2), pitch_max=round(max(f('pitch')), 2),
                lift_cmd_change_mm=lift_cmd_change, lift_move_mm=lift_move,
                hold_cmd_step_mm=round(1e3 * max(hs), 2) if hs else None,     # largest command step while holding
                modes={k: round(v / len(rec), 2) for k, v in modes.items()}, n=len(rec))

rep = {'case': CASE, 'lev': LEV, 'levp': LEVP}
try:
    run(25.0); rep['rest'] = snap(); rep['rest_gt'] = {k: round(math.degrees(v), 2) for k, v in gt().items() if k in ('roll', 'pitch')}
    allrec = []; rep['phases'] = {}; tip = False
    for name, vx, vy, wz, dur, width in PHASES:
        rec = []
        run(min(1.0, dur / 4), vx, vy, wz, width, rec)          # speed-up; tracking measured after it
        a = gt(); a['sim'] = now()
        run(dur - min(1.0, dur / 4), vx, vy, wz, width, rec)
        b = gt(); b['sim'] = now()
        dt = b['sim'] - a['sim']; c, s_ = math.cos(a['yaw']), math.sin(a['yaw'])
        dx, dy = b['x'] - a['x'], b['y'] - a['y']
        bvx, bvy = (c * dx + s_ * dy) / dt, (-s_ * dx + c * dy) / dt
        cmd = math.hypot(vx, vy)
        along = (bvx * vx + bvy * vy) / cmd
        ph = stats(rec); ph['tracking_pct'] = round(100 * along / cmd, 1)
        ph['gt_end_roll_pitch'] = [round(math.degrees(b['roll']), 1), round(math.degrees(b['pitch']), 1)]
        ph['end'] = snap(); rep['phases'][name] = ph; allrec += rec
        tip = tip or max(abs(b['roll']), abs(b['pitch'])) > math.radians(45)
    rep['drive'] = stats(allrec)
    tip = tip or rep['drive']['roll_max'] > 45 or rep['drive']['pitch_max'] > 45
    stop = []; run(10.0, rec=stop); rep['stop'] = stats(stop); rep['after_stop_10s'] = snap()
    g = gt(); rep['after_stop_gt'] = [round(math.degrees(g['roll']), 1), round(math.degrees(g['pitch']), 1)]
    tip = tip or max(abs(g['roll']), abs(g['pitch'])) > math.radians(45)
    rep['tip'] = tip
finally:
    if lev is not None:
        try: os.killpg(lev.pid, signal.SIGINT); lev.wait(5)
        except Exception:
            try: os.killpg(lev.pid, signal.SIGKILL)
            except Exception: pass
print('REPORT ' + json.dumps(rep))
