"""Rock collision on yosemite_core: for each site in yospen/rock_sites.json, put masqiller 2 m from the rock facing it
(set_pose), settle, drive 0.3 m/s for 10 s. Logs base pose, wheel centres and /contact* topics.
FAIL if a wheel sinks > 3 cm into the rock (wheel bottom below the rock top under it) or the chassis origin
(base_link) is over the rock footprint below its top surface; PASS otherwise (blocked, climbed or passed over).
Also checks the world log for CustomMeshShape errors / ODE abort."""
import json, math, os, re, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests'))
from yos_ground import Ground
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
D = os.path.expanduser('~/swerve_metrics/masqiller_tests')
SITES = json.load(open(D + '/yospen/rock_sites.json'))
WN = os.environ.get('WORLD', 'yosemite_core'); R = 0.040; TAG = os.environ.get('TAG', 'yospen_rock_hit')
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def rpy_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
rclpy.init(); n = Node('yos_rock_test', parameter_overrides=[Parameter('use_sim_time', value=True)]); buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
def spin(s, vx=0.0):
    CMD['vx'] = vx; t0 = now()
    while now() - t0 < s: rclpy.spin_once(n, timeout_sec=0.02)
def model_pose():
    # retried: under load `gz model -p` occasionally returns nothing (crashed the 02:09 run)
    for _ in range(5):
        out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True).stdout
        rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        if len(rows) >= 2: return np.array(rows[-2]), rows[-1]
        time.sleep(0.5)
    raise RuntimeError('gz model -p returned no pose 5 times')
# /cmd_vel from a background thread at 20 Hz: sample() blocks for > 0.5 s wall (gz subprocess), which tripped the
# driver's 0.5 s cmd_timeout between publishes, so the 02:09 run crawled 0.54 m in 10 s and never reached the rock.
import threading
CMD = {'vx': 0.0}
def _cmd_loop():
    while rclpy.ok():
        t = Twist(); t.linear.x = float(CMD['vx']); pub.publish(t); time.sleep(0.05)
threading.Thread(target=_cmd_loop, daemon=True).start()
def set_pose(x, y, z, yaw):
    req = f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0, y: 0, z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}'
    r = subprocess.run(['gz', 'service', '-s', f'/world/{WN}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', req], capture_output=True, text=True)
    return r.stdout.strip()
def sample(G):
    P, rpy = model_pose(); Rb = rpy_rot(*rpy); out = {'t': round(now(), 2), 'base': [round(v, 3) for v in P], 'rpy': [round(v, 3) for v in rpy], 'wheels': []}
    worst = -9.0
    for w in ['front_left', 'front_right', 'rear_left', 'rear_right']:
        tf = buf.lookup_transform('base_footprint', f'{w}_wheel', rclpy.time.Time()).transform
        c = P + Rb @ np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        top = G.h(c[0], c[1]); pen = (top - (c[2] - R)) if top > -1e8 else None
        out['wheels'].append([round(v, 3) for v in c] + [None if pen is None else round(pen, 3)])
        if pen is not None: worst = max(worst, pen)
    tf = buf.lookup_transform('base_footprint', 'base_link', rclpy.time.Time()).transform
    b = P + Rb @ np.array([tf.translation.x, tf.translation.y, tf.translation.z]); top = G.h(b[0], b[1])
    out['base_link'] = [round(v, 3) for v in b]; out['base_below_rock_top'] = None if top < -1e8 else round(top - b[2], 3)
    out['wheel_pen_max'] = None if worst == -9.0 else round(worst, 3)
    return out
topics = [t for t in subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True).stdout.split() if 'contact' in t.lower()]
rep = {'case': os.environ.get('CASE'), 'contact_topics': topics, 'sites': {}}
for name, s in SITES.items():
    G = Ground(f'rock_{name}')
    x, y, z, yaw = s['spawn']
    rep_s = {'rock': {k: s[k] for k in ('x', 'y', 'r', 'h', 'mesh', 'cls', 'depth_cm')}, 'spawn': s['spawn'], 'set_pose': set_pose(x, y, z, yaw)}
    spin(4.0)
    files = {t: open(f'{D}/logs/{TAG}_{name}_{t.strip("/").replace("/", "_")}.txt', 'w') for t in topics}
    procs = [subprocess.Popen(['gz', 'topic', '-e', '-t', t], stdout=f, stderr=subprocess.DEVNULL) for t, f in files.items()]
    log = [sample(G)]; t0 = now()
    CMD['vx'] = 0.3
    while now() - t0 < 10.0:
        tl = now()
        while now() - tl < 0.25: rclpy.spin_once(n, timeout_sec=0.02)
        log.append(sample(G))
    CMD['vx'] = 0.0
    spin(1.0)
    for p in procs: p.terminate()
    for f in files.values(): f.close()
    cont = {}
    for t in topics:
        txt = open(files[t].name).read()
        cont[t] = {'msgs': txt.count('header'), 'rock_hits': len(re.findall(r'rocks_(granite|riverbed)_\d+_\d+', txt))}
    d0 = math.hypot(log[0]['base'][0] - s['x'], log[0]['base'][1] - s['y'])
    d1 = math.hypot(log[-1]['base'][0] - s['x'], log[-1]['base'][1] - s['y'])
    travel = math.hypot(log[-1]['base'][0] - log[0]['base'][0], log[-1]['base'][1] - log[0]['base'][1])
    wpen = max([l['wheel_pen_max'] for l in log if l['wheel_pen_max'] is not None], default=None)
    bpen = max([l['base_below_rock_top'] for l in log if l['base_below_rock_top'] is not None], default=None)
    fail = (wpen is not None and wpen > 0.03) or (bpen is not None and bpen > 0.03)
    dz = log[-1]['base'][2] - log[0]['base'][2]
    outcome = 'FAIL (inside rock)' if fail else ('blocked' if d1 > s['r'] * 0.8 and travel < 2.5 else ('climbed/over' if dz > 0.05 or bpen is not None else 'passed beside'))
    rep_s.update(dist_start=round(d0, 2), dist_end=round(d1, 2), travel=round(travel, 2), dz=round(dz, 3), wheel_pen_max=wpen,
                 base_below_rock_top_max=bpen, contacts=cont, result='FAIL' if fail else 'PASS', outcome=outcome)
    rep['sites'][name] = rep_s
    json.dump(log, open(f'{D}/logs/{TAG}_{name}_trace.json', 'w'))
wl = open(f'{D}/logs/world_{TAG}.log').read()
rep['custommesh_errors'] = wl.count('CustomMeshShape'); rep['ode_abort'] = ('Aborted' in wl) or ('dDebug' in wl)
rep['result'] = 'PASS' if all(v['result'] == 'PASS' for v in rep['sites'].values()) and rep['custommesh_errors'] == 0 and not rep['ode_abort'] else 'FAIL'
print('REPORT ' + json.dumps(rep))
