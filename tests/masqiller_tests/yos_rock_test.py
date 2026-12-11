"""Rock collision on yosemite_core: for each site in yospen/rock_sites.json, put masqiller 2 m from the rock facing it
(set_pose), settle, drive 0.3 m/s for 10 s. Logs base pose, wheel centres and /contact* topics.
FAIL if a wheel sinks > 3 cm into the rock (wheel bottom below the rock top under it) or the chassis origin
(base_link) is over the rock footprint below its top surface; PASS otherwise (blocked, climbed or passed over).
Also checks the world log for CustomMeshShape errors / ODE abort.

11 Dec (rock_hit2 reported PASS but was INVALID): the robot crawled 0.05 m/s (0.3 commanded) and ended 1.6-1.9 m
short of every rock, so "blocked" was vacuous. Not the cmd keepalive (the 20 Hz thread was in place) and not the
grade (boulder approach is 2-4 deg DOWNHILL, same crawl); no motor model in this launch. The crawl is the world's
TerrainZones terramechanics (Bekker sinkage + Janosi shear, K = 1 cm vs a ~2.6 cm contact patch of the 40 mm wheel:
~75-80 % slip on dry meadow; the yos_pen meadow drive shows the same 0.05 m/s at 0.2 commanded). Changes:
  - approach: after settling at the site spawn the robot is re-placed on the same line, front wheels APPROACH_GAP
    (0.20 m) from the rock face (first point where the rock mesh rises 2 cm above the ground_z raster), z from the
    raster; the approach grade over that last metre is reported,
  - drive up to DRIVE_MAX (15 s sim) and stop PUSH_S (3 s) after the robot first touches the rock,
  - per-sample rock clearance of every wheel (horizontal distance to rock triangles that rise above the wheel
    bottom, minus the wheel radius) and the wheel speed / body speed slip from /joint_states,
  - honest verdict per site: FAIL (inside rock) | INVALID (never reached: min clearance > 3 cm) | PASS;
    overall FAIL if any FAIL, else INVALID if any INVALID, else PASS (+ the custom-mesh / ODE checks),
  - os._exit after the REPORT is flushed (exit-time gz/rclpy segfault, rc 139); exit 1 on an exception.
"""
import json, math, os, re, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests'))
from yos_ground import Ground
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import traceback
D = os.path.expanduser('~/swerve_metrics/masqiller_tests')
SITES = json.load(open(D + '/yospen/rock_sites.json'))
WN = os.environ.get('WORLD', 'yosemite_core'); R = 0.040; TAG = os.environ.get('TAG', 'yospen_rock_hit')
APPROACH_GAP = float(os.environ.get('APPROACH_GAP', '0.20'))   # m, front wheel edge -> rock face at the re-placement
DRIVE_MAX = float(os.environ.get('DRIVE_MAX', '15.0'))         # s sim, drive budget per site
PUSH_S = float(os.environ.get('PUSH_S', '3.0'))                # s sim of pushing after the first touch
TOUCH = 0.03                                                   # m: wheel clearance counted as reaching the rock
HX_FRONT = 0.1403 + R                                          # base -> front wheel edge (half wheelbase + radius)
_GZ = np.fromfile(os.path.expanduser('~/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/models/yosemite_real/'
                                     'yosemite_terrain/zones/ground_z.f32'), dtype='<f4').reshape(1200, 1200)
def ground_z(x, y):
    """bilinear ground_z raster (1 m, origin -599.5 / 599.5; TerrainZones' map; matches settled base z +-2 cm)"""
    c, r = x + 599.5, 599.5 - y; c0, r0 = int(math.floor(c)), int(math.floor(r)); fc, fr = c - c0, r - r0
    return float((_GZ[r0, c0] * (1 - fc) + _GZ[r0, c0 + 1] * fc) * (1 - fr) + (_GZ[r0 + 1, c0] * (1 - fc) + _GZ[r0 + 1, c0 + 1] * fc) * fr)
def ground_zv(X, Y):
    c, r = X + 599.5, 599.5 - Y; c0, r0 = np.floor(c).astype(int), np.floor(r).astype(int); fc, fr = c - c0, r - r0
    return ((_GZ[r0, c0] * (1 - fc) + _GZ[r0, c0 + 1] * fc) * (1 - fr) + (_GZ[r0 + 1, c0] * (1 - fc) + _GZ[r0 + 1, c0 + 1] * fc) * fr)
def rock_grid(G, res=0.01):
    """1 cm raster of the rock mesh top (max over triangles) and where it protrudes > 2 cm above the ground raster"""
    T = G.T; lo = T[:, :, :2].min((0, 1)) - 0.05; hi = T[:, :, :2].max((0, 1)) + 0.05
    nx, ny = int((hi[0] - lo[0]) / res) + 1, int((hi[1] - lo[1]) / res) + 1
    H = np.full((ny, nx), -np.inf)
    for a, b, c in T:
        l = np.minimum(np.minimum(a, b), c)[:2]; h = np.maximum(np.maximum(a, b), c)[:2]
        i0, i1 = int((l[0] - lo[0]) / res), int((h[0] - lo[0]) / res) + 1
        j0, j1 = int((l[1] - lo[1]) / res), int((h[1] - lo[1]) / res) + 1
        X, Y = np.meshgrid(lo[0] + res * np.arange(i0, i1 + 1), lo[1] + res * np.arange(j0, j1 + 1))
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(d) < 1e-12: continue
        l1 = ((b[1] - c[1]) * (X - c[0]) + (c[0] - b[0]) * (Y - c[1])) / d
        l2 = ((c[1] - a[1]) * (X - c[0]) + (a[0] - c[0]) * (Y - c[1])) / d
        l3 = 1 - l1 - l2; m = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
        Z = np.where(m, l1 * a[2] + l2 * b[2] + l3 * c[2], -np.inf)
        sub = H[j0:j1 + 1, i0:i1 + 1]; zz = Z[:sub.shape[0], :sub.shape[1]]
        np.maximum(sub, zz, out=sub)
    X, Y = np.meshgrid(lo[0] + res * np.arange(nx), lo[1] + res * np.arange(ny))
    return dict(lo=lo, res=res, H=H, X=X, Y=Y, P=H > ground_zv(X, Y) + 0.02)
def rock_clearance(RG, c, win=1.2):
    """horizontal distance from wheel centre c to the nearest rock cell that protrudes above the ground AND rises above
    the wheel bottom + 1 cm, minus the wheel radius (<= 0: touching / inside). None if none within `win` m."""
    lo, res = RG['lo'], RG['res']
    i0, i1 = max(0, int((c[0] - win - lo[0]) / res)), max(0, int((c[0] + win - lo[0]) / res) + 1)
    j0, j1 = max(0, int((c[1] - win - lo[1]) / res)), max(0, int((c[1] + win - lo[1]) / res) + 1)
    sl = (slice(j0, j1), slice(i0, i1))
    m = RG['P'][sl] & (RG['H'][sl] > c[2] - R + 0.01)
    if not m.any(): return None
    return float(np.hypot(RG['X'][sl][m] - c[0], RG['Y'][sl][m] - c[1]).min()) - R
WJ = [f'{w}_wheel_joint' for w in ('front_left', 'front_right', 'rear_left', 'rear_right')]
JS = {}
RGRID = [None]
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def rpy_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
rclpy.init(); n = Node('yos_rock_test', parameter_overrides=[Parameter('use_sim_time', value=True)]); buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
def _on_js(m):
    for i, nm in enumerate(m.name):
        if nm in WJ and i < len(m.velocity): JS[nm] = m.velocity[i]
n.create_subscription(JointState, '/joint_states', _on_js, 20)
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
    cl = [rock_clearance(RGRID[0], w[:3]) for w in out['wheels']]
    out['clear'] = [None if v is None else round(v, 3) for v in cl]
    out['clear_min'] = min([v for v in out['clear'] if v is not None], default=None)
    out['w_rad_s'] = [round(JS.get(j, float('nan')), 2) for j in WJ]
    return out
topics = [t for t in subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True).stdout.split() if 'contact' in t.lower()]
rep = {'case': os.environ.get('CASE'), 'contact_topics': topics, 'sites': {},
       'params': dict(approach_gap=APPROACH_GAP, drive_max_s=DRIVE_MAX, push_s=PUSH_S, touch_m=TOUCH, vx=0.3)}
def run_site(name, s):
    G = Ground(f'rock_{name}'); RGRID[0] = rock_grid(G)
    x, y, z, yaw = s['spawn']
    rep_s = {'rock': {k: s[k] for k in ('x', 'y', 'r', 'h', 'mesh', 'cls', 'depth_cm')}, 'spawn': s['spawn']}
    # place on the site's approach line, APPROACH_GAP short of the rock face (z: ground_z raster + 8 cm drop)
    hx, hy = math.cos(yaw), math.sin(yaw); face = None
    for i in range(0, 600):
        d = i * 0.01; px, py = x + hx * d, y + hy * d
        if G.h(px, py) > ground_z(px, py) + 0.02: face = d; break
    if face is not None:
        d = max(0.0, face - HX_FRONT - APPROACH_GAP)
        for _ in range(4):        # an oblique face is nearer one front wheel: back off until that wheel is APPROACH_GAP away
            fw = [(x + hx * d + hx * 0.1403 - hy * sg * 0.238, y + hy * d + hy * 0.1403 + hx * sg * 0.238) for sg in (1, -1)]
            cl = [rock_clearance(RGRID[0], (px, py, ground_z(px, py) + R)) for px, py in fw]
            cl = [v for v in cl if v is not None]
            if not cl or min(cl) >= APPROACH_GAP - 0.01: break
            d = max(0.0, d - (APPROACH_GAP - min(cl)))
        nx, ny, nz = x + hx * d, y + hy * d, ground_z(x + hx * d, y + hy * d) + 0.08
        a, b = max(0.0, face - 1.0), max(0.0, face - 0.05)
        rep_s.update(face_dist_from_spawn=round(face, 2), placed=[round(nx, 3), round(ny, 3), round(nz, 3)],
                     approach_grade_deg=round(math.degrees(math.atan2(ground_z(x + hx * b, y + hy * b) - ground_z(x + hx * a, y + hy * a), b - a)), 1),
                     set_pose=set_pose(nx, ny, nz, yaw))
    else:                                               # no rock face on the line: drive from the site spawn as before
        rep_s.update(face_dist_from_spawn=None, set_pose=set_pose(x, y, z, yaw))
    spin(4.0)
    files = {t: open(f'{D}/logs/{TAG}_{name}_{t.strip("/").replace("/", "_")}.txt', 'w') for t in topics}
    procs = [subprocess.Popen(['gz', 'topic', '-e', '-t', t], stdout=f, stderr=subprocess.DEVNULL) for t, f in files.items()]
    log = [sample(G)]; t0 = now(); t_touch = None
    CMD['vx'] = 0.3
    while now() - t0 < DRIVE_MAX and (t_touch is None or now() - t_touch < PUSH_S):
        tl = now()
        while now() - tl < 0.25: rclpy.spin_once(n, timeout_sec=0.02)
        log.append(sample(G))
        if t_touch is None and log[-1]['clear_min'] is not None and log[-1]['clear_min'] <= TOUCH: t_touch = now()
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
    cmin = min([l['clear_min'] for l in log if l['clear_min'] is not None], default=None)
    reached = cmin is not None and cmin <= TOUCH
    outcome = ('FAIL (inside rock)' if fail else 'never reached the rock' if not reached else
               ('climbed/over' if dz > 0.05 or bpen is not None else 'blocked at the rock' if travel < 2.5 else 'passed beside'))
    # slip from the drive samples before the touch: body speed vs mean |wheel speed| * R
    pre = [l for l in log if t_touch is None or l['t'] <= t_touch]
    dt = pre[-1]['t'] - pre[0]['t'] if len(pre) > 1 else 0.0
    v_body = math.hypot(pre[-1]['base'][0] - pre[0]['base'][0], pre[-1]['base'][1] - pre[0]['base'][1]) / dt if dt > 0 else None
    wv = [abs(v) for l in pre[1:] for v in l['w_rad_s'] if v == v]
    v_wheel = R * sum(wv) / len(wv) if wv else None
    rep_s.update(dist_start=round(d0, 2), dist_end=round(d1, 2), travel=round(travel, 2), dz=round(dz, 3), wheel_pen_max=wpen,
                 base_below_rock_top_max=bpen, contacts=cont, clear_start=log[0]['clear_min'], clear_min=cmin, reached=reached,
                 t_touch=None if t_touch is None else round(t_touch - t0, 2), drive_s=round(log[-1]['t'] - log[0]['t'], 2),
                 v_body=None if v_body is None else round(v_body, 3), v_wheel_rim=None if v_wheel is None else round(v_wheel, 3),
                 slip=None if not (v_body is not None and v_wheel) else round(1 - v_body / v_wheel, 2),
                 result='FAIL' if fail else ('PASS' if reached else 'INVALID'), outcome=outcome)
    rep['sites'][name] = rep_s
    json.dump(log, open(f'{D}/logs/{TAG}_{name}_trace.json', 'w'))
try:
    for name, s in SITES.items():
        run_site(name, s)
    wl = open(f'{D}/logs/world_{TAG}.log').read()
    rep['custommesh_errors'] = wl.count('CustomMeshShape'); rep['ode_abort'] = ('Aborted' in wl) or ('dDebug' in wl)
    res = [v['result'] for v in rep['sites'].values()]
    rep['result'] = ('FAIL' if 'FAIL' in res or rep['custommesh_errors'] or rep['ode_abort'] else
                     'INVALID' if 'INVALID' in res else 'PASS')
    print('REPORT ' + json.dumps(rep), flush=True)
    code = 0
except Exception:
    traceback.print_exc(); print('PARTIAL ' + json.dumps(rep), flush=True); code = 1
sys.stdout.flush(); sys.stderr.flush()
os._exit(code)   # no interpreter teardown: gz/rclpy exit segfault (rc 139) after the data was complete
