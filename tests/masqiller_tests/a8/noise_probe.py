"""A8 sensor-noise probe (robot standing still). Run through harness_w.sh.

Records, for DUR s of sim time after SETTLE s:
  /imu/data            per-axis mean and sigma of gyro / accel (+ sigma of first differences / sqrt 2, drift-robust)
  /lidar/points        per-ray temporal range sigma; mean x of the rays hitting the a8_wall vs the geometric distance
  /tof/*               per-ray temporal range sigma and mean range for the 8 VL53L1X
  /camera/depth/image_raw, /camera/image_raw (if bridged & publishing): per-pixel temporal sigma, by depth bin
Writes results/imu_<TAG>.csv (t, wx, wy, wz, ax, ay, az) for imu_allan.py and prints REPORT {json}.
Env: TAG, DUR (60), SETTLE (5), WALL_X (-5.0, front face of a8_wall), OUT (results dir), IMU_ONLY (0)
Long IMU captures: RTF is ~0.4 even IMU-only, so give harness_w.sh a timeout > 400 s + 2.5 x DUR; the CSV is
also dumped every 60 s of sim time.
"""
import json, math, os, re, subprocess, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan, PointCloud2

TAG = os.environ.get('TAG', 'probe')
DUR = float(os.environ.get('DUR', '60'))
SETTLE = float(os.environ.get('SETTLE', '5'))
WALL_X = float(os.environ.get('WALL_X', '-5.0'))
IMU_ONLY = os.environ.get('IMU_ONLY', '0') == '1'
OUT = os.environ.get('OUT', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results'))
os.makedirs(OUT, exist_ok=True)
TOF = [f'{c}_{r}' for c in ('fl', 'fr', 'bl', 'br') for r in ('obstacle', 'cliff')]
MAXF_DEPTH = 60


def model_pose():
    try:
        out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
        nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        return nums[-2] + nums[-1]          # x y z roll pitch yaw
    except Exception:                       # noqa: BLE001
        return None


rclpy.init()
n = Node('a8_noise_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731
st = {'t0': None, 'rec': False}
imu, lid, tof, dep, rgb = [], [], {k: [] for k in TOF}, [], []


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def on_imu(m):
    if st['rec']:
        a, w = m.linear_acceleration, m.angular_velocity
        imu.append((stamp(m), w.x, w.y, w.z, a.x, a.y, a.z))


def on_pc(m):
    if not st['rec'] or IMU_ONLY:
        return
    names = [f.name for f in m.fields]
    off = {f.name: f.offset for f in m.fields}
    if not all(k in names for k in 'xyz'):
        return
    raw = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
    xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1)
    lid.append(xyz)


def mk_tof(k):
    def cb(m):
        if st['rec'] and not IMU_ONLY:
            tof[k].append(np.array(m.ranges, dtype=np.float64))
    return cb


def on_depth(m):
    if st['rec'] and not IMU_ONLY and len(dep) < MAXF_DEPTH and m.encoding == '32FC1':
        dep.append(np.frombuffer(bytes(m.data), dtype=np.float32).reshape(m.height, m.width).copy())


def on_rgb(m):
    if st['rec'] and not IMU_ONLY and len(rgb) < MAXF_DEPTH and m.encoding in ('rgb8', 'bgr8'):
        rgb.append(np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.width, 3).mean(2).astype(np.float32))


q = qos_profile_sensor_data
n.create_subscription(Imu, '/imu/data', on_imu, 200)
n.create_subscription(PointCloud2, '/lidar/points', on_pc, q)
for k in TOF:
    n.create_subscription(LaserScan, f'/tof/{k}', mk_tof(k), q)
n.create_subscription(Image, '/camera/depth/image_raw', on_depth, q)
n.create_subscription(Image, '/camera/image_raw', on_rgb, q)

w0 = time.time()
while now() < 1.0 and time.time() - w0 < 60:
    rclpy.spin_once(n, timeout_sec=0.05)
t_start = now()
while now() - t_start < SETTLE and time.time() - w0 < 300:
    rclpy.spin_once(n, timeout_sec=0.05)
pose0 = model_pose()
st['rec'] = True
t_rec = now()
last_dump = now()
csv_path = os.path.join(OUT, f'imu_{TAG}.csv')
try:
    while now() - t_rec < DUR and time.time() - w0 < 60 + 300 + 20 * DUR:
        rclpy.spin_once(n, timeout_sec=0.02)
        if now() - last_dump > 60 and imu:      # partial dump: long captures survive a harness timeout
            np.savetxt(csv_path, np.array(imu), delimiter=',', header='t,wx,wy,wz,ax,ay,az', comments='', fmt='%.9g')
            last_dump = now()
except Exception as ex:                          # noqa: BLE001  e.g. external shutdown: still report what we have
    print('probe interrupted:', type(ex).__name__)
st['rec'] = False
pose1 = model_pose()
rep = {'tag': TAG, 'sim_s': round(now() - t_rec, 2), 'wall_s': round(time.time() - w0, 1), 'pose0': pose0, 'pose1': pose1}

# ---------------- IMU
if imu:
    a = np.array(imu)
    np.savetxt(os.path.join(OUT, f'imu_{TAG}.csv'), a, delimiter=',', header='t,wx,wy,wz,ax,ay,az', comments='', fmt='%.9g')
    dt = np.diff(a[:, 0])
    r = {'n': len(a), 'rate_hz': round(1 / np.median(dt), 2) if len(dt) else None}
    for i, k in enumerate(['wx', 'wy', 'wz', 'ax', 'ay', 'az']):
        x = a[:, i + 1]
        r[k] = {'mean': float(np.mean(x)), 'sd': float(np.std(x)), 'sd_diff': float(np.std(np.diff(x)) / math.sqrt(2))}
    rep['imu'] = r

# ---------------- L2
if lid:
    sizes = {len(x) for x in lid}
    P = max(sizes, key=lambda s: sum(len(x) == s for x in lid))
    X = np.stack([x for x in lid if len(x) == P])                 # [F, P, 3]
    R = np.linalg.norm(X, axis=2)
    ok = np.all(np.isfinite(R), 0) & np.all(R > 0.1, 0) & np.all(R < 29.0, 0)
    sd = R[:, ok].std(0)
    r = {'frames': len(X), 'points': P, 'valid_rays': int(ok.sum()), 'range_sd_median': float(np.median(sd)) if ok.any() else None,
         'range_sd_mean': float(np.mean(sd)) if ok.any() else None}
    # wall rays: ahead (|azimuth| < 20 deg), |elevation| < 15 deg, x in 2..4 m
    mx = X.mean(0)
    az = np.degrees(np.arctan2(mx[:, 1], mx[:, 0]))
    el = np.degrees(np.arctan2(mx[:, 2], np.hypot(mx[:, 0], mx[:, 1])))
    wsel = ok & (np.abs(az) < 20) & (np.abs(el) < 15) & (mx[:, 0] > 2.0) & (mx[:, 0] < 4.0)
    if wsel.any() and pose0:
        lidar_x = pose0[0] + math.cos(pose0[5]) * -0.06        # lidar_link_joint xyz -0.06 0 0.3585 (yaw only)
        exp = WALL_X - lidar_x
        xs = X[:, wsel, 0]
        r['wall'] = {'rays': int(wsel.sum()), 'expected_x': exp, 'mean_x': float(xs.mean()),
                     'bias': float(xs.mean() - exp), 'x_sd_per_ray_median': float(np.median(xs.std(0))),
                     'x_sd_all': float(xs.std()), 'pitch_deg': math.degrees(pose0[4])}
    rep['lidar'] = r

# ---------------- ToF
rt = {}
for k, fr in tof.items():
    if not fr:
        continue
    L = min(len(x) for x in fr)
    R = np.stack([x[:L] for x in fr])
    ok = np.all(np.isfinite(R), 0) & np.all(R > 0.03, 0) & np.all(R < 3.99, 0)
    rt[k] = {'frames': len(R), 'rays': L, 'valid': int(ok.sum()),
             'sd_median': float(np.median(R[:, ok].std(0))) if ok.any() else None,
             'mean_range': float(R[:, ok].mean()) if ok.any() else None}
if rt:
    rep['tof'] = rt

# ---------------- D435i
if len(dep) >= 5:
    D = np.stack(dep)
    ok = np.all(np.isfinite(D), 0) & np.all(D > 0.05, 0) & np.all(D < 9.9, 0)
    md, sd = D.mean(0), D.std(0)
    r = {'frames': len(D), 'valid_px': int(ok.sum()), 'sd_median': float(np.median(sd[ok])) if ok.any() else None}
    for lo, hi in ((0.3, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 5.0)):
        s = ok & (md >= lo) & (md < hi)
        if s.sum() > 100:
            r[f'sd_{lo}-{hi}m'] = float(np.median(sd[s]))
    rep['depth'] = r
if len(rgb) >= 5:
    G = np.stack(rgb)
    rep['rgb'] = {'frames': len(G), 'gray_sd_median': float(np.median(G.std(0))), 'gray_sd_mean': float(G.std(0).mean())}

print('REPORT ' + json.dumps(rep))
