#!/usr/bin/env python3
"""IMU accelerometer-source check (A8 "IMU aliasing fix"): gz vs kinematic (vs diagnose) on validation_courses.

Sub-commands (selftest: offline check of the analysis maths on synthetic data):
  run      --source S --out F.npz   drive the profile below in a running sim and record /imu/data,
                                    /imu/data_filtered, /imu/a/data (if present) and the gz ground-truth model pose
                                    (gz-transport /world/<w>/dynamic_pose/info, subscribed directly)
  analyze  --run S=F.npz ... [--steps diagnose_steps.csv.gz] --table table.md --json results.json
                                    metrics + pass criteria per source; Markdown table (RESULTS.md is written by hand
                                    from it, with the interpretation)

Profile (sim time, C1 slope_10 lane, spawn x=-2.0 y=5.0, flat floor up to the 10 deg board at x=1.0):
  settle 5 s | rest_flat 15 s | drive_flat vx 0.3 4 s | stop_flat 4 s | climb vx 0.3 until GT x >= 1.55 or stalled (max 14 s)
  | hold_slope 7 s | descend vx -0.3 until GT x <= -0.6 (max 14 s) | stop2 3 s | spin_pos wz 0.5 4 s | stop3 2 s
  | spin_neg wz -0.5 4 s | rest_end 4 s
Ground truth: specific force at the IMU point f = R_imu^T (d2p/dt2 + [0 0 g]) from the 60 Hz model pose and the URDF
fixed-joint chain to the IMU frame; body rate from successive GT quaternions. Both IMU and GT are compared after the
same zero-phase 5 Hz low-pass (4th order, numpy), because the 60 Hz GT pose cannot resolve higher frequencies and the
consumers (leveller, guard, slip detector, complementary filter) work below ~5 Hz. The bug under test is a DC/low-
frequency error (phase-locked sampling of 50 Hz impulse trains), so it shows up fully in this band.
"""
import argparse, gzip, json, math, os, sys, time
import numpy as np

G = 9.8   # gz default world gravity (validation_courses.sdf sets none)
LP_HZ = 5.0

# --------------------------------------------------------------------------------------------- pass criteria
# name: (threshold, comparison, reason)
CRITERIA = {
    'rest_accel_std': (0.05, '<=', 'with sensor_noise:=off the gz sensor adds no noise, so any at-rest spread is a sim '
                       'artefact (contact chatter / aliasing). 0.05 m/s^2 is ~0.3 deg of tilt per sample and ~2-3x the '
                       'BMI055/BMI088 datasheet white noise at 100 Hz (0.015-0.02 m/s^2), so the artefact must stay below it.'),
    'rest_g_err_pct': (1.0, '<=', 'at rest |f| must equal g; >1 % breaks the complementary filter accel gate (0.15 g) margin '
                       'and any accel-based tilt.'),
    'rest_tilt_err_deg': (0.3, '<=', 'gravity direction vs GT attitude on flat and on the 10 deg board. Noise is off, so '
                          'there is no bias; 0.3 deg is well under the leveller/guard resolution and the 5 deg guard stop margin.'),
    'stop_decel_ratio': ((0.85, 1.15), 'in', 'mean 5 Hz deceleration IMU/GT during the flat stop. Slip/skid detection '
                         '(B5/D3 hard-stop gate) and gravity feed-forward use accel magnitude; the known bug read 0.38x-6.7x.'),
    'dyn_rms': (0.15, '<=', '5 Hz specific-force error RMS (vector) on flat drive, climb and descent: ~25 % of the 0.6 m/s^2 '
                'drive ramp and ~0.9 deg of gravity-reference error for the complementary filter.'),
    'gyro_bias': (0.002, '<=', 'at-rest gyro mean (noise off) per axis; the EKF fuses vyaw only, 0.002 rad/s = 7 deg/min.'),
    'yaw_rate_ratio_err_pct': (1.0, '<=', 'mean gyro z / GT yaw rate over the spins: heading scale error feeds the EKF directly.'),
    'gyro_rms': (0.03, '<=', '5 Hz gyro error RMS (vector) over all motion.'),
    'gyro_lag_ms': (20.0, '<=', '|time offset| gyro z vs GT yaw rate (cross-correlation); robot_localization fuses by stamp.'),
    'orient_err_deg': (0.1, '<=', '/imu/data orientation vs GT imu_link attitude (frame / convention check; the gz '
                       'orientation is GT by design, attitude_source:=gt relies on it).'),
    'filt_rest_err_deg': (0.5, '<=', '/imu/data_filtered roll/pitch at rest (flat and on the board) vs GT; leveller input.'),
    'filt_motion_rms_deg': (1.0, '<=', '/imu/data_filtered roll/pitch error RMS while moving; leveller / stability guard input.'),
    'filt_motion_max_deg': (2.5, '<=', 'worst roll/pitch error while moving: must stay below half the guard 5 deg stop margin.'),
    'rate_hz': ((97.0, 103.0), 'in', '/imu/data rate (100 Hz configured): EKF queue and filter dt.'),
}


def check(name, v):
    thr, op, _ = CRITERIA[name]
    if v is None or not np.isfinite(v):
        return None
    return bool(thr[0] <= v <= thr[1]) if op == 'in' else bool(v <= thr)


# --------------------------------------------------------------------------------------------- math helpers
def quat_to_mat(q):
    """q (...,4) as x y z w -> (...,3,3)"""
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def mat_rp(R):
    """roll, pitch (rad) of rotation(s) R (...,3,3), ZYX convention"""
    return np.arctan2(R[..., 2, 1], R[..., 2, 2]), -np.arcsin(np.clip(R[..., 2, 0], -1, 1))


def mat_yaw(R):
    return np.arctan2(R[..., 1, 0], R[..., 0, 0])


def quat_continuous(q):
    q = q.copy()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    return q


def butter2(fc, fs):
    k = math.tan(math.pi * fc / fs); s2 = math.sqrt(2.0); n = 1.0 / (1 + s2 * k + k * k)
    b = np.array([k * k * n, 2 * k * k * n, k * k * n]); a = np.array([1.0, 2 * (k * k - 1) * n, (1 - s2 * k + k * k) * n])
    return b, a


def _lfilter(b, a, x):
    y = np.empty_like(x); x1 = x2 = x[0]; y1 = y2 = x[0]
    for i, xi in enumerate(x):
        yi = b[0] * xi + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        x2, x1, y2, y1 = x1, xi, y1, yi; y[i] = yi
    return y


def lowpass(x, fs, fc=LP_HZ):
    """zero-phase 4th-order Butterworth (2nd order forward + backward), reflect-padded; x (N,) or (N,k)"""
    x = np.asarray(x, float)
    if x.ndim == 2:
        return np.stack([lowpass(x[:, i], fs, fc) for i in range(x.shape[1])], 1)
    if len(x) < 8:
        return x.copy()
    b, a = butter2(fc, fs); pad = min(len(x) - 1, int(3 * fs / fc))
    xp = np.concatenate([2 * x[0] - x[pad:0:-1], x, 2 * x[-1] - x[-2:-pad - 2:-1]])
    y = _lfilter(b, a, xp); y = _lfilter(b, a, y[::-1])[::-1]
    return y[pad:pad + len(x)]


def interp(tg, t, x):
    x = np.asarray(x, float)
    if x.ndim == 1:
        return np.interp(tg, t, x)
    return np.stack([np.interp(tg, t, x[:, i]) for i in range(x.shape[1])], 1)


# --------------------------------------------------------------------------------------------- URDF chain
def urdf_offset(urdf_xml, frame):
    """pose of `frame` in the URDF root link (= gz model frame) through fixed joints: (xyz (3,), R (3,3), root)"""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_xml)
    joints = {}
    for j in root.findall('joint'):          # top-level only: <transmission>/<gazebo> also hold <joint> elements
        c = j.find('child').get('link'); p = j.find('parent').get('link'); o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        joints[c] = (p, np.array(xyz), rpy_to_mat(*rpy), j.get('type'))
    T_p, T_R = np.zeros(3), np.eye(3); f = frame
    while f in joints:
        p, xyz, R, typ = joints[f]
        if typ != 'fixed':
            raise RuntimeError(f'non-fixed joint between {frame} and the root ({f} <- {p}, {typ})')
        T_p, T_R = xyz + R @ T_p, R @ T_R; f = p
    return T_p, T_R, f


# --------------------------------------------------------------------------------------------- run (in the sim)
def cmd_run(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from cmd_keepalive import CmdKeepAlive

    rclpy.init()
    n = Node('imu_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    be = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rec = {k: [] for k in ('imu', 'filt', 'imu_a', 'gt')}
    meta = {'source': a.source, 'frames_seen': [], 'imu_frame': None, 'imu_a_frame': None, 'cov': None}
    urdf = {'xml': None}

    def on_imu(key):
        def cb(m):
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            o, w, l = m.orientation, m.angular_velocity, m.linear_acceleration
            rec[key].append((st, l.x, l.y, l.z, w.x, w.y, w.z, o.x, o.y, o.z, o.w))
            if key == 'imu' and meta['cov'] is None:
                meta['imu_frame'] = m.header.frame_id
                meta['cov'] = {'orientation': list(m.orientation_covariance), 'gyro': list(m.angular_velocity_covariance),
                               'accel': list(m.linear_acceleration_covariance)}
            if key == 'imu_a' and meta['imu_a_frame'] is None:
                meta['imu_a_frame'] = m.header.frame_id
        return cb

    # GT straight from gz-transport: the ros_gz Pose_V -> TFMessage bridge drops the pose names (child_frame_id ''),
    # so the model cannot be picked out of /world/<w>/dynamic_pose/info on the ROS side (found 11 Dec, first run)
    from gz.transport import Node as GzNode
    from gz.msgs.pose_v_pb2 import Pose_V

    def on_gt(m):
        st = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        for pz in m.pose:
            if len(meta['frames_seen']) < 60 and pz.name not in meta['frames_seen']:
                meta['frames_seen'].append(pz.name)
            if pz.name == a.model:
                p, q = pz.position, pz.orientation
                rec['gt'].append((st, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    gzn = GzNode()
    if not gzn.subscribe(Pose_V, f'/world/{a.world}/dynamic_pose/info', on_gt):
        print('IMU_CHECK_RUN_FAILED gz subscribe', flush=True)
        return 2

    n.create_subscription(Imu, '/imu/data', on_imu('imu'), be)
    n.create_subscription(Imu, '/imu/data_filtered', on_imu('filt'), be)
    n.create_subscription(Imu, '/imu/a/data', on_imu('imu_a'), be)
    n.create_subscription(String, '/robot_description', lambda m: urdf.__setitem__('xml', m.data), latched)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    ka = CmdKeepAlive(pub)
    now = lambda: n.get_clock().now().nanoseconds * 1e-9
    log = n.get_logger()

    end = time.time() + 180
    while time.time() < end and not (rec['imu'] and rec['gt'] and urdf['xml'] and now() > 1.0
                                     and n.count_subscribers('/cmd_vel') > 0):
        rclpy.spin_once(n, timeout_sec=0.05)
    if not (rec['imu'] and rec['gt'] and urdf['xml']):
        log.error(f"no data: imu {len(rec['imu'])} gt {len(rec['gt'])} urdf {bool(urdf['xml'])} "
                  f"frames {meta['frames_seen'][:20]}")
        print('IMU_CHECK_RUN_FAILED no data', flush=True)
        return 2
    phases = []
    gx = lambda: rec['gt'][-1][1]

    def stalled():
        # no GT progress for 1.5 s (the 330 rpm JGB37 holds only ~4.2 deg, so it stops on the 10 deg board; the
        # climb still covers the board edge and puts the robot on the slope for the hold)
        g = rec['gt']; t = g[-1][0]; i = len(g) - 1
        while i > 0 and g[i][0] > t - 1.5:
            i -= 1
        return t - g[i][0] >= 1.4 and abs(g[-1][1] - g[i][1]) < 0.005

    def seg(label, s, vx=0.0, wz=0.0, until=None):
        ka.set(vx=vx, wz=wz); t0 = now()
        while now() - t0 < s:
            rclpy.spin_once(n, timeout_sec=0.005)
            if until is not None and now() - t0 > 3.0 and until():
                break
        phases.append((label, t0, now()))
        log.info(f'{label}: {now() - t0:.1f} s, GT x {gx():.2f}')

    seg('settle', 5.0)
    seg('rest_flat', 15.0)
    seg('drive_flat', 4.0, vx=0.3)
    seg('stop_flat', 4.0)
    seg('climb', 14.0, vx=0.3, until=lambda: gx() >= 1.55 or stalled())
    seg('hold_slope', 7.0)
    seg('descend', 14.0, vx=-0.3, until=lambda: gx() <= -0.6)
    seg('stop2', 3.0)
    seg('spin_pos', 4.0, wz=0.5)
    seg('stop3', 2.0)
    seg('spin_neg', 4.0, wz=-0.5)
    seg('rest_end', 4.0)
    ka.set()

    offs = {}
    for key, fr in (('imu', meta['imu_frame'] or 'imu_link'), ('imu_a', meta['imu_a_frame'])):
        if fr:
            try:
                p, R, root = urdf_offset(urdf['xml'], fr)
                offs[key] = {'frame': fr, 'xyz': p.tolist(), 'R': R.tolist(), 'root': root}
            except Exception as e:   # noqa: BLE001
                log.warning(f'URDF offset of {fr}: {e}')
    meta.update(phases=phases, offsets=offs, model=a.model,
                counts={k: len(v) for k, v in rec.items()})
    np.savez_compressed(a.out, meta=json.dumps(meta), urdf=np.array(urdf['xml']), **{k: np.array(v, float) for k, v in rec.items()})
    print('IMU_CHECK_RUN_OK ' + json.dumps(meta['counts']) + f" phases {len(phases)} -> {a.out}", flush=True)
    n.destroy_node(); rclpy.shutdown()
    return 0


# --------------------------------------------------------------------------------------------- analysis
def load(path):
    d = np.load(path, allow_pickle=False)
    meta = json.loads(str(d['meta']))
    if 'urdf' in d.files and str(d['urdf']):
        for key, fr in (('imu', meta.get('imu_frame') or 'imu_link'), ('imu_a', meta.get('imu_a_frame'))):
            if fr and key not in meta.get('offsets', {}):
                p_, R_, root = urdf_offset(str(d['urdf']), fr)
                meta.setdefault('offsets', {})[key] = {'frame': fr, 'xyz': p_.tolist(), 'R': R_.tolist(), 'root': root}
    return meta, {k: d[k] for k in ('imu', 'filt', 'imu_a', 'gt')}


def gt_on_grid(gt, tg, off):
    """GT specific force (imu frame) and body rate (imu frame) on grid tg, plus R_imu on the grid"""
    t = gt[:, 0]; keep = np.concatenate([[True], np.diff(t) > 1e-6]); gt = gt[keep]; t = gt[:, 0]
    q = quat_continuous(gt[:, 4:8]); R = quat_to_mat(q)
    r_off = np.array(off['xyz']); R_off = np.array(off['R'])
    p = gt[:, 1:4] + R @ r_off
    tm = 0.5 * (t[1:] + t[:-1]); v = np.diff(p, axis=0) / np.diff(t)[:, None]
    # body rate: q_k^-1 q_k+1
    q0, q1 = q[:-1], q[1:]
    x0, y0, z0, w0 = -q0[:, 0], -q0[:, 1], -q0[:, 2], q0[:, 3]
    x1, y1, z1, w1 = q1[:, 0], q1[:, 1], q1[:, 2], q1[:, 3]
    rel = np.stack([w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1, w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1,
                    w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1, w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1], 1)
    rel *= np.sign(rel[:, 3:4] + 1e-12)
    w_body = 2 * rel[:, :3] / np.diff(t)[:, None]          # model (root) frame
    w_imu = w_body @ R_off                                   # R_off^T w per row
    qg = interp(tg, t, q); qg /= np.linalg.norm(qg, axis=1, keepdims=True)
    Rg = quat_to_mat(qg) @ R_off
    # anti-aliased GT acceleration: mean acceleration over each grid cell = (v(t+h) - v(t-h)) / 2h from the GT
    # velocity (position differences between the ~1-8 ms gz pose stamps). Interpolating the raw second difference
    # instead would sample the 50 Hz wheel-command impulse train phase-locked to the grid, i.e. alias exactly like
    # the bug under test (found 11 Dec: it read -0.42 instead of -0.9 m/s^2 in the flat stop).
    h = 0.5 * float(np.median(np.diff(tg)))
    a_w = (interp(tg + h, tm, v) - interp(tg - h, tm, v)) / (2 * h) + np.array([0, 0, G])
    f = np.einsum('nji,nj->ni', Rg, a_w)
    return f, interp(tg, tm, w_imu), Rg, interp(tg, t, gt[:, 1:4])


def window(phases, label, skip=0.0, dur=None, trim=0.0):
    for lab, t0, t1 in phases:
        if lab == label:
            s = t0 + skip
            return s, (min(t1, s + dur) if dur else t1 - trim)
    return None


def mask(tg, *wins):
    m = np.zeros(len(tg), bool)
    for w in wins:
        if w:
            m |= (tg >= w[0]) & (tg <= w[1])
    return m


def tilt_from_f(f):
    return np.arctan2(f[..., 1], f[..., 2]), np.arctan2(-f[..., 0], np.hypot(f[..., 1], f[..., 2]))


def analyze_imu(meta, d, key, phases):
    """metrics for one IMU stream (key 'imu' or 'imu_a') of one run"""
    imu, gt = d[key], d['gt']
    off = meta['offsets'].get(key)
    if imu.size == 0 or off is None:
        return None
    imu = imu[np.concatenate([[True], np.diff(imu[:, 0]) > 1e-9])]
    t0 = max(imu[0, 0], gt[0, 0]) + 0.2; t1 = min(imu[-1, 0], gt[-1, 0]) - 0.2
    fs = 100.0; tg = np.arange(t0, t1, 1 / fs)
    f_gt, w_gt, Rg, pos = gt_on_grid(gt, tg, off)
    f_gt_lp, w_gt_lp = lowpass(f_gt, fs), lowpass(w_gt, fs)
    # low-pass at the stream's own rate BEFORE resampling to the 100 Hz grid: a 200 Hz BMI088 stream (80 Hz
    # bandwidth) still carries the 50 Hz wheel-command ripple, which picking every 2nd sample would alias to DC
    # (found 11 Dec: imu_a read 1.31x GT in the analysis while its raw plateau mean matched GT)
    fs_n = 1.0 / float(np.median(np.diff(imu[:, 0])))
    f_im_lp = interp(tg, imu[:, 0], lowpass(imu[:, 1:4], fs_n))
    w_im_lp = interp(tg, imu[:, 0], lowpass(imu[:, 4:7], fs_n))
    roll_gt, pitch_gt = mat_rp(Rg)
    W = {k: window(phases, k, 2.0, trim=0.2) for k in ('rest_flat', 'hold_slope')}
    out = {'n': int(len(imu)), 'rate_hz': (len(imu) - 1) / (imu[-1, 0] - imu[0, 0]),
           'stamps_monotonic': bool(np.all(np.diff(d[key][:, 0]) > 0)),
           'dt_max_ms': float(np.max(np.diff(d[key][:, 0])) * 1e3)}
    # --- rest
    raw_t = imu[:, 0]
    for nm, w in (('flat', W['rest_flat']), ('slope', W['hold_slope'])):
        if not w:
            continue
        rm = (raw_t >= w[0]) & (raw_t <= w[1]); gm = mask(tg, w)
        fr = imu[rm, 1:4]
        out[f'rest_{nm}_accel_std'] = float(np.max(np.std(fr, axis=0)))
        out[f'rest_{nm}_accel_std_xyz'] = np.std(fr, axis=0).tolist()
        out[f'rest_{nm}_g_err_pct'] = float(abs(np.mean(np.linalg.norm(fr, axis=1)) - G) / G * 100)
        r_a, p_a = tilt_from_f(np.mean(fr, axis=0))
        out[f'rest_{nm}_gt_roll_deg'] = float(np.degrees(np.mean(roll_gt[gm])))
        out[f'rest_{nm}_gt_pitch_deg'] = float(np.degrees(np.mean(pitch_gt[gm])))
        out[f'rest_{nm}_tilt_err_deg'] = float(np.degrees(max(abs(r_a - np.mean(roll_gt[gm])),
                                                              abs(p_a - np.mean(pitch_gt[gm])))))
        out[f'rest_{nm}_gyro_bias'] = float(np.max(np.abs(np.mean(imu[rm, 4:7], axis=0))))
        out[f'rest_{nm}_offset_xyz'] = (np.mean(fr, axis=0) - np.mean(f_gt_lp[gm], axis=0)).tolist()
    # constant offset (turn-on bias of the BMI088 streams): removed for the dynamic metrics, reported separately
    bias = np.array(out.get('rest_flat_offset_xyz', [0, 0, 0])) if key != 'imu' else np.zeros(3)
    e = f_im_lp - bias - f_gt_lp
    for nm, labs in (('flat', ('drive_flat', 'stop_flat')), ('climb', ('climb',)), ('descend', ('descend', 'stop2'))):
        m = mask(tg, *[window(phases, l) for l in labs])
        if m.any():
            out[f'dyn_rms_{nm}'] = float(np.sqrt(np.mean(np.sum(e[m] ** 2, axis=1))))
            out[f'dyn_max_{nm}'] = float(np.max(np.linalg.norm(e[m], axis=1)))
    out['dyn_rms'] = max(out.get(f'dyn_rms_{k}', 0.0) for k in ('flat', 'climb', 'descend'))
    # stop deceleration on the flat (first 2 s after the stop command; samples where GT |a_x| > 0.15)
    # (forward axis of the robot = x of the model frame: rotate the sensor-frame values by the mount rotation)
    R_off = np.array(off['R'])
    ax_gt = (f_gt_lp @ R_off.T)[:, 0]; ax_im = ((f_im_lp - bias) @ R_off.T)[:, 0]
    ws = window(phases, 'stop_flat', 0.0, 2.0); m = mask(tg, ws); sel = m & (np.abs(ax_gt) > 0.15)
    if sel.sum() > 5:
        out['stop_gt_decel'] = float(np.mean(ax_gt[sel]))
        out['stop_imu_decel'] = float(np.mean(ax_im[sel]))
        out['stop_decel_ratio'] = out['stop_imu_decel'] / out['stop_gt_decel']
        out['stop_gt_peak'] = float(np.min(ax_gt[m])); out['stop_imu_peak'] = float(np.min(ax_im[m]))
    # start acceleration on the flat (first 1.5 s of drive_flat)
    wa = window(phases, 'drive_flat', 0.0, 1.5); m = mask(tg, wa); sel = m & (np.abs(ax_gt) > 0.15)
    if sel.sum() > 5:
        out['start_accel_ratio'] = float(np.mean(ax_im[sel]) / np.mean(ax_gt[sel]))
    # cruise vibration (raw 100 Hz x/z spread at constant speed, informational)
    wc = window(phases, 'drive_flat', 1.5)
    if wc:
        rm = (raw_t >= wc[0]) & (raw_t <= wc[1])
        out['cruise_raw_std_xz'] = [float(np.std(imu[rm, 1])), float(np.std(imu[rm, 3]))]
    # gyro
    mot = mask(tg, *[window(phases, l) for l in ('drive_flat', 'stop_flat', 'climb', 'hold_slope', 'descend', 'stop2',
                                                  'spin_pos', 'stop3', 'spin_neg')])
    ew = w_im_lp - w_gt_lp
    out['gyro_rms'] = float(np.sqrt(np.mean(np.sum(ew[mot] ** 2, axis=1))))
    out['gyro_bias'] = out.get('rest_flat_gyro_bias')
    sp = mask(tg, window(phases, 'spin_pos', 1.0), window(phases, 'spin_neg', 1.0))
    if sp.any():
        out['yaw_rate_ratio_err_pct'] = float(abs(np.sum(np.abs(w_im_lp[sp, 2])) / np.sum(np.abs(w_gt_lp[sp, 2])) - 1) * 100)
        spl = mask(tg, window(phases, 'spin_pos'), window(phases, 'stop3'), window(phases, 'spin_neg'))
        a_, b_ = w_im_lp[spl, 2], w_gt_lp[spl, 2]
        lags = range(-10, 11)
        cc = [np.dot(a_[max(0, k):len(a_) + min(0, k)], b_[max(0, -k):len(b_) - max(0, k)]) for k in lags]
        k = int(np.argmax(cc)); lag = list(lags)[k]
        if 0 < k < len(cc) - 1:   # parabolic refinement
            den = cc[k - 1] - 2 * cc[k] + cc[k + 1]
            lag += 0.5 * (cc[k - 1] - cc[k + 1]) / den if den else 0
        out['gyro_lag_ms'] = float(abs(lag) * 1000 / fs)
    # orientation of the message vs GT
    if key == 'imu':
        Ri = quat_to_mat(interp(tg, imu[:, 0], quat_continuous(imu[:, 7:11])))
        dR = np.einsum('nji,njk->nik', Rg, Ri)
        ang = np.degrees(np.arccos(np.clip((np.trace(dR, axis1=1, axis2=2) - 1) / 2, -1, 1)))
        out['orient_err_deg'] = float(np.max(ang[mot | mask(tg, W['rest_flat'])]))
    out['_series'] = dict(tg=tg, f_gt_lp=f_gt_lp, f_im_lp=f_im_lp, roll_gt=roll_gt, pitch_gt=pitch_gt, Rg=Rg, pos=pos)
    return out


def analyze_filt(meta, d, phases, ser):
    f = d['filt']
    if f.size == 0:
        return None
    f = f[np.concatenate([[True], np.diff(f[:, 0]) > 1e-9])]
    tg = ser['tg']; m_in = (tg >= f[0, 0]) & (tg <= f[-1, 0])
    R = quat_to_mat(interp(tg, f[:, 0], quat_continuous(f[:, 7:11])))
    r, p = mat_rp(R)
    err = np.degrees(np.maximum(np.abs(r - ser['roll_gt']), np.abs(p - ser['pitch_gt'])))
    out = {}
    for nm, w in (('flat', window(phases, 'rest_flat', 2.0, trim=0.2)), ('slope', window(phases, 'hold_slope', 2.0, trim=0.2))):
        m = mask(tg, w) & m_in
        out[f'filt_rest_{nm}_err_deg'] = float(np.mean(err[m])) if m.any() else None
    out['filt_rest_err_deg'] = max(v for v in (out['filt_rest_flat_err_deg'], out['filt_rest_slope_err_deg']) if v is not None)
    mot = mask(tg, *[window(phases, l) for l in ('drive_flat', 'stop_flat', 'climb', 'descend', 'stop2',
                                                  'spin_pos', 'stop3', 'spin_neg')]) & m_in
    out['filt_motion_rms_deg'] = float(np.sqrt(np.mean(err[mot] ** 2)))
    out['filt_motion_max_deg'] = float(np.max(err[mot]))
    for nm, labs in (('flat', ('drive_flat', 'stop_flat')), ('climb', ('climb',)), ('descend', ('descend', 'stop2'))):
        m = mask(tg, *[window(phases, l) for l in labs]) & m_in
        out[f'filt_max_{nm}_deg'] = float(np.max(err[m])) if m.any() else None
    yaw_f, yaw_g = mat_yaw(R), mat_yaw(ser['Rg'])
    dy = np.unwrap(yaw_f - yaw_g)
    ok = np.where(m_in)[0]
    out['filt_yaw_drift_deg'] = float(np.degrees(dy[ok[-1]] - dy[ok[0]])) if len(ok) else None
    return out


def analyze_steps(path, phases):
    """diagnose debug CSV (1 kHz, sensor 'imu'): emulate the gz 100 Hz sampler at all 10 phases (dart column) and the
    kinematic output (out column) against the true 1-step derivative (kin), flat-stop deceleration ratio"""
    op = gzip.open if path.endswith('.gz') else open
    rows = []
    with op(path, 'rt') as fh:
        next(fh)
        for line in fh:
            c = line.rstrip('\n').split(',')
            if c[1] == 'imu':
                rows.append([float(v) for v in (c[0], *c[2:])])
    A = np.array(rows)
    if len(A) < 1000:
        return None
    t = A[:, 0]; dart, kin, out = A[:, 1:4], A[:, 4:7], A[:, 7:10]
    fs = 1.0 / np.median(np.diff(t))
    truth = lowpass(kin[:, 0], fs)
    ws = window(phases, 'stop_flat', 0.0, 2.0)
    m = (t >= ws[0]) & (t <= ws[1]); sel = m & (np.abs(truth) > 0.15)
    res = {'fs': fs, 'true_decel': float(np.mean(truth[sel]))}
    ratios_dart, ratios_out = [], []
    step = int(round(fs / 100.0))
    for ph in range(step):
        idx = np.arange(ph, len(t), step)
        for col, lst in ((dart, ratios_dart), (out, ratios_out)):
            y = lowpass(col[idx, 0], fs / step); yi = np.interp(t, t[idx], y)
            lst.append(float(np.mean(yi[sel]) / res['true_decel']))
    wr = window(phases, 'rest_flat', 2.0); mr = (t >= wr[0]) & (t <= wr[1])
    res.update(gz_phase_ratio_min=min(ratios_dart), gz_phase_ratio_max=max(ratios_dart),
               kin_phase_ratio_min=min(ratios_out), kin_phase_ratio_max=max(ratios_out),
               gz_ratios=ratios_dart, kin_ratios=ratios_out,
               rest_dart_std_1khz=float(np.max(np.std(dart[mr], axis=0))),
               rest_kin_std_1khz=float(np.max(np.std(kin[mr], axis=0))),
               rest_out_std_1khz=float(np.max(np.std(out[mr], axis=0))))
    return res


def fmt(v, nd=3):
    if v is None:
        return 'n/a'
    if isinstance(v, bool):
        return 'yes' if v else 'NO'
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(fmt(x, nd) for x in v) + ']'
    return f'{v:.{nd}f}' if isinstance(v, float) else str(v)


ROWS = [  # (label, key, criterion or None, digits)
    ('/imu/data rate (Hz)', 'rate_hz', 'rate_hz', 1),
    ('At-rest accel std, flat (m/s², worst axis)', 'rest_flat_accel_std', 'rest_accel_std', 4),
    ('At-rest accel std, on the 10° board (m/s²)', 'rest_slope_accel_std', 'rest_accel_std', 4),
    ('At-rest abs(f) error vs g, flat (%)', 'rest_flat_g_err_pct', 'rest_g_err_pct', 2),
    ('Gravity tilt error vs GT, flat (°)', 'rest_flat_tilt_err_deg', 'rest_tilt_err_deg', 3),
    ('Gravity tilt error vs GT, 10° board (°)', 'rest_slope_tilt_err_deg', 'rest_tilt_err_deg', 3),
    ('Flat stop: mean decel IMU / GT', 'stop_decel_ratio', 'stop_decel_ratio', 2),
    ('Flat stop: GT mean decel (m/s²)', 'stop_gt_decel', None, 3),
    ('Flat stop: IMU mean decel (m/s²)', 'stop_imu_decel', None, 3),
    ('Flat start: mean accel IMU / GT', 'start_accel_ratio', None, 2),
    ('5 Hz accel error RMS, flat drive+stop (m/s²)', 'dyn_rms_flat', 'dyn_rms', 3),
    ('5 Hz accel error RMS, climb incl. board edge (m/s²)', 'dyn_rms_climb', 'dyn_rms', 3),
    ('5 Hz accel error RMS, descent incl. edge (m/s²)', 'dyn_rms_descend', 'dyn_rms', 3),
    ('5 Hz accel error max, climb (m/s²)', 'dyn_max_climb', None, 3),
    ('Cruise raw 100 Hz std x / z (m/s², info)', 'cruise_raw_std_xz', None, 3),
    ('Gyro bias at rest (rad/s, worst axis)', 'gyro_bias', 'gyro_bias', 5),
    ('Gyro 5 Hz error RMS, all motion (rad/s)', 'gyro_rms', 'gyro_rms', 4),
    ('Spin yaw-rate scale error (%)', 'yaw_rate_ratio_err_pct', 'yaw_rate_ratio_err_pct', 2),
    ('Gyro z lag vs GT (ms)', 'gyro_lag_ms', 'gyro_lag_ms', 1),
    ('/imu/data orientation vs GT, max (°)', 'orient_err_deg', 'orient_err_deg', 3),
    ('/imu/data_filtered roll/pitch err at rest (°)', 'filt_rest_err_deg', 'filt_rest_err_deg', 3),
    ('/imu/data_filtered roll/pitch err RMS moving (°)', 'filt_motion_rms_deg', 'filt_motion_rms_deg', 3),
    ('/imu/data_filtered roll/pitch err max moving (°)', 'filt_motion_max_deg', 'filt_motion_max_deg', 2),
    ('/imu/data_filtered yaw drift over run (°, info)', 'filt_yaw_drift_deg', None, 2),
]


def cmd_analyze(a):
    runs = {}
    for spec in a.run:
        name, path = spec.split('=', 1)
        if not os.path.exists(path):
            print(f'missing {path}, skipped'); continue
        meta, d = load(path)
        ph = meta['phases']
        r = analyze_imu(meta, d, 'imu', ph)
        if r is None:
            print(f'{name}: no /imu/data'); continue
        ser = r.pop('_series')
        fr = analyze_filt(meta, d, ph, ser) or {}
        r.update(fr)
        ra = analyze_imu(meta, d, 'imu_a', ph)
        if ra:
            ra.pop('_series')
        cov = meta.get('cov') or {}
        r['frame_id'] = meta.get('imu_frame'); r['gyro_cov_zz'] = (cov.get('gyro') or [0] * 9)[8]
        r['accel_cov_zz'] = (cov.get('accel') or [0] * 9)[8]; r['orient_cov_0'] = (cov.get('orientation') or [0])[0]
        r['counts'] = meta['counts']; r['phases'] = {p[0]: round(p[2] - p[1], 2) for p in ph}
        r['gt_rate_hz'] = (len(d['gt']) - 1) / (d['gt'][-1, 0] - d['gt'][0, 0])
        r['max_x'] = float(np.max(d['gt'][:, 1])); r['imu_a'] = ra
        pf = {}
        for _, key, crit, _ in ROWS:
            if crit:
                pf[key] = check(crit, r.get(key))
        pf['stamps_monotonic'] = r['stamps_monotonic']
        r['pass'] = pf; r['all_pass'] = all(v is not False for v in pf.values())
        r['n_fail'] = sum(1 for v in pf.values() if v is False)
        runs[name] = r
    steps = analyze_steps(a.steps, load(dict(s.split('=', 1) for s in a.run)['diagnose'])[0]['phases']) \
        if a.steps and os.path.exists(a.steps) and 'diagnose' in dict(s.split('=', 1) for s in a.run) else None
    if a.json:
        json.dump({'runs': runs, 'steps': steps, 'criteria': {k: [v[0], v[1], v[2]] for k, v in CRITERIA.items()}},
                  open(a.json, 'w'), indent=1, default=float)
    names = list(runs)
    L = ['| Metric | Criterion | ' + ' | '.join(names) + ' |', '|---|---|' + '---|' * len(names)]
    for lab, key, crit, nd in ROWS:
        c = ''
        if crit:
            thr, op, _ = CRITERIA[crit]
            c = f'{thr[0]}–{thr[1]}' if op == 'in' else f'≤ {thr}'
        cells = []
        for nm in names:
            v = runs[nm].get(key); ok = runs[nm]['pass'].get(key)
            cells.append(fmt(v, nd) + ('' if ok is None else (' ✓' if ok else ' **FAIL**')))
        L.append(f'| {lab} | {c} | ' + ' | '.join(cells) + ' |')
    L.append('| **Criteria failed** | | ' + ' | '.join(str(runs[nm]['n_fail']) for nm in names) + ' |')
    table = '\n'.join(L)
    print(table)
    for nm in names:
        ra = runs[nm].get('imu_a')
        if ra:
            print(f"{nm} imu_a: stop ratio {fmt(ra.get('stop_decel_ratio'), 2)}, dyn_rms {fmt(ra.get('dyn_rms'))}, "
                  f"rest std {fmt(ra.get('rest_flat_accel_std'), 4)}, rate {fmt(ra.get('rate_hz'), 1)}")
    if steps:
        print('steps:', json.dumps({k: v for k, v in steps.items() if not isinstance(v, list)}))
    if a.table:
        open(a.table, 'w').write(table + '\n')
    return 0


# --------------------------------------------------------------------------------------------- offline self-test
def cmd_selftest(a):
    """synthetic run with exact IMU values (must pass) and one with the flat-stop deceleration scaled by 0.4 (the
    aliasing signature; must fail only stop_decel_ratio). Checks the quaternion / lever-arm / mount-rotation maths."""
    import tempfile
    dt = 1e-3; t = np.arange(0, 66, dt)
    s_ = lambda x: np.clip(x / 0.5, 0, 1)
    ramp = lambda t0, t1, v: v * (s_(t - t0) - s_(t - t1))
    vx = ramp(20, 24, 0.3) + ramp(28, 40, 0.3)
    x = np.cumsum(vx) * dt - 2.0
    pitch = -np.radians(10) * np.clip((x - 1.0) / 0.3, 0, 1)
    z = np.cumsum(-np.tan(pitch) * vx) * dt + 0.05
    yaw = np.cumsum(ramp(50, 54, 0.5) - ramp(56, 60, 0.5)) * dt
    R = np.array([rpy_to_mat(0, p_, y_) for p_, y_ in zip(pitch, yaw)])
    P = np.stack([x * np.cos(yaw), x * np.sin(yaw), z], 1)

    def m2q(R):
        w = np.sqrt(np.maximum(1 + R[:, 0, 0] + R[:, 1, 1] + R[:, 2, 2], 1e-12)) / 2
        return np.stack([(R[:, 2, 1] - R[:, 1, 2]) / (4 * w), (R[:, 0, 2] - R[:, 2, 0]) / (4 * w),
                         (R[:, 1, 0] - R[:, 0, 1]) / (4 * w), w], 1)
    offs = {'imu': {'frame': 'imu_link', 'xyz': [0, 0, -0.05], 'R': np.eye(3).tolist(), 'root': 'base_footprint'},
            'imu_a': {'frame': 'imu_a_link', 'xyz': [0.02, 0.03, 0.03], 'R': rpy_to_mat(0, 0, 1.5708).tolist(),
                      'root': 'base_footprint'}}

    def sensor(key, rate, sc, bias):
        o = offs[key]; Ro = np.array(o['R']); pi = P + R @ np.array(o['xyz']); Ri = R @ Ro
        acc = np.gradient(np.gradient(pi, dt, axis=0), dt, axis=0)
        f = np.einsum('nji,nj->ni', Ri, acc + [0, 0, G]); lin = np.einsum('nji,nj->ni', Ri, acc)
        W_ = np.einsum('nji,njk->nik', Ri, np.gradient(Ri, dt, axis=0)); w = np.stack([W_[:, 2, 1], W_[:, 0, 2], W_[:, 1, 0]], 1)
        fwd = lin @ Ro.T; neg = (fwd[:, 0] < 0) & (t > 24) & (t < 26)
        f[neg] -= (1 - sc) * (np.outer(fwd[neg, 0], [1, 0, 0]) @ Ro)
        idx = np.arange(0, len(t), int(round(1 / (rate * dt))))
        return np.column_stack([t[idx], f[idx] + bias, w[idx], m2q(Ri)[idx]])
    gi = np.arange(0, len(t), 17)
    gt = np.column_stack([t[gi], P[gi], m2q(R)[gi]])
    names = ['settle', 'rest_flat', 'drive_flat', 'stop_flat', 'climb', 'hold_slope', 'descend', 'stop2', 'spin_pos',
             'stop3', 'spin_neg', 'rest_end']
    b = [0, 5, 20, 24, 28, 40, 44, 48, 50, 54, 56, 60, 64]
    phases = [(nm, b[i], b[i + 1]) for i, nm in enumerate(names)]
    tmp = tempfile.mkdtemp(prefix='imu_check_selftest_'); specs = []
    for nm, sc in (('exact', 1.0), ('alias04', 0.4)):
        imu = sensor('imu', 100, sc, np.zeros(3)); ia = sensor('imu_a', 200, sc, np.array([0.3, -0.2, 0.1]))
        meta = dict(source=nm, phases=phases, offsets=offs, imu_frame='imu_link', imu_a_frame='imu_a_link', counts={},
                    cov={'orientation': [0] * 9, 'gyro': [0] * 8 + [1e-4], 'accel': [0] * 8 + [1e-3]})
        f = os.path.join(tmp, nm + '.npz')
        np.savez_compressed(f, meta=json.dumps(meta), imu=imu, filt=imu, imu_a=ia, gt=gt); specs.append(f'{nm}={f}')
    js = os.path.join(tmp, 'r.json')
    cmd_analyze(argparse.Namespace(run=specs, steps=None, json=js, table=None))
    r = json.load(open(js))['runs']
    fails = {k: [m for m, v in r[k]['pass'].items() if v is False] for k in r}
    ok = (fails['exact'] == [] and fails['alias04'] == ['stop_decel_ratio']
          and abs(r['exact']['imu_a']['stop_decel_ratio'] - 1) < 0.05 and abs(r['alias04']['imu_a']['stop_decel_ratio'] - 0.4) < 0.05)
    print('SELFTEST', 'PASS' if ok else 'FAIL', json.dumps(fails), flush=True)
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest='cmd', required=True)
    r = sp.add_parser('run'); r.add_argument('--source', required=True); r.add_argument('--out', required=True)
    r.add_argument('--model', default='masqiller'); r.add_argument('--world', default='validation_courses')
    z = sp.add_parser('analyze'); z.add_argument('--run', action='append', required=True)
    z.add_argument('--steps'); z.add_argument('--json'); z.add_argument('--table')
    sp.add_parser('selftest')
    a = ap.parse_args()
    sys.exit({'run': cmd_run, 'analyze': cmd_analyze, 'selftest': cmd_selftest}[a.cmd](a))


if __name__ == '__main__':
    main()
