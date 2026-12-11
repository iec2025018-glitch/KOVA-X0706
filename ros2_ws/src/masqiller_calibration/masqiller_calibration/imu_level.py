"""Accelerometer offset of the attitude IMU (/imu/data or /imu/data_raw) from static readings at several headings.

Pure numpy (no ROS), used by scripts/calib_imu_level.py and test/offline/test_imu_level.py.

Model (sensor frame s = the IMU message frame, imu_link; the robot stands on a plane and turns about that plane's
normal n, which is base_link z when the chassis is parallel to the plane):

    m_k = b + g * M^T R_z(psi_k)^T u + noise                (specific force at rest, heading k)

    m_k  mean accelerometer reading at heading k (m/s^2), psi_k heading change of the robot about n since heading 0
    b    accelerometer offset (what imu_complementary.py acc_bias subtracts)
    u    gravity direction (unit, "up") in the robot frame at heading 0; the ground tilt is acos(u_z)
    M    board mounting rotation vs the turning axis (small; see "what b contains" below)

With M = I the xy part is linear in (b_xy, w = g u_xy):  m_k,xy = b_xy + R2(-psi_k) w   (R2 = 2-D rotation).
Two headings 180 deg apart: R2(-pi) = -I, so b_xy = (m_0,xy + m_1,xy) / 2 and w = (m_0,xy - m_1,xy) / 2: the ground
tilt cancels.  With the measured psi (gyro / orientation) the 4 x 4 system is solved exactly, so a turn of 170 deg is
not an error; N > 2 headings are solved by least squares (see solve_headings).

z offset: the robot does not turn upside down, so b_z and g*u_z enter every reading the same way.  It comes from the
magnitude:  |m_k - b| = g_local  ->  b_z = mean_k( m_k,z - sqrt(g_local^2 - |m_k,xy - b_xy|^2) ).
Assumptions: sensor z within ~30 deg of up (positive root), accelerometer scale error ~0 (a z scale error s gives
b_z error s*g: 1 % -> 0.1 m/s^2), g_local known (local_gravity(); 9.80665 is 0.017 m/s^2 high at 25 deg N, sea level).
b_z hardly matters for the attitude filter: it scales atan2(a_y, a_z) by (1 + b_z/g), i.e. 1 % of the tilt.

What b contains: with a board tilt M (rotation e vs the turning axis), m_0 + m_1 = 2 b + 2 g u_z M^T e_z, so the xy
result is  b_chip,xy + g * (board tilt vs the chassis)  - the "effective offset" that makes imu_complementary.py
report the attitude of the CHASSIS (the axis the robot turns about) rather than of the board.  This is what the
consumers (stability guard, corner leveller) need, and imu_link has no rpy in the URDF, so nothing applies the board
tilt twice.  Re-mounting the board means re-calibrating.
"""
import math

import numpy as np

G_STD = 9.80665


class LevelCalError(ValueError):
    """the recording cannot give a trustworthy offset (robot moved, wrong heading, wrong topic, ...)."""


# ------------------------------------------------------------------------------------------------ helpers
def local_gravity(lat_deg, height_m=0.0):
    """WGS84 normal gravity (Somigliana closed form, series) minus the free-air gradient. Error < 1e-4 m/s^2
    against the normal field; local anomalies are up to ~5e-4 m/s^2."""
    s = math.sin(math.radians(lat_deg))
    s2 = math.sin(2 * math.radians(lat_deg))
    return 9.780327 * (1 + 0.0053024 * s * s - 0.0000058 * s2 * s2) - 3.086e-6 * height_m


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def _exp_so3(w):
    th = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / th ** 2 * (K @ K)


def _quat_to_R(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def heading_of(R):
    """rotation angle about the (sensor) z axis of a relative rotation R (frame k in frame 0)."""
    return math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])


def tilt_of(R):
    """angle between the z axes of the two frames (deg): how far from a pure turn about z the motion was."""
    return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))


# ------------------------------------------------------------------------------------------------ windows
DEFAULT_LIMITS = dict(
    acc_std_max=0.06,     # m/s^2 per axis: BMI055 / BNO055 white noise at 100 Hz is ~0.015; footsteps, touching: >0.1
    gyro_std_max=0.01,    # rad/s per axis (0.57 deg/s); noise ~0.003
    gyro_mean_max=0.05,   # rad/s: |mean rate| (bias up to ~0.02 + a slow creep / still turning)
    drift_max=0.03,       # m/s^2: mean of the first third vs the last third (0.03 = 0.18 deg: slow settling)
    min_samples=200,
    gap_max=0.25,         # s: a longer gap in the samples between two headings invalidates the gyro heading
    heading_tol_deg=30.0, # N = 2: |turn - 180| allowed; N > 2: resultant length of the headings <= 0.5
    g_tol=0.6,            # m/s^2: |m - b| must be g within this (else wrong units / gravity removed / wrong scale)
    bias_warn=1.5,        # m/s^2: larger offsets are implausible for a MEMS accelerometer (BMI055 +-0.7)
    orient_tol_deg=5.0,   # gyro vs orientation heading disagreement -> warning
)


def window_stats(t, gyro, acc):
    t, gyro, acc = np.asarray(t, float), np.asarray(gyro, float), np.asarray(acc, float)
    n = len(t)
    k = max(n // 3, 1)
    return dict(n=n, t0=float(t[0]) if n else math.nan, t1=float(t[-1]) if n else math.nan,
                duration=float(t[-1] - t[0]) if n else 0.0,
                acc_mean=acc.mean(0) if n else np.full(3, np.nan), acc_std=acc.std(0) if n else np.full(3, np.nan),
                gyro_mean=gyro.mean(0) if n else np.full(3, np.nan), gyro_std=gyro.std(0) if n else np.full(3, np.nan),
                drift=float(np.linalg.norm(acc[-k:].mean(0) - acc[:k].mean(0))) if n >= 3 else math.nan,
                acc_sigma_mean=acc.std(0) / math.sqrt(max(n, 1)) if n else np.full(3, np.nan))


def check_still(st, limits=None):
    """-> list of reasons why the window is not a still recording (empty = still)."""
    L = dict(DEFAULT_LIMITS, **(limits or {}))
    why = []
    if st['n'] < L['min_samples']:
        why.append(f'only {st["n"]} samples (< {L["min_samples"]})')
        return why
    if np.max(st['acc_std']) > L['acc_std_max']:
        why.append(f'accel std {np.max(st["acc_std"]):.3f} m/s2 > {L["acc_std_max"]} (vibration / touched / driving)')
    if np.max(st['gyro_std']) > L['gyro_std_max']:
        why.append(f'gyro std {np.max(st["gyro_std"]):.4f} rad/s > {L["gyro_std_max"]}')
    if np.linalg.norm(st['gyro_mean']) > L['gyro_mean_max']:
        why.append(f'mean rate {np.linalg.norm(st["gyro_mean"]):.3f} rad/s > {L["gyro_mean_max"]} (still turning?)')
    if st['drift'] > L['drift_max']:
        why.append(f'accel drift {st["drift"]:.3f} m/s2 > {L["drift_max"]} (settling / sliding)')
    return why


def detect_still_windows(t, gyro, acc, min_s=5.0, trim_s=1.0, gyro_thr=0.03, acc_thr=0.15, smooth_s=0.5):
    """still segments in a continuous record (offline files without window marks): smoothed |gyro - median| and
    |acc - smoothed acc| below thresholds for at least min_s; trim_s cut at both ends.  -> [(t0, t1), ...]"""
    t, gyro, acc = np.asarray(t, float), np.asarray(gyro, float), np.asarray(acc, float)
    if len(t) < 10:
        return []
    dt = float(np.median(np.diff(t)))
    k = max(int(round(smooth_s / dt)), 1)
    ker = np.ones(k) / k

    def sm(x):
        return np.convolve(x, ker, mode='same')
    gb = np.median(gyro, 0)
    gn = sm(np.linalg.norm(gyro - gb, axis=1))
    acc_s = np.stack([sm(acc[:, i]) for i in range(3)], 1)
    an = sm(np.linalg.norm(acc - acc_s, axis=1))
    # the turn itself changes the accel direction slowly; catch it with the gradient of the smoothed accel
    ag = np.zeros(len(t))
    ag[k:-k] = np.linalg.norm(acc_s[2 * k:] - acc_s[:-2 * k], axis=1) if len(t) > 2 * k else 0.0
    still = (gn < gyro_thr) & (an < acc_thr) & (ag < acc_thr)
    out = []
    i = 0
    while i < len(t):
        if still[i]:
            j = i
            while j + 1 < len(t) and still[j + 1]:
                j += 1
            a, b = t[i] + trim_s, t[j] - trim_s
            if b - a >= min_s - 2 * trim_s and t[j] - t[i] >= min_s:
                out.append((float(a), float(b)))
            i = j + 1
        else:
            i += 1
    return out


# ------------------------------------------------------------------------------------------------ headings
def gyro_headings(t, gyro, windows, gyro_bias, gap_max=0.25):
    """heading (rad, about sensor z) and off-axis tilt (deg) of each window centre relative to window 0, from the
    bias-corrected gyro integrated through the turns.  Entries are None where the samples have a gap > gap_max."""
    t, gyro = np.asarray(t, float), np.asarray(gyro, float) - np.asarray(gyro_bias, float)
    centres = [0.5 * (a + b) for a, b in windows]
    out = [(0.0, 0.0)]
    R = np.eye(3)
    for k in range(1, len(windows)):
        i0, i1 = np.searchsorted(t, centres[k - 1]), np.searchsorted(t, centres[k])
        seg_t = t[i0:i1 + 1]
        if len(seg_t) < 2 or np.max(np.diff(seg_t)) > gap_max or out[-1] is None:
            out.append(None)
            continue
        for j in range(i0, min(i1, len(t) - 1)):
            R = R @ _exp_so3(gyro[j] * (t[j + 1] - t[j]))
        out.append((heading_of(R), tilt_of(R)))
    return out


def orientation_headings(t, quat, windows):
    """heading of each window relative to window 0 from the message orientation (x y z w), None if not present."""
    t, quat = np.asarray(t, float), np.asarray(quat, float)
    if quat.size == 0 or not np.all(np.isfinite(quat)) or np.any(np.abs(np.linalg.norm(quat, axis=1) - 1) > 0.05):
        return None
    Rs = []
    for a, b in windows:
        q = quat[(t >= a) & (t <= b)]
        if not len(q):
            return None
        q = q * np.sign(q @ q[0])[:, None]          # one hemisphere, then average
        Rs.append(_quat_to_R(q.mean(0)))
    return [heading_of(Rs[0].T @ R) for R in Rs]


# ------------------------------------------------------------------------------------------------ solve
def solve_headings(means, headings, g_local=G_STD):
    """means (N, 3) mean accel per heading, headings (N,) rad relative to heading 0 -> dict.

    Unknowns x = (b_x, b_y, w_x, w_y) with w = g u_xy (gravity's horizontal part in the robot frame at heading 0):
        m_k,xy = b_xy + R2(-psi_k) w        -> 2N equations, linear least squares.
    N = 2 (any turn not near 0): exact.  N >= 3: least squares; the residual then measures what the model does not
    explain (heading error, the spot changed, the chassis sat differently) and the noise averages down.
    """
    m = np.asarray(means, float)
    psi = np.asarray(headings, float)
    N = len(m)
    A = np.zeros((2 * N, 4))
    y = np.zeros(2 * N)
    for k in range(N):
        A[2 * k:2 * k + 2, 0:2] = np.eye(2)
        A[2 * k:2 * k + 2, 2:4] = rot2(-psi[k])
        y[2 * k:2 * k + 2] = m[k, :2]
    x, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ x
    bxy, w = x[:2], x[2:]
    # z from the magnitude
    hz = g_local ** 2 - np.sum((m[:, :2] - bxy) ** 2, axis=1)
    if np.any(hz <= 0):
        raise LevelCalError('|horizontal accel| > g: the sensor z axis is not roughly up (wrong frame / topic?)')
    bz_k = m[:, 2] - np.sqrt(hz)
    b = np.array([bxy[0], bxy[1], bz_k.mean()])
    dof = 2 * N - 4
    cov_unit = np.linalg.inv(A.T @ A)
    return dict(acc_bias=b, w=w, bz_per_heading=bz_k, residual=res.reshape(N, 2),
                residual_rms=float(math.sqrt(np.sum(res ** 2) / dof)) if dof > 0 else 0.0, dof=dof,
                bias_noise_gain=float(math.sqrt(max(cov_unit[0, 0], cov_unit[1, 1]))),   # sigma_b / sigma_mean
                resultant=float(abs(np.mean(np.exp(1j * psi)))))


def attitude(f):
    """roll, pitch (rad) as imu_complementary.py computes them from a specific-force vector."""
    return math.atan2(f[1], f[2]), math.atan2(-f[0], math.hypot(f[1], f[2]))


def calibrate(t, gyro, acc, windows, quat=None, g_local=G_STD, limits=None, assume_headings=None,
              heading_sigma_deg=2.0):
    """full pipeline on one continuous record.  windows: [(t0, t1), ...] still segments, one per heading, in order.
    assume_headings (deg, optional): used only when neither the gyro nor the orientation gives the heading.
    heading_sigma_deg: 1-sigma heading error assumed for the accuracy figure (gyro scale tolerance ~1-2 % of the turn).
    -> result dict (acc_bias, quality ...); raises LevelCalError when the data cannot be trusted."""
    L = dict(DEFAULT_LIMITS, **(limits or {}))
    t, gyro, acc = np.asarray(t, float), np.asarray(gyro, float), np.asarray(acc, float)
    order = np.argsort(t, kind='stable')
    t, gyro, acc = t[order], gyro[order], acc[order]
    if quat is not None:
        quat = np.asarray(quat, float)[order]
    windows = [(float(a), float(b)) for a, b in windows]
    if len(windows) < 2:
        raise LevelCalError(f'{len(windows)} still window(s): need at least 2 headings')
    stats, problems = [], []
    for k, (a, b) in enumerate(windows):
        sel = (t >= a) & (t <= b)
        st = window_stats(t[sel], gyro[sel], acc[sel])
        st['still_problems'] = check_still(st, L)
        stats.append(st)
        if st['still_problems']:
            problems.append(f'heading {k} ({a:.1f}-{b:.1f} s): ' + '; '.join(st['still_problems']))
    if problems:
        raise LevelCalError('robot not still: ' + ' | '.join(problems))
    means = np.array([s['acc_mean'] for s in stats])
    mag = np.linalg.norm(means, axis=1)
    if np.any(np.abs(mag - g_local) > 3.0):
        raise LevelCalError(f'|accel| at rest = {np.round(mag, 3)} m/s2, not ~{g_local:.2f}: the topic carries '
                            'gravity-removed linear acceleration (BNO055 fused /imu/data = LIA register; use '
                            '/imu/data_raw) or a different unit (g instead of m/s2)')
    gyro_bias = np.average([s['gyro_mean'] for s in stats], axis=0, weights=[s['n'] for s in stats])
    gh = gyro_headings(t, gyro, windows, gyro_bias, L['gap_max'])
    oh = orientation_headings(t, quat, windows) if quat is not None else None
    warnings = []
    if all(h is not None for h in gh):
        psi = [h[0] for h in gh]
        src = 'gyro'
    elif oh is not None:
        psi = list(oh)
        src = 'orientation'
        warnings.append('gap in the samples during a turn: heading from the message orientation')
    elif assume_headings is not None:
        psi = [math.radians(v) for v in assume_headings]
        src = 'assumed'
        warnings.append('heading NOT measured (gap in the samples, no orientation): assumed ' +
                        ', '.join(f'{v:g}' for v in assume_headings) + ' deg')
    else:
        raise LevelCalError('heading change not measurable (gap in the gyro samples during the turn and no '
                            'orientation); record again without dropouts or pass the headings explicitly')
    orient_diff = None
    if oh is not None and src == 'gyro':
        orient_diff = [math.degrees(abs(wrap(a - b))) for a, b in zip(psi, oh)]
        if max(orient_diff) > L['orient_tol_deg']:
            warnings.append(f'gyro and orientation headings differ by up to {max(orient_diff):.1f} deg')
    psi = np.array(psi)
    N = len(windows)
    if N == 2:
        turn_err = math.degrees(abs(wrap(psi[1] - math.pi)))
        if turn_err > L['heading_tol_deg']:
            raise LevelCalError(f'second heading turned {math.degrees(wrap(psi[1])):+.1f} deg, not ~180 '
                                f'(tolerance {L["heading_tol_deg"]:.0f} deg): the ground tilt would not cancel')
    rbar = float(abs(np.mean(np.exp(1j * psi))))
    if N > 2 and rbar > 0.5:
        raise LevelCalError(f'headings {np.round(np.degrees(psi), 1)} deg are bunched (resultant {rbar:.2f} > 0.5): '
                            'spread them around the circle (e.g. 0 / 90 / 180 / 270)')
    sol = solve_headings(means, psi, g_local)
    b, w = sol['acc_bias'], sol['w']
    f = means - b
    resid_mag = np.linalg.norm(f, axis=1) - g_local
    if np.any(np.abs(resid_mag) > L['g_tol']):
        warnings.append(f'|accel - offset| - g = {np.round(resid_mag, 3)} m/s2: scale error or wrong g_local')
    if np.linalg.norm(b) > L['bias_warn']:
        warnings.append(f'offset |b| = {np.linalg.norm(b):.3f} m/s2 is implausibly large for a MEMS accelerometer')
    if N > 2 and sol['residual_rms'] > 0.02:
        warnings.append(f'least-squares residual {sol["residual_rms"]:.4f} m/s2 > 0.02: the chassis did not sit the '
                        'same way at every heading (uneven floor / spot moved / heading error)')
    tilt_g = math.degrees(math.asin(min(1.0, float(np.linalg.norm(w)) / g_local)))
    # uncertainty: white noise of the window means through the LS + the heading uncertainty times the tilt
    sig_mean = float(np.sqrt(np.mean([np.max(s['acc_sigma_mean']) ** 2 for s in stats])))
    sig_noise = sol['bias_noise_gain'] * sig_mean
    hs = math.radians(heading_sigma_deg if src != 'assumed' else 5.0)
    sig_head = float(np.linalg.norm(w)) * hs / math.sqrt(2 * N)     # N = 2: |w| eps / 2
    drift = max(s['drift'] for s in stats)
    sig_xy = math.sqrt(sig_noise ** 2 + sig_head ** 2 + (drift / 2) ** 2)
    rp = [attitude(fk) for fk in f]
    return dict(
        acc_bias=b, acc_bias_xy_sigma=sig_xy, g_local=g_local,
        heading_source=src, headings_deg=np.degrees(psi), turn_vs_180_deg=(math.degrees(wrap(psi[1] - math.pi))
                                                                          if N == 2 else None),
        turn_axis_tilt_deg=[h[1] for h in gh] if all(h is not None for h in gh) else None,
        orientation_heading_diff_deg=orient_diff,
        ground_tilt_deg=tilt_g,
        ground_downhill_dir_deg=math.degrees(math.atan2(-w[1], -w[0])),
        chassis_roll_pitch_deg=[[math.degrees(r), math.degrees(p)] for r, p in rp],
        phantom_tilt_uncalibrated_deg=[math.degrees(math.atan2(b[1], g_local)), math.degrees(math.atan2(-b[0], g_local))],
        tilt_accuracy_deg=math.degrees(sig_xy / g_local),
        heading_sensitivity_ms2_per_deg=float(np.linalg.norm(w)) * math.radians(1.0) / 2,
        bz_per_heading=sol['bz_per_heading'], gravity_residual=resid_mag,
        residual_rms=sol['residual_rms'], residual=sol['residual'], dof=sol['dof'], resultant=rbar,
        gyro_bias=gyro_bias,
        windows=[dict(t0=s['t0'], t1=s['t1'], n=s['n'], duration=s['duration'], acc_mean=s['acc_mean'],
                      acc_std=s['acc_std'], gyro_mean=s['gyro_mean'], gyro_std=s['gyro_std'], drift=s['drift'])
                 for s in stats],
        warnings=warnings)
