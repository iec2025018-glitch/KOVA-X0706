#!/usr/bin/env python3
"""Allan-deviation calibration of an IMU -> `imu:` block in the sensor_noise.yaml format (A8).

  python3 imu_allan.py data.csv  [--rate 100] [-o imu_cal.yaml] [--plot allan.png]
  python3 imu_allan.py rosbag_dir --topic /imu/data [...]
  python3 imu_allan.py --selftest

Input
  CSV   : header with t,wx,wy,wz,ax,ay,az (rad/s, m/s^2; t in s). Without header the first 7 columns are taken in
          that order. (noise_probe.py writes exactly this.)
  bag   : rosbag2 directory (sqlite3 or mcap), sensor_msgs/msg/Imu on --topic.
  Record >= 2 h with the sensor perfectly still and at constant temperature (CAPTURE_PROCEDURE.md).

Method
  Overlapping Allan deviation on log-spaced cluster times. Fit per axis, by non-negative least squares on the Allan
  variance with relative weights:   sigma^2(T) = N^2 / T + (0.664 B)^2 + K^2 T / 3
    N  white noise density  (angle / velocity random walk)   [unit/sqrt(Hz)]
    B  bias instability coefficient (Allan floor = 0.664 B)  [unit]
    K  rate random walk                                     [unit*sqrt(Hz)] (= unit/s/sqrt(Hz))
  plus slope-line read-outs (N at T = 1 s, floor, K at T = 3 s) as a cross-check, and the floor time T_min.
  Output for gz: bias_correlation_time tau = T_min / 1.89 (Gauss-Markov whose Allan peak sits at the floor),
  see sensor_noise.yaml header. turn_on_bias_sigma cannot be measured from one power-up: the still-mean bias is
  reported as `measured_turn_on_bias` (collect several power-ups and take the spread for turn_on_bias_sigma).
"""
import argparse
import datetime
import itertools
import math
import os
import sys

import numpy as np
import yaml

G = 9.80665
GM_PEAK, ALLAN_FLOOR = 0.6174, 0.664
AXES = ['wx', 'wy', 'wz', 'ax', 'ay', 'az']


# ------------------------------------------------------------------ input
def load_csv(path):
    with open(path) as f:
        first = f.readline()
    has_header = any(c.isalpha() for c in first)
    if has_header:
        cols = [c.strip().lower() for c in first.split(',')]
        a = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
        idx = [cols.index(k) for k in ['t'] + AXES]
        return a[:, idx]
    return np.loadtxt(path, delimiter=',', ndmin=2)[:, :7]


def load_bag(path, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    rows = []
    while r.has_next():
        _, data, t_rec = r.read_next()
        m = deserialize_message(data, Imu)
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec or t_rec * 1e-9
        w, a = m.angular_velocity, m.linear_acceleration
        rows.append((t, w.x, w.y, w.z, a.x, a.y, a.z))
    if not rows:
        raise SystemExit(f'no {topic} messages in {path}')
    return np.array(rows)


# ------------------------------------------------------------------ Allan
def allan(x, fs, points_per_decade=12):
    """Overlapping Allan deviation of rate samples x at fs. Returns T, adev, count."""
    n = len(x)
    theta = np.concatenate([[0.0], np.cumsum(x)]) / fs
    mmax = n // 3
    ms = np.unique(np.logspace(0, math.log10(mmax), int(points_per_decade * math.log10(mmax)) + 1).astype(int))
    T, ad, cnt = [], [], []
    for m in ms:
        tau = m / fs
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        T.append(tau)
        ad.append(math.sqrt(np.sum(d * d) / (2 * tau * tau * len(d))))
        cnt.append(n // m)
    return np.array(T), np.array(ad), np.array(cnt)


def gm_avar(T, tau):
    """Allan variance of a 1st-order Gauss-Markov process with unit stationary sigma and correlation time tau."""
    x = T / tau
    q = 2.0 / tau
    br = np.where(x < 1e-2, x * x / 3 - x ** 3 / 4 + 7 * x ** 4 / 60,
                  1 - (-4 * np.expm1(-x) + np.expm1(-2 * x)) / (2 * np.maximum(x, 1e-300)))
    return q * tau * tau / T * br


def _nnls(A, y):
    best = None
    for k in range(1, A.shape[1] + 1):
        for sub in itertools.combinations(range(A.shape[1]), k):
            c, *_ = np.linalg.lstsq(A[:, sub], y, rcond=None)
            if np.any(c < 0):
                continue
            full = np.zeros(A.shape[1])
            full[list(sub)] = c
            res = float(np.sum((A @ full - y) ** 2))
            if best is None or res < best[0]:
                best = (res, full)
    return best


def fit_allan(T, ad, cnt):
    """Weighted NNLS fits of the Allan variance (relative weights, few-cluster points down-weighted):
      classic  sigma^2 = N^2/T + (0.664 B)^2 + K^2 T/3
      gz       sigma^2 = N^2/T + s^2 GM(T, tau) + K^2 T/3, tau grid-searched -> the gz GaussianNoiseModel parameters."""
    y = ad ** 2
    w = np.sqrt(np.maximum(cnt - 1, 1)) / y
    one = np.ones_like(T)
    c = _nnls(np.stack([1 / T, one, T / 3], 1) * w[:, None], y * w)[1]
    best = None
    for tau in np.logspace(-0.5, math.log10(max(T[-1], 10.0) * 3), 80):
        r = _nnls(np.stack([1 / T, gm_avar(T, tau), T / 3], 1) * w[:, None], y * w)
        if best is None or r[0] < best[0]:
            best = (r[0], r[1], tau)
    _, g, tau = best
    i = int(np.argmin(ad))
    return {'N': math.sqrt(c[0]), 'B': math.sqrt(c[1]) / ALLAN_FLOOR, 'K': math.sqrt(c[2]),
            'N_line_T1': float(np.exp(np.interp(0.0, np.log(T), np.log(ad * np.sqrt(T))))),
            'floor': float(ad[i]), 'B_floor': float(ad[i] / ALLAN_FLOOR), 'T_floor': float(T[i]),
            'floor_at_end': bool(i >= len(ad) - 2),
            'gz_N': math.sqrt(g[0]), 'gz_s': math.sqrt(g[1]), 'gz_tau': float(tau), 'gz_K_extra': math.sqrt(g[2]),
            'gz_tau_at_end': bool(tau > T[-1] / 2)}


def analyse(data, rate=None):
    t = data[:, 0]
    fs = rate or 1.0 / np.median(np.diff(t))
    res = {'rate_hz': float(fs), 'duration_s': float(len(data) / fs), 'samples': int(len(data)), 'axes': {}}
    for i, k in enumerate(AXES):
        x = data[:, i + 1]
        T, ad, cnt = allan(x, fs)
        f = fit_allan(T, ad, cnt)
        f['mean'] = float(np.mean(x))
        f['T'], f['adev'] = T, ad
        res['axes'][k] = f
    return res


# ------------------------------------------------------------------ output
def gm_from(B, tau):
    s = ALLAN_FLOOR * B / GM_PEAK
    return s * math.sqrt(2 / tau)


def block(res, keys, unit_n, unit_b, gravity_axis=None):
    ax = [res['axes'][k] for k in keys]
    N = float(np.mean([a['gz_N'] for a in ax]))
    gs = float(np.sqrt(np.mean([a['gz_s'] ** 2 for a in ax])))
    tau = float(np.exp(np.mean([math.log(a['gz_tau']) for a in ax])))
    B = GM_PEAK * gs / ALLAN_FLOOR                  # so that sensor_noise -> gz recovers stationary sigma gs
    means = []
    for k, a in zip(keys, ax):
        m = a['mean']
        if k == gravity_axis:
            m -= math.copysign(G, m)
        means.append(m)
    warn = ' (tau beyond half the record: record longer)' if any(a['gz_tau_at_end'] for a in ax) else ''
    f4 = lambda v: float(f'{v:.4g}')  # noqa: E731
    return {
        'noise_density': {'value': f4(N), 'unit': unit_n, 'source': 'allan fit (white term)', 'uncalibrated': False},
        'bias_instability': {'value': f4(B), 'unit': unit_b, 'uncalibrated': False,
                             'source': f'GM fit: stationary sigma {gs:.3g} * 0.6174/0.664{warn}'},
        'bias_correlation_time': {'value': f4(tau), 'unit': 's', 'source': f'GM fit{warn}', 'uncalibrated': False},
        'turn_on_bias_sigma': {'value': None, 'unit': unit_b, 'uncalibrated': 'datasheet',
                               'source': 'not measurable from one power-up: keep the datasheet value or use the spread of several power-ups'},
        'measured_turn_on_bias': {'value': [f4(m) for m in means], 'unit': unit_b,
                                  'source': 'still mean x,y,z' + (' (gravity removed on z; level the sensor)' if gravity_axis else '')},
        'classic_fit': {'N': f4(np.mean([a['N'] for a in ax])), 'N_at_T1': f4(np.mean([a['N_line_T1'] for a in ax])),
                        'B_floor': f4(np.mean([a['B_floor'] for a in ax])), 'T_floor': f4(np.median([a['T_floor'] for a in ax])),
                        'K_rate_random_walk': f4(np.mean([a['K'] for a in ax])), 'unit_K': unit_b + '*sqrt(Hz)'},
        'per_axis': {k: {'N': f4(a['gz_N']), 'gm_sigma': f4(a['gz_s']), 'gm_tau': f4(a['gz_tau']),
                         'B_floor': f4(a['B_floor']), 'T_floor': f4(a['T_floor']), 'K': f4(a['K'])} for k, a in zip(keys, ax)},
        'gz_preview': {'stddev': f4(N * math.sqrt(res['rate_hz'])), 'dynamic_bias_stddev': f4(gm_from(B, tau)),
                       'dynamic_bias_correlation_time': f4(tau)},
    }


def to_yaml(res, source, chip):
    return {'imu': {
        'sdf_sensor': 'imu', 'rate_hz': round(res['rate_hz']), 'chip': chip,
        'calibration': {'tool': 'imu_allan.py', 'input': source, 'duration_s': round(res['duration_s'], 1),
                        'date': datetime.date.today().isoformat()},
        'gyro': block(res, ['wx', 'wy', 'wz'], 'rad/s/sqrt(Hz)', 'rad/s'),
        'accel': block(res, ['ax', 'ay', 'az'], 'm/s^2/sqrt(Hz)', 'm/s^2', gravity_axis='az'),
    }}


def plot(res, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.5))
    for ax, keys, title, unit in ((axs[0], AXES[:3], 'gyro', 'rad/s'), (axs[1], AXES[3:], 'accel', 'm/s²')):
        for k in keys:
            a = res['axes'][k]
            ax.loglog(a['T'], a['adev'], label=f"{k}: N={a['N']:.2e} B={a['B_floor']:.2e} K={a['K']:.2e}")
        ax.set_title(f'Allan deviation, {title}')
        ax.set_xlabel('cluster time T [s]')
        ax.set_ylabel(f'σ(T) [{unit}]')
        ax.grid(True, which='both', alpha=0.3)
        ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


# ------------------------------------------------------------------ self-test
def synth(seconds, fs, N, K_gz, tau, bias0, rng):
    """Exactly the gz-sensors GaussianNoiseModel: white sd N sqrt(fs) + GM bias driven by K_gz, tau."""
    n = int(seconds * fs)
    dt = 1 / fs
    sd_w = N * math.sqrt(fs)
    phi = math.exp(-dt / tau)
    sd_d = math.sqrt(-K_gz ** 2 * tau / 2 * math.expm1(-2 * dt / tau))
    # GM via recursive filter, vectorised in blocks
    e = rng.normal(0, sd_d, n)
    b = np.empty(n)
    acc = bias0
    for i0 in range(0, n, 100000):
        seg = e[i0:i0 + 100000]
        k = np.arange(len(seg))
        # b[k] = phi^(k+1) acc + sum_j phi^(k-j) e[j]  (stable for these block lengths: phi^1e5 >= exp(-1e5*dt/tau))
        pw = phi ** k
        b_seg = acc * phi * pw + pw * np.cumsum(seg / pw)
        b[i0:i0 + len(seg)] = b_seg
        acc = b_seg[-1]
    return np.arange(n) * dt, rng.normal(0, sd_w, n) + b


def selftest():
    rng = np.random.default_rng(7)
    here = os.path.dirname(os.path.abspath(__file__))
    cfg_path = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/sensor_noise.yaml')
    cfg = yaml.safe_load(open(cfg_path))['imu']
    fs, secs = 100.0, 3 * 3600.0
    v = lambda d: float(d['value'])  # noqa: E731
    truth = {}
    cols = [None] * 6
    for grp, keys, off in (('gyro', AXES[:3], 0.0), ('accel', AXES[3:], 0.0)):
        c = cfg[grp]
        N, B, tau = v(c['noise_density']), v(c['bias_instability']), v(c['bias_correlation_time'])
        K = gm_from(B, tau)
        truth[grp] = (N, B, tau)
        for k in keys:
            # turn_on_bias_mode 'mean': constant turn-on bias + GM drift starting at 0 (what apply() writes)
            t, x = synth(secs, fs, N, K, tau, 0.0, rng)
            cols[AXES.index(k)] = x + rng.normal(0, v(c['turn_on_bias_sigma'])) + (G if k == 'az' else 0.0)
    data = np.column_stack([t] + cols)
    res = analyse(data, fs)
    out = to_yaml(res, 'synthetic gz-GM model (selftest)', 'synthetic')['imu']
    ok = True
    print(f'selftest: {secs / 3600:.1f} h at {fs:.0f} Hz, gz GaussianNoiseModel with the datasheet values of sensor_noise.yaml')
    for grp in ('gyro', 'accel'):
        N, B, tau = truth[grp]
        gN, gB, gT = (out[grp]['noise_density']['value'], out[grp]['bias_instability']['value'],
                      out[grp]['bias_correlation_time']['value'])
        eN, eB = gN / N - 1, gB / B - 1
        pN, pB, pT = abs(eN) < 0.05, abs(eB) < 0.35, 0.33 < gT / tau < 3
        ok &= pN and pB and pT
        print(f'  {grp:5s} N {N:.3e} -> {gN:.3e} ({eN:+.1%}) {"OK" if pN else "FAIL"} | '
              f'B {B:.3e} -> {gB:.3e} ({eB:+.1%}) {"OK" if pB else "FAIL"} | tau {tau:.0f} -> {gT:.0f} s')
    # pure white + random walk: K recovery
    K = 2e-5
    t, x = synth(2 * 3600, fs, 2e-4, K * 1.0, 1e9, 0.0, rng)     # tau huge -> random walk with intensity K
    T, ad, cnt = allan(x, fs)
    f = fit_allan(T, ad, cnt)
    pK = abs(f['K'] / K - 1) < 0.35
    pN2 = abs(f['N'] / 2e-4 - 1) < 0.05
    ok &= pK and pN2
    print(f'  random walk: K {K:.2e} -> {f["K"]:.2e} {"OK" if pK else "FAIL"}, N 2.00e-04 -> {f["N"]:.2e} {"OK" if pN2 else "FAIL"}')
    plot(res, os.path.join(here, 'results', 'allan_selftest.png'))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('input', nargs='?')
    ap.add_argument('--topic', default='/imu/data')
    ap.add_argument('--rate', type=float, help='sample rate [Hz] (default: from timestamps)')
    ap.add_argument('--chip', default='measured')
    ap.add_argument('--skip', type=float, default=0.0, help='seconds to drop at the start (warm-up)')
    ap.add_argument('-o', '--out', help='write the imu: YAML block here (default: stdout)')
    ap.add_argument('--plot', help='save Allan plot (png)')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.input:
        ap.error('input required')
    data = load_bag(a.input, a.topic) if os.path.isdir(a.input) else load_csv(a.input)
    data = data[data[:, 0] >= data[0, 0] + a.skip]
    res = analyse(data, a.rate)
    y = yaml.safe_dump(to_yaml(res, os.path.abspath(a.input), a.chip), sort_keys=False, width=140)
    if a.out:
        open(a.out, 'w').write(y)
        print('wrote', a.out)
    else:
        print(y)
    if a.plot:
        plot(res, a.plot)
    if res['duration_s'] < 7200:
        print(f"# note: only {res['duration_s'] / 60:.1f} min of data; bias instability / tau need >= 2 h", file=sys.stderr)


if __name__ == '__main__':
    main()
