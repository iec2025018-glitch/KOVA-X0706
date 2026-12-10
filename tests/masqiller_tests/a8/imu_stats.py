#!/usr/bin/env python3
"""A8: summary of an IMU CSV from noise_probe.py vs sensor_noise.yaml.
python3 imu_stats.py results/imu_<TAG>.csv [level_scale=1]
Per axis: mean (bias; gravity removed on az), white sigma (sd of first differences / sqrt 2: robust to bias drift),
plain sd, and the linear bias trend over the record (shows whether the gz turn-on bias decays with tau)."""
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/launch'))
import masq_sensor_noise as M  # noqa: E402

a = np.loadtxt(sys.argv[1], delimiter=',', skiprows=1)
scale = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
cfg = yaml.safe_load(open(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/sensor_noise.yaml')))['imu']
t = a[:, 0] - a[0, 0]
fs = 1 / np.median(np.diff(a[:, 0]))
g = M.imu_axis_params(cfg['gyro'], cfg['rate_hz'], scale)
c = M.imu_axis_params(cfg['accel'], cfg['rate_hz'], scale)
print(f'{len(a)} samples, {t[-1]:.1f} s, {fs:.1f} Hz')
print(f"config: gyro sd {g['stddev']:.3e} bias_sd {g['bias_stddev']:.3e} | accel sd {c['stddev']:.3e} bias_sd {c['bias_stddev']:.3e}")
for i, k in enumerate(['wx', 'wy', 'wz', 'ax', 'ay', 'az']):
    x = a[:, i + 1]
    m = x.mean() - (9.8 if k == "az" and x.mean() > 5 else 0.0)  # sdformat default gravity 9.8
    sdd = np.std(np.diff(x)) / math.sqrt(2)
    p = np.polyfit(t, x, 1)
    cf = g if k[0] == 'w' else c
    print(f'{k}: mean {m:+.4e}  ({m / cf["bias_stddev"]:+.2f} bias_sd)  sd {np.std(x):.4e}  white sd {sdd:.4e} '
          f'({sdd / cf["stddev"]:.3f} x cfg)  trend {p[0] * 60:+.3e}/min')
