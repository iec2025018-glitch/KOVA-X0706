#!/usr/bin/env python3
"""Robustness of the patch-05 config (ekf_offline.proposed) to LO faults, on a recorded run:

  python3 -B robustness.py <TAG>

  gaps     two 10 s LO outages + 30 % random scan loss (LO pose after a gap = recorded one, i.e. re-registered)
  restart  lidar_odometry restarted 40 s into the run, its pose restarting at 0 (init_pose_topic unset)
  seeded   same restart, LO start pose = the EKF pose at its first scan (init_pose_topic, patch 05)
  yawjump  a bad re-registration 40 s in leaves LO's heading 3 deg off for the rest of the run
Every case with patch 03 emulated (boot-rest gyro mean removed).
"""
import math
import sys

import numpy as np

import ekf_offline as E


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], E.wrap(a[2] + b[2])])


def between(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, E.wrap(b[2] - a[2])])


def main():
    tag = sys.argv[1]
    inp0 = E.load_inputs(tag, '--synthetic' in sys.argv)
    gt, pose, wins = E.windows(tag)
    t0 = wins[0][1]
    b03, _ = E.boot_bias(inp0, gt)

    def cfg(mk=E.proposed):
        c = mk(('slip', 'lidar', 'visual') if len(inp0.get('/visual_odom', [])) else ('slip', 'lidar'))
        c['imu']['bias_sub'] = b03
        return c

    base, _ = E.run(inp0, cfg())
    L0 = inp0['/lidar_odom']
    out = {}
    for kind in ('none', 'gaps', 'restart', 'seeded', 'yawjump'):
        L = L0.copy()
        j = int(np.searchsorted(L[:, 0], t0 + 40))
        if kind == 'gaps':
            rng = np.random.default_rng(1)
            keep = ~(((L[:, 0] > t0 + 15) & (L[:, 0] < t0 + 25)) | ((L[:, 0] > t0 + 60) & (L[:, 0] < t0 + 70)))
            L = L[keep & (rng.random(len(L)) > 0.3)]
        elif kind in ('restart', 'seeded'):
            p0 = L[j, 13:16].copy()
            start = np.zeros(3)
            if kind == 'seeded':
                k = min(int(np.searchsorted(base[:, 0], L[j, 0])), len(base) - 1)
                start = base[k, 1:4]
            for i in range(j, len(L)):
                L[i, 13:16] = compose(start, between(p0, L[i, 13:16]))
        elif kind == 'yawjump':
            L[j:, 15] = [E.wrap(a + math.radians(3.0)) for a in L[j:, 15]]
        inp = dict(inp0, **{'/lidar_odom': L})
        for name, mk in (('now+p03', E.current), ('p03+p05', E.proposed)):
            tr, st = E.run(inp, cfg(mk))
            s = E.score(gt, tr, wins)['SEG:main']
            out[(kind, name)] = s
            print(f"{tag} {kind:8s} {name:8s} d10 {s['drift10']:.3f} max {s['drift10_max']:.3f} yaw10 {s['yaw10']:5.2f} "
                  f"yaw_end {s['yaw_end']:6.2f}  rejected {st['rejected']}", flush=True)


if __name__ == '__main__':
    main()
