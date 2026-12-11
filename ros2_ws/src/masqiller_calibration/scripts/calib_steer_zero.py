#!/usr/bin/env python3
"""Steering zero offsets of the 4 NEMA17 steering axes (true module angle = reported joint angle + offset).
Procedure: docs/CALIBRATION.md section 7.

  run   --session S [--speed 0.15] [--rate 0.3]
        drive maneuvers in an open area with walls in lidar range: forward/back, left/right crab, spin +/-, and
        rotations about 4 points 0.45 m beside / ahead of / behind the robot. Records /scan and /joint_states.
  solve --session S [--lidar lidar.yaml]
        body motion of each maneuver from lidar scan matching (constant-twist fit) vs a rolling/no-side-slip model of
        the 4 modules: least squares for the 4 offsets (+ one speed factor per maneuver).
        Driving observes 3 of the 4 offset patterns: common, front-rear and left-right.  The 'toe' pattern
        (FL-FR-RL+RR)/4 is NOT observable from body motion for any rotation centre (the lateral wheel forces it
        causes cancel on the symmetric rectangle), so it comes from the jig (--jig) or --toe-deg, else 0.
  jig   [--module front_left] [--step 0.2]
        manual: hold a straightedge against the wheel, jog the module (+/-) until the wheel is flush, record.
Output steer_zero.yaml -> calib_merge.py -> hardware.yaml steer offsets (per joint) [or swerve_driver steer_offsets].
"""
import argparse
import math
import os
import sys

import numpy as np

from masqiller_calibration import results
from masqiller_calibration.geom import gauss_newton, se2, se2_log, se2_params
from masqiller_calibration.lidar import body_poses_from_lidar, track_poses
from masqiller_calibration.nominal import NAMES, module_xy, sensor_joint
from masqiller_calibration.rosio import JS_NAMES, STEER, WHEEL, WIDTH, Session, js_arrays, scans_to_arrays

R0 = 0.45
# name, (vx, vy, wz), duration [s]; each maneuver is followed by its reverse so the robot stays in place
def maneuvers(v, w):
    m = [('fwd', (v, 0, 0), 6.0), ('back', (-v, 0, 0), 6.0), ('left', (0, v, 0), 6.0), ('right', (0, -v, 0), 6.0),
         ('spin_ccw', (0, 0, 2 * w), 5.0), ('spin_cw', (0, 0, -2 * w), 5.0)]
    for nm, (cx, cy) in (('pl', (0, R0)), ('pr', (0, -R0)), ('pf', (R0, 0)), ('pb', (-R0, 0))):
        # rotation about the body-fixed point c: v0 = -w x c = w (cy, -cx)
        m.append((nm + '_ccw', (w * cy, -w * cx, w), 6.0)); m.append((nm + '_cw', (-w * cy, w * cx, -w), 6.0))
    return m


def run(a):
    from masqiller_calibration.rosio import CalibNode
    s = Session(a.session)
    node = CalibNode('calib_steer_zero', sim_time=a.sim_time or None, imu_topics={}, scan_topic=a.scan_topic)
    node.wait_for(['scan', 'js'])
    node.stop(1.0)
    for name, (vx, vy, wz), dur in maneuvers(a.speed, a.rate):
        # point the modules first (tiny command), then the recorded constant-twist leg
        node.drive(vx * 0.02, vy * 0.02, wz * 0.02, 1.5, settle=0.0)
        for k in node.buf:
            node.buf[k] = []
        node.recording = True
        node.drive(vx, vy, wz, dur, settle=0.0)
        node.recording = False
        rec = {k: list(v) for k, v in node.buf.items()}
        node.stop(1.5)
        arr = scans_to_arrays(rec.get('scan', [])); arr.update(js_arrays(rec.get('js', [])))
        s.save('steer_' + name, arr, dict(cmd=[vx, vy, wz], duration=dur))
        print(f'{name}: {len(rec.get("scan", []))} scans', flush=True)


def model_twist(theta, omega_r, P, delta, w_lat=1.0):
    """body twist from 4 modules (angle theta + delta, wheel surface speed omega_r) by least squares over the
    rolling (longitudinal) and no-side-slip (lateral) constraints."""
    A, b, W = [], [], []
    for th, s, (x, y), d in zip(theta, omega_r, P, delta):
        e = np.array([math.cos(th + d), math.sin(th + d)]); n = np.array([-e[1], e[0]])
        for vec, tgt, wt in ((e, s, 1.0), (n, 0.0, w_lat)):
            A.append([vec[0], vec[1], -vec[0] * y + vec[1] * x]); b.append(tgt); W.append(wt)
    A, b, W = np.array(A), np.array(b), np.sqrt(np.array(W))
    return np.linalg.lstsq(A * W[:, None], b * W, rcond=None)[0]


def leg(arr, lid, skip=1.5, r_nom=0.04):
    """measured body twist over the steady part of one maneuver + the mean module state.
    r_nom: wheel radius for the wheel surface speeds (--wheel-radius; the per-maneuver speed factor absorbs a common
    radius error, but with the solved radius the factors stay ~1 and check the fit)."""
    t = arr['scan_t']
    if len(t) < 6:
        return None
    t0 = t[0] + skip; sel = np.where(t >= t0)[0]
    if len(sel) < 4:
        return None
    R = arr['scan_r'][sel]; ts = t[sel]
    lp, rms = track_poses(R, arr['scan_meta'])
    bp = body_poses_from_lidar(lp, lid['xyz'][:2], lid['rpy'][2])
    ok = np.isfinite(bp).all(1)
    if ok.sum() < 4:
        return None
    i0, i1 = np.where(ok)[0][[0, -1]]
    T = np.linalg.inv(se2(*bp[i0])) @ se2(*bp[i1])
    xi = se2_log(T) / (ts[i1] - ts[i0])
    jt = arr['js_t']; jsel = (jt >= ts[i0]) & (jt <= ts[i1])
    p = np.nanmean(arr['js_p'][jsel], axis=0); v = np.nanmean(arr['js_v'][jsel], axis=0)
    theta = p[[JS_NAMES.index(n) for n in STEER]]
    om = v[[JS_NAMES.index(n) for n in WHEEL]] * r_nom
    width = np.nanmean([p[JS_NAMES.index(WIDTH[0])], p[JS_NAMES.index(WIDTH[1])]])
    return dict(xi=xi, theta=theta, omr=om, P=module_xy(width if np.isfinite(width) else 0.0), dt=ts[i1] - ts[i0],
                icp_rms=float(np.nanmedian(rms)))


def solve(a):
    s = Session(a.session)
    lid = results.read(a.lidar) if a.lidar else dict(xyz=sensor_joint('laser_link_joint')['xyz'], rpy=[0, 0, 0])
    r_w = 0.04
    if a.wheel_radius:
        r_w = float(results.read(a.wheel_radius)['wheel_radius']) if os.path.exists(a.wheel_radius) else float(a.wheel_radius)
    print(f'wheel radius {r_w * 1000:.2f} mm; lidar xy {np.round(np.asarray(lid["xyz"][:2], float), 4)} yaw {math.degrees(lid["rpy"][2]):+.3f} deg', flush=True)
    legs = []
    for n in s.names('steer_'):
        arr, m = s.load(n)
        L = leg(arr, lid, r_nom=r_w)
        if L is None:
            print(f'{n}: not enough data'); continue
        L['name'] = n[len('steer_'):]
        legs.append(L)
        x0 = model_twist(L['theta'], L['omr'], L['P'], np.zeros(4))
        print(f'{L["name"]:10s} meas twist ({L["xi"][0]:+.4f} {L["xi"][1]:+.4f} {L["xi"][2]:+.4f})  '
              f'model@0 ({x0[0]:+.4f} {x0[1]:+.4f} {x0[2]:+.4f})  over {L["dt"]:.1f} s', flush=True)
    M = len(legs); Lc = 0.3
    # offsets as modes (FL FR RL RR). The 'toe' mode (FL - FR - RL + RR) gives lateral wheel forces that cancel for
    # ANY rotation centre (sum of toe_i * speed_i * radial_i = 0 on a symmetric rectangle), so driving cannot see it:
    # it is fixed from the jig (--toe-deg / --jig) or 0.
    B = np.array([[1, 1, 1, 1], [1, 1, -1, -1], [1, -1, 1, -1], [1, -1, -1, 1]], float).T   # columns: common, fr, lr, toe
    toe = 0.0; toe_src = 'assumed 0 (not observable by driving)'
    if a.jig:
        j = results.read(a.jig)['offsets']; v = np.array([j[n] for n in NAMES]); toe = float(v @ B[:, 3] / 4); toe_src = f'jig {a.jig}'
    elif a.toe_deg is not None:
        toe = math.radians(a.toe_deg); toe_src = 'given'

    def delta(x):
        return B[:, :3] @ x[:3] + B[:, 3] * toe

    def resid(x):
        d = delta(x); r = []
        for k, L in enumerate(legs):
            pred = x[3 + k] * model_twist(L['theta'], L['omr'], L['P'], d)
            e = L['xi'] - pred
            r += [e[0], e[1], e[2] * Lc]
        return np.array(r) / 0.002
    x0 = np.concatenate([np.zeros(3), np.ones(M)])
    x, cov, r = gauss_newton(resid, x0)
    d = delta(x)
    cm = cov[:3, :3]; sig = np.sqrt(np.einsum('ij,jk,ik->i', B[:, :3], cm, B[:, :3]))
    md = dict(common=math.degrees(x[0]), front_rear=math.degrees(x[1]), left_right=math.degrees(x[2]), toe=math.degrees(toe))
    msig = dict(zip(['common', 'front_rear', 'left_right'], np.degrees(np.sqrt(np.diag(cm)))))
    out = dict(tool='steer_zero', offsets=dict(zip(NAMES, d)), offsets_deg=dict(zip(NAMES, np.degrees(d))),
               sigma_deg=dict(zip(NAMES, np.degrees(sig))), modes_deg=md, modes_sigma_deg=msig, toe_source=toe_src,
               speed_factors=dict(zip([L['name'] for L in legs], x[3:])),
               residual_rms_mm_s=float(np.sqrt(np.mean(r ** 2)) * 2.0), maneuvers=M,
               convention='true module angle = reported joint angle + offset; hardware.yaml steer offsets[i] = offset; '
                          'modes: common=(FL+FR+RL+RR)/4, front_rear=(FL+FR-RL-RR)/4, left_right=(FL-FR+RL-RR)/4, toe=(FL-FR-RL+RR)/4')
    path = a.out or os.path.join(s.path, 'steer_zero.yaml')
    results.write(path, out, 'calib_steer_zero.py solve')
    print('steering zero offsets [deg]: ' + ', '.join(f'{n} {math.degrees(v):+.3f} (+-{math.degrees(sg):.3f})' for n, v, sg in zip(NAMES, d, sig)))
    print('modes [deg]: ' + ', '.join(f'{k} {v:+.3f}' for k, v in md.items()) + f'; residual {out["residual_rms_mm_s"]:.2f} mm/s -> {path}')


def jig(a):
    from masqiller_calibration.rosio import CalibNode
    from std_msgs.msg import Float64MultiArray
    node = CalibNode('calib_steer_jig', sim_time=a.sim_time or None, imu_topics={}, scan_topic=None)
    pub = node.node.create_publisher(Float64MultiArray, '/steering_controller/commands', 10)
    print('Stop swerve_driver first (it publishes steering commands). Keys: + / - jog by --step deg, ++ / -- by 1 deg,'
          ' Enter = flush with the straightedge, q = quit')
    node.wait_for(['js'])
    ang = [0.0] * 4; res = {}
    for i, n in enumerate(NAMES):
        if a.module and n != a.module:
            continue
        while True:
            pub.publish(Float64MultiArray(data=ang)); node.spin_for(0.3)
            sys.stdout.write(f'{n}: commanded {math.degrees(ang[i]):+.2f} deg > '); sys.stdout.flush()
            k = sys.stdin.readline().strip()
            if k == 'q':
                return
            if k == '':
                res[n] = -ang[i]; break                       # wheel straight at commanded a -> true = a + off = 0
            ang[i] += math.radians({'+': a.step, '-': -a.step, '++': 1.0, '--': -1.0}.get(k, 0.0))
    out = dict(tool='steer_zero', method='jig', offsets=res, offsets_deg={k: math.degrees(v) for k, v in res.items()})
    path = a.out or 'steer_zero_jig.yaml'
    results.write(path, out, 'calib_steer_zero.py jig'); print('wrote', path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['run', 'solve', 'jig'])
    ap.add_argument('--session', default='.')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--rate', type=float, default=0.3)
    ap.add_argument('--lidar', default='')
    ap.add_argument('--wheel-radius', default='', help='wheel_radius.yaml (calib_wheel_radius.py solve) or a value in m')
    ap.add_argument('--jig', default='', help='steer_zero_jig.yaml: its toe mode replaces the unobservable one')
    ap.add_argument('--toe-deg', type=float, default=None)
    ap.add_argument('--module', default='')
    ap.add_argument('--step', type=float, default=0.2)
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    {'run': run, 'solve': solve, 'jig': jig}[a.cmd](a)


if __name__ == '__main__':
    main()
