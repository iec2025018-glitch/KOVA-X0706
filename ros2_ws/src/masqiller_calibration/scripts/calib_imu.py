#!/usr/bin/env python3
"""IMU calibration for the 3 x BMI088 plate (units a, b, c).  Procedure: docs/CALIBRATION.md section 1.

  bench-run    --session S [--sequence +z,-z,+x,-x,+y,-y] [--duration 20] [--jig-cmd CMD]
               plate on a cube jig, 6 static positions (plate axis up). Without --jig-cmd it asks you to turn the jig.
  bench-solve  --session S --out imu_bench.yaml        accel bias + scale (+ chip misalignment on the plate), gyro bias
  robot-run    --session S [--incl prompt|topic|level] [--static 15]
               plate on the robot: level static, slow spin, corner-lift tilts (shared with calib_lidar.py tilt)
  robot-solve  --session S [--bench imu_bench.yaml] --out imu.yaml
               mounting rotation of each unit in base_link (Wahba on gravity + slow rotations), gyro bias
Options for the ROS steps: --imu-topics a=/imu/a/data,b=..,c=..  --truth-topic (sim inclinometer stand-in)  --sim-time
Output (imu.yaml) -> calib_merge.py -> URDF imu_{a,b,c}_link_joint rpy, imu_fusion params gyro_bias / acc_bias /
acc_scale / mount_rpy / lever_arms.
"""
import argparse
import math
import os
import shlex
import subprocess
import sys

import numpy as np

from masqiller_calibration import imu as I
from masqiller_calibration import results
from masqiller_calibration.geom import log_so3, rpy_to_R
from masqiller_calibration.nominal import G, IMU_UNITS, imu_mount
from masqiller_calibration.rosio import Session, imu_arrays


def parse_topics(s):
    return dict(kv.split('=') for kv in s.split(',')) if s else None


def make_node(a, scan=False, js=False):
    from masqiller_calibration.rosio import CalibNode
    return CalibNode('calib_imu', sim_time=a.sim_time or None, imu_topics=parse_topics(a.imu_topics),
                     scan_topic='/scan' if scan else None, js_topic='/joint_states' if js else None,
                     truth_topic=a.truth_topic)


def unit_stats(arr, u, trim=0.0):
    g, acc = arr[f'imu_{u}_g'], arr[f'imu_{u}_a']
    k0 = int(trim * len(g))
    g, acc = g[k0:], acc[k0:]
    return dict(acc=acc.mean(0), gyro=g.mean(0), acc_std=acc.std(0), gyro_std=g.std(0), n=len(g))


# ------------------------------------------------------------------------------------------------ bench
def bench_run(a):
    s = Session(a.session); node = make_node(a)
    node.wait_for(['imu_' + u for u in IMU_UNITS])
    for pose in a.sequence.split(','):
        if a.jig_cmd:
            subprocess.run(shlex.split(a.jig_cmd.format(pose=pose)), check=True)
            node.spin_for(a.settle)
        else:
            input(f'Put the IMU plate on the jig with plate {pose} UP, keep it still, press Enter ')
            node.spin_for(1.0)
        rec = node.record(a.duration)
        arr = imu_arrays(rec)
        s.save('bench_' + pose, arr, dict(kind='bench', pose=pose, duration=a.duration))
        st = {u: unit_stats(arr, u) for u in IMU_UNITS}
        print(f'{pose}: ' + '  '.join(f'{u} acc {np.round(st[u]["acc"], 3)} (n {st[u]["n"]})' for u in IMU_UNITS), flush=True)


def bench_solve(a):
    s = Session(a.session)
    poses = {}
    for k in I.AXES:
        arr, _m = s.load('bench_' + k)
        poses[k] = {u: unit_stats(arr, u, trim=0.1) for u in IMU_UNITS}
    res = I.bench_solve(poses)
    out = {}
    for u in IMU_UNITS:
        r = res[u]
        n = poses['+z'][u]['n']
        out[u] = dict(acc_bias=r['acc_bias'], acc_scale=r['acc_scale'], gyro_bias=r['gyro_bias'],
                      chip_misalignment_on_jig_deg=r['mis_deg'], residual_rms_ms2=r['residual_rms'],
                      acc_bias_sigma=float(max(poses[k][u]['acc_std'].max() for k in I.AXES) / math.sqrt(max(n, 1))))
        print(f'unit {u}: acc bias {np.round(r["acc_bias"], 4)} m/s2, scale {np.round(r["acc_scale"], 5)}, '
              f'gyro bias {np.round(np.degrees(r["gyro_bias"]), 4)} deg/s, chip vs jig {r["mis_deg"]:.3f} deg, '
              f'residual {r["residual_rms"]:.4f} m/s2')
    results.write(a.out, dict(tool='imu_bench', units=out, frame='each unit (chip) frame; SI units'),
                  'calib_imu.py bench-solve: accel bias/scale and gyro bias per BMI088 unit (chip frame)')
    print('wrote', a.out)


# ------------------------------------------------------------------------------------------------ robot
def robot_run(a):
    from masqiller_calibration.sequences import run_tilt_sequence
    s = Session(a.session); node = make_node(a, scan=True, js=True)
    run_tilt_sequence(node, s, incl_mode=a.incl, static_s=a.static, spin=not a.no_spin)


def load_robot(s):
    static, motions = [], []
    incl = {}
    for n in s.names('static_'):
        arr, m = s.load(n)
        incl[m['name']] = (m['roll'], m['pitch'])
        static.append(dict(name=m['name'], roll=m['roll'], pitch=m['pitch'],
                           units={u: unit_stats(arr, u, trim=0.1) for u in IMU_UNITS}))
    for n in s.names('motion_'):
        arr, m = s.load(n)
        units = {u: dict(t=arr[f'imu_{u}_t'], gyro=arr[f'imu_{u}_g']) for u in IMU_UNITS}
        if m['kind'] == 'spin':
            r, p = incl.get('level', (0.0, 0.0))
            motions.append(dict(name='spin', body_axis=I.body_gravity(r, p), units=units))
        elif m['kind'] == 'transition' and m['frm'] in incl and m['to'] in incl:
            Ri = rpy_to_R(*incl[m['frm']], 0.0); Rj = rpy_to_R(*incl[m['to']], 0.0)
            motions.append(dict(name=f'{m["frm"]}->{m["to"]}', body_rotvec=log_so3(Ri.T @ Rj), units=units))
    return static, motions


def robot_solve(a):
    s = Session(a.session)
    bench = None
    if a.bench:
        b = results.read(a.bench)['units']
        bench = {u: dict(acc_bias=np.array(b[u]['acc_bias']), acc_scale=np.array(b[u]['acc_scale'])) for u in IMU_UNITS}
    static, motions = load_robot(s)
    res = I.body_solve(static, motions, bench)
    from masqiller_calibration.nominal import T_base
    ref = T_base('imu_link')[:3, 3]       # lever arms are relative to the fusion reference frame (imu_link)
    out = {}
    for u in IMU_UNITS:
        r = res[u]
        out[u] = dict(joint=f'imu_{u}_link_joint', xyz=r['xyz'], rpy=r['rpy'], gyro_bias=r['gyro_bias'],
                      lever_arm=np.asarray(r['xyz']) - ref,
                      misalignment_vs_nominal_deg=r['mis_vs_nominal_deg'],
                      misalignment_vs_nominal_rpy_deg=r['mis_vs_nominal_rpy_deg'],
                      relative_to_unit_a_deg=r['rel_to_a_deg'],
                      observability_singular_values=r['sv'], residual_deg=r['residual_deg'])
        if bench:
            out[u]['acc_bias'] = bench[u]['acc_bias']; out[u]['acc_scale'] = bench[u]['acc_scale']
        print(f'unit {u}: rpy {np.round(np.degrees(r["rpy"]), 3)} deg, vs nominal {r["mis_vs_nominal_deg"]:.3f} deg '
              f'({np.round(r["mis_vs_nominal_rpy_deg"], 3)}), gyro bias {np.round(np.degrees(r["gyro_bias"]), 4)} deg/s, '
              f'singular values {np.round(r["sv"], 2)}')
        print('   residuals [deg]: ' + ', '.join(f'{k} {v:.3f}' for k, v in r['residual_deg'].items()))
    results.write(a.out, dict(tool='imu', units=out, reference_frame='imu_link', poses=[x['name'] for x in static],
                              motions=[m['name'] for m in motions]),
                  'calib_imu.py robot-solve: BMI088 mounting (unit -> base_link) and biases')
    print('wrote', a.out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['bench-run', 'bench-solve', 'robot-run', 'robot-solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--out', default=None)
    ap.add_argument('--sequence', default='+z,-z,+x,-x,+y,-y')
    ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--settle', type=float, default=3.0)
    ap.add_argument('--jig-cmd', default='', help='command run before each bench position, {pose} is replaced (sim)')
    ap.add_argument('--incl', default='prompt', choices=['prompt', 'topic', 'level'])
    ap.add_argument('--static', type=float, default=15.0)
    ap.add_argument('--no-spin', action='store_true')
    ap.add_argument('--bench', default='', help='imu_bench.yaml from bench-solve (accel bias/scale)')
    ap.add_argument('--imu-topics', default='')
    ap.add_argument('--truth-topic', default=None)
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    if a.out is None:
        a.out = os.path.join(a.session, 'imu_bench.yaml' if a.cmd.startswith('bench') else 'imu.yaml')
    {'bench-run': bench_run, 'bench-solve': bench_solve, 'robot-run': robot_run, 'robot-solve': robot_solve}[a.cmd](a)


if __name__ == '__main__':
    main()
