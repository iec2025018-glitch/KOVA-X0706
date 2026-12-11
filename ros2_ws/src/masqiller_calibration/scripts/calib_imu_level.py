#!/usr/bin/env python3
"""Accelerometer offset of the attitude IMU (the topic imu_complementary.py reads) by the two-heading method.
Procedure, formula and accuracy: docs/CALIBRATION.md section 1c.  Math: masqiller_calibration/imu_level.py.

  run    --session S [--topic /imu/data] [--headings 2] [--still 20] [--settle 3] [--turn manual|drive|wait:SEC]
         [--lat DEG --alt M | --g G] [--out S/imu_level.yaml]
         records the IMU at rest, asks you to turn the robot ~180 deg (360/N) about the vertical ON THE SAME SPOT,
         records again, solves and writes the result.  The record is continuous, so the turn is measured by the
         integrated gyro (cross-checked with the message orientation when it has one).
  record --session S ...       the recording only (S/level.npz + .json)
  solve  --session S | --file F.npz|F.csv | --bag DIR [--topic T]  [--windows t0:t1,t2:t3] [--assume-headings 0,180]
         offline solve.  npz: arrays t, gyro (n,3), acc (n,3), optional quat (n,4, x y z w) and windows (k,2);
         csv: t,gx,gy,gz,ax,ay,az[,qx,qy,qz,qw] (header optional); bag: rosbag2 directory, sensor_msgs/Imu on --topic.
         Without window marks the still segments are detected automatically.

--turn manual: press Enter when the robot stands still at the new heading; drive: the tool turns the robot in place
with /cmd_vel (swerve_driver must run; --turn-rate rad/s); wait:SEC: wait SEC seconds (a jig, a script).
BNO055 (masqiller_bringup imu_driver:=bno055): its fused /imu/data carries gravity-REMOVED acceleration (LIA register),
so calibrate /imu/data_raw, the topic imu_complementary must read there.  The tool rejects a gravity-free topic.
Output -> calib_merge.py --imu-level <file> -> calibration_params.yaml imu_complementary.acc_bias.
"""
import argparse
import csv
import math
import os
import select
import sys

import numpy as np

from masqiller_calibration import imu_level as L
from masqiller_calibration import results
from masqiller_calibration.rosio import Session, stamp


# ------------------------------------------------------------------------------------------------ live
def conv_full(m):
    q = m.orientation
    has_q = len(m.orientation_covariance) and m.orientation_covariance[0] != -1.0 and \
        abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) < 0.05
    return [stamp(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] + \
        ([q.x, q.y, q.z, q.w] if has_q else [math.nan] * 4)


def rows_to_arrays(rows):
    a = np.array(rows, float).reshape(-1, 11)
    return dict(t=a[:, 0], gyro=a[:, 1:4], acc=a[:, 4:7], quat=a[:, 7:11])


def wait_enter(node, prompt):
    sys.stdout.write(prompt); sys.stdout.flush()
    while node.rclpy.ok():
        node.rclpy.spin_once(node.node, timeout_sec=0.02)
        r, _w, _x = select.select([sys.stdin], [], [], 0.0)
        if r:
            sys.stdin.readline()
            return


def record(a):
    from sensor_msgs.msg import Imu
    from masqiller_calibration.rosio import CalibNode
    node = CalibNode('calib_imu_level', sim_time=a.sim_time or None, imu_topics={'m': a.topic}, scan_topic=None,
                     js_topic=None, extra={'full': (Imu, a.topic, conv_full)})
    if not node.wait_for(['full'], timeout=20.0):
        sys.exit(f'no messages on {a.topic}')
    frame = node.latest['full'].header.frame_id
    buf = node.buf['full']
    node.catch_up()
    buf.clear()
    node.recording = True
    windows = []
    step_deg = 360.0 / a.headings
    for k in range(a.headings):
        if k > 0:
            if a.turn == 'manual':
                wait_enter(node, f'\nTurn the robot {step_deg:.0f} deg (same direction as before) about the vertical, '
                                 'ON THE SAME SPOT (wheels back on the same floor patch), let go, press Enter ')
            elif a.turn == 'drive':
                print(f'turning {step_deg:.0f} deg in place at {a.turn_rate} rad/s', flush=True)
                node.drive(0.0, 0.0, a.turn_rate, math.radians(step_deg) / a.turn_rate, settle=1.0)
            else:
                node.spin_for(float(a.turn.split(':', 1)[1]))
        else:
            print(f'heading 0: keep the robot still, hands off, motors holding. Recording {a.still:.0f} s.', flush=True)
        for attempt in range(a.retries + 1):
            node.spin_for(a.settle)
            i0 = len(buf)
            node.spin_for(a.still)
            i1 = len(buf)
            arr = rows_to_arrays(buf[i0:i1])
            st = L.window_stats(arr['t'], arr['gyro'], arr['acc'])
            why = L.check_still(st)
            print(f'heading {k}: {st["n"]} samples, accel mean {np.round(st["acc_mean"], 4)} m/s2, std '
                  f'{np.round(st["acc_std"], 4)}, gyro std {np.round(st["gyro_std"], 4)} rad/s, drift {st["drift"]:.4f}',
                  flush=True)
            if not why:
                windows.append((float(arr['t'][0]), float(arr['t'][-1])))
                break
            print('  NOT STILL: ' + '; '.join(why) + (' -> recording again' if attempt < a.retries else ''), flush=True)
        else:
            windows.append((float(arr['t'][0]), float(arr['t'][-1])) if st['n'] else (math.nan, math.nan))
    node.recording = False
    arrays = rows_to_arrays(buf)
    arrays['windows'] = np.array(windows, float)
    s = Session(a.session)
    s.save('level', arrays, dict(kind='imu_level', topic=a.topic, frame_id=frame, turn=a.turn, headings=a.headings,
                                 still=a.still))
    node.destroy()
    print('saved', os.path.join(s.path, 'level.npz'), flush=True)
    return arrays, dict(topic=a.topic, frame_id=frame)


# ------------------------------------------------------------------------------------------------ offline input
def load_csv(path):
    rows = []
    with open(path) as f:
        for r in csv.reader(f):
            try:
                rows.append([float(v) for v in r])
            except ValueError:
                continue                                 # header / comment
    a = np.array(rows, float)
    if a.ndim != 2 or a.shape[1] not in (7, 11):
        raise SystemExit(f'{path}: expected 7 or 11 columns (t,gx,gy,gz,ax,ay,az[,qx,qy,qz,qw])')
    out = dict(t=a[:, 0], gyro=a[:, 1:4], acc=a[:, 4:7])
    if a.shape[1] == 11:
        out['quat'] = a[:, 7:11]
    return out


def load_bag(path, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    topics = {m.name: m.type for m in reader.get_all_topics_and_types()}
    if topic not in topics:
        raise SystemExit(f'{path}: no topic {topic} (has {sorted(topics)})')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    rows, frame = [], ''
    while reader.has_next():
        _name, data, _t = reader.read_next()
        m = deserialize_message(data, Imu)
        frame = m.header.frame_id
        rows.append(conv_full(m))
    out = rows_to_arrays(rows)
    out['frame_id'] = frame
    return out


def parse_windows(s):
    return [tuple(float(v) for v in w.split(':')) for w in s.split(',')] if s else None


# ------------------------------------------------------------------------------------------------ solve
def g_local(a):
    if a.g:
        return a.g, f'--g {a.g}'
    if a.lat is not None:
        return L.local_gravity(a.lat, a.alt), f'WGS84 normal gravity at {a.lat:.3f} deg, {a.alt:.0f} m'
    return L.G_STD, 'standard 9.80665 (pass --lat/--alt for local g; only affects the z offset)'


def solve(a, data=None, meta=None):
    meta = dict(meta or {})
    if data is None:
        if a.file:
            if a.file.endswith('.csv'):
                data = load_csv(a.file)
            else:
                data = dict(np.load(a.file, allow_pickle=False))
            meta.setdefault('source', os.path.abspath(a.file))
        elif a.bag:
            data = load_bag(a.bag, a.topic)
            meta.update(source=os.path.abspath(a.bag), topic=a.topic, frame_id=str(data.pop('frame_id')))
        else:
            s = Session(a.session)
            data, m = s.load('level')
            meta.update({k: m[k] for k in ('topic', 'frame_id') if k in m}, source=os.path.join(s.path, 'level.npz'))
    windows = parse_windows(a.windows)
    if windows is None and 'windows' in data and len(data['windows']):
        windows = [tuple(w) for w in np.asarray(data['windows'], float)]
        wsrc = 'recorded'
    elif windows is None:
        windows = L.detect_still_windows(data['t'], data['gyro'], data['acc'], min_s=a.min_still)
        wsrc = 'detected'
        print(f'detected {len(windows)} still segment(s): ' + ', '.join(f'{p:.1f}-{q:.1f}' for p, q in windows))
    else:
        wsrc = '--windows'
    quat = data.get('quat')
    if quat is not None and not np.all(np.isfinite(quat)):
        quat = None
    gl, gsrc = g_local(a)
    assume = [float(v) for v in a.assume_headings.split(',')] if a.assume_headings else None
    try:
        r = L.calibrate(data['t'], data['gyro'], data['acc'], windows, quat=quat, g_local=gl, assume_headings=assume)
    except L.LevelCalError as e:
        print('REJECTED:', e, file=sys.stderr)
        sys.exit(2)
    b = r['acc_bias']
    print(f'\naccelerometer offset b = [{b[0]:+.4f} {b[1]:+.4f} {b[2]:+.4f}] m/s2 '
          f'(xy +-{r["acc_bias_xy_sigma"]:.4f}, tilt accuracy ~{r["tilt_accuracy_deg"]:.3f} deg)')
    print(f'  without it the filter shows roll {r["phantom_tilt_uncalibrated_deg"][0]:+.2f} / pitch '
          f'{r["phantom_tilt_uncalibrated_deg"][1]:+.2f} deg of phantom tilt on level ground')
    print(f'  headings {np.round(r["headings_deg"], 2)} deg from {r["heading_source"]}'
          + (f', turn - 180 = {r["turn_vs_180_deg"]:+.2f} deg' if r['turn_vs_180_deg'] is not None else ''))
    print(f'  ground tilt {r["ground_tilt_deg"]:.2f} deg, downhill towards {r["ground_downhill_dir_deg"]:+.0f} deg '
          '(robot frame at heading 0); chassis roll/pitch per heading after calibration: ' +
          ', '.join(f'({p[0]:+.2f}, {p[1]:+.2f})' for p in r['chassis_roll_pitch_deg']))
    print(f'  noise {np.round([np.max(w["acc_std"]) for w in r["windows"]], 4)} m/s2, residual {r["residual_rms"]:.4f} '
          f'(dof {r["dof"]}), b_z per heading {np.round(r["bz_per_heading"], 4)}')
    for w in r['warnings']:
        print('  WARNING:', w)
    out = dict(tool='imu_level', topic=meta.get('topic', a.topic), frame=meta.get('frame_id', ''),
               acc_bias=b, acc_bias_xy_sigma=r['acc_bias_xy_sigma'], tilt_accuracy_deg=r['tilt_accuracy_deg'],
               phantom_tilt_uncalibrated_roll_pitch_deg=r['phantom_tilt_uncalibrated_deg'],
               g_local=gl, g_source=gsrc,
               heading_source=r['heading_source'], headings_deg=r['headings_deg'], turn_vs_180_deg=r['turn_vs_180_deg'],
               turn_axis_tilt_deg=r['turn_axis_tilt_deg'], orientation_heading_diff_deg=r['orientation_heading_diff_deg'],
               ground_tilt_deg=r['ground_tilt_deg'], ground_downhill_dir_deg=r['ground_downhill_dir_deg'],
               chassis_roll_pitch_deg=r['chassis_roll_pitch_deg'],
               quality=dict(residual_rms_ms2=r['residual_rms'], dof=r['dof'], heading_resultant=r['resultant'],
                            heading_sensitivity_ms2_per_deg=r['heading_sensitivity_ms2_per_deg'],
                            bz_per_heading=r['bz_per_heading'], gravity_residual_ms2=r['gravity_residual'],
                            gyro_bias=r['gyro_bias'], warnings=r['warnings']),
               windows=r['windows'], windows_source=wsrc, source=meta.get('source', ''))
    results.write(a.out, out, 'calib_imu_level.py: accelerometer offset of the attitude IMU (two/N-heading level '
                              'calibration), frame = the IMU message frame. -> calib_merge.py --imu-level')
    print('wrote', a.out)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['run', 'record', 'solve'])
    ap.add_argument('--session', default='')
    ap.add_argument('--out', default=None)
    ap.add_argument('--topic', default='/imu/data', help='IMU topic imu_complementary reads (BNO055: /imu/data_raw)')
    ap.add_argument('--headings', type=int, default=2, help='2 = 0/180; 4 = 0/90/180/270 (least squares + residual)')
    ap.add_argument('--still', type=float, default=20.0, help='s recorded per heading')
    ap.add_argument('--settle', type=float, default=3.0, help='s ignored after each turn')
    ap.add_argument('--retries', type=int, default=2, help='re-record a heading that was not still')
    ap.add_argument('--turn', default='manual', help='manual | drive | wait:SECONDS')
    ap.add_argument('--turn-rate', type=float, default=0.4, help='rad/s for --turn drive')
    ap.add_argument('--file', default='')
    ap.add_argument('--bag', default='')
    ap.add_argument('--windows', default='', help='still windows t0:t1,t2:t3 (message stamps), offline')
    ap.add_argument('--min-still', type=float, default=8.0, help='s, automatic still detection')
    ap.add_argument('--assume-headings', default='', help='deg, only if the turn cannot be measured')
    ap.add_argument('--g', type=float, default=0.0, help='local gravity (m/s2)')
    ap.add_argument('--lat', type=float, default=None, help='latitude (deg) for the local gravity')
    ap.add_argument('--alt', type=float, default=0.0, help='altitude (m) for the local gravity')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args(argv)
    if a.cmd in ('run', 'record') and not a.session:
        ap.error('--session is required')
    if a.cmd == 'solve' and not (a.session or a.file or a.bag):
        ap.error('solve needs --session, --file or --bag')
    if not (a.turn in ('manual', 'drive') or a.turn.startswith('wait:')):
        ap.error('--turn manual | drive | wait:SECONDS')
    if a.headings < 2:
        ap.error('--headings >= 2')
    if a.out is None:
        base = a.session or os.path.dirname(os.path.abspath(a.file or a.bag.rstrip('/')))
        a.out = os.path.join(base, 'imu_level.yaml')
    if a.cmd == 'record':
        record(a)
    elif a.cmd == 'run':
        data, meta = record(a)
        meta['source'] = os.path.join(os.path.abspath(a.session), 'level.npz')
        solve(a, data, meta)
    else:
        solve(a)


if __name__ == '__main__':
    main()
