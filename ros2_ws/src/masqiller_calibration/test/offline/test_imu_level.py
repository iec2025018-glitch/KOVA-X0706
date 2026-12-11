#!/usr/bin/env python3
"""Offline tests of the two/N-heading accelerometer offset calibration (calib_imu_level.py, imu_level.py) and of
calib_merge.py --imu-level, on synthetic data with known truth (no robot, no Gazebo).
  python3 test_imu_level.py      -> one line per test, PASS/FAIL, exit 1 on any failure
The rosbag2 input test runs only when rosbag2_py is importable (source /opt/ros/lyrical/setup.bash)."""
import io
import math
import os
import subprocess
import sys
import tempfile
from contextlib import redirect_stderr, redirect_stdout

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.join(HERE, '..', '..')
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'scripts'))
from masqiller_calibration import imu_level as L  # noqa: E402

G = 9.80665
ok_all = True
counts = [0, 0]


def report(name, ok, msg):
    global ok_all
    ok_all &= bool(ok)
    counts[0 if ok else 1] += 1
    print(f'{"PASS" if ok else "FAIL"} {name}: {msg}')


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def simulate(rng, b, headings_deg, ground=(0.03, -0.04), mount=(0.0, 0.0), still=20.0, settle=3.0, rate=0.5,
             fs=100.0, acc_noise=0.015, gyro_noise=0.003, gyro_bias=(0.004, -0.006, 0.009), with_quat=False,
             disturb=None, gap=None):
    """robot on a plane tilted Rx(ground[0]) Ry(ground[1]), turning about the plane normal through the absolute
    headings (deg), still `still + settle` s at each.  IMU board tilted Rx(mount[0]) Ry(mount[1]) on the chassis.
    disturb(k, tt) -> (dacc (n,3), dgyro (n,3)) adds motion to still segment k.  gap = (k, s): drop s seconds of
    samples in the middle of turn k.  -> t, gyro, acc, quat|None, windows, truth dict"""
    P = Rx(ground[0]) @ Ry(ground[1])
    M = Rx(mount[0]) @ Ry(mount[1])
    dt = 1.0 / fs
    T, Gy, A, Q, W = [], [], [], [], []
    t = 0.0
    psi_abs = [math.radians(h) for h in headings_deg]
    for k, psi in enumerate(psi_abs):
        if k > 0:                                          # turn from psi_abs[k-1] to psi
            d = psi - psi_abs[k - 1]
            n = max(int(abs(d) / rate * fs), 1)
            w = d / (n * dt)
            for i in range(n):
                ang = psi_abs[k - 1] + w * (i + 0.5) * dt
                Rs = P @ Rz(ang) @ M
                if not (gap and gap[0] == k and abs(i - n / 2) * dt < gap[1] / 2):
                    T.append(t); Gy.append(M.T @ np.array([0, 0, w])); A.append(Rs.T @ np.array([0, 0, G]))
                    Q.append(R_to_quat(Rs))
                t += dt
        n = int((still + settle) * fs)
        Rs = P @ Rz(psi) @ M
        tt = t + np.arange(n) * dt
        acc = np.tile(Rs.T @ np.array([0, 0, G]), (n, 1))
        gyr = np.zeros((n, 3))
        if disturb:
            da, dg = disturb(k, tt - tt[0])
            acc, gyr = acc + da, gyr + dg
        T += list(tt); Gy += list(gyr); A += list(acc); Q += [R_to_quat(Rs)] * n
        W.append((tt[0] + settle, tt[-1]))
        t = tt[-1] + dt
    T, Gy, A, Q = np.array(T), np.array(Gy), np.array(A), np.array(Q)
    Gy = Gy + np.asarray(gyro_bias) + rng.normal(0, gyro_noise, Gy.shape)
    A = A + np.asarray(b) + rng.normal(0, acc_noise, A.shape)
    # what the filter needs: the offset that makes atan2 of (m - b_eff) the chassis attitude
    up_chassis0 = (P @ Rz(psi_abs[0])).T @ np.array([0, 0, 1.0])
    b_eff = np.asarray(b) + G * (M.T @ up_chassis0 - up_chassis0) * np.array([1, 1, 0])
    chassis = [L.attitude((P @ Rz(p)).T @ np.array([0, 0, G])) for p in psi_abs]
    return T, Gy, A, (Q if with_quat else None), W, dict(b=np.asarray(b), b_eff=b_eff, chassis=chassis,
                                                         tilt=math.degrees(math.acos(P[2, 2])))


def rand_case(rng):
    b = rng.uniform(-0.7, 0.7, 3)                          # BMI055 +-70 mg
    tilt = math.radians(rng.uniform(0.5, 5.0)); d = rng.uniform(-math.pi, math.pi)
    return b, (tilt * math.cos(d), tilt * math.sin(d))


def expect_reject(name, fn, contains):
    try:
        fn()
    except L.LevelCalError as e:
        report(name, contains in str(e), f'rejected: {str(e)[:110]}')
        return
    report(name, False, 'NOT rejected')


# ------------------------------------------------------------------------------------------------ tests
def t_two_headings():
    rng = np.random.default_rng(11)
    exy, ez, naive, acc_ = [], [], [], []
    for _ in range(25):
        b, ground = rand_case(rng)
        turn = 180 + rng.uniform(-15, 15)
        t, g, a, _q, W, tr = simulate(rng, b, [0, turn], ground=ground)
        r = L.calibrate(t, g, a, W)
        exy.append(np.abs(r['acc_bias'][:2] - b[:2]).max()); ez.append(abs(r['acc_bias'][2] - b[2]))
        acc_.append(r['acc_bias_xy_sigma'])
        means = [a[(t >= p) & (t <= q)].mean(0) for p, q in W]
        naive.append(np.abs((means[0][:2] + means[1][:2]) / 2 - b[:2]).max())
    report('2 headings (25 cases: b +-0.7 m/s2, ground 0.5-5 deg, turn 165-195 deg, noise 0.015)',
           max(exy) < 0.004 and max(ez) < 0.006,
           f'max |b_xy err| {max(exy) * 1000:.2f} mm/s2 (= {math.degrees(max(exy) / G):.3f} deg), max |b_z err| '
           f'{max(ez) * 1000:.2f} mm/s2; naive (m0+m1)/2 without the measured turn: {max(naive) * 1000:.1f} mm/s2; '
           f'reported sigma {np.mean(acc_) * 1000:.2f} mm/s2')
    return max(exy), max(naive)


def t_four_headings():
    rng = np.random.default_rng(12)
    exy, res = [], []
    for _ in range(15):
        b, ground = rand_case(rng)
        hs = np.cumsum([0] + list(90 + rng.uniform(-10, 10, 3)))
        t, g, a, _q, W, _tr = simulate(rng, b, hs, ground=ground, still=15)
        r = L.calibrate(t, g, a, W)
        exy.append(np.abs(r['acc_bias'][:2] - b[:2]).max()); res.append(r['residual_rms'])
    report('4 headings least squares (15 cases)', max(exy) < 0.004 and max(res) < 0.005,
           f'max |b_xy err| {max(exy) * 1000:.2f} mm/s2, residual rms max {max(res) * 1000:.2f} mm/s2')


def t_ground_and_attitude():
    rng = np.random.default_rng(13)
    b = np.array([-0.502, -0.847, -0.041])               # the loc dev2 draw quoted in imu_complementary.py
    t, g, a, _q, W, tr = simulate(rng, b, [0, 180], ground=(math.radians(2.0), math.radians(-3.0)))
    r = L.calibrate(t, g, a, W)
    err_rp = max(abs(math.degrees(c) - e) for cr, er in zip(tr['chassis'], r['chassis_roll_pitch_deg'])
                 for c, e in zip(cr, er))
    ph = r['phantom_tilt_uncalibrated_deg']
    report('ground tilt + attitude', abs(r['ground_tilt_deg'] - tr['tilt']) < 0.05 and err_rp < 0.05
           and abs(ph[0] - (-4.94)) < 0.1 and abs(ph[1] - 2.93) < 0.1,
           f'ground tilt {r["ground_tilt_deg"]:.3f} vs {tr["tilt"]:.3f} deg; chassis roll/pitch after cal err '
           f'{err_rp:.4f} deg; uncalibrated phantom roll/pitch {ph[0]:+.2f}/{ph[1]:+.2f} deg')


def t_mount_tilt():
    rng = np.random.default_rng(14)
    b = np.array([0.2, -0.3, 0.1])
    mount = (math.radians(1.0), math.radians(-0.7))
    t, g, a, _q, W, tr = simulate(rng, b, [0, 178], ground=(0.04, 0.02), mount=mount)
    r = L.calibrate(t, g, a, W)
    e_eff = np.abs(r['acc_bias'][:2] - tr['b_eff'][:2]).max()
    err_rp = max(abs(math.degrees(c) - e) for cr, er in zip(tr['chassis'], r['chassis_roll_pitch_deg'])
                 for c, e in zip(cr, er))
    report('board tilt 1.2 deg absorbed', e_eff < 0.004 and err_rp < 0.03,
           f'b_xy = chip offset + g*board tilt within {e_eff * 1000:.2f} mm/s2; filter attitude = chassis attitude '
           f'within {err_rp:.4f} deg')


def t_rejections():
    rng = np.random.default_rng(15)
    b, ground = rand_case(rng)
    t, g, a, _q, W, _ = simulate(rng, b, [0, 90], ground=ground)
    expect_reject('reject: turned 90 deg instead of 180', lambda: L.calibrate(t, g, a, W), 'not ~180')
    t, g, a, _q, W, _ = simulate(rng, b, [0, 0], ground=ground)
    expect_reject('reject: not turned at all', lambda: L.calibrate(t, g, a, W), 'not ~180')

    def sway(k, tt):                                       # someone leaning on it / motors buzzing at heading 1
        if k != 1:
            return 0.0, 0.0
        da = np.zeros((len(tt), 3)); da[:, 0] = 0.25 * np.sin(2 * math.pi * 1.5 * tt)
        dg = np.zeros((len(tt), 3)); dg[:, 1] = 0.03 * np.sin(2 * math.pi * 1.5 * tt)
        return da, dg
    t, g, a, _q, W, _ = simulate(rng, b, [0, 180], ground=ground, disturb=sway)
    expect_reject('reject: robot rocking at heading 1', lambda: L.calibrate(t, g, a, W), 'not still')

    def creep(k, tt):                                      # still turning slowly when the recording starts
        if k != 1:
            return 0.0, 0.0
        dg = np.zeros((len(tt), 3)); dg[:, 2] = 0.08
        return 0.0, dg
    t, g, a, _q, W, _ = simulate(rng, b, [0, 180], ground=ground, disturb=creep)
    expect_reject('reject: still turning (0.08 rad/s)', lambda: L.calibrate(t, g, a, W), 'mean rate')

    def settle(k, tt):                                     # chassis settling on the suspension: slow accel drift
        if k != 0:
            return 0.0, 0.0
        da = np.zeros((len(tt), 3)); da[:, 1] = 0.08 * tt / tt[-1]
        return da, 0.0
    t, g, a, _q, W, _ = simulate(rng, b, [0, 180], ground=ground, disturb=settle)
    expect_reject('reject: accel drifting (settling)', lambda: L.calibrate(t, g, a, W), 'drift')
    t, g, a, _q, W, _ = simulate(rng, b, [0, 180], ground=ground)
    a_lia = a - (a - np.asarray(b)).mean(0)                # BNO055 fused /imu/data: gravity removed
    expect_reject('reject: gravity-removed topic (BNO055 LIA)', lambda: L.calibrate(t, g, a_lia, W), 'gravity-removed')
    expect_reject('reject: one window only', lambda: L.calibrate(t, g, a, W[:1]), 'at least 2')
    hs = [0, 20, 45, 60]
    t, g, a, _q, W, _ = simulate(rng, b, hs, ground=ground, still=12)
    expect_reject('reject: 4 headings bunched in 60 deg', lambda: L.calibrate(t, g, a, W), 'bunched')


def t_gap_and_orientation():
    rng = np.random.default_rng(16)
    b, ground = rand_case(rng)
    t, g, a, q, W, _ = simulate(rng, b, [0, 183], ground=ground, with_quat=True)
    r = L.calibrate(t, g, a, W, quat=q)
    report('gyro heading cross-checked with orientation', r['heading_source'] == 'gyro'
           and max(r['orientation_heading_diff_deg']) < 0.5 and abs(L.wrap(math.radians(r['headings_deg'][1] - 183))) < 0.01,
           f'turn {r["headings_deg"][1]:.2f} deg (true 183), gyro vs orientation {max(r["orientation_heading_diff_deg"]):.3f} deg')
    t, g, a, q, W, _ = simulate(rng, b, [0, 183], ground=ground, with_quat=True, gap=(1, 1.0))
    r = L.calibrate(t, g, a, W, quat=q)
    report('1 s dropout in the turn -> heading from orientation', r['heading_source'] == 'orientation'
           and np.abs(r['acc_bias'][:2] - b[:2]).max() < 0.004, f'source {r["heading_source"]}, '
           f'b_xy err {np.abs(r["acc_bias"][:2] - b[:2]).max() * 1000:.2f} mm/s2')
    expect_reject('reject: dropout and no orientation', lambda: L.calibrate(t, g, a, W), 'not measurable')
    r = L.calibrate(t, g, a, W, assume_headings=[0, 180])
    report('dropout + --assume-headings 0,180 -> warning', r['heading_source'] == 'assumed' and r['warnings'],
           f'warnings: {r["warnings"][0][:70]}')


def t_detect():
    rng = np.random.default_rng(17)
    b, ground = rand_case(rng)
    t, g, a, _q, W, _ = simulate(rng, b, [0, 90, 180, 270], ground=ground, still=12)
    D = L.detect_still_windows(t, g, a, min_s=8.0)
    r = L.calibrate(t, g, a, D)
    report('automatic still-window detection', len(D) == 4 and np.abs(r['acc_bias'][:2] - b[:2]).max() < 0.004,
           f'{len(D)} windows, b_xy err {np.abs(r["acc_bias"][:2] - b[:2]).max() * 1000:.2f} mm/s2')


def t_local_g():
    g = L.local_gravity(25.43, 98.0)                       # Prayagraj
    report('local gravity (WGS84)', abs(L.local_gravity(45.0) - 9.80620) < 2e-4 and 9.787 < g < 9.791,
           f'45 deg: {L.local_gravity(45.0):.5f}; 25.43 deg 98 m: {g:.5f} m/s2')


def run_cli(argv):
    import calib_imu_level as C
    out = io.StringIO()
    try:
        with redirect_stdout(out), redirect_stderr(out):
            C.main(argv)
        code = 0
    except SystemExit as e:
        code = e.code
    return code, out.getvalue()


def t_cli(tmp):
    rng = np.random.default_rng(18)
    b, ground = rand_case(rng)
    t, g, a, q, W, _ = simulate(rng, b, [0, 181], ground=ground, with_quat=True)
    npz = os.path.join(tmp, 'rec.npz')
    np.savez(npz, t=t, gyro=g, acc=a, quat=q, windows=np.array(W))
    out1 = os.path.join(tmp, 'imu_level.yaml')
    code, txt = run_cli(['solve', '--file', npz, '--out', out1, '--lat', '25.43', '--alt', '98'])
    y = yaml.safe_load(open(out1)) if code == 0 else {}
    e = np.abs(np.array(y.get('acc_bias', [9, 9, 9]))[:2] - b[:2]).max()
    report('CLI solve --file npz', code == 0 and y.get('tool') == 'imu_level' and e < 0.004
           and 'quality' in y and len(y['windows']) == 2, f'exit {code}, b_xy err {e * 1000:.2f} mm/s2')
    csvp = os.path.join(tmp, 'rec.csv')
    with open(csvp, 'w') as f:
        f.write('t,gx,gy,gz,ax,ay,az\n')
        for row in np.column_stack([t, g, a]):
            f.write(','.join(f'{v:.6f}' for v in row) + '\n')
    out2 = os.path.join(tmp, 'imu_level_csv.yaml')
    code, txt = run_cli(['solve', '--file', csvp, '--out', out2])
    y2 = yaml.safe_load(open(out2)) if code == 0 else {}
    e2 = np.abs(np.array(y2.get('acc_bias', [9, 9, 9]))[:2] - b[:2]).max()
    report('CLI solve --file csv (auto windows)', code == 0 and y2.get('windows_source') == 'detected' and e2 < 0.004,
           f'exit {code}, b_xy err {e2 * 1000:.2f} mm/s2')
    t3, g3, a3, _q, W3, _ = simulate(rng, b, [0, 100], ground=ground)
    np.savez(os.path.join(tmp, 'bad.npz'), t=t3, gyro=g3, acc=a3, windows=np.array(W3))
    code, txt = run_cli(['solve', '--file', os.path.join(tmp, 'bad.npz'), '--out', os.path.join(tmp, 'bad.yaml')])
    report('CLI rejects a 100 deg turn (exit 2, no file)', code == 2 and not os.path.exists(os.path.join(tmp, 'bad.yaml'))
           and 'REJECTED' in txt, f'exit {code}')
    return out1


def t_bag(tmp):
    try:
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import Imu
    except ImportError:
        print('SKIP rosbag2 input: rosbag2_py not importable (source /opt/ros/lyrical/setup.bash)')
        return
    rng = np.random.default_rng(19)
    b, ground = rand_case(rng)
    t, g, a, q, W, _ = simulate(rng, b, [0, 177], ground=ground, with_quat=True)
    uri = os.path.join(tmp, 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    w.create_topic(rosbag2_py.TopicMetadata(id=0, name='/imu/data_raw', type='sensor_msgs/msg/Imu',
                                            serialization_format='cdr'))
    for i in range(len(t)):
        m = Imu()
        m.header.frame_id = 'imu_link'
        m.header.stamp.sec = int(t[i] + 1000); m.header.stamp.nanosec = int(round((t[i] % 1) * 1e9)) % 1000000000
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = g[i]
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a[i]
        m.orientation_covariance[0] = -1.0                 # raw: no orientation
        w.write('/imu/data_raw', serialize_message(m), int((t[i] + 1000) * 1e9))
    del w
    out = os.path.join(tmp, 'imu_level_bag.yaml')
    code, txt = run_cli(['solve', '--bag', uri, '--topic', '/imu/data_raw', '--out', out])
    y = yaml.safe_load(open(out)) if code == 0 else {}
    e = np.abs(np.array(y.get('acc_bias', [9, 9, 9]))[:2] - b[:2]).max()
    report('CLI solve --bag (rosbag2 mcap, auto windows)', code == 0 and y.get('frame') == 'imu_link' and e < 0.004,
           f'exit {code}, frame {y.get("frame")!r}, b_xy err {e * 1000:.2f} mm/s2' + ('' if code == 0 else txt[-300:]))


def t_merge(tmp, level_yaml):
    od = os.path.join(tmp, 'merged')
    env = dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get('PYTHONPATH', ''))
    p = subprocess.run([sys.executable, os.path.join(PKG, 'scripts', 'calib_merge.py'), '--out-dir', od,
                        '--imu-level', level_yaml], capture_output=True, text=True, env=env)
    ok = p.returncode == 0
    params = yaml.safe_load(open(os.path.join(od, 'calibration_params.yaml'))) if ok else {}
    lev = yaml.safe_load(open(level_yaml))
    ab = (params or {}).get('imu_complementary', {}).get('ros__parameters', {}).get('acc_bias')
    report('calib_merge --imu-level -> imu_complementary.acc_bias', ok and ab is not None
           and np.allclose(ab, lev['acc_bias']) and len(ab) == 3 and 'imu_fusion' not in params,
           f'exit {p.returncode}, acc_bias {ab}' + ('' if ok else p.stderr[-300:]))
    # wrong frame is refused
    bad = dict(lev, frame='imu_a_link')
    bp = os.path.join(tmp, 'imu_level_badframe.yaml')
    yaml.safe_dump(bad, open(bp, 'w'))
    p2 = subprocess.run([sys.executable, os.path.join(PKG, 'scripts', 'calib_merge.py'), '--out-dir',
                         os.path.join(tmp, 'merged2'), '--imu-level', bp], capture_output=True, text=True, env=env)
    report('calib_merge refuses an imu-level result from another frame', p2.returncode != 0,
           f'exit {p2.returncode}: {p2.stderr.strip().splitlines()[-1][:100] if p2.stderr.strip() else ""}')


if __name__ == '__main__':
    t_two_headings(); t_four_headings(); t_ground_and_attitude(); t_mount_tilt(); t_rejections()
    t_gap_and_orientation(); t_detect(); t_local_g()
    with tempfile.TemporaryDirectory() as tmp:
        lv = t_cli(tmp); t_bag(tmp); t_merge(tmp, lv)
    print(f'{counts[0]} passed, {counts[1]} failed')
    print('ALL PASS' if ok_all else 'SOME FAILED')
    sys.exit(0 if ok_all else 1)
