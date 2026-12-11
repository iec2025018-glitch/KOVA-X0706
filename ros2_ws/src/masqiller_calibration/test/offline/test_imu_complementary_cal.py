#!/usr/bin/env python3
"""imu_complementary.py (swerve_sim_env) gets the accelerometer offset from calibration_params.yaml on the real robot
and behaves exactly as before without it.  Needs rclpy (source /opt/ros/lyrical/setup.bash); no Gazebo, no robot.
  python3 test_imu_complementary_cal.py      -> PASS/FAIL lines, exit 1 on any failure
The nodes are created with DDS discovery OFF, a private domain and private topic names, and their publisher is
replaced by a list, so nothing reaches a running simulation.
  IMU_COMP=<path of imu_complementary.py>        (default: ~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/)
  IMU_COMP_ORIG=<path of a pre-change copy>      (optional: byte-for-byte comparison of the published messages)"""
import importlib.machinery
import importlib.util
import math
import os
import sys
import tempfile

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'OFF'
os.environ.setdefault('ROS_DOMAIN_ID', '97')
os.environ.pop('MASQILLER_CALIBRATION_PARAMS', None)

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from rclpy.serialization import serialize_message  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

PATH = os.environ.get('IMU_COMP', os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/imu_complementary.py'))
ORIG = os.environ.get('IMU_COMP_ORIG', '')
G = 9.80665
ok_all = True
counts = [0, 0]


def report(name, ok, msg):
    global ok_all
    ok_all &= bool(ok)
    counts[0 if ok else 1] += 1
    print(f'{"PASS" if ok else "FAIL"} {name}: {msg}')


def load(path, name):
    spec = importlib.util.spec_from_loader(name, importlib.machinery.SourceFileLoader(name, path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Cap:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


def run(mod, params=None, env=None, feed=None):
    """create the node with --ros-args params (and env), feed messages, -> (node attrs, published messages)"""
    args = ['--ros-args', '-p', 'in_topic:=/imu_level_test/in', '-p', 'out_topic:=/imu_level_test/out']
    for k, v in (params or {}).items():
        args += ['-p', f'{k}:={v}']
    old = {k: os.environ.get(k) for k in (env or {})}
    os.environ.update(env or {})
    rclpy.init(args=args)
    try:
        n = mod.Comp()
        cap = Cap()
        n.pub = cap
        for m in feed or []:
            n.on_imu(m)
        out = dict(ab=list(n.ab), src=getattr(n, 'ab_source', None)), cap.msgs
        n.destroy_node()
    finally:
        rclpy.shutdown()
        for k, v in old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    return out


def level_ground_msgs(b, n=1500, seed=5):
    """robot standing on level ground, accelerometer offset b, small noise (100 Hz)"""
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        m = Imu()
        t = 100.0 + 0.01 * i
        m.header.stamp.sec = int(t); m.header.stamp.nanosec = int(round((t - int(t)) * 1e9))
        m.header.frame_id = 'imu_link'
        a = np.array([0, 0, G]) + b + rng.normal(0, 0.015, 3)
        w = np.array([0.003, -0.002, 0.004]) + rng.normal(0, 0.002, 3)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in a)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in w)
        out.append(m)
    return out


def rp(m):
    q = m.orientation
    r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    p = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return math.degrees(r), math.degrees(p)


def main():
    mod = load(PATH, 'imu_comp_new')
    b = np.array([-0.502, -0.847, -0.041])
    feed = level_ground_msgs(b)
    with tempfile.TemporaryDirectory() as tmp:
        cal = os.path.join(tmp, 'calibration_params.yaml')
        yaml.safe_dump({'imu_fusion': {'ros__parameters': {'gyro_bias': [0.0] * 9}},
                        'imu_complementary': {'ros__parameters': {'acc_bias': [float(v) for v in b]}}}, open(cal, 'w'))
        nokey = os.path.join(tmp, 'other.yaml')
        yaml.safe_dump({'swerve_driver': {'ros__parameters': {'wheel_radius': 0.04}}}, open(nokey, 'w'))
        star = os.path.join(tmp, 'star.yaml')
        yaml.safe_dump({'/**': {'ros__parameters': {'acc_bias': [0.1, 0.2, 0.3]}}}, open(star, 'w'))

        ab, why = mod.acc_bias_from_params_file(cal)
        ab2, why2 = mod.acc_bias_from_params_file(nokey)
        ab3, _ = mod.acc_bias_from_params_file(star)
        ab4, why4 = mod.acc_bias_from_params_file(os.path.join(tmp, 'missing.yaml'))
        report('file parser', ab is not None and np.allclose(ab, b) and ab2 is None and ab3 == [0.1, 0.2, 0.3]
               and ab4 is None, f'{why} | {why2[-50:]} | {why4[:40]}')

        bias_s = '[' + ','.join(repr(float(v)) for v in b) + ']'
        a_none, m_none = run(mod, feed=feed)
        a_env, m_env = run(mod, env={'MASQILLER_CALIBRATION_PARAMS': cal}, feed=feed)
        a_par, m_par = run(mod, params={'acc_bias': bias_s}, feed=feed)
        a_both, _ = run(mod, params={'acc_bias': '[0.01,0.02,0.03]'}, env={'MASQILLER_CALIBRATION_PARAMS': cal})
        a_sim, _ = run(mod, params={'use_sim_time': 'true'}, env={'MASQILLER_CALIBRATION_PARAMS': cal})
        a_pf, _ = run(mod, params={'use_sim_time': 'true', 'calibration_params_file': cal})
        a_off, _ = run(mod, params={'calibration_params_file': 'none'}, env={'MASQILLER_CALIBRATION_PARAMS': cal})
        a_bad, _ = run(mod, env={'MASQILLER_CALIBRATION_PARAMS': nokey})
        report('no env, no param -> zero offset', a_none['ab'] == [0.0, 0.0, 0.0] and a_none['src'] == 'none', str(a_none))
        report('env MASQILLER_CALIBRATION_PARAMS -> offset from the file', np.allclose(a_env['ab'], b)
               and a_env['src'] == 'file', str(a_env))
        report('explicit non-zero acc_bias parameter wins over the file', a_both['ab'] == [0.01, 0.02, 0.03]
               and a_both['src'] == 'parameter', str(a_both))
        report('env ignored with use_sim_time', a_sim['ab'] == [0.0, 0.0, 0.0], str(a_sim))
        report('calibration_params_file parameter (even with sim time)', np.allclose(a_pf['ab'], b)
               and a_pf['src'] == 'file', str(a_pf))
        report("calibration_params_file:=none disables the env", a_off['ab'] == [0.0, 0.0, 0.0], str(a_off))
        report('file without the block -> warning, zero offset', a_bad['ab'] == [0.0, 0.0, 0.0] and a_bad['src'] == 'none',
               str(a_bad))
        same = len(m_env) == len(m_par) and all(serialize_message(x) == serialize_message(y) for x, y in zip(m_env, m_par))
        report('file value == same value as parameter (published bytes)', same, f'{len(m_env)} messages')
        r0, p0 = rp(m_none[-1]); r1, p1 = rp(m_env[-1])
        report('offset removes the phantom tilt on level ground', abs(r1) < 0.15 and abs(p1) < 0.15
               and abs(r0 + 4.94) < 0.3 and abs(p0 - 2.93) < 0.3,
               f'without: roll {r0:+.2f} pitch {p0:+.2f} deg; with the file: roll {r1:+.3f} pitch {p1:+.3f} deg')
        if ORIG and os.path.exists(ORIG):
            old = load(ORIG, 'imu_comp_orig')
            for label, params in (('no params', {}), ('acc_bias param (sim imu_accel_cal)', {'acc_bias': bias_s}),
                                  ('acc_bias + accel_comp + use_sim_time', {'acc_bias': bias_s, 'accel_comp': 'true',
                                                                            'use_sim_time': 'true'})):
                env = {'MASQILLER_CALIBRATION_PARAMS': cal} if 'sim_time' in label else None
                _, mo = run(old, params=params, feed=feed)
                _, mn = run(mod, params=params, env=env, feed=feed)
                same = len(mo) == len(mn) and all(serialize_message(x) == serialize_message(y) for x, y in zip(mo, mn))
                report(f'byte-identical to the pre-change node: {label}' + (' (env set, sim time)' if env else ''),
                       same, f'{len(mn)} messages')
        else:
            print('SKIP byte comparison with the pre-change node (IMU_COMP_ORIG not set)')
    print(f'{counts[0]} passed, {counts[1]} failed')
    print('ALL PASS' if ok_all else 'SOME FAILED')
    sys.exit(0 if ok_all else 1)


if __name__ == '__main__':
    main()
