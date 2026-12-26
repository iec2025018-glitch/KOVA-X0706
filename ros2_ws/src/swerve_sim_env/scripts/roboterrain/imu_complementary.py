#!/usr/bin/env python3
"""Complementary attitude filter: /imu/data (noisy gyro + accel) -> /imu/data_filtered (estimated orientation).

Why: Gazebo's IMU orientation is ground truth even with sensor_noise on (SDF has no orientation noise), so
anything reading /imu/data orientation (levelling, EKF) sees a perfect attitude the real robot never has.
This node replaces it with what a real 6-axis IMU pipeline produces: roll/pitch from gyro integration
corrected by the gravity direction (trusted only when |accel| is close to g), yaw from integrated gyro z
(it drifts, as on a real 6-axis unit). Works unchanged on the real robot.

Gyro bias: averaged over the first calib_s seconds if the robot is still (as real drivers do at start-up),
then tracked online by an integral term on the gravity error (Mahony-style, gain bias_ki).
Params: alpha_tau (s, accel correction time constant, default 1.0), accel_gate (fraction of g, 0.15),
        calib_s (2.0), bias_ki (0.02), in_topic, out_topic.
Linear-acceleration compensation (accel_comp, default false): the |a| gate cannot see horizontal braking
(0.65 m/s^2 changes |f| by 0.02 m/s^2 = 0.002 g), so with a correctly reading accelerometer every start/stop leans
the estimate by up to ~1.5 deg. With accel_comp the body acceleration from wheel odometry (odom_topic twist:
d/dt low-passed accel_comp_tau + w x v, as slip_odometry.py att_comp) is subtracted before the gravity tilt; the
correction is skipped while that acceleration exceeds accel_comp_max (wheel lock / skid: odometry is wrong).
Only enable it when the accelerometer reads the true acceleration (real robot; sim imu_accel_source:=kinematic):
offline replay (masqiller_tests/imu_check/SWITCH_PLAN.md) kinematic 1.56 -> 0.34 deg max while moving, but
gz (0.4x under-read) 0.79 -> 1.06 deg. The published linear_acceleration is the raw one either way.
Accelerometer offset (acc_bias, m/s^2, imu_link frame, default [] = none): subtracted before the gravity tilt. On
level ground a zero-g offset is indistinguishable from tilt (roll ~ b_y/g, pitch ~ -b_x/g), so without it an
uncalibrated BMI055 (+-70 mg) reads several degrees of phantom tilt: loc dev2 drew (-0.502, -0.847, -0.041) m/s^2
-> roll -4.96 / pitch +2.93 deg measured on flat ground. Real robot: the one-time level / two-heading calibration
value (or the chip's fast offset compensation); sim: spawn_masqiller imu_accel_cal:=true passes the drawn offset.
Real robot source of acc_bias (first that applies, logged at start): (1) the acc_bias parameter when non-zero (launch,
--params-file, e.g. masqiller_bringup bringup.launch.py imu_filter:=true calibration_params:=<file>); (2) the
imu_complementary block of calibration_params_file (parameter, default '' = env MASQILLER_CALIBRATION_PARAMS, which
is ignored with use_sim_time so a sim never picks up a robot file; 'none' = off): calibration_params.yaml from
masqiller_calibration calib_imu_level.py -> calib_merge.py --imu-level; (3) none (zero). With the env var unset and
no calibration_params_file the node behaves exactly as before (sim passes acc_bias explicitly).
"""
import math
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

G = 9.80665
CAL_ENV = 'MASQILLER_CALIBRATION_PARAMS'


def acc_bias_from_params_file(path, names=('imu_complementary',)):
    """acc_bias of the first of `names` (node name, fully qualified or not, or /**) in a ROS params file
    (calib_merge.py calibration_params.yaml) -> (list of 3 floats | None, reason)."""
    import yaml
    try:
        with open(os.path.expanduser(path)) as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as e:
        return None, f'cannot read {path}: {e}'
    keys = []
    for n in names:
        keys += [n, n.lstrip('/'), '/' + n.lstrip('/')]
    for k in keys + ['/**']:
        blk = data.get(k) if isinstance(data, dict) else None
        if isinstance(blk, dict) and isinstance(blk.get('ros__parameters'), dict) and \
                'acc_bias' in blk['ros__parameters']:
            try:
                ab = [float(v) for v in blk['ros__parameters']['acc_bias']]
            except (TypeError, ValueError):
                return None, f'{path}: {k}.acc_bias is not a list of numbers'
            if len(ab) != 3 or not all(math.isfinite(v) for v in ab):
                return None, f'{path}: {k}.acc_bias must be 3 finite numbers'
            return ab, f'{path} [{k}]'
    return None, f'{path} has no imu_complementary acc_bias (calib_merge.py --imu-level)'


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class Comp(Node):
    def __init__(self):
        super().__init__('imu_complementary')
        self.tau = self.declare_parameter('alpha_tau', 1.0).value
        self.gate = self.declare_parameter('accel_gate', 0.15).value
        self.calib = self.declare_parameter('calib_s', 2.0).value
        self.ki = self.declare_parameter('bias_ki', 0.02).value
        tin = self.declare_parameter('in_topic', '/imu/data').value
        tout = self.declare_parameter('out_topic', '/imu/data_filtered').value
        self.comp = bool(self.declare_parameter('accel_comp', False).value)
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self.comp_tau = self.declare_parameter('accel_comp_tau', 0.08).value      # s, as slip_odometry.py
        self.comp_max = self.declare_parameter('accel_comp_max', 1.5).value       # m/s^2
        ab = [float(v) for v in (self.declare_parameter('acc_bias', [0.0, 0.0, 0.0]).value or [])]
        self.ab = ab if len(ab) == 3 else [0.0, 0.0, 0.0]
        self.ab_source = self._load_acc_bias()
        self.a_body = [0.0, 0.0]
        self.t_ab = None
        self.v_prev = None
        self.pub = self.create_publisher(Imu, tout, 20)
        also = str(self.declare_parameter('also_topic', '').value)
        self.pub2 = self.create_publisher(Imu, also, 20) if also else None
        self.create_subscription(Imu, tin, self.on_imu, 50)
        if self.comp:
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.r = self.p = self.y = 0.0
        self.t = None
        self.t0 = None
        self.b = [0.0, 0.0, 0.0]
        self.acc = [0.0, 0.0, 0.0, 0]

    def _load_acc_bias(self):
        """acc_bias parameter (non-zero) > calibration_params_file / env MASQILLER_CALIBRATION_PARAMS > none"""
        log = self.get_logger()
        cal = str(self.declare_parameter('calibration_params_file', '').value or '').strip()
        env = os.environ.get(CAL_ENV, '').strip()
        if not cal and env:
            if self.get_parameter('use_sim_time').value:
                log.info(f'{CAL_ENV}={env} ignored (use_sim_time: the sim passes acc_bias itself)')
            else:
                cal = env
        if cal.lower() == 'none':
            cal = ''
        fmt = '[' + ' '.join(f'{v:+.4f}' for v in self.ab) + '] m/s2'
        if any(self.ab):
            if cal:
                log.info(f'acc_bias {fmt} from the parameter; {cal} not used (the parameter wins)')
            else:
                log.info(f'acc_bias {fmt} from the parameter')
            return 'parameter'
        if cal:
            ab, why = acc_bias_from_params_file(cal, (self.get_fully_qualified_name(), self.get_name()))
            if ab is not None:
                self.ab = ab
                log.info('acc_bias [' + ' '.join(f'{v:+.4f}' for v in ab) + f'] m/s2 from {why}')
                return 'file'
            log.warning(f'acc_bias NOT loaded: {why}; running without accelerometer offset (phantom tilt ~ b/g)')
            return 'none'
        log.info('acc_bias: none (no parameter, no calibration_params_file / ' + CAL_ENV + ')')
        return 'none'

    def on_odom(self, m):
        """body-frame acceleration of base_footprint from the wheel twist (imu_link is mounted rpy 0)"""
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        vx, vy, wz = m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z
        if self.v_prev is not None and t > self.v_prev[2]:
            dt = t - self.v_prev[2]
            ax = (vx - self.v_prev[0]) / dt - wz * vy
            ay = (vy - self.v_prev[1]) / dt + wz * vx
            k = min(1.0, dt / self.comp_tau)
            self.a_body = [self.a_body[0] + k * (ax - self.a_body[0]), self.a_body[1] + k * (ay - self.a_body[1])]
            self.t_ab = t
        self.v_prev = (vx, vy, t)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ax, ay, az = (m.linear_acceleration.x - self.ab[0], m.linear_acceleration.y - self.ab[1],
                      m.linear_acceleration.z - self.ab[2])
        comp_ok = True
        if self.comp and self.t_ab is not None and abs(t - self.t_ab) < 0.1:
            ax, ay = ax - self.a_body[0], ay - self.a_body[1]
            comp_ok = math.hypot(*self.a_body) <= self.comp_max
        ra, pa = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
        if self.t is None:                                   # initialise from gravity
            self.r, self.p, self.t, self.t0 = ra, pa, t, t
        dt = min(max(t - self.t, 0.0), 0.1)
        self.t = t
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        if t - self.t0 < self.calib:                         # start-up bias average while still
            if max(abs(v) for v in w) < 0.1:
                self.acc = [self.acc[0] + w[0], self.acc[1] + w[1], self.acc[2] + w[2], self.acc[3] + 1]
                n = self.acc[3]
                self.b = [self.acc[0] / n, self.acc[1] / n, self.acc[2] / n]
            self.r, self.p = ra, pa
        gx, gy, gz = w[0] - self.b[0], w[1] - self.b[1], w[2] - self.b[2]
        cr, sr = math.cos(self.r), math.sin(self.r)
        cp = math.cos(self.p)
        tp = math.tan(self.p) if abs(cp) > 1e-3 else 0.0
        # body rates -> Euler rates
        self.r += dt * (gx + sr * tp * gy + cr * tp * gz)
        self.p += dt * (cr * gy - sr * gz)
        self.y += dt * ((sr * gy + cr * gz) / cp if abs(cp) > 1e-3 else 0.0)
        if comp_ok and abs(math.sqrt(ax * ax + ay * ay + az * az) - G) < self.gate * G:
            a = dt / (self.tau + dt)
            er, ep = ra - self.r, pa - self.p
            self.r += a * er
            self.p += a * ep
            # integral term: a persistent gravity error means a gyro bias (body x ~ roll, body y ~ pitch)
            self.b[0] -= self.ki * er * dt
            self.b[1] -= self.ki * (cr * ep) * dt
        o = Imu()
        o.header = m.header
        o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w = quat_from_rpy(self.r, self.p, self.y)
        o.orientation_covariance = [3e-4, 0.0, 0.0, 0.0, 3e-4, 0.0, 0.0, 0.0, 1e-1]
        o.angular_velocity = m.angular_velocity
        o.angular_velocity_covariance = m.angular_velocity_covariance
        o.linear_acceleration = m.linear_acceleration
        o.linear_acceleration_covariance = m.linear_acceleration_covariance
        self.pub.publish(o)
        if self.pub2:
            self.pub2.publish(o)


def main():
    rclpy.init()
    rclpy.spin(Comp())


if __name__ == '__main__':
    main()
