#!/usr/bin/env python3
"""Wheel odometry for the masqiller swerve rover (workflow phase 2).

Subscribes : /joint_states (4 wheel velocities, 4 steering angles, width_left_joint)
Publishes  : /odom (nav_msgs/Odometry, frame odom -> base_footprint)
             TF odom -> base_footprint only if publish_tf is true (leave it false once the EKF runs).

Each module i sits at (x_i, y_i) = (sx * half_wheelbase, sy * (half_track_home + width)) and its wheel moves
the ground at v_i = r * omega_i along its steering angle theta_i. A rigid body moving at (vx, vy, wz) gives
module velocity (vx - wz * y_i, vy + wz * x_i), so the 4 modules give 8 linear equations in 3 unknowns,
solved by least squares every joint_states message. The residual of that fit is the wheels disagreeing
with each other (slip, scrub, a module still turning); it inflates the published covariance.

The same node runs on the real robot: it only needs /joint_states from the hardware plugin.

Fault-tolerant mode (opt-in, fault_mode 'aware'; default 'off' runs none of it): a wheel listed as free or locked in
failed_wheels (parameter, runtime-settable) or on fault_topic (/fault/failed_wheels, std_msgs/String
"corner:mode,...") is left out of the least-squares fit (its encoder no longer measures the ground: a dead
free-rolling wheel may stop or slip, a locked one skids); 3 modules = 6 equations for 3 unknowns. A steer_stuck
module keeps its row (its encoder and the measured angle are still right).

Calibration (opt-in, masqiller_calibration): wheel_radii (4 values FL FR RL RR, default [] = wheel_radius) and
steer_offsets (4 values, rad, default [] = none; same convention as swerve_driver.py).
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]   # (x sign, y sign), same as swerve_driver.py


class SwerveOdometry(Node):
    def __init__(self):
        super().__init__('swerve_odometry')
        self.r = self.declare_parameter('wheel_radius', 0.040).value
        radii = list(self.declare_parameter('wheel_radii', rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])
        self.rs = [float(v) for v in radii] if len(radii) == 4 else [self.r] * 4
        offs = list(self.declare_parameter('steer_offsets', rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])
        self.soff = [float(v) for v in offs] if len(offs) == 4 else [0.0] * 4
        self.hx = self.declare_parameter('half_wheelbase', 0.1403).value
        self.hy0 = self.declare_parameter('half_track_home', 0.238).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.publish_tf = self.declare_parameter('publish_tf', False).value
        # 1-sigma velocity noise for a clean fit (m/s, m/s, rad/s): sideways and spin are less certain
        # than forward on a swerve base (scrub while modules realign, track-width uncertainty)
        self.sig = self.declare_parameter('twist_sigma', [0.02, 0.03, 0.05]).value
        self.wheels = [n + '_wheel_joint' for n in NAMES]
        self.steers = [n + '_steer_joint' for n in NAMES]
        self.x = self.y = self.yaw = 0.0
        self.last_t = None
        self.var_xy = 0.0
        self.var_yaw = 0.0
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tfb = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.fault_mode = self.declare_parameter('fault_mode', 'off').value    # off (default) | aware
        self.excluded = set()
        if self.fault_mode == 'aware':
            self.set_failed(self.declare_parameter('failed_wheels', '').value)
            ft = self.declare_parameter('fault_topic', '/fault/failed_wheels').value
            if ft:
                self.create_subscription(String, ft, lambda m: self.set_failed(m.data), 10)
            self.add_on_set_parameters_callback(self.on_params)

    def set_failed(self, spec):
        ex = set()
        for part in [p.strip() for p in (spec or '').split(',') if p.strip()]:
            f = part.split(':')
            if f[0] in NAMES and len(f) >= 2 and f[1] in ('free', 'locked'):
                ex.add(NAMES.index(f[0]))
        if ex != self.excluded:
            self.get_logger().warning('odometry excludes: ' + (', '.join(NAMES[i] for i in sorted(ex)) or 'none'))
        self.excluded = ex

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'failed_wheels':
                self.set_failed(p.value)
        return SetParametersResult(successful=True)

    def body_twist(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in self.wheels + self.steers) or len(m.velocity) < len(m.name):
            return None
        # each side's own arm travel (in sim the two arms are separate joints; on the real robot they are equal)
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        A, b = [], []
        for i, (sx, sy) in enumerate(SIGNS):
            if self.excluded and i in self.excluded and len(self.excluded) < 3:
                continue
            xi, yi = sx * self.hx, sy * (self.hy0 + (wl if sy > 0 else wr))
            th = m.position[idx[self.steers[i]]] + self.soff[i]
            v = m.velocity[idx[self.wheels[i]]] * self.rs[i]
            A += [[1.0, 0.0, -yi], [0.0, 1.0, xi]]
            b += [v * math.cos(th), v * math.sin(th)]
        A, b = np.array(A), np.array(b)
        sol, res, *_ = np.linalg.lstsq(A, b, rcond=None)
        rms = math.sqrt(float(res[0]) / len(b)) if len(res) else 0.0
        return sol, rms

    def on_js(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out = self.body_twist(m)
        if out is None:
            return
        (vx, vy, wz), rms = out
        if self.last_t is None or t <= self.last_t:
            self.last_t = t
            return
        gap = t - self.last_t
        if gap > 0.05:
            self.get_logger().warning(f'joint_states gap {gap:.3f} s (v=({vx:.2f},{vy:.2f},{wz:.2f}))',
                                   throttle_duration_sec=1.0)
        dt = min(gap, 0.2)                      # a stalled stream must not produce a jump
        self.last_t = t
        # midpoint integration in the plane
        ym = self.yaw + 0.5 * wz * dt
        c, s = math.cos(ym), math.sin(ym)
        self.x += (c * vx - s * vy) * dt
        self.y += (s * vx + c * vy) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        # covariance: velocity noise (+ fit residual) integrated into a growing pose uncertainty
        k = 1.0 + (rms / 0.01) ** 2             # 1 cm/s of disagreement doubles the variance
        sv = [k * si ** 2 for si in self.sig]
        self.var_xy += (sv[0] + sv[1]) * 0.5 * dt * dt + 1e-6 * math.hypot(vx, vy) * dt
        self.var_yaw += sv[2] * dt * dt + 1e-5 * abs(wz) * dt

        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        q = Quaternion(z=math.sin(self.yaw / 2), w=math.cos(self.yaw / 2))
        o.pose.pose.orientation = q
        pc = [0.0] * 36
        pc[0] = pc[7] = self.var_xy
        pc[14] = pc[21] = pc[28] = 1e6         # z, roll, pitch: not observed (2D)
        pc[35] = self.var_yaw
        o.pose.covariance = pc
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(vx), float(vy), float(wz)
        tc = [0.0] * 36
        tc[0], tc[7], tc[35] = sv
        tc[14] = tc[21] = tc[28] = 1e6
        o.twist.covariance = tc
        self.pub.publish(o)
        if self.tfb:
            tf = TransformStamped()
            tf.header = o.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation = q
            self.tfb.sendTransform(tf)


def main():
    rclpy.init()
    n = SwerveOdometry()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                          # a real error, not Ctrl+C racing the executor
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
