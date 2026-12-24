#!/usr/bin/env python3
"""Fill the covariances the gz IMU bridge leaves at zero (sensor_noise:=off has no noise model to take them from).

in_topic (bridge output, e.g. /imu/data_gz) -> out_topic (/imu/data), every field copied; a covariance block whose
diagonal is all zero is replaced by the diagonal below. Non-zero blocks (gz noise model present) and -1 markers
(no estimate) are passed through untouched, so orientation_covariance[0] semantics stay as they are.

Defaults: Bosch BMI088 (BST-BMI088-DS001 rev 1.3, Tables 4/5), per-sample white noise at the 100 Hz output rate,
sigma = noise density * sqrt(rate) (the convention masq_sensor_noise.py uses for the gz <noise> stddev):
  gyro  0.014 deg/s/sqrt(Hz) -> 2.443e-4 rad/s/sqrt(Hz) x 10 = 2.44e-3 rad/s  -> 5.97e-6 (rad/s)^2
  accel 160 ug/sqrt(Hz) x/y, 190 z -> 0.0157 / 0.0186 m/s^2         -> 2.46e-4, 2.46e-4, 3.47e-4 (m/s^2)^2
  orientation: left at 0 (gz orientation is ground truth; nothing fuses it)
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class CovFill(Node):
    def __init__(self):
        super().__init__('imu_cov_fill')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.gyro = list(P('gyro_var', [5.97e-6, 5.97e-6, 5.97e-6]))
        self.acc = list(P('accel_var', [2.46e-4, 2.46e-4, 3.47e-4]))
        self.ori = list(P('orientation_var', [0.0, 0.0, 0.0]))
        # RELIABLE publisher (depth 10): accepted by both reliable (motor_model, stability_guard, mission_bt: depth-only
        # subscriptions) and best-effort subscribers. A BEST_EFFORT publisher silently starved the reliable ones (11 Dec).
        self.pub = self.create_publisher(Imu, P('out_topic', '/imu/data'), 10)
        self.create_subscription(Imu, P('in_topic', '/imu/data_gz'), self.on_imu, qos_profile_sensor_data)

    @staticmethod
    def fill(cov, diag):
        if cov[0] < 0 or any(cov[i] != 0.0 for i in (0, 4, 8)) or not any(diag):
            return cov
        c = [0.0] * 9
        c[0], c[4], c[8] = diag
        return c

    def on_imu(self, m):
        m.angular_velocity_covariance = self.fill(m.angular_velocity_covariance, self.gyro)
        m.linear_acceleration_covariance = self.fill(m.linear_acceleration_covariance, self.acc)
        m.orientation_covariance = self.fill(m.orientation_covariance, self.ori)
        self.pub.publish(m)


def main():
    rclpy.init()
    n = CovFill()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGINT shuts the context down while spin()/a timer is mid-call: rclpy then raises RCLError
        # ('context is not valid' / 'publisher's context is invalid') instead of ExternalShutdownException.
        if rclpy.ok():
            raise                      # a real error while running: keep the traceback
    finally:
        try:
            n.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
