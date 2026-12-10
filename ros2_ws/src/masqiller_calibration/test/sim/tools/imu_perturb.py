#!/usr/bin/env python3
"""Sim-only relay: applies the truth accelerometer scale (truth.yaml relays.acc_scale) to the three BMI088 streams.
  imu_perturb.py <truth.yaml> <in_prefix> <out_prefix>     e.g. /jig/imu /calib_sim/imu  ->  <prefix>/<u>[/data]"""
import sys

import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    truth, inp, outp = sys.argv[1:4]
    sc = yaml.safe_load(open(truth))['relays']['acc_scale']
    rclpy.init()
    n = Node('imu_perturb', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pubs = {}
    for u in 'abc':
        pubs[u] = n.create_publisher(Imu, f'{outp}/{u}/data', qos_profile_sensor_data)

        def cb(m, u=u):
            s = sc[u]
            m.linear_acceleration.x *= s[0]; m.linear_acceleration.y *= s[1]; m.linear_acceleration.z *= s[2]
            pubs[u].publish(m)
        topic = f'{inp}/{u}' if inp.startswith('/jig') else f'{inp}/{u}/data'
        n.create_subscription(Imu, topic, cb, qos_profile_sensor_data)
    try:
        rclpy.spin(n)
    except Exception:
        pass


if __name__ == '__main__':
    main()
