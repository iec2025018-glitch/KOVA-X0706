#!/usr/bin/env python3
"""Sim-only width-belt plant: the calibration tool commands /calib_sim/width_cmd (Float64, the width the robot is
TOLD); this relay forwards scale * cmd + offset -/+ backlash / 2 (approach from below / above) to /track_width_offset,
which is the width the arms really go to (truth.yaml relays.width_belt).
  belt_plant_sim.py <truth.yaml>"""
import sys

import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64


def main():
    wb = yaml.safe_load(open(sys.argv[1]))['relays']['width_belt']
    rclpy.init()
    n = Node('belt_plant_sim', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(Float64, '/track_width_offset', 10)
    st = {'last': 0.0, 'dir': 1.0}

    def cb(m):
        c = m.data
        if c > st['last'] + 1e-6:
            st['dir'] = 1.0
        elif c < st['last'] - 1e-6:
            st['dir'] = -1.0
        st['last'] = c
        out = wb['scale'] * c + wb['offset'] - st['dir'] * wb['backlash'] / 2
        pub.publish(Float64(data=float(out)))
        n.get_logger().info(f'width cmd {c:+.4f} -> true {out:+.4f}')
    n.create_subscription(Float64, '/calib_sim/width_cmd', cb, 10)
    try:
        rclpy.spin(n)
    except Exception:
        pass


if __name__ == '__main__':
    main()
