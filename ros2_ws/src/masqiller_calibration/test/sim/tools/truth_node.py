#!/usr/bin/env python3
"""Sim-only 'tape measure / inclinometer': publishes the true pose of a model (gz /world/<w>/pose/info) as
geometry_msgs/PoseStamped on /calib/truth/base_pose (frame 'world', stamped with sim time).
The model pose is the URDF root (base_footprint, fixed to base_link 0.12 m below it).
  truth_node.py <world> [model=masqiller]"""
import sys
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode
from rclpy.node import Node
from rclpy.parameter import Parameter


def main():
    world = sys.argv[1]; model = sys.argv[2] if len(sys.argv) > 2 else 'masqiller'
    rclpy.init()
    n = Node('calib_truth', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(PoseStamped, '/calib/truth/base_pose', 20)
    lock = threading.Lock(); last = {}

    def cb(msg):
        for p in msg.pose:
            if p.name == model:
                with lock:
                    last['p'] = p
    gz = GzNode(); gz.subscribe(Pose_V, f'/world/{world}/pose/info', cb)

    def tick():
        with lock:
            p = last.get('p')
        if p is None:
            return
        m = PoseStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'world'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p.position.x, p.position.y, p.position.z
        o = p.orientation; m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = o.x, o.y, o.z, o.w
        pub.publish(m)
    n.create_timer(0.05, tick)
    try:
        rclpy.spin(n)
    except Exception:
        pass


if __name__ == '__main__':
    main()
