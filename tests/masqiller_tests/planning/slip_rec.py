#!/usr/bin/env python3
"""Ground truth for the slip trace (SLIP_LOCALISATION_12DEC.md), started by slip_trace.py. Diagnosis only.

Reads the model pose from gz-transport (/world/<WORLD>/dynamic_pose/info, no bridge) and
  - publishes it as nav_msgs/Odometry /sliptrace/gt (frame 'world', stamp = gz sim time) so the rosbag holds
    ground truth on the same clock as every estimate;
  - writes ['gt', t, x, y, z, roll, pitch, yaw] JSON lines at <= 50 Hz to logs/slipgt_<TAG>.jsonl.
Never used by any estimator.
"""
import json
import math
import os
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = os.environ.get('TAG', 'nav')
WORLD = os.environ.get('WORLD', 'moon')


def main():
    from gz.msgs.pose_v_pb2 import Pose_V
    from gz.transport import Node as GzNode
    rclpy.init()
    n = Node('slip_gt', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(Odometry, '/sliptrace/gt', 50)
    out = open(os.path.join(HERE, 'logs', f'slipgt_{TAG}.jsonl'), 'w')
    lock = threading.Lock()
    state = dict(t_log=-1.0, t_pub=-1.0)

    def cb(m):
        for p in m.pose:
            if p.name != 'masqiller':
                continue
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
            q = p.orientation
            with lock:
                if t - state['t_pub'] >= 0.02:
                    state['t_pub'] = t
                    o = Odometry()
                    o.header.stamp.sec, o.header.stamp.nanosec = m.header.stamp.sec, m.header.stamp.nsec
                    o.header.frame_id, o.child_frame_id = 'world', 'masqiller'
                    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = \
                        p.position.x, p.position.y, p.position.z
                    o.pose.pose.orientation.x, o.pose.pose.orientation.y = q.x, q.y
                    o.pose.pose.orientation.z, o.pose.pose.orientation.w = q.z, q.w
                    pub.publish(o)
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
                    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
                    out.write(json.dumps(['gt', round(t, 4), round(p.position.x, 5), round(p.position.y, 5),
                                          round(p.position.z, 5), round(roll, 5), round(pitch, 5), round(yaw, 5)])
                              + '\n')
            return

    g = GzNode()
    g.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', cb)
    try:
        while rclpy.ok():
            time.sleep(0.5)
            out.flush()
    except KeyboardInterrupt:
        pass
    out.close()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
