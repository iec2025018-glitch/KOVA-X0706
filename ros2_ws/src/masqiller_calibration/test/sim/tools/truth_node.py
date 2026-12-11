#!/usr/bin/env python3
"""Sim-only 'tape measure / inclinometer': publishes the true pose of a model (gz /world/<w>/pose/info, read with
python gz.transport directly - the ros_gz_bridge Pose_V conversion drops the names) as geometry_msgs/PoseStamped on
/calib/truth/base_pose (frame 'world', stamped with sim time).  /world/<w>/dynamic_pose/info is subscribed as well.
The model pose is the URDF root (base_footprint, fixed to base_link 0.12 m below it).
  truth_node.py <world> [model=masqiller]"""
import os
import sys
import threading
import time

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
    lock = threading.Lock(); last = {}; seen = set(); state = dict(first=True, published=0, w0=time.time(), warned=False)

    def cb(msg):
        for p in msg.pose:
            if p.name == model:
                with lock:
                    last['p'] = p
                return
        with lock:
            seen.update(p.name for p in msg.pose if p.name)
    gz = GzNode()
    for t in (f'/world/{world}/pose/info', f'/world/{world}/dynamic_pose/info'):
        if not gz.subscribe(Pose_V, t, cb):
            n.get_logger().warning(f'gz subscribe failed: {t}')

    def tick():
        with lock:
            p = last.get('p')
        if p is None:
            if not state['warned'] and time.time() - state['w0'] > 15:
                state['warned'] = True
                n.get_logger().warning(f'no pose of model "{model}" after 15 s; names seen: {sorted(seen)[:20]} '
                                       f'(GZ_PARTITION={os.environ.get("GZ_PARTITION")})')
            return
        m = PoseStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'world'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p.position.x, p.position.y, p.position.z
        o = p.orientation; m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = o.x, o.y, o.z, o.w
        pub.publish(m); state['published'] += 1
        if state['first']:
            state['first'] = False
            n.get_logger().info(f'publishing truth of "{model}": {p.position.x:.3f} {p.position.y:.3f} {p.position.z:.3f}')
    n.create_timer(0.05, tick)
    try:
        rclpy.spin(n)
    except BaseException:
        pass
    print(f'truth_node: published {state["published"]}', flush=True)
    os._exit(0)       # python gz.transport + rclpy can segfault at interpreter exit


if __name__ == '__main__':
    main()
