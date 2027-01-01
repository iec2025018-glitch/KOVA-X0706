#!/usr/bin/env python3
"""/odom_gt + TF odom->base_footprint from the simulator pose (ground truth), for skill tests that need the height map."""
import math, os
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode, SubscribeOptions
rclpy.init(); n = rclpy.create_node('gt_odom', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Odometry, '/odom_gt', 10); tb = TransformBroadcaster(n); last = [None, None]
def on(msg):
    for p in msg.pose:
        if p.name != 'masqiller': continue
        h = msg.header.stamp; t = h.sec + h.nsec * 1e-9; q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if last[0] == t: return
        o = Odometry(); o.header.stamp = Time(seconds=h.sec, nanoseconds=h.nsec).to_msg(); o.header.frame_id = 'odom'; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = p.position.x, p.position.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if last[1] and 0 < t - last[0] < 0.5:
            dt = t - last[0]; dx, dy = (p.position.x - last[1][0]) / dt, (p.position.y - last[1][1]) / dt
            o.twist.twist.linear.x = math.cos(yaw) * dx + math.sin(yaw) * dy; o.twist.twist.linear.y = -math.sin(yaw) * dx + math.cos(yaw) * dy
            o.twist.twist.angular.z = math.atan2(math.sin(yaw - last[1][2]), math.cos(yaw - last[1][2])) / dt
        last[0], last[1] = t, (p.position.x, p.position.y, yaw)
        f = TransformStamped(); f.header = o.header; f.child_frame_id = 'base_footprint'
        f.transform.translation.x, f.transform.translation.y = p.position.x, p.position.y; f.transform.rotation = o.pose.pose.orientation
        tb.sendTransform(f); pub.publish(o)
g = GzNode(); s = SubscribeOptions(); s.msgs_per_sec = 40
g.subscribe(Pose_V, f'/world/{os.environ["WORLD"]}/dynamic_pose/info', on, s)
rclpy.spin(n)
