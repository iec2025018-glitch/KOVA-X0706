#!/usr/bin/env python3
"""policyfix recorder: per /reconfig/status message, the policy inputs (elevation cells cropped around the robot, pose,
measured width/lift, IMU roll/pitch, margin, BT command) + the status, pickled in chunks for offline replay."""
import json, math, os, pickle, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import Float64, String
import tf2_ros
OUT = os.environ.get('PF_REC', '/tmp/pf_rec')
FIELDS = ('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y')


class Rec(Node):
    def __init__(s):
        super().__init__('pf_rec')
        s.cells = None; s.js = {}; s.rp = None; s.mar = None; s.cmd = {}; s.frames = []; s.chunk = 0; s.bt = None
        s.tf = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tf, s)
        s.create_subscription(PointCloud2, '/elevation_map/cells', s.on_cells, 2)
        s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(zip(m.name, m.position)), 20)
        s.create_subscription(Imu, '/imu/data', s.on_imu, 20)
        s.create_subscription(Float64, '/stability/margin_deg', lambda m: setattr(s, 'mar', m.data), 10)
        s.create_subscription(String, '/reconfig/command', lambda m: setattr(s, 'cmd', json.loads(m.data)), 10)
        s.create_subscription(String, '/bt/status', lambda m: setattr(s, 'bt', json.loads(m.data)), 10)
        s.create_subscription(String, '/reconfig/status', s.on_status, 10)

    def on_imu(s, m):
        q = m.orientation
        s.rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    def on_cells(s, m):
        n = m.width * m.height
        if n == 0:
            return
        arr = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(n, m.point_step // 4)
        off = {f.name: f.offset // 4 for f in m.fields}
        s.cells = {k: arr[:, off[k]].copy() for k in FIELDS if k in off}

    def on_status(s, m):
        try:
            t = s.tf.lookup_transform('odom', 'base_footprint', Time())
        except Exception:
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pose = (t.transform.translation.x, t.transform.translation.y, yaw)
        c = None
        if s.cells is not None:
            sel = np.hypot(s.cells['x'] - pose[0], s.cells['y'] - pose[1]) < 4.2
            c = {k: v[sel] for k, v in s.cells.items()}
        s.frames.append(dict(status=json.loads(m.data), pose=pose, js=dict(s.js), rp=s.rp, margin=s.mar, cmd=dict(s.cmd),
                             cells=c, bt=(s.bt or {}).get('branch')))
        if len(s.frames) >= 100:
            s.flush()

    def flush(s):
        if s.frames:
            pickle.dump(s.frames, open(f'{OUT}_{s.chunk:03d}.pkl', 'wb')); s.chunk += 1; s.frames = []


rclpy.init(); n = Rec()
try:
    rclpy.spin(n)
except BaseException:
    pass
n.flush()
