#!/usr/bin/env python3
"""grassfix test driver: ground-truth odometry (gz dynamic_pose -> TF odom->base_footprint + /odom_gt, as
planning/demo/demo_reconf.py), the drive, a trace and (record mode) sensor snapshots for offline analysis.

  drive.py <out_dir> record [v] [x_stop]   teleop straight along +x at v (m/s) until x_stop, heading hold
  drive.py <out_dir> bt [x_goal] [t_max]   mission_bt (follow backend) to x_goal along y 0; /bt/cmd_vel -> /cmd_vel
Writes <out_dir>/trace.csv (1 row / 0.1 s), events.jsonl, cells_*.npz (1 Hz), frames/*.npz (record: 2 Hz depth,
colour, GT pose, lidar at 1 Hz) and summary.json at the end.
"""
import csv
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.stringmsg_pb2 import StringMsg
from gz.transport import Node as GzNode, SubscribeOptions
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
import tf2_ros
from tf2_ros import TransformBroadcaster

OUT, MODE = sys.argv[1], sys.argv[2]
A = [float(a) for a in sys.argv[3:]]
ROCK = (6.5, 0.0, 0.16)                       # hidden rock centre x, y and half length along x


def cloud_arr(m):
    names = [f.name for f in m.fields]
    off = {f.name: f.offset // 4 for f in m.fields}
    a = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)
    return {k: a[:, off[k]].copy() for k in names}


class Drive(Node):
    def __init__(s):
        super().__init__('grassfix_drive', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        s.flags_seen = {}; s.veg = {}; s.veg_events = []
        os.makedirs(OUT + '/frames', exist_ok=True)
        s.lock = threading.Lock(); s.p = None; s.tp = None; s.t_sent = None; s.prev = None; s.tw = (0.0, 0.0, 0.0)
        s.st = {}; s.ws = None; s.branch = None; s.wheels = ''; s.depth = None; s.color = None; s.K = None
        s.t0 = None; s.done = False; s.minclear = 1e9; s.t_goal = -1e9; s.prog = None; s.maxx = -1e9
        s.pc = s.create_publisher(Twist, '/cmd_vel', 10); s.po = s.create_publisher(Odometry, '/odom_gt', 10)
        s.pg = s.create_publisher(String, '/bt/goal', 5); s.tb = TransformBroadcaster(s)
        s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'st', json.loads(m.data)), 5)
        s.create_subscription(String, '/bt/status', s.on_bt, 10)
        s.create_subscription(String, '/elevation_map/vegetation', s.on_veg, 5)
        s.create_subscription(String, '/terrain/wheel_states', lambda m: setattr(s, 'ws', m.data), 5)
        s.create_subscription(Twist, '/bt/cmd_vel', s.on_cmd, 10)
        s.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: setattr(s, 'cells', m), 2)
        s.cells = None
        s.ev = open(OUT + '/events.jsonl', 'a')
        if MODE == 'record' or os.environ.get('SNAP'):
            s.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(s, 'depth', m), qos_profile_sensor_data)
            s.create_subscription(Image, '/camera/image_raw', lambda m: setattr(s, 'color', m), qos_profile_sensor_data)
            s.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(s, 'K', m), qos_profile_sensor_data)
            s.create_subscription(PointCloud2, '/lidar/points', lambda m: setattr(s, 'lidar', m), qos_profile_sensor_data)
            s.lidar = None
        s.f = open(OUT + '/trace.csv', 'w', newline='')
        s.w = csv.writer(s.f)
        s.w.writerow('t x y yaw z v cmd_v speed_limit branch flags reasons veg_res wheel_load wheels'.split())
        o = SubscribeOptions(); o.msgs_per_sec = 40; s.gz = GzNode()
        s.gz.subscribe(Pose_V, f"/world/{os.environ.get('GF_WORLD', 'grassfix')}/dynamic_pose/info", s.on_pose, o)
        s.gz.subscribe(StringMsg, '/terrain/wheels', lambda m: setattr(s, 'wheels', m.data))
        s.n_frame = 0; s.t_frame = -1e9; s.t_lidar = -1e9; s.t_cells = -1e9; s.cmd_v = 0.0
        s.create_timer(0.02, s.odom); s.create_timer(0.1, s.tick)

    def event(s, k, d=None):
        s.ev.write(json.dumps(dict(t=round(s.now(), 2), k=k, d=d)) + '\n'); s.ev.flush()

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_bt(s, m):
        d = json.loads(m.data)
        b = d.get('branch', s.branch)
        if b != s.branch:
            s.event('branch', dict(branch=b, x=s.p and round(s.p[0], 3)))
        s.branch = b

    def on_veg(s, m):
        s.veg = json.loads(m.data)
        e = s.veg.get('last_event')
        if e and (not s.veg_events or s.veg_events[-1] != e):
            s.veg_events.append(e); s.event('veg_event', e)

    def on_cmd(s, m):
        if MODE == 'bt' and not s.done:
            s.cmd_v = m.linear.x
            s.pc.publish(m)

    def on_pose(s, msg):
        for p in msg.pose:
            if p.name == 'masqiller':
                q, a = p.orientation, p.position
                with s.lock:
                    s.p = (a.x, a.y, a.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                           (q.w, q.x, q.y, q.z))
                    s.tp = (msg.header.stamp.sec, msg.header.stamp.nsec)
                return

    def odom(s):
        with s.lock:
            p, tp = s.p, s.tp
        if p is None or tp == s.t_sent:
            return
        s.t_sent = tp; n = Time(seconds=tp[0], nanoseconds=tp[1]); t = n.nanoseconds * 1e-9; x, y, _, yaw, _ = p
        f = TransformStamped(); f.header.stamp = n.to_msg(); f.header.frame_id = 'odom'; f.child_frame_id = 'base_footprint'
        f.transform.translation.x, f.transform.translation.y = x, y
        f.transform.rotation.z, f.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2); s.tb.sendTransform(f)
        o = Odometry(); o.header = f.header; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y; o.pose.pose.orientation = f.transform.rotation
        if s.prev and t - s.prev[0] > 0.04:
            dt = t - s.prev[0]; dx, dy = (x - s.prev[1]) / dt, (y - s.prev[2]) / dt
            s.tw = (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy,
                    math.atan2(math.sin(yaw - s.prev[3]), math.cos(yaw - s.prev[3])) / dt)
            s.prev = (t, x, y, yaw)
        if not s.prev or t < s.prev[0]:
            s.prev = (t, x, y, yaw); s.tw = (0.0, 0.0, 0.0)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = s.tw
        s.po.publish(o)

    def snapshot(s, t):
        """record mode: depth + colour + GT pose (+ lidar) for offline analysis."""
        if s.depth is None or s.K is None:
            return
        try:
            tc = s.tfb.lookup_transform('base_footprint', s.depth.header.frame_id, Time()).transform
        except Exception:                                    # noqa: BLE001
            return
        d = np.frombuffer(s.depth.data, np.float32).reshape(s.depth.height, -1)[:, :s.depth.width]
        out = dict(t=t, depth=d.astype(np.float32), K=np.array(s.K.k), pose=np.array(s.p[:4]), quat=np.array(s.p[4]),
                   T_bc=np.array([tc.translation.x, tc.translation.y, tc.translation.z,
                                  tc.rotation.x, tc.rotation.y, tc.rotation.z, tc.rotation.w]),
                   stamp=Time.from_msg(s.depth.header.stamp).nanoseconds * 1e-9)
        if s.color is not None:
            c = np.frombuffer(s.color.data, np.uint8).reshape(s.color.height, -1)[:, :s.color.width * 3]
            out['color'] = c.reshape(s.color.height, s.color.width, 3)
        if s.lidar is not None and t - s.t_lidar > 1.0:
            s.t_lidar = t
            try:
                tl = s.tfb.lookup_transform('base_footprint', s.lidar.header.frame_id, Time()).transform
                L = cloud_arr(s.lidar)
                out['lidar'] = np.stack([L['x'], L['y'], L['z']], 1)
                out['T_bl'] = np.array([tl.translation.x, tl.translation.y, tl.translation.z,
                                        tl.rotation.x, tl.rotation.y, tl.rotation.z, tl.rotation.w])
            except Exception:                                # noqa: BLE001
                pass
        np.savez_compressed(f'{OUT}/frames/f{s.n_frame:04d}.npz', **out)
        s.n_frame += 1

    def save_cells(s, t):
        if s.cells is None:
            return
        np.savez_compressed(f'{OUT}/cells_{int(t * 10):06d}.npz', robot=np.array(s.p[:4]), **cloud_arr(s.cells))

    def finish(s, why):
        if s.done:
            return
        s.done = True
        s.pc.publish(Twist())
        x = s.p[0] if s.p else None
        summ = dict(why=why, t=round(s.now() - (s.t0 or 0), 1), x_final=x and round(x, 3), x_max=round(s.maxx, 3),
                    min_clear_to_rock=round(s.minclear, 3), flags=s.st.get('flags'), flags_first_x=s.flags_seen, veg_events=s.veg_events,
                    veg_final={k: s.veg.get(k) for k in ('porous', 'kept_solid', 'cells_ok', 'cells_block', 'crr_tab', 'crr_n', 'prop')}, reasons=s.st.get('reasons'),
                    branch=s.branch, frames=s.n_frame)
        json.dump(summ, open(OUT + '/summary.json', 'w'), indent=1)
        s.event('finish', summ)
        s.get_logger().info(f'FINISH {summ}')

    def tick(s):
        if s.p is None or s.done:
            return
        t = s.now(); x, y, z, yaw, _ = s.p
        if s.t0 is None:
            s.t0 = t; s.prog = (t, x)
        s.maxx = max(s.maxx, x)
        # clearance from the robot's front (half length 0.24 m) to the hidden rock's back face, on the lane
        if abs(y - ROCK[1]) < 0.55:
            s.minclear = min(s.minclear, (ROCK[0] - ROCK[2]) - (x + 0.24))
        if t - s.t_cells > 1.0:
            s.t_cells = t; s.save_cells(t)
        if MODE != 'record' and os.environ.get('SNAP') and t - s.t_frame > 0.5:   # bt mode frames (offline replay)
            s.t_frame = t; s.snapshot(t)
        if MODE == 'record':
            v, xs = (A + [0.15, 5.8][len(A):])[:2]
            if t - s.t_frame > 0.5:
                s.t_frame = t; s.snapshot(t)
            if t - s.t0 < 8.0:                               # let the map fill first
                s.pc.publish(Twist()); s.cmd_v = 0.0
            elif x < xs:
                m = Twist(); m.linear.x = v; m.linear.y = -1.0 * y; m.angular.z = -2.0 * yaw
                s.pc.publish(m); s.cmd_v = v
            else:
                s.finish('x_stop')
            if t - s.t0 > 240:
                s.finish('timeout')
        else:
            xg, tmax = (A + [11.0, 300.0][len(A):])[:2]
            if t - s.t0 < 8.0:
                return
            if x > xg - 0.4:
                s.finish('goal')
            elif t - s.t0 > tmax:
                s.finish('timeout')
            elif s.branch in ('goal', 'failed', None) and t - s.t_goal > 5.0:
                s.t_goal = t
                s.pg.publish(String(data=json.dumps(dict(waypoints=[[xx, 0.0] for xx in np.arange(math.ceil(x * 2) / 2 + 0.5, xg + 0.01, 0.5).tolist()]))))
            if x - s.prog[1] > 0.1:
                s.prog = (t, x)
            elif t - s.prog[0] > 90.0:
                s.finish('no_progress_90s')
        ws = json.loads(s.ws) if s.ws else {}
        loads = [w.get('load') for w in ws.get('wheels', [])]
        st = s.st
        for f_ in st.get('flags', []):
            s.flags_seen.setdefault(f_, round(x, 2))
        s.w.writerow([round(t - s.t0, 2), round(x, 3), round(y, 3), round(math.degrees(yaw), 1), round(z, 3), round(s.tw[0], 3),
                      round(s.cmd_v, 3), st.get('speed_limit'), s.branch, '|'.join(st.get('flags', [])),
                      '|'.join(st.get('reasons', [])), json.dumps(st.get('veg')) if st.get('veg') else '',
                      '|'.join('' if l is None else f'{l:.2f}' for l in loads), s.wheels[:200]])
        s.f.flush()


rclpy.init()
n = Drive()
try:
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=0.1)
    t_end = time.time() + 2
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
except KeyboardInterrupt:
    pass
