#!/usr/bin/env python3
"""Gate trace recorder (12 Dec follow-up): JSON lines to logs/trace_<TAG>.jsonl, started by nav_trace.py.

Records (sim time t; 12 Dec drvA: + 'wheel' = /wheel_controller/commands req, steering commands and measured angles, 2 Hz): ground truth (gz model pose, ~1 Hz wall), EKF pose (2 Hz), /cmd_vel_nav (2 Hz), the global plan
(/plan, <= 1 Hz, every 4th pose), /motor_model/state (2 Hz: cmd, w_meas, tau_load, tau_avail, limited, temp_c,
rollback; req = swerve_driver wheel request, steer = measured steering angles FL FR RL RR) and, from /global_costmap/costmap, the max cost within 0.35 m of every gate goal (GOALS env, map frame from
the start pose X0 Y0 YAW0 env). Diagnosis only: no effect on the run.
"""
import json
import math
import os
import re
import subprocess
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Float64MultiArray, String
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = os.environ.get('TAG', 'nav')
OUT = os.path.join(HERE, 'logs', f'trace_{TAG}.jsonl')
X0, Y0, YAW0 = (float(os.environ.get(k, d)) for k, d in (('TRACE_X0', '-8.5'), ('TRACE_Y0', '-1.0'),
                                                          ('TRACE_YAW0', '1.5708')))
GOALS = [tuple(map(float, g.split(','))) for g in os.environ.get('GOALS', '').split(';') if g.strip()]


def w2m(x, y):
    dx, dy = x - X0, y - Y0
    c, s = math.cos(YAW0), math.sin(YAW0)
    return c * dx + s * dy, -s * dx + c * dy


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Rec(Node):
    def __init__(s):
        super().__init__('gate_trace_rec', parameter_overrides=[rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        s.f = open(OUT, 'a', buffering=1)
        s.lock = threading.Lock()
        s.last = {}
        s.create_subscription(Odometry, '/odometry/filtered', s.on_odom, 10)
        s.create_subscription(Twist, '/cmd_vel_nav', s.on_cmd, 20)
        s.create_subscription(Path, '/plan', s.on_plan, 5)
        s.create_subscription(String, '/motor_model/state', s.on_motor, 20)
        s.steer = None
        s.create_subscription(JointState, '/joint_states', s.on_js, 20)
        # 12 Dec drvA: swerve_driver wheel / steering commands (also in runs without the motor model), 2 Hz
        s.steer_cmd = None
        s.create_subscription(Float64MultiArray, '/steering_controller/commands', s.on_steer_cmd, 20)
        s.create_subscription(Float64MultiArray, '/wheel_controller/commands', s.on_wheel_cmd, 20)
        q = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(OccupancyGrid, '/global_costmap/costmap', s.on_cm, q)
        s.create_subscription(PointCloud2, '/elevation_map/cells', s.on_cells, rclpy.qos.qos_profile_sensor_data)
        s.gm = [w2m(x, y) for x, y in GOALS]
        threading.Thread(target=s.gt_loop, daemon=True).start()

    def t(s):
        return round(s.get_clock().now().nanoseconds * 1e-9, 2)

    def due(s, k, period):
        now = s.t()
        if now - s.last.get(k, -1e9) < period:
            return None
        s.last[k] = now
        return now

    def w(s, d):
        with s.lock:
            s.f.write(json.dumps(d) + '\n')

    def on_odom(s, m):
        t = s.due('odom', 0.5)
        if t is not None:
            p = m.pose.pose
            s.w(dict(k='ekf', t=t, x=round(p.position.x, 3), y=round(p.position.y, 3), yaw=round(yaw_of(p.orientation), 3)))

    def on_cmd(s, m):
        t = s.due('cmd', 0.5)
        if t is not None:
            s.w(dict(k='cmd', t=t, vx=round(m.linear.x, 3), vy=round(m.linear.y, 3), wz=round(m.angular.z, 3)))

    def on_plan(s, m):
        t = s.due('plan', 0.9)
        if t is not None and m.poses:
            pts = [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in m.poses[::4]]
            pts.append((round(m.poses[-1].pose.position.x, 2), round(m.poses[-1].pose.position.y, 2)))
            s.w(dict(k='plan', t=t, n=len(m.poses), pts=pts))

    def on_js(s, m):
        d = dict(zip(m.name, m.position))
        st = [d.get(n + '_steer_joint') for n in ('front_left', 'front_right', 'rear_left', 'rear_right')]
        if None not in st:
            s.steer = [round(a, 3) for a in st]

    def on_steer_cmd(s, m):
        s.steer_cmd = [round(a, 3) for a in m.data]

    def on_wheel_cmd(s, m):
        t = s.due('wheel', 0.5)
        if t is None:
            return
        s.w(dict(k='wheel', t=t, req=[round(a, 4) for a in m.data], steer_cmd=s.steer_cmd, steer=s.steer))

    def on_motor(s, m):
        t = s.due('motor', 0.5)
        if t is None:
            return
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        keep = {k: d.get(k) for k in ('cmd', 'w_meas', 'tau_load', 'tau_avail', 'grav', 'limited', 'temp_c',
                                      'rollback', 'v_batt', 'att_src', 'req')}
        s.w(dict(k='motor', t=t, steer=s.steer, **keep))

    def on_cm(s, m):
        t = s.due('cm', 0.9)
        if t is None or not s.gm:
            return
        info = m.info
        res, ox, oy, W, H = info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height
        r = int(math.ceil(0.35 / res))
        out = []
        for gx, gy in s.gm:
            ci, cj = int((gx - ox) / res), int((gy - oy) / res)
            mx = -2
            for j in range(cj - r, cj + r + 1):
                for i in range(ci - r, ci + r + 1):
                    if 0 <= i < W and 0 <= j < H and (i - ci) ** 2 + (j - cj) ** 2 <= r * r:
                        mx = max(mx, m.data[j * W + i])
            out.append(mx)
        s.w(dict(k='cm_goal', t=t, max_cost=out))

    def on_cells(s, m):
        # every 3 sim-s: the mapper window decimated to 0.1 m cells: [ix, iy, 1000 grad_x, 1000 grad_y] (frame odom)
        t = s.due('cells', 3.0)
        if t is None or m.point_step != 36 or m.width * m.height == 0:
            return
        a = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(-1, 9)
        ok = np.isfinite(a[:, 7]) & np.isfinite(a[:, 8])
        a = a[ok]
        if len(a) == 0:
            return
        ix = np.floor(a[:, 0] / 0.1).astype(int)
        iy = np.floor(a[:, 1] / 0.1).astype(int)
        key = ix * 100000 + iy
        _, first = np.unique(key, return_index=True)
        rows = [[int(ix[i]), int(iy[i]), int(round(a[i, 7] * 1000)), int(round(a[i, 8] * 1000))] for i in first]
        s.w(dict(k='cells', t=t, frame=m.header.frame_id, cells=rows))

    def gt_loop(s):
        while rclpy.ok():
            try:
                o = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True,
                                   timeout=20).stdout
                nums = [list(map(float, l.strip(' []').split())) for l in o.splitlines()
                        if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
                (x, y, z), (r, p, yw) = nums[-2], nums[-1]
                s.w(dict(k='gt', t=s.t(), x=round(x, 3), y=round(y, 3), z=round(z, 3), roll=round(math.degrees(r), 1),
                         pitch=round(math.degrees(p), 1), yaw=round(math.degrees(yw), 1)))
            except Exception:  # noqa: BLE001 (diagnosis only)
                pass
            time.sleep(1.0)


def main():
    rclpy.init()
    n = Rec()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
