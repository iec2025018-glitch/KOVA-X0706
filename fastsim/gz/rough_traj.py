#!/usr/bin/env python3
"""Rough-terrain trajectory log for sim-to-sim validation of masqiller lite (run inside harness_w.sh on Rubicon).

Settles 6 s, then plays a fixed 22 s /cmd_vel schedule (SCHEDULE below; includes a steering step 0 -> 90 deg) and logs
at every pose message (~ every sim step batch): sim time, command, ground-truth model pose (gz transport
/world/<w>/pose/info), steering angles and wheel speeds (/joint_states). Writes JSONL to $OUT
(default ~/swerve_metrics/fastsim/gz_logs/rough_rubicon.jsonl) and prints 'REPORT {...}'.
"""
import json
import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V

W = os.environ.get('WORLD', 'challenge')
OUT = os.environ.get('OUT', os.path.expanduser('~/swerve_metrics/fastsim/gz_logs/rough_rubicon.jsonl'))
# (duration s, vx, vy, wz) in the body frame; robot spawned facing +y (yaw 90 deg)
SCHEDULE = [(1.0, 0, 0, 0), (4.0, 0.25, 0, 0), (3.0, 0, 0.25, 0), (3.0, 0, 0, 0.6), (4.0, 0.2, 0, 0.3),
            (3.0, -0.2, -0.15, 0), (2.0, 0, 0, 0), (2.0, 0, -0.2, 0)]
STEER = ['front_left_steer_joint', 'front_right_steer_joint', 'rear_left_steer_joint', 'rear_right_steer_joint']
WHEEL = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']

lock = threading.Lock(); st = dict(pose=None, js=None)


def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation; t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            with lock:
                st['pose'] = (t, p.position.x, p.position.y, p.position.z, q.w, q.x, q.y, q.z)
            return


gzn = GzNode(); gzn.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
rclpy.init(); n = Node('rough_traj', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)


def on_js(m):
    d = dict(zip(m.name, zip(m.position, m.velocity)))
    if all(k in d for k in STEER + WHEEL):
        with lock:
            st['js'] = ([d[k][0] for k in STEER], [d[k][1] for k in WHEEL])


n.create_subscription(JointState, '/joint_states', on_js, 50)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1 or st['pose'] is None) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
os.makedirs(os.path.dirname(OUT), exist_ok=True); f = open(OUT, 'w')


def run(sec, vx, vy, wz, log):
    t = Twist(); t.linear.x = float(vx); t.linear.y = float(vy); t.angular.z = float(wz); t0 = now(); last = -1.0
    while now() - t0 < sec:
        pub.publish(t); rclpy.spin_once(n, timeout_sec=0.005)
        if log and now() - last >= 0.02:
            last = now()
            with lock:
                p, js = st['pose'], st['js']
            if p and js:
                f.write(json.dumps(dict(t=round(now(), 4), cmd=[vx, vy, wz], pose=p, steer=js[0], wheel=js[1])) + '\n')


run(6.0, 0, 0, 0, False)
with lock:
    p0 = st['pose']
f.write(json.dumps(dict(start=p0, schedule=SCHEDULE)) + '\n')
for seg in SCHEDULE:
    run(*seg, True)
run(1.0, 0, 0, 0, True)
f.close()
with lock:
    p1 = st['pose']
print('REPORT ' + json.dumps(dict(out=OUT, start=p0, end=p1)), flush=True)
# gz.transport + rclpy teardown segfaults (rc 139) / aborts (rc 134) after the data is complete: skip the
# interpreter teardown (results are written and flushed above).
import sys  # noqa: E402
sys.stdout.flush(); sys.stderr.flush(); os._exit(0)
