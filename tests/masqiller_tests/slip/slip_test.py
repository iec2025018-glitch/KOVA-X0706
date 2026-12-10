"""B5/D3 slip and stuck detection test: runs the scenarios on validation_courses one after the other (the robot is
teleported to each START pose with /world/<w>/set_pose), with the EKF (localization.launch.py, scan/ToF clouds off)
and terrain_proprioception.py running, and records every input of the detector (for offline replay / tuning), the
node's live output and the Gazebo ground truth (dynamic_pose: model + wheel links) to data/<TAG>.jsonl.

Run inside harness.sh:  harness.sh <tag> slip_test.py [scenario,...]
Env: TP_PARAMS (JSON dict of detector parameter overrides for the live node)
"""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
DOM = os.environ.get('ROS_DOMAIN_ID', '')
PART = os.environ.get('GZ_PARTITION', '')
assert DOM == '87' and PART.startswith('slip'), (DOM, PART)
TAG = os.environ.get('TAG', 'slip')
WORLD = 'validation_courses'
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
TOF = ('fl', 'fr', 'bl', 'br')

# name: (x, y, z, yaw), settle s, segments [(dur, vx, vy, wz)], hard stops [(t_from_drive_start, dur)], expect
SCEN = {
    'flat': ((0.0, 0.0, 0.12, 0.0), 3.0,
             [(6, 0.3, 0, 0), (1.5, 0, 0, 0), (4, 0, -0.2, 0), (1.5, 0, 0, 0), (4, 0, 0, 0.6), (1.5, 0, 0, 0),
              (5, 0.2, 0, 0.3), (2, 0, 0, 0)], [], 'none'),
    'slope_5': ((0.0, 2.5, 0.12, 0.0), 3.0, [(9, 0.2, 0, 0), (1.5, 0, 0, 0), (8, -0.2, 0, 0), (1.5, 0, 0, 0)], [], 'none'),
    'slope_10': ((0.0, 5.0, 0.12, 0.0), 3.0, [(9, 0.2, 0, 0), (1.5, 0, 0, 0), (8, -0.2, 0, 0), (1.5, 0, 0, 0)], [], 'none'),
    'slope_15': ((0.0, 7.5, 0.12, 0.0), 3.0, [(9, 0.2, 0, 0), (1.5, 0, 0, 0), (8, -0.2, 0, 0), (1.5, 0, 0, 0)], [], 'none'),
    'side_15': ((0.0, 17.5, 0.342, 0.0), 3.0, [(7, 0.2, 0, 0), (1.5, 0, 0, 0), (7, -0.2, 0, 0), (1.5, 0, 0, 0)], [], 'none'),
    'step_60': ((0.0, -7.5, 0.12, 0.0), 3.0, [(10, 0.2, 0, 0), (2, 0, 0, 0)], [], 'BLOCKED'),
    'step_75': ((0.0, -10.0, 0.12, 0.0), 3.0, [(10, 0.2, 0, 0), (2, 0, 0, 0)], [], 'BLOCKED'),
    'ditch_250': ((0.0, -15.0, 0.18, 0.0), 3.0, [(10, 0.2, 0, 0), (2, 0, 0, 0)], [], 'STUCK'),
    'ditch_axle_in': ((0.985, -15.0, 0.18, 0.0), 5.0, [(10, 0.3, 0, 0), (2, 0, 0, 0)], [], 'STUCK'),
    'pit_drive_in': ((0.0, -27.5, 0.195, 0.0), 3.0, [(8, 0.2, 0, 0), (2, 0, 0, 0)], [], 'HANGING'),
    'pit_wheel_in': ((0.86, -27.5, 0.195, 0.0), 5.0, [(10, 0.3, 0, 0), (2, 0, 0, 0)], [], 'HANGING'),
    'low_mu': ((0.0, -25.0, 0.12, 0.0), 3.0, [(12, 0.3, 0, 0), (2, 0, 0, 0)], [(6.5, 1.5)], 'SLIPPING'),
    'low_mu_centre': ((2.0, -25.0, 0.121, 0.0), 3.0,
                      [(4, 0, 0, 1.0), (1.5, 0, 0, 0), (4, 0, 0.4, 0), (2, 0, 0, 0)], [(8.0, 1.0)], 'SLIPPING'),
}


def start(cmd, name):
    log = open(os.path.join(HERE, 'logs', f'{name}_{TAG}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def _ours(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env


def stop(p):
    """SIGINT the process group of p (each PID checked for our domain + partition), then SIGKILL."""
    pids = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                if os.getpgid(int(d)) == p.pid and _ours(int(d)):
                    pids.append(int(d))
            except OSError:
                pass
    for q in pids:
        try:
            os.kill(q, signal.SIGINT)
        except OSError:
            pass
    end = time.time() + 8
    while time.time() < end and any(os.path.exists(f'/proc/{q}') for q in pids):
        time.sleep(0.3)
    for q in pids:
        if os.path.exists(f'/proc/{q}') and _ours(q):
            try:
                os.kill(q, signal.SIGKILL)
            except OSError:
                pass
    p._log.close()


def set_pose(x, y, z, yaw):
    req = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                         capture_output=True, text=True, timeout=30)
    return 'true' in out.stdout


class Rec(Node):
    def __init__(s):
        super().__init__('slip_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.buf = []
        s.lock = threading.Lock()
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.hs = s.create_publisher(Bool, '/hard_stop', 10)
        s.live = None
        S = s.create_subscription
        S(JointState, '/joint_states', lambda m: s.rec('js', dict(n=list(m.name), p=list(m.position), v=list(m.velocity),
                                                                   e=list(m.effort))), 50)
        S(Odometry, '/odometry/filtered', lambda m: s.rec('ekf', [m.twist.twist.linear.x, m.twist.twist.linear.y,
                                                                  m.twist.twist.angular.z]), 20)
        S(Odometry, '/odom', lambda m: s.rec('odom', [m.twist.twist.linear.x, m.twist.twist.linear.y,
                                                      m.twist.twist.angular.z]), 20)
        S(Imu, '/imu/data', lambda m: s.rec('imu', dict(
            q=[m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w],
            f=[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z],
            g=[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])), qos_profile_sensor_data)
        S(Float64MultiArray, '/wheel_controller/commands', lambda m: s.rec('cmd', list(m.data)), 10)
        S(String, '/motor_model/state', lambda m: s.rec('motor', json.loads(m.data)), 10)
        for i, c in enumerate(TOF):
            S(LaserScan, f'/tof/{c}_cliff', lambda m, i=i: s.rec('tof', [i, m.ranges[len(m.ranges) // 2]
                                                                     if len(m.ranges) else None]), qos_profile_sensor_data)
        S(String, '/terrain/wheel_states', s.on_live, 10)
        S(TFMessage, f'/world/{WORLD}/dynamic_pose/info', s.on_gt, 10)
        s.tfb = Buffer()
        s.tfl = TransformListener(s.tfb, s)
        s.create_timer(1.0, s.geom)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def rec(s, k, d):
        with s.lock:
            s.buf.append((s.now(), k, d))

    def on_live(s, m):
        d = json.loads(m.data)
        s.live = d
        s.rec('live', d)

    def on_gt(s, m):
        out = {}
        for tf in m.transforms:
            n = tf.child_frame_id
            if n == 'masqiller' or n.endswith('_wheel') or n == 'masqiller::base_link' or n == 'base_link':
                t, q = tf.transform.translation, tf.transform.rotation
                out[n] = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
        if out:
            s.rec('gt', out)

    def geom(s):
        try:
            xy, zw, tt = [], [], []
            for c in CORNERS:
                tr = s.tfb.lookup_transform('base_footprint', c + '_wheel', Time()).transform.translation
                xy.append([tr.x, tr.y])
                zw.append(tr.z)
            for c in TOF:
                try:
                    tf = s.tfb.lookup_transform('base_footprint', f'tof_{c}_cliff_link', Time()).transform
                    tt.append([[tf.translation.x, tf.translation.y, tf.translation.z],
                               [tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]])
                except Exception:
                    tt.append(None)
            s.rec('geom', dict(xy=xy, zw=zw, tof=tt))
        except Exception:
            pass

    def drain(s):
        with s.lock:
            b, s.buf = s.buf, []
        return b


def main():
    names = sys.argv[1].split(',') if len(sys.argv) > 1 and sys.argv[1] else list(SCEN)
    rclpy.init()
    n = Rec()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        time.sleep(0.2)
    procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true', 'scan:=false',
                    'tof:=false'], 'loc'),
             start(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                    f'/world/{WORLD}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'], 'gtbridge')]
    tp = ['ros2', 'run', 'masqiller_recovery', 'terrain_proprioception.py', '--ros-args', '-p', 'use_sim_time:=true']
    for k, v in json.loads(os.environ.get('TP_PARAMS', '{}')).items():
        tp += ['-p', f'{k}:={json.dumps(v)}']
    procs.append(start(tp, 'tp'))
    out = open(os.path.join(HERE, 'data', f'{TAG}.jsonl'), 'w')

    def sim_sleep(dt, v=(0, 0, 0)):
        t0 = n.now()
        while n.now() - t0 < dt:
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = map(float, v)
            n.cmd.publish(m)
            time.sleep(0.02)

    def flush(scen):
        for t, k, d in n.drain():
            out.write(json.dumps([round(t, 4), k, d, scen]) + '\n')
        out.flush()

    try:
        t_end = time.time() + 180
        while n.live is None and time.time() < t_end:
            time.sleep(0.5)
        print(f'live output: {n.live is not None}', flush=True)
        for name in names:
            (x, y, z, yaw), settle, segs, hstops, expect = SCEN[name]
            sim_sleep(0.5)
            ok = set_pose(x, y, z, yaw)
            n.drain()
            out.write(json.dumps([round(n.now(), 4), 'scenario', dict(name=name, pose=[x, y, z, yaw], expect=expect,
                                                                       segs=segs, hstops=hstops, set_pose=ok), name]) + '\n')
            w0 = time.time()
            sim_sleep(settle)
            flush(name)
            t_drive = n.now()
            n.rec('mark', dict(ev='drive', t=t_drive))
            hs = [(t_drive + a, t_drive + a + d) for a, d in hstops]
            hs_on = False
            for dur, vx, vy, wz in segs:
                n.rec('mark', dict(ev='seg', v=[vx, vy, wz]))
                t0 = n.now()
                while n.now() - t0 < dur:
                    now = n.now()
                    want = any(a <= now < b for a, b in hs)
                    if want != hs_on:
                        n.hs.publish(Bool(data=want))
                        hs_on = want
                        n.rec('mark', dict(ev='hard_stop', on=want))
                    m = Twist()
                    m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
                    n.cmd.publish(m)
                    time.sleep(0.02)
                    if time.time() - w0 > 600:
                        break
                flush(name)
            if hs_on:
                n.hs.publish(Bool(data=False))
            n.rec('mark', dict(ev='end'))
            flush(name)
            print(f'{name}: done ({time.time() - w0:.0f} s wall), live states {n.live["states"] if n.live else None}',
                  flush=True)
    finally:
        out.close()
        for p in procs[::-1]:
            stop(p)
        ex.shutdown()
    print('REPORT done')


if __name__ == '__main__':
    main()
