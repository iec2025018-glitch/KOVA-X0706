#!/usr/bin/env python3
"""Live test in the running sim (inside vision_harness.sh): terrain_node (+ rear instance) + feel_logger while
masqiller drives asphalt -> dry meadow -> dirt trail from the 'road' spawn.

Measures: node processing time + CPU (pinned to one core), end-to-end wall latency image -> /perception/terrain_class,
output rate, and mu_ahead against the ground-truth corridor mu (label map + gz pose). Writes live_test.json.
"""
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from vision_msgs.msg import Classification

from capture import Grabber, rot_rpy, terrain_rpy
from plan_locations import LabelMap
import yaml

HERE = pathlib.Path(__file__).resolve().parent
MU = np.array([c['mu_preset'] for c in yaml.safe_load(open(pathlib.Path.home() /
              'ros2_ws/src/masqiller_perception/config/terrain_classes.yaml'))['classes']])
CORE = os.environ.get('NODE_CORE', '5')


def children(pid):
    out = []
    try:
        for t in os.listdir(f'/proc/{pid}/task'):
            for c in open(f'/proc/{pid}/task/{t}/children').read().split():
                out += [int(c)] + children(int(c))
    except OSError:
        pass
    return out


def cpu_ticks(pid):
    s = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
    return int(s[11]) + int(s[12])


class Probe(Node):
    def __init__(self, rear):
        super().__init__('vision_live_probe')
        self.t_img = {}
        self.lat = []
        self.lat_rear = []
        self.t_img_rear = {}
        self.mu = []
        self.ahead = None
        self.n_cls = self.n_cls_rear = 0
        self.create_subscription(Image, '/camera/image_raw', lambda m: self.t_img.__setitem__(self.key(m), time.monotonic()), qos_profile_sensor_data)
        self.create_subscription(Image, '/perception/terrain_class', self.on_cls, 10)
        self.create_subscription(Float32, '/perception/mu_ahead', lambda m: self.mu.append((time.monotonic(), m.data)), 10)
        self.create_subscription(Classification, '/perception/terrain_ahead', lambda m: setattr(self, 'ahead', m), 10)
        if rear:
            self.create_subscription(Image, '/camera_rear/image_raw', lambda m: self.t_img_rear.__setitem__(self.key(m), time.monotonic()), qos_profile_sensor_data)
            self.create_subscription(Image, '/perception/rear/terrain_class', self.on_cls_rear, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    @staticmethod
    def key(m):
        return (m.header.stamp.sec, m.header.stamp.nanosec)

    def on_cls(self, m):
        self.n_cls += 1
        t = self.t_img.get(self.key(m))
        if t:
            self.lat.append(time.monotonic() - t)

    def on_cls_rear(self, m):
        self.n_cls_rear += 1
        t = self.t_img_rear.get(self.key(m))
        if t:
            self.lat_rear.append(time.monotonic() - t)


def collect_rear(g, L, n=60):
    """Teleport to test-split poses turned by 180 deg so the REAR camera faces the target; save rear image + pose."""
    from gz.msgs.camera_info_pb2 import CameraInfo
    from gz.msgs.image_pb2 import Image as GzImage
    from capture import img_np, stamp
    out = HERE / 'dataset' / 'rear'
    out.mkdir(parents=True, exist_ok=True)
    box = {}
    g.node.subscribe(GzImage, '/camera_rear/image', lambda m: box.__setitem__('img', m))
    g.node.subscribe(CameraInfo, '/camera_rear/camera_info', lambda m: box.__setitem__('ci', m))
    locs = [l for l in json.load(open(HERE / 'locations.json'))['locations'] if l['split'] == 'test'][:n]
    k = 0
    for l in locs:
        yaw = l['yaw'] + math.pi
        r, p = terrain_rpy(L, l['x'], l['y'], yaw)
        g.set_pose(l['x'], l['y'], float(L.ground(l['x'], l['y'])) + 0.03, rot_rpy(r, p, yaw))
        tt = g.now()
        ts = time.time()
        while g.now() < tt + 1.5 and time.time() - ts < 40:
            time.sleep(0.05)
        while time.time() - ts < 60 and not ('img' in box and stamp(box['img'].header) >= tt + 1.2):
            time.sleep(0.05)
        if 'img' not in box or 'ci' not in box:
            continue
        im = box['img']
        tp, Rw, pw = g.pose_at(stamp(im.header))
        kk = list(box['ci'].intrinsics.k)
        cv2.imwrite(str(out / f"{l['id']:04d}_rgb.jpg"), cv2.cvtColor(img_np(im), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        json.dump(dict(l, K=[kk[0], kk[4], kk[2], kk[5]], R_world_base=Rw.tolist(), p_world_base=pw.tolist(), t_image=stamp(im.header)),
                  open(out / f"{l['id']:04d}.json", 'w'), indent=1)
        k += 1
    print(f'rear frames saved: {k}', flush=True)
    return k


def main():
    world = os.environ.get('WORLD', 'yosemite_core')
    L = LabelMap()
    g = Grabber(world)
    t0 = time.time()
    while not g.poses and time.time() - t0 < 60:
        time.sleep(0.5)
    x, y, yaw = 35.5, -30.5, math.radians(135)
    r, p = terrain_rpy(L, x, y, yaw)
    g.set_pose(x, y, float(L.ground(x, y)) + 0.03, rot_rpy(r, p, yaw))
    time.sleep(3)
    rclpy.init()
    rear = os.environ.get('REAR', '0') == '1'
    pr = Probe(rear)
    th = threading.Thread(target=rclpy.spin, args=(pr,), daemon=True)
    th.start()
    logdir = HERE / 'logs'
    feel_dir = HERE / 'feel_log_test'
    procs = []
    base = ['ros2', 'run', 'masqiller_perception']
    procs.append(subprocess.Popen(['taskset', '-c', CORE] + base + ['terrain_node', '--ros-args', '-p', 'use_sim_time:=true',
                                  '-p', 'max_rate:=30.0', '-p', 'threads:=1'],
                                  stdout=open(logdir / 'node_front.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
    if rear:
        procs.append(subprocess.Popen(['taskset', '-c', str(int(CORE) + 1)] + base + ['terrain_node', '--ros-args', '-r', '__node:=terrain_classifier_rear',
                                      '-p', 'use_sim_time:=true', '-p', 'image_topic:=/camera_rear/image_raw',
                                      '-p', 'camera_info_topic:=/camera_rear/camera_info', '-p', 'prefix:=/perception/rear',
                                      '-p', 'grid_x_min:=-3.0', '-p', 'grid_x_max:=-0.5', '-p', 'corridor_x_min:=-2.0',
                                      '-p', 'corridor_x_max:=-0.5', '-p', 'max_rate:=30.0'],
                                      stdout=open(logdir / 'node_rear.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
    procs.append(subprocess.Popen(base + ['feel_logger', '--ros-args', '-p', 'use_sim_time:=true', '-p', 'odom_topic:=/odom',
                                  '-p', f'out_dir:={feel_dir}', '-p', 'session:=drive1'],
                                  stdout=open(logdir / 'feel_logger.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
    # wait for the node's first output
    t0 = time.time()
    while pr.n_cls == 0 and time.time() - t0 < 120:
        time.sleep(0.5)
    print(f'node up after {time.time() - t0:.1f}s', flush=True)
    time.sleep(3)
    node_pid = [c for c in children(procs[0].pid) if 'terrain_node' in open(f'/proc/{c}/cmdline').read()]
    node_pid = node_pid[0] if node_pid else procs[0].pid
    hz = os.sysconf('SC_CLK_TCK')
    c0, w0, n0 = cpu_ticks(node_pid), time.monotonic(), pr.n_cls
    # drive: 0.25 m/s straight for up to 40 s wall / 8 m
    log = []
    tw = time.time()
    start = g.pose_at(g.now())[2].copy()
    while time.time() - tw < 60:
        tw_ = Twist()
        tw_.linear.x = 0.25
        pr.pub.publish(tw_)
        tp, Rw, pw = g.pose_at(g.now())
        yaw_ = math.atan2(Rw[1, 0], Rw[0, 0])
        # ground-truth corridor mu (0.5-2.0 m ahead, |y| < 0.4 m): min over 0.25 m rows of the row mean
        rows = []
        for dx in np.arange(0.625, 2.0, 0.25):
            dy = np.arange(-0.375, 0.4, 0.25)
            gx = pw[0] + dx * math.cos(yaw_) - dy * math.sin(yaw_)
            gy = pw[1] + dx * math.sin(yaw_) + dy * math.cos(yaw_)
            rows.append(MU[L.cls(gx, gy)].mean())
        mu_live = pr.mu[-1][1] if pr.mu else float('nan')
        top = pr.ahead.results[0].class_id if pr.ahead is not None and pr.ahead.results else ''
        log.append(dict(t=tp, x=float(pw[0]), y=float(pw[1]), mu_true=float(min(rows)), mu_pred=float(mu_live), top=top,
                        cls_under=int(L.cls(pw[0], pw[1]))))
        if np.linalg.norm(pw[:2] - start[:2]) > 8.0:
            break
        time.sleep(0.2)
    pr.pub.publish(Twist())
    c1, w1, n1 = cpu_ticks(node_pid), time.monotonic(), pr.n_cls
    time.sleep(2)
    for p_ in procs:
        try:
            os.killpg(p_.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(3)
    for p_ in procs:
        try:
            os.killpg(p_.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    rear_frames = collect_rear(g, L) if rear else 0
    lat = np.array(pr.lat) * 1000
    lg = [l for l in log if not math.isnan(l['mu_pred'])]
    e = np.array([l['mu_pred'] - l['mu_true'] for l in lg])
    res = dict(core=CORE, drive_m=float(np.linalg.norm(g.pose_at(g.now())[2][:2] - start[:2])), wall_s=w1 - w0,
               out_rate_hz=(n1 - n0) / (w1 - w0), cpu_core_frac=(c1 - c0) / hz / (w1 - w0),
               latency_ms_mean=float(lat.mean()) if len(lat) else None,
               latency_ms_p95=float(np.percentile(lat, 95)) if len(lat) else None,
               cam_rate_hz=None, mu_mae=float(np.abs(e).mean()) if len(e) else None,
               mu_over_0p1=float(np.mean(e > 0.1)) if len(e) else None, samples=len(e),
               classes_crossed=sorted({l['cls_under'] for l in log}),
               rear=dict(out_msgs=pr.n_cls_rear, frames_saved=rear_frames, latency_ms_mean=float(np.mean(pr.lat_rear) * 1000) if pr.lat_rear else None) if rear else None,
               log=log)
    json.dump(res, open(HERE / 'live_test.json', 'w'), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != 'log'}, indent=1))
    rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
