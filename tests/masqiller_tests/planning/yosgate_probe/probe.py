#!/usr/bin/env python3
"""Yosemite Nav2 gate probe (11 Dec). Run by probe.sh (ROS_DOMAIN_ID 98 / GZ_PARTITION yos98 only).

Measures, at the gate spawn (9.5, -6.5, yaw 1.309) of gate_yosemite_gentle:
  rest   RTF from the server's own /world/<w>/stats, CPU-seconds per SIM-second of the gz main thread (physics +
         systems), its busiest other thread (sensor rendering) and every other process of this run
  scene  /scan returns < 1.2 m (the rough-mode obstacle range), /elevation_map/cells step/rough/height stats,
         /local_costmap/costmap lethal + inscribed cells (+ an ASCII snapshot in logs/costmap_<tag>.txt)
  drive  NAV=1: the gate's goal 1 through Nav2 (same frames as nav_test.py) for DRIVE_WALL wall seconds, with a
         trajectory (EKF every 0.5 s wall, gz ground truth every GT_EVERY wall s) and the same RTF/CPU numbers;
         NAV=0: /cmd_vel vx CMD_VX for DRIVE_WALL wall seconds (physics-only cost while driving)
Env: WORLD, WPID, TAG, NAV (1), GOAL ('10.7,-2.2'), REST_WALL (40), DRIVE_WALL (600), CMD_VX (0.2), GT_EVERY (15)
"""
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String

assert os.environ.get('ROS_DOMAIN_ID') == '98' and os.environ.get('GZ_PARTITION') == 'yos98', 'probe: wrong domain'
WN, WPID, TAG = os.environ['WORLD'], int(os.environ['WPID']), os.environ.get('TAG', 'probe')
NAV = os.environ.get('NAV', '1') == '1'
GOAL = tuple(map(float, os.environ.get('GOAL', '10.7,-2.2').split(',')))
REST_WALL = float(os.environ.get('REST_WALL', 40))
DRIVE_WALL = float(os.environ.get('DRIVE_WALL', 600))
CMD_VX = float(os.environ.get('CMD_VX', 0.2))
GT_EVERY = float(os.environ.get('GT_EVERY', 15))
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..'))
from cmd_keepalive import CmdKeepAlive  # noqa: E402  /cmd_vel from a 50 Hz wall thread (gt() blocks on `gz model -p`)
LOGS = os.path.join(HERE, 'logs')
TCK = os.sysconf('SC_CLK_TCK')
ME = os.getpid()


def stats():
    for _ in range(5):
        try:
            out = subprocess.run(['gz', 'topic', '-e', '-t', f'/world/{WN}/stats', '-n', '1'],
                                 capture_output=True, text=True, timeout=30).stdout
        except subprocess.TimeoutExpired:
            continue

        def tm(k):
            m = re.search(k + r'\s*\{\s*(?:sec:\s*(\d+))?\s*(?:nsec:\s*(\d+))?\s*\}', out)
            return (int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9) if m else None
        s, r = tm('sim_time'), tm('real_time')
        if s is not None and r is not None:
            return s, r
    return None, None


def gt():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=60).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw)


def name_of(pid):
    try:
        a = [x.decode() for x in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0') if x]
    except Exception:
        return '?'
    if not a:
        return '?'
    if 'gz-sim-main' in a[0]:
        return 'gz-server'
    for x in a:
        if x.endswith('.py'):
            return os.path.basename(x)
    for x in a:
        if x.startswith('__node:='):
            return x[8:]
    b = os.path.basename(a[0])
    if b == 'parameter_bridge':
        return 'bridge_clock' if any('/clock@' in x for x in a) else 'bridge_robot'
    return b


def procs():
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == ME:
            continue
        try:
            env = open(f'/proc/{d}/environ', 'rb').read().split(b'\0')
            if b'ROS_DOMAIN_ID=98' in env and b'GZ_PARTITION=yos98' in env:
                out[int(d)] = name_of(int(d))
        except Exception:
            pass
    return out


def cpu_snapshot(pmap):
    snap, threads = {}, {}
    for pid, nm in pmap.items():
        try:
            if nm == 'gz-server':
                for t in os.listdir(f'/proc/{pid}/task'):
                    st = open(f'/proc/{pid}/task/{t}/stat').read().rsplit(')', 1)[1].split()
                    threads[int(t)] = int(st[11]) + int(st[12])
                snap['gz-server.main'] = threads.get(pid, 0)
            else:
                st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                snap[nm] = snap.get(nm, 0) + int(st[11]) + int(st[12])
        except Exception:
            pass
    return snap, threads


def machine():
    la = open('/proc/loadavg').read().split()[0]
    mem = int(next(l for l in open('/proc/meminfo') if l.startswith('MemAvailable')).split()[1]) // 1024
    sims = subprocess.run(['ps', '-eo', 'comm='], capture_output=True, text=True).stdout.split().count('gz-sim-main')
    return dict(load1=float(la), mem_avail_mb=mem, gz_sims=sims)


class Window:
    """RTF + CPU per sim-second between start() and stop()."""
    def __init__(s, pmap):
        s.pmap = pmap

    def start(s):
        s.pmap.update(procs())
        s.s0, s.r0 = stats()
        s.c0, s.t0 = cpu_snapshot(s.pmap)
        s.m0 = machine()
        s.w0 = time.time()

    def stop(s):
        s1, r1 = stats()
        c1, t1 = cpu_snapshot(s.pmap)
        w1 = time.time()
        if None in (s.s0, s1):
            return dict(error='no stats')
        ds, dr = s1 - s.s0, r1 - s.r0
        cpu = {k: round((c1[k] - s.c0.get(k, 0)) / TCK / max(ds, 1e-6), 2) for k in c1}
        dth = sorted(((t1[t] - s.t0.get(t, 0), t) for t in t1 if t not in s.pmap), reverse=True)
        cpu['gz-server.thread2'] = round(dth[0][0] / TCK / max(ds, 1e-6), 2) if dth else 0
        cpu['gz-server.rest'] = round(sum(d for d, _ in dth[1:]) / TCK / max(ds, 1e-6), 2)
        # cores actually used by the gz main thread over the window (1.0 = one full core: CPU-bound, not starved)
        main_cores = round((c1.get('gz-server.main', 0) - s.c0.get('gz-server.main', 0)) / TCK / max(w1 - s.w0, 1e-6), 2)
        cpu = dict(sorted(cpu.items(), key=lambda kv: -kv[1])[:14])
        return dict(rtf=round(ds / max(dr, 1e-6), 3), sim_s=round(ds, 2), wall_s=round(w1 - s.w0, 1),
                    gz_main_cores=main_cores, cpu_s_per_sim_s=cpu, machine_start=s.m0, machine_end=machine())


class P(Node):
    def __init__(s):
        super().__init__('yos_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = s.scan = s.cells = s.cm = s.cmd = s.est = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 10)
        s.create_subscription(LaserScan, '/scan', lambda m: setattr(s, 'scan', m), 5)
        s.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: setattr(s, 'cells', m), 2)
        s.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(s, 'cm', m), 2)
        s.create_subscription(Twist, '/cmd_vel', lambda m: setattr(s, 'cmd', m), 10)
        s.create_subscription(String, '/elevation_map/stats', lambda m: setattr(s, 'est', m), 2)
        s.pub = s.create_publisher(Twist, '/cmd_vel', 10)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def scene(n, dump=None):
    out = {}
    if n.scan is not None:
        r = np.array(n.scan.ranges, dtype=float)
        a = n.scan.angle_min + n.scan.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= n.scan.range_min)
        close = ok & (r < 1.2)
        out['scan'] = dict(n=int(len(r)), finite=int(ok.sum()), lt_1_2m=int(close.sum()), lt_0_6m=int((ok & (r < 0.6)).sum()),
                           min_m=round(float(r[ok].min()), 3) if ok.any() else None,
                           close_bearings_deg=sorted(set(int(round(math.degrees(x) / 10.0) * 10) for x in a[close])))
    if n.cells is not None and n.cells.width:
        c = np.frombuffer(bytes(n.cells.data), dtype=np.float32).reshape(-1, n.cells.point_step // 4)
        z, st, ro, sl = c[:, 2], c[:, 5], c[:, 6], c[:, 4]
        out['cells'] = dict(n=int(len(c)), step_ge_5cm=int(np.nansum(st >= 0.05)), step_ge_2cm=int(np.nansum(st >= 0.02)),
                            rough_ge_4cm=int(np.nansum(ro >= 0.04)), slope_p95_deg=round(float(np.nanpercentile(sl, 95)), 1),
                            z_p05=round(float(np.nanpercentile(z, 5)), 3), z_p50=round(float(np.nanpercentile(z, 50)), 3),
                            z_p95=round(float(np.nanpercentile(z, 95)), 3), z_max=round(float(np.nanmax(z)), 3))
    if n.est is not None:
        try:
            out['elev_stats'] = json.loads(n.est.data)
        except Exception:
            pass
    if n.cm is not None:
        d = np.array(n.cm.data, dtype=np.int16).reshape(n.cm.info.height, n.cm.info.width)
        known = d >= 0
        out['local_costmap'] = dict(lethal=int((d == 100).sum()), inscribed=int((d == 99).sum()),
                                    ge_50=int((d >= 50).sum()), known=int(known.sum()), cells=int(d.size))
        if dump:
            ch = np.where(d == 100, '#', np.where(d == 99, '+', np.where(d >= 50, 'o', np.where(d > 0, '.', np.where(d == 0, ' ', '?')))))
            with open(dump, 'a') as f:
                f.write(f'--- {dump_note(n)} (rows = +y top, 1 char = {n.cm.info.resolution} m, odom origin '
                        f'{n.cm.info.origin.position.x:.2f},{n.cm.info.origin.position.y:.2f}) # lethal + inscribed o>=50\n')
                for row in ch[::-1]:
                    f.write(''.join(row) + '\n')
    return out


def dump_note(n):
    if n.odom is None:
        return 'no odom'
    p = n.odom.pose.pose
    return f'sim {n.now():.1f} ekf {p.position.x:.2f},{p.position.y:.2f} yaw {math.degrees(yaw_of(p.orientation)):.0f}'


def start(cmd, name):
    log = open(os.path.join(LOGS, f'{name}_{TAG}.log'), 'w')
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=15)
    except Exception:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass


def main():
    rep = dict(tag=TAG, nav=NAV, goal_world=GOAL)
    rclpy.init()
    n = P()
    lock = threading.Lock()
    halt = threading.Event()

    def spin():
        while not halt.is_set():
            with lock:
                rclpy.spin_once(n, timeout_sec=0.02)
    threading.Thread(target=spin, daemon=True).start()
    end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < end:
        time.sleep(0.2)
    kids = []
    pmap = procs()
    dump = os.path.join(LOGS, f'costmap_{TAG}.txt')
    open(dump, 'w').close()
    try:
        if NAV:
            kids.append(start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'localization'))
            rough = os.path.join(LOGS, f'rough_params_{TAG}.yaml')
            subprocess.run([sys.executable, os.path.join(HERE, '..', 'make_rough_params.py'), rough], check=True)
            kids.append(start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'map',
                               '--child-frame-id', 'odom', '--ros-args', '-p', 'use_sim_time:=true'], 'maptf'))
            kids.append(start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true', 'slam:=false',
                               f'params_file:={rough}'], 'nav'))
            w0 = time.time()
            while (n.odom is None or not n.ac.server_is_ready()) and time.time() - w0 < 600:
                time.sleep(0.5)
            rep['nav_up_wall_s'] = round(time.time() - w0, 1)
            print('nav up', rep['nav_up_wall_s'], flush=True)
        time.sleep(10)
        win = Window(pmap)
        win.start()
        time.sleep(REST_WALL)
        rep['rest'] = win.stop()
        with lock:
            rep['scene_rest'] = scene(n, dump)
        print('REST ' + json.dumps(rep['rest']), flush=True)
        print('SCENE_REST ' + json.dumps(rep['scene_rest']), flush=True)
        g0 = gt()
        rep['start_gt'] = g0
        traj = []
        win = Window(pmap)
        win.start()
        w0, last_gt, last_dump = time.time(), 0.0, 0.0
        if NAV:
            with lock:
                p = n.odom.pose.pose
            o0 = (p.position.x, p.position.y)
            c0, s0 = math.cos(g0['yaw']), math.sin(g0['yaw'])
            dx, dy = GOAL[0] - g0['x'], GOAL[1] - g0['y']
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            with lock:
                goal.pose.header.stamp = n.get_clock().now().to_msg()
            goal.pose.pose.position.x = o0[0] + c0 * dx + s0 * dy
            goal.pose.pose.position.y = o0[1] - s0 * dx + c0 * dy
            goal.pose.pose.orientation.w = 1.0
            with lock:
                fut = n.ac.send_goal_async(goal)
            while not fut.done():
                time.sleep(0.05)
            h = fut.result()
            rep['accepted'] = bool(h and h.accepted)
            with lock:
                res = h.get_result_async()
        else:
            res = None
            o0, c0, s0 = None, math.cos(g0['yaw']), math.sin(g0['yaw'])
        t_sim0 = n.now()
        # NAV=0: drive /cmd_vel from CmdKeepAlive's 50 Hz wall thread. Publishing from this loop (every 0.5 s wall, plus
        # gt()'s blocking `gz model -p`) starved swerve_driver's 0.5 s cmd_timeout. NAV=1: nav2 owns /cmd_vel.
        ka = None
        if not NAV:
            ka = CmdKeepAlive(n.pub)
            ka.set(vx=CMD_VX)
        while time.time() - w0 < DRIVE_WALL and not (res is not None and res.done()):
            time.sleep(0.5)
            with lock:
                rec = dict(wall=round(time.time() - w0, 1), sim=round(n.now() - t_sim0, 2))
                if n.odom is not None:
                    p = n.odom.pose.pose
                    rec['ekf'] = [round(p.position.x, 3), round(p.position.y, 3), round(math.degrees(yaw_of(p.orientation)), 1)]
                if n.cmd is not None:
                    rec['cmd'] = [round(n.cmd.linear.x, 3), round(n.cmd.linear.y, 3), round(n.cmd.angular.z, 3)]
                if time.time() - last_dump > 60:
                    sc = scene(n, dump)
                    last_dump = time.time()
                    rec['scene'] = {k: sc[k] for k in ('scan', 'local_costmap') if k in sc}
                    if 'cells' in sc:
                        rec['scene']['cells_step_ge_5cm'] = sc['cells']['step_ge_5cm']
                        rec['scene']['cells_n'] = sc['cells']['n']
            if time.time() - last_gt > GT_EVERY:
                g = gt()
                last_gt = time.time()
                rec['gt'] = [round(g['x'], 3), round(g['y'], 3), round(g['z'], 3), round(math.degrees(g['roll']), 1),
                             round(math.degrees(g['pitch']), 1)]
            traj.append(rec)
        if ka is not None:
            ka.set()
        rep['drive'] = win.stop()
        if res is not None:
            if res.done():
                rep['status'] = int(res.result().status)
                rep['error_code'] = int(getattr(res.result().result, 'error_code', -1))
            else:
                with lock:
                    h.cancel_goal_async()
                rep['status'] = 'wall_limit'
        g = gt()
        rep['final_gt'] = [round(g['x'], 3), round(g['y'], 3), round(g['z'], 3)]
        rep['final_err_m'] = round(math.hypot(g['x'] - GOAL[0], g['y'] - GOAL[1]), 3)
        rep['moved_m'] = round(math.hypot(g['x'] - g0['x'], g['y'] - g0['y']), 3)
        with lock:
            rep['scene_end'] = scene(n, dump)
        with open(os.path.join(LOGS, f'traj_{TAG}.jsonl'), 'w') as f:
            for r in traj:
                f.write(json.dumps(r) + '\n')
        print('DRIVE ' + json.dumps(rep['drive']), flush=True)
    finally:
        for k in reversed(kids):
            stop(k)
        halt.set()
    print('REPORT ' + json.dumps(rep), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
