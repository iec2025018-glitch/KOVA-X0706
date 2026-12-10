#!/usr/bin/env python3
"""Headless proof shots of the yosemite_effects add-on with the robot driving.

    flock ~/swerve_metrics/.heavy.lock scripts/yosemite_real/capture_effects.py SPAWN [SPEED] [DUR]
        [--side L] [--back B] [--height H] [--ahead A] [--tag NAME]

Starts the normal launch (gui:=false) in its own ROS domain, GZ_PARTITION and process group,
spawns a static camera beside / behind the robot's path, drives the robot straight ahead with
/cmd_vel (TwistStamped) and saves frames to media/yosemite_real/addon_effects_<tag>_<k>.png.
It also records /terrain/wheels and /terrain/effects and prints per-wheel means of the
driving part (sinkage z, slip s, soil thrust limit H, compaction resistance R, dust rate ...).
"""
import argparse
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time

import yaml
from gz.msgs.image_pb2 import Image as GzImage
from gz.msgs.stringmsg_pb2 import StringMsg
from gz.transport import Node
from PIL import Image

HERE = pathlib.Path(__file__).resolve()
SRC = HERE.parents[2]
MEDIA = SRC / 'media' / 'yosemite_real'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('spawn')
    ap.add_argument('speed', nargs='?', type=float, default=0.6)
    ap.add_argument('dur', nargs='?', type=float, default=8.0)
    ap.add_argument('--side', type=float, default=2.6)
    ap.add_argument('--back', type=float, default=-1.6)
    ap.add_argument('--height', type=float, default=0.75)
    ap.add_argument('--tag', default=None)
    ap.add_argument('--ahead', type=float, default=None,
                    help='camera target distance along the path (default speed x 4 s)')
    ap.add_argument('--frames', default='2.5,4.5,6.5')
    a = ap.parse_args()
    tag = a.tag or a.spawn
    sp = yaml.safe_load((SRC / 'config' / 'yosemite_real' / 'worlds.yaml').read_text())['yosemite']['spawns'][a.spawn]
    x0, y0, z0, yaw = sp['x'], sp['y'], sp['z'], sp.get('yaw', 0.0)
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = os.environ.get('TEST_DOMAIN', '66')
    env['GZ_PARTITION'] = os.environ['GZ_PARTITION'] = f'yos_fx_{os.getpid()}'
    os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']
    logdir = pathlib.Path.home() / 'swerve_metrics' / 'yosemite_tests'
    logdir.mkdir(parents=True, exist_ok=True)
    log = logdir / f'capture_{tag}.log'
    proc = subprocess.Popen(['ros2', 'launch', 'swerve_sim_env', 'sim.launch.py', 'world:=yosemite', 'gui:=false',
                             f'spawn:={a.spawn}'], env=env, stdout=open(log, 'w'), stderr=subprocess.STDOUT,
                            start_new_session=True)

    def stop():
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            pass
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:
            pass

    try:
        t0 = time.time()
        while time.time() - t0 < 240:
            if 'Configured and activated scissor_controller' in log.read_text(errors='ignore'):
                break
            time.sleep(1)
        print(f'controllers: {log.read_text(errors="ignore").count("Configured and activated")}/4 '
              f'after {time.time() - t0:.0f} s', flush=True)
        # camera: beside the path, looking at the robot's position half-way through the frames
        cx, cy = math.cos(yaw), math.sin(yaw)
        mid = a.ahead if a.ahead is not None else a.speed * 4.0
        tx, ty = x0 + cx * mid, y0 + cy * mid
        ex = x0 + cx * (mid + a.back) - cy * a.side
        ey = y0 + cy * (mid + a.back) + cx * a.side
        ez, tz = z0 + a.height, z0 - 0.2          # spawn z includes a ~0.25 m drop height
        cyaw = math.atan2(ty - ey, tx - ex)
        pitch = math.atan2(ez - tz, math.hypot(tx - ex, ty - ey))
        cam = (f'<sdf version="1.11"><model name="fx_cam"><static>true</static>'
               f'<pose>{ex:.2f} {ey:.2f} {ez:.2f} 0 {pitch:.4f} {cyaw:.4f}</pose><link name="l">'
               '<sensor name="cam" type="camera"><always_on>true</always_on><update_rate>10</update_rate>'
               '<topic>/fx_cam</topic><camera><horizontal_fov>1.1</horizontal_fov>'
               '<image><width>1280</width><height>720</height></image><clip><near>0.05</near><far>3000</far></clip>'
               '<anti_aliasing>4</anti_aliasing></camera></sensor></link></model></sdf>')
        req = 'sdf: ' + '"' + cam.replace('"', '\\"') + '"'
        r = subprocess.run(['gz', 'service', '-s', '/world/yosemite_real/create', '--reqtype', 'gz.msgs.EntityFactory',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '10000', '--req', req],
                           env=env, capture_output=True, text=True)
        print('camera spawn:', r.stdout.strip() or r.stderr.strip(), flush=True)
        node = Node()
        latest = {}
        rec = {'wheels': [], 'effects': []}

        def on_img(msg):
            latest['img'] = (time.time(), msg)

        def on_str(key):
            def cb(msg):
                rec[key].append((time.time(), msg.data))
            return cb
        node.subscribe(GzImage, '/fx_cam', on_img)
        node.subscribe(StringMsg, '/terrain/wheels', on_str('wheels'))
        node.subscribe(StringMsg, '/terrain/effects', on_str('effects'))
        time.sleep(4.0)
        # drive with rclpy (TwistStamped, like the drive test)
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from rosgraph_msgs.msg import Clock
        rclpy.init()
        rn = rclpy.create_node('fx_capture')
        pub = rn.create_publisher(TwistStamped, '/cmd_vel', 10)
        clock = {'t': None}
        rn.create_subscription(Clock, '/clock', lambda m: clock.__setitem__('t', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        while clock['t'] is None:
            rclpy.spin_once(rn, timeout_sec=0.1)
        ts = clock['t']
        shots = [float(v) for v in a.frames.split(',')]
        saved = []
        wall0 = time.time()
        drive_start_wall = time.time()
        while clock['t'] - ts < a.dur and time.time() - wall0 < a.dur * 20:
            m = TwistStamped()
            m.header.stamp = rn.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.twist.linear.x = a.speed
            pub.publish(m)
            rclpy.spin_once(rn, timeout_sec=0.03)
            el = clock['t'] - ts
            if shots and el >= shots[0] and 'img' in latest:
                msg = latest['img'][1]
                im = Image.frombytes('RGB', (msg.width, msg.height), msg.data)
                p = MEDIA / f'addon_effects_{tag}_{len(saved) + 1}.png'
                im.save(p)
                saved.append(str(p))
                shots.pop(0)
        for _ in range(10):
            pub.publish(TwistStamped())
            rclpy.spin_once(rn, timeout_sec=0.03)
        sim_dt = clock['t'] - ts
        wall_dt = time.time() - drive_start_wall
        print(f'drive: {sim_dt:.1f} s sim in {wall_dt:.1f} s wall (RTF {sim_dt / max(wall_dt, 1e-6):.2f})')
        print('saved:', *saved, sep='\n  ')
        # summaries of the driving window (skip the first second of acceleration)
        drv = [d for t, d in rec['wheels'] if t > drive_start_wall + 1.0 and t < drive_start_wall + wall_dt]
        acc = {}
        for d in drv:
            for item in d.split(';'):
                name, _, rest = item.partition('=')
                parts = rest.split(':')
                acc.setdefault(name, {'cls': {}})
                acc[name]['cls'][parts[0]] = acc[name]['cls'].get(parts[0], 0) + 1
                for kv in parts[1:]:
                    k, _, v = kv.partition('=')
                    try:
                        acc[name].setdefault(k, []).append(float(v))
                    except ValueError:
                        pass
        print('per-wheel means while driving:')
        for name, d in sorted(acc.items()):
            cls = max(d['cls'], key=d['cls'].get)
            vals = ' '.join(f'{k}={sum(v) / len(v):.4g}' for k, v in d.items() if k != 'cls' and v)
            print(f'  {name}: {cls} {vals}')
        eff = [d for t, d in rec['effects'] if t > drive_start_wall]
        if eff:
            print('effects (last):', eff[-1])
            mx = max((float(re.search(r'wind_dust_rate=([\d.]+)', e).group(1)) for e in eff), default=0)
            print(f'max wind_dust_rate during drive: {mx}')
        rn.destroy_node()
        rclpy.shutdown()
    finally:
        stop()


if __name__ == '__main__':
    sys.exit(main())
