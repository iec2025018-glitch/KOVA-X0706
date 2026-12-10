#!/usr/bin/env python3
"""Mount-study sim check with the DEFAULT xacro (sensor_mount v2 -> 2D lidar, triple BMI088 + /imu/data, rear camera,
D435i at the deck front edge) in masqiller_test, robot at (0, 0) yaw 0.
REPORT lines: /scan (frame, samples, rate, self-hits, posts seen, kerb/platform not seen), /imu/{a,b,c}/data and /imu/data
(rate, frame, mean accel/gyro in each chip frame), /tof/* (cone-min ranges), cameras (rate, size, frame), RTF.
Saves the last rear / front colour images as sim/logs/cam_rear.png, cam_front.png."""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, LaserScan

DUR = 15.0


class N(Node):
    def __init__(s):
        super().__init__('mount_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.scans, s.imu, s.tof, s.clock = [], {k: [] for k in ('a', 'b', 'c', 'single')}, {}, []
        s.img = {'rear': [], 'front': [], 'depth': []}
        for k, t in (('rear', '/camera_rear/image_raw'), ('front', '/camera/image_raw'), ('depth', '/camera/depth/image_raw')):
            s.create_subscription(Image, t, lambda m, k=k: s.img[k].append(m), qos_profile_sensor_data)
        s.create_subscription(Imu, '/imu/data', lambda m: s.imu['single'].append(m), qos_profile_sensor_data)
        s.create_subscription(LaserScan, '/scan', s.scans.append, qos_profile_sensor_data)
        for k in 'abc':
            s.create_subscription(Imu, f'/imu/{k}/data', lambda m, k=k: s.imu[k].append(m), qos_profile_sensor_data)
        for c in ('fl', 'fr', 'bl', 'br'):
            for r in ('obstacle', 'cliff'):
                s.create_subscription(LaserScan, f'/tof/{c}_{r}', lambda m, t=f'{c}_{r}': s.tof.setdefault(t, []).append(m), 10)
        s.create_subscription(Clock, '/clock', lambda m: s.clock.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)


def st(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    rclpy.init()
    n = N()
    t0 = time.time()
    while time.time() - t0 < 120 and not (n.scans and all(n.imu.values())):
        rclpy.spin_once(n, timeout_sec=0.1)
    for k in n.imu:
        n.imu[k].clear()
    for k in n.img:
        n.img[k].clear()
    n.scans.clear(); n.tof.clear(); n.clock.clear()
    w0 = time.time()
    while time.time() - w0 < 120:
        rclpy.spin_once(n, timeout_sec=0.05)
        if len(n.clock) > 2 and n.clock[-1][1] - n.clock[0][1] >= DUR:
            break
    (wa, sa), (wb, sb) = n.clock[0], n.clock[-1]
    print(f'REPORT rtf {(sb - sa) / max(wb - wa, 1e-6):.2f} over {sb - sa:.1f} s sim')
    if n.scans:
        m = n.scans[-1]
        r = np.array([np.array(x.ranges) for x in n.scans])
        span = st(n.scans[-1]) - st(n.scans[0])
        print(f'REPORT scan frame {m.header.frame_id} samples {len(m.ranges)} angle {m.angle_min:.4f}..{m.angle_max:.4f}'
              f' inc {math.degrees(m.angle_increment):.3f} deg range {m.range_min}-{m.range_max}'
              f' rate {(len(n.scans) - 1) / max(span, 1e-6):.2f} Hz ({len(n.scans)} scans)')
        fin = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
        print(f'REPORT scan finite {fin.mean() * 100:.1f} %, min finite {np.min(np.where(fin, r, 99)):.3f} m,'
              f' returns < 0.5 m (self-hits) {int(((r < 0.5) & fin).sum())}')
        med = np.nanmedian(np.where(fin, r, np.nan), axis=0)
        ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment

        def at(deg, win=1.5):
            sel = np.abs(np.degrees(np.arctan2(np.sin(ang - math.radians(deg)), np.cos(ang - math.radians(deg))))) <= win
            v = med[sel]
            return float(np.nanmin(v)) if np.isfinite(v).any() else float('inf')
        # laser at (-0.06, 0); expected: post_a 1.55 m @ +48.5, post_b 2.70 m @ -21.3; kerb (x 1.35, 60 mm) and
        # platform (x -1.5, 250 mm) are below the plane -> the walls behind them (x 6 / x -7) are seen instead.
        for name, deg, exp in (('post_a', 48.5, 1.55), ('post_b', -21.3, 2.70), ('fwd over kerb_60mm', 0.0, None),
                               ('rear over platform_250mm', 180.0, None), ('left', 90.0, None), ('right', -90.0, None)):
            print(f'REPORT scan {name}: {at(deg):.3f} m' + (f' (expected {exp:.2f})' if exp else ''))
        sd = np.nanstd(np.where(fin, r, np.nan), axis=0)
        print(f'REPORT scan per-beam noise sd median {np.nanmedian(sd) * 1000:.1f} mm')
    for k, msgs in n.imu.items():
        if not msgs:
            print(f'REPORT imu {k}: NO DATA'); continue
        a = np.array([[x.linear_acceleration.x, x.linear_acceleration.y, x.linear_acceleration.z] for x in msgs])
        g = np.array([[x.angular_velocity.x, x.angular_velocity.y, x.angular_velocity.z] for x in msgs])
        span = st(msgs[-1]) - st(msgs[0])
        print(f'REPORT imu {k} frame {msgs[-1].header.frame_id} rate {(len(msgs) - 1) / max(span, 1e-6):.1f} Hz'
              f' accel mean [{a.mean(0)[0]:+.3f} {a.mean(0)[1]:+.3f} {a.mean(0)[2]:+.3f}] sd [{" ".join(f"{v:.4f}" for v in a.std(0))}]'
              f' gyro mean [{" ".join(f"{v:+.5f}" for v in g.mean(0))}] sd [{" ".join(f"{v:.5f}" for v in g.std(0))}]')
    import os
    logd = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
    for k, msgs in n.img.items():
        if not msgs:
            print(f'REPORT camera {k}: NO DATA'); continue
        m = msgs[-1]
        span = st(msgs[-1]) - st(msgs[0])
        print(f'REPORT camera {k} frame {m.header.frame_id} {m.width}x{m.height} {m.encoding} rate {(len(msgs) - 1) / max(span, 1e-6):.1f} Hz')
        if m.encoding == 'rgb8':
            try:
                import cv2
                im = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
                cv2.imwrite(os.path.join(logd, f'cam_{k}.png'), im[:, :, ::-1])
            except Exception as e:      # noqa: BLE001
                print('REPORT camera save failed', e)
        elif m.encoding == '32FC1':
            d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
            rows = [int(m.height * f) for f in (0.5, 0.75, 0.95)]
            print('REPORT depth centre column at rows 50/75/95 %: ' + ' '.join(f'{d[r, m.width // 2]:.3f}' for r in rows) + ' m')
    for t in sorted(n.tof):
        v = np.array([x.ranges[len(x.ranges) // 2] for x in n.tof[t]])
        print(f'REPORT tof {t}: median {np.median(v):.3f} m (n {len(v)}, frame {n.tof[t][-1].header.frame_id})')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
