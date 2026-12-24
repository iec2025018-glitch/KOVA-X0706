#!/usr/bin/env python3
"""Rear / side obstacle test (24 Dec, blind reversing). World rear_test.sdf: robot at the origin facing +x, a 0.12 m box
behind (x -0.8, near face x -0.675) and one on the left (y 0.9, near face y 0.775).
Phase rev : /bt/goal 2 m straight behind (mission_bt follow backend; swerve: reverses, no turning)
Phase side: /bt/goal 2 m to the left (sideways)
Phase fwd : /bt/goal 2 m straight ahead (free path, the left box alongside: no false path_blocked; REAR_FWD=0 skips)
Pose (TF odom -> base_footprint, /odom_gt) from the gz dynamic pose, as demo_reconf.py. Writes logs/<tag>_trace.csv and
logs/<tag>_summary.json: closest gap to each box (negative = contact / climbed), yaw change, BT branches, box cells in the
elevation map, mapper CPU (from /proc), sim/wall time, mapper cloud timing. Also saves one /lidar/points cloud (npz)."""
import csv, json, math, os, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode, SubscribeOptions
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
import threading

TAG = os.environ.get('REAR_TAG', 'test')
L = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'logs')
HALF_L = 0.24
REAR_FACE, LEFT_FACE = -0.675, 0.775
PHASE_S = float(os.environ.get('REAR_PHASE_S', '30'))


def mapper_cpu():
    """utime + stime (s) of this domain's elevation_mapper process."""
    tck = os.sysconf('SC_CLK_TCK')
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            cl = open(f'/proc/{p}/cmdline', 'rb').read()
            if b'elevation_mapper' not in cl or b'python' not in cl:
                continue
            env = open(f'/proc/{p}/environ', 'rb').read().split(b'\0')
            if ('ROS_DOMAIN_ID=' + os.environ.get('ROS_DOMAIN_ID', '42')).encode() not in env or ('GZ_PARTITION=' + os.environ.get('GZ_PARTITION', 'rearlidar')).encode() not in env:
                continue
            f = open(f'/proc/{p}/stat').read().rsplit(')', 1)[1].split()
            return (int(f[11]) + int(f[12])) / tck
        except OSError:
            continue
    return None


class T(Node):
    def __init__(s):
        super().__init__('rear_test')
        s.lock = threading.Lock(); s.p = None; s.tp = None; s.t_sent = None; s.prev = None; s.tw = (0.0, 0.0, 0.0)
        s.st = {}; s.branch = None; s.events = []; s.mstats = {}; s.box = {'rear': 0, 'left': 0}; s.cloud_saved = 0
        s.phase = 'wait'; s.t_ph = None; s.res = {}; s.w0 = time.time(); s.cpu = []
        s.pc = s.create_publisher(Twist, '/cmd_vel', 10); s.pg = s.create_publisher(String, '/bt/goal', 5)
        s.po = s.create_publisher(Odometry, '/odom_gt', 10); s.tb = TransformBroadcaster(s)
        s.create_subscription(Twist, '/bt/cmd_vel', lambda m: s.phase in ('rev', 'side', 'fwd') and s.pc.publish(m), 10)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'st', json.loads(m.data)), 5)
        s.create_subscription(String, '/bt/status', s.on_bt, 10)
        s.create_subscription(String, '/elevation_map/stats', lambda m: setattr(s, 'mstats', json.loads(m.data)), 5)
        s.create_subscription(PointCloud2, '/elevation_map/cells', s.on_cells, 2)
        s.create_subscription(PointCloud2, '/lidar/points', s.on_lidar, qos_profile_sensor_data)
        o = SubscribeOptions(); o.msgs_per_sec = 40; s.gz = GzNode()
        s.gz.subscribe(Pose_V, '/world/rear_test/dynamic_pose/info', s.on_pose, o)
        s.f = open(os.path.join(L, f'{TAG}_trace.csv'), 'w', newline=''); s.w = csv.writer(s.f)
        s.w.writerow('wall t phase x y yaw_deg vx vy branch speed_limit clear_m seen flags rear_cells left_cells width'.split())
        s.create_timer(0.02, s.odom); s.create_timer(0.1, s.tick)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_pose(s, msg):
        for p in msg.pose:
            if p.name == 'masqiller':
                q, a = p.orientation, p.position
                with s.lock:
                    s.p = (a.x, a.y, a.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                    s.tp = (msg.header.stamp.sec, msg.header.stamp.nsec)
                return

    def odom(s):
        with s.lock:
            p, tp = s.p, s.tp
        if p is None or tp == s.t_sent:
            return
        s.t_sent = tp; n = Time(seconds=tp[0], nanoseconds=tp[1]); t = n.nanoseconds * 1e-9; x, y, _, yaw = p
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

    def on_bt(s, m):
        d = json.loads(m.data); s.branch = d.get('branch', s.branch)
        s.events.append([round(s.now(), 2), s.phase, s.branch])

    def on_cells(s, m):
        n = m.width * m.height
        if not n:
            return
        a = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(n, m.point_step // 4)
        x, y, z = a[:, 0], a[:, 1], a[:, 2]
        s.box['rear'] = int(((np.abs(x + 0.8) < 0.15) & (np.abs(y) < 0.52) & (z > 0.07)).sum())
        s.box['left'] = int(((np.abs(x) < 0.52) & (np.abs(y - 0.9) < 0.15) & (z > 0.07)).sum())
        s.box['cells'] = n

    def on_lidar(s, m):
        if s.cloud_saved >= 1 or s.p is None:
            return
        n = m.width * m.height
        off = {f.name: f.offset for f in m.fields}
        raw = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], -1)
        np.savez(os.path.join(L, f'{TAG}_lidar.npz'), xyz=xyz, frame=m.header.frame_id, pose=np.array(s.p))
        s.cloud_saved += 1

    def gap(s, which):
        x, y = s.p[0], s.p[1]
        w = (s.st.get('measured') or [0.0])[0]
        if which == 'fwd':
            return 9.9                                         # free path (progress is x1 - x0)
        return round((x - HALF_L) - REAR_FACE, 3) if which == 'rev' else round(LEFT_FACE - (y + 0.353 + w), 3)

    def start(s, ph, t):
        x, y, _, yaw = s.p
        s.phase, s.t_ph = ph, t
        s.res[ph] = dict(x0=round(x, 3), y0=round(y, 3), yaw0=round(math.degrees(yaw), 2), min_gap=s.gap(ph), max_dyaw=0.0,
                         box_cells_start=dict(s.box), box_cells_max=0, branches=[], stop_gap=None, cpu0=mapper_cpu(),
                         wall0=time.time(), sim0=t, blind_seen=False, blocked_seen=False)
        goal = [[x - 2.0, y]] if ph == 'rev' else ([[x + 2.0, y]] if ph == 'fwd' else [[x, y + 2.0]])
        s.pg.publish(String(data=json.dumps(dict(waypoints=goal))))
        s.get_logger().info(f'phase {ph}: goal {goal}')

    def finish(s, ph, t, why):
        r = s.res[ph]; c1 = mapper_cpu()
        r.update(end=why, x1=round(s.p[0], 3), y1=round(s.p[1], 3), yaw1=round(math.degrees(s.p[3]), 2), gap_end=s.gap(ph),
                 sim_s=round(t - r['sim0'], 2), wall_s=round(time.time() - r['wall0'], 2),
                 contact=r['min_gap'] < 0.0)
        if r['cpu0'] is not None and c1 is not None:
            r['mapper_cpu_s'] = round(c1 - r['cpu0'], 2)
            r['mapper_cpu_pct_wall'] = round(100 * (c1 - r['cpu0']) / max(r['wall_s'], 1e-3), 1)
        r['rtf'] = round(r['sim_s'] / max(r['wall_s'], 1e-3), 3)
        r['mapper_stats'] = {k: s.mstats.get(k) for k in ('fuse_ms', 'layers_ms', 'clouds', 'frames', 'cells_known')}
        s.pc.publish(Twist())

    def tick(s):
        if s.p is None or not s.st:
            return
        t = s.now(); x, y, _, yaw = s.p
        if s.phase == 'wait':
            if s.t_ph is None:
                s.t_ph = t
            if 'no_map' not in s.st.get('flags', []) and t - s.t_ph > 6.0:
                s.start('rev', t)
            return
        if s.phase == 'done':
            return
        r = s.res[s.phase]
        g = s.gap(s.phase); r['min_gap'] = min(r['min_gap'], g)
        dyaw = abs(math.degrees(math.atan2(math.sin(yaw - math.radians(r['yaw0'])), math.cos(yaw - math.radians(r['yaw0'])))))
        r['max_dyaw'] = round(max(r['max_dyaw'], dyaw), 2)
        k = 'rear' if s.phase == 'rev' else 'left'
        r['box_cells_max'] = max(r['box_cells_max'], s.box.get(k, 0))
        fl = s.st.get('flags', [])
        r['blind_seen'] |= 'blind_ahead' in fl; r['blocked_seen'] |= 'path_blocked' in fl
        if s.branch and (not r['branches'] or r['branches'][-1] != s.branch):
            r['branches'].append(s.branch)
        if s.branch == 'path_blocked' and r['stop_gap'] is None:
            r['stop_gap'] = g
        cl = s.st.get('clear') or {}
        s.w.writerow([round(time.time() - s.w0, 2), round(t, 2), s.phase, round(x, 3), round(y, 3), round(math.degrees(yaw), 2),
                      round(s.tw[0], 3), round(s.tw[1], 3), s.branch, s.st.get('speed_limit'), cl.get('clear_m'), cl.get('seen'),
                      '|'.join(fl), s.box.get('rear'), s.box.get('left'), (s.st.get('measured') or [None])[0]]); s.f.flush()
        el = t - s.t_ph
        why = None
        if el > PHASE_S:
            why = 'timeout'
        elif s.branch in ('goal', 'failed') and el > 2.0:
            why = s.branch
        elif el > 8.0 and math.hypot(*s.tw[:2]) < 0.005 and s.branch == 'path_blocked' and el - r.get('t_block', el) > 4.0:
            why = 'blocked_stop'
        if s.branch == 'path_blocked':
            r.setdefault('t_block', el)
        if why:
            s.finish(s.phase, t, why)
            if s.phase == 'rev':
                s.start('side', t)
            elif s.phase == 'side' and os.environ.get('REAR_FWD', '1') == '1':
                s.start('fwd', t)
            else:
                s.phase = 'done'
                json.dump(dict(tag=TAG, res=s.res, events=s.events[-60:]), open(os.path.join(L, f'{TAG}_summary.json'), 'w'), indent=1)
                s.get_logger().info('done ' + json.dumps({k: {kk: v[kk] for kk in ('min_gap', 'contact', 'max_dyaw', 'box_cells_max', 'end')} for k, v in s.res.items()}))
                raise SystemExit


rclpy.init(); n = T()
try:
    rclpy.spin(n)
except (KeyboardInterrupt, SystemExit):
    pass
n.f.close()
