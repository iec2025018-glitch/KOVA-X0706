#!/usr/bin/env python3
"""RoboTerrain metrics collector for the swerve rig (Suite B, swerve_sim_env).

Port of RoboTerrain's metric logging (Apache-2.0, Jack Vice):
  * ros2_ws/src/rover_metrics/rover_metrics/metrics_node.py        (TC, smoothness, clearance, VORT)
  * ros2_ws/src/rover_metrics/nav2_lidar_metrics_collector.py      (goals, success/fail, actor distances)
  * ros2_ws/src/rover_metrics/metrics_collection_scripts/{inspect,island}_metrics_collector.py
  * metrics_analyzer/data/episode_logs/success-rate-calculator-tested.py (episode validity)
folded into one ROS 2 node that runs against the swerve rig.

Inputs (all optional except a pose source):
  /ground_truth/odom  nav_msgs/Odometry, world frame (rig's OdometryPublisher, bridged)  [pose_source=ground_truth]
  /odom               nav_msgs/Odometry from swerve_kinematics.py, spawn-relative          [pose_source=odom]
  /imu                sensor_msgs/Imu          -> roughness (|a| > 15 m/s^2), VORT
  /scan               sensor_msgs/LaserScan    -> upstream collision count (min range < 0.2 m), clearance
  /contact/body       ros_gz_interfaces/Contacts -> chassis contact events (not in upstream)
  /<actor>/pose       geometry_msgs/Pose       -> actor distances (from gz-sim-rt-actor-pose-publisher-system)
Outputs:
  /goal_pose          geometry_msgs/PoseStamped (goal_mode=random), like upstream, for whatever navigates
  /rt_metrics/events  std_msgs/String ("episode_start", "goal_reached", "timeout", "flipped", ...)
  CSV files in ~/swerve_metrics/roboterrain/ :
    <world>_<stamp>_steps.csv     1 Hz rows (upstream nav2 collector columns + extras)
    <world>_<stamp>_episodes.csv  one row per goal episode
    <world>_<stamp>_summary.csv   SR, TC, MTT, TR, VORT, ... (rewritten after every episode and on exit)

Parameters: world (worlds.yaml key, required), pose_source, goal_mode (random|none), goal_frame
(odom|world), duration_min, respawn_on_fail, seed, output_dir, robot_name, topic names.
"""
import csv
import math
import os
import random
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

try:
    from ros_gz_interfaces.msg import Contacts
except ImportError:  # contact events are optional
    Contacts = None


def package_root():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('swerve_sim_env'))
    except Exception:
        return Path(__file__).resolve().parents[2]  # source tree: scripts/roboterrain/<this>


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def roll_pitch(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def fmt(v, nd=2):
    return 'nan' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.{nd}f}'


class Collector(Node):
    def __init__(self):
        super().__init__('rt_metrics_collector')
        p = self.declare_parameter
        self.world = p('world', '').value
        pose_source = p('pose_source', 'ground_truth').value
        gt_topic = p('ground_truth_topic', '/ground_truth/odom').value
        odom_topic = p('odom_topic', '/odom').value
        imu_topic = p('imu_topic', '/imu').value
        scan_topic = p('scan_topic', '/scan').value
        contact_topic = p('contact_topic', '/contact/body').value
        goal_topic = p('goal_topic', '/goal_pose').value
        self.goal_mode = p('goal_mode', 'random').value
        self.goal_frame = p('goal_frame', 'odom').value
        duration = p('duration_min', -1.0).value
        self.respawn_on_fail = p('respawn_on_fail', True).value
        self.robot_name = p('robot_name', 'swerve_rig').value
        seed = p('seed', 0).value
        out_dir = Path(os.path.expanduser(p('output_dir', '~/swerve_metrics/roboterrain').value))

        root = package_root()
        worlds = yaml.safe_load((root / 'config/roboterrain/worlds.yaml').read_text())
        mcfg = yaml.safe_load((root / 'config/roboterrain/metrics.yaml').read_text())
        if self.world not in worlds:
            raise SystemExit(f'rt_metrics_collector: parameter world must be one of {sorted(worlds)}')
        w = worlds[self.world]
        self.world_name = w['world_name']
        s = w['spawn']
        self.spawn = (float(s['x']), float(s['y']), float(s['z']), float(s.get('yaw', 0.0)))
        c = dict(mcfg.get('defaults', {}))
        c.update(mcfg.get(self.world, {}) or {})
        self.cfg = c
        self.duration_s = (duration if duration > 0 else float(c['total_duration_min'])) * 60.0
        self.rng = random.Random(seed)
        self.actor_topics = dict(c.get('actor_topics') or {})

        # ---- state
        self.xy = None
        self.z = None
        self.roll = self.pitch = 0.0
        self.speed = 0.0
        self.actor_xy = {a: None for a in self.actor_topics}
        self.last_acc = None
        self.rough = False
        self.scan_min = None
        self.scan_seen = False
        self.imu_seen = False
        self.contact_seen = False
        self.in_scan_collision = False
        self.in_body_contact = False
        self.tc_scan_msgs = 0          # upstream TC: number of scans with min range < threshold
        self.collision_events = 0      # rising edges of the above
        self.body_contact_events = 0   # rising edges of chassis contact
        self.smoothness_sum = 0.0      # upstream: sum(|a| + |w|) over IMU messages
        self.vort_sum = 0.0
        self.vort_n = 0
        self.speed_n = 0
        self.path_len = 0.0
        self.prev_xy_path = None
        # episodes
        self.goal = None
        self.ep = 0
        self.ep_start = None
        self.ep_start_xy = None
        self.ep_path0 = 0.0
        self.ep_coll0 = 0
        self.succeeded = 0
        self.failed = 0
        self.invalid = 0
        self.success_times = []
        self.success_rates = []
        self.t0 = None
        self.next_log = None
        self.step = 0
        self.last_log_xy = None
        self.last_log_t = None
        self.respawn_until = 0.0
        self.done = False

        # ---- io
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        base = out_dir / f'{self.world}_{stamp}'
        self.steps_path = Path(f'{base}_steps.csv')
        self.ep_path = Path(f'{base}_episodes.csv')
        self.summary_path = Path(f'{base}_summary.csv')
        self.steps_f = open(self.steps_path, 'w', newline='')
        self.steps = csv.writer(self.steps_f)
        actors = sorted(self.actor_topics)
        self.steps.writerow(['step', 'time_s', 'robot_x', 'robot_y', 'robot_z', 'speed_mps']
                            + [f'{a}_dist' for a in actors]
                            + ['dmin', 'goals_count', 'goals_failed', 'roll_deg', 'pitch_deg',
                               'imu_acc_mps2', 'is_rough', 'scan_min_m', 'tc_scan_msgs',
                               'collision_events', 'body_contact_events', 'distance_m'])
        self.ep_f = open(self.ep_path, 'w', newline='')
        self.eps = csv.writer(self.ep_f)
        self.eps.writerow(['episode', 'start_s', 'end_s', 'duration_s', 'outcome', 'goal_x', 'goal_y',
                           'start_x', 'start_y', 'straight_dist_m', 'path_len_m', 'collision_events'])

        # ---- ROS
        if pose_source == 'ground_truth':
            self.create_subscription(Odometry, gt_topic, self.on_gt, 20)
        else:
            self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        if Contacts is not None and contact_topic:
            self.create_subscription(Contacts, contact_topic, self.on_contact, 20)
        for a, t in self.actor_topics.items():
            self.create_subscription(Pose, t, lambda m, a=a: self.on_actor(a, m), 10)
        self.goal_pub = self.create_publisher(PoseStamped, goal_topic, 10)
        self.event_pub = self.create_publisher(String, '/rt_metrics/events', 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'world={self.world} (gz world "{self.world_name}"), pose={pose_source}, goals={self.goal_mode}, '
            f'duration={self.duration_s / 60:.1f} min, writing {base}_*.csv')

    # ------------------------------------------------------------ callbacks
    def set_pose(self, x, y, z, q, twist=None):
        if self.xy is not None:
            if self.prev_xy_path is not None:
                d = math.hypot(x - self.prev_xy_path[0], y - self.prev_xy_path[1])
                if d < 0.5:  # upstream distance_threshold: ignore jumps (respawn)
                    self.path_len += d
            self.prev_xy_path = (x, y)
        else:
            self.prev_xy_path = (x, y)
        self.xy = (x, y)
        self.z = z
        self.roll, self.pitch = roll_pitch(q)
        if twist is not None:
            self.speed = math.sqrt(twist.linear.x ** 2 + twist.linear.y ** 2 + twist.linear.z ** 2)
            if self.imu_seen:
                self.speed_n += 1
                if self.rough:
                    self.vort_sum += self.speed
                    self.vort_n += 1

    def on_gt(self, m):
        pp = m.pose.pose
        self.set_pose(pp.position.x, pp.position.y, pp.position.z, pp.orientation, m.twist.twist)

    def on_odom(self, m):
        sx, sy, sz, syaw = self.spawn
        ox, oy = m.pose.pose.position.x, m.pose.pose.position.y
        x = sx + ox * math.cos(syaw) - oy * math.sin(syaw)
        y = sy + ox * math.sin(syaw) + oy * math.cos(syaw)
        self.set_pose(x, y, sz + m.pose.pose.position.z, m.pose.pose.orientation, m.twist.twist)

    def on_imu(self, m):
        a, w = m.linear_acceleration, m.angular_velocity
        acc = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
        self.imu_seen = True
        self.last_acc = acc
        self.rough = acc > float(self.cfg['rough_accel_mps2'])
        if self.t0 is not None:
            self.smoothness_sum += acc + math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2)

    def on_scan(self, m):
        r = [v for v in m.ranges if math.isfinite(v) and m.range_min <= v <= m.range_max]
        self.scan_seen = True
        self.scan_min = min(r) if r else None
        hit = self.scan_min is not None and self.scan_min < float(self.cfg['collision_range_m'])
        if self.t0 is not None and hit:
            self.tc_scan_msgs += 1
            if not self.in_scan_collision:
                self.collision_events += 1
        self.in_scan_collision = hit

    def on_contact(self, m):
        self.contact_seen = True
        touching = len(m.contacts) > 0
        if self.t0 is not None and touching and not self.in_body_contact:
            self.body_contact_events += 1
        self.in_body_contact = touching

    def on_actor(self, a, m):
        self.actor_xy[a] = (m.position.x, m.position.y)

    # ------------------------------------------------------------ episodes
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text):
        self.event_pub.publish(String(data=text))

    def new_goal(self, now):
        c = self.cfg
        if c.get('goals'):
            g = tuple(self.rng.choice(c['goals']))
        elif 'goal_x_range' in c:
            g = (self.rng.uniform(*c['goal_x_range']), self.rng.uniform(*c['goal_y_range']))
        else:
            return
        self.goal = g
        self.ep += 1
        self.ep_start = now
        self.ep_start_xy = self.xy
        self.ep_path0 = self.path_len
        self.ep_coll0 = self.collision_events + self.body_contact_events
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        gx, gy = g
        if self.goal_frame == 'odom':  # odom frame starts at the spawn pose
            sx, sy, _, syaw = self.spawn
            dx, dy = gx - sx, gy - sy
            gx, gy = dx * math.cos(syaw) + dy * math.sin(syaw), -dx * math.sin(syaw) + dy * math.cos(syaw)
        msg.header.frame_id = self.goal_frame
        msg.pose.position.x, msg.pose.position.y = gx, gy
        yaw = self.rng.uniform(-math.pi, math.pi)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(msg)
        self.event(f'episode_start {self.ep} goal {g[0]:.2f} {g[1]:.2f}')
        self.get_logger().info(f'episode {self.ep}: goal ({g[0]:.2f}, {g[1]:.2f}) world frame')

    def end_episode(self, now, outcome):
        dur = now - self.ep_start
        sx, sy = self.ep_start_xy if self.ep_start_xy else (float('nan'), float('nan'))
        straight = math.hypot(self.goal[0] - sx, self.goal[1] - sy)
        if outcome == 'goal_reached':
            if dur >= float(self.cfg['min_episode_s']):
                self.succeeded += 1
                self.success_times.append(dur)
                self.success_rates.append(straight / dur)
            else:
                outcome = 'invalid_short'
                self.invalid += 1
        else:
            self.failed += 1
        self.eps.writerow([self.ep, fmt(self.ep_start - self.t0), fmt(now - self.t0), fmt(dur), outcome,
                           fmt(self.goal[0]), fmt(self.goal[1]), fmt(sx), fmt(sy), fmt(straight),
                           fmt(self.path_len - self.ep_path0),
                           self.collision_events + self.body_contact_events - self.ep_coll0])
        self.ep_f.flush()
        self.event(f'{outcome} {self.ep}')
        self.get_logger().info(f'episode {self.ep}: {outcome} after {dur:.1f} s '
                               f'(ok {self.succeeded}, failed {self.failed})')
        self.goal = None
        self.write_summary(now)

    def respawn(self, now):
        if not self.respawn_on_fail:
            return
        x, y, z, yaw = self.spawn
        req = (f'name: "{self.robot_name}" position: {{x: {x} y: {y} z: {z}}} '
               f'orientation: {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        subprocess.Popen(['gz', 'service', '-s', f'/world/{self.world_name}/set_pose',
                          '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                          '--timeout', '2000', '--req', req],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.respawn_until = now + 3.0
        self.prev_xy_path = None

    # ------------------------------------------------------------ loop
    def tick(self):
        now = self.now()
        if now <= 0.0 or self.xy is None or self.done:
            return
        if self.t0 is None:
            self.t0 = now
            self.next_log = now + 1.0
        if now - self.t0 >= self.duration_s:
            self.finish()
            return
        c = self.cfg
        if self.goal_mode == 'random' and self.goal is None and now >= self.respawn_until:
            self.new_goal(now)
        if self.goal is not None and now >= self.respawn_until:
            flip = float(c['flip_threshold_rad'])
            if abs(self.roll) > flip or abs(self.pitch) > flip:
                self.end_episode(now, 'flipped')
                self.respawn(now)
            elif math.hypot(self.xy[0] - self.goal[0], self.xy[1] - self.goal[1]) < float(c['goal_threshold']):
                self.end_episode(now, 'goal_reached')
            elif now - self.ep_start > float(c['goal_timeout_sec']):
                self.end_episode(now, 'timeout')
                self.respawn(now)
        if now >= self.next_log:
            self.log_row(now)
            self.next_log += 1.0
            if now > self.next_log + 5.0:  # sim time jumped
                self.next_log = now + 1.0

    def log_row(self, now):
        self.step += 1
        t = now - self.t0
        speed = float('nan')
        if self.last_log_xy is not None and t > self.last_log_t:
            speed = math.hypot(self.xy[0] - self.last_log_xy[0], self.xy[1] - self.last_log_xy[1]) / (t - self.last_log_t)
        dists = {}
        for a in sorted(self.actor_xy):
            p = self.actor_xy[a]
            dists[a] = None if p is None else math.hypot(self.xy[0] - p[0], self.xy[1] - p[1])
        valid = [d for d in dists.values() if d is not None]
        dmin = min(valid) if valid else None
        self.steps.writerow([self.step, fmt(t), fmt(self.xy[0]), fmt(self.xy[1]), fmt(self.z), fmt(speed)]
                            + [fmt(dists[a]) for a in sorted(dists)]
                            + [fmt(dmin), self.succeeded, self.failed, fmt(math.degrees(self.roll), 1),
                               fmt(math.degrees(self.pitch), 1), fmt(self.last_acc), int(self.rough),
                               fmt(self.scan_min), self.tc_scan_msgs, self.collision_events,
                               self.body_contact_events, fmt(self.path_len)])
        self.steps_f.flush()
        self.last_log_xy = self.xy
        self.last_log_t = t

    def write_summary(self, now):
        elapsed = (now - self.t0) if self.t0 is not None else 0.0
        valid = self.succeeded + self.failed
        rows = [
            ('world', self.world), ('gz_world', self.world_name), ('elapsed_sim_s', fmt(elapsed, 1)),
            ('episodes_valid', valid), ('episodes_succeeded', self.succeeded), ('episodes_failed', self.failed),
            ('episodes_invalid_short', self.invalid),
            ('SR_success_rate_pct', fmt(100.0 * self.succeeded / valid) if valid else 'nan'),
            ('TC_total_collisions_scan_msgs', self.tc_scan_msgs if self.scan_seen else 'nan'),
            ('collision_events_scan', self.collision_events if self.scan_seen else 'nan'),
            # gz contact sensors publish only while touching: no message = no contact
            ('body_contact_events', self.body_contact_events),
            ('MTT_mean_time_to_traverse_s',
             fmt(sum(self.success_times) / len(self.success_times)) if self.success_times else 'nan'),
            ('TR_traverse_rate_mps',
             fmt(sum(self.success_rates) / len(self.success_rates), 3) if self.success_rates else 'nan'),
            ('VORT_mean_speed_on_rough_mps', fmt(self.vort_sum / self.vort_n, 3) if self.vort_n else 'nan'),
            ('rough_fraction', fmt(self.vort_n / self.speed_n, 4) if self.speed_n else 'nan'),
            ('smoothness_sum', fmt(self.smoothness_sum, 1) if self.imu_seen else 'nan'),
            ('distance_travelled_m', fmt(self.path_len)),
        ]
        with open(self.summary_path, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['metric', 'value'])
            wr.writerows(rows)

    def finish(self):
        if self.done:
            return
        self.done = True
        self.write_summary(self.now())
        self.steps_f.close()
        self.ep_f.close()
        print(f'rt_metrics_collector: wrote {self.steps_path}, {self.ep_path}, {self.summary_path}', flush=True)


def main():
    rclpy.init()
    node = Collector()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass  # Ctrl-C / launch shutdown: the context may already be gone
    finally:
        node.finish()
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
