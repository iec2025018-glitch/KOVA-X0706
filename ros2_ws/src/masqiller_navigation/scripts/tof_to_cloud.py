#!/usr/bin/env python3
"""VL53L1X corner ToF beams -> obstacle and cliff point clouds for the costmaps and the collision monitor.

Subscribes : <prefix>/{fl,fr,bl,br}_obstacle, <prefix>/{fl,fr,bl,br}_cliff (sensor_msgs/LaserScan)
             Each sensor is a small multizone grid (h_count x v_count rays). The LaserScan holds either the
             full grid row by row (len = h*v) or a single row (len = h, taken as the centre row).
Publishes  : ~/obstacle_points -> /tof/obstacle_points (PointCloud2, target_frame)
                 obstacle-beam hits higher than obstacle_min_height above the local ground
                 (ground hits are dropped: the obstacle beams point 15 deg down and see the floor)
             ~/cliff_points -> /tof/cliff_points (PointCloud2, target_frame)
                 (also the <prefix>/{fl,fr,bl,br}_side drop sensors, change 66)
                 for every cliff-beam ray that sees no ground (no return, or a return more than cliff_drop
                 below the ground): the point where the ray crosses the ground plane, raised to
                 cliff_mark_height so costmap / collision-monitor height filters keep it. In the costmap it
                 goes to its own non-clearing obstacle layer: the edge stays lethal.

Ground plane: z of the wheel frames (TF) minus wheel_radius, so it follows ride height and suspension
without reading joint states. Works on the real robot unchanged (only topics/frames).
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

CORNERS = ['fl', 'fr', 'bl', 'br']


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def make_cloud(pts, frame, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(pts), True
    m.data = np.asarray(pts, dtype=np.float32).reshape(-1, 3).tobytes()
    return m


class TofToCloud(Node):
    def __init__(self):
        super().__init__('tof_to_cloud')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.prefix = p('topic_prefix', '/tof')
        self.frame = p('target_frame', 'base_footprint')
        self.v_min = p('vertical_min_angle', -0.2356)
        self.v_max = p('vertical_max_angle', 0.2356)
        self.v_count = int(p('vertical_count', 5))
        self.v_flip = p('vertical_flip', False)           # row 0 = top instead of bottom
        self.wheel_frames = p('wheel_frames', ['front_left_wheel', 'front_right_wheel',
                                               'rear_left_wheel', 'rear_right_wheel'])
        self.wheel_r = p('wheel_radius', 0.040)
        self.obs_min = p('obstacle_min_height', 0.04)     # above local ground
        self.obs_max = p('obstacle_max_height', 1.0)
        self.cliff_drop = p('cliff_drop', 0.05)           # m below ground = cliff
        self.cliff_min_rays = int(p('cliff_min_rays', 3))
        self.side_drop = p('side_drop', 0.08)             # side ToFs: judged against their own wheel (change 66)
        self.cliff_mark_z = p('cliff_mark_height', 0.10)  # above ground
        self.max_age = p('max_age', 0.3)                  # s, stale sensors are left out
        rate = p('publish_rate', 15.0)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.latest = {}      # topic -> (stamp_msg, points_in_target (N,3), kind, hit_mask, ray_dirs)
        self.dirs_cache = {}
        self.tf_cache = {}
        self.ground_z = 0.0
        self.plane = None
        self.pub_obs = self.create_publisher(PointCloud2, '~/obstacle_points', 10)
        self.pub_cliff = self.create_publisher(PointCloud2, '~/cliff_points', 10)
        for c in CORNERS:
            for kind in ('obstacle', 'cliff', 'side'):
                topic = f'{self.prefix}/{c}_{kind}'
                self.create_subscription(LaserScan, topic, lambda m, t=topic, k=kind: self.on_scan(m, t, k),
                                         qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.publish)
        self.create_timer(0.2, self.update_ground)

    def lookup(self, frame):
        # sensor / wheel frames move relative to base_footprint only with the width, lift and suspension
        # joints (slow), so the latest transform is used, cached for 0.1 s (8 sensors x 30 Hz)
        now = self.get_clock().now()
        c = self.tf_cache.get(frame)
        if c is not None and (now - c[0]).nanoseconds < 1e8:
            return c[1]
        try:
            tf = self.tf_buf.lookup_transform(self.frame, frame, Time())
        except Exception as e:
            self.get_logger().warning(f'TF {frame} -> {self.frame}: {e}', throttle_duration_sec=2.0)
            return None
        t = tf.transform.translation
        out = quat_to_mat(tf.transform.rotation), np.array([t.x, t.y, t.z])
        self.tf_cache[frame] = (now, out)
        return out

    def update_ground(self):
        zs, pts = [], []
        for f in self.wheel_frames:
            tr = self.lookup(f)
            if tr is not None:
                zs.append(tr[1][2] - self.wheel_r)
                pts.append((tr[1][0], tr[1][1], zs[-1]))
        if zs:
            self.ground_z = float(np.mean(zs))
        if len(pts) == 4:                                # plane through the wheel contacts (side drop sensors)
            a = np.array(pts)
            self.plane = np.linalg.lstsq(np.c_[a[:, :2], np.ones(4)], a[:, 2], rcond=None)[0]

    def ray_dirs(self, m):
        n = len(m.ranges)
        h = max(1, int(round((m.angle_max - m.angle_min) / m.angle_increment)) + 1) if m.angle_increment else 1
        key = (n, h, m.angle_min, m.angle_max)
        if key not in self.dirs_cache:
            ha = np.linspace(m.angle_min, m.angle_max, h)
            if n == h * self.v_count:
                va = np.linspace(self.v_min, self.v_max, self.v_count)
                if self.v_flip:
                    va = va[::-1]
            else:            # one row: the centre one
                va = np.zeros(max(1, n // h))
            V, H = np.meshgrid(va, ha, indexing='ij')
            d = np.stack([np.cos(V) * np.cos(H), np.cos(V) * np.sin(H), np.sin(V)], axis=-1).reshape(-1, 3)[:n]
            self.dirs_cache[key] = d
        return self.dirs_cache[key]

    def on_scan(self, m, topic, kind):
        tr = self.lookup(m.header.frame_id)
        if tr is None:
            return
        R, t = tr
        d = self.ray_dirs(m) @ R.T                       # ray directions in target frame
        r = np.asarray(m.ranges, dtype=np.float64)
        hit = np.isfinite(r) & (r >= m.range_min) & (r < m.range_max)
        self.latest[topic] = (m.header.stamp, t, d, r, hit, kind)

    def publish(self):
        now = self.get_clock().now()
        g = self.ground_z
        obs, cliff, newest = [], [], None
        for topic, (stamp, o, d, r, hit, kind) in self.latest.items():
            if (now - Time.from_msg(stamp)).nanoseconds * 1e-9 > self.max_age:
                continue
            if newest is None or Time.from_msg(stamp) > Time.from_msg(newest):
                newest = stamp
            pts = o + d * np.where(hit, r, 0.0)[:, None]
            if kind == 'obstacle':
                z = pts[:, 2] - g
                sel = hit & (z >= self.obs_min) & (z <= self.obs_max)
                obs.extend(pts[sel].tolist())
            else:
                gk, drop = g, self.cliff_drop
                if kind == 'side':                       # ground under the hit: right on side slopes too
                    drop = self.side_drop
                    if self.plane is not None:
                        gk = self.plane[0] * pts[:, 0] + self.plane[1] * pts[:, 1] + self.plane[2]
                down = d[:, 2] < -0.1
                gone = down & (~hit | (pts[:, 2] < gk - drop))
                if gone.sum() >= self.cliff_min_rays:
                    gz = gk[gone] if np.ndim(gk) else gk
                    s = (gz - o[2]) / d[gone, 2]              # where the ray crosses the ground plane
                    q = o + d[gone] * s[:, None]
                    q[:, 2] = g + self.cliff_mark_z
                    cliff.extend(q.tolist())
        stamp = newest if newest is not None else now.to_msg()
        self.pub_obs.publish(make_cloud(obs, self.frame, stamp))
        self.pub_cliff.publish(make_cloud(cliff, self.frame, stamp))


def main():
    rclpy.init()
    n = TofToCloud()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
