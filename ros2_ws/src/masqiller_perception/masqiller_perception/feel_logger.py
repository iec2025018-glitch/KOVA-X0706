#!/usr/bin/env python3
"""Stage E2 self-supervision logger: what the robot FELT on a piece of ground + what that ground LOOKED like.

Every window_m of travel (or window_s) one record is written with
  imu     vibration: RMS of the mean-removed acceleration (3-axis and z) and of the roll/pitch rate
  slip    per wheel: wheel surface speed (omega * r along the steering direction) against the EKF velocity of
          the body at that wheel: longitudinal slip ratio and lateral drift speed
  spring  per corner suspension joint: mean, std and range of the deflection in the window
and the ground point the robot centre crossed. That point is projected back into camera frames taken EARLIER
(when it lay 0.7-3 m ahead, i.e. what the classifier saw before driving over it); up to two image patches
(patch_px square, centred on it) are saved with their range and, if a model is present, the classifier's
prediction. Real-robot sessions can then relabel or fine-tune the classifier (felt-mu / traversability targets).

Output: <out_dir>/<session>/meta.json, records.jsonl (one JSON object per line), patches/<rec>_<k>.png
"""
import collections
import json
import math
import os
import pathlib
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from tf2_ros import Buffer, TransformListener

from .terrain_node import img_to_rgb, quat_to_rot

WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def pose_mat(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


class FeelLogger(Node):
    def __init__(self):
        super().__init__('feel_logger')
        p = self.declare_parameter
        self.imu_topic = p('imu_topic', '/imu/data').value
        self.odom_topic = p('odom_topic', '/odometry/filtered').value
        self.image_topic = p('image_topic', '/camera/image_raw').value
        self.info_topic = p('camera_info_topic', '/camera/camera_info').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.wheel_radius = p('wheel_radius', 0.040).value
        self.window_m = p('window_m', 0.25).value
        self.window_s = p('window_s', 2.0).value
        self.frame_period = p('frame_period', 0.25).value
        self.patch_px = int(p('patch_px', 48).value)
        self.min_speed = p('min_speed', 0.03).value
        self.max_records = int(p('max_records', 200000).value)
        out = p('out_dir', str(pathlib.Path.home() / '.ros' / 'feel_log')).value
        sess = p('session', time.strftime('%Y%m%d_%H%M%S')).value
        self.dir = pathlib.Path(out) / sess
        (self.dir / 'patches').mkdir(parents=True, exist_ok=True)
        self.clf = None
        model_dir = p('model_dir', '').value
        if model_dir or p('classify', True).value:
            try:
                from ament_index_python.packages import get_package_share_directory
                from .terrain_model import TerrainClassifier
                md = model_dir or get_package_share_directory('masqiller_perception') + '/models'
                self.clf = TerrainClassifier(f'{md}/terrain_rtrees_rgb.yml.gz', f'{md}/terrain_model.json')
            except Exception as e:                                       # noqa: BLE001
                self.get_logger().warning(f'no classifier ({e}): patches are logged without predictions')
        self.tf_buf = Buffer()
        self.tf_l = TransformListener(self.tf_buf, self)
        self.imu = collections.deque(maxlen=4000)            # (t, ax, ay, az, gx, gy)
        self.js = collections.deque(maxlen=4000)             # (t, dict name -> (pos, vel))
        self.odom = collections.deque(maxlen=4000)           # (t, T_odom_base 4x4, v(3), w(3))
        self.frames = collections.deque(maxlen=int(p('frame_buffer', 60).value))   # (t, rgb, T_odom_cam)
        self.K = None
        self.T_bc = None
        self.last_frame_t = -1e9
        self.win_start = None
        self.n_rec = 0
        self.f_rec = open(self.dir / 'records.jsonl', 'a')
        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 50)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.meta_written = False
        self.get_logger().info(f'logging to {self.dir}')

    @staticmethod
    def stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_imu(self, m):
        a, g = m.linear_acceleration, m.angular_velocity
        self.imu.append((self.stamp(m.header), a.x, a.y, a.z, g.x, g.y))

    def on_js(self, m):
        d = {n: (m.position[i] if i < len(m.position) else 0.0, m.velocity[i] if i < len(m.velocity) else 0.0)
             for i, n in enumerate(m.name)}
        self.js.append((self.stamp(m.header), d))

    def odom_at(self, t):
        if not self.odom:
            return None
        ts = np.array([o[0] for o in self.odom])
        k = int(np.argmin(np.abs(ts - t)))
        return self.odom[k] if abs(ts[k] - t) < 0.2 else None

    def on_image(self, m):
        t = self.stamp(m.header)
        if self.K is None or t - self.last_frame_t < self.frame_period:
            return
        if self.T_bc is None:
            try:
                tf = self.tf_buf.lookup_transform(self.base_frame, m.header.frame_id, rclpy.time.Time())
            except Exception:                                            # noqa: BLE001
                return
            self.T_bc = pose_mat(tf.transform.translation, tf.transform.rotation)
        o = self.odom_at(t)
        if o is None:
            return
        self.last_frame_t = t
        self.frames.append((t, img_to_rgb(m).copy(), o[1] @ self.T_bc))
        if not self.meta_written:
            json.dump(dict(image_topic=self.image_topic, imu_topic=self.imu_topic, odom_topic=self.odom_topic,
                           base_frame=self.base_frame, K=self.K, T_base_cam=self.T_bc.tolist(),
                           wheel_radius=self.wheel_radius, window_m=self.window_m, patch_px=self.patch_px,
                           classes=None if self.clf is None else self.clf.meta['names'],
                           format='records.jsonl: one record per window; patches/<rec>_<k>.png (RGB, patch_px square)'),
                      open(self.dir / 'meta.json', 'w'), indent=1)
            self.meta_written = True

    def on_odom(self, m):
        t = self.stamp(m.header)
        T = pose_mat(m.pose.pose.position, m.pose.pose.orientation)
        v, w = m.twist.twist.linear, m.twist.twist.angular
        self.odom.append((t, T, np.array([v.x, v.y, v.z]), np.array([w.x, w.y, w.z])))
        if self.win_start is None:
            self.win_start = (t, T[:3, 3].copy(), 0.0)
            self.path_len, self.last_pos = 0.0, T[:3, 3].copy()
            return
        self.path_len += float(np.linalg.norm(T[:2, 3] - self.last_pos[:2]))
        self.last_pos = T[:3, 3].copy()
        t0, p0, d0 = self.win_start
        if self.path_len - d0 >= self.window_m or t - t0 >= self.window_s:
            self.close_window(t0, t, d0)
            self.win_start = (t, T[:3, 3].copy(), self.path_len)

    # ------------------------------------------------------------------------------------------------
    def wheel_xy(self, w):
        try:
            tf = self.tf_buf.lookup_transform(self.base_frame, f'{w}_wheel', rclpy.time.Time())
            return np.array([tf.transform.translation.x, tf.transform.translation.y])
        except Exception:                                                # noqa: BLE001
            return None

    def close_window(self, t0, t1, d0):
        if self.n_rec >= self.max_records:
            return
        dist = self.path_len - d0
        speed = dist / max(t1 - t0, 1e-3)
        rec = dict(t0=t0, t1=t1, dist=round(dist, 4), travel=round(self.path_len, 3), speed=round(speed, 4))
        od = [o for o in self.odom if t0 <= o[0] <= t1]
        mid = od[len(od) // 2] if od else self.odom[-1]
        T = mid[1]
        rec['pose'] = dict(x=round(T[0, 3], 3), y=round(T[1, 3], 3), z=round(T[2, 3], 3),
                           yaw=round(math.atan2(T[1, 0], T[0, 0]), 4))
        im = np.array([i for i in self.imu if t0 <= i[0] <= t1])
        if len(im) > 5:
            acc = im[:, 1:4] - im[:, 1:4].mean(0)
            rec['imu'] = dict(acc_rms=round(float(np.sqrt((acc ** 2).sum(1).mean())), 4),
                              acc_z_rms=round(float(np.sqrt((acc[:, 2] ** 2).mean())), 4),
                              gyro_rp_rms=round(float(np.sqrt((im[:, 4:6] ** 2).sum(1).mean())), 4), n=len(im))
        js = [j for j in self.js if t0 <= j[0] <= t1]
        if js and od:
            slip, spring = {}, {}
            v_b, w_b = np.mean([o[2] for o in od], 0), np.mean([o[3] for o in od], 0)
            for w in WHEELS:
                sus = [j[1][f'{w}_suspension_joint'][0] for j in js if f'{w}_suspension_joint' in j[1]]
                if sus:
                    s = np.array(sus)
                    spring[w] = dict(mean=round(float(s.mean()), 5), std=round(float(s.std()), 5),
                                     range=round(float(s.max() - s.min()), 5))
                om = [j[1][f'{w}_wheel_joint'][1] for j in js if f'{w}_wheel_joint' in j[1]]
                de = [j[1][f'{w}_steer_joint'][0] for j in js if f'{w}_steer_joint' in j[1]]
                xy = self.wheel_xy(w)
                if om and de and xy is not None:
                    d_ = float(np.mean(de))
                    dirv = np.array([math.cos(d_), math.sin(d_)])
                    v_wheel = float(np.mean(om)) * self.wheel_radius                 # along dirv
                    v_g = v_b[:2] + w_b[2] * np.array([-xy[1], xy[0]])              # body velocity at the wheel
                    v_long = float(v_g @ dirv)
                    v_lat = float(v_g @ np.array([-dirv[1], dirv[0]]))
                    den = max(abs(v_wheel), abs(v_long), self.min_speed)
                    slip[w] = dict(long=round((v_wheel - v_long) / den, 4), lat_mps=round(v_lat, 4),
                                   v_wheel=round(v_wheel, 4), v_ground=round(v_long, 4))
            if slip:
                rec['slip'] = slip
                rec['slip_mean_abs'] = round(float(np.mean([abs(s['long']) for s in slip.values()])), 4)
            if spring:
                rec['spring'] = spring
        rec['patches'] = self.link_patches(T[:3, 3], t0)
        self.f_rec.write(json.dumps(rec) + '\n')
        self.f_rec.flush()
        self.n_rec += 1
        if self.n_rec % 20 == 0:
            self.get_logger().info(f'{self.n_rec} records, {self.path_len:.1f} m')

    def link_patches(self, p_odom, t_before):
        """Patches of the ground point p_odom in earlier frames where it lay 0.7-3 m ahead."""
        if self.K is None:
            return []
        fx, fy, cx, cy = self.K
        cands = []
        for k, (t, rgb, T_oc) in enumerate(self.frames):
            if t >= t_before:
                break
            pc = np.linalg.inv(T_oc) @ np.append(p_odom, 1.0)
            z = pc[2]
            if not (0.7 < z < 3.0):
                continue
            u, v = fx * pc[0] / z + cx, fy * pc[1] / z + cy
            h = self.patch_px // 2
            if h <= u < rgb.shape[1] - h and h <= v < rgb.shape[0] - h:
                cands.append((abs(np.linalg.norm(pc[:3]) - 1.3), k, u, v, float(np.linalg.norm(pc[:3]))))
        out = []
        cands.sort()
        picks = cands[:1] + ([max(cands[1:], key=lambda c: c[4])] if len(cands) > 1 else [])
        for j, (_, k, u, v, rng) in enumerate(picks):
            t, rgb, _ = self.frames[k]
            h = self.patch_px // 2
            crop = rgb[int(v) - h:int(v) + h, int(u) - h:int(u) + h]
            fn = f'patches/{self.n_rec:06d}_{j}.png'
            cv2.imwrite(str(self.dir / fn), cv2.cvtColor(crop, cv2.COLOR_RGB2BGR))
            e = dict(file=fn, t_img=round(t, 3), u=round(u, 1), v=round(v, 1), range=round(rng, 3))
            if self.clf is not None:
                e['pred'] = self.predict(crop, rng)
            out.append(e)
        return out

    def predict(self, crop, rng):
        from . import features as F
        c = self.clf
        P, fp = c.P, c.full_p
        o = (crop.shape[0] - fp) // 2
        s = crop[o:o + fp, o:o + fp]                                 # the model's patch footprint (full_p px)
        s = cv2.resize(s, (P, P), interpolation=cv2.INTER_AREA) if P != fp else s
        X = F.patch_features(s, P, 0, np.full((1, 1), math.log(rng), np.float32))[0, 0]
        v = c.model.getVotes(X[None].astype(np.float32), 0)
        probs = np.zeros(c.nc)
        probs[v[0].astype(int)] = v[1]
        probs /= max(probs.sum(), 1)
        return dict(cls=c.meta['names'][int(probs.argmax())], probs=probs.round(3).tolist())

    def destroy_node(self):
        self.f_rec.close()
        super().destroy_node()


def main():
    rclpy.init()
    n = FeelLogger()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
