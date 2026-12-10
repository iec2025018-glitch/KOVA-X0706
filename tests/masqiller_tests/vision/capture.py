#!/usr/bin/env python3
"""Capture the labelled terrain dataset from the running Yosemite sim (run inside vision_harness.sh).

For every pose in locations.json: teleport masqiller (gz set_pose, z on the ground, roll/pitch from the terrain),
randomise the sun (direction, intensity, tint: time of day), let it settle, then grab the D435i colour image
(/camera/image), the depth image (/camera/rgbd/depth_image, 87 deg imager) and the robot's world pose.

Per-pixel ground truth: every colour pixel is back-projected with the depth (resampled from the depth imager; both
imagers share the optical centre) and the camera pose to a world point, which is looked up in the EXACT visual class
map of the near-ground meshes (label_map.npz). Pixels without depth (sky, > 9.5 m), points more than 0.6 m above the
ground (trunks, crowns, shrubs, boulders) or below it are 255 (ignore).

Writes dataset/frames/<id>_rgb.jpg, <id>_label.png, <id>_depth.png (uint16 mm, resampled to the colour camera's pixels)
and <id>.json. Re-running skips frames already on disk.
  python3 capture.py [--limit N] [--settle 1.2]
"""
import argparse
import json
import math
import os
import pathlib
import threading
import time

import cv2
import numpy as np
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.camera_info_pb2 import CameraInfo
from gz.msgs.image_pb2 import Image
from gz.msgs.light_pb2 import Light
from gz.msgs.pose_pb2 import Pose
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node

from plan_locations import LabelMap

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / 'dataset' / 'frames'
# base_footprint (model frame) -> camera_link. sensor_mount v2 (URDF default since 11 Dec 01:57): x 0.214974,
# z 0.12 + 0.386315, pitch 30 deg (v1 was x 0.102474, pitch 15 deg). Checked against the running sim's TF
# (base_footprint -> camera_optical_frame) and a ground-plane fit of the depth. Override: VISION_CAM="x z pitch".
_c = [float(v) for v in os.environ.get('VISION_CAM', '0.214974 0.506315 0.523599').split()]
CAM_T = np.array([_c[0], 0.0, _c[1]])
CAM_PITCH = _c[2]
ROBOT = 'masqiller'


def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_to_rot(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    w = math.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)


def stamp(h):
    return h.stamp.sec + h.stamp.nsec * 1e-9


class Grabber:
    def __init__(self, world):
        self.node = Node()
        self.lock = threading.Lock()
        self.img = self.depth = self.ci = self.dci = None
        self.poses = []                       # (t, R, p) of the robot
        self.world = world
        n = self.node
        n.subscribe(Image, '/camera/image', lambda m: self._set('img', m))
        n.subscribe(Image, '/camera/rgbd/depth_image', lambda m: self._set('depth', m))
        n.subscribe(CameraInfo, '/camera/camera_info', lambda m: self._set('ci', m))
        n.subscribe(CameraInfo, '/camera/rgbd/camera_info', lambda m: self._set('dci', m))
        n.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._on_pose)

    def _set(self, k, m):
        with self.lock:
            setattr(self, k, m)

    def _on_pose(self, m):
        t = stamp(m.header)
        for p in m.pose:
            if p.name == ROBOT:
                o = p.orientation
                R = quat_to_rot(o.w, o.x, o.y, o.z)
                with self.lock:
                    self.poses.append((t, R, np.array([p.position.x, p.position.y, p.position.z])))
                    self.poses = self.poses[-400:]
                return

    def now(self):
        with self.lock:
            return self.poses[-1][0] if self.poses else 0.0

    def pose_at(self, t):
        with self.lock:
            ps = list(self.poses)
        k = int(np.argmin([abs(q[0] - t) for q in ps]))
        return ps[k]

    def set_pose(self, x, y, z, R):
        w, qx, qy, qz = rot_to_quat(R)
        req = Pose(name=ROBOT)
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = w, qx, qy, qz
        ok, rep = self.node.request(f'/world/{self.world}/set_pose', req, Pose, Boolean, 3000)
        return ok and rep.data

    def set_sun(self, d, intensity, rgb):
        req = Light(name='sun', type=Light.DIRECTIONAL, intensity=intensity, cast_shadows=True)
        req.direction.x, req.direction.y, req.direction.z = d
        req.diffuse.r, req.diffuse.g, req.diffuse.b, req.diffuse.a = *rgb, 1.0
        req.specular.r = req.specular.g = req.specular.b = 0.25
        req.specular.a = 1.0
        ok, rep = self.node.request(f'/world/{self.world}/light_config', req, Light, Boolean, 3000)
        return ok and rep.data


def img_np(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a.copy()


def depth_np(m):
    return np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy()


def K_of(ci):
    k = list(ci.intrinsics.k)
    return k[0], k[4], k[2], k[5]


def terrain_rpy(L, x, y, yaw):
    """Roll/pitch that lay the base on the local ground plane (0.45 m probes)."""
    d = 0.45
    zf = L.ground(x + d * math.cos(yaw), y + d * math.sin(yaw))
    zb = L.ground(x - d * math.cos(yaw), y - d * math.sin(yaw))
    zl = L.ground(x - d * math.sin(yaw), y + d * math.cos(yaw))
    zr = L.ground(x + d * math.sin(yaw), y - d * math.cos(yaw))
    pitch = -math.atan2(zf - zb, 2 * d)
    roll = math.atan2(zr - zl, 2 * d)
    return roll, pitch


_WATER = None


def water_z(x, y):
    """Height of the visible water surface (nan = none), from water_map.npz (build_water_map.py)."""
    global _WATER
    if _WATER is None:
        d = np.load(HERE / 'water_map.npz')
        _WATER = (d['z'], float(d['x0']), float(d['y0']), float(d['res']))
    z, x0, y0, res = _WATER
    j = np.floor((x - x0) / res).astype(int)
    i = np.floor((y0 - y) / res).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < z.shape[0]) & (j < z.shape[1])
    return np.where(ok, z[np.clip(i, 0, z.shape[0] - 1), np.clip(j, 0, z.shape[1] - 1)], np.nan)


def make_labels(L, rgb_shape, depth, K, Kd, Rw, pw, cam_t=None, cam_pitch=None):
    """Per-colour-pixel label, height above ground and range from the depth image + camera pose."""
    h, w = rgb_shape[:2]
    fx, fy, cx, cy = K
    fxd, fyd, cxd, cyd = Kd
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    ud = cxd + (u - cx) * fxd / fx
    vd = cyd + (v - cy) * fyd / fy
    D = cv2.remap(depth, ud, vd, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=float('nan'))
    # camera_link: x forward, y left, z up
    P = np.stack([D, -(u - cx) / fx * D, -(v - cy) / fy * D], -1)
    cam_t = CAM_T if cam_t is None else np.asarray(cam_t)
    cam_pitch = CAM_PITCH if cam_pitch is None else cam_pitch
    Rc = Rw @ rot_rpy(0, cam_pitch, 0)
    pc = pw + Rw @ cam_t
    Wp = P.reshape(-1, 3) @ Rc.T + pc
    X, Y, Z = Wp[:, 0], Wp[:, 1], Wp[:, 2]
    good = np.isfinite(D.ravel()) & (D.ravel() > 0.2) & (D.ravel() < 9.5)
    cls = L.cls(np.where(good, X, 0), np.where(good, Y, 0))
    hag = Z - L.ground(np.where(good, X, 0), np.where(good, Y, 0))
    rd = L.river_depth(np.where(good, X, 0), np.where(good, Y, 0))
    top = np.where(cls == 7, rd + 0.3, 0.6)
    ok = good & (cls < 255) & (hag > -0.3) & (hag < top)
    lab = np.where(ok, cls, 255).astype(np.uint8)
    # visible water (river surface spreading over the banks, pools in the marsh): the point lies on the water mesh
    wz = water_z(np.where(good, X, 0), np.where(good, Y, 0))
    gz = L.ground(np.where(good, X, 0), np.where(good, Y, 0))
    on_water = good & np.isfinite(wz) & (np.abs(Z - wz) < 0.06) & (wz > gz + 0.02)   # mesh under the bank = dry
    lab[on_water] = 7
    lab = lab.reshape(h, w)
    return lab, hag.reshape(h, w), D


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--settle', type=float, default=1.2, help='sim seconds after the teleport')
    ap.add_argument('--seed', type=int, default=11)
    a = ap.parse_args()
    world = os.environ.get('WORLD', 'yosemite_core')
    OUT.mkdir(parents=True, exist_ok=True)
    plan = json.load(open(HERE / 'locations.json'))
    locs = plan['locations'][:a.limit or None]
    L = LabelMap()
    g = Grabber(world)
    rng = np.random.default_rng(a.seed)
    t0 = time.time()
    while (g.ci is None or g.dci is None or g.img is None or g.depth is None or not g.poses) and time.time() - t0 < 120:
        time.sleep(0.5)
    if g.ci is None or g.dci is None or not g.poses:
        print('no camera / pose data', g.ci is None, g.dci is None, len(g.poses)); return 1
    K, Kd = K_of(g.ci), K_of(g.dci)
    print(f'colour K {K}  depth K {Kd}  ({time.time() - t0:.1f}s)', flush=True)
    log = open(HERE / 'dataset' / 'capture_log.txt', 'a')
    done = 0
    for k, l in enumerate(locs):
        fid = f"{l['id']:04d}"
        sun_el = rng.uniform(12, 75)                        # deg; also drawn for skipped frames (reproducible)
        sun_az = rng.uniform(0, 360)
        if (OUT / f'{fid}.json').exists():
            continue
        ts = time.time()
        x, y, yaw = l['x'], l['y'], l['yaw']
        roll, pitch = terrain_rpy(L, x, y, yaw)
        zg = float(L.ground(x, y))
        el, az = math.radians(sun_el), math.radians(sun_az)
        d = (-math.cos(el) * math.sin(az), -math.cos(el) * math.cos(az), -math.sin(el))   # light travel direction
        warm = max(0.0, (35 - sun_el) / 23)                 # low sun: warmer, dimmer
        inten = float(np.clip(0.55 + 0.9 * math.sin(el), 0.6, 1.35) * rng.uniform(0.85, 1.1))
        rgb = (1.0, 0.96 - 0.12 * warm, 0.88 - 0.25 * warm)
        g.set_sun(d, inten, rgb)
        ok = g.set_pose(x, y, zg + 0.03, rot_rpy(roll, pitch, yaw))
        tt = g.now()
        # settle: wait settle sim-s, then until the base moved < 1 cm over 0.2 s (max 4 sim-s)
        while g.now() < tt + a.settle and time.time() - ts < 60:
            time.sleep(0.05)
        while time.time() - ts < 90:
            t1 = g.now()
            p1 = g.pose_at(t1)[2]
            p0 = g.pose_at(t1 - 0.2)[2]
            if np.linalg.norm(p1 - p0) < 0.01 or t1 > tt + 4:
                break
            time.sleep(0.1)
        tq = g.now()
        while time.time() - ts < 90:
            with g.lock:
                im, dp = g.img, g.depth
            if im is not None and dp is not None and stamp(im.header) >= tq and stamp(dp.header) >= tq:
                break
            time.sleep(0.03)
        ti = stamp(im.header)
        tp, Rw, pw = g.pose_at(ti)
        rgbi = img_np(im)
        depth = depth_np(dp)
        lab, hag, D = make_labels(L, rgbi.shape, depth, K, Kd, Rw, pw)
        m = lab < 255
        med_hag = float(np.median(hag[m])) if m.any() else float('nan')
        cv2.imwrite(str(OUT / f'{fid}_rgb.jpg'), cv2.cvtColor(rgbi, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        cv2.imwrite(str(OUT / f'{fid}_label.png'), lab)
        Dm = np.nan_to_num(D, nan=0.0, posinf=0.0)
        cv2.imwrite(str(OUT / f'{fid}_depth.png'), np.clip(Dm * 1000, 0, 65535).astype(np.uint16))
        cnt = np.bincount(lab[m].ravel(), minlength=8).tolist()
        meta = dict(l, frame=fid, sun_elevation_deg=round(sun_el, 1), sun_azimuth_deg=round(sun_az, 1),
                    sun_intensity=round(inten, 3), sun_rgb=[round(c, 3) for c in rgb], K=K, K_depth=Kd,
                    t_image=ti, t_pose=tp, R_world_base=Rw.round(6).tolist(), p_world_base=pw.round(4).tolist(),
                    set_pose_ok=bool(ok), teleport_err_m=float(np.hypot(pw[0] - x, pw[1] - y)),
                    cam_t=CAM_T.tolist(), cam_pitch=CAM_PITCH, median_height_above_ground=med_hag, labelled_fraction=float(m.mean()), class_pixels=cnt,
                    world=world)
        json.dump(meta, open(OUT / f'{fid}.json', 'w'), indent=1)
        done += 1
        msg = (f'{fid} {l["split"]:5s} tgt {plan["names"][l["target_class"]]:11s} lab {m.mean():.2f} hag {med_hag:+.3f} '
               f'err {meta["teleport_err_m"]:.2f} sun {sun_el:4.1f}/{sun_az:5.1f} {time.time() - ts:.1f}s')
        print(msg, flush=True)
        log.write(msg + '\n'); log.flush()
    print(f'done {done} frames in {time.time() - t0:.0f}s')


if __name__ == '__main__':
    main()
