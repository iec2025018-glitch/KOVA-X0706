#!/usr/bin/env python3
"""v9 mapper side: ElevationMapper.veg_rear_colour() on a fake node (no ROS graph; needs ROS sourced for the imports).
The rear camera is the URDF one (camera_rear_link_joint xyz -0.212 0 0.3 rpy 0 0.349066 pi, optical rpy -pi/2 0 -pi/2),
the image is rendered independently from a scene: a green patch 1.0-1.4 m behind the camera, brown ground elsewhere.
  test_projection            hits on the green patch -> 1, on the ground -> 0 (URDF TF chain, odom -> base -> optical)
  test_min_range             hits < veg_rear_min_range from the camera -> -1 (body / wheels can cover them)
  test_image_time_pose       the robot moved 0.25 m between image and cloud: projected with the image-time pose
  test_old_image / bgr8      too old -> None; bgr8 images are swapped to rgb
Run: python3 test_mapper_rear.py [dir with elevation_mapper.py + vegetation_layer.py]"""
import math, os, sys, types
import numpy as np
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__)))
import elevation_mapper as EM  # noqa: E402
import vegetation_layer as VL  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

W, H, HFOV = 320, 240, 1.9548
F = (W / 2) / math.tan(HFOV / 2)
K = [F, 0, W / 2, 0, F, H / 2, 0, 0, 1]


def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def rpy(r, p, y): return Rz(y) @ Ry(p) @ Rx(r)


R_OPT = rpy(0, 0.349066, math.pi) @ rpy(-1.5708, 0, -1.5708)     # base -> camera_rear_optical_frame (URDF chain)
T_OPT = np.array([-0.212, 0.0, 0.3])


def quat(R):
    w = math.sqrt(max(1 + R[0, 0] + R[1, 1] + R[2, 2], 1e-12)) / 2
    return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)


def tf(R, t):
    x, y, z, w = quat(R)
    return types.SimpleNamespace(transform=types.SimpleNamespace(
        rotation=types.SimpleNamespace(x=x, y=y, z=z, w=w), translation=types.SimpleNamespace(x=t[0], y=t[1], z=t[2])))


class FakeTF:
    def __init__(self, poses):
        self.poses = poses                               # [(t_sec, x, y, yaw)] odom -> base

    def lookup_transform(self, target, source, when, timeout=None):
        if source == 'camera_rear_optical_frame':
            return tf(R_OPT, T_OPT)
        t = when.nanoseconds * 1e-9     # Time() (latest) -> 0
        if t == 0:
            t = self.poses[-1][0]
        best = min(self.poses, key=lambda p: abs(p[0] - t))
        if abs(best[0] - t) > 1e-6:
            raise RuntimeError('extrapolation')
        return tf(Rz(best[3]), (best[1], best[2], 0.0))


def node(poses, rmin=0.5, dt=0.3):
    n = types.SimpleNamespace()
    n.veg_rear_on, n.veg = True, VL.VegetationLayer(50, 0.1, {})
    n.veg_rear_T, n.veg_rear_dt, n.veg_rear_rmin = None, dt, rmin
    n.veg_rear_frame, n.base_frame, n.map_frame = 'camera_rear_optical_frame', 'base_footprint', 'odom'
    n.tfb, n.stats, n.rp, n.use_att, n.z = FakeTF(poses), {}, (0.0, 0.0), False, 0.0
    n.lift_offset = lambda t: t
    n.get_logger = lambda: types.SimpleNamespace(warning=lambda *a, **k: None)
    n.veg_rear_K = ('camera_rear_optical_frame', K)
    return n


def render(base_xy, yaw, green_box, enc='rgb8'):
    """the rear image seen from base pose (x, y, yaw): ground plane z=0, a green ground patch (odom box)."""
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (150, 175, 210)
    u, v = np.meshgrid(np.arange(W) + 0.0, np.arange(H) + 0.0)
    rays = np.stack([(u - K[2]) / F, (v - K[5]) / F, np.ones_like(u)], -1) @ R_OPT.T @ Rz(yaw).T   # odom directions
    cam = Rz(yaw) @ T_OPT + np.array([base_xy[0], base_xy[1], 0.0])
    t = np.where(rays[..., 2] < -1e-6, -cam[2] / np.minimum(rays[..., 2], -1e-6), np.inf)
    gx, gy = cam[0] + t * rays[..., 0], cam[1] + t * rays[..., 1]
    gnd = np.isfinite(t)
    x0, x1, y0, y1 = green_box
    img[gnd] = (125, 95, 62)
    img[gnd & (gx > x0) & (gx < x1) & (gy > y0) & (gy < y1)] = (62, 140, 48)
    if enc == 'bgr8':
        img = img[:, :, ::-1].copy()
    m = Image()
    m.header.stamp = Time(seconds=0).to_msg()
    m.header.frame_id, m.height, m.width, m.encoding, m.step = 'camera_rear_optical_frame', H, W, enc, W * 3
    m.data = img.tobytes()
    return m


def stamp_msg(m, t):
    m.header.stamp = Time(nanoseconds=int(t * 1e9)).to_msg()
    return m


def hits(base_xy, yaw):
    """ground hits behind the robot (odom), base pose (x, y, yaw): 0.3 .. 2.5 m behind, +-0.8 m wide."""
    xs, ys = np.meshgrid(np.arange(-2.5, -0.3, 0.05), np.arange(-0.8, 0.8, 0.05))
    pb = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], 1)
    return pb @ Rz(yaw).T + np.array([base_xy[0], base_xy[1], 0.0]), pb


GREEN = (-1.4, -1.0, -0.3, 0.3)           # base-frame box at the identity pose (x0, x1, y0, y1)


def call(n, t_cloud, pw, pose):
    Rw, tw = Rz(pose[2]), np.array([pose[0], pose[1], 0.0])
    return EM.ElevationMapper.veg_rear_colour(n, Time.from_msg(Time(nanoseconds=int(t_cloud * 1e9)).to_msg()), pw, Rw, tw)   # as on_cloud


def inner(pb, m=0.06):
    """not within m of the patch border (pixel rounding / pooling there)."""
    return ~((np.abs(pb[:, 0] - GREEN[0]) < m) | (np.abs(pb[:, 0] - GREEN[1]) < m) |
             (np.abs(pb[:, 1] - GREEN[2]) < m) | (np.abs(pb[:, 1] - GREEN[3]) < m))


def expected(pb):
    return (pb[:, 0] > GREEN[0] + 0.06) & (pb[:, 0] < GREEN[1] - 0.06) & (pb[:, 1] > GREEN[2] + 0.06) & (pb[:, 1] < GREEN[3] - 0.06)


def test_projection():
    pose = (3.0, -2.0, 0.7)
    n = node([(10.0, *pose)])
    pw, pb = hits(pose[:2], pose[2])
    gb = np.array([[GREEN[0], GREEN[2]], [GREEN[1], GREEN[3]]])
    go = np.stack([gb[:, 0], gb[:, 1], np.zeros(2)], 1) @ Rz(pose[2]).T + np.array([pose[0], pose[1], 0])
    # the green patch is axis-aligned in the BASE frame: render it by testing base coords
    n.veg_rear_rgb = stamp_msg(render_base(pose), 10.0)
    col = call(n, 10.0, pw, pose)
    e = expected(pb)
    inner = ~((np.abs(pb[:, 0] - GREEN[0]) < 0.06) | (np.abs(pb[:, 0] - GREEN[1]) < 0.06) |
              (np.abs(pb[:, 1] - GREEN[2]) < 0.06) | (np.abs(pb[:, 1] - GREEN[3]) < 0.06))
    seen = (col >= 0) & inner
    acc = np.mean((col[seen] == 1) == e[seen])
    assert seen.sum() > 200 and acc == 1.0 and (col[e & seen] == 1).sum() > 20, (seen.sum(), acc)
    print(f'PASS test_projection ({seen.sum()} hits with colour, label accuracy {acc:.3f}, green {int((col == 1).sum())})')
    _ = go


def render_base(pose, enc='rgb8'):
    """render with the green patch given in BASE coordinates of `pose` (convert to odom per pixel)."""
    x, y, yaw = pose
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (150, 175, 210)
    u, v = np.meshgrid(np.arange(W) + 0.0, np.arange(H) + 0.0)
    rays_b = np.stack([(u - K[2]) / F, (v - K[5]) / F, np.ones_like(u)], -1) @ R_OPT.T
    t = np.where(rays_b[..., 2] < -1e-6, -T_OPT[2] / np.minimum(rays_b[..., 2], -1e-6), np.inf)
    bx, by = T_OPT[0] + t * rays_b[..., 0], T_OPT[1] + t * rays_b[..., 1]
    gnd = np.isfinite(t)
    img[gnd] = (125, 95, 62)
    img[gnd & (bx > GREEN[0]) & (bx < GREEN[1]) & (by > GREEN[2]) & (by < GREEN[3])] = (62, 140, 48)
    if enc == 'bgr8':
        img = img[:, :, ::-1].copy()
    m = Image()
    m.header.frame_id, m.height, m.width, m.encoding, m.step = 'camera_rear_optical_frame', H, W, enc, W * 3
    m.data = img.tobytes()
    return m


def test_min_range():
    pose = (0.0, 0.0, 0.0)
    n = node([(5.0, *pose)], rmin=0.5)
    pw, pb = hits(pose[:2], pose[2])
    n.veg_rear_rgb = stamp_msg(render_base(pose), 5.0)
    col = call(n, 5.0, pw, pose)
    near = np.hypot(pb[:, 0] - T_OPT[0], pb[:, 1] - T_OPT[1]) < 0.5
    assert near.any() and np.all(col[near] == -1) and (col[~near] >= 0).any()
    print(f'PASS test_min_range ({near.sum()} hits within 0.5 m of the camera get no colour)')


def test_image_time_pose():
    """reversing at 1.25 m/s: the image is 0.2 s older than the cloud (robot 0.25 m further back at cloud time)."""
    yaw = 0.3
    p_img = (1.0, 1.0, yaw)
    back = -0.25 * np.array([math.cos(yaw), math.sin(yaw)])
    p_cld = (1.0 + back[0], 1.0 + back[1], yaw)
    n = node([(20.0, *p_img), (20.2, *p_cld)])
    _, pb_img = hits(p_img[:2], yaw)
    pw = pb_img @ Rz(yaw).T + np.array([p_img[0], p_img[1], 0.0])          # the same ground, in odom
    n.veg_rear_rgb = stamp_msg(render_base(p_img), 20.0)
    col = call(n, 20.2, pw, p_cld)
    e = expected(pb_img)
    seen = (col >= 0) & inner(pb_img)
    acc = np.mean((col[seen] == 1) == e[seen])
    # without compensation (the cloud pose), the patch would shift 0.25 m: a strip of wrong labels
    n2 = node([(20.2, *p_cld)])
    n2.veg_rear_rgb = stamp_msg(render_base(p_img), 20.2)
    col2 = call(n2, 20.2, pw, p_cld)
    s2 = (col2 >= 0) & inner(pb_img)
    acc2 = np.mean((col2[s2] == 1) == e[s2])
    assert acc >= 0.99 and acc2 < acc, (acc, acc2)
    print(f'PASS test_image_time_pose (label accuracy with the image-time pose {acc:.3f}; with the cloud pose {acc2:.3f})')


def test_old_image_and_bgr():
    pose = (0.0, 0.0, 0.0)
    n = node([(5.0, *pose), (5.5, *pose)], dt=0.3)
    pw, pb = hits(pose[:2], pose[2])
    n.veg_rear_rgb = stamp_msg(render_base(pose), 5.0)
    assert call(n, 5.5, pw, pose) is None and n.stats['veg_rear'] == 'old image'
    n.veg_rear_rgb = stamp_msg(render_base(pose, enc='bgr8'), 5.5)
    col = call(n, 5.5, pw, pose)
    assert (col == 1).sum() > 20
    print('PASS test_old_image_and_bgr (0.5 s old image refused; bgr8 decoded as rgb)')


if __name__ == '__main__':
    for t in (test_projection, test_min_range, test_image_time_pose, test_old_image_and_bgr):
        t()
    print('ALL OK')
