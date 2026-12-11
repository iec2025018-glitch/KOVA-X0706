#!/usr/bin/env python3
"""Camera -> body extrinsics from a target at a measured pose relative to the robot (+ optional D435i floor plane).
Procedure: docs/CALIBRATION.md section 3.

  capture --session S --name front --topic /camera/image_raw [--info-topic /camera/camera_info]
          [--depth-topic /camera/depth/image_raw --depth-info-topic /camera/depth/camera_info] [--frames 10]
  solve   --session S --name front --joint camera_link_joint
          (--target-pose "x y z roll pitch yaw"            object frame of the board in base_link, m / deg
           | --target-center "x y z" --target-facing-yaw DEG --target-tilt DEG)   easy tape measurement
          [--intrinsics front_camera_info.yaml]  (default: the camera_info recorded with the images)
          [--ground] [--incl "roll pitch"] [--base-height H]   D435i depth floor plane: camera pitch/roll/height
          [--out S/front_extrinsics.yaml]
Result: joint origin (xyz, rpy) of camera_link_joint / camera_rear_link_joint in base_link -> calib_merge.py -> URDF.
"""
import argparse
import math
import os

import cv2
import numpy as np

from masqiller_calibration import results
from masqiller_calibration.camera import (R_LINK_OPT, Target, depth_points, link_from_optical, pose_err, rpy_deg,
                                          solve_pnp, target_from_center)
from masqiller_calibration.geom import R_to_rpy, T_from, T_inv, ransac_plane, rpy_to_R, rot_angle_deg
from masqiller_calibration.nominal import T_parent_child, joints
from masqiller_calibration.rosio import Session, image_to_np

INFO_K = lambda m: (np.array(m.k, float).reshape(3, 3), np.array(m.d, float), m.distortion_model)  # noqa: E731


def parse_target(s):
    p = s.split(':')
    nx, ny = (int(v) for v in p[1].split('x'))
    if p[0] == 'charuco':
        return Target('charuco', nx, ny, float(p[2]), float(p[3]), p[4] if len(p) > 4 else 'DICT_5X5_100')
    return Target('chessboard', nx, ny, float(p[2]))


def capture(a):
    from masqiller_calibration.rosio import CalibNode
    from sensor_msgs.msg import CameraInfo, Image
    s = Session(a.session)
    extra = {'img': (Image, a.topic, lambda m: m), 'info': (CameraInfo, a.info_topic, lambda m: m)}
    if a.depth_topic:
        extra['depth'] = (Image, a.depth_topic, lambda m: m); extra['dinfo'] = (CameraInfo, a.depth_info_topic, lambda m: m)
    node = CalibNode('calib_cam_extr', sim_time=a.sim_time or None, imu_topics={}, scan_topic=None, js_topic=None, extra=extra)
    node.wait_for(list(extra), 60)
    rec = node.record(a.duration, keys=list(extra))
    imgs = [image_to_np(m) for m in rec['img'][-a.frames:]]
    arr = dict(images=np.stack(imgs))
    info = rec['info'][-1] if rec['info'] else node.latest.get('info')
    K, D, model = INFO_K(info)
    arr['K'], arr['D'] = K, D
    meta = dict(name=a.name, topic=a.topic, distortion_model=model, frame_id=info.header.frame_id)
    if a.depth_topic and rec.get('depth'):
        arr['depth'] = np.stack([image_to_np(m) for m in rec['depth'][-a.frames:]]).astype(np.float32)
        dK, _dD, _ = INFO_K(rec['dinfo'][-1] if rec['dinfo'] else node.latest['dinfo']); arr['depth_K'] = dK
    s.save('extr_' + a.name, arr, meta)
    print(f'{a.name}: {len(imgs)} images' + (f', {len(arr["depth"])} depth frames' if 'depth' in arr else '') + f' -> {s.path}')


def target_pose(a, tgt):
    if a.target_pose:
        v = [float(x) for x in a.target_pose.replace(',', ' ').split()]
        return T_from(v[:3], rpy_to_R(*np.radians(v[3:6])))
    c = [float(x) for x in a.target_center.replace(',', ' ').split()]
    return target_from_center(c, math.radians(a.target_facing_yaw), math.radians(a.target_tilt), tgt.nx, tgt.ny, tgt.square)


def solve(a):
    s = Session(a.session); arr, meta = s.load('extr_' + a.name)
    tgt = parse_target(a.target)
    if a.intrinsics:
        ci = results.read(a.intrinsics)
        K = np.array(ci['camera_matrix']['data'], float).reshape(3, 3); D = np.array(ci['distortion_coefficients']['data'], float)
        model = 'fisheye' if ci.get('distortion_model') == 'equidistant' else 'pinhole'
    else:
        K, D = arr['K'], arr['D']; model = 'fisheye' if meta.get('distortion_model') == 'equidistant' else 'pinhole'
    T_bt = target_pose(a, tgt)
    J = joints()[a.joint]; parent = J['parent']
    T_nom_link = T_parent_child(a.joint)                 # nominal camera link in base_link
    T_nom_opt = T_nom_link @ T_from(np.zeros(3), R_LINK_OPT)
    cands = []
    for img in arr['images']:
        det = tgt.detect(img)
        if det is None:
            continue
        ip, op = det
        best = None
        for order in (ip, tgt.reversed(ip)) if tgt.kind == 'chessboard' else (ip,):
            T_ot, rms = solve_pnp(order, op, K, D, model)
            T_b_opt = T_bt @ T_inv(T_ot)
            ang = rot_angle_deg(T_nom_opt[:3, :3].T @ T_b_opt[:3, :3])
            if best is None or ang < best[2]:
                best = (T_b_opt, rms, ang, T_ot)
        cands.append(best)
    if not cands:
        raise SystemExit('target not found in any image')
    # average the per-image poses (rotation by chordal mean, translation by mean)
    Rs = np.array([c[0][:3, :3] for c in cands]); U, _S, Vt = np.linalg.svd(Rs.sum(0)); Rm = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    tm = np.mean([c[0][:3, 3] for c in cands], axis=0)
    T_b_opt = T_from(tm, Rm); T_b_link = link_from_optical(T_b_opt)
    dist = float(np.mean([np.linalg.norm(c[3][:3, 3]) for c in cands]))
    rms = float(np.mean([c[1] for c in cands]))
    xyz, rpy = T_b_link[:3, 3], R_to_rpy(T_b_link[:3, :3])
    dpos, dang = pose_err(T_nom_link, T_b_link)
    print(f'{a.name}: {len(cands)} images, PnP rms {rms:.3f} px, target at {dist:.2f} m')
    print(f'  {a.joint}: xyz {np.round(xyz, 4)} m, rpy {np.round(np.degrees(rpy), 3)} deg  '
          f'(nominal xyz {np.round(T_nom_link[:3, 3], 4)}, rpy {np.round(rpy_deg(T_nom_link), 3)}; change {dpos * 1000:.1f} mm, {dang:.2f} deg)')
    out = dict(tool='camera_extrinsics', name=a.name, joint=a.joint, parent=parent, xyz=xyz, rpy=rpy, rpy_deg=np.degrees(rpy),
               nominal=dict(xyz=T_nom_link[:3, 3], rpy=R_to_rpy(T_nom_link[:3, :3])), pnp_rms_px=rms, images=len(cands),
               target_distance_m=dist, target_pose_in_base=dict(xyz=T_bt[:3, 3], rpy=R_to_rpy(T_bt[:3, :3])))
    if a.ground and 'depth' in arr:
        out['ground'] = ground(a, arr)
    path = a.out or os.path.join(s.path, f'{a.name}_extrinsics.yaml')
    results.write(path, out, f'calib_camera_extrinsics.py solve: {a.name} ({a.joint})')
    print('wrote', path)


def ground(a, arr):
    """floor plane from the depth frames: camera height above the floor and camera pitch / roll vs the floor and vs
    the chassis (chassis roll / pitch from --incl)."""
    P = np.vstack([depth_points(d, arr['depth_K']) for d in arr['depth']])
    # the floor: the largest plane whose normal is roughly 'up' for a camera looking down 15..50 deg
    rng = np.random.default_rng(1); pts = P[rng.choice(len(P), min(len(P), 40000), replace=False)]
    best = None
    for _k in range(4):
        n, d, rms, inl = ransac_plane(pts, thresh=0.01, iters=300, rng=rng)
        if n[1] > 0:                       # optical y points down: make n point from the floor to the camera
            n, d = -n, -d
        up_link = R_LINK_OPT @ n           # floor normal (up) in camera_link
        pitch = math.asin(max(-1, min(1, -up_link[0])))
        if 0.1 < pitch < 1.0 and (best is None or inl.sum() > best[3].sum()):
            best = (n, d, rms, inl)
        pts = pts[~inl]
        if len(pts) < 500:
            break
    if best is None:
        return dict(error='no floor plane found')
    n, d, rms, inl = best
    up = R_LINK_OPT @ n
    pitch_f = math.asin(max(-1, min(1, -up[0]))); roll_f = math.atan2(up[1], up[2])
    h_cam = abs(d)
    r_b, p_b = (math.radians(float(v)) for v in a.incl.split()) if a.incl else (0.0, 0.0)
    # camera orientation vs the floor (yaw free) -> vs the chassis: R_bc = R_wb^T R_wc (yaw 0 for both)
    R_wc = rpy_to_R(roll_f, pitch_f, 0.0); R_wb = rpy_to_R(r_b, p_b, 0.0)
    rb, pb, _yb = R_to_rpy(R_wb.T @ R_wc)
    g = dict(camera_height_above_floor_m=h_cam, pitch_vs_floor_deg=math.degrees(pitch_f), roll_vs_floor_deg=math.degrees(roll_f),
             pitch_vs_chassis_deg=math.degrees(pb), roll_vs_chassis_deg=math.degrees(rb), plane_rms_m=rms,
             floor_points=int(inl.sum()))
    if a.base_height:
        # camera origin z in base_link: height above floor minus base_link height above floor (body level assumed)
        g['camera_z_in_base_m'] = h_cam - float(a.base_height)
    print(f'  floor plane: camera {h_cam:.4f} m above floor, pitch {math.degrees(pitch_f):.3f} deg / roll {math.degrees(roll_f):.3f} deg '
          f'vs floor; vs chassis pitch {math.degrees(pb):.3f} roll {math.degrees(rb):.3f} deg (plane rms {rms * 1000:.1f} mm)')
    return g


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['capture', 'solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--name', required=True)
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--info-topic', default='/camera/camera_info')
    ap.add_argument('--depth-topic', default='')
    ap.add_argument('--depth-info-topic', default='/camera/depth/camera_info')
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--duration', type=float, default=4.0)
    ap.add_argument('--joint', default='camera_link_joint')
    ap.add_argument('--target', default='chessboard:8x5:0.05')
    ap.add_argument('--target-pose', default='')
    ap.add_argument('--target-center', default='')
    ap.add_argument('--target-facing-yaw', type=float, default=180.0)
    ap.add_argument('--target-tilt', type=float, default=0.0)
    ap.add_argument('--intrinsics', default='')
    ap.add_argument('--ground', action='store_true')
    ap.add_argument('--incl', default='')
    ap.add_argument('--base-height', default='')
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    {'capture': capture, 'solve': solve}[a.cmd](a)


if __name__ == '__main__':
    main()
