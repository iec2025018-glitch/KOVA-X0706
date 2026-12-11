#!/usr/bin/env python3
"""Validation run on the simulated robot (truth.yaml geometry) in calib_room: records every robot-side calibration
exactly as on the real robot, by calling the CLIs. The sim stands in only for the tape measure / inclinometer
(/calib/truth/base_pose from truth_node.py) and the accel-scale relay.

  robot_session.py <session_dir> [steps]
  steps: comma list of imubench,intrinsics,square,camera,crab,tilt,steer,wheel,width (default all)
  imubench / intrinsics use the bench jigs at x = 20 m (sub-sessions <session>/imu_bench, <session>/camera_jig);
  width drives the belt through belt_plant_sim.py (/calib_sim/width_cmd) and reads the calib_rod fixtures.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.realpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, PKG)
from masqiller_calibration.geom import R_to_rpy, T_from, T_inv, quat_to_R, rpy_to_R  # noqa: E402
from masqiller_calibration.rosio import CalibNode  # noqa: E402

SCR = os.path.join(PKG, 'scripts')
IMU = 'a=/calib_sim/imu/a/data,b=/calib_sim/imu/b/data,c=/calib_sim/imu/c/data'
TRUTH = '/calib/truth/base_pose'
TOOLS = os.path.join(HERE, 'tools')
ALL = ['imubench', 'intrinsics', 'square', 'camera', 'crab', 'tilt', 'steer', 'wheel', 'width']


def sh(args):
    print('$ ' + ' '.join(args), flush=True)
    r = subprocess.run(['python3'] + args)
    if r.returncode:
        print(f'  -> rc {r.returncode}', flush=True)
    return r.returncode


def truth_pose(node, dur=1.0):
    for attempt in range(3):
        rec = node.record(dur * (attempt + 1), keys=['truth'])
        a = np.array(rec['truth'], float).reshape(-1, 8)
        if len(a):
            break
        node.node.get_logger().warning(f'truth_pose: no {TRUTH} samples in {dur * (attempt + 1):.1f} s (attempt {attempt + 1}/3)')
    else:
        raise SystemExit(f'truth_pose: no samples on {TRUTH} - is tools/truth_node.py running (truth_<tag>.log), '
                         f'is /clock bridged, and does gz /world/<world>/pose/info carry the robot model?')
    p = a[:, 1:4].mean(0); q = a[-1, 4:8]
    T = T_from(p, quat_to_R(*q))
    return T @ T_from([0, 0, 0.12], np.eye(3))          # base_footprint -> base_link


def main():
    S = os.path.abspath(sys.argv[1]); os.makedirs(S, exist_ok=True)
    steps = sys.argv[2].split(',') if len(sys.argv) > 2 else ALL
    tg = yaml.safe_load(open(os.path.join(PKG, 'worlds', 'calib_room_targets.yaml')))
    if 'imubench' in steps:
        B = os.path.join(S, 'imu_bench'); jx, jy = tg['imu_jig_xy']
        sh([f'{SCR}/calib_imu.py', 'bench-run', '--session', B, '--sim-time', '--duration', '20', '--settle', '3',
            '--imu-topics', 'a=/calib_sim/jig/a/data,b=/calib_sim/jig/b/data,c=/calib_sim/jig/c/data',
            '--jig-cmd', f'python3 {TOOLS}/gz_set_pose.py calib_room imu_jig --face {{pose}} {jx} {jy}'])
    if 'intrinsics' in steps:
        C = os.path.join(S, 'camera_jig')
        for cam, n in (('pin', 30), ('fish', 30)):
            sh([f'{SCR}/calib_camera_intrinsics.py', 'capture', '--session', C, '--name', cam, '--topic',
                f'/jig/cam_{cam}/image', '--count', str(n), '--poses', '45', '--min-move', '0.0', '--settle', '1.0',
                '--pose-cmd', f'python3 {TOOLS}/jig_board.py {cam} {{i}}', '--sim-time'])
    node = CalibNode('calib_session', sim_time=True, imu_topics={}, scan_topic='/scan', truth_topic=TRUTH)
    if not node.wait_for(['scan', 'js', 'truth'], 120):
        raise SystemExit('robot_session: missing /scan, /joint_states or ' + TRUTH + ' after 120 s (see warning above)')
    node.stop(3.0)
    info = {}
    if 'square' in steps:
        T = truth_pose(node); info['square_base_pose'] = dict(xyz=T[:3, 3].tolist(), rpy=R_to_rpy(T[:3, :3]).tolist())
        # gap between the left wheel face and the +y wall at floor level (truth = 'feeler gauge'); the chassis attitude
        # is NOT given to the solver: square-solve gets it from the recorded IMUs (--imu-topics) + the calibrated mounts
        info['square_gap'] = float(tg['room_half'] - (T @ np.array([0.0, 0.253, -0.12, 1.0]))[1])
        sh([f'{SCR}/calib_lidar.py', 'square-record', '--session', S, '--duration', '10', '--imu-topics', IMU, '--sim-time'])
    if 'camera' in steps:
        T_wb = truth_pose(node)
        for name, joint, topic, info_t, extra in (
                ('front', 'camera_link_joint', '/camera/image_raw', '/camera/camera_info',
                 ['--depth-topic', '/camera/depth/image_raw', '--depth-info-topic', '/camera/depth/camera_info']),
                ('rear', 'camera_rear_link_joint', '/camera_rear/image_raw', '/camera_rear/camera_info', [])):
            b = tg['boards'][name]
            T_bt = T_inv(T_wb) @ T_from(b['xyz'], rpy_to_R(b['rpy']))
            info[f'{name}_target_in_base'] = dict(xyz=T_bt[:3, 3].tolist(), rpy_deg=np.degrees(R_to_rpy(T_bt[:3, :3])).tolist())
            sh([f'{SCR}/calib_camera_extrinsics.py', 'capture', '--session', S, '--name', name, '--topic', topic,
                '--info-topic', info_t, '--frames', '8', '--sim-time'] + extra)
        info['camera_base_pose'] = dict(xyz=T_wb[:3, 3].tolist(), rpy=R_to_rpy(T_wb[:3, :3]).tolist())
    json.dump(info, open(os.path.join(S, 'session_truth.json'), 'w'), indent=1)
    if 'crab' in steps:
        y0 = truth_pose(node)[1, 3]
        node.drive(0.0, -0.2, 0.0, max(y0, 0.5) / 0.2 + 0.4, settle=3.0)
        T = truth_pose(node); info['centre_pose'] = dict(xyz=T[:3, 3].tolist(), rpy=R_to_rpy(T[:3, :3]).tolist())
        print(f'at the room centre: {np.round(T[:3, 3], 3)} yaw {math.degrees(R_to_rpy(T[:3, :3])[2]):.2f} deg', flush=True)
    json.dump(info, open(os.path.join(S, 'session_truth.json'), 'w'), indent=1)
    node.destroy()
    if 'tilt' in steps:
        sh([f'{SCR}/calib_imu.py', 'robot-run', '--session', S, '--incl', 'topic', '--truth-topic', TRUTH,
            '--imu-topics', IMU, '--static', '15', '--sim-time'])
    if 'steer' in steps:
        sh([f'{SCR}/calib_steer_zero.py', 'run', '--session', S, '--sim-time'])
    if 'wheel' in steps:
        sh([f'{SCR}/calib_wheel_radius.py', 'run', '--session', S, '--distance', '1.5', '--speed', '0.15', '--sim-time'])
    if 'width' in steps:
        W = os.path.join(S, 'width')
        sh([f'{SCR}/calib_width.py', 'run', '--session', W, '--cmd-topic', '/calib_sim/width_cmd',
            '--values=-0.09:0.09:0.03', '--sim-time'])
    print('session done', flush=True)


if __name__ == '__main__':
    main()
