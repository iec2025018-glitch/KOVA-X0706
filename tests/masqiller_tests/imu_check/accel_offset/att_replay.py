"""Replay slip_odometry's attitude filter (SlipOdomCore) on dev2 /imu/data_fused + wheels; attribute pitch/roll error."""
import sys, json, math, numpy as np
L = '/home/asus_kash/swerve_metrics/masqiller_tests/loc'
sys.path.insert(0, L); sys.path.insert(0, '/home/asus_kash/ros2_ws/src/masqiller_localization/scripts')
from replay import read_bag, st
import analyze
from slip_odometry import SIGNS, SlipOdomCore
gt = analyze.load(f'{L}/data/dev2.jsonl')[0]
msgs = list(read_bag(f'{L}/data/dev2_bag', ['/joint_states', '/imu/data_fused', '/terrain/wheel_states', '/motor_model/state']))
# GT body rates & stationarity
tg = gt[:, 0]; spd = np.hypot(np.gradient(gt[:, 1], tg), np.gradient(gt[:, 2], tg)); wz = np.gradient(np.unwrap(gt[:, 6]), tg)
F = np.array([(st(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z, m.linear_acceleration.x,
               m.linear_acceleration.y, m.linear_acceleration.z) for tp, m in msgs if tp == '/imu/data_fused'])
still = (np.interp(F[:, 0], tg, spd) < 0.003) & (np.abs(np.interp(F[:, 0], tg, wz)) < 0.003)
print('fused samples', len(F), 'still', still.sum())
gb = F[still, 1:4].mean(0); ab = F[still, 4:7].mean(0) - np.array([0, 0, 9.80665])
print('fused gyro bias at rest (rad/s)', np.round(gb, 4), ' fused accel offset at rest (m/s2)', np.round(ab, 3))
def run(acc_corr=np.zeros(3), gyro_corr=np.zeros(3), **kw):
    core = SlipOdomCore(**kw); out = []
    names = ['front_left', 'front_right', 'rear_left', 'rear_right']
    for topic, m in msgs:
        if topic == '/imu/data_fused':
            g = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]) - gyro_corr
            a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]) - acc_corr
            core.on_imu(st(m), g, a)
            if core.att_init: out.append((st(m), core.roll, core.pitch))
            continue
        if topic == '/terrain/wheel_states':
            d = json.loads(m.data); core.on_states(core.t_last or 0.0, [w['state'] for w in d['wheels']][:4]); continue
        if topic == '/motor_model/state':
            d = json.loads(m.data)
            if 'tau_load' in d: core.on_motor(core.t_last or 0.0, d['tau_load'][:4])
            continue
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n + '_wheel_joint' in idx for n in names): continue
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        xy = [(sx * core.P['half_wheelbase'], sy * (core.P['half_track_home'] + (wl if sy > 0 else wr))) for sx, sy in SIGNS]
        core.step(st(m), [m.velocity[idx[n + '_wheel_joint']] for n in names], [m.position[idx[n + '_steer_joint']] for n in names], xy)
    A = np.array(out)
    A = A[A[:, 0] > 20.0]    # after the first 10+ s of the stack
    er = np.degrees(A[:, 1] - np.interp(A[:, 0], tg, gt[:, 4])); ep = np.degrees(A[:, 2] - np.interp(A[:, 0], tg, gt[:, 5]))
    return f'roll mean {er.mean():+.2f} rms {np.sqrt((er**2).mean()):.2f} | pitch mean {ep.mean():+.2f} rms {np.sqrt((ep**2).mean()):.2f} max {np.abs(ep).max():.2f}'
print('as recorded (replay)          ', run())
print('accel offset removed          ', run(acc_corr=ab))
print('gyro x/y bias removed         ', run(gyro_corr=np.array([gb[0], gb[1], 0])))
print('both removed                  ', run(acc_corr=ab, gyro_corr=np.array([gb[0], gb[1], 0])))
