import sys, math, json, importlib.util, numpy as np
L = '/home/asus_kash/swerve_metrics/masqiller_tests/loc'
sys.path.insert(0, L); sys.path.insert(0, '/home/asus_kash/ros2_ws/src/masqiller_localization/scripts')
from replay import read_bag, st
import analyze
from slip_odometry import SIGNS, SlipOdomCore
gt = analyze.load(f'{L}/data/dev2.jsonl')[0]; tg = gt[:, 0]
def err(A, t0=20.0):
    A = np.array(A); A = A[A[:, 0] > t0]
    er = np.degrees(A[:, 1] - np.interp(A[:, 0], tg, gt[:, 4])); ep = np.degrees(A[:, 2] - np.interp(A[:, 0], tg, gt[:, 5]))
    return f'roll mean {er.mean():+.2f} rms {np.sqrt((er**2).mean()):.2f} | pitch mean {ep.mean():+.2f} rms {np.sqrt((ep**2).mean()):.2f} max {np.abs(ep).max():.2f} deg'
def load(path):
    sp = importlib.util.spec_from_file_location('m' + str(abs(hash(path))), path); m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m); return m
# ---------------- /imu/data_filtered: imu_complementary on the recorded /imu/data
imu = [m for _, m in read_bag(f'{L}/data/dev2_bag', ['/imu/data'])]
class Pub:
    def __init__(s): s.out = []
    def publish(s, o):
        q = o.orientation; t = o.header.stamp.sec + 1e-9 * o.header.stamp.nanosec
        s.out.append((t, math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)), math.asin(2 * (q.w * q.y - q.z * q.x))))
def comp(path, ab=None):
    M = load(path); o = M.Comp.__new__(M.Comp)
    o.tau, o.gate, o.calib, o.ki = 1.0, 0.15, 2.0, 0.02
    o.comp = False; o.a_body = [0.0, 0.0]; o.t_ab = None; o.v_prev = None
    o.r = o.p = o.y = 0.0; o.t = None; o.t0 = None; o.b = [0.0, 0.0, 0.0]; o.acc = [0.0, 0.0, 0.0, 0]
    if ab is not None: o.ab = ab
    o.pub = Pub()
    for m in imu: o.on_imu(m)
    return o.pub.out
rec = [(r[0], r[1], r[2]) for r in analyze.ATTD.get('/imu/data_filtered', [])]
print('/imu/data_filtered recorded           ', err(rec))
print('  current imu_complementary (replay)  ', err(comp('/home/asus_kash/ros2_ws/src/swerve_sim_env/scripts/roboterrain/imu_complementary.py')))
P04 = sys.argv[1]   # imu_complementary.py with 01+04 applied
drawn = [-0.502, -0.847, -0.041]
print('  patch 04, acc_bias = drawn          ', err(comp(P04, drawn)))
rng = np.random.default_rng(1)
for k in range(3):
    abr = [b + rng.normal(0, 0.02) for b in drawn]
    print(f'  patch 04, drawn + 2 mg residual #{k}  ', err(comp(P04, abr)))
# ---------------- /imu/attitude_fused: slip_odometry on a fused stream corrected to what the patched imu_fusion outputs
msgs = list(read_bag(f'{L}/data/dev2_bag', ['/joint_states', '/imu/data_fused', '/terrain/wheel_states', '/motor_model/state']))
CUR_G, CUR_A = np.array([0.017, 0.0331, 0.004]), np.array([-0.157, -0.092, -0.134])   # health03.py: current fusion error (c FAULTY)
P03_G, P03_A = np.array([-0.0001, -0.0004, 0.0001]), np.array([-0.127, -0.072, -0.016]) # after patch 03 (all healthy, gyro learnt)
def slip(dg, da):
    core = SlipOdomCore(); out = []; names = ['front_left', 'front_right', 'rear_left', 'rear_right']
    for topic, m in msgs:
        if topic == '/imu/data_fused':
            g = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]) + dg
            a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]) + da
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
    return out
rec = [(r[0], r[1], r[2]) for r in analyze.ATTD.get('/imu/attitude_fused', [])]
print('/imu/attitude_fused recorded          ', err(rec))
print('  replay, current fusion              ', err(slip(np.zeros(3), np.zeros(3))))
print('  patch 03 (gyro bias learnt)         ', err(slip(P03_G - CUR_G, P03_A - CUR_A)))
print('  patch 03+04 (+ accel calibration)   ', err(slip(P03_G - CUR_G, -CUR_A + rng.normal(0, 0.02, 3) * np.array([1, 1, 0]))))
print('  patch 04 alone (accel cal, c FAULTY)', err(slip(np.zeros(3), -CUR_A)))
