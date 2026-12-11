import sys, math, numpy as np
sys.path.insert(0, '/home/asus_kash/swerve_metrics/masqiller_tests/loc'); sys.path.insert(0, '/home/asus_kash/ros2_ws/src/masqiller_description/scripts')
from replay import read_bag, st
import analyze
from imu_fusion import rpy_matrix
def tilt(a):  # roll, pitch (deg) from specific force
    return math.degrees(math.atan2(a[1], a[2])), math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2])))
# URDF turn-on offsets (chip frames) and mounts
b = {'a': np.array([-0.149952, -0.214211, 0.00614573]), 'b': np.array([0.0287377, 0.1638, -0.275]), 'c': np.array([0.194638, -0.0508288, -0.0512909])}
R = {'a': rpy_matrix(0, 0, 0), 'b': rpy_matrix(0, 0, math.pi/2), 'c': rpy_matrix(0, -math.pi/2, -math.pi/2)}
body = {k: R[k] @ b[k] for k in b}
for k in body: print('unit', k, 'accel offset in body', np.round(body[k], 3))
med = np.median(np.array(list(body.values())), axis=0); mean = np.mean(np.array(list(body.values())), axis=0)
print('median', np.round(med, 3), 'mean', np.round(mean, 3))
g = np.array([0, 0, 9.80665])
print('predicted tilt err (roll, pitch) deg: median-of-3', np.round(tilt(g + med), 2), ' mean-of-3', np.round(tilt(g + mean), 2))
single = np.array([-0.502, -0.847, -0.041])
print('single /imu turn-on accel bias', single, '-> predicted (roll, pitch)', np.round(tilt(g + single), 2))
# measured: mean specific force while GT flat and static
gt = analyze.load('/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev2.jsonl')[0]
acc = {'/imu/data': [], '/imu/data_fused': []}
for topic, m in read_bag('/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev2_bag', list(acc)):
    a = m.linear_acceleration; acc[topic].append((st(m), a.x, a.y, a.z))
for k, v in acc.items():
    A = np.array(v)
    vx = np.interp(A[:, 0], gt[1:, 0], np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / np.diff(gt[:, 0]))
    s = A[(A[:, 0] < 9.0)]  # robot at rest before the patterns start
    m_ = s[:, 1:].mean(0)
    print(k, 'rest (t<9 s) mean f', np.round(m_, 3), 'n', len(s), '-> tilt (roll, pitch)', np.round(tilt(m_), 2))
    allm = A[:, 1:].mean(0); print(k, 'whole-run mean f', np.round(allm, 3), '-> tilt', np.round(tilt(allm), 2))
