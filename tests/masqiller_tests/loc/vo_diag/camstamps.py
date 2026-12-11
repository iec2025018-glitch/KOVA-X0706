import sys, numpy as np
sys.path.insert(0, '/home/asus_kash/swerve_metrics/masqiller_tests/loc')
from replay import read_bag, st
bag='/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev2_bag'
c, d, vo = [], [], []
for topic, m in read_bag(bag, ['/camera/camera_info','/camera/depth/camera_info','/visual_odom']):
    (c if topic=='/camera/camera_info' else d if topic=='/camera/depth/camera_info' else vo).append(st(m))
c, d = np.array(c), np.array(d)
print(len(c), len(d), c[:10], d[:10])
print('colour dt', np.unique(np.round(np.diff(c),3), return_counts=True))
print('depth dt', np.unique(np.round(np.diff(d),3), return_counts=True))
near = np.array([np.min(np.abs(d - t)) for t in c])
print('nearest depth offset hist', np.histogram(near, bins=[0,0.001,0.01,0.02,0.03,0.05,0.1,1])) 
print('frac colour with depth <=0.02:', np.mean(near<=0.02))
print('phase colour mod 0.1', np.unique(np.round(c%0.1,3), return_counts=True))
print('phase depth mod 0.1', np.unique(np.round(d%0.1,3), return_counts=True))
print('vo stamps', np.round(vo[:20],2), len(vo))
