import sys, os, numpy as np
sys.path.insert(0, os.path.expanduser("~/ros2_ws/src/swerve_sim_env/scripts/roboterrain"))
from vibration_model import Vibration
from vib_filter import ImuFilter
FS = 400.0
W = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']

def run(level='medium', fn=0.0, filt=None, speed=0.75, sec=20):
    v = Vibration(level, fn); v.set_joints(W, [speed / 0.04] * 4)
    f = ImuFilter(20.0, filt == 'notch') if filt else None
    out = []
    for i in range(int(sec * FS)):
        a, g = v.imu(i / FS, 1 / FS); x = list(a) + list(g)
        if f: x = f.step(x, FS, speed / 0.04 * 19 / (2 * np.pi))
        out.append(x)
    x = np.array(out[int(FS):])
    return np.sqrt((x[:, :3] ** 2).sum(1).mean()), np.sqrt((x[:, 3:] ** 2).sum(1).mean()), v

