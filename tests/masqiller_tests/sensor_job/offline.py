"""Offline vibration numbers: the same Vibration + ImuFilter code, 0.75 m/s straight, IMU sampled at 400 Hz."""
import sys, os, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
from vibration_model import Vibration, mount_gain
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

print('speed 0.75 m/s      accel rms m/s2   gyro rms rad/s   tilt error from accel (deg)')
base = None
for name, kw in [('rigid, no filter', {}), ('soft mount 20 Hz', dict(fn=20.0)), ('low-pass 20 Hz', dict(filt='lp')),
                 ('low-pass + notch', dict(filt='notch')), ('soft mount + low-pass', dict(fn=20.0, filt='lp'))]:
    a, g, _ = run(**kw); base = base or (a, g)
    print(f'{name:22s} {a:7.3f} ({100*(1-a/base[0]):3.0f} % less) {g:8.4f} ({100*(1-g/base[1]):3.0f} %)   {np.degrees(a/9.81):5.2f}')
for lv in ('low', 'medium', 'high'):
    a, g, v = run(level=lv, sec=4)
    print(f'level {lv:6s}: accel {a:.2f} m/s2, gyro {g:.3f} rad/s | camera blur at 10 ms {v.blur_px(446.9,0.010):.2f} px, at 3 ms {v.blur_px(446.9,0.003):.2f} px '
          f'| lidar point wobble at 10 m {1000*10*v.angle_rms():.1f} mm | ToF at 1 m {1000*v.angle_rms():.2f} mm')
print('three IMUs on one plate: vibration is common to all, averaging removes 0 % of it (only independent sensor noise)')
