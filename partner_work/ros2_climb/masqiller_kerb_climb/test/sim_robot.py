"""One MuJoCo rover that looks like the real one from outside: named joints, IMU quaternion, 640x480 depth picture, controller commands in.
Sensor errors as in sensor_climb/climb_mujoco.py. Needs the training kit (dev_kit)."""
import math
import os
import sys

import numpy as np

C4 = ('front_left', 'front_right', 'rear_left', 'rear_right'); F = 1.5184


class SimRobot:
    def __init__(s, kit, kerb_mm, seed, steps=1):
        os.environ['HOME'] = kit; sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
        import tasks_env as T, masq_mj as M
        T.YOS_TASKS = {}; H = kerb_mm / 1000; s.H, s.steps, s.T = H, steps, T
        class Env(T.MultiTaskEnv):
            def _setup_steps(self, i, hard, mu):
                x0 = 1.05 + .2 * np.random.default_rng(1000 * seed + i).random(); self._floor(i, x0=-3, x1=x0)
                for q in range(steps): self._box(i, 1 + q, x0 + q * 1.3, x0 + (q + 1) * 1.3 if q + 1 < steps else 7., -4., 4., H * (q + 1), zbot=-.2, col='kerb')
                self.goal[i] = (9, 0, 0)
        s.e = Env(1, seed=seed, randomize=True, motor_class='m555', auto_reset=False, fixed=['steps']); s.e.reset(seed=seed); s.s = s.e.sim; s.urdf = M.mj_urdf_text()
        g = s.g = np.random.default_rng([seed, 0, 5]); s.mis = np.radians(g.uniform(-.5, .5, 2)); s.dscale = 1 + g.normal(0, .01); s.gb = g.normal(0, .001); s.wpos = g.uniform(-50, 50, 4)
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')); import climb_bridge as B
        R, s.t = B.camera_pose(s.urdf); s.R = R @ B.rpy_matrix(s.mis[1], s.mis[0], 0); s.f = 320 / math.tan(F / 2); s.K = (s.f, s.f, 320., 240.)
        u, v = np.meshgrid(np.arange(640), np.arange(480)); s.ray = np.stack([(u - 320.) / s.f, (v - 240.) / s.f, np.ones_like(u, float)], -1).reshape(-1, 3)
        s.lift = s.s.lift[0].copy()
    def time(s): return float(s.s.t[0])
    def joints(s):
        q, n = s.s, s.e.rng.normal(0, 1, 16); J = {}
        for k, c in enumerate(C4): J[f'{c}_steer_joint'] = (q.delta[0, k] + .003 * n[k], 0.); J[f'{c}_lift_joint'] = (q.lift[0, k] + .001 * n[4 + k], 0.); J[f'{c}_suspension_joint'] = (q.susp[0, k] + .0005 * n[8 + k], 0.); J[f'{c}_wheel_joint'] = (s.wpos[k], q.w[0, k] * s.e.odo_scale[0])
        J['width_left_joint'], J['width_right_joint'] = (q.width[0, 0], 0.), (q.width[0, 1], 0.); N = sorted(J)                      # alphabetical, like joint_state_broadcaster may do: not the corner order
        return N, [J[k][0] for k in N], [J[k][1] for k in N]
    def imu(s):
        q, n = s.s, s.e.rng.normal(0, 1, 3); r, p = q.roll[0] + s.e.imu_bias[0, 0] + .003 * n[0], q.pitch[0] + s.e.imu_bias[0, 1] + .003 * n[1]; cr, sr, cp, sp = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2)
        return (sr * cp, cr * sp, -sr * sp, cr * cp), float(q.sens[0, 6] + s.gb + .002 * n[2])
    def depth(s):
        d = s.s.datas[0]; b = s.s.b_base; Rb = d.xmat[b].reshape(3, 3); o = d.xpos[b] + Rb @ s.t; W = s.ray @ (Rb @ s.R).T; W = np.where(np.abs(W) < 1e-9, 1e-9, W); z = np.full(len(W), np.inf)
        for x0, x1, y0, y1, zt in s.e.boxes[0][s.e.boxes[0, :, 4] > -5]:
            a, c = (np.array([x0, y0, -1.]) - o) / W, (np.array([x1, y1, zt]) - o) / W; lo, hi = np.minimum(a, c).max(1), np.maximum(a, c).min(1); z = np.where((hi >= lo) & (lo > 0), np.minimum(z, lo), z)
        z = np.where((z > .2) & (z < 10), z * s.dscale, np.nan); z = z + s.g.normal(0, 1, len(z)) * .004 * z ** 2; z[s.g.random(len(z)) < .05] = np.nan; return z.reshape(480, 640).astype(np.float32)
    def step(s, steer, wheel, lift, width):
        a = np.zeros((1, s.T.ACT_DIM)); a[0, :4] = np.asarray(steer) / (math.pi / 2); a[0, 4:8] = np.asarray(wheel) / 10; a[0, 8:12] = (np.asarray(lift) - .04) / .04; a[0, 12:14] = (width - .006) / .114
        t = s.time(); s.e.step(a); s.wpos = s.wpos + s.s.w[0] * s.e.odo_scale[0] * (s.time() - t)
    def on_top(s): return bool(s.s.xw[0, :, 0].min() > s.e.boxes[0, s.steps, 0] and s.s.xw[0, :, 2].min() - s.s.r > s.H * s.steps - .02)
    def tilt(s): return math.degrees(float(s.e._tilt()[0]))
