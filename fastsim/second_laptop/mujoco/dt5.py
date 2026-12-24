import sys, time, math; sys.path.insert(0, 'fastsim/mujoco')
import numpy as np, mujoco, masq_mj as M
for nsub in (5, 2):
    s = M.MasqMJ(1, nsub=nsub, visual=False, variant='gm37_555pm_12v_250rpm_enc', driver='vnh5019')
    fz = s.Fz[0].sum()
    s.set_modules(np.zeros((1, 4)), np.full((1, 4), 80.0)); s.step(300); top = s.V[0, 0]
    # hold on 25 deg (tilted gravity) and climb at 0.25 m/s on 20 deg
    M.set_gravity(s, 0, 0, math.radians(25)); s.reset(settle=0.4); s.set_modules(np.zeros((1, 4)), np.zeros((1, 4))); s.step(300); hold = s.V[0, 0]
    M.set_gravity(s, 0, 0, math.radians(20)); s.reset(settle=0.4); s.set_modules(np.zeros((1, 4)), np.full((1, 4), 6.25)); s.step(400); climb = s.V[0, 0]
    # lift twist stability
    M.set_gravity(s, 0, 0, 0); s.reset(settle=0.4); s.set_lift(np.array([[0, 0.08, 0.08, 0]])); s.step(800)
    t0 = time.perf_counter(); s.step(500); el = time.perf_counter() - t0
    print('nsub %d dt %.3f: Fz sum %.1f N, top %.3f m/s, hold25 v %.4f, climb20 v %.3f, twist susp mm %s, %.0f ticks/s' % (
        nsub, s.m0.opt.timestep, fz, top, hold, climb, np.round(s.susp[0] * 1e3, 1), 500 / el))
