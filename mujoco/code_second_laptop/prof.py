import sys, time; sys.path.insert(0, 'C:/Users/asus/masq_rl/fastsim/mujoco')
import numpy as np, mujoco, masq_mj as M
for th in (1, 4):
    s = M.MasqMJ(64, threads=th); s.set_twist(0.3)
    t0 = time.time(); s.step(100); el = time.time() - t0
    print('threads', th, 'N 64: %.1f env-ticks/s  (%.0f us/env-tick)' % (64 * 100 / el, el / 6400 * 1e6))
m, d = s.models[0], s.datas[0]
t0 = time.time()
for _ in range(2000): mujoco.mj_step(m, d, nstep=5)
print('raw mj_step nstep5: %.1f us' % ((time.time() - t0) / 2000 * 1e6), 'ncon', d.ncon)
