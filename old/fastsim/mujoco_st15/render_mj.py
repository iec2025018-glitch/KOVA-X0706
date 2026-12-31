#!/usr/bin/env python3
"""Offscreen renders of the MuJoCo masqiller (CAD visuals) in several poses -> results/render_*.png + a joint table.
Needs an OpenGL context: on Windows run it in the desktop session (scheduled task), not over SSH.
    python render_mj.py
"""
import os
import sys

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import masq_mj as M                                          # noqa: E402

OUT = os.path.join(HERE, 'results'); os.makedirs(OUT, exist_ok=True)


def pose(s, lift, width, steer, settle=1.0):
    s.reset(lift=np.asarray(lift, float).reshape(1, 4), width=np.asarray(width, float).reshape(1, 2), settle=0.3)
    s.set_modules(np.asarray(steer, float).reshape(1, 4), np.zeros((1, 4)))
    s.set_lift(np.asarray(lift, float).reshape(1, 4)); s.set_width(np.asarray(width, float).reshape(1, 2))
    s.step(int(settle / s.dt))


def main():
    s = M.MasqMJ(1, visual=True)
    m, d = s.models[0], s.datas[0]
    r = mujoco.Renderer(m, 720, 1280)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING; cam.trackbodyid = s.b_base
    shots = [('nominal', [0.0] * 4, [0, 0], [0] * 4, 135, -20, 1.1),
             ('lift80_wide', [0.08] * 4, [0.108, 0.108], [0] * 4, 60, -15, 1.2),
             ('narrow_crab', [0.04] * 4, [-0.12, -0.12], [1.2] * 4, 200, -25, 1.1),
             ('tripod_twist', [0.0, 0.08, 0.08, 0.0], [0.05, 0.05], [0.5, -0.5, -0.5, 0.5], 110, -10, 1.1)]
    for name, lift, width, steer, az, el, dist in shots:
        pose(s, lift, width, steer)
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam); img = r.render()
        _png(os.path.join(OUT, 'render_%s.png' % name), img)
        print(name, 'lift', np.round(s.lift[0], 3), 'width', np.round(s.width[0], 3), 'steer', np.round(s.delta[0], 2),
              'susp mm', np.round(s.susp[0] * 1e3, 1), flush=True)
    with open(os.path.join(OUT, 'model_joints.txt'), 'w') as fh:
        fh.write('masqiller MuJoCo model: %d bodies, %d joints, %d mimic equalities, %d CAD meshes, total mass %.3f kg\n' % (
            m.nbody, m.njnt, m.neq, m.nmesh, sum(m.body_mass)))
        for j in range(m.njnt):
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j); t = ['free', 'ball', 'slide', 'hinge'][m.jnt_type[j]]
            eq = [k for k in range(m.neq) if m.eq_obj1id[k] == j]
            extra = (' = %.4g x %s' % (m.eq_data[eq[0], 1], mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.eq_obj2id[eq[0]]))) if eq else ''
            fh.write('%-32s %-6s range %s%s\n' % (nm, t, np.round(m.jnt_range[j], 4) if m.jnt_limited[j] else 'free', extra))
    print('wrote', OUT)


def _png(path, img):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    plt.imsave(path, img)


if __name__ == '__main__':
    main()
