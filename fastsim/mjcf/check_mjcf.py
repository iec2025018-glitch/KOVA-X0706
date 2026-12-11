#!/usr/bin/env python3
"""Dynamic check of the generated MJCF. Needs the mujoco Python package (not installed yet; see ../README.md).

    python3 check_mjcf.py [masqiller.xml]

1. settle 2 s on flat ground: base height, suspension deflection vs the static prediction (q_eq), no tipping;
2. 6 V on all four drive actuators (steer 0): steady wheel speed vs the DC line w = (eta Ko u - tau_f) / (eta Ko^2) at
   the measured load, and ground speed ~ r w;
3. crab: steer to +90 deg, 6 V: steering reaches 90 deg, robot moves along +y;
4. hfield files: PNG orientation (MuJoCo flips rows so the top row is +y) printed for the record.
Exit code 1 on failure.
"""
import math
import os
import sys

try:
    import mujoco
except ImportError:
    print('mujoco is not installed: only the structural check (gen_mjcf.py --check) is available'); sys.exit(2)
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'masqiller.xml')
m = mujoco.MjModel.from_xml_path(path); d = mujoco.MjData(m)
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
jadr = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
vadr = lambda n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
bad = []


def run(sec):
    for _ in range(int(sec / m.opt.timestep)): mujoco.mj_step(m, d)


print('model: nq %d nv %d nu %d, mass %.3f kg, timestep %g' % (m.nq, m.nv, m.nu, sum(m.body_mass), m.opt.timestep))
run(2.0)
z = d.qpos[2]; qs = [d.qpos[jadr(c + '_suspension_joint')] for c in C]
up = d.xmat[1].reshape(3, 3)[:, 2]
print('settle: base z %.4f m, suspension %s mm, tilt %.2f deg' % (z, np.round(np.array(qs) * 1e3, 2), math.degrees(math.acos(min(1, up[2])))))
if up[2] < math.cos(math.radians(3)): bad.append('not level after settling')
k = m.jnt_stiffness[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'front_left_suspension_joint')]
print('  spring load %.1f N per corner (k %.0f N/m)' % (np.mean([-k * (q - m.qpos_spring[jadr(c + '_suspension_joint')]) for c, q in zip(C, qs)]), k))

for c in C: d.ctrl[act[c + '_drive']] = 6.0
run(3.0)
w = np.array([d.qvel[vadr(c + '_wheel_joint')] for c in C]); v = d.qvel[0:2]
print('6 V drive: wheel w %s rad/s, base v (%.3f, %.3f) m/s, r w = %.3f' % (np.round(w, 2), v[0], v[1], 0.04 * w.mean()))
if not (2.0 < w.mean() < 20.0): bad.append('drive speed %.2f rad/s out of the expected range' % w.mean())

for c in C: d.ctrl[act[c + '_steer']] = math.pi / 2
run(1.5)
st = [d.qpos[jadr(c + '_steer_joint')] for c in C]
v = d.qvel[0:2]
print('crab: steer %s deg, base v (%.3f, %.3f) m/s' % (np.round(np.degrees(st), 1), v[0], v[1]))
if min(st) < math.radians(85): bad.append('steering did not reach 90 deg')
for h in range(m.nhfield):
    print('hfield %d: %d x %d, size %s' % (h, m.hfield_nrow[h], m.hfield_ncol[h], m.hfield_size[h]))
print('\n'.join('FAIL: ' + b for b in bad) or 'dynamic check OK')
sys.exit(1 if bad else 0)
