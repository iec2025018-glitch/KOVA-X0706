#!/usr/bin/env python3
"""Steering stepper torque check: PR42HS40-1504 + 3:1. Run: ~/.venvs/masq_rl/bin/python steer_torque.py"""
import numpy as np, mujoco, xml.etree.ElementTree as ET
URDF = '/home/asus_kash/ros2_ws/src/masqiller_description/urdf/masqiller.urdf.xacro'
G = 9.81
root = ET.parse(URDF).getroot()

# ---- URDF: masses, CoM, wheel positions (default electronics / xacro branches included once) ----
def num(s):
    try: return [float(x) for x in s.split()]
    except ValueError: return [0.0, 0.0, 0.0]
links, joints = {}, {}
for L in root.iter('link'):
    i = L.find('inertial')
    if i is None or L.get('name') is None: continue
    o = i.find('origin'); I = i.find('inertia')
    try: m = float(i.find('mass').get('value'))
    except ValueError: continue
    links.setdefault(L.get('name'), (m, np.array(num(o.get('xyz', '0 0 0') if o is not None else '0 0 0')),
                                     float(I.get('izz')) if I is not None else 0.0))
for j in root.iter('joint'):
    c, p = j.find('child'), j.find('parent')
    if c is None: continue
    o = j.find('origin')
    joints.setdefault(c.get('link'), (p.get('link'), np.array(num(o.get('xyz', '0 0 0') if o is not None else '0 0 0')), j.get('name')))

def pos(link, width=0.0, lift=0.0):
    p = np.zeros(3)
    while link in joints:
        parent, xyz, name = joints[link]
        p = p + xyz
        if name == 'width_left_joint': p[1] += width
        if name == 'width_right_joint': p[1] -= width
        if name and name.endswith('lift_joint'): p[2] -= lift
        link = parent
    return p

wheels = ['front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel']
M = sum(v[0] for v in links.values())
print(f'URDF mass in file {M:.2f} kg (sim spawns 16.31 with 555 + electronics)')
for width, lift in ((0, 0), (-0.12, 0), (-0.12, 0.08), (0.108, 0.08)):
    com = sum(m * (pos(n, width, lift) + c) for n, (m, c, _) in links.items()) / M
    w = np.array([pos(n, width, lift) for n in wheels])
    track, base = np.ptp(w[:, 1]), np.ptp(w[:, 0])
    h = com[2] - w[:, 2].mean() + 0.04
    worst = max((0.5 + np.sign(x - w[:, 0].mean()) * (com[0] - w[:, 0].mean()) / base) *
                (0.5 + np.sign(y - w[:, 1].mean()) * (com[1] - w[:, 1].mean()) / track) for x, y, _ in w)
    a = np.radians(20)
    side = 16.31 * G * (np.cos(a) / 4 + np.sin(a) * h / (2 * track))
    print(f'width {width:+.3f} lift {lift:.2f}: track {track*1000:.0f} mm, CoM height {h*1000:.0f} mm, '
          f'flat max wheel load {16.31*G*worst:.1f} N, 20 deg side slope {side:.1f} N')

# steered assembly (everything below one steer joint)
def under(link, top):
    while link in joints:
        if link == top: return True
        link = joints[link][0]
    return False
top = 'front_left_steer'
ms, mr, Iz = 0, np.zeros(2), 0
for n, (m, c, izz) in links.items():
    if under(n, top):
        r = (pos(n) + c - pos(top))[:2]
        ms += m; mr += m * r; Iz += izz + m * r @ r
rotor = 54e-7 * 9          # kg m^2: typical 40 mm NEMA17 rotor (assumed) through 3:1
print(f'steered assembly {ms:.3f} kg, m*r {np.linalg.norm(mr):.4f} kg m, Izz about axis {Iz:.5f} + rotor {rotor:.5f}')

# ---- scrub radius of a patch a (rolling dir) x b (tyre width), uniform pressure ----
def reff(a, b, n=400):
    x = (np.arange(n) + .5) / n * a - a / 2; y = (np.arange(n) + .5) / n * b - b / 2
    X, Y = np.meshgrid(x, y); return np.hypot(X, Y).mean()

# ---- MuJoCo cross-check: patch of small spheres pressed with N, yawed slowly; torque read at the yaw motor ----
def mj_torque(a, b, N, mu, nx=5, ny=11):
    xs, ys = np.linspace(-a/2, a/2, nx) * (nx - 1) / nx if nx > 1 else [0], np.linspace(-b/2, b/2, ny) * (ny - 1) / ny
    xs = (np.arange(nx) + .5) / nx * a - a / 2; ys = (np.arange(ny) + .5) / ny * b - b / 2
    geoms = ''.join(f'<geom type="sphere" size="0.0008" pos="{x} {y} 0" mass="{0.1/(nx*ny)}" condim="3" '
                    f'friction="{mu} 0.0001 0.0001" priority="1"/>' for x in xs for y in ys)
    xml = f'''<mujoco><option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10" gravity="0 0 {-N/0.2}"/>
    <worldbody><geom type="plane" size="1 1 .1"/>
    <body pos="0 0 0.0008"><joint name="z" type="slide" axis="0 0 1" damping="20"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
    <body><joint name="yaw" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>{geoms}</body></body></worldbody>
    <actuator><velocity joint="yaw" kv="1"/></actuator></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    out, fz, f = [], [], np.zeros(6)
    for k in range(8000):
        d.ctrl[0] = 0.0 if k < 2000 else 0.5
        mujoco.mj_step(m, d)
        if k > 6000:
            out.append(d.actuator_force[0]); s = 0.0
            for c in range(d.ncon):
                mujoco.mj_contactForce(m, d, c, f); s += f[0]
            fz.append(s)
    assert not any(w.number for w in d.warning), 'MuJoCo unstable'
    return float(np.mean(out)), float(np.mean(fz))

print('\npatch a x b mm | r_eff mm | analytic T | MuJoCo T | MuJoCo N   (N=40 N, mu=0.8)')
for a, b in ((0.008, 0.030), (0.015, 0.030), (0.025, 0.030)):
    r = reff(a, b); t = 0.8 * 40 * r
    tm, fn = mj_torque(a, b, 40, 0.8, nx=8, ny=16)
    print(f'{a*1000:4.0f} x {b*1000:.0f} | {r*1000:5.2f} | {t:.3f} | {tm:.3f} ({(tm/t-1)*100:+.0f} %) | {fn:.1f}')

# ---- available ----
TH = 4.2 * 0.0980665        # N m, reseller figure
print(f'\nholding torque {TH:.3f} N m')
avail = {}
for irms in (1.0, 1.4):
    tm = TH * irms / 1.5 * 0.9          # sine RMS vs 1.5 A two-phase-on rating; 0.9 low-speed running derate
    avail[irms] = (tm * 3 * 0.70, tm * 3 * 0.95)
    print(f'{irms} A RMS: at the wheel axis {avail[irms][0]:.2f} .. {avail[irms][1]:.2f} N m (eff 0.70 .. 0.95)')

other = 0.05 + (Iz + rotor) * 30 + np.linalg.norm(mr) * G * np.sin(np.radians(20))
print(f'other torques: friction 0.05 (assumed) + inertia at 30 rad/s^2 {(Iz+rotor)*30:.3f} + gravity on 20 deg '
      f'{np.linalg.norm(mr)*G*np.sin(np.radians(20)):.3f} = {other:.2f} N m')
cases = [('flat, dirt', 0.5, 40, .0090), ('flat, concrete', 0.8, 40, .0090), ('flat, grippy floor', 1.0, 40, .0108),
         ('rough: tread-edge contact', 0.8, 40, .015), ('20 deg side slope, narrow', 0.8, 66, .0090),
         ('two wheels carry it (bump)', 0.8, 80, .0090), ('+6 kg payload, flat', 0.8, 55, .0090),
         ('worst: grippy, edge, 80 N', 1.2, 80, .015)]
print('\ncase | need N m | margin at 1.0 A (low..high) | margin at 1.4 A')
for n, mu, N, r in cases:
    need = mu * N * r + other
    print(f'{n:28s} | {need:.2f} | ' + ' | '.join(f'{avail[i][0]/need:.2f} .. {avail[i][1]/need:.2f}' for i in (1.0, 1.4)))
print('\nif the tyre is off the steering axis by e (wheel held): extra mu*N*e at 0.8, 40 N:',
      ', '.join(f'{e} mm {0.8*40*e/1000:.2f}' for e in (5, 10, 20)))
