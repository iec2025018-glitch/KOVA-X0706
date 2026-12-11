#!/usr/bin/env python3
"""Generate a MuJoCo MJCF model of the masqiller 4-wheel swerve rover from the real (xacro-processed) URDF.

    python3 gen_mjcf.py                                   # masqiller.xml: flat ground, lift 0, width 0, 330 rpm / VNH5019
    python3 gen_mjcf.py --terrain slope:15 --lift 0.04 --width 0.05 --surface grass -o masq_slope15.xml
    python3 gen_mjcf.py --terrain step:0.03               # 30 mm step at x = 1.0
    python3 gen_mjcf.py --terrain hfield:rubicon          # RoboTerrain Rubicon heightmap (37.5 x 37.5 x 5 m)
    python3 gen_mjcf.py --terrain hfield:/path/h.png:20:20:2   # any PNG: size_x:size_y:z_max (m)
    python3 gen_mjcf.py --terrain hfield:example          # writes a small 16-bit bumpy example PNG next to the XML
    python3 gen_mjcf.py --check                           # structural validation only (no mujoco needed)

Model (masses, inertias, joint limits, springs from the URDF; numbers printed by --info):
  * chassis: one free body = every link that is not below a steer joint, lumped at the chosen lift / width (both are
    slow lead-screw / rack axes: modelled as a configuration OFFSET, i.e. regenerate the XML to change them).
  * per corner: steer body (hinge z, +-90 deg, position servo with the 1.2 N m limit) -> wheel carrier (slide z =
    the suspension: stiffness 1910 N/m, damping 67 N s/m, range -25..+9.5 mm; springref = the Gazebo free position:
    JointPositionController initial_position -16.4 mm after the bundle, legacy springReference -19.2 mm before)
    -> wheel (hinge y, cylinder r 40 mm x 30 mm).
  * wheel actuators (--wheel dc, default): a voltage-controlled DC motor + gearbox per wheel:
        tau = eta Ko / R * u - eta Ko^2 / R * qdot        (u = armature volts, ctrl range +- battery voltage)
    as a <general> actuator (gain eta Ko/R, affine bias -eta Ko^2/R), rotor inertia reflected through the gearbox as
    joint armature (J_rotor N^2) and the no-load current as joint frictionloss (eta Ko I0). R includes the driver's
    on-resistance (VNH5019 0.05 ohm, L298N 0.65 ohm); the driver current limit sets forcerange. NOT in MJCF (do it
    in the Python control loop, as fastsim/lite does): the duty PI speed loop, the L298N 1.9 V drop, the LiPo
    OCV / sag and gearbox back-drive friction. --wheel velocity gives the Gazebo ideal velocity servo instead
    (kv 50, +-1.5 N m) for sim-to-sim checks against runs with motor_model:=false.
  * tyre: MuJoCo soft contact, friction mu from the grip preset (wheel geoms priority 1 so their friction wins).
    Slip compliance (c_long / c_lat of the presets) has no direct MJCF equivalent: solref / solimp are set stiff.
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import masq_params as P   # noqa: E402

CORNERS = ['front_left', 'front_right', 'rear_left', 'rear_right']
RUBICON_PNG = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/roboterrain/rubicon/materials/textures/Heightmap.png')
G = 9.81


def f(*v, p=6):
    return ' '.join(('%.' + str(p) + 'g') % float(x) for x in v)


def quat_of(R):
    """Rotation matrix -> MuJoCo quaternion (w x y z)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2; w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s; y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s; y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s; y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    q = np.array([w, x, y, z]); return q / np.linalg.norm(q) * (1 if q[0] >= 0 else -1)


def inertial(parent, m, c, I):
    # MuJoCo fullinertia order: ixx iyy izz ixy ixz iyz (about the CoM, in the body frame)
    ET.SubElement(parent, 'inertial', pos=f(*c), mass=f(m), fullinertia=f(I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]))


def build(lift=0.0, width=0.0, variant=None, driver=None, surface='default', terrain='flat', wheel='dc', vbat=None,
          timestep=0.002, out_dir=HERE, urdf=None):
    u = P.Urdf(open(urdf).read() if urdf else None); rp = P.robot_params(u); mp = P.motor_params(variant, driver); grip = P.grip_presets()
    if surface not in grip:
        raise SystemExit('unknown surface %r (have %s)' % (surface, ', '.join(grip)))
    mu = grip[surface]['mu']
    if not (rp['lift_lo'] - 1e-9 <= lift <= rp['lift_hi'] + 1e-9): raise SystemExit('lift out of range')
    if not (rp['width_lo'] - 1e-9 <= width <= rp['width_hi'] + 1e-9): raise SystemExit('width out of range')

    k, ref, lo, hi = rp['k_susp'], rp['spring_ref'], rp['susp_lo'], rp['susp_hi']
    T = u.fk(P.config_q(lift, width, 0.0, 0.0))
    corner_links = {c: set(u.subtree(c + '_steer')) for c in CORNERS}
    below = set().union(*corner_links.values())
    chassis_links = [l for l in u.links if l not in below]
    Mc, Cc, Ic = u.lump(chassis_links, T)
    M_all = sum(m for m, *_ in u.links.values())
    # static suspension deflection: each spring carries (total - its unsprung carrier+wheel) / 4 at rest on flat ground
    m_carrier = sum(u.links[l][0] for l in (CORNERS[0] + '_wheel_carrier', CORNERS[0] + '_wheel'))
    q_eq = ref + (M_all - 4 * m_carrier) * G / 4 / k
    # base_footprint height so the wheels touch z = 0 with the springs at q_eq
    Tq = u.fk(P.config_q(lift, width, q_eq, 0.0))
    z0 = rp['wheel_radius'] - np.mean([Tq[c + '_wheel'][2, 3] for c in CORNERS])

    root = ET.Element('mujoco', model='masqiller')
    ET.SubElement(root, 'compiler', angle='radian', autolimits='true')
    ET.SubElement(root, 'option', timestep=f(timestep), integrator='implicitfast', gravity='0 0 -9.81', cone='elliptic', impratio='10')
    size = ET.SubElement(root, 'size'); size.set('memory', '32M')
    vis = ET.SubElement(root, 'visual'); ET.SubElement(vis, 'global', offwidth='1280', offheight='720')
    ET.SubElement(root, 'statistic', center='0 0 0.15', extent='1.2')
    default = ET.SubElement(root, 'default')
    d_robot = ET.SubElement(default, 'default', {'class': 'robot'})
    ET.SubElement(d_robot, 'geom', contype='2', conaffinity='1', condim='3', rgba='0.55 0.6 0.65 1')
    d_wheel = ET.SubElement(default, 'default', {'class': 'wheel'})
    # wheels: priority 1 so the wheel friction is used (MuJoCo otherwise takes the max of the two geoms); torsional /
    # rolling coefficients small; condim 6 would add rolling friction we do not want
    ET.SubElement(d_wheel, 'geom', contype='2', conaffinity='1', condim='3', priority='1', friction=f(mu, 0.005, 0.0001),
                  solref='0.004 1', solimp='0.95 0.99 0.001', rgba='0.1 0.1 0.1 1')
    d_ter = ET.SubElement(default, 'default', {'class': 'terrain'})
    ET.SubElement(d_ter, 'geom', contype='1', conaffinity='1', condim='3', friction=f(mu, 0.005, 0.0001), rgba='0.45 0.5 0.4 1')

    asset = ET.SubElement(root, 'asset')
    ET.SubElement(asset, 'texture', name='grid', type='2d', builtin='checker', width='512', height='512', rgb1='.35 .4 .35', rgb2='.3 .35 .3')
    ET.SubElement(asset, 'material', name='grid', texture='grid', texrepeat='8 8', reflectance='0')
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='0 0 6', dir='0 0 -1', directional='true')
    spawn_z = add_terrain(world, asset, terrain, out_dir)

    # ---------------------------------------------------------------------------- chassis (free body = base_footprint)
    base = ET.SubElement(world, 'body', name='base_footprint', pos=f(0, 0, z0 + spawn_z), childclass='robot')
    ET.SubElement(base, 'freejoint', name='root')
    inertial(base, Mc, Cc, Ic)
    for l in chassis_links:
        for i, cg in enumerate(u.links[l][3]):
            A = T[l].copy(); B = np.eye(4); B[:3, :3] = P.rpy_matrix(cg['rpy']); B[:3, 3] = cg['xyz']; A = A @ B
            g = dict(name='%s_col%d' % (l, i), pos=f(*A[:3, 3]), quat=f(*quat_of(A[:3, :3])))
            if cg['type'] == 'box': g.update(type='box', size=f(*(np.asarray(cg['size']) / 2)))
            elif cg['type'] == 'cylinder': g.update(type='cylinder', size=f(cg['radius'], cg['length'] / 2))
            else: continue
            ET.SubElement(base, 'geom', g)
    ET.SubElement(base, 'site', name='imu', pos=f(*T['imu_link'][:3, 3]), size='0.01')
    ET.SubElement(base, 'site', name='cog', pos=f(*Cc), size='0.008', rgba='1 0 0 1')

    # ---------------------------------------------------------------------------- corners
    for c in CORNERS:
        stj = u.joints[c + '_steer_joint']; sj = u.joints[c + '_suspension_joint']; wj = u.joints[c + '_wheel_joint']
        Ts = T[c + '_steer']
        steer = ET.SubElement(base, 'body', name=c + '_steer', pos=f(*Ts[:3, 3]), quat=f(*quat_of(Ts[:3, :3])))
        ms, cs, Is = u.lump([l for l in corner_links[c] if l not in (c + '_wheel_carrier', c + '_wheel')], T, Ts)
        inertial(steer, ms, cs, Is)
        ET.SubElement(steer, 'joint', name=c + '_steer_joint', type='hinge', axis=f(*stj['axis']),
                      range=f(stj['lower'], stj['upper']), damping=f(max(stj['damping'], 0.3)), armature='0.002')
        A = np.linalg.inv(Ts) @ T[c + '_wheel_carrier']
        carrier = ET.SubElement(steer, 'body', name=c + '_wheel_carrier', pos=f(*A[:3, 3]), quat=f(*quat_of(A[:3, :3])))
        mcar, ccar, Icar = u.lump([c + '_wheel_carrier'], T, T[c + '_wheel_carrier'])
        inertial(carrier, mcar, ccar, Icar)
        # Gazebo spring (JointPositionController p_gain / initial_position / d_gain, or legacy springStiffness /
        # springReference + <dynamics damping>) == MuJoCo stiffness / springref / damping: f = -k (q - ref) - d qdot
        ET.SubElement(carrier, 'joint', name=c + '_suspension_joint', type='slide', axis=f(*sj['axis']), range=f(lo, hi),
                      stiffness=f(k), springref=f(ref), damping=f(rp['susp_damping']), ref='0')
        Aw = np.linalg.inv(T[c + '_wheel_carrier']) @ T[c + '_wheel']
        wb = ET.SubElement(carrier, 'body', name=c + '_wheel', pos=f(*Aw[:3, 3]), quat=f(*quat_of(Aw[:3, :3])))
        mw, cw, Iw = u.lump([c + '_wheel'], T, T[c + '_wheel'])
        inertial(wb, mw, cw, Iw)
        if wheel == 'dc':
            arm = mp['rotor_inertia'] * mp['N'] ** 2
            ET.SubElement(wb, 'joint', name=c + '_wheel_joint', type='hinge', axis=f(*wj['axis']),
                          armature=f(arm), frictionloss=f(mp['eta'] * mp['Ko'] * mp['I0']), damping='0')
        else:
            ET.SubElement(wb, 'joint', name=c + '_wheel_joint', type='hinge', axis=f(*wj['axis']),
                          damping=f(wj['damping']), frictionloss=f(wj['friction']))
        ET.SubElement(wb, 'geom', {'class': 'wheel', 'name': c + '_tyre', 'type': 'cylinder', 'euler': '1.5707963 0 0',
                                   'size': f(rp['wheel_radius'], rp['wheel_width'] / 2)})

    # ---------------------------------------------------------------------------- actuators
    act = ET.SubElement(root, 'actuator')
    Rt = mp['R_motor'] + mp['R_drv']; eta, Ko = mp['eta'], mp['Ko']
    vmax = vbat if vbat else 4.2 * mp['cells']
    for c in CORNERS:
        ET.SubElement(act, 'position', name=c + '_steer', joint=c + '_steer_joint', kp='20', ctrlrange=f(rp['steer_lo'], rp['steer_hi']),
                      forcerange=f(-rp['steer_effort'], rp['steer_effort']))
    for c in CORNERS:
        if wheel == 'dc':
            ET.SubElement(act, 'general', name=c + '_drive', joint=c + '_wheel_joint', gaintype='fixed', gainprm=f(eta * Ko / Rt),
                          biastype='affine', biasprm=f(0, 0, -eta * Ko * Ko / Rt), ctrlrange=f(-vmax, vmax),
                          forcerange=f(-eta * Ko * mp['i_lim'], eta * Ko * mp['i_lim']))
        else:
            ET.SubElement(act, 'velocity', name=c + '_drive', joint=c + '_wheel_joint', kv='50', ctrlrange=f(-rp['wheel_vel_limit'], rp['wheel_vel_limit']),
                          forcerange=f(-rp['wheel_effort'], rp['wheel_effort']))

    # ---------------------------------------------------------------------------- sensors
    sen = ET.SubElement(root, 'sensor')
    ET.SubElement(sen, 'framepos', name='base_pos', objtype='body', objname='base_footprint')
    ET.SubElement(sen, 'framequat', name='base_quat', objtype='body', objname='base_footprint')
    ET.SubElement(sen, 'gyro', name='imu_gyro', site='imu'); ET.SubElement(sen, 'accelerometer', name='imu_acc', site='imu')
    for c in CORNERS:
        for j in ('steer', 'suspension', 'wheel'):
            ET.SubElement(sen, 'jointpos', name='%s_%s_pos' % (c, j), joint='%s_%s_joint' % (c, j))
        ET.SubElement(sen, 'jointvel', name=c + '_wheel_vel', joint=c + '_wheel_joint')
        ET.SubElement(sen, 'actuatorfrc', name=c + '_drive_frc', actuator=c + '_drive')

    info = dict(mass_total=M_all, mass_chassis=Mc, chassis_com=Cc.tolist(), q_eq=q_eq, base_z0=z0 + spawn_z, mu=mu, surface=surface,
                motor=mp['variant'], driver=mp['driver'], gain=eta * Ko / Rt, bias=-eta * Ko * Ko / Rt, armature=mp['rotor_inertia'] * mp['N'] ** 2,
                frictionloss=eta * Ko * mp['I0'], stall_torque_12v=eta * Ko * 12 / Rt, noload_w_12v=12 / Ko, lift=lift, width=width,
                half_track=abs(T['front_left_wheel'][1, 3]), half_wheelbase=abs(T['front_left_wheel'][0, 3]), terrain=terrain, wheel=wheel)
    return root, info


def add_terrain(world, asset, spec, out_dir):
    """Adds the terrain geoms; returns the spawn height offset (m)."""
    kind, _, arg = spec.partition(':')
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'floor', 'type': 'plane', 'size': '30 30 0.1', 'material': 'grid'})
    if kind == 'flat':
        return 0.0
    if kind == 'slope':        # validation_courses board: 1.22 m long, low edge at x = 1.0, 1.22 m wide, free top edge
        a = math.radians(float(arg or 10)); L, W, t = 1.22, 1.22, 0.02
        cx = 1.0 + L / 2 * math.cos(a) + t / 2 * math.sin(a); cz = L / 2 * math.sin(a) - t / 2 * math.cos(a)
        ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'slope_board', 'type': 'box', 'size': f(L / 2, W / 2, t / 2),
                                      'pos': f(cx, 0, cz), 'euler': f(0, -a, 0), 'rgba': '0.6 0.5 0.35 1'})
        return 0.0
    if kind == 'step':
        h = float(arg or 0.03)
        ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'step', 'type': 'box', 'size': f(1.0, 1.5, h / 2),
                                      'pos': f(1.0 + 1.0, 0, h / 2), 'rgba': '0.6 0.5 0.35 1'})
        return 0.0
    if kind == 'hfield':
        parts = arg.split(':') if arg else ['example']
        if parts[0] in ('', 'example'):
            path = os.path.join(out_dir, 'example_hfield.png'); sx = sy = 8.0; zmax = 0.15; make_example_png(path)
        elif parts[0] == 'rubicon':
            path = RUBICON_PNG; sx = sy = 37.5; zmax = 5.0
        else:
            path = os.path.abspath(os.path.expanduser(parts[0]))
            sx = float(parts[1]) if len(parts) > 1 else 10.0; sy = float(parts[2]) if len(parts) > 2 else sx
            zmax = float(parts[3]) if len(parts) > 3 else 1.0
        if not os.path.exists(path): raise SystemExit('heightfield PNG not found: %s' % path)
        # MuJoCo hfield size = (radius_x, radius_y, elevation_z, base_z); PNG grey 0..1 scales to 0..elevation_z.
        # MuJoCo flips PNG rows on load so the image reads as seen from above (top row = +y), like Gazebo heightmaps.
        ET.SubElement(asset, 'hfield', name='terrain', file=path, size=f(sx / 2, sy / 2, zmax, 0.1))
        world.remove(world.find("geom[@name='floor']"))
        ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'hfield', 'type': 'hfield', 'hfield': 'terrain', 'pos': '0 0 0'})
        sys.path.insert(0, os.path.dirname(HERE)); from pngio import read_png
        z = read_png(path); zc = z[z.shape[0] // 2, z.shape[1] // 2] * zmax
        return float(zc) + 0.05
    raise SystemExit('unknown terrain %r (flat | slope:deg | step:h | hfield:example | hfield:rubicon | hfield:png[:sx[:sy[:zmax]]])' % spec)


def make_example_png(path, n=257):
    from pngio import write_png
    x = np.linspace(-1, 1, n); X, Y = np.meshgrid(x, x)
    rng = np.random.default_rng(1)
    z = 0.5 + 0.18 * np.sin(5 * X) * np.cos(4 * Y) + 0.1 * np.sin(13 * X + 3 * Y)
    for _ in range(25):                       # rocks
        cx, cy, r = rng.uniform(-0.9, 0.9, 2).tolist() + [rng.uniform(0.02, 0.06)]
        z += 0.2 * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / r ** 2)
    z[np.hypot(X, Y) < 0.08] = 0.5                 # flat spawn pad at the centre
    write_png(path, np.clip(z, 0, 1), bits=16)


def indent(e, lvl=0):
    i = '\n' + '  ' * lvl
    if len(e):
        if not (e.text or '').strip(): e.text = i + '  '
        for c in e: indent(c, lvl + 1)
        if not (c.tail or '').strip(): c.tail = i
    if lvl and not (e.tail or '').strip(): e.tail = i


# ---------------------------------------------------------------------------------------------------- validation
def check(path, info=None):
    """Structural checks that do not need mujoco. Returns a list of problems (empty = OK)."""
    bad = []; root = ET.parse(path).getroot()
    if root.tag != 'mujoco': bad.append('root is not <mujoco>')
    names = {}
    for e in root.iter():
        n = e.get('name')
        if n is None: continue
        key = (e.tag if e.tag in ('body', 'joint', 'geom', 'site', 'actuator') else e.tag, n)
        if key in names: bad.append('duplicate %s name %s' % key)
        names[key] = e
    joints = {e.get('name'): e for e in root.iter('joint')}
    bodies = [e for e in root.iter('body')]
    acts = list(root.find('actuator'))
    for a in acts:
        if a.get('joint') not in joints: bad.append('actuator %s -> missing joint %s' % (a.get('name'), a.get('joint')))
    for s in root.find('sensor'):
        for att, pool in (('joint', joints), ('site', {e.get('name') for e in root.iter('site')}),
                          ('actuator', {a.get('name') for a in acts})):
            if s.get(att) is not None and s.get(att) not in pool: bad.append('sensor %s -> missing %s %s' % (s.get('name'), att, s.get(att)))
    for c in CORNERS:
        for j in ('steer', 'suspension', 'wheel'):
            if c + '_%s_joint' % j not in joints: bad.append('missing joint %s_%s_joint' % (c, j))
    if len(acts) != 8: bad.append('expected 8 actuators, have %d' % len(acts))
    M = 0.0
    for b in bodies:
        i = b.find('inertial')
        if i is None: bad.append('body %s has no inertial' % b.get('name')); continue
        m = float(i.get('mass')); M += m
        I = [float(v) for v in i.get('fullinertia').split()]
        Im = np.array([[I[0], I[3], I[4]], [I[3], I[1], I[5]], [I[4], I[5], I[2]]])
        ev = np.linalg.eigvalsh(Im)
        if m <= 0 or ev.min() <= 0: bad.append('body %s: bad mass / inertia' % b.get('name'))
        elif ev.max() > ev.sum() - ev.max() + 1e-9: bad.append('body %s: inertia violates the triangle inequality' % b.get('name'))
    if info:
        if abs(M - info['mass_total']) > 1e-4: bad.append('mass %.4f != URDF %.4f' % (M, info['mass_total']))
        sj = joints['front_left_suspension_joint']; lo, hi = [float(v) for v in sj.get('range').split()]
        if not (lo < info['q_eq'] < hi): bad.append('static suspension deflection %.4f outside travel' % info['q_eq'])
    for h in root.iter('hfield'):
        if not os.path.exists(h.get('file')): bad.append('hfield file missing: %s' % h.get('file'))
    try:
        import mujoco  # noqa: F401
    except ImportError:
        pass
    else:
        import mujoco
        try:
            mujoco.MjModel.from_xml_path(path)
        except Exception as e:
            bad.append('mujoco compile: %s' % e)
    return bad, M


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-o', '--out', default=os.path.join(HERE, 'masqiller.xml'))
    ap.add_argument('--lift', type=float, default=0.0, help='lift offset, m (0..0.08)')
    ap.add_argument('--width', type=float, default=0.0, help='track-width offset per side, m (-0.12..0.108)')
    ap.add_argument('--variant', default=None, help='motor variant (motor_model.yaml), e.g. 330rpm, 107rpm, 330rpm_eta06')
    ap.add_argument('--driver', default=None, help='vnh5019 | l298n')
    ap.add_argument('--surface', default='default', help='grip preset: default, asphalt, wet_concrete, packed_dirt, grass, wet_grass, sand...')
    ap.add_argument('--terrain', default='flat')
    ap.add_argument('--wheel', default='dc', choices=['dc', 'velocity'])
    ap.add_argument('--vbat', type=float, default=None, help='armature voltage limit (default 4.2 V x cells)')
    ap.add_argument('--timestep', type=float, default=0.002)
    ap.add_argument('--urdf', default=None, help='expanded URDF file to use instead of xacro of ~/ros2_ws (e.g. a bundle preview)')
    ap.add_argument('--check', action='store_true', help='only validate --out')
    ap.add_argument('--info', action='store_true')
    a = ap.parse_args()
    if a.check:
        bad, M = check(a.out); print('\n'.join(bad) or 'OK  %s (mass %.3f kg)' % (a.out, M)); sys.exit(1 if bad else 0)
    root, info = build(a.lift, a.width, a.variant, a.driver, a.surface, a.terrain, a.wheel, a.vbat, a.timestep, os.path.dirname(os.path.abspath(a.out)), a.urdf)
    root.insert(0, ET.Comment(' generated by fastsim/mjcf/gen_mjcf.py from the xacro-processed masqiller URDF: %s ' % ' '.join(
        '%s=%s' % (k, (round(v, 6) if isinstance(v, float) else v)) for k, v in info.items() if k in ('lift', 'width', 'motor', 'driver', 'surface', 'terrain', 'wheel'))))
    indent(root); ET.ElementTree(root).write(a.out, encoding='unicode', xml_declaration=False)
    bad, M = check(a.out, info)
    print('wrote %s' % a.out)
    if a.info or bad:
        for k_, v in info.items(): print('  %-14s %s' % (k_, np.round(v, 5).tolist() if isinstance(v, (list, float)) else v))
    print('\n'.join('PROBLEM: ' + b for b in bad) or 'structural check OK (mass %.3f kg, 8 actuators, all references resolve)' % M)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
