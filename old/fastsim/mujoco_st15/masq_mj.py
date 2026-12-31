#!/usr/bin/env python3
"""masqiller in MuJoCo (24 Dec 2026): full 3-D multibody model + the SAME control stack as fastsim/lite.

Why a new builder next to mjcf/gen_mjcf.py: gen_mjcf.py lumps the lift lead screws and the width racks into the
chassis as fixed configuration offsets (regenerate to change them). The stuck-wheel escape needs them as live
actuators, so here every axis is a joint:

  base (free) -- width_left/right (slide, rack 300 N, 0.05 m/s) -- corner lift (slide, lead screw 400 N, 12 mm/s,
  + = wheel down / body up) -- steer (hinge, servo 1.2 N m, 3 rad/s) -- suspension (slide, 1910 N/m spring, 67 N s/m,
  -25..+9.5 mm, the 4-bar's wheel travel) -- wheel (hinge, DC motor through the gearbox)

Masses / inertias / joint limits / spring from the xacro URDF (electronics:=true, 555 motors: 16.31 kg; mj_urdf_text). The width-stage links
(mimic 0.25-0.75 of the width) are lumped into the chassis / arm at width 0 (~0.9 kg moves at most 0.08 m: small
CoG error, said here so nobody is surprised).

Control stack per env, every 10 ms (= lite's dt, the robot's 100 Hz loop), physics at 2 ms (5 substeps):
  * swerve driver: lite's port of swerve_driver.py (common steer gate, 50 Hz tick, accel ramp, IK, slew) is CALLED,
    not re-implemented (Driver borrows MasqLite._driver / _driver_cg); module mode = direct steer/speed targets;
  * steering servo: gz_ros2_control law (velocity 10 (cmd - pos), clipped 3 rad/s) on a velocity actuator capped at
    the servo's 1.2 N m;
  * wheel motor: lite's duty PI (kp 0.3, ki 3, voltage feed-forward) -> driver (drop, on-resistance, current limit)
    -> DC motor + gearbox. In MuJoCo the motor line is a <general> actuator: gain eta Ko / R on the terminal voltage,
    affine bias -eta Ko^2 / R qdot (back-EMF, integrated implicitly), forcerange +- eta Ko I_lim (the current
    limit). No-load friction eta Ko I0, rolling resistance c_rr Fz r and the gearbox back-drive friction
    (1/eta - eta) Ko |I| when the load turns the wheel against the motor (lite's holding model) are the wheel
    dof's frictionloss, updated every tick: a Coulomb constraint, so it can stop a wheel but never drive it;
  * battery: lite's 3S LiPo (OCV(SoC) + R0 + RC, electronics 22 W, servos, lifts, cut-off);
  * lift / width: rate-limited targets on stiff position actuators (force caps 400 N / 300 N).
Motor constants come from masq_params.motor_constants (identical to motor_model.py and lite), per env.

Ground: terrain geoms carry the grip (priority 1 > wheels 0, so the surface's mu is used, elliptic cone,
impratio 20 against creep, stiff contact solref 4 ms). The wheel dof's frictionloss (motor holding) has
solimpfriction 0.995-0.9995: with MuJoCo's default impedance a parked robot crept down 25 deg at 2 cm/s (lite holds),
now 0.4 mm/s). Not modelled: the presets' slip compliances c_long / c_lat
(MuJoCo friction is Coulomb with soft-contact creep, see validate_mj.py), tyre deformation, soil sinkage (a soft
pocket is a low-grip, shallower hole).

Batched: N independent (MjModel, MjData) pairs (per-env terrain / motor / mass randomisation), stepped by a thread
pool (mj_step releases the GIL), controller vectorised in numpy across envs.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
FS = os.path.dirname(HERE)
sys.path.insert(0, FS); sys.path.insert(0, os.path.join(FS, 'lite')); sys.path.insert(0, os.path.join(FS, 'mjcf'))
import masq_params as MP                                   # noqa: E402
from masq_lite import MasqLite, SX, SY, SIDE              # noqa: E402
from gen_mjcf import f, quat_of, inertial, indent         # noqa: E402

G = 9.81
C = MP.CORNERS
SIDES = ('left', 'right')


# ================================================================================================ model builder
def _lump(u, links, T, frame):
    links = [l for l in links if u.links[l][0] > 0]
    return u.lump(links, T, frame)


# The robot as built: xacro electronics:=true (3S LiPo large 0.40 kg, Jetson Orin Nano, Teensy, 2 x VNH5019 as fixed
# masses) + drive_motor 555 (default) -> 16.31 kg. Expanded on Linux into mujoco/cache/masqiller_mj.urdf; Windows (no
# xacro) uses the copied file. Falls back to masq_params' expansion (electronics off, 15.68 kg) if neither works.
MJ_URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cache', 'masqiller_mj.urdf')
TAU_CAP = 1.5            # N m: URDF wheel effort limit = the GM37 gearbox's 15 kg.cm momentary limit
FW_ILIM_555 = 6.5        # A: the robot firmware's per-motor current limit for the GM37-555 (VNH5019 current sense)


def mj_urdf_text():
    src = os.path.join(MP.DESC, 'urdf/masqiller.urdf.xacro')
    if os.path.exists(MJ_URDF) and (os.name == 'nt' or not os.path.exists(src) or os.path.getmtime(MJ_URDF) >= os.path.getmtime(src)):
        return open(MJ_URDF).read()
    if os.name != 'nt':
        import subprocess
        cmd = ('source /opt/ros/*/setup.bash >/dev/null 2>&1; source %s/ros2_ws/install/setup.bash >/dev/null 2>&1; '
               'xacro %s sim:=true electronics:=true' % (os.path.expanduser('~'), src))
        try:
            out = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=120)
            if out.returncode == 0 and '<robot' in out.stdout:
                os.makedirs(os.path.dirname(MJ_URDF), exist_ok=True); open(MJ_URDF, 'w').write(out.stdout)
                return out.stdout
        except (OSError, subprocess.TimeoutExpired):
            pass
    return MP.urdf_text()


def is_555(v):
    if isinstance(v, str): return v.startswith('gm37_555')
    return isinstance(v, dict) and float(v.get('stall_current_a', 0)) > 6.0 and 'GM37' in str(v.get('source', 'GM37'))


def build_xml(terrain=None, mu=0.8, timestep=0.002, visual=True):
    """MJCF text. terrain(world, asset, mu) adds the ground geoms (default: plane)."""
    urdf_text = mj_urdf_text(); u = MP.Urdf(urdf_text); rp = MP.robot_params(u)
    T = u.fk(MP.config_q(0.0, 0.0, 0.0, 0.0))
    root = ET.Element('mujoco', model='masqiller')
    ET.SubElement(root, 'compiler', angle='radian', autolimits='true')
    opt = ET.SubElement(root, 'option', timestep=f(timestep), integrator='implicitfast', gravity='0 0 -9.81',
                  cone='elliptic', impratio='20')
    # midphase off: the world body's BVH is built at compile time, so terrain boxes moved / resized at run time
    # (board angle, pothole per env) were invisible to collision. ~20 geoms: brute-force pairs are cheap.
    ET.SubElement(opt, 'flag', midphase='disable')
    ET.SubElement(root, 'size', memory='8M')
    vis = ET.SubElement(root, 'visual'); ET.SubElement(vis, 'global', offwidth='1280', offheight='720', azimuth='140', elevation='-25')
    ET.SubElement(vis, 'quality', shadowsize='4096'); ET.SubElement(vis, 'map', znear='0.01')
    ET.SubElement(root, 'statistic', center='0 0 0.15', extent='1.5')
    dfl = ET.SubElement(root, 'default')
    dr = ET.SubElement(dfl, 'default', {'class': 'robot'})
    ET.SubElement(dr, 'geom', contype='2', conaffinity='1', condim='3', priority='0', friction='0.6 0.005 0.0001',
                  rgba='0.55 0.6 0.68 1', solref='0.004 1', solimp='0.95 0.99 0.001')
    dv = ET.SubElement(dfl, 'default', {'class': 'vis'})
    ET.SubElement(dv, 'geom', contype='0', conaffinity='0', group='1', mass='0', density='0')
    dt_ = ET.SubElement(dfl, 'default', {'class': 'terrain'})
    ET.SubElement(dt_, 'geom', contype='1', conaffinity='1', condim='3', priority='1', friction=f(mu, 0.005, 0.0001),
                  solref='0.004 1', solimp='0.95 0.99 0.001', rgba='0.62 0.62 0.6 1')
    asset = ET.SubElement(root, 'asset')
    ET.SubElement(asset, 'texture', name='grid', type='2d', builtin='checker', width='512', height='512',
                  rgb1='.55 .57 .55', rgb2='.47 .5 .47')
    ET.SubElement(asset, 'material', name='grid', texture='grid', texrepeat='20 20', reflectance='0')
    ET.SubElement(asset, 'texture', name='sky', type='skybox', builtin='gradient', rgb1='.55 .7 .9', rgb2='.95 .97 1', width='256', height='256')
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='2 -2 6', dir='-0.3 0.3 -1', directional='true', castshadow='true', diffuse='.8 .8 .8')
    ET.SubElement(world, 'light', pos='-3 3 5', dir='0.4 -0.4 -1', directional='true', castshadow='false', diffuse='.3 .3 .3')
    (terrain or terrain_plane)(world, asset, mu)

    # ---------------------------------------------------------------------------------- robot: the URDF tree
    # One MuJoCo body per link behind a moving joint; links behind fixed joints are merged into their parent body at
    # their exact pose (inertia lumped). Every URDF joint is a MuJoCo joint with the URDF name, axis and range.
    # <mimic> joints (width stages, 4-bar suspension arms) are equality constraints joint = multiplier x master.
    vis_data = _urdf_visuals(urdf_text) if visual else {}
    mats = vis_data.pop('__materials__', {}) if visual else {}
    meshes = {}
    kids = {}
    for j in u.joints.values():
        kids.setdefault(j['parent'], []).append(j)

    def merged(link):        # link + every link hanging below it on fixed joints
        out = [link]
        for j in kids.get(link, []):
            if j['type'] == 'fixed': out += merged(j['child'])
        return out

    def moving_kids(links):
        return [j for l in links for j in kids.get(l, []) if j['type'] != 'fixed']

    equalities = []

    def add_body(parent_el, link, Tparent, joint=None):
        Tb = T[link]; A = np.linalg.inv(Tparent) @ Tb
        attrs = dict(name=link, pos=f(*A[:3, 3]), quat=f(*quat_of(A[:3, :3])))
        if joint is None: attrs.update(pos='0 0 0.2', quat='1 0 0 0', childclass='robot')
        el = ET.SubElement(parent_el, 'body', attrs)
        links = merged(link)
        if joint is None:
            ET.SubElement(el, 'freejoint', name='root')
        else:
            _joint(el, joint)
        M_, Cm, I_ = _lump(u, links, T, Tb) if any(u.links[l][0] > 0 for l in links) else (1e-4, np.zeros(3), np.eye(3) * 1e-8)
        inertial(el, M_, Cm, I_)
        _cols(u, el, links, T, Tb, rgba='0.1 0.1 0.1 0.25' if visual else None, wheel=link.endswith('_wheel'))
        for l in links:
            for k, vd in enumerate(vis_data.get(l, [])):
                Av = np.linalg.inv(Tb) @ T[l] @ vd['T']
                g = {'class': 'vis', 'pos': f(*Av[:3, 3]), 'quat': f(*quat_of(Av[:3, :3])), 'rgba': mats.get(vd['mat'], vd.get('rgba') or '0.6 0.6 0.6 1')}
                if vd['type'] == 'mesh':
                    mn = os.path.splitext(os.path.basename(vd['file']))[0]
                    if mn not in meshes:
                        meshes[mn] = vd
                        ET.SubElement(asset, 'mesh', name=mn, file=vd['file'], scale=vd['scale'], inertia='shell')
                    g.update(type='mesh', mesh=mn)
                elif vd['type'] == 'box': g.update(type='box', size=f(*(vd['size'] / 2)))
                elif vd['type'] == 'cylinder': g.update(type='cylinder', size=f(vd['radius'], vd['length'] / 2))
                elif vd['type'] == 'sphere': g.update(type='sphere', size=f(vd['radius']))
                else: continue
                ET.SubElement(el, 'geom', g)
        if link == 'base_footprint':
            ET.SubElement(el, 'site', name='imu', pos=f(*(np.linalg.inv(Tb) @ T['imu_link'])[:3, 3]), size='0.01', rgba='0 0 0 0')
        if link.endswith('_wheel'):
            ET.SubElement(el, 'site', name=link[:-6] + '_touch', type='sphere', size=f(rp['wheel_radius'] + 0.012), rgba='0 0 0 0')
        for j in moving_kids(links):
            add_body(el, j['child'], Tb, j)

    def _joint(el, j):
        n = j['name']; ax = f(*(j['axis'] / np.linalg.norm(j['axis'])))
        typ = 'slide' if j['type'] == 'prismatic' else 'hinge'
        kw = dict(name=n, type=typ, axis=ax)
        if j['type'] != 'continuous': kw['range'] = f(j['lower'], j['upper'])
        if n.startswith('width_'): kw.update(damping='300', armature='0.5')
        elif n.endswith('_lift_joint'): kw.update(damping='400', armature='1.0')
        elif n.endswith('_steer_joint'): kw.update(damping=f(max(j['damping'], 0.05)), armature='0.002')
        elif n.endswith('_suspension_joint'):
            kw.update(stiffness=f(rp['k_susp']), springref=f(rp['spring_ref']), damping=f(rp['susp_damping']))
        elif n.endswith('_wheel_joint'):
            kw.update(armature='0.0005', damping='0', solreffriction='0.004 1', solimpfriction='0.995 0.9995 0.001')
        else:                     # mimic followers: light, stiff equality
            kw.update(armature='1e-5', damping='0.001')
        ET.SubElement(el, 'joint', kw)
        if j['mimic'] is not None:
            master, mult, off = j['mimic']
            # the URDF ties the RIGHT width stages to width_left_joint (fine while both sides move together); the real
            # telescopes follow their own side, so a right stage follows width_right_joint here
            if master == 'width_left_joint' and n.startswith('right_'): master = 'width_right_joint'
            equalities.append((n, master, off, mult))

    add_body(world, 'base_footprint', np.eye(4))
    eq = ET.SubElement(root, 'equality')
    for n, master, off, mult in equalities:
        ET.SubElement(eq, 'joint', joint1=n, joint2=master, polycoef=f(off, mult, 0, 0, 0), solref='0.004 1', solimp='0.95 0.99 0.001')

    act = ET.SubElement(root, 'actuator')
    for c in C:
        ET.SubElement(act, 'velocity', name=c + '_steer', joint=c + '_steer_joint', kv='2.0', forcerange=f(-1.2, 1.2), ctrlrange='-3 3')
    for c in C:   # gains are per env (set_motor_arrays): placeholders here
        ET.SubElement(act, 'general', name=c + '_drive', joint=c + '_wheel_joint', gaintype='fixed', gainprm='0.01',
                      biastype='affine', biasprm='0 0 -0.003', ctrlrange='-20 20', forcerange='-1 1')
    for c in C:
        ET.SubElement(act, 'position', name=c + '_lift', joint=c + '_lift_joint', kp='40000', forcerange='-400 400',
                      ctrlrange=f(rp['lift_lo'], rp['lift_hi']))
    for s in SIDES:
        ET.SubElement(act, 'position', name='width_' + s, joint='width_%s_joint' % s, kp='20000', forcerange='-300 300',
                      ctrlrange=f(rp['width_lo'], rp['width_hi']))
    sen = ET.SubElement(root, 'sensor')
    for c in C:
        ET.SubElement(sen, 'touch', name=c + '_fz', site=c + '_touch')
    ET.SubElement(sen, 'gyro', name='gyro', site='imu')
    indent(root)
    return ET.tostring(root, encoding='unicode')


def _urdf_visuals(text):
    """link -> list of visuals (type, T 4x4 origin, mesh file / sizes, material) from the URDF text."""
    root = ET.fromstring(text); out = {}; mats = {}
    for mt in root.findall('material'):
        c = mt.find('color')
        if c is not None: mats[mt.get('name')] = c.get('rgba')
    for l in root.findall('link'):
        for v in l.findall('visual'):
            o = v.find('origin'); g = v.find('geometry')[0]; Tm = np.eye(4)
            if o is not None:
                Tm[:3, :3] = MP.rpy_matrix(MP._vec(o.get('rpy'))); Tm[:3, 3] = MP._vec(o.get('xyz'))
            m = v.find('material'); mat = m.get('name') if m is not None else None
            rgba = None
            if m is not None and m.find('color') is not None: rgba = m.find('color').get('rgba')
            d = dict(type=g.tag, T=Tm, mat=mat, rgba=rgba)
            if g.tag == 'mesh':
                fn = g.get('filename')
                if fn.startswith('package://masqiller_description/'): fn = os.path.join(MP.DESC, fn[len('package://masqiller_description/'):])
                d.update(file=os.path.normpath(fn), scale=g.get('scale', '1 1 1'))
            elif g.tag == 'box': d['size'] = MP._vec(g.get('size'))
            else: d.update(radius=float(g.get('radius', 0)), length=float(g.get('length', 0)))
            out.setdefault(l.get('name'), []).append(d)
    out['__materials__'] = mats
    return out


def _cols(u, body, links, T, frame, rgba=None, wheel=False):
    Fi = np.linalg.inv(frame)
    for l in links:
        for i, cg in enumerate(u.links[l][3]):
            A = Fi @ T[l]; B = np.eye(4); B[:3, :3] = MP.rpy_matrix(cg['rpy']); B[:3, 3] = cg['xyz']; A = A @ B
            g = dict(name='%s_col%d' % (l, i), pos=f(*A[:3, 3]), quat=f(*quat_of(A[:3, :3])))
            if cg['type'] == 'box': g.update(type='box', size=f(*(np.asarray(cg['size']) / 2)))
            elif cg['type'] == 'cylinder': g.update(type='cylinder', size=f(cg['radius'], cg['length'] / 2))
            else: continue
            if rgba: g['rgba'] = rgba
            if wheel and cg['type'] == 'cylinder':
                g['name'] = l[:-6] + '_tyre'; g['group'] = '3'     # tyre collision (hidden: the CAD tyre is drawn)
            elif rgba: g['group'] = '3'                             # collision boxes hidden when CAD visuals exist
            ET.SubElement(body, 'geom', g)


# ------------------------------------------------------------------------------------------------ terrains
def terrain_plane(world, asset, mu):
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'floor', 'type': 'plane', 'size': '40 40 0.1', 'material': 'grid'})


def terrain_course(world, asset, mu):
    """Replay course: floor plane, slope board 'board' (lite SlopeClimbEnv: foot at x = 1, 3 m long, 4 m wide;
    angle set at run time by set_board), and a low-grip patch 'patch' on a lane at y = -10 (lite SlipRecoveryEnv:
    x 0 .. 2.5, |y + 10| <= 3; its top is 0.5 mm proud of the floor so the wheels touch only the patch on it)."""
    terrain_plane(world, asset, mu)
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'board', 'type': 'box', 'size': '1.5 2 0.025',
                                  'pos': '2.5 0 -0.025', 'rgba': '0.72 0.6 0.42 1'})
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'patch', 'type': 'box', 'size': '1.25 3 0.01',
                                  'pos': '1.25 -10 -0.0095', 'rgba': '0.35 0.55 0.3 1'})


def terrain_pothole(world, asset, mu):
    """Stuck-wheel course: rigid deck (top z = 0) built of four boxes around one rectangular hole (vertical walls) and
    the hole floor box 'hole_floor'. Geometry is set per env at reset (set_pothole). Plane 0.5 m below catches falls."""
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'under', 'type': 'plane', 'size': '20 20 0.1', 'pos': '0 0 -0.5', 'material': 'grid'})
    for n in ('deck_w', 'deck_e', 'deck_s', 'deck_n'):
        ET.SubElement(world, 'geom', {'class': 'terrain', 'name': n, 'type': 'box', 'size': '1 1 0.1', 'pos': '0 0 -0.1', 'material': 'grid'})
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'hole_floor', 'type': 'box', 'size': '0.1 0.08 0.1', 'pos': '0 0 -0.15',
                                  'rgba': '0.33 0.24 0.16 1'})


def set_gravity(s, i, tilt_x=0.0, tilt_y=0.0):
    """uniform incline for env i by tilting gravity: tilt_y > 0 = ground rises towards +x (climb +x), tilt_x > 0 =
    ground rises towards +y (side slope, downhill -y). The robot keeps driving on the z = 0 floor."""
    g = np.array([-math.sin(tilt_y) * math.cos(tilt_x), -math.sin(tilt_x), -math.cos(tilt_y) * math.cos(tilt_x)])
    g /= np.linalg.norm(g); s.models[i].opt.gravity[:] = G * g; s.ghat[i] = g


HF_N = 121; HF_HALF = 3.0; HF_ZR = 4.0      # Yosemite patch heightfield: 121 x 121 posts at 5 cm, 4 m elevation range


def terrain_boxes(world, asset, mu, nbox=14):
    """Generic task terrain: a catch plane 0.5 m down and nbox static boxes 'tb0'.. (group 2) placed per env at reset
    (set_box): floors, decks, holes, kerbs, rocks, walls, grip patches."""
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'under', 'type': 'plane', 'size': '30 30 0.1', 'pos': '0 0 -0.5',
                                  'material': 'grid', 'group': '2'})
    for k in range(nbox):
        ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'tb%d' % k, 'type': 'box', 'size': '0.01 0.01 0.01',
                                      'pos': '%d 0 -3' % k, 'rgba': '0.6 0.6 0.58 1', 'group': '2'})
    # one 6 x 6 m heightfield (real Yosemite ground patch, tasks_env loads the data per env at reset); parked when unused
    ET.SubElement(asset, 'hfield', name='yos', nrow=str(HF_N), ncol=str(HF_N), size='%g %g %g 0.1' % (HF_HALF, HF_HALF, HF_ZR))
    ET.SubElement(world, 'geom', {'class': 'terrain', 'name': 'yos', 'type': 'hfield', 'hfield': 'yos', 'pos': '0 60 -10',
                                  'rgba': '0.55 0.5 0.38 1', 'group': '2'})


def set_box(m, gid, center, half):
    # geom_sameframe: a geom compiled at its body's frame / rotation gets the body's pose copied (MuJoCo shortcut),
    # which silently ignored the board's run-time tilt. 0 = mjSAMEFRAME_NONE: pose always from geom_pos / geom_quat.
    if hasattr(m, 'geom_sameframe'): m.geom_sameframe[gid] = 0
    m.geom_pos[gid] = center; m.geom_size[gid] = half
    m.geom_rbound[gid] = float(np.linalg.norm(half))
    if hasattr(m, 'geom_aabb'):
        m.geom_aabb[gid] = np.r_[0.0, 0.0, 0.0, np.asarray(half, float)]


def set_board(m, deg, x0=1.0, L=3.0, hw=2.0, t=0.05):
    """lite SlopeBoard: plane through (x0, 0) rising at deg along +x for L along the slope; free top edge."""
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'board'); a = math.radians(deg)
    cx = x0 + L / 2 * math.cos(a) + t / 2 * math.sin(a); cz = L / 2 * math.sin(a) - t / 2 * math.cos(a)
    set_box(m, g, [cx, 0.0, cz], [L / 2, hw, t / 2])
    q = np.zeros(4); mujoco.mju_euler2Quat(q, [0.0, -a, 0.0], 'xyz'); m.geom_quat[g] = q


def set_pothole(m, x0, x1, y0, y1, depth, deck=(-3.0, 4.0, -3.0, 3.0), t=0.1):
    """hole x0..x1, y0..y1 (world), floor at -depth; deck covers `deck` = (xmin, xmax, ymin, ymax)."""
    gid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
    X0, X1, Y0, Y1 = deck
    set_box(m, gid('deck_w'), [(X0 + x0) / 2, (Y0 + Y1) / 2, -t / 2], [(x0 - X0) / 2, (Y1 - Y0) / 2, t / 2])
    set_box(m, gid('deck_e'), [(x1 + X1) / 2, (Y0 + Y1) / 2, -t / 2], [(X1 - x1) / 2, (Y1 - Y0) / 2, t / 2])
    set_box(m, gid('deck_s'), [(x0 + x1) / 2, (Y0 + y0) / 2, -t / 2], [(x1 - x0) / 2, (y0 - Y0) / 2, t / 2])
    set_box(m, gid('deck_n'), [(x0 + x1) / 2, (y1 + Y1) / 2, -t / 2], [(x1 - x0) / 2, (Y1 - y1) / 2, t / 2])
    set_box(m, gid('hole_floor'), [(x0 + x1) / 2, (y0 + y1) / 2, -depth - t / 2], [(x1 - x0) / 2, (y1 - y0) / 2, t / 2])


# ================================================================================================ driver borrow
class Driver:
    """Holds the state lite's swerve-driver port needs and calls MasqLite._driver / _driver_cg (no re-implementation)."""
    _driver = MasqLite._driver
    _driver_cg = MasqLite._driver_cg

    def __init__(self, N, rp, dt=0.01):
        self.N, self.dt, self.rp = N, dt, rp
        self.a_lin, self.a_ang, self.steer_rate, self.gate, self.margin = 0.6, 2.0, 2.7, 0.3, 0.1
        self.max_wheel = 15.0; self.driver_rev = 'common_gate'; self.drv_dt = 0.02; self.cg_timeout = 1.5
        self.r = rp['wheel_radius']; self.Lh = rp['half_wheelbase']; self.Th0 = rp['half_track0']
        self.width_rate = rp['width_vel']
        self.cmd_mode = 'twist'; self.drv_k = 0
        z4 = lambda: np.zeros((N, 4))
        self.cmd = np.zeros((N, 3)); self.v_ramp = np.zeros((N, 3)); self.mod_steer = z4(); self.mod_speed = z4()
        self.steer_cmd = z4(); self.delta = z4(); self.spd_hold = z4(); self.drv_tgt = z4()
        self.cg_el = np.zeros((N, 1)); self.cg_on = np.zeros((N, 1), bool); self.fallback_n = np.zeros(N, int)
        self.width = np.zeros((N, 2)); self.width_t = np.zeros((N, 2))
        self.cx = np.broadcast_to(SX * self.Lh, (N, 4)); self.cy = SY * (self.Th0 + self.width[:, SIDE])

    def reset(self, m):
        for a in ('cmd', 'v_ramp', 'mod_steer', 'mod_speed', 'steer_cmd', 'spd_hold', 'drv_tgt', 'cg_el'):
            getattr(self, a)[m] = 0.0
        self.cg_on[m] = False

    def update_geometry(self, delta, width, width_t):
        self.delta = delta; self.width = width; self.width_t = width_t
        self.cy = SY * (self.Th0 + self.width[:, SIDE])


# ================================================================================================ batched sim
class MasqMJ:
    """N masqiller envs in MuJoCo with lite's control stack. State attributes mirror MasqLite (pos, yaw, V, roll,
    pitch, delta, w, vbat, margin_tip, slip, lift, width, Fz, i_motor, t, energy_j) so the lite obs can be rebuilt."""

    def __init__(self, n_envs=1, terrain=None, surface='asphalt', variant=None, driver=None, threads=1, seed=0,
                 dt_ctrl=0.01, nsub=5, xml=None, mu=None, visual=None):
        self.N = N = int(n_envs); self.rng = np.random.default_rng(seed)
        self.rp = rp = MP.robot_params(); self.presets = MP.grip_presets(); self.ymot = MP.motor_yaml()
        mu0 = self.presets[surface]['mu'] if mu is None else mu
        # CAD meshes only for single (viewer) envs by default: visual geoms carry no mass, so physics is identical
        self.xml = xml or build_xml(terrain, mu=mu0, timestep=dt_ctrl / nsub, visual=(N == 1) if visual is None else visual)
        base = mujoco.MjModel.from_xml_string(self.xml)
        self.models = [base] + [mujoco.MjModel.from_xml_string(self.xml) for _ in range(N - 1)]
        self.datas = [mujoco.MjData(m) for m in self.models]
        self.dt = dt_ctrl; self.nsub = nsub; self.m0 = base
        jid = lambda n: mujoco.mj_name2id(base, mujoco.mjtObj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(base, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        bid = lambda n: mujoco.mj_name2id(base, mujoco.mjtObj.mjOBJ_BODY, n)
        qa = lambda n: base.jnt_qposadr[jid(n)]; va = lambda n: base.jnt_dofadr[jid(n)]
        self.q_steer = np.array([qa(c + '_steer_joint') for c in C]); self.v_steer = np.array([va(c + '_steer_joint') for c in C])
        self.q_wheel = np.array([qa(c + '_wheel_joint') for c in C]); self.v_wheel = np.array([va(c + '_wheel_joint') for c in C])
        self.q_susp = np.array([qa(c + '_suspension_joint') for c in C]); self.v_susp = np.array([va(c + '_suspension_joint') for c in C])
        self.q_lift = np.array([qa(c + '_lift_joint') for c in C]); self.v_lift = np.array([va(c + '_lift_joint') for c in C])
        self.q_width = np.array([qa('width_%s_joint' % s) for s in SIDES]); self.v_width = np.array([va('width_%s_joint' % s) for s in SIDES])
        self.a_steer = np.array([aid(c + '_steer') for c in C]); self.a_drive = np.array([aid(c + '_drive') for c in C])
        self.a_lift = np.array([aid(c + '_lift') for c in C]); self.a_width = np.array([aid('width_' + s) for s in SIDES])
        self.b_wheel = np.array([bid(c + '_wheel') for c in C]); self.b_base = bid('base_footprint')
        self.base_mass0 = float(base.body_mass[self.b_base]); self.base_I0 = base.body_inertia[self.b_base].copy()
        self.nq, self.nv, self.nu = base.nq, base.nv, base.nu
        self.r = rp['wheel_radius']; self.Lh = rp['half_wheelbase']; self.Th0 = rp['half_track0']; self.ww = rp['wheel_width']
        self.k = rp['k_susp']; self.lift_rate = rp['lift_vel']; self.width_rate = rp['width_vel']
        self.kp_duty, self.ki_duty, self.kp_steer, self.steer_vmax = 0.3, 3.0, 10.0, rp['steer_vel']
        self.drv = Driver(N, rp, dt_ctrl)
        z4 = lambda: np.zeros((N, 4))
        self.qpos = np.zeros((N, self.nq)); self.qvel = np.zeros((N, self.nv)); self.sens = np.zeros((N, base.nsensordata))
        self.xw = np.zeros((N, 4, 3)); self.actf = np.zeros((N, self.nu))
        self.ctrl = np.zeros((N, self.nu)); self.fric = np.zeros((N, 4))
        self.integ = z4(); self.i_motor = z4(); self.duty = z4(); self.w_req = z4()
        self.lift_t = z4(); self.lift_c = z4(); self.width_t = np.zeros((N, 2)); self.width_c = np.zeros((N, 2))
        self.c_rr = np.zeros((N, 1)); self.eta_scale = np.ones((N, 1)); self.payload = np.zeros(N)
        self.t = np.zeros(N); self.energy_j = np.zeros(N); self.tipped = np.zeros(N, bool)
        self.cut = np.zeros(N, bool); self.t_low = np.zeros(N); self.soc = np.zeros((N, 1)); self.v1 = np.zeros((N, 1))
        self.vbat = np.zeros((N, 1)); self.ibat = np.zeros(N)
        self.ghat = np.tile([0.0, 0.0, -1.0], (N, 1))
        self.set_motor(variant, driver)
        self.threads = max(1, int(threads)); self.pool = ThreadPoolExecutor(self.threads) if self.threads > 1 else None
        bounds = np.linspace(0, N, self.threads + 1).astype(int); self.chunks = [(bounds[k], bounds[k + 1]) for k in range(self.threads)]
        self.reset()

    # ------------------------------------------------------------------------------------------------ config
    def set_motor(self, variant=None, driver=None, idx=None, ilim=None):
        """ilim: current limit override (A). Default for the GM37-555: min(driver, firmware 6.5 A)."""
        N = self.N; idx = range(N) if idx is None else idx
        if not hasattr(self, 'Ko'):
            for a in ('Ko', 'Rt', 'eta', 'I0', 'drop', 'ilim', 'arm', 'deff', 'istall'):
                setattr(self, a, np.zeros((N, 1)))
        if isinstance(variant, dict):            # raw variant dict (e.g. the 555 yaml entry), VNH5019 / L298N
            v = variant; Nr, R, kt, i0, eta, vn = MP.motor_constants(v)
            p = MP.motor_params(None, driver, self.ymot)
            p.update(Ko=kt * Nr, R_motor=R, eta=eta, I0=i0, N=Nr, rotor_inertia=float(v.get('rotor_inertia', 4e-6)))
        else:
            p = MP.motor_params(variant, driver, self.ymot)
        il = p['i_lim'] if ilim is None else ilim
        if ilim is None and is_555(variant if variant is not None else self.ymot['motor_model']['variant']):
            il = min(il, FW_ILIM_555)
        for i in idx:
            self.set_motor_raw(i, p['Ko'], p['R_motor'] + p['R_drv'], p['eta'], p['I0'], p['drop'], il,
                               p['rotor_inertia'] * p['N'] ** 2, p['driver_eff'])
        b = p
        self.cells = b['cells']; self.cap = b['capacity_ah']; self.r0 = b['r0']; self.r1 = b['r1']; self.tau1 = b['tau1']
        self.ocv_soc = np.array(b['ocv_soc']); self.ocv_v = np.array(b['ocv_v']); self.cut_v = b['cutoff_v_cell'] * b['cells']
        self.p_elec = b['electronics_w']; self.servo = (b['servo_v'], b['servo_bec_eff'], b['servo_idle_a'], b['servo_stall_a'])
        self.lift_w = (b['lift_hold_w'], b['lift_moving_w']); self.width_w = b['width_moving_w']; self.soc0 = b['soc0']

    def set_motor_raw(self, i, Ko, Rt, eta, I0, drop, ilim, arm, deff=0.95):
        self.Ko[i] = Ko; self.Rt[i] = Rt; self.eta[i] = eta; self.I0[i] = I0; self.drop[i] = drop; self.ilim[i] = ilim
        self.arm[i] = arm; self.deff[i] = deff; self.istall[i] = min(12.0 / Rt, ilim)
        self._apply_motor(i)

    def _apply_motor(self, i):
        m = self.models[i]; e = float(self.eta[i, 0] * self.eta_scale[i, 0]); Ko = float(self.Ko[i, 0]); R = float(self.Rt[i, 0])
        for a in self.a_drive:
            m.actuator_gainprm[a, 0] = e * Ko / R; m.actuator_biasprm[a, :3] = (0.0, 0.0, -e * Ko * Ko / R)
            lim = min(e * Ko * float(self.ilim[i, 0]), TAU_CAP); m.actuator_forcerange[a] = (-lim, lim)
        m.dof_armature[self.v_wheel] = float(self.arm[i, 0]) + 5e-6

    def set_payload(self, i, kg):
        """payload (kg) as extra chassis mass at the chassis CoM (compact, like lite)."""
        m = self.models[i]; self.payload[i] = kg
        m.body_mass[self.b_base] = self.base_mass0 + kg
        m.body_inertia[self.b_base] = self.base_I0 * (self.base_mass0 + kg) / self.base_mass0
        mujoco.mj_setConst(m, self.datas[i])

    def set_mu(self, i, mu, geoms=None):
        m = self.models[i]
        for g in (range(m.ngeom) if geoms is None else geoms):
            if m.geom_priority[g] == 1: m.geom_friction[g, 0] = mu

    def gid(self, name):
        return mujoco.mj_name2id(self.m0, mujoco.mjtObj.mjOBJ_GEOM, name)

    # ------------------------------------------------------------------------------------------------ state
    def _ocv(self, soc):
        return np.interp(soc, self.ocv_soc, self.ocv_v)

    def reset(self, mask=None, x=0.0, y=0.0, yaw=0.0, z=None, soc=None, lift=0.0, width=0.0, settle=0.3, vel=None):
        """Place envs (world x, y, yaw; z None = wheels on z = 0), joints at lift (N,4) / width (N,2), settle s."""
        N = self.N; m_ = np.ones(N, bool) if mask is None else np.asarray(mask, bool)
        bc = lambda v, sh: np.broadcast_to(np.asarray(v, float), sh)
        X, Y, YAW = bc(x, (N,)), bc(y, (N,)), bc(yaw, (N,))
        L = np.broadcast_to(np.asarray(lift, float).reshape(-1, 1) if np.ndim(lift) == 1 else lift, (N, 4))
        W = np.broadcast_to(np.asarray(width, float).reshape(-1, 1) if np.ndim(width) == 1 else width, (N, 2))
        S0 = bc(self.soc0 if soc is None else soc, (N,))
        for i in np.flatnonzero(m_):
            mm, d = self.models[i], self.datas[i]
            mujoco.mj_resetData(mm, d)
            d.qpos[self.q_lift] = L[i]; d.qpos[self.q_width] = W[i]
            d.qpos[3:7] = [math.cos(YAW[i] / 2), 0, 0, math.sin(YAW[i] / 2)]
            d.qpos[0], d.qpos[1], d.qpos[2] = X[i], Y[i], 0.5
            mujoco.mj_kinematics(mm, d)
            zc = d.xpos[self.b_wheel, 2].min()
            d.qpos[2] = 0.5 - (zc - self.r) + 0.002 + (0.0 if z is None else float(np.broadcast_to(z, (N,))[i]))
            d.ctrl[:] = 0.0; d.ctrl[self.a_lift] = L[i]; d.ctrl[self.a_width] = W[i]
            if settle > 0:
                mm.dof_frictionloss[self.v_wheel] = 2.0           # brakes on while settling
                mujoco.mj_step(mm, d, nstep=int(round(settle / mm.opt.timestep)))
            if vel is not None:   # (vx, vy, wz) world: set base + wheels rolling
                vx, vy, wz = vel[i]; d.qvel[0] = vx; d.qvel[1] = vy; d.qvel[5] = wz
                c_, s_ = math.cos(YAW[i]), math.sin(YAW[i]); d.qvel[self.v_wheel] = (c_ * vx + s_ * vy) / self.r
            mujoco.mj_forward(mm, d)
            self._read(i)
        self.integ[m_] = 0; self.i_motor[m_] = 0; self.duty[m_] = 0; self.w_req[m_] = 0
        self.lift_t[m_] = L[m_]; self.lift_c[m_] = L[m_]; self.width_t[m_] = W[m_]; self.width_c[m_] = W[m_]
        self.t[m_] = 0; self.energy_j[m_] = 0; self.tipped[m_] = False; self.cut[m_] = False; self.t_low[m_] = 0
        self.soc[m_, 0] = S0[m_]; self.v1[m_] = 0; self.vbat[m_, 0] = self._ocv(self.soc[m_, 0]) * self.cells
        self.drv.reset(m_); self.drv.steer_cmd[m_] = self.qpos[m_][:, self.q_steer]
        self._state()

    def _read(self, i):
        d = self.datas[i]
        self.qpos[i] = d.qpos; self.qvel[i] = d.qvel; self.sens[i] = d.sensordata
        self.xw[i] = d.xpos[self.b_wheel]; self.actf[i] = d.actuator_force

    def _state(self):
        """Derived lite-style state from the raw MuJoCo arrays."""
        q, v = self.qpos, self.qvel
        self.pos = q[:, 0:2]; self.zb = q[:, 2]
        w, x, y, z = q[:, 3], q[:, 4], q[:, 5], q[:, 6]
        self.yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)
        self.R = self._rotm(q[:, 3:7])
        # roll / pitch against GRAVITY (what the IMU measures; REP-103, nose down = +pitch): identical to the
        # quaternion angles under normal gravity, and right on the tilted-gravity inclines (slope tasks, validation)
        gb = np.einsum('nji,nj->ni', self.R, self.ghat)
        self.roll = np.arctan2(-gb[:, 1], -gb[:, 2]); self.pitch = np.arcsin(np.clip(gb[:, 0], -1, 1))
        self.upg = -gb[:, 2]                                   # cos(body tilt from the gravity vertical)
        om_w = np.einsum('nij,nj->ni', self.R, v[:, 3:6])           # angular velocity, world
        self.om_w = om_w
        self.V = np.stack([cy * v[:, 0] + sy * v[:, 1], -sy * v[:, 0] + cy * v[:, 1], om_w[:, 2]], 1)
        self.delta = q[:, self.q_steer]; self.w = v[:, self.v_wheel]; self.susp = q[:, self.q_susp]
        self.lift = q[:, self.q_lift]; self.width = q[:, self.q_width]
        self.Fz = self.sens[:, :4]
        # wheel contact velocities (rigid-body estimate at the wheel centres) along each wheel's heading / lateral
        rel = self.xw - q[:, None, 0:3]
        vw = v[:, None, 0:3] + np.cross(om_w[:, None, :], rel)
        hd = self.yaw[:, None] + self.delta
        u = np.cos(hd) * vw[..., 0] + np.sin(hd) * vw[..., 1]; lat = -np.sin(hd) * vw[..., 0] + np.cos(hd) * vw[..., 1]
        rw = self.r * self.w
        self.slip = (rw - u) / np.maximum(np.maximum(np.abs(u), np.abs(rw)), 0.005)
        self.alpha = np.arctan2(lat, np.maximum(np.abs(u), 0.005))
        # tip margin, lite definition: wheel-load pressure point vs the support rectangle (+ wheel half-width edge)
        Ft = np.maximum(self.Fz.sum(1), 1e-6); cxw = SX * self.Lh; cyw = SY * (self.Th0 + self.width[:, SIDE])
        xp = (self.Fz * cxw).sum(1) / Ft; yp = (self.Fz * cyw).sum(1) / Ft
        ex = 0.5 * self.ww * np.abs(np.sin(self.delta)).mean(1); ey = 0.5 * self.ww * np.abs(np.cos(self.delta)).mean(1)
        yL, yR = cyw[:, 0], cyw[:, 1]
        mx = (self.Lh + ex - np.abs(xp)) / (self.Lh + ex); my = np.minimum(yL + ey - yp, yp - yR + ey) / ((yL - yR) / 2 + ey)
        self.margin_tip = np.where(self.Fz.sum(1) > 1.0, np.minimum(mx, my), -1.0)

    @staticmethod
    def _rotm(qt):
        w, x, y, z = qt[:, 0], qt[:, 1], qt[:, 2], qt[:, 3]
        return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], 1),
                         np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], 1),
                         np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1)], 1)

    # ------------------------------------------------------------------------------------------------ commands
    def set_twist(self, vx, vy=0.0, wz=0.0):
        self.drv.cmd_mode = 'twist'; self.drv.cmd[:, 0] = vx; self.drv.cmd[:, 1] = vy; self.drv.cmd[:, 2] = wz

    def set_modules(self, steer, speed):
        self.drv.cmd_mode = 'module'; self.drv.mod_steer[:] = steer; self.drv.mod_speed[:] = speed

    def set_lift(self, h):
        self.lift_t[:] = np.clip(h, self.rp['lift_lo'], self.rp['lift_hi'])

    def set_width(self, wd):
        self.width_t[:] = np.clip(wd, self.rp['width_lo'], self.rp['width_hi'])

    # ------------------------------------------------------------------------------------------------ step
    def step(self, n=1):
        for _ in range(n):
            self._tick()

    def _tick(self):
        N, dt = self.N, self.dt; alive = ~self.tipped
        self.drv.update_geometry(self.delta, self.width, self.width_t)
        self.w_req = self.drv._driver() * alive[:, None]
        # steering servo (gz law) -> velocity actuator ctrl
        sv = np.clip(self.kp_steer * (self.drv.steer_cmd - self.delta), -self.steer_vmax, self.steer_vmax)
        # lift / width: rate-limited set points
        self.lift_c += np.clip(self.lift_t - self.lift_c, -self.lift_rate * dt, self.lift_rate * dt)
        self.width_c += np.clip(self.width_t - self.width_c, -self.width_rate * dt, self.width_rate * dt)
        # wheel motor: lite's duty PI + driver + DC line (the line itself is the MuJoCo actuator)
        Vb = np.where(self.cut[:, None], 0.0, self.vbat); we = self.w
        Ko, R, eta = self.Ko, self.Rt, self.eta * self.eta_scale
        ff = (self.w_req * Ko + self.I0 * R * np.tanh(self.w_req / 0.5)) / np.maximum(Vb, 1.0)
        raw = ff + self.kp_duty * (self.w_req - we) + self.integ
        duty = np.clip(raw, -1.0, 1.0); unsat = np.abs(raw) < 1.0
        Va = duty * Vb; Vm = np.sign(Va) * np.maximum(np.abs(Va) - self.drop, 0.0)
        I = np.clip((Vm - Ko * we) / R, -self.ilim, self.ilim)
        self.integ = np.where(unsat, self.integ + self.ki_duty * (self.w_req - we) * dt, self.integ)
        g = (np.sign(I) * we <= 1e-4)
        fric = eta * Ko * self.I0 + self.c_rr * np.maximum(self.Fz, 0) * self.r + g * (1.0 / eta - eta) * Ko * np.abs(I)
        fric = np.where(alive[:, None], fric, 2.0)
        Vm = Vm * alive[:, None]
        self.duty = duty; self.i_motor = I
        ctrl = self.ctrl
        ctrl[:, self.a_steer] = sv * alive[:, None]; ctrl[:, self.a_drive] = Vm
        ctrl[:, self.a_lift] = self.lift_c; ctrl[:, self.a_width] = self.width_c
        self.fric = fric
        # physics
        if self.pool is None:
            self._run(0, N)
        else:
            list(self.pool.map(lambda c: self._run(*c), self.chunks))
        self._state()
        # battery (lite formulas)
        wn = self.w
        I = np.clip((Vm - Ko * wn) / R, -self.ilim, self.ilim); self.i_motor = I
        p = (np.abs(Vm) + np.where(np.abs(Va) > 0, self.drop, 0.0) * (np.abs(Vm) > 0)) * np.abs(I) * np.sign(Vm * I + 1e-12)
        p_w = np.where(p > 0, p / self.deff, 0.0).sum(1)
        sv_, sbec, sidle, sstall = self.servo
        sdot = self.qvel[:, self.v_steer]
        i_servo = 4 * sidle + sstall * np.clip(np.abs(sdot) / self.steer_vmax, 0, 1).sum(1) * 0.25
        p_srv = sv_ * i_servo / sbec
        ldot = self.qvel[:, self.v_lift]; wdot = self.qvel[:, self.v_width]
        p_lift = np.where(np.abs(ldot) > 5e-4, self.lift_w[1], self.lift_w[0]).sum(1)
        p_lift += np.where(np.any(np.abs(wdot) > 5e-4, axis=1), self.width_w, 0.0)
        p_tot = np.where(self.cut, 0.0, p_w + self.p_elec + p_srv + p_lift)
        vb = np.maximum(self.vbat[:, 0], 1.0); i_b = p_tot / vb; self.ibat = i_b
        self.v1[:, 0] += dt / (self.tau1 + dt) * (i_b * self.r1 - self.v1[:, 0])
        self.soc[:, 0] = np.maximum(self.soc[:, 0] - i_b * dt / (3600 * self.cap), 0.0)
        self.vbat[:, 0] = np.maximum(self._ocv(self.soc[:, 0]) * self.cells - i_b * self.r0 - self.v1[:, 0], 0.0)
        low = self.vbat[:, 0] < self.cut_v; self.t_low = np.where(low, self.t_low + dt, 0.0); self.cut |= self.t_low > 1.0
        self.energy_j += p_tot * dt
        # real tip-over: body past 60 deg from the gravity vertical (lite: static margin < 0)
        self.tipped |= self.upg < 0.5
        self.t += dt

    def _run(self, lo, hi):
        ctrl, fric, vw, nsub = self.ctrl, self.fric, self.v_wheel, self.nsub
        for i in range(lo, hi):
            m, d = self.models[i], self.datas[i]
            d.ctrl[:] = ctrl[i]; m.dof_frictionloss[vw] = fric[i]
            mujoco.mj_step(m, d, nstep=nsub)
            self.qpos[i] = d.qpos; self.qvel[i] = d.qvel; self.sens[i] = d.sensordata
            self.xw[i] = d.xpos[self.b_wheel]; self.actf[i] = d.actuator_force

    def close(self):
        if self.pool: self.pool.shutdown(wait=False)


# ================================================================================================ lite obs
def lite_base_obs(s):
    """The 18 BASE_OBS of fastsim/lite/envs.py MasqEnv._obs, from a MasqMJ (or MasqLite) state."""
    return np.concatenate([s.V, s.roll[:, None], s.pitch[:, None], s.delta, s.w / 15.0, s.vbat / 12.6,
                           s.margin_tip[:, None], np.abs(s.slip).mean(1, keepdims=True),
                           s.lift.mean(1, keepdims=True) / 0.08, s.width.mean(1, keepdims=True) / 0.108], 1)


class NpzPolicy:
    """numpy actor from ppo_masq.py best_policy.npz: input [obs_t, obs_t-1, a_t-1] -> tanh MLP -> clip(-1, 1)."""
    def __init__(self, path):
        z = np.load(path, allow_pickle=False); self.z = {k: z[k] for k in z.files}
        self.layout = str(self.z['layout']); self.mean = self.z['obs_mean']; self.var = self.z['obs_var']
        self.layers = sorted({int(k.split('_')[1]) for k in self.z if k.startswith('pi_') and k.endswith('_weight')})
        self.od = self.mean.shape[0]; self.na = self.z['pi_%d_weight' % self.layers[-1]].shape[0]
        self.od1 = (self.od - self.na) // 2

    def __call__(self, x):
        h = np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -10, 10)
        for k, l in enumerate(self.layers):
            h = h @ self.z['pi_%d_weight' % l].T + self.z['pi_%d_bias' % l]
            if k < len(self.layers) - 1: h = np.tanh(h)
        return np.clip(h, -1, 1)


if __name__ == '__main__':
    import time
    s = MasqMJ(4, surface='asphalt')
    print('nq %d nv %d nu %d mass %.3f kg' % (s.nq, s.nv, s.nu, sum(s.m0.body_mass)))
    print('settled z %.4f, susp mm %s, Fz %s (sum %.1f N, weight %.1f N)' % (s.zb[0], np.round(s.susp[0] * 1e3, 2),
          np.round(s.Fz[0], 1), s.Fz[0].sum(), sum(s.m0.body_mass) * G))
    s.set_twist(np.array([0.3, 0.0, 0.0, 0.2]), np.array([0.0, 0.3, 0.0, 0.0]), np.array([0.0, 0.0, 0.8, 0.0]))
    t0 = time.time(); s.step(300); el = time.time() - t0
    np.set_printoptions(precision=3, suppress=True)
    print('3 s sim in %.2f s wall (%.0fx RT per env x 4)' % (el, 3.0 * 4 / el))
    print('pos', s.pos, '\nyaw', s.yaw, '\nV', s.V, '\nw', s.w, '\ndelta', s.delta, '\nFz', s.Fz, '\nvbat', s.vbat[:, 0], 'I', s.i_motor)
