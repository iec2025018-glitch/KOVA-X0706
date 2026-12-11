#!/usr/bin/env python3
"""Shared masqiller parameters for both fast simulators (MuJoCo MJCF generator and the numpy lite sim).

Everything is read from the robot's own sources, nothing is retyped:
  * URDF  : masqiller_description/urdf/masqiller.urdf.xacro expanded with xacro (sim:=true) when ROS is
            available, else the pre-expanded urdf/masqiller.urdf. Masses, inertias, joint origins, limits,
            damping/friction, mimic multipliers and the Gazebo suspension spring (explicit JointPositionController
            p_gain/d_gain/initial_position, else legacy springStiffness/Reference + <dynamics damping>).
  * motor : swerve_sim_env/config/masqiller_models/motor_model.yaml (variants, driver presets, battery).
  * grip  : swerve_sim_env/config/masqiller_models/grip_presets.yaml (mu, slip compliances per surface).

Only stdlib + numpy (+ PyYAML, which ships with ROS / Ubuntu as python3-yaml).
"""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

try:
    import yaml
except ImportError:          # pragma: no cover - python3-yaml is a ROS dependency
    yaml = None

HOME = os.path.expanduser('~')
DESC = os.path.join(HOME, 'ros2_ws/src/masqiller_description')
CFG = os.path.join(HOME, 'ros2_ws/src/swerve_sim_env/config/masqiller_models')
HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, 'cache')

KGCM = 0.0980665
RPM = 2 * math.pi / 60
G = 9.81
CORNERS = ['front_left', 'front_right', 'rear_left', 'rear_right']     # FL FR RL RR (swerve_driver order)
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


# ----------------------------------------------------------------------------------------------- URDF
def urdf_text(prefer_xacro=True, refresh=False):
    """Expanded sim URDF text. xacro output is cached in fastsim/cache/masqiller_sim.urdf."""
    os.makedirs(CACHE, exist_ok=True)
    cached = os.path.join(CACHE, 'masqiller_sim.urdf')
    src = os.path.join(DESC, 'urdf/masqiller.urdf.xacro')
    if os.path.exists(cached) and not refresh and os.path.getmtime(cached) >= os.path.getmtime(src):
        return open(cached).read()
    if prefer_xacro:
        cmd = ('source /opt/ros/*/setup.bash >/dev/null 2>&1; '
               'source %s/ros2_ws/install/setup.bash >/dev/null 2>&1; xacro %s sim:=true' % (HOME, src))
        try:
            out = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=120)
            if out.returncode == 0 and '<robot' in out.stdout:
                open(cached, 'w').write(out.stdout)
                return out.stdout
        except (OSError, subprocess.TimeoutExpired):
            pass
    return open(os.path.join(DESC, 'urdf/masqiller.urdf')).read()     # pre-expanded (sim:=false) fallback


def _vec(s, n=3, default=0.0):
    if s is None:
        return np.full(n, default, float)
    return np.array([float(x) for x in s.split()], float)


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, q):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


class Urdf:
    def __init__(self, text=None):
        text = text or urdf_text()
        root = ET.fromstring(text)
        self.links, self.joints, self.child_of = {}, {}, {}
        for l in root.findall('link'):
            i = l.find('inertial')
            if i is None:
                self.links[l.get('name')] = (0.0, np.zeros(3), np.zeros((3, 3)), [])
            else:
                o = i.find('origin'); I = i.find('inertia').attrib
                Im = np.array([[float(I['ixx']), float(I['ixy']), float(I['ixz'])],
                               [float(I['ixy']), float(I['iyy']), float(I['iyz'])],
                               [float(I['ixz']), float(I['iyz']), float(I['izz'])]])
                rpy = _vec(o.get('rpy') if o is not None else None)
                Rr = rpy_matrix(rpy)
                self.links[l.get('name')] = (float(i.find('mass').get('value')),
                                             _vec(o.get('xyz') if o is not None else None), Rr @ Im @ Rr.T, [])
            cols = []
            for c in l.findall('collision'):
                o = c.find('origin'); g = c.find('geometry')[0]
                cols.append(dict(type=g.tag, xyz=_vec(o.get('xyz') if o is not None else None),
                                 rpy=_vec(o.get('rpy') if o is not None else None),
                                 size=_vec(g.get('size')) if g.tag == 'box' else None,
                                 radius=float(g.get('radius', 0)), length=float(g.get('length', 0))))
            self.links[l.get('name')][3].extend(cols)
        for j in root.findall('joint'):
            o = j.find('origin'); lim = j.find('limit'); dyn = j.find('dynamics'); mim = j.find('mimic'); ax = j.find('axis')
            d = dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                     child=j.find('child').get('link'),
                     xyz=_vec(o.get('xyz') if o is not None else None), rpy=_vec(o.get('rpy') if o is not None else None),
                     axis=_vec(ax.get('xyz')) if ax is not None else np.array([1.0, 0, 0]),
                     lower=float(lim.get('lower', 0)) if lim is not None else 0.0,
                     upper=float(lim.get('upper', 0)) if lim is not None else 0.0,
                     effort=float(lim.get('effort', 0)) if lim is not None else 0.0,
                     velocity=float(lim.get('velocity', 0)) if lim is not None else 0.0,
                     damping=float(dyn.get('damping', 0)) if dyn is not None else 0.0,
                     friction=float(dyn.get('friction', 0)) if dyn is not None else 0.0,
                     mimic=(mim.get('joint'), float(mim.get('multiplier', 1)), float(mim.get('offset', 0))) if mim is not None else None)
            self.joints[d['name']] = d
            self.child_of[d['child']] = d['name']
        # Suspension spring-damper: self.spring[joint] = (K N/m, q_ref m, D N s/m or None). Two URDF forms:
        #  (a) explicit (bundle spring part 3): one gz JointPositionController per suspension joint, p_gain = K,
        #      d_gain = D, initial_position = q_ref (free position); the joint's <dynamics damping> is then 0.
        #      f = K (q_ref - q) - D qdot, the same law as MuJoCo stiffness / springref / damping.
        #  (b) legacy implicit: <gazebo reference="joint"><springStiffness>/<springReference> (or the older
        #      <gazebo><joint name> form), D = None -> the caller uses the joint's <dynamics damping>.
        # (a) wins when both are present (the plugin is what Gazebo actually applies).
        self.spring = {}
        for g in list(root.iter('gazebo')) + list(root.iter('joint')):
            k = g.find('springStiffness'); r = g.find('springReference')
            name = g.get('reference') if g.tag == 'gazebo' else g.get('name')
            if k is not None and name:
                self.spring[name] = (float(k.text), float(r.text) if r is not None else 0.0, None)
        for pl in root.iter('plugin'):
            if 'JointPositionController' not in pl.get('name', '') and 'joint-position-controller' not in pl.get('filename', ''):
                continue
            jn = (pl.findtext('joint_name') or '').strip(); kp = pl.findtext('p_gain')
            if jn.endswith('_suspension_joint') and kp is not None:
                self.spring[jn] = (float(kp), float(pl.findtext('initial_position') or 0.0), float(pl.findtext('d_gain') or 0.0))
        names = set(self.links)
        self.root = [n for n in names if n not in self.child_of][0]

    def resolve(self, q):
        """Actuated joint values (dict) -> every joint value (mimics applied)."""
        out = {}
        for n, j in self.joints.items():
            if j['mimic'] is not None:
                m, k, o = j['mimic']; out[n] = k * q.get(m, 0.0) + o
            else:
                out[n] = q.get(n, 0.0)
        return out

    def fk(self, q):
        """Link frames (4x4, in the root link = base_footprint frame) for joint values q (dict, mimics resolved)."""
        qa = self.resolve(q); T = {self.root: np.eye(4)}
        def get(link):
            if link in T: return T[link]
            j = self.joints[self.child_of[link]]
            A = np.eye(4); A[:3, :3] = rpy_matrix(j['rpy']); A[:3, 3] = j['xyz']
            B = np.eye(4); v = qa[j['name']]
            if j['type'] == 'prismatic': B[:3, 3] = j['axis'] / np.linalg.norm(j['axis']) * v
            elif j['type'] in ('revolute', 'continuous'): B[:3, :3] = axis_angle(j['axis'], v)
            T[link] = get(j['parent']) @ A @ B
            return T[link]
        for l in self.links: get(l)
        return T

    def subtree(self, link):
        out = [link]
        for j in self.joints.values():
            if j['parent'] == link: out += self.subtree(j['child'])
        return out

    def lump(self, links, T, frame=np.eye(4)):
        """Mass, CoM and inertia (about the CoM) of a set of links, expressed in `frame` (4x4 in root coords)."""
        Fi = np.linalg.inv(frame); ms, cs, Is = [], [], []
        for l in links:
            m, c, I, _ = self.links[l]
            if m <= 0: continue
            A = Fi @ T[l]; R = A[:3, :3]
            ms.append(m); cs.append(A[:3, :3] @ c + A[:3, 3]); Is.append(R @ I @ R.T)
        M = sum(ms); C = sum(m * c for m, c in zip(ms, cs)) / M; I = np.zeros((3, 3))
        for m, c, Ii in zip(ms, cs, Is):
            d = c - C; I += Ii + m * (d @ d * np.eye(3) - np.outer(d, d))
        return M, C, I


def config_q(lift=0.0, width=0.0, susp=0.0, steer=0.0):
    """Actuated joint values for a uniform lift (m), width offset (m), suspension (m) and steering (rad)."""
    q = {'width_left_joint': width, 'width_right_joint': width}
    for c in CORNERS:
        q[c + '_lift_joint'] = lift; q[c + '_suspension_joint'] = susp; q[c + '_steer_joint'] = steer
    return q


# ----------------------------------------------------------------------------------------------- YAML
def _yaml(path):
    if yaml is None:
        raise RuntimeError('PyYAML missing (sudo apt install python3-yaml)')
    return yaml.safe_load(open(path))


def motor_yaml():
    return _yaml(os.path.join(CFG, 'motor_model.yaml'))


def grip_yaml():
    return _yaml(os.path.join(CFG, 'grip_presets.yaml'))


def motor_constants(v):
    """Same as swerve_sim_env motor_model.py: variant dict -> (N, R25, Kt motor side, I0, eta, v_nom)."""
    N = float(v['ratio']); vn = float(v.get('v_nom', 12.0)); i0 = float(v.get('no_load_current_a', 0.08))
    if 'resistance_ohm' in v:
        R = float(v['resistance_ohm']); kt = float(v['kt_nm_per_a']); eta = float(v.get('efficiency', 0.6))
    else:
        R = vn / float(v['stall_current_a'])
        w0 = float(v['no_load_rpm']) * RPM
        kt = (vn - i0 * R) / (w0 * N)
        if 'efficiency_override' in v:
            eta = float(v['efficiency_override'])
        else:
            eta = float(v['stall_torque_kgcm']) * KGCM / (kt * N * (float(v['stall_current_a']) - i0))
    return N, R, kt, i0, min(max(eta, 0.05), 1.0), vn


def motor_params(variant=None, driver=None, ymot=None):
    """Flat dict of wheel-motor + driver + battery parameters for one variant/driver."""
    y = ymot or motor_yaml(); c = y['motor_model']
    variant = variant or c['variant']; driver = driver or c.get('driver')
    if not variant.startswith('jgb') and variant not in y['variants']:
        variant = 'jgb37_520_12v_' + variant
    N, R, kt, i0, eta, vn = motor_constants(y['variants'][variant])
    drv = dict(driver_drop_v=c.get('driver_drop_v', 0.0), driver_resistance_ohm=c.get('driver_resistance_ohm', 0.0),
               current_limit_a=c.get('current_limit_a', 2.5))
    if driver:
        drv.update(y['drivers'][driver])
    b = y['battery']
    return dict(variant=variant, driver=driver, N=N, R_motor=R, kt=kt, Ko=kt * N, I0=i0, eta=eta, v_nom=vn,
                R_drv=drv['driver_resistance_ohm'], drop=drv['driver_drop_v'], i_lim=drv['current_limit_a'],
                driver_eff=c.get('driver_efficiency', 0.95), regen=bool(c.get('regen', False)),
                rotor_inertia=float(y['variants'][variant].get('rotor_inertia', c.get('rotor_inertia', 1.5e-6))),
                wheel_inertia=c.get('wheel_inertia', 1.45e-4), allow_backdrive=bool(c.get('allow_backdrive', False)),
                electronics_w=c.get('electronics_w', 22.0), servo_v=c.get('servo_supply_v', 6.0),
                servo_bec_eff=c.get('servo_bec_efficiency', 0.85), servo_idle_a=c.get('servo_idle_a', 0.01),
                servo_stall_a=c.get('servo_stall_a', 2.5), servo_stall_nm=c.get('servo_stall_nm', 1.2),
                lift_hold_w=c.get('lift_hold_w', 1.0), lift_moving_w=c.get('lift_moving_w', 4.0),
                width_moving_w=c.get('width_moving_w', 4.0),
                cells=int(b['cells_series']), capacity_ah=float(b['capacity_ah']), soc0=float(b['initial_soc']),
                r0=float(b['r0_ohm']), r1=float(b.get('r1_ohm', 0.0)), tau1=float(b.get('tau1_s', 20.0)),
                cutoff_v_cell=float(b.get('cutoff_v_per_cell', 3.3)),
                ocv_soc=list(map(float, b['ocv_soc'])), ocv_v=list(map(float, b['ocv_v_cell'])))


def grip_presets():
    g = grip_yaml()
    return {k: dict(mu=float(v['mu']), mu2=float(v.get('mu2', v['mu'])), c_long=float(v['slip_longitudinal']),
                    c_lat=float(v['slip_lateral'])) for k, v in g['presets'].items()}


# ----------------------------------------------------------------------------------------------- robot
def robot_params(urdf=None):
    """Geometry / inertia summary used by the lite sim (and printed by gen_mjcf.py)."""
    u = urdf or Urdf()
    T0 = u.fk(config_q(0.0, 0.0)); T8 = u.fk(config_q(0.08, 0.0))
    M, C0, I0 = u.lump(list(u.links), T0)
    _, C8, _ = u.lump(list(u.links), T8)
    fl = T0['front_left_wheel'][:3, 3]
    wheel = u.links['front_left_wheel']
    unsprung = [u.subtree(c + '_wheel_carrier') for c in CORNERS]
    m_unsprung = sum(u.links[l][0] for l in unsprung[0])
    m_arms = sum(u.links[c][0] for c in ('front_left_upper_arm', 'front_left_lower_arm'))
    sj = u.joints['front_left_suspension_joint']; wj = u.joints['front_left_wheel_joint']
    stj = u.joints['front_left_steer_joint']; lj = u.joints['front_left_lift_joint']; wd = u.joints['width_left_joint']
    if 'front_left_suspension_joint' not in u.spring:      # e.g. rigid_suspension:=true; old silent default kept
        import sys; print('masq_params: WARNING no suspension spring in the URDF, using K 1910 / q_ref -0.0192053',
                          file=sys.stderr)
    k, ref, d_susp = u.spring.get('front_left_suspension_joint', (1910.0, -0.0192053, None))
    if d_susp is None:                       # legacy implicit spring: damping lives in <dynamics damping>
        d_susp = sj['damping']
    rad = [c['radius'] for c in wheel[3] if c['type'] == 'cylinder']
    wlen = [c['length'] for c in wheel[3] if c['type'] == 'cylinder']
    return dict(mass=M, cog0=C0, cog_rise_per_lift=1.0 + (C8[2] - C0[2]) / 0.08, inertia=I0,   # cog_rise: CoG height above GROUND per m of lift
                half_wheelbase=abs(fl[0]), half_track0=abs(fl[1]), wheel_radius=rad[0] if rad else 0.04,
                wheel_width=wlen[0] if wlen else 0.03, wheel_center_z0=fl[2], wheel_mass=wheel[0],
                wheel_iyy=wheel[2][1, 1], m_unsprung_corner=m_unsprung + m_arms / 2,
                k_susp=k, spring_ref=ref, susp_lo=sj['lower'], susp_hi=sj['upper'], susp_damping=d_susp,
                wheel_damping=wj['damping'], wheel_friction=wj['friction'], wheel_effort=wj['effort'],
                wheel_vel_limit=wj['velocity'], steer_lo=stj['lower'], steer_hi=stj['upper'],
                steer_effort=stj['effort'], steer_vel=stj['velocity'], steer_damping=stj['damping'],
                lift_lo=lj['lower'], lift_hi=lj['upper'], lift_vel=lj['velocity'],
                width_lo=wd['lower'], width_hi=wd['upper'], width_vel=wd['velocity'])


if __name__ == '__main__':
    rp = robot_params()
    for k, v in rp.items():
        print('%-20s %s' % (k, np.round(v, 5) if isinstance(v, np.ndarray) else (round(v, 6) if isinstance(v, float) else v)))
    mp = motor_params()
    print({k: (round(v, 5) if isinstance(v, float) else v) for k, v in mp.items() if not isinstance(v, list)})
    print(grip_presets())
