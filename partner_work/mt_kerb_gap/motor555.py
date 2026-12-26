"""GM37-555 wheel motor, VNH5019 driver and 3S battery, copied from the project's MuJoCo model (fastsim/mujoco/masq_mj.py _tick/_apply_motor).
Constants: motor_555.json (exported from that code). Per robot: the same random ranges as tasks_env.py (m555_spec, _dr)."""
import json, math, os
import numpy as np
P = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'motor_555.json')))
class Motor:
    def __init__(s, rng, wheel_r=.04):
        s.eta = rng.uniform(.45, .60); s.Ko = P['Ko'] / rng.uniform(.92, 1.08); s.R = P['Rt']; s.ilim = min(6.5, rng.uniform(5.5, 8.5)); s.crr = rng.uniform(0, .03); s.r = wheel_r
        s.mass_extra = (rng.uniform(.9, 1.1) - 1) * P['mass'] + rng.uniform(0, 2); s.soc = rng.uniform(.55, 1.); s.gain = rng.uniform(.9, 1.1)
        s.lim = min(s.eta * s.Ko * s.ilim, 1.5); s.integ = np.zeros(4); s.v1 = 0.; s.v = s.ocv(); s.vmin = s.v; s.I = np.zeros(4); s.Ipk = 0.; s.cut = False; s.low = 0.; s.wh = 0.
    def ocv(s): return float(np.interp(s.soc, P['ocv_soc'], P['ocv_v'])) * P['cells']
    def step(s, req, w, on=None, dt=.001, lifts_moving=0, steer_rate=0., Fz=40.):
        """req, w in rad/s -> joint torque (N m). on: False for a dead driver channel."""
        Vb = 0. if s.cut else s.v; raw = (req * s.Ko + P['I0'] * s.R * np.tanh(req / .5)) / max(Vb, 1.) + .3 * (req - w) + s.integ; duty = np.clip(raw, -1, 1)
        s.integ = np.where(np.abs(raw) < 1, s.integ + 3. * (req - w) * dt, s.integ); Vm = duty * Vb
        if on is not None: Vm = np.where(on, Vm, 0.)
        I = np.clip((Vm - s.Ko * w) / s.R, -s.ilim, s.ilim); I = I if on is None else np.where(on, I, 0.); tau = np.clip(s.eta * s.Ko * I, -s.lim, s.lim)
        back = np.sign(I) * w <= 1e-4; fr = s.eta * s.Ko * P['I0'] + s.crr * Fz * s.r + back * (1 / s.eta - s.eta) * s.Ko * np.abs(I)      # gearbox friction, higher when the load drives the motor
        s.I = I; s.Ipk = max(s.Ipk, float(np.abs(I).max())); p = np.maximum(Vm * I, 0).sum() / P['deff']
        sv, bec, idle, stall = P['servo']; p += P['p_elec'] + sv * (4 * idle + stall * steer_rate * .25) / bec + P['lift_w'][0] * (4 - lifts_moving) + P['lift_w'][1] * lifts_moving
        ib = 0. if s.cut else p / max(s.v, 1.); s.v1 += dt / (P['tau1'] + dt) * (ib * P['r1'] - s.v1); s.soc -= ib * dt / 3600 / P['cap']; s.v = max(s.ocv() - ib * P['r0'] - s.v1, 0.); s.vmin = min(s.vmin, s.v); s.wh += p * dt / 3600
        s.low = s.low + dt if s.v < P['cut_v'] else 0.; s.cut |= s.low > 1.
        return tau - np.clip(.15 * w, -fr, fr)          # friction as a stiff brake that never pushes
def urdf_motor(u, extra):
    """gearbox inertia on the wheel axles, robot mass and payload on the chassis"""
    import re
    def wheel(m):
        return re.sub(r'\b(ixx|iyy|izz)="([^"]+)"', lambda q: f'{q[1]}="{float(q[2]) + P["arm"] * (1 if q[1] == "iyy" else .75)}"', m[0])      # ixx, izz too: Gazebo refuses a body with iyy > ixx + izz
    u, n = re.subn(r'<link name="(?:front|rear)_(?:left|right)_wheel">.*?</link>', wheel, u, flags=re.S); assert n == 4, n
    def base(m):
        a = re.search(r'<mass value="([^"]+)"', m[0]); m0 = float(a[1]); k = (m0 + extra) / m0
        t = m[0].replace(a[0], f'<mass value="{m0 + extra}"', 1); return re.sub(r'\b(i[xyz][xyz])="([^"]+)"', lambda q: f'{q[1]}="{float(q[2]) * k}"', t)
    u, n = re.subn(r'<link name="chassis_link">.*?</link>|<link name="base_link">(?:(?!</link>).)*<mass.*?</link>', base, u, count=1, flags=re.S); assert n == 1, 'no chassis link'
    return u
