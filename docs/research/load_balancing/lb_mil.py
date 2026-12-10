"""Model-in-the-loop check of the real corner_leveler.py (all modes) against the quasi-static model (lb_model.py).

The node class is instantiated with a fake clock; each 50 ms step it gets /joint_states (springs, lifts, lift effort
from the model's equilibrium), an IMU message (orientation from the model's gravity direction, and the matching
specific force for tilt_source accel) and a zero /cmd_vel; its lift commands are slewed at 12 mm/s
(lift_actuator.py) and fed back. Quasi-static: no suspension dynamics (the leveller is ~30x slower than the
3.6 Hz suspension mode, see ANALYSIS.md), so this checks the control law and its fixed points, not transients
faster than ~1 s.
Cases: narrow 20 deg side slope; mid 20 deg diagonal slope; 20 mm cross-axle twist on flat; 15 mm lateral CoG offset
on a 10 deg side slope (mid); traction setpoint on flat. Output lb_mil.json.
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import Imu, JointState

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, H)
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts'))
from lb_model import LBModel, G  # noqa: E402
import corner_leveler as CL  # noqa: E402

M = LBModel()
CORN = CL.NAMES
LB = dict(load_mode='load', lean_mode='centre', tilt_source='auto')


class Clk:
    t = 0.0

    def now(self):
        class T:
            pass
        o = T(); o.nanoseconds = int(self.t * 1e9)
        return o


def run(w, alpha, psi, params, h=(0, 0, 0, 0), T=60.0, c_off=(0, 0, 0), slip=None):
    M.c_off = np.array(c_off, float)
    args = ['--ros-args']
    for k, v in params.items():
        args += ['-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}']
    rclpy.init(args=args)
    node = CL.CornerLeveler()
    clk = Clk(); node.get_clock = lambda: clk
    cmds = []
    node.pub.publish = lambda m: cmds.append(list(m.data))
    node.pub_mode.publish = lambda m: None
    if node.pub_loads is not None:
        node.pub_loads.publish = lambda m: None
        node.pub_gt.publish = lambda m: None
    if node.pub_wh is not None:
        node.pub_wh.publish = lambda m: None
    lifts = np.zeros(4); x0 = None; hist = []
    for k in range(int(T / 0.05)):
        clk.t = k * 0.05
        st = M.solve(w, lifts, alpha, psi, h=np.asarray(h, float), x0=x0)
        if not st['ok']:
            st = M.solve(w, lifts, alpha, psi, h=np.asarray(h, float))
        if not st['ok']:
            node.destroy_node(); rclpy.shutdown()
            return dict(tipped=True, t=clk.t, hist=hist)
        x0 = st['x']
        g = st['g']                                       # gravity direction in the base frame
        roll, pitch = math.atan2(-g[1], -g[2]), math.atan2(g[0], math.hypot(g[1], g[2]))
        js = JointState()
        js.name = [f'{c}_suspension_joint' for c in CORN] + [f'{c}_lift_joint' for c in CORN] + ['width_left_joint', 'width_right_joint']
        js.position = [float(v) for v in st['s']] + [float(v) for v in lifts] + [w, w]
        js.velocity = [0.0] * len(js.name)
        js.effort = [0.0] * 4 + [float(max(0.0, n - 2.17 * 9.81)) for n in st['N']] + [0.0, 0.0]
        im = Imu()
        cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
        im.orientation.w, im.orientation.x, im.orientation.y, im.orientation.z = cr * cp, sr * cp, cr * sp, -sr * sp
        im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = (-G * g).tolist()
        node.on_js(js); node.on_imu(im)
        if slip is not None and slip[1] <= clk.t < slip[2]:
            node.slip_wheel = slip[0]; node.t_slip = clk.t
        node.step()
        if cmds:
            tgt = np.clip(np.array(cmds[-1]), 0, 0.08)
            lifts = lifts + np.clip(tgt - lifts, -0.012 * 0.05, 0.012 * 0.05)
        if k % 10 == 0:
            hist.append(dict(t=round(clk.t, 1), lifts_mm=(lifts * 1e3).round(1).tolist(), N=st['N'].round(1).tolist(),
                             margin=round(st['margin'], 2), roll=round(math.degrees(roll), 2), pitch=round(math.degrees(pitch), 2)))
    node.destroy_node(); rclpy.shutdown()
    last = hist[-1]
    # command oscillation: direction reversals > 0.5 mm over the last half
    rev = 0
    for c in range(4):
        seq = [q[c] for q in cmds[len(cmds) // 2:]]; d0 = 0; lv = seq[0] if seq else 0
        for v in seq[1:]:
            dv = v - lv
            if abs(dv) > 5e-4:
                d = 1 if dv > 0 else -1
                rev += d0 != 0 and d != d0
                d0, lv = d, v
    return dict(tipped=False, final=last, nmin=min(last['N']), spread=round(max(last['N']) - min(last['N']), 1),
                reversals_2nd_half=int(rev), hist=hist[::3])


if __name__ == '__main__':
    CASES = {
        'narrow_side20': dict(w=-0.12, alpha=20, psi=-90),
        'mid_diag20': dict(w=0.0, alpha=20, psi=-135),
        'mid_twist20mm_flat': dict(w=0.0, alpha=0, psi=0, h=(0.01, -0.01, -0.01, 0.01)),
        'mid_side10_cog15mm': dict(w=0.0, alpha=10, psi=-90, c_off=(0, 0.015, 0.0)),
        'narrow_side10_cog15mm': dict(w=-0.12, alpha=10, psi=-90, c_off=(0, 0.015, 0.0)),
        'mid_flat_traction_FL': dict(w=0.0, alpha=0, psi=0, slip=(0, 10.0, 40.0), T=60.0),
    }
    if os.environ.get('CASESEL'):
        CASES = {k: v for k, v in CASES.items() if k in os.environ['CASESEL'].split(',')}
    CONF = {'off': None, 'default': {}, 'lb': LB, 'lb_accel': dict(LB, tilt_source='accel'), 'lb_margin': dict(LB, lean_mode='margin')}
    if os.environ.get('CONFS'):
        CONF = {k: v for k, v in CONF.items() if k in os.environ['CONFS'].split(',')}
    out = {}
    for cn, c in CASES.items():
        for fn, p in CONF.items():
            if p is None:
                st = M.solve(c['w'], np.zeros(4), c['alpha'], c['psi'], h=np.asarray(c.get('h', (0, 0, 0, 0)), float)) \
                    if not c.get('c_off') else None
                if c.get('c_off'):
                    M.c_off = np.array(c['c_off'], float)
                    st = M.solve(c['w'], np.zeros(4), c['alpha'], c['psi'])
                    M.c_off = np.zeros(3)
                r = dict(tipped=not st['ok'], nmin=round(float(st['N'].min()), 1), spread=round(float(np.ptp(st['N'])), 1),
                         final=dict(margin=round(st['margin'], 2), N=st['N'].round(1).tolist(), lifts_mm=[0, 0, 0, 0]))
            else:
                pp = dict(p)
                if 'traction' in cn:
                    pp.update(traction_mode=True, traction_hold_s=1.0)
                    if fn == 'default':
                        pp['traction_mode'] = True
                kw = {k: v for k, v in c.items() if k in ('h', 'c_off', 'slip', 'T')}
                r = run(c['w'], c['alpha'], c['psi'], pp, **kw)
            out[f'{cn}|{fn}'] = r
            f = r.get('final', {})
            print(f"{cn:24s} {fn:9s} tipped {r['tipped']} margin {f.get('margin')} nmin {r.get('nmin')} spread {r.get('spread')} "
                  f"lifts {f.get('lifts_mm')} rev {r.get('reversals_2nd_half')}", flush=True)
    prev = json.load(open(f'{H}/lb_mil.json')) if os.path.exists(f'{H}/lb_mil.json') else {}
    prev.update(out)
    json.dump(prev, open(f'{H}/lb_mil.json', 'w'), indent=1)
