#!/usr/bin/env python3
"""MuJoCo (masq_mj.MasqMJ) vs fastsim lite (MasqLite), same motor / driver / battery / controller code, 3 motors.

    python validate_mj.py            -> prints a table, writes results/validate_mj.json + .md

Tests (asphalt mu 0.8 unless said, VNH5019, SoC 0.9, module mode steer 0):
  top      full duty on flat ground (wheel request 80 rad/s): steady ground speed, wheel speed, motor current
  slope    max uniform incline the robot still climbs at a 0.25 m/s wheel request (mean uphill speed over the last
           2 s of 6 s >= 0.05 m/s), bisection 0..45 deg. MuJoCo incline = gravity tilted about y (an infinite
           incline: no board edges)
  launch   slip case 1, wet grass (mu 0.22): full duty from rest, mean |slip| over 0-1.5 s and speed at 1.5 s
  slide    slip case 2, wet grass: body sliding sideways at 0.4 m/s, wheels straight and held (request 0):
           lateral distance until it stops (Coulomb: v^2 / (2 mu g) = 37 mm)
  hold     max incline a parked robot (request 0) holds on wet grass and on asphalt (creep < 2 mm/s after 3 s, not
           tipped): grip (atan mu = 12.4 / 38.7 deg) or gearbox back-drive limited
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import masq_mj as M                                         # noqa: E402
from masq_lite import MasqLite                              # noqa: E402
from terrain import Incline, Flat                           # noqa: E402

# the 555 entry of the current motor_model.yaml (ga37_555_12v_200rpm_enc, 'placeholder'), passed as constants because
# the bundle copy of the yaml on the second laptop predates it; rotor 4e-6 kg m^2 as rl_envs.motor_spec's 555 class
M555 = dict(v_nom=12.0, ratio=40.0, no_load_rpm=200, no_load_current_a=0.25, stall_torque_kgcm=12.0, stall_current_a=5.0,
            rotor_inertia=4e-6)
# m555 = the user's chosen motor and the sim default since 24 Dec: TT GM37-555PM 12 V 250 rpm (1:19) + encoder
MOTORS = [('m330', 'jgb37_520_12v_330rpm'), ('m107enc', 'jgb37_520_12v_107rpm_enc'), ('m555', 'gm37_555pm_12v_250rpm_enc')]
SOC = 0.9


PAYLOAD_EQ = 0.63   # kg: MuJoCo model (electronics:=true, 16.31 kg) minus lite's masq_params URDF (15.68 kg)


class LiteRig:
    name = 'lite'
    def __init__(self, variant, surface):
        # same robot as MuJoCo: lite's URDF mass is 15.68 kg (electronics off) -> +0.63 kg payload = 16.31 kg;
        # the GM37-555 gets the firmware current limit 6.5 A like MasqMJ
        self.s = MasqLite(1, surface=surface, variant=None if isinstance(variant, dict) else variant, driver='vnh5019', passes=2,
                          payload_kg=PAYLOAD_EQ)
        if M.is_555(variant): self.s.ilim[:] = np.minimum(self.s.ilim, M.FW_ILIM_555)
        if isinstance(variant, dict):
            s = self.s; Nr, R, kt, i0, eta, vn = M.MP.motor_constants(variant)
            s.Ko[:] = kt * Nr; s.Rt[:] = R + s.Rdrv; s.eta[:] = eta; s.I0[:] = i0; s.Jw[:] = s.Jw_wheel + 4e-6 * Nr ** 2
    def run(self, deg=0.0, speed=0.0, sec=3.0, vy0=0.0):
        s = self.s; s.terrain = (Incline(math.radians(deg)) if deg else Flat()).bind(1)
        s.reset(soc=SOC); s.V[:, 1] = vy0
        s.set_modules(np.zeros((1, 4)), np.full((1, 4), speed)); log = []
        for _ in range(int(round(sec / s.dt))):
            s.step(1)
            # along-slope position (lite pos is horizontal)
            log.append((s.t[0], s.pos[0, 0] / math.cos(math.radians(deg)), s.pos[0, 1], s.V[0, 0] / math.cos(math.radians(deg)),
                        s.V[0, 1], s.w[0].mean(), np.abs(s.slip[0]).mean(), np.abs(s.i_motor[0]).mean()))
        return np.array(log)


class MjRig:
    name = 'mujoco'
    def __init__(self, variant, surface):
        self.s = M.MasqMJ(1, surface=surface, variant=variant, driver='vnh5019')
    def run(self, deg=0.0, speed=0.0, sec=3.0, vy0=0.0):
        s = self.s; m = s.models[0]; a = math.radians(deg)
        m.opt.gravity[:] = (-M.G * math.sin(a), 0.0, -M.G * math.cos(a))
        s.reset(soc=SOC, settle=0.4, vel=np.array([[0.0, vy0, 0.0]]) if vy0 else None)
        s.set_modules(np.zeros((1, 4)), np.full((1, 4), speed)); log = []
        for _ in range(int(round(sec / s.dt))):
            s.step(1)
            log.append((s.t[0], s.pos[0, 0], s.pos[0, 1], s.V[0, 0], s.V[0, 1], s.w[0].mean(), np.abs(s.slip[0]).mean(),
                        np.abs(s.i_motor[0]).mean()))
        return np.array(log)


def top(rig):
    L = rig.run(0.0, 80.0, 4.0); last = L[L[:, 0] > 3.0]
    return dict(v=float(last[:, 3].mean()), w=float(last[:, 5].mean()), i=float(last[:, 7].mean()))


def climbs(rig, deg, v=0.25):
    L = rig.run(deg, v / 0.04, 6.0); last = L[L[:, 0] > 4.0]
    ok = float(last[:, 3].mean()) >= 0.05
    if rig.name == 'mujoco': ok = ok and not rig.s.tipped[0] and rig.s.R[0, 2, 2] > 0.9    # still upright on the plane
    return ok


def bisect(pred, lo=0.0, hi=45.0, it=8):
    if not pred(lo + 0.25): return lo
    if pred(hi): return hi
    for _ in range(it):
        mid = 0.5 * (lo + hi)
        if pred(mid): lo = mid
        else: hi = mid
    return 0.5 * (lo + hi)


def launch(rig):
    L = rig.run(0.0, 80.0, 1.5)
    return dict(slip=float(L[:, 6].mean()), v=float(L[-1, 3]))


def slide(rig):
    L = rig.run(0.0, 0.0, 1.5, vy0=0.4)
    return dict(dy_mm=float((L[-1, 2] - 0.0) * 1e3), vy_end=float(L[-1, 4]))


def holds(rig, deg):
    # steady creep < 2 mm/s over the last second of 4 s and not tipped (lite freezes a tipped robot: V = 0, which
    # once made it 'hold' 45 deg on wet grass); the start-up roll-back while the PI builds current is not counted
    L = rig.run(deg, 0.0, 4.0); v = np.abs(L[L[:, 0] > 3.0, 3]).mean()
    tip = bool(rig.s.tipped[0]) if rig.name == 'lite' else bool(rig.s.R[0, 2, 2] < 0.9)
    return v < 0.002 and not tip


def main():
    out = {}
    for key, var in MOTORS:
        row = {}
        for Rig in (LiteRig, MjRig):
            ra = Rig(var, 'asphalt'); rg = Rig(var, 'wet_grass')
            r = dict(top=top(ra), slope_deg=bisect(lambda d: climbs(ra, d)), launch=launch(rg), slide=slide(rg),
                     hold_wet_grass_deg=bisect(lambda d: holds(rg, d), 0, 45, 7),
                     hold_asphalt_deg=bisect(lambda d: holds(ra, d), 0, 60, 7))
            row[Rig.name] = r
            print(key, Rig.name, json.dumps(r), flush=True)
        out[key] = row
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    json.dump(out, open(os.path.join(HERE, 'results', 'validate_mj.json'), 'w'), indent=1)
    lines = ['| motor | sim | top speed m/s (wheel rad/s, I A) | max climb deg @0.25 m/s | launch wet grass: mean slip, v@1.5 s | '
             'side slide wet grass mm | hold deg wet grass / asphalt |', '|' + '---|' * 7]
    for key, row in out.items():
        for sim, r in row.items():
            lines.append('| %s | %s | %.3f (%.1f, %.2f) | %.1f | %.3f, %.3f | %.0f | %.1f / %.1f |' % (
                key, sim, r['top']['v'], r['top']['w'], r['top']['i'], r['slope_deg'], r['launch']['slip'], r['launch']['v'],
                r['slide']['dy_mm'], r['hold_wet_grass_deg'], r['hold_asphalt_deg']))
    open(os.path.join(HERE, 'results', 'validate_mj.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
