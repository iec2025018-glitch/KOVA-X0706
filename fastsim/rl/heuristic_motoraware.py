#!/usr/bin/env python3
"""Motor-aware scripted slope baseline (paper B7, fairness), 24 Dec 2026.

envs.heuristic() for SlopeClimbEnv is a crab switchback whose up-slope component is sized for a hard-wired ~4 deg
effective grade (the 330 rpm motor's limit), so it wastes a strong motor. This variant sizes the switchback for the
ACTIVE motor, with privileged knowledge of the true constants of every env:

  limit  = climb_limit_from_motor(motor_model.yaml, variant, mass = robot + payload, v = 0.3 m/s, margin 0.9,
                                  v_batt = the env's battery voltage at the start,
                                  eta x the env's eta_scale, driver = the env's driver)      [reconfig_core.py]
  limit' = asin(max(0, sin(limit) - c_rr))       (rolling resistance takes c_rr m g of the 4 m tau / r budget)
  grade  = min(0.8 limit', board angle)          ->  up-slope fraction frac = clip(tan(grade) / tan(angle), 0.15, 1)

Everything else (0.3 m/s speed, side switching, yaw hold, corridor turn-back at |y| > 1.2 m) is the original
heuristic, so the only difference is the grade it aims for. frac = 1 (straight up) when the motor can take the board.

speed_opt=True ('heur_motor_v'): also picks the speed. For v in 0.10, 0.15 ... 0.45 m/s the grade g(v) is computed as
above at that v, and the v maximising the climb rate v sin g(v) is used (a DC motor gives more torque slower: at a fixed
0.3 m/s the 107 rpm motor is already at 2/3 of its no-load speed and the fixed-v rule aims for a ~3 deg grade).

Tuned variant (paper fairness, 25 Dec): factor in {0.8, 1.0, 1.2, 1.5} x crr_sub on/off x speed_opt on/off swept per
motor on a VALIDATION seed set (sweep_motoraware.py, never the held-out seed); best config per motor ->
heldout/motoraware_tuned.json, scored by eval_heldout.py as 'heur_motor_tuned'.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rl_envs as R                                         # noqa: E402  (sets the fastsim / lite paths)
import masq_params as MP                                    # noqa: E402

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
from reconfig_core import climb_limit_from_motor            # noqa: E402

G = 9.81


def grade_limits(env, variant, driver, v=0.3, factor=0.8, crr_sub=True):
    """Per-env target grade and limit (rad) at speed v for `variant` (motor_model.yaml name) and `driver`."""
    cfg = MP.motor_yaml(); cfg = dict(cfg); cfg['motor_model'] = dict(cfg['motor_model'], driver=driver)
    s = env.sim; out = np.zeros(env.N); lim = np.zeros(env.N)
    cache = {}
    for i in range(env.N):
        es = float(s.eta_scale[i, 0]); mass = float(s.m[i, 0]); vb = float(s.vbat[i, 0])
        key = (round(es, 6), round(mass, 6), round(vb, 4))
        if key not in cache:
            def consts(vd, es=es):
                Nr, Rm, kt, i0, eta, vn = MP.motor_constants(vd)
                return Nr, Rm, kt, i0, min(1.0, eta * es), vn
            th, _ = climb_limit_from_motor(cfg, variant, mass=mass, v=v, v_batt=vb, consts=consts)
            cache[key] = math.radians(th)
        th = cache[key]
        th_eff = math.asin(max(0.0, min(1.0, math.sin(th) - (float(s.c_rr[i, 0]) if crr_sub else 0.0))))
        lim[i] = th_eff; out[i] = factor * th_eff
    return out, lim


class MotorAwareSlope:
    """policy(env, obs) for SlopeClimbEnv; call prepare(env) after env.reset() (episodes must not auto-reset)."""
    VGRID = (0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45)

    def __init__(self, variant, driver='vnh5019', factor=0.8, speed_opt=False, crr_sub=True):
        self.variant, self.driver, self.factor, self.speed_opt = variant, driver, factor, speed_opt
        self.crr_sub = crr_sub; self.grade = None

    def prepare(self, env):
        if not self.speed_opt:
            self.grade, self.limit = grade_limits(env, self.variant, self.driver, factor=self.factor, crr_sub=self.crr_sub)
            self.speed = np.full(env.N, 0.3); return
        ang = np.asarray(env.angle, float); best = np.full(env.N, -1.0)
        self.grade = np.zeros(env.N); self.limit = np.zeros(env.N); self.speed = np.full(env.N, 0.3)
        for v in self.VGRID:
            g, lim = grade_limits(env, self.variant, self.driver, v=v, factor=self.factor, crr_sub=self.crr_sub)
            rate = v * np.sin(np.minimum(g, ang)); better = rate > best + 1e-9
            best = np.where(better, rate, best); self.grade = np.where(better, g, self.grade)
            self.limit = np.where(better, lim, self.limit); self.speed = np.where(better, v, self.speed)

    def __call__(self, env, obs):
        ang = obs[:, 18]; y = obs[:, 20]
        g = np.minimum(self.grade, np.maximum(ang, 1e-6))
        frac = np.clip(np.tan(g) / np.maximum(np.tan(ang), 1e-6), 0.15, 1.0)
        side = np.where(y > 1.2, -1.0, np.where(y < -1.2, 1.0, np.sign(np.sin(env.sim.t / 6.0) + 1e-9)))
        k = self.speed / 0.5                                          # twist action scale (VMAX 0.5 m/s)
        vx = k * frac; vy = k * np.sqrt(1 - frac ** 2) * side
        return np.stack([vx, vy, -2.0 * np.sin(env.sim.yaw)], 1)
