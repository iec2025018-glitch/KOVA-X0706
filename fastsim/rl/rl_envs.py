#!/usr/bin/env python3
"""RL task envs for masqiller lite with motor-robust domain randomisation (24 Dec 2026).

On top of envs.py's DR (payload 0-3 kg, grip preset + mu x0.8-1.2, SoC 0.55-1, latency 0-2 steps, obs noise) every
episode draws:
  * drive motor class (per env, all four wheels the same):
      m330     JGB37-520 12 V 330 rpm (the robot's motor, yaml jgb37_520_12v_330rpm), rpm x0.92-1.08, stall torque x0.85-1.15
      m107enc  JGB37-520 12 V 107 rpm Hall encoder (yaml jgb37_520_12v_107rpm_enc), same unit spread
      m555     GA37 / 555-can 12 V class (NOT in the yaml): no-load 150-220 rpm, stall 3.3-8.0 kg.cm (3x the 330's
               1.1 up to 3x a 520 at the same rpm), stall current 3.0-4.5 A, no-load 0.2 A, base can ~7000 rpm
    constants through masq_params.motor_constants() (same formula as motor_model.py: R = V / I_stall, Ke = Kt from
    the no-load point, eta from the stall torque).
  * motor driver: VNH5019 (85 %) or L298N (15 %, 1.9 V drop, 0.65 ohm, 2 A limit)
  * gearbox efficiency scale x0.8-1.4 (vendor eta ~0.27 is likely pessimistic; the yaml expects 0.5-0.65 real)
  * rolling resistance c_rr: 35 % of envs 'soft' U(0.03, 0.08) (grass ~0.06+), else U(0, 0.03)
SlipRecovery additionally: per-env low-grip patch (wet_grass / sand / grass, mu x0.7-1.3, length 1.5-3 m) on a
random base surface (mu x0.8-1.2), instead of the fixed wet-grass-on-asphalt (the base env's grip DR is overridden
by its MuPatches terrain, so it had none).

motor_class: 'mix' (sample with MOTOR_P) or one class name or a list (per env, cycled) for evaluation.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LITE = os.path.join(HERE, '..', 'lite')
sys.path.insert(0, os.path.join(HERE, '..')); sys.path.insert(0, LITE)
import masq_params as MP                                    # noqa: E402
import envs as E                                            # noqa: E402
from terrain import Terrain, Flat                           # noqa: E402

MOTOR_CLASSES = ('m330', 'm107enc', 'm555')
MOTOR_P = (0.35, 0.25, 0.40)
DRIVERS = {'vnh5019': (0.0, 0.05, 12.0), 'l298n': (1.9, 0.65, 2.0)}     # drop V, R ohm, current limit A


def motor_spec(rng, cls, ymot, m555='range'):
    """-> (variant dict for MP.motor_constants, rotor inertia at the motor shaft).
    cls 'yaml:<variant>': that motor_model.yaml variant exactly (no unit spread, no rng draws; held-out evaluation).
    m555 'range' (default, the 24 Dec training range) | 'gm37': m555 re-centred on the TT GM37-555PM 1:19 sheet
    (yaml gm37_555pm_12v_250rpm_enc: 250 rpm, stall 19.3 kg.cm / 8.5 A) with rpm x0.92-1.08, torque x0.85-1.15."""
    if cls.startswith('yaml:'):
        v = dict(ymot['variants'][cls[5:]])
        return v, float(v.get('rotor_inertia', 1.5e-6))
    if cls in ('m330', 'm107enc'):
        v = dict(ymot['variants']['jgb37_520_12v_330rpm' if cls == 'm330' else 'jgb37_520_12v_107rpm_enc'])
        v['no_load_rpm'] = float(v['no_load_rpm']) * rng.uniform(0.92, 1.08)
        v['stall_torque_kgcm'] = float(v['stall_torque_kgcm']) * rng.uniform(0.85, 1.15)
        return v, 1.5e-6
    if m555 == 'gm37':
        v = dict(ymot['variants']['gm37_555pm_12v_250rpm_enc'])
        v['no_load_rpm'] = float(v['no_load_rpm']) * rng.uniform(0.92, 1.08)
        v['stall_torque_kgcm'] = float(v['stall_torque_kgcm']) * rng.uniform(0.85, 1.15)
        return v, float(v.get('rotor_inertia', 4.0e-6))
    rpm = rng.uniform(150.0, 220.0)
    return dict(v_nom=12.0, ratio=7000.0 / rpm, no_load_rpm=rpm, no_load_current_a=0.2,
                stall_torque_kgcm=rng.uniform(3.3, 8.0), stall_current_a=rng.uniform(3.0, 4.5)), 4.0e-6


class MotorDR:
    """Mixin: motor / driver / eta / rolling-resistance DR at every (auto-)reset.
    driver_mode 'mix' (default: VNH5019 85 %, L298N 15 %) or a fixed 'vnh5019' / 'l298n' (no rng draw).
    m555 class attribute: 'range' (default) or 'gm37' (see motor_spec)."""
    driver_mode = 'mix'
    m555 = 'range'
    # opt-in action smoothing (25 Dec): applied twist = smooth * previous applied + (1 - smooth) * action, reset to 0
    # at every episode start; 0.0 (default) = off, the envs behave exactly as before
    smooth = 0.0

    def _apply(self, a):
        if self.smooth > 0:
            a = np.clip(np.asarray(a, float), -1, 1)
            if getattr(self, '_a_s', None) is None or self._a_s.shape != a.shape: self._a_s = np.zeros_like(a)
            self._a_s = self.smooth * self._a_s + (1.0 - self.smooth) * a; a = self._a_s
        return super()._apply(a)

    def _init_dr(self, motor_class='mix', dr_motor=True):
        self.motor_class = motor_class; self.dr_motor = dr_motor
        self.motor_id = np.zeros(self.N, int); self.stall_nm = np.zeros(self.N); self.noload_ws = np.zeros(self.N)

    def _pick_class(self, idx):
        mc = self.motor_class
        if mc == 'mix': return [MOTOR_CLASSES[k] for k in self.rng.choice(3, len(idx), p=MOTOR_P)]
        if isinstance(mc, str): return [mc] * len(idx)
        return [mc[i % len(mc)] for i in idx]

    def _reset(self, m):
        if getattr(self, '_a_s', None) is not None: self._a_s[m] = 0.0
        if getattr(self, 'dr_motor', False):
            s = self.sim; idx = np.flatnonzero(m); ymot = s.ymot
            for i, cls in zip(idx, self._pick_class(idx)):
                v, rotor = motor_spec(self.rng, cls, ymot, self.m555)
                Nr, R, kt, i0, eta, vn = MP.motor_constants(v)
                if self.driver_mode == 'mix': drv = 'l298n' if self.rng.random() < 0.15 else 'vnh5019'
                else: drv = self.driver_mode
                drop, rd, il = DRIVERS[drv]
                s.Ko[i] = kt * Nr; s.Rt[i] = R + rd; s.Rdrv[i] = rd; s.eta[i] = eta; s.I0[i] = i0
                s.drop[i] = drop; s.ilim[i] = il; s.Jw[i] = s.Jw_wheel + rotor * Nr ** 2
                self.motor_id[i] = MOTOR_CLASSES.index(cls) if cls in MOTOR_CLASSES else -1
                self.stall_nm[i] = kt * Nr * eta * (min(12.0 / (R + rd), il) - i0)
                self.noload_ws[i] = float(v['no_load_rpm']) * 2 * math.pi / 60
        super()._reset(m)
        if getattr(self, 'dr_motor', False) and self.randomize:
            s = self.sim; n = int(m.sum())
            s.eta_scale[m, 0] = self.rng.uniform(0.8, 1.4, n)
            soft = self.rng.random(n) < 0.35
            s.c_rr[m, 0] = np.where(soft, self.rng.uniform(0.03, 0.08, n), self.rng.uniform(0.0, 0.03, n))


class DRPatch(Terrain):
    """Flat ground, per-env base grip, and one per-env low-grip patch x in [0, x1], |y| <= 3."""
    def __init__(self):
        self.base = Flat()
    def bind(self, n):
        self.n = n; self.base.bind(n)
        if getattr(self, 'mu_in', None) is None or len(self.mu_in) != n:
            gp = MP.grip_presets(); wg, a = gp['wet_grass'], gp['asphalt']
            self.mu_in = np.full((n, 1), wg['mu']); self.cl_in = np.full((n, 1), wg['c_long'])
            self.ct_in = np.full((n, 1), wg['c_lat']); self.mu_out = np.full((n, 1), a['mu'])
            self.cl_out = np.full((n, 1), a['c_long']); self.ct_out = np.full((n, 1), a['c_lat'])
            self.x1 = np.full((n, 1), 2.5)
        return self
    def query(self, ei, px, py):
        return self.base.query(ei, px, py)
    def surface(self, ei, px, py):
        i = ei[:, 0]; inside = (px >= 0.0) & (px <= self.x1[i]) & (np.abs(py) <= 3.0)
        return (np.where(inside, self.mu_in[i], self.mu_out[i]), np.where(inside, self.cl_in[i], self.cl_out[i]),
                np.where(inside, self.ct_in[i], self.ct_out[i]))


class SlopeClimbDR(MotorDR, E.SlopeClimbEnv):
    def __init__(self, n_envs=1, motor_class='mix', dr_motor=True, **kw):
        super().__init__(n_envs, **kw); self._init_dr(motor_class, dr_motor); self.prev_u = np.zeros(n_envs)

    def _up(self):
        # shaping potential: x progress from the start to the success line (2.5 m up the board), clipped
        return np.clip(self.sim.pos[:, 0], 0.0, 1.0 + 2.5 * np.cos(self.angle))

    def _task_reset(self, m):
        super()._task_reset(m); self.prev_u[m] = self._up()[m]

    def _task_reward(self):
        # + 2 per m of x progress (potential-based): the base reward is 0 on the 1 m flat approach (only energy /
        # slip penalties), so a random policy never reached the board in the first 3M steps (return below zero action)
        rew, succ, fail = super()._task_reward()
        u = self._up(); rew = rew + 2.0 * (u - self.prev_u); self.prev_u = u
        return rew, succ, fail


class SlipRecoveryDR(MotorDR, E.SlipRecoveryEnv):
    PATCH = ('wet_grass', 'wet_grass', 'sand', 'grass')
    BASE = ('asphalt', 'packed_dirt', 'grass', 'gravel', 'wet_concrete', 'granite')
    hard = True

    def __init__(self, n_envs=1, motor_class='mix', dr_motor=True, **kw):
        super().__init__(n_envs, **kw); self._init_dr(motor_class, dr_motor)

    def _make_terrain(self):
        return DRPatch()

    def _task_reset(self, m):
        if self.randomize:
            t = self.sim.terrain; gp = self.sim.presets
            for i in np.flatnonzero(m):
                p = gp[self.PATCH[self.rng.integers(len(self.PATCH))]]; b = gp[self.BASE[self.rng.integers(len(self.BASE))]]
                t.mu_in[i] = p['mu'] * self.rng.uniform(0.7, 1.3); t.cl_in[i] = p['c_long']; t.ct_in[i] = p['c_lat']
                t.mu_out[i] = b['mu'] * self.rng.uniform(0.8, 1.2); t.cl_out[i] = b['c_long']; t.ct_out[i] = b['c_lat']
                t.x1[i] = self.rng.uniform(1.5, 3.0)
        super()._task_reset(m)
        if self.randomize and self.hard:
            # wider disturbance than the base env (its heuristic already reaches ~94 %): start speed 0.15-0.5 m/s,
            # lateral +-0.4 m/s, yaw rate +-2.5 rad/s, heading +-1.0 rad, lateral offset +-0.4 m
            n = int(m.sum()); s = self.sim
            s.V[m, 0] = self.rng.uniform(0.15, 0.5, n); s.V[m, 1] = self.rng.uniform(-0.4, 0.4, n)
            s.V[m, 2] = self.rng.uniform(-2.5, 2.5, n); s.yaw[m] = self.rng.uniform(-1.0, 1.0, n)
            s.pos[m, 1] = self.rng.uniform(-0.4, 0.4, n)
            s.v_ramp[m, 0] = s.V[m, 0]; s.w[m] = (s.V[m, 0] / s.r)[:, None]
            s._geometry(); s._attitude(iterations=2, mask=m)



    def _task_reward(self):
        # -5 on leaving the corridor (|y| > 2 m): the base env ends the episode there without a penalty, which once the
        # progress reward is used up (x >= 4 m) is cheaper than the remaining lateral / heading penalties
        rew, succ, fail = super()._task_reward()
        return rew - 5.0 * fail, succ, fail


class SlopeClimbGM(SlopeClimbDR):
    """SlopeClimbDR with the m555 class re-centred on the GM37-555PM 250 rpm sheet (motor_spec m555='gm37')."""
    m555 = 'gm37'


class SlopeClimbGMSmooth(SlopeClimbGM):
    """SlopeClimbGM with opt-in action smoothing (train_seeds.py --action-smoothing sets the value, default 0.7)."""
    smooth = 0.7


TASKS = {'slope': SlopeClimbDR, 'slip': SlipRecoveryDR}     # 'slope_gm' is registered by train_seeds.py
