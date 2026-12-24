#!/usr/bin/env python3
"""Multi-task RL env on the realistic MuJoCo masqiller (masq_mj: every URDF joint, CAD visuals), 24 Dec 2026.

One generalist policy, eight tasks (task one-hot + goal + terrain height scan in the observation; why one policy:
~10 cores overnight split over 7 separate trainers would give each ~1.4 cores, a few M steps; one trainer gets all the
throughput and the tasks share the skills: posture by the lifts, width, swerve driving):

  stuck    one corner wheel in a 30-60 mm pothole (vertical walls) or a soft pocket; get all wheels back on the deck
           (aligned with ~/swerve_metrics/research/stuck_wheel and stuck_escape.py)
  ditch    cross a transverse trench (eval: 80-250 mm wide, 30-80 mm deep; training curriculum from 40 mm / 15 mm
           up to 250 mm / 80 mm), vertical walls, without getting
           stuck: lift a corner over it, walk with lifts / width, shift load (goal 0.45 m past the far edge)
  slope    climb 2.5 m up a uniform 3-25 deg grade (the 555 makes steep grades possible), lifts free for posture
  side     traverse 2.5 m along a 5-30 deg side slope (lift lean + width), tip-margin reward
  steps    a 20-60 mm kerb across the lane, or 3-5 rocks (boxes 20-60 mm) in the wheel tracks; reach 2 m
  narrow   a 1.2 m corridor 0.70 -> 0.49 m wide (robot 0.71 m wide at width 0, 0.47 m at -120 mm): narrow and pass
  slip     start with a lateral / yaw disturbance on a low-grip patch (mu 0.12-0.4), optional grass drag (rolling
           resistance up to 0.12); reach the line end x = 3.5 m on y = 0, heading 0
  omni     reverse / sideways: goal 1-2.5 m behind or beside, keep the heading (swerve: no turn-around); stop on it

Inclines (slope, side) are tilted gravity (masq_mj.set_gravity): an infinite uniform grade, no board edges; attitude
is read against gravity like an IMU. Every other terrain is axis-aligned boxes (masq_mj.terrain_boxes), so the
height scan (7 x 5 points from -0.3..0.6 m ahead, +-0.35 m sideways, body-yaw frame) is computed exactly in numpy.

Curriculum: per task a level d in [0, 1] (set by the trainer from recent success: > 0.7 -> +0.1, < 0.25 -> -0.05);
the hardness parameter is drawn U(0, max(d, 0.15)) of its easy..hard range. Eval uses d = 1 (the full range).
Domain randomisation: motor 70 % the real GM37-555PM 1:19 (gm37_555pm_12v_250rpm_enc datasheet constants; rpm x0.92-1.08,
gear efficiency 0.45-0.60 ~ stall torque +-15 %, current limit 5.5-8.5 A, torque cap 1.5 N m, VNH5019), 15 % m330,
15 % m107enc (rl_envs.motor_spec; driver VNH5019 85 % / L298N 15 %, gear eff x0.8-1.2);
gearbox eta x0.8-1.2; robot mass x0.9-1.1 plus payload 0-2 kg; grip preset x0.8-1.2; SoC 0.55-1; action latency
0-2 steps (0-100 ms); observation noise 0.01 (+ 2 cm on the height scan).

Action (14, 20 Hz): 4 steer x pi/2 | 4 wheel speeds x 10 rad/s | 4 lifts -> 0..80 mm | 2 widths -> -120..+108 mm.
Observation (87): proprio 33 [roll, pitch, gyro 3, body vx vy wz, steer 4, wheel w/15 4, I/I_stall 4, lift/0.08 4,
susp/0.02 4, width/0.108 2, battery/12.6, time frac, tip margin], task one-hot 8, goal 5 [dx, dy (body, /2), dist/2,
sin, cos heading error], stuck 5 [corner one-hot 4, h_rel/0.05], height scan 35, level d.
Reward: goal tasks: 2 x progress towards the goal (potential), stuck: potential on the stuck wheel (height out of the
hole + 3 x distance past the edge); +10 success, -10 tip (> 35 deg) / fall; -0.05 x motor overload (I > 0.6 I_stall),
-0.02 per lift over 360 N, -0.005 per step; side: -0.1 x max(0, 0.35 - tip margin); slip: -0.02 |y|;
omni: -0.02 |heading error|.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'rl'))
import masq_mj as M                                          # noqa: E402
import rl_envs                                               # noqa: E402

MP = M.MP
TASKS = ('stuck', 'ditch', 'slope', 'side', 'steps', 'narrow', 'slip', 'omni')
TASK_P = (0.22, 0.18, 0.11, 0.10, 0.11, 0.09, 0.09, 0.10)
TASK_LABEL = {'stuck': 'stuck wheel (30-60 mm hole)', 'ditch': 'ditch crossing 80-250 mm', 'slope': 'slope climb 3-25 deg', 'side': 'side slope 5-30 deg',
              'steps': 'steps / rocks 20-60 mm', 'narrow': 'narrow passage', 'slip': 'slip / soft / grass drag',
              'omni': 'reverse / sideways'}
MAX_T = {'stuck': 45.0, 'ditch': 40.0, 'slope': 35.0, 'side': 30.0, 'steps': 30.0, 'narrow': 35.0, 'slip': 25.0, 'omni': 25.0}
MOTOR_CLASSES = ('m555', 'm330', 'm107enc')
MOTOR_P = (0.70, 0.15, 0.15)
SURF = ('asphalt', 'packed_dirt', 'grass', 'gravel', 'wet_concrete', 'granite')
SX = np.array([1.0, 1.0, -1.0, -1.0]); SY = np.array([1.0, -1.0, 1.0, -1.0])
DIAG = np.array([3, 2, 1, 0]); ADJ = np.array([[1, 2], [0, 3], [0, 3], [1, 2]])
NBOX = 14
GX, GY = np.meshgrid(np.array([-0.3, -0.15, 0.0, 0.15, 0.3, 0.45, 0.6]), np.array([-0.35, -0.2, 0.0, 0.2, 0.35]))
SCAN = np.stack([GX.ravel(), GY.ravel()], 1)                 # (35, 2) body-yaw frame
OBS_DIM = 33 + 8 + 5 + 5 + 35 + 1; ACT_DIM = 14
COL = dict(floor='0.62 0.63 0.6 1', deck='0.6 0.6 0.58 1', hole='0.33 0.24 0.16 1', soft='0.85 0.75 0.5 1',
           kerb='0.55 0.5 0.45 1', rock='0.5 0.47 0.42 1', wall='0.75 0.45 0.3 1', patch='0.3 0.55 0.28 1')


def m555_spec(rng, ymot, randomize=True):
    """TT GM37-555PM 1:19 (gm37_555pm_12v_250rpm_enc, manufacturer datasheet: 250 rpm, I0 0.25 A, stall 19.3 kg.cm /
    8.5 A, model gear efficiency 0.516). DR around these REAL constants: rpm x0.92-1.08, gear efficiency 0.45-0.60
    (= stall torque about +-15 %), current limit 5.5-8.5 A (robot firmware ~6.5 A). Torque is also capped at 1.5 N m
    (gearbox momentary limit / URDF effort) by masq_mj. -> (variant dict, rotor inertia, current limit A)"""
    v = dict(ymot['variants']['gm37_555pm_12v_250rpm_enc'])
    if not randomize:
        return v, float(v.get('rotor_inertia', 4e-6)), 6.5
    v['no_load_rpm'] = float(v['no_load_rpm']) * rng.uniform(0.92, 1.08)
    v['efficiency_override'] = rng.uniform(0.45, 0.60)
    return v, float(v.get('rotor_inertia', 4e-6)), rng.uniform(5.5, 8.5)


class MultiTaskEnv:
    def __init__(self, n_envs=1, seed=0, randomize=True, tasks=None, task_p=None, motor_class='mix', levels=None,
                 auto_reset=True, visual=False, control_dt=0.05, fixed=None, nsub=2):
        self.N = N = n_envs; self.rng = np.random.default_rng(seed); self.randomize = randomize
        self.tasks = list(tasks or TASKS); p = np.array(task_p or [TASK_P[TASKS.index(t)] for t in self.tasks], float)
        self.task_p = p / p.sum(); self.motor_class = motor_class; self.auto_reset = auto_reset
        self.levels = dict(levels or {t: 0.0 for t in TASKS}); self.fixed = fixed      # fixed: per-env task list (eval)
        # physics 5 ms (2 substeps per 10 ms control tick): same results as 2 ms on the validation cases
        # (wheel loads, top speed, 25 deg hold, 20 deg climb, twisted stance), ~2x faster
        self.sim = s = M.MasqMJ(N, terrain=M.terrain_boxes, surface='asphalt', visual=visual, seed=seed, nsub=nsub)
        self.ticks = int(round(control_dt / s.dt)); self.control_dt = self.ticks * s.dt
        self.gb = [s.gid('tb%d' % k) for k in range(NBOX)]
        self.boxes = np.zeros((N, NBOX, 5)); self.boxes[..., 4] = -9.0           # x0 x1 y0 y1 ztop (ztop -9 = unused)
        self.task = np.zeros(N, int); self.goal = np.zeros((N, 3)); self.hole = np.zeros((N, 4)); self.depth = np.zeros(N)
        self.ditch_w = np.zeros(N); self.corner = np.zeros(N, int); self.prev_phi = np.zeros(N); self.ok_steps = np.zeros(N, int)
        self.motor_id = np.zeros(N, int); self.delay = np.zeros(N, int); self.abuf = np.zeros((3, N, ACT_DIM))
        self.ep_ret = np.zeros(N); self.ep_len = np.zeros(N, int); self.max_t = np.zeros(N); self.hard = np.zeros(N)
        self.obs_noise = 0.01 if randomize else 0.0; self.ymot = s.ymot; self.start = np.zeros((N, 3))
        self.mass0 = s.base_mass0; self.ep_count = 0

    # ------------------------------------------------------------------------------------------------ terrain helpers
    def _box(self, i, k, x0, x1, y0, y1, ztop, zbot=None, col='deck', mu=None):
        m = self.sim.models[i]; zb = ztop - 0.2 if zbot is None else zbot
        M.set_box(m, self.gb[k], [(x0 + x1) / 2, (y0 + y1) / 2, (ztop + zb) / 2], [(x1 - x0) / 2, (y1 - y0) / 2, (ztop - zb) / 2])
        m.geom_quat[self.gb[k]] = (1, 0, 0, 0)
        m.geom_rgba[self.gb[k]] = [float(v) for v in COL[col].split()]
        if mu is not None: m.geom_friction[self.gb[k], 0] = mu
        self.boxes[i, k] = (x0, x1, y0, y1, ztop)

    def _clear(self, i):
        m = self.sim.models[i]
        for k in range(NBOX):
            M.set_box(m, self.gb[k], [k * 0.1, 50.0, -3.0], [0.01, 0.01, 0.01])
        self.boxes[i, :, 4] = -9.0

    def heights(self, px, py):
        """terrain top height at world points px, py (N, P) from the per-env box list (unused boxes ignored)."""
        b = self.boxes
        ins = (px[:, :, None] >= b[:, None, :, 0]) & (px[:, :, None] <= b[:, None, :, 1]) & \
              (py[:, :, None] >= b[:, None, :, 2]) & (py[:, :, None] <= b[:, None, :, 3])
        h = np.where(ins, b[:, None, :, 4], -0.5).max(2)
        return h

    # ------------------------------------------------------------------------------------------------ reset
    def reset(self, seed=None):
        if seed is not None: self.rng = np.random.default_rng(seed)
        self._reset(np.ones(self.N, bool)); return self._obs()

    def _reset(self, m):
        s = self.sim; rng = self.rng; N = self.N
        X = np.zeros(N); Y = np.zeros(N); YAW = np.zeros(N); L = np.full((N, 4), 0.04); Wd = np.zeros((N, 2)); SOC = np.ones(N)
        vel = np.zeros((N, 3)); setvel = np.zeros(N, bool)
        for i in np.flatnonzero(m):
            self.ep_count += 1
            ti = (TASKS.index(self.fixed[i % len(self.fixed)]) if self.fixed is not None
                  else TASKS.index(self.tasks[rng.choice(len(self.tasks), p=self.task_p)]))
            self.task[i] = ti; task = TASKS[ti]
            d = 1.0 if self.fixed is not None else self.levels.get(task, 0.0)
            hard = rng.uniform(0.0, max(d, 0.15))
            if self.fixed is not None and task == 'ditch':    # eval: ditch widths evenly spread over 80-250 mm
                hard = (i + 0.5) / N
            self.hard[i] = hard
            self.max_t[i] = MAX_T[task]
            self._dr(i)
            mu = s.presets[SURF[rng.integers(len(SURF))]]['mu'] * rng.uniform(0.8, 1.2) if self.randomize else 0.8
            self._clear(i); M.set_gravity(s, i, 0.0, 0.0); s.set_mu(i, mu)
            lift = rng.uniform(0.02, 0.06) if self.randomize else 0.04; wd = rng.uniform(-0.05, 0.05) if self.randomize else 0.0
            yaw = rng.uniform(-0.2, 0.2) if self.randomize else 0.0; x = y = 0.0
            self.goal[i] = (2.5, 0.0, 0.0); self.corner[i] = -1; self.depth[i] = 0.0
            getattr(self, '_setup_' + task)(i, hard, mu)
            if task == 'stuck':
                x, y, yaw, wd = self._place_stuck(i, yaw, wd)
            elif task == 'slip':
                vx, vy, wz = rng.uniform(0.15, 0.5), rng.uniform(-0.4, 0.4), rng.uniform(-2.0, 2.0)
                yaw = rng.uniform(-1.0, 1.0); y = rng.uniform(-0.4, 0.4)
                c, sn = math.cos(yaw), math.sin(yaw); vel[i] = (c * vx - sn * vy, sn * vx + c * vy, wz); setvel[i] = True
            elif task == 'omni':
                yaw = rng.uniform(-math.pi, math.pi)
                ang = yaw + rng.choice([math.pi, math.pi / 2, -math.pi / 2, 3 * math.pi / 4, -3 * math.pi / 4]) + rng.uniform(-0.3, 0.3)
                dist = 1.0 + 1.5 * hard
                self.goal[i] = (dist * math.cos(ang), dist * math.sin(ang), yaw)
            elif task == 'narrow':
                wd = rng.uniform(-0.02, 0.06)
            X[i], Y[i], YAW[i], L[i], Wd[i] = x, y, yaw, lift, wd
            SOC[i] = rng.uniform(0.55, 1.0) if self.randomize else 0.9
            self.delay[i] = rng.integers(0, 3) if self.randomize else 0
        s.reset(mask=m, x=X, y=Y, yaw=YAW, lift=L, width=Wd, soc=SOC, settle=1.0,
                vel=np.where(setvel[:, None], vel, 0.0) if setvel[m].any() else None)
        if setvel[m].any():
            for i in np.flatnonzero(m & setvel):
                c, sn = math.cos(s.yaw[i]), math.sin(s.yaw[i]); s.drv.v_ramp[i] = (c * vel[i, 0] + sn * vel[i, 1], -sn * vel[i, 0] + c * vel[i, 1], vel[i, 2])
        self.start[m] = np.stack([s.pos[:, 0], s.pos[:, 1], s.yaw], 1)[m]
        self.abuf[:, m] = 0.0; self.ok_steps[m] = 0; self.ep_ret[m] = 0; self.ep_len[m] = 0
        s.drv.mod_steer[m] = s.delta[m]; s.drv.mod_speed[m] = 0.0; s.drv.cmd_mode = 'module'
        self.prev_phi[m] = self._phi()[0][m]

    def _dr(self, i):
        s = self.sim; rng = self.rng; mc = self.motor_class
        cls = (MOTOR_CLASSES[rng.choice(3, p=MOTOR_P)] if mc == 'mix' else mc if isinstance(mc, str) else mc[i % len(mc)])
        if cls == 'm555':      # the robot's motor: VNH5019 only (L298N's 2 A would be far below this motor's 8.5 A stall)
            v, rotor, il555 = m555_spec(rng, self.ymot, self.randomize)
            drop, rd, il = rl_envs.DRIVERS['vnh5019']; il = min(il, il555); s.eta_scale[i] = 1.0   # eta already drawn
        else:                  # comparison motors (330 rpm JGB37-520, 107 rpm): rl_envs ranges, VNH 85 % / L298N 15 %
            v, rotor = rl_envs.motor_spec(rng, cls, self.ymot)
            drv = 'l298n' if (self.randomize and rng.random() < 0.15) else 'vnh5019'
            drop, rd, il = rl_envs.DRIVERS[drv]
            s.eta_scale[i] = rng.uniform(0.8, 1.2) if self.randomize else 1.0
        Nr, R, kt, i0, eta, vn = MP.motor_constants(v)
        s.set_motor_raw(i, kt * Nr, R + rd, eta, i0, drop, il, rotor * Nr ** 2)
        self.motor_id[i] = MOTOR_CLASSES.index(cls)
        s.c_rr[i] = rng.uniform(0.0, 0.03) if self.randomize else 0.0
        if self.randomize:   # robot mass x0.9-1.1 (chassis body carries the change) + payload 0-2 kg
            extra = (rng.uniform(0.9, 1.1) - 1.0) * sum(s.m0.body_mass) + rng.uniform(0.0, 2.0)
            s.set_payload(i, max(extra, -0.5 * self.mass0))
        else:
            s.set_payload(i, 0.0)

    # ------------------------------------------------------------------------------------------------ task layouts
    def _floor(self, i, x0=-4.0, x1=6.0, y0=-4.0, y1=4.0, k=0):
        self._box(i, k, x0, x1, y0, y1, 0.0, col='floor')

    def _setup_stuck(self, i, hard, mu):
        rng = self.rng; soft = self.randomize and rng.random() < 0.2
        if soft:
            depth = 0.015 + 0.01 * rng.random(); mu_f = rng.uniform(0.25, 0.45); self.sim.c_rr[i] = rng.uniform(0.05, 0.10)
        else:
            depth = 0.03 + 0.03 * hard; mu_f = mu
        Lh, Wh = rng.uniform(0.16, 0.26), rng.uniform(0.14, 0.20)
        x0, x1, y0, y1 = -Lh / 2, Lh / 2, -Wh / 2, Wh / 2
        X0, X1, Y0, Y1 = -3.0, 4.0, -3.0, 3.0
        self._box(i, 0, X0, x0, Y0, Y1, 0.0); self._box(i, 1, x1, X1, Y0, Y1, 0.0)
        self._box(i, 2, x0, x1, Y0, y0, 0.0); self._box(i, 3, x0, x1, y1, Y1, 0.0)
        self._box(i, 4, x0, x1, y0, y1, -depth, col='soft' if soft else 'hole', mu=mu_f)
        self.hole[i] = (x0, x1, y0, y1); self.depth[i] = depth

    def _place_stuck(self, i, yaw, wd):
        s = self.sim; rng = self.rng; x0, x1, y0, y1 = self.hole[i]; Lh, Wh = x1 - x0, y1 - y0
        c = rng.integers(4); self.corner[i] = c
        px = rng.uniform(-1, 1) * max(Lh / 2 - s.r - 0.005, 0.0); py = rng.uniform(-1, 1) * max(Wh / 2 - 0.02, 0.0)
        bx, by = SX[c] * s.Lh, SY[c] * (s.Th0 + wd); cy_, sy_ = math.cos(yaw), math.sin(yaw)
        return px - (cy_ * bx - sy_ * by), py - (sy_ * bx + cy_ * by), yaw, wd

    def _setup_ditch(self, i, hard, mu):
        rng = self.rng
        if self.fixed is not None:      # evaluation: the user's spec, 80-250 mm wide, 30-80 mm deep
            w = 0.08 + 0.17 * hard; depth = rng.uniform(0.03, 0.08)
        else:                           # training curriculum: starts narrower than the wheel (81 mm) and shallow
            w = 0.04 + 0.21 * hard; depth = rng.uniform(0.015, 0.025 + 0.055 * hard)
        x0 = rng.uniform(0.4, 0.6)
        self._floor(i, x1=x0); self._box(i, 1, x0, x0 + w, -4.0, 4.0, -depth, col='hole'); self._box(i, 2, x0 + w, 6.0, -4.0, 4.0, 0.0, col='floor')
        self.ditch_w[i] = w; self.depth[i] = depth; self.goal[i] = (x0 + w + 0.45, 0.0, 0.0)

    def _setup_slope(self, i, hard, mu):
        self._floor(i); deg = 3.0 + 22.0 * hard
        M.set_gravity(self.sim, i, 0.0, math.radians(deg)); self.goal[i] = (2.5, 0.0, 0.0)

    def _setup_side(self, i, hard, mu):
        self._floor(i); deg = (5.0 + 25.0 * hard) * self.rng.choice([-1.0, 1.0])
        M.set_gravity(self.sim, i, math.radians(deg), 0.0); self.goal[i] = (2.5, 0.0, 0.0)

    def _setup_steps(self, i, hard, mu):
        rng = self.rng; h = 0.02 + 0.04 * hard
        if rng.random() < 0.5:                                    # kerb up (and the far side stays high)
            xk = rng.uniform(0.45, 0.7); self._floor(i, x1=xk); self._box(i, 1, xk, 6.0, -4.0, 4.0, h, col='kerb')
        else:                                                     # rocks in the wheel tracks
            self._floor(i)
            for k in range(1, 1 + rng.integers(3, 6)):
                cx = rng.uniform(0.35, 1.6); cy = rng.choice([-1, 1]) * rng.uniform(0.15, 0.32); a = rng.uniform(0.03, 0.06)
                b_ = rng.uniform(0.03, 0.06); hh = rng.uniform(0.02, h)
                self._box(i, k, cx - a, cx + a, cy - b_, cy + b_, hh, zbot=-0.05, col='rock')
        self.goal[i] = (2.0, 0.0, 0.0)

    def _setup_narrow(self, i, hard, mu):
        self._floor(i); gap = 0.72 - 0.23 * hard; x0 = self.rng.uniform(0.7, 0.9)
        self._box(i, 1, x0, x0 + 1.2, gap / 2, gap / 2 + 0.05, 0.25, zbot=-0.05, col='wall')
        self._box(i, 2, x0, x0 + 1.2, -gap / 2 - 0.05, -gap / 2, 0.25, zbot=-0.05, col='wall')
        self.goal[i] = (x0 + 1.7, 0.0, 0.0)

    def _setup_slip(self, i, hard, mu):
        rng = self.rng; self._floor(i)
        mu_p = 0.4 - 0.28 * hard * rng.uniform(0.5, 1.0)
        self._box(i, 1, -0.3, 3.0, -2.0, 2.0, 0.0005, col='patch', mu=mu_p)
        if rng.random() < 0.5: self.sim.c_rr[i] = rng.uniform(0.03, 0.03 + 0.09 * hard)
        self.goal[i] = (3.5, 0.0, 0.0)

    def _setup_omni(self, i, hard, mu):
        self._floor(i)

    # ------------------------------------------------------------------------------------------------ progress
    def _phi(self):
        """-> potential (N,), success condition (N,), other wheels in the hole (N,)"""
        s = self.sim; N = self.N; ar = np.arange(N)
        dx = self.goal[:, 0] - s.pos[:, 0]; dy = self.goal[:, 1] - s.pos[:, 1]; dist = np.hypot(dx, dy)
        herr = np.arctan2(np.sin(s.yaw - self.goal[:, 2]), np.cos(s.yaw - self.goal[:, 2]))
        phi = -2.0 * dist
        tk = np.array(TASKS)[self.task]
        succ = dist < 0.2
        succ = np.where(tk == 'omni', (dist < 0.12) & (np.abs(herr) < 0.15) & (np.hypot(s.V[:, 0], s.V[:, 1]) < 0.1), succ)
        succ = np.where(tk == 'slip', (dist < 0.25) & (np.abs(herr) < 0.2), succ)
        succ = np.where(np.isin(tk, ['slope', 'side', 'steps', 'narrow', 'ditch']), s.pos[:, 0] >= self.goal[:, 0] - 0.1, succ)
        others = np.zeros(N)
        st = tk == 'stuck'
        if st.any():
            x0, x1, y0, y1 = (self.hole[:, k:k + 1] for k in range(4))
            px, py, pz = s.xw[..., 0], s.xw[..., 1], s.xw[..., 2]
            ddx = np.maximum(np.maximum(x0 - px, px - x1), 0.0); ddy = np.maximum(np.maximum(y0 - py, py - y1), 0.0)
            inside = (ddx == 0) & (ddy == 0)
            din = np.minimum(np.minimum(px - x0, x1 - px), np.minimum(py - y0, y1 - py))
            dout = np.where(inside, -din, np.hypot(ddx, ddy)); c = np.maximum(self.corner, 0)
            bot = pz - s.r; dep = np.maximum(self.depth, 1e-3)
            hfrac = np.clip((bot[ar, c] + dep) / dep, 0.0, 1.0)
            phis = 1.0 * hfrac + 3.0 * np.clip(dout[ar, c], -0.08, 0.05) / 0.05
            on_deck = (dout > 0.005) & (bot > -0.015) & (s.Fz > 2.0)
            level = (np.abs(s.roll) < math.radians(6)) & (np.abs(s.pitch) < math.radians(6))
            esc = on_deck.all(1) & level & (dout[ar, c] >= 0.02)
            oth = inside & (bot < -0.01); oth[ar, c] = False
            phi = np.where(st, phis, phi); succ = np.where(st, esc, succ); others = np.where(st, oth.sum(1), 0)
        return phi, succ, others, herr

    def step(self, actions):
        s = self.sim; a = np.clip(np.asarray(actions, float), -1, 1)
        self.abuf = np.roll(self.abuf, 1, axis=0); self.abuf[0] = a
        a = self.abuf[self.delay, np.arange(self.N)]
        s.set_modules(a[:, 0:4] * (math.pi / 2), a[:, 4:8] * 10.0)
        s.set_lift(0.04 + 0.04 * a[:, 8:12]); s.set_width(0.006 + 0.114 * a[:, 12:14])
        s.step(self.ticks)
        phi, ok, others, herr = self._phi()
        rew = phi - self.prev_phi; self.prev_phi = phi
        tk = np.array(TASKS)[self.task]
        over = np.maximum(np.abs(s.i_motor) / np.maximum(s.istall, 1e-3) - 0.6, 0.0).mean(1)
        lift_f = np.abs(s.actf[:, s.a_lift])
        rew = rew - 0.05 * over - 0.02 * (lift_f > 360).sum(1) - 0.02 * others - 0.005
        rew = rew - np.where(tk == 'side', 0.1 * np.maximum(0.35 - s.margin_tip, 0.0), 0.0)
        rew = rew - np.where(tk == 'slip', 0.02 * np.abs(s.pos[:, 1] - self.goal[:, 1]), 0.0)
        rew = rew - np.where(tk == 'omni', 0.02 * np.abs(herr), 0.0)
        hold = 0.5
        self.ok_steps = np.where(ok, self.ok_steps + 1, 0)
        succ = self.ok_steps >= np.where(tk == 'stuck', int(round(hold / self.control_dt)), 1)
        tip = (s.upg < math.cos(math.radians(35))) | s.tipped | (s.zb < -0.15) | ~np.isfinite(s.qpos).all(1) | \
              (np.abs(s.pos[:, 0]) > 3.8) | (np.abs(s.pos[:, 1]) > 3.8)
        timeout = s.t >= self.max_t - 1e-9
        rew = rew + 10.0 * succ - 10.0 * tip
        done = succ | tip | timeout
        self.ep_ret += rew; self.ep_len += 1
        obs = self._obs()
        info = dict(success=succ.copy(), tipped=tip.copy(), timeout=timeout & ~succ & ~tip, episode_return=self.ep_ret.copy(),
                    episode_length=self.ep_len.copy(), motor_id=self.motor_id.copy(), task=self.task.copy(), hard=self.hard.copy(),
                    ditch_w=self.ditch_w.copy())
        if self.auto_reset and done.any():
            info['final_obs'] = obs.copy(); self._reset(done); obs = self._obs()
        return obs, rew.astype(np.float32), done, info

    def _obs(self):
        s = self.sim; N = self.N; ar = np.arange(N)
        prop = np.concatenate([s.roll[:, None], s.pitch[:, None], s.sens[:, 4:7], s.V, s.delta, s.w / 15.0,
                               s.i_motor / np.maximum(s.istall, 1e-3), s.lift / 0.08, s.susp / 0.02, s.width / 0.108,
                               s.vbat / 12.6, (s.t / self.max_t)[:, None], np.clip(s.margin_tip, -1, 1)[:, None]], 1)
        oh = np.zeros((N, len(TASKS))); oh[ar, self.task] = 1.0
        cy, sy = np.cos(s.yaw), np.sin(s.yaw)
        dx = self.goal[:, 0] - s.pos[:, 0]; dy = self.goal[:, 1] - s.pos[:, 1]
        bx, by = cy * dx + sy * dy, -sy * dx + cy * dy; dist = np.hypot(dx, dy)
        herr = np.arctan2(np.sin(s.yaw - self.goal[:, 2]), np.cos(s.yaw - self.goal[:, 2]))
        isst = self.task == 0
        goal = np.stack([bx / 2, by / 2, np.minimum(dist, 4.0) / 2, np.sin(herr), np.cos(herr)], 1) * (~isst)[:, None]
        st = np.zeros((N, 5)); c = np.maximum(self.corner, 0)
        legz = s.susp - s.lift
        hrel = legz[ar, c] - (legz[ar, ADJ[c, 0]] + legz[ar, ADJ[c, 1]] - legz[ar, DIAG[c]])
        st[ar, c] = 1.0; st[:, 4] = hrel / 0.05; st *= isst[:, None]
        px = s.pos[:, 0:1] + cy[:, None] * SCAN[None, :, 0] - sy[:, None] * SCAN[None, :, 1]
        py = s.pos[:, 1:2] + sy[:, None] * SCAN[None, :, 0] + cy[:, None] * SCAN[None, :, 1]
        h = self.heights(px, py)
        href = np.median(self.heights(s.xw[..., 0], s.xw[..., 1]), axis=1, keepdims=True)
        scan = np.clip(h - href, -0.15, 0.3) / 0.1
        if self.obs_noise: scan = scan + self.rng.normal(0, 0.2, scan.shape)
        lv = np.array([self.levels.get(TASKS[t], 0.0) for t in self.task])[:, None]
        o = np.concatenate([prop, oh, goal, st, scan, lv], 1)
        if self.obs_noise: o[:, :50] += self.rng.normal(0, self.obs_noise, (N, 50))
        return o.astype(np.float32)


# ================================================================================================ baselines
def twist_to_modules(s, vx, vy, wz):
    cx = SX * s.Lh; cy = SY * (s.Th0 + s.width[:, [0, 1, 0, 1]])
    mx = vx[:, None] - wz[:, None] * cy; my = vy[:, None] + wz[:, None] * cx
    ang = np.arctan2(my, mx); spd = np.hypot(mx, my) / s.r
    flip = np.abs(ang) > math.pi / 2
    ang = np.where(flip, ang - np.sign(ang) * math.pi, ang); spd = np.where(flip, -spd, spd)
    return np.clip(ang / (math.pi / 2), -1, 1), np.clip(spd / 10.0, -1, 1)


class Baseline:
    """Scripted controller per task, in the policy's action space:
    stuck  stuck_escape.py EscapeCore (lean -> tripod -> pull -> place, the Gazebo agent's logic, vendored read-only)
    goal tasks: P controller to the goal (0.25 m/s, heading held), plus
      slope: rear lifts up / front down in proportion to the grade (level the body) | side: lean (downhill lifts up,
      uphill down), width out | steps: lifts 60 mm (clearance) and 0.12 m/s | narrow: width fully in |
      slip: line-following P controller (lateral + heading) | omni: P to the goal, heading held, stop at the goal |
      ditch: like steps (lifts 60 mm, 0.12 m/s straight across)."""
    def __init__(self, env):
        import stuck_escape_ref as SE
        self.SE = SE; self.env = env; self.cores = [None] * env.N; self.tl = np.zeros(env.N)

    def __call__(self, obs):
        e = self.env; s = e.sim; N = e.N; a = np.zeros((N, ACT_DIM)); tk = np.array(TASKS)[e.task]
        dx = e.goal[:, 0] - s.pos[:, 0]; dy = e.goal[:, 1] - s.pos[:, 1]; cy, sy = np.cos(s.yaw), np.sin(s.yaw)
        bx, by = cy * dx + sy * dy, -sy * dx + cy * dy; dist = np.maximum(np.hypot(bx, by), 1e-6)
        herr = np.arctan2(np.sin(s.yaw - e.goal[:, 2]), np.cos(s.yaw - e.goal[:, 2]))
        v = np.minimum(0.25, 0.8 * dist); v = np.where(np.isin(tk, ['steps', 'ditch']), np.minimum(v, 0.12), v)
        vx, vy = v * bx / dist, v * by / dist; wz = np.clip(-1.5 * herr, -0.6, 0.6)
        sl = tk == 'slip'
        vx = np.where(sl, 0.25, vx); vy = np.where(sl, np.clip(-1.5 * (s.pos[:, 1] - e.goal[:, 1]), -0.25, 0.25), vy)
        L = np.full((N, 4), 0.04); W = np.full((N, 2), 0.0)
        pitch, roll = s.pitch, s.roll
        L = np.where((tk == 'slope')[:, None], np.clip(0.04 + np.array([-1, -1, 1, 1]) * 0.14 * np.sin(pitch)[:, None] * -1, 0, 0.08), L)
        L = np.where((tk == 'side')[:, None], np.clip(0.04 + np.array([-1, 1, -1, 1]) * 0.24 * np.sin(roll)[:, None], 0, 0.08), L)
        W = np.where((tk == 'side')[:, None], 0.108, W)
        L = np.where(np.isin(tk, ['steps', 'ditch'])[:, None], 0.06, L); W = np.where((tk == 'narrow')[:, None], -0.12, W)
        st, sp = twist_to_modules(s, vx, vy, wz)
        a[:, 0:4] = st; a[:, 4:8] = sp
        stuck = np.flatnonzero(tk == 'stuck')
        if len(stuck):
            tw = np.zeros((len(stuck), 3)); Ls = np.zeros((len(stuck), 4))
            for j, i in enumerate(stuck):
                if self.cores[i] is None or s.t[i] < self.tl[i]:
                    self.cores[i] = self.SE.EscapeCore(int(e.corner[i]), approach=(1.0, 0.0), travel=None)
                self.tl[i] = s.t[i]
                js = {cn + '_lift_joint': float(s.lift[i, k]) for k, cn in enumerate(M.C)}
                js.update({cn + '_suspension_joint': float(s.susp[i, k]) for k, cn in enumerate(M.C)})
                js['width_left_joint'] = float(s.width[i, 0]); js['width_right_joint'] = float(s.width[i, 1])
                mot = dict(i_motor=[float(x) for x in s.i_motor[i]], limited=[bool(abs(x) >= 0.98 * s.ilim[i, 0]) for x in s.i_motor[i]])
                out = self.cores[i].step(float(s.t[i]), (float(s.pos[i, 0]), float(s.pos[i, 1])), float(s.yaw[i]),
                                         float(s.roll[i]), float(s.pitch[i]), js, mot)
                tw[j] = out['twist']; Ls[j] = out['lifts'] if out['lifts'] is not None else s.lift_t[i]
            sst, ssp = twist_to_modules(type('S', (), dict(Lh=s.Lh, Th0=s.Th0, r=s.r, width=s.width[stuck]))(), tw[:, 0], tw[:, 1], tw[:, 2])
            hold = (np.abs(tw).sum(1) < 1e-6)[:, None]
            a[stuck, 0:4] = np.where(hold, s.delta[stuck] / (math.pi / 2), sst); a[stuck, 4:8] = np.where(hold, 0.0, ssp)
            L[stuck] = Ls; W[stuck] = s.width_t[stuck]
        a[:, 8:12] = (L - 0.04) / 0.04; a[:, 12:14] = (W - 0.006) / 0.114
        return np.clip(a, -1, 1)


def evaluate(policy_fn, n_per_task=12, seed=777, tasks=TASKS, env=None, return_env=False):
    """fixed scenario set: n_per_task episodes per task at full difficulty range (d = 1), motors cycled 555-weighted
    (m555, m555, m330, m555, m555, m107enc ...). policy_fn(env, obs) -> actions. One episode per env slot."""
    n = n_per_task * len(tasks)
    fixed = [t for t in tasks for _ in range(n_per_task)]
    motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]
    if env is None:
        env = MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=fixed)
    obs = env.reset(seed=seed); alive = np.ones(n, bool); succ = np.zeros(n, bool); tip = np.zeros(n, bool); ret = np.zeros(n)
    dw = env.ditch_w.copy(); tk0 = env.task.copy(); mid0 = env.motor_id.copy()
    for _ in range(int(max(MAX_T.values()) / env.control_dt) + 2):
        a = policy_fn(env, obs); obs, r, d, info = env.step(a)
        ret += np.where(alive, r, 0.0); new = d & alive; succ[new] = info['success'][new]; tip[new] = info['tipped'][new]
        alive &= ~d
        if not alive.any(): break
    out = dict(success=float(succ.mean()), tipped=float(tip.mean()), ret=float(ret.mean()))
    ta = np.array(fixed)
    for t in tasks:
        mm = ta == t; out['succ_' + t] = float(succ[mm].mean()); out['ret_' + t] = float(ret[mm].mean())
    for k, cn in enumerate(MOTOR_CLASSES):
        mm = mid0 == k
        if mm.any(): out['succ_' + cn] = float(succ[mm].mean())
    dm = tk0 == TASKS.index('ditch')
    if dm.any():   # widest ditch crossed (any motor / with the 555), and success per width band
        ok = dm & succ; ok5 = ok & (mid0 == 0)
        out['ditch_max_w'] = float(dw[ok].max()) if ok.any() else 0.0
        out['ditch_max_w_m555'] = float(dw[ok5].max()) if ok5.any() else 0.0
        for lo, hi in ((0.08, 0.14), (0.14, 0.20), (0.20, 0.26)):
            mm = dm & (dw >= lo) & (dw < hi)
            out['ditch_%d_%dmm' % (lo * 1000, hi * 1000)] = float(succ[mm].mean()) if mm.any() else float('nan')
    return (out, env) if return_env else out


if __name__ == '__main__':
    import json, time
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 6
    t0 = time.time(); env = MultiTaskEnv(16, seed=1); o = env.reset(); print('obs', o.shape, 'reset 16 envs %.1fs' % (time.time() - t0))
    t0 = time.time()
    for _ in range(40): o, r, d, info = env.step(np.zeros((16, ACT_DIM)))
    el = time.time() - t0; print('40 steps x 16 envs %.2fs -> %.0f env-steps/s (1 process)' % (el, 640 / el), flush=True)
    t0 = time.time()
    res = dict(zero=evaluate(lambda e, o: np.zeros((e.N, ACT_DIM)), n))
    env2 = MultiTaskEnv(n * 7, seed=777, randomize=True, motor_class=(['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * 99)[:n * 7],
                        auto_reset=False, fixed=[t for t in TASKS for _ in range(n)])
    bl = Baseline(env2)
    res['baseline'] = evaluate(lambda e, o: bl(o), n, env=env2)
    res['eval_s'] = round(time.time() - t0, 1)
    print(json.dumps(res, indent=1))
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    json.dump(res, open(os.path.join(HERE, 'results', 'tasks_baselines.json'), 'w'), indent=1)
