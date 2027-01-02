#!/usr/bin/env python3
"""rl_skill_core: ROS-free part of rl_skill_runner (24 Dec 2026): numpy policy, observation builders, skill table.

Kept free of rclpy so the unit test (test_rl_obs.py) can feed the SAME code canned values and compare with the
fastsim env's _obs() for the same state. The contract the policies follow: ~/swerve_metrics/fastsim/POLICY_CONTRACT.md.

Families
  lite_twist  fastsim lite policies (rl_envs.py SlopeClimbDR / SlipRecoveryDR): obs 22 = base 18 + task 4,
              stacked [obs_t, obs_t-1, a_t-1(3)]; action 3 = body twist (vx 0.5, vy 0.5, wz 2.0) -> /cmd_vel at 20 Hz.
  mt_modules  MuJoCo multi-task policies (tasks_env.py), action 14 = 4 steer, 4 wheel, 4 lift, 2 width (needs the
              swerve driver to yield the modules; see the contract). Observation by contract version:
              v1 obs 87 (MTObs, 35-cell scan)  |  v2 obs 160 = tasks_env 'deployable-v1' (MTObsV2, 115-cell scan)

Privileged fastsim observations and their robot-side replacement (RobotState fields):
  V (horizontal body-yaw velocity)  odom twist (base frame, along the surface) tilted by IMU roll / pitch
  pos x / y                         dead reckoning of that horizontal velocity in the SKILL frame (origin and axis set
                                    when the skill starts: start pose, uphill / line heading)
  board angle                       request param > /reconfig/status features grade > IMU slope (latched max), clipped
                                    to the trained range
  height above the foot             clip(x - foot, 0) tan(angle) (the env's own formula, from the two above)
  tip margin                        masq_lite's quasi-static support-polygon formula from IMU attitude, lift / width
                                    joints, steering and the differentiated velocity (no terrain plane: the lift lean
                                    is taken from the lift joints, the spring lean is not observable -> ~0)
  mean |slip|                       |r w - u| / max(|u|, |r w|, 5 mm/s) per wheel with u from the velocity source; with
                                    plain wheel odometry it reads ~0 (slip-blind), /odometry/filtered is better
"""
import json
import math
import os

import numpy as np

G = 9.81
SX = np.array([1.0, 1.0, -1.0, -1.0])        # FL FR RL RR (swerve_driver.py order)
SY = np.array([1.0, -1.0, 1.0, -1.0])
SIDE = np.array([0, 1, 0, 1])
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')

# robot constants: masq_params.robot_params() of 24 Dec 2026 (URDF), the values masq_lite uses
GEOM = dict(Lh=0.1403, Th0=0.238, r=0.040, ww=0.030, cog_x=0.00088091, cog_y=-0.00131088, cog_h0=0.1686707,
            cog_rise=0.40150880465618277, acc_tau=0.05, v_eps=0.005, mass=15.677046, k_susp=1910.0,
            q_lo=-0.025, q_hi=0.0095)

HOME = os.path.expanduser('~')
# skill table: name -> spec. 'npz' may be overridden per request (params.npz) or by the node parameter skills_json.
SKILLS = {
    'slope_climb': dict(family='lite_twist', task='slope', npz=f'{HOME}/rl_runs/slope/best_policy.npz', dt=0.05,
                        max_time=40.0, angle_range_deg=(3.0, 12.0), foot_dist=1.0, success_up=2.5,
                        corridor=1.9, max_up=2.95),
    'slip_recovery': dict(family='lite_twist', task='slip', npz=f'{HOME}/rl_runs/slip/best_policy.npz', dt=0.05,
                          max_time=20.0, goal_x=4.0, corridor=2.0, tol_y=0.15, tol_yaw=0.15),
    # MuJoCo multi-task (contract v1); file appears when the Windows trainer exports one
    'stuck_escape': dict(family='mt_modules', task='stuck', npz=f'{HOME}/rl_runs/mt/best_policy.npz', dt=0.05,
                         max_time=45.0),
    'ditch_cross': dict(family='mt_modules', task='ditch', npz=f'{HOME}/rl_runs/mt/best_policy.npz', dt=0.05,
                        max_time=40.0, goal_dist=1.0),
    'steps_cross': dict(family='mt_modules', task='steps', npz=f'{HOME}/rl_runs/mt/best_policy.npz', dt=0.05,
                        max_time=30.0, goal_dist=2.0),
}
MT_TASKS = ('stuck', 'ditch', 'slope', 'side', 'steps', 'narrow', 'slip', 'omni')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ============================================================================================ policy
class Policy:
    """numpy actor from best_policy.npz: tanh MLP, deterministic mean (no sampling at deploy)."""
    def __init__(self, path):
        d = np.load(path, allow_pickle=False)
        self.path = path
        self.keys = list(d.files)
        self.mean = d['obs_mean'].astype(np.float64); self.var = d['obs_var'].astype(np.float64)
        layers = sorted({int(k.split('_')[1]) for k in d.files if k.startswith('pi_') and k.endswith('_weight')})
        self.W = [(d[f'pi_{i}_weight'].astype(np.float64), d[f'pi_{i}_bias'].astype(np.float64)) for i in layers]
        self.in_dim = self.W[0][0].shape[1]; self.out_dim = self.W[-1][0].shape[0]
        self.layout = str(d['layout']) if 'layout' in d.files else ''
        self.meta = {}
        if 'contract' in d.files:                       # contract v1 metadata (JSON string), optional for lite npz
            try:
                self.meta = json.loads(str(d['contract']))
            except ValueError:
                self.meta = {}
        if 'spec' in d.files:                           # tasks_env.obs_spec() JSON (MuJoCo trainers, contract v2)
            try:
                self.meta = dict(json.loads(str(d['spec'])), **self.meta)
            except ValueError:
                pass
        if self.mean.shape[0] != self.in_dim:
            raise ValueError(f'{path}: obs_mean {self.mean.shape} != first layer input {self.in_dim}')

    def __call__(self, x):
        x = np.clip((np.asarray(x, np.float64) - self.mean) / np.sqrt(self.var + 1e-8), -10.0, 10.0)
        for k, (w, b) in enumerate(self.W):
            x = w @ x + b
            if k < len(self.W) - 1:
                x = np.tanh(x)
        return np.clip(x, -1.0, 1.0)


class Stack:
    """[obs_t, obs_t-1, a_t-1] as ppo_masq.Stack: at the start prev = first frame and a_prev = 0."""
    def __init__(self, na):
        self.na = na; self.cur = None; self.a = np.zeros(na)

    def first(self, o):
        self.cur = o.copy(); self.a = np.zeros(self.na)
        return np.concatenate([o, o, self.a])

    def step(self, o, a):
        prev = self.cur; self.cur = o.copy(); self.a = np.asarray(a, float).copy()
        return np.concatenate([o, prev, self.a])


# ============================================================================================ robot state
class RobotState:
    """latest robot-available signals (filled by the ROS callbacks, or by the unit test)."""
    def __init__(self):
        self.roll = 0.0; self.pitch = 0.0              # IMU, rad, REP-103 (nose-up pitch < 0, left-up roll > 0)
        self.gyro = np.zeros(3)                         # IMU angular velocity, body frame, rad/s
        self.yaw = 0.0                                  # odometry yaw (odom frame), rad
        self.odom_xy = np.zeros(2)
        self.vb = np.zeros(3)                           # odom twist: vx, vy (base frame, m/s), wz (rad/s)
        self.vb_wheel = None                            # /odom (wheel FK) twist only, never the EKF (contract v2)
        self.steer = np.zeros(4)                        # steering joint angles, rad, FL FR RL RR
        self.w = np.zeros(4)                            # wheel joint velocities, rad/s (+ = forward)
        self.lift = np.zeros(4)                         # lift joints, m (0 .. 0.08)
        self.susp = np.zeros(4)                         # suspension joints, m (sim only)
        self.width = np.zeros(2)                        # width joints left / right, m (+ = wider)
        self.vbat = None                                # battery voltage, V (None = unknown)
        self.i_motor = None                             # drive currents, A (motor_model / Teensy), FL FR RL RR
        self.grade_deg = None                           # /reconfig/status features grade (deg, + = uphill)
        self.acc_h = None                               # horizontal body-yaw acceleration from the IMU (m/s^2, 2) or None
        self.stamp = {}                                 # source -> receive time (s)

    def horizontal_velocity(self):
        """odom twist (along the tilted base) -> horizontal velocity in the body-yaw frame: v_h = Ry(pitch) Rx(roll) v_b
        (fastsim's V is the horizontal-plane body-yaw velocity). wz: odom yaw rate."""
        cr, sr = math.cos(self.roll), math.sin(self.roll); cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        vx, vy = self.vb[0], self.vb[1]
        # Rx(roll) [vx, vy, 0] = [vx, cr vy, sr vy]; Ry(pitch) [a, b, c] = [cp a + sp c, b, -sp a + cp c]
        return np.array([cp * vx + sp * sr * vy, cr * vy, self.vb[2]])


def slope_from_attitude(roll, pitch):
    """steepest grade under a body lying on a plane (rad)."""
    return math.atan(math.hypot(math.tan(pitch), math.tan(roll)))


# ============================================================================================ lite obs
class LiteObs:
    """fastsim lite observation (envs.MasqEnv._obs + the task part) from a RobotState and the skill frame."""
    def __init__(self, spec, params, geom=GEOM):
        self.spec = spec; self.p = params; self.g = geom; self.task = spec['task']
        self.acc = np.zeros(2); self.v_prev = None
        self.pos = np.zeros(2)                          # horizontal position in the skill frame (m)
        self.yaw0 = 0.0; self.yaw_rel = 0.0
        self.angle = None; self.angle_src = None; self.angle_raw = None
        self.vbat_default = float(params.get('vbat_default', 12.0))

    # ---------------------------------------------------------------- skill frame
    def start(self, st, axis_yaw=None, pos0=(0.0, 0.0)):
        """skill frame: origin at the current robot position (+ pos0), x axis along axis_yaw (odom; default: current
        heading). Slope: x is uphill, the foot of the slope foot_dist ahead (fastsim starts 1 m before the board)."""
        self.yaw0 = st.yaw if axis_yaw is None else float(axis_yaw)
        self.yaw_rel = wrap(st.yaw - self.yaw0)
        self.pos = np.array(pos0, float); self.v_prev = None; self.acc = np.zeros(2)
        self.angle = None
        self.update_angle(st)

    def integrate(self, st, dt):
        """dead reckoning of the horizontal velocity in the skill frame (call once per control step)."""
        self.yaw_rel = wrap(st.yaw - self.yaw0)
        V = st.horizontal_velocity()
        c, s = math.cos(self.yaw_rel), math.sin(self.yaw_rel)
        self.pos += dt * np.array([c * V[0] - s * V[1], s * V[0] + c * V[1]])
        if st.acc_h is not None:                       # IMU specific force minus gravity (already low-passed by the node)
            self.acc = np.asarray(st.acc_h, float).copy()
        elif self.v_prev is not None:                  # fallback: differentiated velocity (masq_lite terms, 50 ms LP)
            vp = self.v_prev
            accn = np.array([(V[0] - vp[0]) / dt - vp[2] * vp[1], (V[1] - vp[1]) / dt + vp[2] * vp[0]])
            self.acc += (accn - self.acc) * min(1.0, dt / self.g['acc_tau'])
        self.v_prev = V
        self.update_angle(st)

    def update_angle(self, st):
        """board angle (rad): params.angle_deg (map / operator) > /reconfig/status grade > IMU slope, latched max."""
        if self.task != 'slope':
            return
        lo, hi = [math.radians(v) for v in self.p.get('angle_range_deg', self.spec['angle_range_deg'])]
        if self.p.get('angle_deg') is not None:
            a, src = math.radians(float(self.p['angle_deg'])), 'param'
        else:
            cands = [(slope_from_attitude(st.roll, st.pitch), 'imu')]
            if st.grade_deg is not None and self.p.get('use_map_grade', True):
                cands.append((math.radians(max(0.0, float(st.grade_deg))), 'map'))
            if self.angle_raw is not None:
                cands.append((self.angle_raw, self.angle_src))
            a, src = max(cands, key=lambda c: c[0])       # latched maximum: the board angle is constant in training
        self.angle_raw = a; self.angle_src = src
        self.angle = min(max(a, lo), hi)                 # clipped to the trained range (OOD inputs are worse)

    # ---------------------------------------------------------------- obs
    def tip_margin(self, st, V):
        """masq_lite._attitude's support-polygon margin. The spring compression q (no sensor on the robot) is estimated
        the same quasi-static way (loads from the CoG pressure point, q = (Fz - F_nom) / k), 2 iterations from the last
        estimate; the lean is the plane slope of (lift - q), the terrain plane = IMU body plane - lean."""
        g = self.g
        ab = -math.tan(st.pitch); bb = math.tan(st.roll)            # body plane gradient (masq_lite pitch / roll)
        cx = SX * g['Lh']; cy = SY * (g['Th0'] + st.width[SIDE])
        dx = cx - cx.mean(); dy = cy - cy.mean()
        hcg = g['cog_h0'] + g['cog_rise'] * st.lift.mean()
        yL = cy[0]; yR = cy[1]
        m = g['mass'] + float(self.p.get('payload_kg', 0.0)); Fnom = g['mass'] * G / 4.0
        q = getattr(self, 'q_est', np.zeros(4))
        for _ in range(2):
            dl = st.lift - q; dl = dl - dl.mean()
            lx = (dx * dl).sum() / (dx * dx).sum(); ly = (dy * dl).sum() / (dy * dy).sum()   # lift + spring lean
            ag = ab - lx; bg = bb - ly                               # terrain plane = body plane - lean
            nrm = math.sqrt(1 + ag * ag + bg * bg); gn = G / nrm
            cxe = g['cog_x'] - hcg * lx; cye = g['cog_y'] - hcg * ly
            Ax = self.acc[0] + G * ag / nrm; Ay = self.acc[1] + G * bg / nrm
            xp = cxe - Ax * hcg / gn; yp = cye - Ay * hcg / gn
            W = m * gn
            FF = W * (g['Lh'] + xp) / (2 * g['Lh']); FL = W * (yp - yR) / (yL - yR)
            Fz = np.array([FF, FF, W - FF, W - FF]) * np.array([FL, W - FL, FL, W - FL]) / W
            Fz = np.maximum(Fz, 0.0); Fz *= W / max(Fz.sum(), 1e-9)
            q = np.clip((Fz - Fnom) / g['k_susp'], g['q_lo'], g['q_hi'])
        self.q_est = q
        ex = 0.5 * g['ww'] * np.abs(np.sin(st.steer)).mean(); ey = 0.5 * g['ww'] * np.abs(np.cos(st.steer)).mean()
        mx = (g['Lh'] + ex - abs(xp)) / (g['Lh'] + ex)
        my = min(yL + ey - yp, yp - yR + ey) / ((yL - yR) / 2 + ey)
        return min(mx, my), ag, bg

    def mean_slip(self, st, V, ag, bg):
        g = self.g
        c, s = np.cos(st.steer), np.sin(st.steer)
        cx = SX * g['Lh']; cy = SY * (g['Th0'] + st.width[SIDE])
        ge = ag * c + bg * s
        u = np.sqrt(1 + ge * ge) * (c * V[0] + s * V[1] + (-c * cy + s * cx) * V[2])
        rw = g['r'] * st.w
        den = np.maximum(np.maximum(np.abs(u), np.abs(rw)), g['v_eps'])
        return float(np.abs((rw - u) / den).mean())

    def base(self, st):
        V = st.horizontal_velocity()
        margin, ag, bg = self.tip_margin(st, V)
        vbat = st.vbat if st.vbat is not None else self.vbat_default
        return np.concatenate([V, [st.roll, st.pitch], st.steer, st.w / 15.0, [vbat / 12.6, margin,
                               self.mean_slip(st, V, ag, bg), st.lift.mean() / 0.08, st.width.mean() / 0.108]])

    def task_obs(self, st):
        x, y = self.pos
        if self.task == 'slope':
            foot = float(self.p.get('foot_dist', self.spec['foot_dist']))
            return np.array([self.angle, x - foot, y, max(x - foot, 0.0) * math.tan(self.angle)])
        if self.task == 'slip':
            return np.array([y, math.sin(self.yaw_rel), math.cos(self.yaw_rel), x])
        raise ValueError(self.task)

    def obs(self, st):
        return np.concatenate([self.base(st), self.task_obs(st)])

    # ---------------------------------------------------------------- task outcome (the env's success / failure)
    def outcome(self):
        x, y = self.pos; sp = self.spec; p = self.p
        if self.task == 'slope':
            foot = float(p.get('foot_dist', sp['foot_dist']))
            ang = self.angle_raw if self.angle_raw is not None else self.angle
            up = (x - foot) / math.cos(ang)
            if up >= float(p.get('success_up', sp['success_up'])):
                return 'succeeded', f'up {up:.2f} m'
            if abs(y) > float(p.get('corridor', sp['corridor'])):
                return 'failed', f'corridor |y| {abs(y):.2f} m'
            return None, None
        if self.task == 'slip':
            if x >= float(p.get('goal_x', sp['goal_x'])) and abs(y) < sp['tol_y'] and abs(self.yaw_rel) < sp['tol_yaw']:
                return 'succeeded', f'on line at x {x:.2f}'
            if abs(y) > float(p.get('corridor', sp['corridor'])):
                return 'failed', f'corridor |y| {abs(y):.2f} m'
        return None, None

    def progress(self):
        d = dict(x=round(float(self.pos[0]), 3), y=round(float(self.pos[1]), 3), yaw_rel=round(self.yaw_rel, 3))
        if self.task == 'slope':
            d.update(angle_deg=round(math.degrees(self.angle), 2), angle_raw_deg=round(math.degrees(self.angle_raw), 2),
                     angle_src=self.angle_src)
        return d

    @staticmethod
    def action_to_twist(a):
        return 0.5 * float(a[0]), 0.5 * float(a[1]), 2.0 * float(a[2])


# ============================================================================================ MuJoCo multi-task obs
class MTObs(LiteObs):
    """contract v1 observation of tasks_env.py (87): proprio 33, task one-hot 8, goal 5, stuck 5, height scan 35,
    level 1. Height scan: callback scan_fn(points_body (35, 2)) -> heights (35,) relative to the wheel-contact median
    (elevation map); None -> zeros and status flag 'no_scan'."""
    SCAN = np.array([[x, y] for x in np.linspace(-0.3, 0.6, 7) for y in np.linspace(-0.35, 0.35, 5)])

    def __init__(self, spec, params, geom=GEOM, scan_fn=None):
        super().__init__(dict(spec, task='slip'), params, geom)
        self.mt_task = spec['task']; self.scan_fn = scan_fn; self.no_scan = False
        self.t0 = None; self.max_t = spec['max_time']
        self.goal = np.array(params.get('goal', [spec.get('goal_dist', 1.0), 0.0, 0.0]), float)  # skill frame x y yaw
        self.corner = int(params.get('corner', 0)); self.istall = float(params.get('i_stall_a', 8.5))
        self.q_est = np.zeros(4)

    def outcome(self):
        """contract section 6: stuck -> the stuck corner back on the plane of the other three (h_rel < 15 mm) after
        moving >= 0.12 m; goal tasks -> within 0.1 m of params.goal."""
        x, y = self.pos; st = getattr(self, 'last_st', None)
        if self.mt_task == 'stuck':
            if st is None:
                return None, None
            legz = self.q_est - st.lift; c = self.corner   # contract 3b #50: estimate, not the Gazebo joint
            adj = {0: (1, 2), 1: (0, 3), 2: (0, 3), 3: (1, 2)}[c]; diag = 3 - c
            h = abs(legz[c] - (legz[adj[0]] + legz[adj[1]] - legz[diag]))
            if h < 0.015 and math.hypot(x, y) >= 0.12:
                return 'succeeded', f'corner on plane (h_rel {h * 1e3:.0f} mm), moved {math.hypot(x, y):.2f} m'
            return None, None
        d = math.hypot(self.goal[0] - x, self.goal[1] - y)
        return ('succeeded', f'goal reached ({d:.2f} m)') if d < 0.10 else (None, None)

    def obs_t(self, st, t):
        self.last_st = st
        V = st.horizontal_velocity(); margin, _, _ = self.tip_margin(st, V)
        im = st.i_motor if st.i_motor is not None else np.zeros(4)
        vbat = st.vbat if st.vbat is not None else self.vbat_default
        prop = np.concatenate([[st.roll, st.pitch], st.gyro, V, st.steer, st.w / 15.0, np.asarray(im) / self.istall,
                               st.lift / 0.08, self.q_est / 0.02, st.width / 0.108,   # #24-27 spring ESTIMATE (contract)
                               [vbat / 12.6, min(t / self.max_t, 1.0), float(np.clip(margin, -1, 1))]])
        oh = np.zeros(len(MT_TASKS)); oh[MT_TASKS.index(self.mt_task)] = 1.0
        x, y = self.pos; yaw = self.yaw_rel; c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.goal[0] - x, self.goal[1] - y; herr = wrap(yaw - self.goal[2])
        goal = np.zeros(5) if self.mt_task == 'stuck' else np.array(
            [(c * dx + s * dy) / 2, (-s * dx + c * dy) / 2, min(math.hypot(dx, dy), 4.0) / 2, math.sin(herr), math.cos(herr)])
        stk = np.zeros(5)
        if self.mt_task == 'stuck':
            legz = self.q_est - st.lift          # contract 3b #50: estimate, not the Gazebo joint
            adj = {0: (1, 2), 1: (0, 3), 2: (0, 3), 3: (1, 2)}[self.corner]; diag = 3 - self.corner
            stk[self.corner] = 1.0; stk[4] = (legz[self.corner] - (legz[adj[0]] + legz[adj[1]] - legz[diag])) / 0.05
        h = self.scan_fn(self.SCAN) if self.scan_fn else None
        self.no_scan = h is None
        scan = np.zeros(35) if h is None else np.clip(np.asarray(h, float), -0.15, 0.3) / 0.1
        return np.concatenate([prop, oh, goal, stk, scan, [float(self.p.get('level', 1.0))]])

    @staticmethod
    def action_split(a):
        """-> steer (rad, 4), wheel (rad/s, 4), lifts (m, 4), widths (m, 2)."""
        a = np.asarray(a, float)
        return a[0:4] * math.pi / 2, a[4:8] * 10.0, 0.04 + 0.04 * a[8:12], 0.006 + 0.114 * a[12:14]



# ============================================================================================ contract v2 (160)
GX2, GY2 = np.meshgrid(np.round(np.arange(-0.35, 0.7501, 0.05), 3), np.array([-0.30, -0.15, 0.0, 0.15, 0.30]))
SCAN2 = np.stack([GX2.ravel(), GY2.ravel()], 1)               # (115, 2) body-yaw frame, index = iy * 23 + ix
MT_MAX_T = {'stuck': 45.0, 'ditch': 40.0, 'slope': 35.0, 'side': 30.0, 'steps': 30.0, 'narrow': 35.0, 'slip': 25.0,
            'omni': 25.0}


def mt_version(pol):
    """contract version of an mt policy: 2 for the 160-dim 'deployable-v1' obs, 1 for the 87-dim one."""
    na = pol.out_dim; od = (pol.in_dim - na) // 2
    v = pol.meta.get('version') or pol.meta.get('contract')
    if od == 160 or v == 'deployable-v1' or v == 2:
        return 2
    return 1


class ElevGrid:
    """height lookup from /elevation_map/cells (x, y, z per known cell, frame odom, resolution res): nearest cell,
    NaN where the map has no cell. Pure numpy; the node feeds it the decoded cloud."""
    def __init__(self, res=0.05):
        self.res = res; self.cells = {}; self.t = None

    def update(self, x, y, z, t=None):
        ix = np.floor(np.asarray(x) / self.res).astype(int); iy = np.floor(np.asarray(y) / self.res).astype(int)
        self.cells = dict(zip(zip(ix.tolist(), iy.tolist()), np.asarray(z, float).tolist())); self.t = t

    def sample(self, px, py):
        ix = np.floor(np.asarray(px) / self.res).astype(int); iy = np.floor(np.asarray(py) / self.res).astype(int)
        return np.array([self.cells.get((a, b), np.nan) for a, b in zip(ix.tolist(), iy.tolist())], float)


class OdomAnchor:
    """keeps the position in the frame of /odometry/filtered (= the height map) while that topic is late. Before
    2 Jan the raw /odom pose was used directly then: another frame, so terrain was sampled in the wrong place."""
    def __init__(self):
        self.raw = None; self.off = (0.0, 0.0, 0.0)          # x, y, yaw of the raw frame inside the filtered one

    def filtered(self, x, y, yaw):
        if self.raw is None:
            return
        rx, ry, ryaw = self.raw
        d = math.atan2(math.sin(yaw - ryaw), math.cos(yaw - ryaw)); c, s = math.cos(d), math.sin(d)
        self.off = (x - (c * rx - s * ry), y - (s * rx + c * ry), d)

    def from_raw(self, x, y, yaw):
        self.raw = (x, y, yaw)
        ox, oy, d = self.off; c, s = math.cos(d), math.sin(d)
        a = yaw + d
        return ox + c * x - s * y, oy + s * x + c * y, math.atan2(math.sin(a), math.cos(a))


def ground_ref(h, scan_pts, hw, wheel_pts, radius=0.45):
    """reference height for the scan: median of the map under the wheels; right after start-up nothing there is mapped
    yet, then the median of the known scan cells within `radius` of a wheel. -> (ref or None, estimated)"""
    if np.isfinite(hw).any():
        return float(np.nanmedian(hw)), False
    d = np.hypot(scan_pts[:, None, 0] - wheel_pts[None, :, 0], scan_pts[:, None, 1] - wheel_pts[None, :, 1]).min(1)
    near = np.isfinite(h) & (d <= radius)
    return (float(np.median(h[near])), True) if near.any() else (None, False)


class MTObsV2(LiteObs):
    """contract v2 = tasks_env.MultiTaskEnv._obs_now ('deployable-v1', 160):
    prop 28 [roll, pitch, gyro 3, odom vx vy wz, steer 4, wheel w/15 4, abs(I)/8.5 4, lift/0.08 4, width/0.108 2,
    vbat/12.6, t/max_t] | task one-hot 8 | goal 5 [x/2, y/2 body-yaw, min(dist,4)/2, sin, cos heading error; zeros for
    stuck] | stuck corner one-hot 4 (stuck only) | elevation 115: (h - median h at the 4 wheel contacts) clip
    -0.15..0.30 / 0.1, unknown -> 0.
    odom vx vy wz = the /odom twist AS IS (swerve_odometry: wheel forward kinematics, body frame, not tilt-projected):
    tasks_env._odom is that same least-squares FK. scan_fn(points (P, 2) in the body-yaw frame) -> heights (P,) with
    NaN for unknown cells (ElevGrid via the node), or None -> no map."""
    SCAN = SCAN2

    # contract v2 keeps the v1 action layout (npz layout string: steer x pi/2, wheel x 10 rad/s, lift 0.04+0.04a,
    # width 0.006+0.114a = tasks_env / gpu_env); v2 shipped without it, so every v2 skill died at its first step (25 Dec)
    action_split = staticmethod(MTObs.action_split)

    def __init__(self, spec, params, geom=GEOM, scan_fn=None):
        super().__init__(dict(spec, task='slip'), params, geom)
        self.mt_task = spec['task']; self.scan_fn = scan_fn; self.no_scan = False
        self.max_t = float(params.get('max_time', MT_MAX_T.get(self.mt_task, spec['max_time'])))
        self.goal = np.array(params.get('goal', [spec.get('goal_dist', 1.0), 0.0, 0.0]), float)   # skill frame x y yaw
        self.corner = int(params.get('corner', 0)); self.q_est = np.zeros(4)

    def integrate(self, st, dt):
        """tasks_env (23:26) dead reckoning: the /odom wheel-FK twist as is, Euler at the control rate, yaw from the
        integrated wz (not the odom / IMU yaw), from the skill start pose."""
        od = st.vb_wheel if st.vb_wheel is not None else st.vb
        c, s = math.cos(self.yaw_rel), math.sin(self.yaw_rel)
        self.pos = self.pos + dt * np.array([c * od[0] - s * od[1], s * od[0] + c * od[1]])
        self.yaw_rel = self.yaw_rel + od[2] * dt

    def wheel_points(self, st):
        """wheel contact points (body-yaw frame, m) for the scan reference height."""
        return np.stack([SX * self.g['Lh'], SY * (self.g['Th0'] + st.width[SIDE])], 1)

    def obs_t(self, st, t):
        self.last_st = st
        im = np.abs(st.i_motor) if st.i_motor is not None else np.zeros(4)   # VNH5019 CS reads |I| (tasks_env 23:26)
        vbat = st.vbat if st.vbat is not None else self.vbat_default
        odo = st.vb_wheel if st.vb_wheel is not None else st.vb
        prop = np.concatenate([[st.roll, st.pitch], st.gyro, odo, st.steer, st.w / 15.0, np.asarray(im, float) / 8.5,
                               st.lift / 0.08, st.width / 0.108, [vbat / 12.6, t / self.max_t]])
        oh = np.zeros(len(MT_TASKS)); oh[MT_TASKS.index(self.mt_task)] = 1.0
        isst = self.mt_task == 'stuck'
        x, y = self.pos; yaw = self.yaw_rel; c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.goal[0] - x, self.goal[1] - y; herr = math.atan2(math.sin(yaw - self.goal[2]), math.cos(yaw - self.goal[2]))
        goal = np.zeros(5) if isst else np.array([(c * dx + s * dy) / 2, (-s * dx + c * dy) / 2,
                                                   min(math.hypot(dx, dy), 4.0) / 2, math.sin(herr), math.cos(herr)])
        stk = np.zeros(4)
        if isst:
            stk[self.corner] = 1.0
        scan = np.zeros(len(self.SCAN)); self.no_scan = True; self.ref_estimated = False
        if self.scan_fn is not None:
            wp = self.wheel_points(st)
            h = self.scan_fn(self.SCAN); hw = self.scan_fn(wp)
            if h is not None and hw is not None:
                h = np.asarray(h, float)
                ref, self.ref_estimated = ground_ref(h, self.SCAN, np.asarray(hw, float), wp)
                if ref is not None:
                    rel = h - ref
                    scan = np.where(np.isfinite(rel), np.clip(rel, -0.15, 0.3) / 0.1, 0.0); self.no_scan = False
        return np.concatenate([prop, oh, goal, stk, scan])

    def margin(self, st):
        return self.tip_margin(st, st.horizontal_velocity())[0]

    LINE_TASKS = ('slope', 'side', 'steps', 'narrow', 'ditch')

    def outcome(self):
        """success exactly as in training (tasks_env.MultiTaskEnv.step 'succ', gpu_env succ_g): slope/side/steps/narrow/
        ditch = crossed the goal LINE (x >= goal_x - 0.1, skill frame); omni = within 0.12 m, |heading err| < 0.15 rad,
        speed < 0.1 m/s; slip = within 0.25 m, |heading err| < 0.2; others within 0.2 m. stuck keeps the v1 corner-on-
        plane test. (25 Dec: v2 used the v1 "within 0.10 m of the goal POINT" test, so a policy that drove over the kerbs
        past the point never succeeded, turned back towards the point and timed out after 30 s.)"""
        if self.mt_task == 'stuck':
            return MTObs.outcome(self)
        x, y = self.pos
        d = math.hypot(self.goal[0] - x, self.goal[1] - y)
        herr = abs(math.atan2(math.sin(self.yaw_rel - self.goal[2]), math.cos(self.yaw_rel - self.goal[2])))
        if self.mt_task in self.LINE_TASKS:
            ok, why = x >= self.goal[0] - 0.1, f'crossed the goal line (x {x:.2f} >= {self.goal[0] - 0.1:.2f})'
        elif self.mt_task == 'omni':
            st = getattr(self, 'last_st', None)
            sp = math.hypot(*st.horizontal_velocity()[:2]) if st is not None else 0.0
            ok, why = d < 0.12 and herr < 0.15 and sp < 0.1, f'at goal ({d:.2f} m, {herr:.2f} rad)'
        elif self.mt_task == 'slip':
            ok, why = d < 0.25 and herr < 0.2, f'at goal ({d:.2f} m, {herr:.2f} rad)'
        else:
            ok, why = d < 0.2, f'goal reached ({d:.2f} m)'
        return ('succeeded', why) if ok else (None, None)
