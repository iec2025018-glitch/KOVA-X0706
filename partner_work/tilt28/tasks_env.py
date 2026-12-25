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
# active tasks and weights for the overnight run (25 Dec, ~6 h CPU): stuck + ditch first, then steps, slopes;
# narrow / slip / omni stay defined (one-hot slots kept) but are not trained tonight
# 25 Dec ~00:00: the GPU trainer (MuJoCo Warp) took over stuck + ditch; the CPU run trains steps / side / slope
# (Yosemite Y3 failed at the rocks; side / slope still trail the scripted controller). stuck kept at 5 % to not forget.
TASK_P_NIGHT = dict(stuck=0.05, ditch=0.0, steps=0.50, slope=0.15, side=0.30, narrow=0.0, slip=0.0, omni=0.0)
TASK_P = tuple(TASK_P_NIGHT[t] for t in TASKS)
ACTIVE = ('stuck', 'ditch', 'slope', 'side', 'steps')     # evaluated (fixed: keeps the eval CSV columns), trained by TASK_P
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
# local elevation patch (what the elevation map gives): body-yaw frame, gravity-aligned; x -0.35..0.75 m every 5 cm (a
# 80 mm ditch spans >= 1 cell), y -0.30..0.30 every 15 cm. 23 x 5 = 115 cells.
GX, GY = np.meshgrid(np.round(np.arange(-0.35, 0.7501, 0.05), 3), np.array([-0.30, -0.15, 0.0, 0.15, 0.30]))
SCAN = np.stack([GX.ravel(), GY.ravel()], 1)                 # (115, 2) body-yaw frame
N_PROP = 28
OBS_DIM = N_PROP + 8 + 5 + 4 + len(SCAN); ACT_DIM = 14       # 28 + 8 + 5 + 4 + 115 = 160
CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
OBS_VERSION = 'deployable-v1'
YOS_TASKS = {'slope': 0.5, 'side': 0.5, 'steps': 0.4}          # share of episodes on real Yosemite ground patches
_YF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', 'yosemite_patches.npz')
if os.path.exists(_YF):
    _z = np.load(_YF)
    _rng_ok = (_z['h'].astype(np.float32).max((1, 2)) - _z['h'].astype(np.float32).min((1, 2))) < 3.9
    YOS = dict(h=_z['h'][_rng_ok].astype(np.float32), grade=_z['grade_x_deg'][_rng_ok], mu=_z['mu'][_rng_ok],
               cls=_z['cls'][_rng_ok])
else:
    YOS = None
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
                 auto_reset=True, visual=False, control_dt=0.05, fixed=None, nsub=2, tilt_fail_deg=None, tilt_redraw=None):
        # Robot tilt limit (default OFF: old evals unchanged). The robot's rl_skill_runner.py hands back when |roll| or
        # |pitch| > max_tilt_deg (28), each axis on its own. tilt_fail_deg (or env MASQ_TILT_FAIL_DEG) = the same test here.
        # tilt_redraw (or MASQ_TILT_REDRAW=1), for TRAINING: Yosemite starts already past the limit are re-drawn and the
        # synthetic side / slope grade is capped at limit - TILT_CAP_MARGIN. Keep it off in evals (same scenarios off / on).
        if tilt_fail_deg is None: tilt_fail_deg = float(os.environ.get('MASQ_TILT_FAIL_DEG') or 0.0)
        if tilt_redraw is None: tilt_redraw = os.environ.get('MASQ_TILT_REDRAW') == '1'
        self.tilt_fail = math.radians(tilt_fail_deg) if tilt_fail_deg > 0 else None
        self.tilt_redraw = bool(tilt_redraw and self.tilt_fail is not None)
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
        self.gyos = s.gid('yos'); self.hf = 0; self.yH = np.zeros((N, M.HF_N, M.HF_N), np.float32); self.on_yos = np.zeros(N, bool)
        self.yos_k = np.full(N, -1); self.yos_rot = np.zeros(N, int); self.yos_alt = [[] for _ in range(N)]
        self.yos_muf = np.ones(N); self.spawn_diag = {}; self.n_redraw = 0   # Yosemite spawn fix (change_reasons/22)
        # deployable-observation noise / latency state (per episode): IMU bias, map offset, obs delay 1-2 steps
        self.imu_bias = np.zeros((N, 2)); self.map_off = np.zeros(N); self.odo_scale = np.ones(N)
        self.odelay = np.ones(N, int); self.obuf = None
        self.i_gain = np.ones(N); self.i_hold = np.zeros((N, 4)); self.sbuf = None
        self.max_tilt = np.zeros(N); self.tilt0 = np.zeros(N)     # per episode: max(|roll|, |pitch|), and at the start (rad)
        self.dr = np.zeros((N, 3))          # dead-reckoned pose (x, y, yaw) from the wheel odometry, as the runner has it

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
        if hasattr(m, 'geom_sameframe'): m.geom_sameframe[self.gyos] = 0
        m.geom_pos[self.gyos] = (0.0, 60.0, -10.0); self.on_yos[i] = False; self.yos_k[i] = -1

    def heights(self, px, py):
        """terrain top height at world points px, py (N, P) from the per-env box list (unused boxes ignored)."""
        b = self.boxes
        ins = (px[:, :, None] >= b[:, None, :, 0]) & (px[:, :, None] <= b[:, None, :, 1]) & \
              (py[:, :, None] >= b[:, None, :, 2]) & (py[:, :, None] <= b[:, None, :, 3])
        h = np.where(ins, b[:, None, :, 4], -0.5).max(2)
        if self.on_yos.any():
            for i in np.flatnonzero(self.on_yos):
                h[i] = np.maximum(h[i], self._yos_h(i, px[i], py[i]))
        return h

    def _yos_h(self, i, px, py):
        """Yosemite patch height (bilinear on the 5 cm posts) of env i at world points px, py; -0.5 off the patch."""
        res = 2 * M.HF_HALF / (M.HF_N - 1)
        fx = (px + M.HF_HALF) / res; fy = (py + M.HF_HALF) / res
        inb = (fx >= 0) & (fx <= M.HF_N - 1) & (fy >= 0) & (fy <= M.HF_N - 1)
        x0 = np.clip(np.floor(fx).astype(int), 0, M.HF_N - 2); y0 = np.clip(np.floor(fy).astype(int), 0, M.HF_N - 2)
        ax = np.clip(fx - x0, 0, 1); ay = np.clip(fy - y0, 0, 1); H = self.yH[i]
        v = (H[x0, y0] * (1 - ax) * (1 - ay) + H[x0 + 1, y0] * ax * (1 - ay) + H[x0, y0 + 1] * (1 - ax) * ay
             + H[x0 + 1, y0 + 1] * ax * ay)
        return np.where(inb, v, -0.5)

    def _place_on_terrain(self, i, settle=1.0, clear=0.002, max_iter=10):
        """Yosemite spawn (fix 25 Dec 2026, change_reasons/22_mujoco_false_tip_at_start.md). The old spawn put the body
        LEVEL with the wheels at max(terrain on a +-0.35 m grid) + 1 cm: on a 12-25 deg patch the downhill wheels
        hung 0.1-0.2 m above the ground, the robot dropped onto its uphill wheels during the 1 s settle and tumbled, so
        it started the episode already on its back (tipped at the first check, t = 0.05 s). Now: tilt the body onto the
        least-squares terrain plane under the 4 wheels (heading kept), lower it until the lowest wheel is `clear` above
        the ground, raise it while MuJoCo reports any robot-terrain penetration, then the same 1 s braked settle as
        MasqMJ.reset. Uses no random numbers (episode draws unchanged). -> dict of spawn diagnostics."""
        s = self.sim; mm, d = s.models[i], s.datas[i]; mj = M.mujoco; r = float(s.r); hw = 0.5 * float(s.ww)
        mj.mj_kinematics(mm, d)
        qw, qz = float(d.qpos[3]), float(d.qpos[6]); yaw = 2.0 * math.atan2(qz, qw)      # level yaw-only pose from reset
        off = np.array([(dx, dy) for dx in (-r, 0.0, r) for dy in (-hw, 0.0, hw)])
        pts = (d.xpos[s.b_wheel][:, None, :2] + off[None]).reshape(-1, 2)            # 9 points around each wheel
        hz = self._yos_h(i, pts[:, 0], pts[:, 1])
        A = np.stack([np.ones(len(pts)), pts[:, 0], pts[:, 1]], 1)
        _, gx, gy = np.linalg.lstsq(A, hz, rcond=None)[0]                           # z = a + gx x + gy y
        n = np.array([-gx, -gy, 1.0]); n /= np.linalg.norm(n)
        hd = np.array([math.cos(yaw), math.sin(yaw), 0.0]); xb = hd - hd.dot(n) * n; xb /= np.linalg.norm(xb)
        R = np.stack([xb, np.cross(n, xb), n], 1)                                     # body axes as columns
        q = np.zeros(4); mj.mju_mat2Quat(q, R.ravel()); d.qpos[3:7] = q
        mj.mj_kinematics(mm, d)
        bot = d.xpos[s.b_wheel] - r * n                                              # wheel bottoms (normal direction)
        d.qpos[2] += float((self._yos_h(i, bot[:, 0], bot[:, 1]) - bot[:, 2]).max()) + clear
        pen = 0.0
        for _ in range(max_iter):                                                    # exact: MuJoCo's own collision
            mj.mj_forward(mm, d)
            dist = [d.contact[j].dist for j in range(d.ncon)]
            pen = min(dist) if dist else 0.0
            if pen >= -1e-4: break
            d.qpos[2] += -pen + clear
        tilt0 = math.degrees(math.acos(min(1.0, n[2]))); z0 = float(d.qpos[2])
        extra = 0.0
        if settle > 0:
            mm.dof_frictionloss[s.v_wheel] = 2.0                                     # brakes on while settling
            mj.mj_step(mm, d, nstep=int(round(settle / mm.opt.timestep)))
            while np.linalg.norm(d.qvel[3:6]) >= 0.3 and extra < 1.0 - 1e-9:        # still rocking: settle up to 1 s more
                mj.mj_step(mm, d, nstep=int(round(0.25 / mm.opt.timestep))); extra += 0.25
        mj.mj_forward(mm, d); s._read(i); s.drv.steer_cmd[i] = s.qpos[i, s.q_steer]
        return dict(plane_tilt_deg=tilt0, pen_m=pen, z_spawn=z0, extra_settle_s=extra)

    def _setup_yos(self, i, task, hard, pick=None):
        """real Yosemite ground patch (6 x 6 m around the origin) instead of the synthetic floor / tilted gravity.
        slope: uphill along +x, grade ~ 3 + 22 hard; side: the same patches turned 90 deg (grade 5 + 25 hard across the
        path); steps (rough ground): any patch up to ~15 deg, turned 0 / +-90 deg (never straight downhill).
        pick = (k, rot): re-draw after an infeasible start (see _reset): the next candidate of the same nearest-grade
        list, no random numbers drawn (the grip factor of the first draw is kept), so the episode stream is unchanged."""
        rng = self.rng; g = YOS['grade']
        if pick is None:
            if task == 'slope': tgt, rots = 3.0 + 22.0 * hard, [0]
            elif task == 'side': tgt, rots = 5.0 + 25.0 * hard, [1, 3]
            else: tgt, rots = rng.uniform(0.0, 4.0 + 11.0 * hard), [0, 1, 3]
            near = np.argsort(np.abs(g - tgt))[:6]; k = int(rng.choice(near)); rot = int(rng.choice(rots))
            self.yos_alt[i] = [(int(kk), r_) for kk in near for r_ in rots if (int(kk), r_) != (k, rot)]
            self.yos_muf[i] = rng.uniform(0.9, 1.1) if self.randomize else 1.0
        else:
            k, rot = pick
        H = np.rot90(YOS['h'][k], rot).astype(np.float32)        # H[ix, iy], 0 at the patch centre
        self._clear(i); m = self.sim.models[i]
        hmin = float(H.min())
        m.hfield_data[:] = np.clip((H - hmin) / M.HF_ZR, 0.0, 1.0).T.ravel()   # MuJoCo rows = y, columns = x
        m.geom_pos[self.gyos] = (0.0, 0.0, hmin); self.yH[i] = H; self.on_yos[i] = True; self.yos_k[i] = k; self.hf += 1
        M.set_gravity(self.sim, i, 0.0, 0.0)
        self.sim.set_mu(i, float(YOS['mu'][k]) * self.yos_muf[i]); self.yos_rot[i] = rot
        self.goal[i] = (1.7, 0.0, 0.0)
        return -0.8

    # start-pose margin above the step() fall line (fix 25 Dec 08:30, change_reasons/33): a start that settled within
    # 5 cm of 'fallen' (side seed 15: 4 mm) is flagged at the first step -> treat it as infeasible, take the next patch
    START_FALL_MARGIN = 0.05
    TILT_PEN_FROM = math.radians(20.0); TILT_PEN = 0.01     # option on: up to -0.01 per step (-0.2 / s) from 20 deg to the limit
    TILT_CAP_MARGIN = 3.0                                   # deg, training only (tilt_redraw): room for the body lean on springs

    def _tilt(self):
        return np.maximum(np.abs(self.sim.roll), np.abs(self.sim.pitch))

    def _start_ok(self, i):
        """the step() tip / fall / out-of-area test for env i on its settled start pose (Yosemite: gravity = -z), and the
        body not rotating (|body rate| < 0.3 rad/s): not caught mid-tumble. Sliding (linear speed) is allowed: a braked
        robot creeping down a steep, low-grip patch is a real start the controller has to handle."""
        s = self.sim; q = s.qpos[i]; w, x, y = q[3], q[4], q[5]; v = s.qvel[i]
        upg = 1.0 - 2.0 * (x * x + y * y)                                            # body z . world z
        if self.tilt_redraw:
            s._state()
            if float(self._tilt()[i]) >= self.tilt_fail: return False
        zg = float(self.heights(s.qpos[:, 0:1], s.qpos[:, 1:2])[i, 0])
        return bool(np.isfinite(q).all() and upg >= math.cos(math.radians(35)) and q[2] - max(zg, -0.3) >= -0.15 + self.START_FALL_MARGIN
                    and abs(q[0]) <= 3.8 and abs(q[1]) <= 3.8 and np.linalg.norm(v[3:6]) < 0.3)

    # ------------------------------------------------------------------------------------------------ reset
    def reset(self, seed=None):
        if seed is not None: self.rng = np.random.default_rng(seed)
        self._reset(np.ones(self.N, bool)); return self._obs()

    def _reset(self, m):
        s = self.sim; rng = self.rng; N = self.N
        X = np.zeros(N); Y = np.zeros(N); ZS = np.zeros(N); YAW = np.zeros(N); L = np.full((N, 4), 0.04); Wd = np.zeros((N, 2)); SOC = np.ones(N)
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
            if YOS is not None and task in YOS_TASKS and (
                    (i % 2 == 1) if self.fixed is not None else (rng.random() < YOS_TASKS[task])):
                x = self._setup_yos(i, task, hard)       # spawn pose / height: _place_on_terrain after s.reset below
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
            self.odelay[i] = rng.integers(1, 3) if self.randomize else 1          # observation latency 1-2 steps
            self.imu_bias[i] = rng.normal(0, math.radians(1.0), 2) if self.randomize else 0.0
            self.map_off[i] = rng.normal(0, 0.01) if self.randomize else 0.0
            self.odo_scale[i] = rng.uniform(0.95, 1.05) if self.randomize else 1.0
            self.i_gain[i] = rng.uniform(0.9, 1.1) if self.randomize else 1.0
        # synthetic terrain (flat floor, boxes, tilted gravity): unchanged, level spawn + 1 s braked settle in MasqMJ.reset.
        # Yosemite patches: reset without settle, then _place_on_terrain (tilt onto the ground plane, no penetration) and
        # the same 1 s braked settle (fix 25 Dec, change_reasons/22). Masks are disjoint, so results equal one call.
        yos_m = m & self.on_yos; flat_m = m & ~yos_m
        if flat_m.any():
            s.reset(mask=flat_m, x=X, y=Y, z=ZS, yaw=YAW, lift=L, width=Wd, soc=SOC, settle=1.0,
                    vel=np.where(setvel[:, None], vel, 0.0) if setvel[flat_m].any() else None)
        if yos_m.any():
            s.reset(mask=yos_m, x=X, y=Y, z=ZS, yaw=YAW, lift=L, width=Wd, soc=SOC, settle=0.0)
            for i in np.flatnonzero(yos_m):
                k0 = (int(self.yos_k[i]), int(self.yos_rot[i])); dg = self._place_on_terrain(i, settle=1.0); bad = []
                # infeasible start: the parked, braked robot already fails the step() tip test before the controller
                # acts (e.g. a 'side' patch turned 90 deg that is 33-35 deg NOSE-DOWN at the start point: the short
                # 0.28 m wheelbase tips forward). Not a controller result -> next candidate patch (deterministic).
                while not self._start_ok(i) and self.yos_alt[i]:
                    bad.append((int(self.yos_k[i]), int(self.yos_rot[i]), round(dg['plane_tilt_deg'], 1)))
                    X[i] = self._setup_yos(i, TASKS[self.task[i]], self.hard[i], pick=self.yos_alt[i].pop(0))
                    one = np.zeros(N, bool); one[i] = True
                    s.reset(mask=one, x=X, y=Y, z=ZS, yaw=YAW, lift=L, width=Wd, soc=SOC, settle=0.0)
                    dg = self._place_on_terrain(i, settle=1.0)
                dg.update(first=k0, rejected=bad, start_ok=self._start_ok(i)); self.spawn_diag[i] = dg
                self.n_redraw += len(bad)
            s._state()
        if setvel[m].any():
            for i in np.flatnonzero(m & setvel):
                c, sn = math.cos(s.yaw[i]), math.sin(s.yaw[i]); s.drv.v_ramp[i] = (c * vel[i, 0] + sn * vel[i, 1], -sn * vel[i, 0] + c * vel[i, 1], vel[i, 2])
        self.start[m] = np.stack([s.pos[:, 0], s.pos[:, 1], s.yaw], 1)[m]
        self.dr[m] = self.start[m]          # skill frame starts at the true pose; afterwards only odometry
        self.abuf[:, m] = 0.0; self.ok_steps[m] = 0; self.ep_ret[m] = 0; self.ep_len[m] = 0
        s.drv.mod_steer[m] = s.delta[m]; s.drv.mod_speed[m] = 0.0; s.drv.cmd_mode = 'module'
        self.prev_phi[m] = self._phi()[0][m]
        self.tilt0[m] = self._tilt()[m]; self.max_tilt[m] = self.tilt0[m]
        self.i_hold[m] = s.i_motor[m]
        if self.sbuf is not None: self.sbuf[:, m] = self._scan_now()[m][None]
        if self.obuf is not None:          # latency buffer: fill with the fresh observation
            o = self._obs_now()
            self.obuf[:, m] = o[m][None]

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
        rng = self.rng; soft = self.randomize and rng.random() < 0.2 and getattr(self, 'allow_soft', True)
        if soft:
            depth = 0.015 + 0.01 * rng.random(); mu_f = rng.uniform(0.25, 0.45); self.sim.c_rr[i] = rng.uniform(0.05, 0.10)
        else:
            depth = 0.03 + 0.03 * hard; mu_f = mu
            if getattr(self, 'force_depth', None) is not None: depth = float(self.force_depth)   # paper pothole cells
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
        if self.fixed is None and rng.random() < 0.5:     # BT trigger state: front wheels already at the edge
            x0 = float(self.sim.Lh) + float(self.sim.r) + rng.uniform(0.0, 0.06)
        self._floor(i, x1=x0); self._box(i, 1, x0, x0 + w, -4.0, 4.0, -depth, col='hole'); self._box(i, 2, x0 + w, 6.0, -4.0, 4.0, 0.0, col='floor')
        self.ditch_w[i] = w; self.depth[i] = depth; self.goal[i] = (x0 + w + 0.45, 0.0, 0.0)

    def _cap(self, deg):
        return min(deg, math.degrees(self.tilt_fail) - self.TILT_CAP_MARGIN) if self.tilt_redraw else deg

    def _setup_slope(self, i, hard, mu):
        self._floor(i); deg = self._cap(3.0 + 22.0 * hard)
        M.set_gravity(self.sim, i, 0.0, math.radians(deg)); self.goal[i] = (2.5, 0.0, 0.0)

    def _setup_side(self, i, hard, mu):
        self._floor(i); deg = self._cap(5.0 + 25.0 * hard) * self.rng.choice([-1.0, 1.0])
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
        s.set_lift(0.04 + 0.04 * a[:, 8:12])
        wd = 0.006 + 0.114 * a[:, 12:14].mean(1, keepdims=True)     # the robot has ONE width drive: L = R = mean
        s.set_width(np.repeat(wd, 2, 1))
        s.step(self.ticks)
        od = self._odom()                   # dead reckoning at 20 Hz from the (slip-blind) wheel odometry
        if self.obs_noise > 0: od = od + self.rng.normal(0, 0.02, od.shape)
        c_, s_ = np.cos(self.dr[:, 2]), np.sin(self.dr[:, 2]); dt = self.control_dt
        self.dr[:, 0] += (c_ * od[:, 0] - s_ * od[:, 1]) * dt; self.dr[:, 1] += (s_ * od[:, 0] + c_ * od[:, 1]) * dt
        self.dr[:, 2] += od[:, 2] * dt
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
        zg = self.heights(s.pos[:, 0:1], s.pos[:, 1:2])[:, 0]
        tip = (s.upg < math.cos(math.radians(35))) | s.tipped | (s.zb - np.maximum(zg, -0.3) < -0.15) | ~np.isfinite(s.qpos).all(1) | \
              (np.abs(s.pos[:, 0]) > 3.8) | (np.abs(s.pos[:, 1]) > 3.8)
        tilt = self._tilt(); self.max_tilt = np.fmax(self.max_tilt, tilt); over_tilt = np.zeros(self.N, bool)
        if self.tilt_fail is not None:
            over_tilt = (tilt > self.tilt_fail) & ~tip; tip = tip | over_tilt; succ = succ & ~over_tilt
            rew = rew - self.TILT_PEN * np.clip((tilt - self.TILT_PEN_FROM) / (self.tilt_fail - self.TILT_PEN_FROM), 0.0, 1.0)
        timeout = s.t >= self.max_t - 1e-9
        rew = rew + 10.0 * succ - 10.0 * tip
        done = succ | tip | timeout
        self.ep_ret += rew; self.ep_len += 1
        obs = self._obs()
        info = dict(success=succ.copy(), tipped=tip.copy(), timeout=timeout & ~succ & ~tip, episode_return=self.ep_ret.copy(),
                    episode_length=self.ep_len.copy(), motor_id=self.motor_id.copy(), task=self.task.copy(), hard=self.hard.copy(),
                    ditch_w=self.ditch_w.copy(), max_tilt=self.max_tilt.copy(), tilt0=self.tilt0.copy(), over_tilt=over_tilt)
        if self.auto_reset and done.any():
            info['final_obs'] = obs.copy(); self._reset(done); obs = self._obs()
        return obs, rew.astype(np.float32), done, info

    def _obs(self):
        """deployable observation, delayed by 1-2 control steps (sensor + map latency)"""
        o = self._obs_now()
        if self.obuf is None: self.obuf = np.repeat(o[None], 3, 0)
        self.obuf = np.roll(self.obuf, 1, axis=0); self.obuf[0] = o
        return self.obuf[self.odelay, np.arange(self.N)].copy()

    def _odom(self):
        """body twist from the wheel encoders + steer angles (swerve forward kinematics, least squares), as the
        robot's odometry computes it: wheel slip shows up here exactly as on the robot."""
        s = self.sim
        cx = SX * s.Lh; cy = SY * (s.Th0 + s.width[:, [0, 1, 0, 1]])
        v = s.w * s.r * self.odo_scale[:, None]
        vxi = v * np.cos(s.delta); vyi = v * np.sin(s.delta)
        wz = (cx * vyi - cy * vxi).sum(1) / (cx ** 2 + cy ** 2).sum(1)
        return np.stack([vxi.mean(1), vyi.mean(1), wz], 1)

    def _scan_now(self):
        """elevation patch, contract 3b: map height at SCAN minus the median under the wheels, N(0, 2 cm), 10 % cells
        dropped (and 50 % of the cells under the body, x < 0.15 m: often unobserved), unknown = 0."""
        s = self.sim; rn = self.rng; nz = self.obs_noise > 0
        cy, sy = np.cos(s.yaw), np.sin(s.yaw)
        px = s.pos[:, 0:1] + cy[:, None] * SCAN[None, :, 0] - sy[:, None] * SCAN[None, :, 1]
        py = s.pos[:, 1:2] + sy[:, None] * SCAN[None, :, 0] + cy[:, None] * SCAN[None, :, 1]
        if nz:                              # +-2.5 cm sampling jitter (map cell / registration error at step edges)
            px = px + rn.uniform(-0.025, 0.025, px.shape); py = py + rn.uniform(-0.025, 0.025, py.shape)
        rel = self.heights(px, py) - np.median(self.heights(s.xw[..., 0], s.xw[..., 1]), axis=1, keepdims=True)
        if nz: rel = rel + self.map_off[:, None] + rn.normal(0, 0.02, rel.shape)
        scan = np.clip(rel, -0.15, 0.3) / 0.1
        if nz:
            pdrop = np.where(SCAN[None, :, 0] < 0.15, 0.5, 0.10)
            scan = np.where(rn.random(scan.shape) < pdrop, 0.0, scan)
        return scan

    def _obs_now(self):
        """Only signals the robot has (spec 'deployable-v1' = POLICY_CONTRACT mt_modules v2, see obs_spec()):
          prop 28: IMU roll, pitch (vs gravity, +-1 deg bias/episode), gyro xyz; odometry vx vy wz (wheel FK, slip-blind);
                   steer 4; wheel speed 4 (/15 rad/s); motor current 4 (/8.5 A, gain +-10 %/episode, 10 Hz hold); lift 4
                   (/0.08 m); width L/R (/0.108 m); battery V (/12.6); skill elapsed time / time budget
          task one-hot 8 | goal in the robot frame 5 (x/2, y/2, dist/2, sin, cos heading error; zeros for stuck;
                   dead-reckoning random walk 1 cm/sqrt(s)) | stuck corner one-hot 4 (BT Classify; zeros otherwise)
          elevation patch 115 (see _scan_now), 4 control steps older than the rest (+ the 1-2 step obs latency = 250-300 ms)"""
        s = self.sim; N = self.N; ar = np.arange(N); rn = self.rng; nz = self.obs_noise > 0
        gyro = s.sens[:, 4:7]; odo = self._odom(); rp = np.stack([s.roll, s.pitch], 1) + self.imu_bias
        hold = (self.ep_len % 2) == 0                                  # motor current published at 10 Hz
        self.i_hold = np.where(hold[:, None], np.abs(s.i_motor) * self.i_gain[:, None], self.i_hold)   # VNH5019 CS: |I|
        Ib = self.i_hold; st_ = s.delta; ww = s.w; lf = s.lift; wdt = s.width; vb = s.vbat
        if nz:
            rp = rp + rn.normal(0, math.radians(0.5), rp.shape); gyro = gyro + rn.normal(0, 0.02, gyro.shape)
            odo = odo + rn.normal(0, 0.02, odo.shape); Ib = Ib + rn.normal(0, 0.1, Ib.shape)
            st_ = st_ + rn.normal(0, 0.01, st_.shape); ww = ww + rn.normal(0, 0.2, ww.shape)
            lf = lf + rn.normal(0, 0.001, lf.shape); wdt = wdt + rn.normal(0, 0.001, wdt.shape); vb = vb + rn.normal(0, 0.05, vb.shape)
        prop = np.concatenate([rp, gyro, odo, st_, ww / 15.0, Ib / 8.5, lf / 0.08, wdt / 0.108,
                               vb / 12.6, (s.t / self.max_t)[:, None]], 1)
        oh = np.zeros((N, len(TASKS))); oh[ar, self.task] = 1.0
        # goal from the dead-reckoned pose (wheel odometry integrated since the skill start: drifts with slip)
        ey = self.dr[:, 2]; cy, sy = np.cos(ey), np.sin(ey)
        dx = self.goal[:, 0] - self.dr[:, 0]; dy = self.goal[:, 1] - self.dr[:, 1]
        bx, by = cy * dx + sy * dy, -sy * dx + cy * dy; dist = np.hypot(dx, dy)
        herr = np.arctan2(np.sin(ey - self.goal[:, 2]), np.cos(ey - self.goal[:, 2]))
        isst = self.task == 0
        goal = np.stack([bx / 2, by / 2, np.minimum(dist, 4.0) / 2, np.sin(herr), np.cos(herr)], 1) * (~isst)[:, None]
        st = np.zeros((N, 4)); c = np.maximum(self.corner, 0); st[ar, c] = 1.0; st *= isst[:, None]
        sc = self._scan_now()
        if self.sbuf is None: self.sbuf = np.repeat(sc[None], 5, 0)
        self.sbuf = np.roll(self.sbuf, 1, axis=0); self.sbuf[0] = sc
        o = np.concatenate([prop, oh, goal, st, self.sbuf[4]], 1)
        return o.astype(np.float32)


def obs_spec():
    """machine-readable observation / action contract, saved into every policy npz (key 'spec')."""
    import json
    names = (['imu_roll', 'imu_pitch', 'gyro_x', 'gyro_y', 'gyro_z', 'odom_vx', 'odom_vy', 'odom_wz']
             + ['steer_%s' % c for c in CORNERS] + ['wheel_w_%s' % c for c in CORNERS] + ['motor_I_%s' % c for c in CORNERS]
             + ['lift_%s' % c for c in CORNERS] + ['width_left', 'width_right', 'battery_v', 'skill_time_frac']
             + ['task_%s' % t for t in TASKS] + ['goal_x', 'goal_y', 'goal_dist', 'goal_sin_herr', 'goal_cos_herr']
             + ['stuck_%s' % c for c in CORNERS] + ['elev_x%+.2f_y%+.2f' % (x, y) for x, y in SCAN])
    scale = ([1, 1, 1, 1, 1, 1, 1, 1] + [1] * 4 + [15.0] * 4 + [8.5] * 4 + [0.08] * 4 + [0.108] * 2 + [12.6, 1]
             + [1] * len(TASKS) + [2, 2, 2, 1, 1] + [1] * 4 + [0.1] * len(SCAN))
    assert len(names) == OBS_DIM and len(scale) == OBS_DIM
    return json.dumps(dict(
        version=OBS_VERSION, obs_dim=OBS_DIM, act_dim=ACT_DIM, control_hz=20, names=names, divide_by=scale,
        units='SI (rad, rad/s, m/s, A, m, V); obs value = signal / divide_by',
        frames='IMU roll/pitch against gravity; odometry twist in the body frame (x forward, y left) from wheel FK; goal '
               'in the body frame from odometry; elevation patch on a body-yaw-aligned gravity-level grid',
        elevation='height(x,y) - median(height at the 4 wheel contacts), clipped -0.15..0.30 m, then /0.1; unknown cells '
                  '(holes in the map) = 0; grid x -0.35..0.75 step 0.05, y -0.30..0.30 step 0.15 (x-major: index = iy*23+ix)',
        policy_input='[obs_t, obs_t-1, action_t-1] (2*%d + %d) -> normalise with obs_mean/obs_var in the npz -> MLP' % (OBS_DIM, ACT_DIM),
        actions=['steer_%s (x pi/2 rad)' % c for c in CORNERS] + ['wheel_%s (x 10 rad/s)' % c for c in CORNERS]
                + ['lift_%s (0.04 + 0.04 a m)' % c for c in CORNERS] + ['width_left (0.006 + 0.114 a m)', 'width_right (0.006 + 0.114 a m)'],
        training_noise=dict(imu_rp_sigma_deg=0.5, imu_bias_deg=1.0, gyro_sigma=0.02, odom_sigma=0.02, odom_scale='0.95-1.05',
                            odom='wheel-FK in 100 % of episodes (slip-blind)', steer_sigma=0.01, wheel_sigma=0.2,
                            motor_I='gain 0.9-1.1/episode, sigma 0.1 A, 10 Hz hold', lift_width_sigma_m=0.001, vbat_sigma=0.05,
                            goal='from the wheel-odometry dead-reckoned pose (drifts with slip)', motor_I_abs=True,
                            map_jitter_m=0.025, map_sigma_m=0.02, map_offset_m=0.01,
                            map_drop='10 %, 50 % for x < 0.15 m', map_latency='4 steps + obs latency (250-300 ms)',
                            latency_steps='1-2 obs, 0-2 action', width='trained with L = R (mean of the two width actions)'),
        tasks=list(TASKS), corners=list(CORNERS), max_time={t: MAX_T[t] for t in TASKS}))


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
    dw = env.ditch_w.copy(); tk0 = env.task.copy(); mid0 = env.motor_id.copy(); yos0 = env.on_yos.copy()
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
    for t in YOS_TASKS:                 # real Yosemite ground vs synthetic (tilted gravity / boxes), reported apart
        tm = tk0 == TASKS.index(t)
        if (tm & yos0).any(): out['succ_%s_yos' % t] = float(succ[tm & yos0].mean())
        if (tm & ~yos0).any(): out['succ_%s_flat' % t] = float(succ[tm & ~yos0].mean())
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


def contract_json(code='', trainer='mujoco_cpu'):
    """POLICY_CONTRACT section 2 'contract' key (family mt_modules, contract 2 = the deployable 160-wide layout)."""
    import json, time
    sp = json.loads(obs_spec())
    return json.dumps({"contract": 2, "family": "mt_modules", "tasks": list(TASKS), "obs_dim": OBS_DIM, "act_dim": ACT_DIM,
                       "control_dt": 0.05, "frame_stack": "obs_t,obs_t-1,a_t-1", "obs_names": sp['names'],
                       "obs_divide_by": sp['divide_by'], "act_names": ['steer_fl', 'steer_fr', 'steer_rl', 'steer_rr', 'wheel_fl',
                       'wheel_fr', 'wheel_rl', 'wheel_rr', 'lift_fl', 'lift_fr', 'lift_rl', 'lift_rr', 'width_l', 'width_r'],
                       "max_time": {t: MAX_T[t] for t in TASKS}, "trainer": trainer,
                       "git_or_date": 'code %s %s' % (code, time.strftime('%Y-%m-%d %H:%M')), "obs_version": OBS_VERSION,
                       "elevation": sp['elevation'], "training_noise": sp['training_noise'],
                       "trained_tasks": [t for t in TASKS if TASK_P_NIGHT[t] > 0],
                       "trained_ranges": {"slope_deg": [3, 25], "side_deg": [5, 30], "ditch_w_m_eval": [0.08, 0.25],
                                          "ditch_w_m_train": [0.04, 0.25], "ditch_depth_m": [0.015, 0.08], "stuck_depth_m": [0.03, 0.06],
                                          "steps_m": [0.02, 0.06], "yosemite_patches": "91 x 6 m, grade 0-32 deg",
                                          "motor_mix": "gm37_555pm_12v_250rpm_enc 70% (rpm +-8%, eta 0.45-0.60, I_lim 5.5-8.5 A, 1.5 N m cap), m330 15%, m107enc 15%"}})
