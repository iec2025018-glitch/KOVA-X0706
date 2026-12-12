#!/usr/bin/env python3
"""masqiller lite: a batched (N envs at once), numpy-only vehicle model of the masqiller 4-wheel swerve rover.

Model (per env; arrays are (N,) / (N, 4), wheel order FL FR RL RR as swerve_driver.py)
  body      3-DOF planar rigid body in the horizontal plane (x, y, yaw; vx, vy, wz in the body-yaw frame),
            mass and yaw inertia from the URDF (masq_params), + payload.
  attitude  quasi-static pitch / roll / heave: plane fit through the four contact heights (terrain + lift -
            suspension); per-corner spring (1910 N/m, travel -25 .. +9.5 mm, as the Gazebo prismatic joint) from
            the wheel load. The spring lean moves the CoG (as in the A7 spring-aware tip model).
  loads     static load transfer: slope gravity, filtered body acceleration (specific force) at the CoG height
            (A1: 174.9 mm + 0.42 x lift), CoG offset, lean, twist (diagonal residual x spring rate),
            external force at a given height. Tip-over: the CoG pressure point leaves the support rectangle
            (wheel-centre polygon + the 30 mm wheel's half-width edge, steering dependent).
  wheels    per wheel spin DOF; DC motor through the driver from the battery (motor_model.yaml: torque-speed line
            from R, Kt, N, eta, I0; driver drop + resistance + current limit; gearbox efficiency applies in the
            other direction when back-driven, so the robot holds on slopes like the Gazebo model's no-backdrive);
            wheel speed PI (duty) like a motor controller. motor='ideal' = the Gazebo velocity servo
            (1.5 N m effort cap) used by the A6 grip tests.
  tyres     per wheel slip ratio and slip angle, linear in Fz / compliance (grip_presets.yaml: s = c_long Fx/Fz,
            tan(alpha) = c_lat Fy/Fz, the law the Gazebo WheelSlip setup was verified to follow) and a friction
            circle mu Fz. Slope: forces act along the local surface (per-wheel gradient).
  driver    swerve_driver.py ported and vectorised: accel ramp (0.6 m/s^2, 2 rad/s^2), module IK with the +/-90 deg
            range and nearest-solution choice, steering slew 2.7 rad/s, wheel gate 0.3 rad with cos(error) speed
            scaling, 15 rad/s wheel cap, width feedforward.
  steering  first-order servo (30 ms) with the 3 rad/s joint velocity limit.
  lift/width kinematic, rate-limited (0.012 m/s, 0.05 m/s), track width per side.
  battery   3S LiPo OCV(SoC) + R0 + one RC branch; loads: motors / driver efficiency, electronics 22 W, servos,
            lifts. Cut-off latches at 3.3 V/cell.
  odometry  wheel odometry (least-squares twist from the module velocities), as swerve_odometry would see.
Integration: linearly implicit Euler for the stiff tyre/wheel/motor coupling (Schur complement onto the 3 body
DOF, batched 3x3 solves), secant tyre gains, explicit kinematics; default dt 0.01 s (the robot's 100 Hz loop).

Not modelled: wheel/chassis vertical dynamics (bounce, hops, airborne), collisions with obstacles (only the
terrain under the wheels), soil sinkage / bulldozing, steering scrub torque on the servos, motor heating,
sensor models except wheel odometry. See ../README.md.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import masq_params as MP                                              # noqa: E402
from terrain import Flat                                              # noqa: E402

G = 9.81
SX = np.array([1.0, 1.0, -1.0, -1.0])        # FL FR RL RR
SY = np.array([1.0, -1.0, 1.0, -1.0])
SIDE = np.array([0, 1, 0, 1])                # 0 = left, 1 = right


def _col(v, n):
    a = np.asarray(v, float)
    return np.full((n, 1), float(a)) if a.ndim == 0 else a.reshape(n, 1).astype(float).copy()


class MasqLite:
    def __init__(self, n_envs=1, dt=0.01, terrain=None, surface='default', variant=None, driver=None,
                 motor='dc', payload_kg=0.0, lift=0.0, width=0.0, c_rr=0.0, passes=2, load_filter_tau=0.0, seed=0,
                 driver_rev='common_gate', steer_servo='gz', grav_model='wheel'):
        self.N = N = int(n_envs); self.dt = float(dt); self.motor = motor; self.passes = int(passes)
        self.rng = np.random.default_rng(seed)
        rp = MP.robot_params(); self.rp = rp
        self.m_robot = rp['mass']; self.payload = _col(payload_kg, N)
        self.m = self.m_robot + self.payload
        self.Izz = rp['inertia'][2, 2] + self.payload * 0.05 ** 2        # payload ~ compact, at the centre
        self.cog_x = _col(rp['cog0'][0], N); self.cog_y = _col(rp['cog0'][1], N)
        self.cog_h0 = _col(rp['cog0'][2], N); self.cog_rise = rp['cog_rise_per_lift']
        self.Lh = rp['half_wheelbase']; self.Th0 = rp['half_track0']; self.r = rp['wheel_radius']
        self.ww = rp['wheel_width']; self.k = rp['k_susp']
        self.q_lo, self.q_hi = rp['susp_lo'], rp['susp_hi']
        self.F_nom = self.m_robot * G / 4.0                              # spring preload: sits at q = 0 unloaded
        self.Jw_wheel = rp['wheel_iyy']
        self.w_fric = rp['wheel_friction']; self.w_damp = rp['wheel_damping']
        self.c_rr = _col(c_rr, N)
        # driver (swerve_driver.py defaults)
        self.a_lin, self.a_ang, self.steer_rate, self.gate, self.margin = 0.6, 2.0, 2.7, 0.3, 0.1
        self.max_wheel = 15.0; self.steer_tau = 0.03; self.steer_vmax = rp['steer_vel']
        # lite2 (11 Dec): driver_rev 'common_gate' = swerve_driver.py as of 11 Dec 03:06 (what Gazebo and the robot run):
        # 50 Hz tick, one steering gate for all modules (any module > 0.3 rad off -> every wheel 0 AND the body ramp
        # frozen), per-module gating as fallback after common_gate_timeout 1.5 s, one cos(max error) factor otherwise.
        # 'legacy' = the earlier per-module gate evaluated every physics step (the lite1 port).
        self.driver_rev = driver_rev; self.drv_dt = 0.02; self.cg_timeout = 1.5
        # 'drvA' (12 Dec, swerve_driver.py steer_hysteresis true): the common gate of 'common_gate' plus
        # (a) a module whose commanded speed is below hold_speed (m/s) keeps its steering angle and its wheel gets the
        #     signed projection of its velocity on that heading (no re-steer for near-zero vectors);
        # (b) flip hysteresis: the solution on the module's current side is kept, clamped at the +-90 deg limit, while
        #     the required angle is at most flip_margin (rad) past the limit, for at most flip_persist (s) beyond
        #     limit_margin; that wheel is scaled by max(0, cos(clamp error)); after flip_persist the module flips;
        # (c) the clamp error is not a steering error: the common gate still sees only |target - measured|.
        #     flip_mode 'cos': the clamped wheel is scaled by max(0, cos(clamp error)) (it scrubs sideways by sin);
        #     'project': the body twist sent to the modules is projected (W-weighted least squares, as the driver's
        #     steer_stuck fault mode) so that every clamped module's velocity lies along its limit heading: no wheel
        #     scrubs, the robot does the nearest feasible twist and the planner corrects. Remaining clamp error: cos.
        self.hold_speed, self.flip_H, self.flip_T, self.flip_mode = 0.01, 0.70, 1.0, 'project'   # = swerve_driver.py defaults
        self.flip_L = math.hypot(self.Lh, self.Th0)                       # m, rotation weight (fault_turn_length)
        # (c) soft gate band (drvA only): while the largest steering error e is in (gate, gate_soft] every wheel gets
        # k = cos(e) (gate_soft - e) / (gate_soft - gate) instead of 0 (continuous with cos(e) below the gate); the
        # body ramp still waits and the 1.5 s fallback timer still runs; e > gate_soft = hard 0 as before.
        # hold_speed, flip_H, flip_T, gate_soft and flip_mode may also be per-env arrays of shape (N, 1).
        self.gate_soft = 0.61                     # rad (35 deg), = swerve_driver.py steer_gate_soft
        # steer_servo 'gz': gz_ros2_control position command = joint velocity command k (cmd - pos), k =
        # position_proportional_gain 0.1 x update rate 100 Hz = 10 /s, clipped at the joint velocity limit 3 rad/s
        # (Rubicon log: 16-19 deg lag behind the 2.7 rad/s slew -> k ~ 9-10 /s). 'lag30ms' = the lite1 first-order 30 ms.
        self.steer_servo = steer_servo; self.kp_steer = 10.0
        self.grav_model = grav_model     # 'wheel' (lite2, per-contact normal force) | 'plane' (lite1)
        self.gz_c = dict(tf=0.3, clip=3.0, inertial_ratio=0.5, floor=0.3, window=3.0, te=0.002)   # motor_model.yaml
        self.lift_rate = rp['lift_vel']; self.width_rate = rp['width_vel']
        self.kp_duty, self.ki_duty = 0.3, 3.0                          # wheel speed PI (duty per rad/s)
        self.kp_ideal, self.effort_ideal = 50.0, rp['wheel_effort']    # Gazebo velocity servo (stiff, 1.5 N m)
        self.v_eps, self.c_min = 0.005, 0.005     # low-speed slip floor (m/s): a stopped wheel is ~rigid, like WheelSlip
        self.acc_tau = 0.05
        # load_filter_tau > 0: Gazebo-compat (sim-to-sim) mode. The Gazebo motor model senses the wheel load through a
        # first-order filter (motor_model.yaml effort_filter_s 0.3 s, load_sharing common) while its velocity servo
        # carries the true load. Emulated by adding (static load now - filtered static load) to every motor's torque.
        # 0 (default) = physical: the motor sees its load at once (electrical L/R ~2 ms is far below dt).
        self.load_filter_tau = float(load_filter_tau)
        self.nscale = np.ones((N, 1))          # normal-load scale (A6 slope emulation: cos(theta) on flat ground)
        self.terrain = (terrain or Flat()).bind(N); self.ei = np.arange(N).reshape(N, 1)
        self.ymot = MP.motor_yaml(); self.presets = MP.grip_presets()
        self.set_motor(variant, driver)
        self.set_surface(surface)
        self._lift0, self._width0 = lift, width
        self.reset()

    # ------------------------------------------------------------------------------------------ configuration
    def set_motor(self, variant=None, driver=None, mask=None):
        """variant/driver: one name, or a list of N names (per env). mask: only these envs."""
        N = self.N; idx = np.arange(N) if mask is None else np.flatnonzero(mask)
        names_v = variant if isinstance(variant, (list, tuple)) else [variant] * N
        names_d = driver if isinstance(driver, (list, tuple)) else [driver] * N
        if not hasattr(self, 'Ko'):
            for a in ('Ko', 'Rt', 'eta', 'I0', 'drop', 'ilim', 'Jw', 'deff', 'backdrive', 'vnom', 'Rdrv'):
                setattr(self, a, np.zeros((N, 1)))
            self.mp = [None] * N
        cache = {}
        for i in idx:
            key = (names_v[i], names_d[i])
            if key not in cache: cache[key] = MP.motor_params(names_v[i], names_d[i], self.ymot)
            p = cache[key]; self.mp[i] = p
            self.Ko[i] = p['Ko']; self.Rt[i] = p['R_motor'] + p['R_drv']; self.Rdrv[i] = p['R_drv']
            self.eta[i] = p['eta']; self.I0[i] = p['I0']; self.drop[i] = p['drop']; self.ilim[i] = p['i_lim']
            self.Jw[i] = self.Jw_wheel + p['rotor_inertia'] * p['N'] ** 2; self.deff[i] = p['driver_eff']
            self.backdrive[i] = float(p['allow_backdrive']); self.vnom[i] = p['v_nom']
        b = self.mp[0]
        self.cells = b['cells']; self.cap = b['capacity_ah']; self.r0 = b['r0']; self.r1 = b['r1']; self.tau1 = b['tau1']
        self.ocv_soc = np.array(b['ocv_soc']); self.ocv_v = np.array(b['ocv_v']); self.cut_v = b['cutoff_v_cell'] * b['cells']
        self.p_elec = b['electronics_w']; self.servo = (b['servo_v'], b['servo_bec_eff'], b['servo_idle_a'], b['servo_stall_a'])
        self.lift_w = (b['lift_hold_w'], b['lift_moving_w']); self.width_w = b['width_moving_w']; self.soc0 = b['soc0']
        self.eta_scale = getattr(self, 'eta_scale', np.ones((N, 1)))

    def set_surface(self, surface, mask=None):
        """Grip preset name / dict, or a list of N of them (per env)."""
        N = self.N; idx = np.arange(N) if mask is None else np.flatnonzero(mask)
        if not hasattr(self, 'mu'):
            self.mu = np.ones((N, 1)); self.c_long = np.zeros((N, 1)); self.c_lat = np.zeros((N, 1))
        lst = surface if isinstance(surface, (list, tuple)) else [surface] * N
        for i in idx:
            p = lst[i] if isinstance(lst[i], dict) else self.presets[lst[i]]
            self.mu[i] = p['mu']; self.c_long[i] = p['c_long']; self.c_lat[i] = p['c_lat']

    # ------------------------------------------------------------------------------------------ state
    def reset(self, mask=None, x=0.0, y=0.0, yaw=0.0, soc=None, lift=None, width=None):
        N = self.N; full = mask is None
        if mask is None:
            mask = np.ones(N, bool)
            z4 = lambda: np.zeros((N, 4)); z3 = lambda: np.zeros((N, 3))
            self.pos = np.zeros((N, 2)); self.yaw = np.zeros(N); self.V = z3(); self.w = z4()
            self.delta = z4(); self.steer_cmd = z4(); self.v_ramp = z3(); self.integ = z4()
            self.lift = z4(); self.lift_t = z4(); self.width = np.zeros((N, 2)); self.width_t = np.zeros((N, 2))
            self.q = z4(); self.acc = np.zeros((N, 2)); self.Fz = np.full((N, 4), self.F_nom)
            self.soc = np.full((N, 1), self.soc0); self.v1 = np.zeros((N, 1)); self.cut = np.zeros(N, bool)
            self.vbat = np.zeros((N, 1)); self.ibat = np.zeros(N); self.t = np.zeros(N); self.t_low = np.zeros(N)
            self.tipped = np.zeros(N, bool); self.odom = np.zeros((N, 3)); self.energy_j = np.zeros(N)
            self.cmd = z3(); self.cmd_mode = 'twist'; self.mod_steer = z4(); self.mod_speed = z4()
            self.ext_force = z3(); self.ext_height = np.zeros((N, 1)); self.tl_now = z4(); self.tl_f = z4()
            self.w_req = z4(); self.fx = z4(); self.fy = z4(); self.slip = z4(); self.alpha = z4()
            self.i_motor = z4(); self.duty = z4(); self.margin_tip = np.ones(N); self.pitch = np.zeros(N)
            self.roll = np.zeros(N); self.z = np.zeros(N); self.lean = np.zeros((N, 2)); self.mu_w = np.ones((N, 4))
            self.cg_el = np.zeros((N, 1)); self.cg_on = np.zeros((N, 1), bool); self.spd_hold = z4(); self.drv_k = 0
            self.fl_t = z4(); self.fl_forced = np.zeros((N, 4), bool); self.drv_tgt = z4(); self.fallback_n = np.zeros(N, int)
        m = np.asarray(mask, bool)
        self.cg_el[m] = 0.0; self.cg_on[m] = False; self.spd_hold[m] = 0.0
        self.fl_t[m] = 0.0; self.fl_forced[m] = False; self.drv_tgt[m] = 0.0
        for a in ('V', 'w', 'delta', 'steer_cmd', 'v_ramp', 'integ', 'q', 'acc', 'ext_force', 'w_req', 'fx', 'fy',
                  'slip', 'alpha', 'i_motor', 'duty', 'cmd', 'mod_steer', 'mod_speed', 'odom', 'lean', 'v1', 'tl_now', 'tl_f'):
            getattr(self, a)[m] = 0.0
        self.pos[m, 0] = np.broadcast_to(np.asarray(x, float), (N,))[m]
        self.pos[m, 1] = np.broadcast_to(np.asarray(y, float), (N,))[m]
        self.yaw[m] = np.broadcast_to(np.asarray(yaw, float), (N,))[m]
        L = self._lift0 if lift is None else lift; W = self._width0 if width is None else width
        self.lift[m] = np.broadcast_to(np.asarray(L, float).reshape(-1, 1) if np.ndim(L) else L, (N, 4))[m]
        self.lift_t[m] = self.lift[m]
        self.width[m] = np.broadcast_to(np.asarray(W, float).reshape(-1, 1) if np.ndim(W) else W, (N, 2))[m]
        self.width_t[m] = self.width[m]
        s0 = self.soc0 if soc is None else soc
        self.soc[m, 0] = np.broadcast_to(np.asarray(s0, float), (N,))[m]
        self.Fz[m] = self.F_nom; self.cut[m] = False; self.t[m] = 0; self.t_low[m] = 0; self.tipped[m] = False
        self.energy_j[m] = 0; self.margin_tip[m] = 1.0
        self.vbat[m, 0] = self._ocv(self.soc[m, 0]) * self.cells
        self.odom[m, 0] = self.pos[m, 0]; self.odom[m, 1] = self.pos[m, 1]; self.odom[m, 2] = self.yaw[m]
        self._geometry(); self._attitude(iterations=3, mask=m)
        self.w_tgt = np.zeros((N, 4))
        if full or not hasattr(self, 'gzm'): self._gz_reset()
        else:
            for k_, v_ in self.gzm.items():
                if isinstance(v_, np.ndarray) and v_.shape == (N, 4): v_[m] = 0.0
            if self.gzm['w_c'] is not None: self.gzm['w_c'][m] = 0.0
            for h_ in self.gzm['acc_h']: h_[m] = 0.0

    def _ocv(self, soc):
        return np.interp(soc, self.ocv_soc, self.ocv_v)

    # ------------------------------------------------------------------------------------------ commands
    def set_twist(self, vx, vy=0.0, wz=0.0):
        """Body twist command (like /cmd_vel) for every env; arrays (N,) or scalars."""
        self.cmd_mode = 'twist'
        self.cmd[:, 0] = vx; self.cmd[:, 1] = vy; self.cmd[:, 2] = wz

    def set_modules(self, steer, speed):
        """Direct module commands: steering angles (N,4) rad and wheel speeds (N,4) rad/s (no driver logic)."""
        self.cmd_mode = 'module'; self.mod_steer[:] = steer; self.mod_speed[:] = speed

    def set_lift(self, h):
        self.lift_t[:] = np.clip(np.broadcast_to(np.asarray(h, float).reshape(-1, 1) if np.ndim(h) == 1 else h, (self.N, 4)),
                                 self.rp['lift_lo'], self.rp['lift_hi'])

    def set_width(self, w):
        self.width_t[:] = np.clip(np.broadcast_to(np.asarray(w, float).reshape(-1, 1) if np.ndim(w) == 1 else w, (self.N, 2)),
                                  self.rp['width_lo'], self.rp['width_hi'])

    # ------------------------------------------------------------------------------------------ pieces
    def _geometry(self):
        self.cx = np.broadcast_to(SX * self.Lh, (self.N, 4))
        self.cy = SY * (self.Th0 + self.width[:, SIDE])
        c, s = np.cos(self.yaw)[:, None], np.sin(self.yaw)[:, None]
        self.px = self.pos[:, :1] + c * self.cx - s * self.cy
        self.py = self.pos[:, 1:2] + s * self.cx + c * self.cy
        h, hx, hy = self.terrain.query(self.ei, self.px, self.py)
        self.h = h; self.gbx = c * hx + s * hy; self.gby = -s * hx + c * hy      # gradient in the body-yaw frame
        sf = self.terrain.surface(self.ei, self.px, self.py)
        if sf is None:
            self.mu_w = np.broadcast_to(self.mu, (self.N, 4)); self.cl_w = np.broadcast_to(self.c_long, (self.N, 4))
            self.ct_w = np.broadcast_to(self.c_lat, (self.N, 4))
        else:
            self.mu_w, self.cl_w, self.ct_w = sf

    @staticmethod
    def _plane(cx, cy, z):
        """LSQ plane z = z0 + a (x - xm) + b (y - ym) through the four corners; returns a, b, z0, residuals."""
        xm = cx.mean(1, keepdims=True); ym = cy.mean(1, keepdims=True); zm = z.mean(1, keepdims=True)
        dx = cx - xm; dy = cy - ym; dz = z - zm
        a = (dx * dz).sum(1, keepdims=True) / (dx * dx).sum(1, keepdims=True)
        b = (dy * dz).sum(1, keepdims=True) / (dy * dy).sum(1, keepdims=True)
        return a, b, zm, dz - a * dx - b * dy

    def _attitude(self, iterations=1, mask=None):
        """Quasi-static attitude and wheel loads from the terrain, lift, suspension and specific force."""
        N = self.N
        for _ in range(iterations):
            ag, bg, _, _ = self._plane(self.cx, self.cy, self.h)
            ab, bb, zb, _ = self._plane(self.cx, self.cy, self.h + self.lift - self.q)
            _, _, _, res = self._plane(self.cx, self.cy, self.h + self.lift)     # twist (diagonal) residual
            nrm = np.sqrt(1 + ag * ag + bg * bg); gn = G / nrm
            hcg = self.cog_h0 + self.cog_rise * self.lift.mean(1, keepdims=True)
            lx = ab - ag; ly = bb - bg                                          # spring / lift lean
            cxe = self.cog_x - hcg * lx; cye = self.cog_y - hcg * ly
            Ax = self.acc[:, :1] + G * ag / nrm; Ay = self.acc[:, 1:] + G * bg / nrm   # specific force (tangent)
            W = self.m * gn * self.nscale
            Tx = self.m * Ax * hcg - self.ext_force[:, :1] * self.ext_height
            Ty = self.m * Ay * hcg - self.ext_force[:, 1:2] * self.ext_height
            xp = cxe - Tx / W; yp = cye - Ty / W                               # CoG pressure point
            yL = self.cy[:, :1]; yR = self.cy[:, 1:2]
            FF = W * (self.Lh + xp) / (2 * self.Lh); FL = W * (yp - yR) / (yL - yR)
            fr = np.concatenate([FF, FF, W - FF, W - FF], 1); lr = np.concatenate([FL, W - FL, FL, W - FL], 1)
            Fz = fr * lr / W + self.k * res
            Fz = np.maximum(Fz, 0.0); Fz *= W / np.maximum(Fz.sum(1, keepdims=True), 1e-9)
            q = np.clip((Fz - self.F_nom) / self.k, self.q_lo, self.q_hi)
            if mask is None:
                self.Fz = Fz; self.q = q
            else:
                self.Fz[mask] = Fz[mask]; self.q[mask] = q[mask]
        ex = 0.5 * self.ww * np.abs(np.sin(self.delta)).mean(1, keepdims=True)
        ey = 0.5 * self.ww * np.abs(np.cos(self.delta)).mean(1, keepdims=True)
        mx = (self.Lh + ex - np.abs(xp)) / (self.Lh + ex)
        my = np.minimum(yL + ey - yp, yp - yR + ey) / ((yL - yR) / 2 + ey)
        self.margin_tip = np.minimum(mx, my)[:, 0]
        self.pitch = -np.arctan(ab[:, 0]); self.roll = np.arctan(bb[:, 0])         # REP-103: nose-up = negative
        self.z = zb[:, 0]; self.lean = np.concatenate([lx, ly], 1); self.gn = gn; self.ag = ag; self.bg = bg

    def _driver(self):
        """swerve_driver.py step (vectorised): returns steering targets and wheel speed requests."""
        dt = self.dt
        if self.cmd_mode == 'module':
            tgt = np.clip(self.mod_steer, -math.pi / 2, math.pi / 2); spd = self.mod_speed.copy()
            self.steer_cmd += np.clip(tgt - self.steer_cmd, -self.steer_rate * dt, self.steer_rate * dt)
            return spd
        if self.driver_rev in ('common_gate', 'drvA'):
            return self._driver_cg()
        d = self.cmd[:, :2] - self.v_ramp[:, :2]; dn = np.linalg.norm(d, axis=1, keepdims=True)
        lim = self.a_lin * dt; d = np.where(dn > lim, d * lim / np.maximum(dn, 1e-12), d)
        self.v_ramp[:, :2] += d
        self.v_ramp[:, 2] += np.clip(self.cmd[:, 2] - self.v_ramp[:, 2], -self.a_ang * dt, self.a_ang * dt)
        vx, vy, wz = self.v_ramp[:, :1], self.v_ramp[:, 1:2], self.v_ramp[:, 2:]
        wdot = np.clip((self.width_t - self.width) / 0.1, -self.width_rate, self.width_rate)
        wdot = np.where(np.abs(wdot) > 0.005, wdot, 0.0)
        mx = vx - wz * self.cy; my = vy + wz * self.cx + SY * wdot[:, SIDE]
        v = np.hypot(mx, my); a = np.arctan2(my, mx)
        alt = np.where(a > 0, a - math.pi, a + math.pi); lim = math.pi / 2
        ok1 = np.abs(a) <= lim + self.margin; ok2 = np.abs(alt) <= lim + self.margin
        c1 = np.clip(a, -lim, lim); c2 = np.clip(alt, -lim, lim); ref = self.delta
        pick2 = ok2 & (~ok1 | (np.abs(c2 - ref) < np.abs(c1 - ref)))
        tgt = np.where(pick2, c2, c1); v = np.where(pick2, -v, v)
        moving = np.abs(np.hypot(mx, my)) >= 1e-4
        tgt = np.where(moving, tgt, self.steer_cmd)
        step = self.steer_rate * dt
        self.steer_cmd = np.where(moving, self.steer_cmd + np.clip(tgt - self.steer_cmd, -step, step), self.steer_cmd)
        err = np.abs(tgt - self.delta)
        v = np.where(err > self.gate, 0.0, v * np.cos(err)); v = np.where(moving, v, 0.0)
        spd = v / self.r
        top = np.max(np.abs(spd), axis=1, keepdims=True)
        return np.where(top > self.max_wheel, spd * self.max_wheel / np.maximum(top, 1e-9), spd)

    def _drvA_pick(self, mx, my, dt, timers):
        lim = math.pi / 2; ref = self.delta
        vabs = np.hypot(mx, my); a = np.arctan2(my, mx); alt = np.where(a > 0, a - math.pi, a + math.pi)
        c1 = np.clip(a, -lim, lim); c2 = np.clip(alt, -lim, lim)
        moving = vabs >= np.maximum(self.hold_speed, 1e-4)

        def pick(win):
            ok1 = np.abs(a) <= lim + win; ok2 = np.abs(alt) <= lim + win
            p2 = ok2 & (~ok1 | (np.abs(c2 - ref) < np.abs(c1 - ref)))
            return np.where(p2, c2, c1), np.where(p2, alt, a), np.where(p2, -vabs, vabs)
        # (b) the current side may be up to flip_H past the limit; a forced module (flip_persist expired) uses the old
        # limit_margin window until its swing is done
        tgt, raw, v = pick(np.where(self.fl_forced, self.margin, self.flip_H))
        if timers:
            over = moving & (np.abs(raw - tgt) > self.margin)
            self.fl_t = np.where(over, self.fl_t + dt, 0.0)
            force = over & (self.fl_t > self.flip_T)
            if force.any():
                tm, rm, vm = pick(self.margin)
                tgt = np.where(force, tm, tgt); raw = np.where(force, rm, raw); v = np.where(force, vm, v)
                self.fl_forced = self.fl_forced | force; self.fl_t = np.where(force, 0.0, self.fl_t)
        return tgt, raw, v, vabs, moving

    def _drvA(self, vx, vy, wz, wdot, mx, my, dt):
        """drvA module selection (see __init__); returns steering targets, signed module speeds (m/s), moving mask."""
        tgt, raw, v, vabs, moving = self._drvA_pick(mx, my, dt, True)
        clamped = moving & (np.abs(raw - tgt) > 1e-3)
        projm = np.broadcast_to(np.asarray(self.flip_mode) == 'project', (self.N, 1)).reshape(self.N, 1)  # per env ok
        clamped = clamped & projm
        if clamped.any():
            T0 = np.concatenate([vx, vy, wz], 1); Wi = np.array([1.0, 1.0, 1.0 / self.flip_L ** 2])
            mx = mx.copy(); my = my.copy()
            for j in np.flatnonzero(clamped.any(1)):
                ks = np.flatnonzero(clamped[j]); ph = tgt[j, ks]
                A = np.stack([-np.sin(ph), np.cos(ph), np.sin(ph) * self.cy[j, ks] + np.cos(ph) * self.cx[j, ks]], 1)
                b = -np.cos(ph) * SY[ks] * wdot[j, SIDE[ks]]
                lam = np.linalg.pinv((A * Wi) @ A.T) @ (A @ T0[j] - b)
                t = T0[j] - Wi * (A.T @ lam)
                mx[j] = t[0] - t[2] * self.cy[j]; my[j] = t[1] + t[2] * self.cx[j] + SY * wdot[j, SIDE]
            t2, r2, v2, va2, mv2 = self._drvA_pick(mx, my, dt, False)
            # projected modules keep their clamped heading; their speed = the new velocity along it (exact)
            vproj = mx * np.cos(tgt) + my * np.sin(tgt)
            tgt = np.where(clamped, tgt, t2); raw = np.where(clamped, tgt, r2)
            v = np.where(clamped, vproj, v2); vabs = va2; moving = np.where(clamped, True, mv2)
        v = v * np.maximum(np.cos(raw - tgt), 0.0)              # remaining clamp error: this wheel only (cosine)
        # (a) below hold_speed: steering held, wheel = signed projection of the module velocity on its heading
        hold_v = mx * np.cos(self.delta) + my * np.sin(self.delta)
        v = np.where(moving, v, np.where(vabs >= 1e-4, hold_v, 0.0))
        self.fl_forced = self.fl_forced & ~(moving & (np.abs(tgt - self.delta) <= self.gate))   # swing done
        tgt = np.where(moving, tgt, self.steer_cmd)
        return tgt, v, moving

    def _driver_cg(self):
        """swerve_driver.py step() as of 11 Dec (common_steer_gate true, the default): runs every drv_dt (50 Hz timer),
        the outputs are held in between. Measured steering angle = self.delta."""
        self.drv_k += 1
        nd = max(1, int(round(self.drv_dt / self.dt)))
        if (self.drv_k - 1) % nd:
            return self.spd_hold
        dt = nd * self.dt
        v_prev = self.v_ramp.copy()
        d = self.cmd[:, :2] - self.v_ramp[:, :2]; dn = np.linalg.norm(d, axis=1, keepdims=True)
        lim = self.a_lin * dt; d = np.where(dn > lim, d * lim / np.maximum(dn, 1e-12), d)
        self.v_ramp[:, :2] += d
        self.v_ramp[:, 2] += np.clip(self.cmd[:, 2] - self.v_ramp[:, 2], -self.a_ang * dt, self.a_ang * dt)
        vx, vy, wz = self.v_ramp[:, :1], self.v_ramp[:, 1:2], self.v_ramp[:, 2:]
        wdot = np.clip((self.width_t - self.width) / 0.1, -self.width_rate, self.width_rate)
        wdot = np.where(np.abs(wdot) > 0.005, wdot, 0.0)
        mx = vx - wz * self.cy; my = vy + wz * self.cx + SY * wdot[:, SIDE]
        v = np.hypot(mx, my); a = np.arctan2(my, mx)
        alt = np.where(a > 0, a - math.pi, a + math.pi); lim = math.pi / 2
        ok1 = np.abs(a) <= lim + self.margin; ok2 = np.abs(alt) <= lim + self.margin
        c1 = np.clip(a, -lim, lim); c2 = np.clip(alt, -lim, lim); ref = self.delta
        pick2 = ok2 & (~ok1 | (np.abs(c2 - ref) < np.abs(c1 - ref)))
        tgt = np.where(pick2, c2, c1); v = np.where(pick2, -v, v)
        moving = np.abs(np.hypot(mx, my)) >= 1e-4
        if self.driver_rev == 'drvA':
            tgt, v, moving = self._drvA(vx, vy, wz, wdot, mx, my, dt)
        self.drv_tgt = np.where(moving, tgt, self.drv_tgt)          # chosen steering target (diagnostics)
        step = self.steer_rate * dt
        self.steer_cmd = np.where(moving, self.steer_cmd + np.clip(tgt - self.steer_cmd, -step, step), self.steer_cmd)
        err = np.where(moving, np.abs(tgt - self.delta), 0.0)
        v = np.where(moving | (self.driver_rev == 'drvA'), v, 0.0)
        anym = moving.any(1, keepdims=True); emax = err.max(1, keepdims=True)
        gated = anym & (emax > self.gate)
        self.cg_el = np.where(gated, np.where(self.cg_on, self.cg_el + dt, 0.0), 0.0); self.cg_on = gated
        hold = gated & (self.cg_el <= self.cg_timeout + 1e-9)
        fallback = gated & ~hold
        self.fallback_n += (fallback & (self.cg_el - dt <= self.cg_timeout + 1e-9))[:, 0]
        if self.driver_rev == 'drvA':
            gs = np.maximum(self.gate_soft, self.gate + 1e-9)
            ksoft = np.cos(emax) * np.clip((gs - emax) / (gs - self.gate), 0.0, 1.0)
            v = np.where(hold, v * ksoft, np.where(fallback, np.where(err > self.gate, 0.0, v * np.cos(err)),
                                                   np.where(moving, v * np.cos(emax), v)))   # held modules: not in the gate
        else:
            v = np.where(hold, 0.0, np.where(fallback, np.where(err > self.gate, 0.0, v * np.cos(err)), v * np.cos(emax)))
        self.v_ramp = np.where(hold, v_prev, self.v_ramp)
        spd = v / self.r
        top = np.max(np.abs(spd), axis=1, keepdims=True)
        self.spd_hold = np.where(top > self.max_wheel, spd * self.max_wheel / np.maximum(top, 1e-9), spd)
        return self.spd_hold

    # ------------------------------------------------------------------------------------------ step
    def step(self, n=1):
        for _ in range(n):
            self._step()

    def _motor_lin(self, we, Fz, first=False):
        """Wheel drive torque tau(we) and its slope b = -dtau/dw at wheel speed `we` (N,4)."""
        r = self.r
        if self.motor in ('ideal', 'gz'):
            # Gazebo velocity servo: stiff speed tracking up to the joint effort limit (1.5 N m). First pass assumes
            # it is not saturated; later passes use the active set at the predicted speed.
            raw = self.kp_ideal * (self.w_tgt - we)
            uns = np.ones_like(we, bool) if first else (np.abs(raw) < self.effort_ideal)
            tau = np.where(uns, raw, np.clip(raw, -self.effort_ideal, self.effort_ideal))
            b = np.where(uns, self.kp_ideal, 0.0) + self.w_damp
            return tau - self.w_damp * we - self.w_fric * np.tanh(we / 0.05), b, b
        Vb = np.where(self.cut[:, None], 0.0, self.vbat)
        Ko, R, eta = self.Ko, self.Rt, self.eta * self.eta_scale
        ff = (self.w_req * Ko + self.I0 * R * np.tanh(self.w_req / 0.5)) / np.maximum(Vb, 1.0)
        raw = ff + self.kp_duty * (self.w_req - we) + self.integ
        duty = np.clip(raw, -1.0, 1.0); unsat = np.abs(raw) < 1.0
        Va = duty * Vb; Vm = np.sign(Va) * np.maximum(np.abs(Va) - self.drop, 0.0)
        I = (Vm - Ko * we) / R; Isat = np.abs(I) > self.ilim; I = np.clip(I, -self.ilim, self.ilim)
        # Gearbox: the motor line gives eta Ko I at the output (motoring, the datasheet stall torque). When the load
        # back-drives the gearbox the output holds up to Ko I / eta: the extra (1/eta - eta) Ko |I| is gear friction,
        # modelled as an implicit regularised Coulomb damper that only ever resists motion (it can stop the wheel but
        # never drive it), active when the wheel turns against the motor or stands still (regularised below w_reg).
        tau = eta * Ko * I - eta * Ko * self.I0 * np.tanh(we / 0.5) - self.c_rr * Fz * r * np.tanh(we / 0.5)
        if self.load_filter_tau > 0: tau = tau + (self.tl_now - self.tl_f)     # Gazebo-compat lagged load sensing
        dVdw = np.where(unsat, self.kp_duty * Vb, 0.0) * (np.abs(Va) > self.drop)
        b = np.where(Isat, 0.0, eta * Ko * (Ko + dVdw) / R)
        w_reg = 0.02
        g = (np.sign(I) * we <= 1e-4) * (self.backdrive <= 0)           # wheel stopped or turning against the motor
        b_f = g * (1.0 / eta - eta) * Ko * np.abs(I) / np.maximum(np.abs(we), w_reg)
        self.duty = duty; self.i_motor = I; self._unsat = unsat; self._Va = Va; self._Vm = Vm
        return tau, b + b_f, b       # total slope (incl. the friction damper) and the slope of the linearised line

    def _gz_reset(self):
        N = self.N; z = lambda: np.zeros((N, 4))
        mveh = self.m * self.r ** 2 / 4.0
        self.gzm = dict(w_c=None, w_out=z(), eff=z(), eff_f=z(), acc_f=z(), acc_h=[z(), z()],
                        Jveh=mveh + self.Jw_wheel, Jtot=mveh + self.Jw)

    def _gz_motor(self):
        """motor='gz' (Gazebo-compat, lite2): port of motor_model.py's DRIVE path (load_sharing common, effort_filter_s
        0.3, inertial_effort_ratio 0.5, effort_delay_steps 2, ratio_preserving_limit, drive_floor_margin 0.3,
        track_window 3, allow_backdrive false, no thermal drift). It turns the driver's wheel requests into the speed
        command of the rigid 1.5 N m wheel velocity servo, from the 0.3 s low-passed MEAN wheel effort: a single wheel
        meeting a bump / terrace is pushed over it by the servo (up to 1.5 N m) unless the 4-wheel mean load stays above
        the motor line long enough. This is how Gazebo moves; motor='dc' (default) is the physical per-wheel motor."""
        c = self.gz_c; g = self.gzm; dt = self.dt; wm_meas = self.w; req = self.w_req
        if g['w_c'] is None: g['w_c'] = wm_meas.copy(); g['w_out'] = wm_meas.copy()
        a = dt / (c['tf'] + dt)
        g['eff_f'] += a * (np.clip(g['eff'], -c['clip'], c['clip']) - g['eff_f'])
        g['acc_f'] += a * (g['acc_h'][0] - g['acc_f'])
        Ko, R, eta, I0, ilim = self.Ko, self.Rt, self.eta * self.eta_scale, self.I0, self.ilim
        Vb = np.where(self.cut[:, None], 0.0, self.vbat); V = np.maximum(Vb - self.drop, 0.0)
        s = np.where(req > 1e-6, 1.0, np.where(req < -1e-6, -1.0, np.where(g['w_c'] >= 0, 1.0, -1.0)))
        cm = (s * g['eff_f']).mean(1, keepdims=True)
        tl = cm - s * c['inertial_ratio'] * g['Jveh'] * g['acc_f']
        wc = s * g['w_c']; rq = np.abs(req); wm = s * wm_meas
        fr = lambda w_: I0 * np.tanh(w_ / 0.5)
        tau_av = Ko * eta * (np.clip((V - Ko * wc) / R, -ilim, ilim) - fr(wc))
        tau_brk = Ko * (-np.clip((-V - Ko * wc) / R, -ilim, ilim) + fr(wc))
        up = np.minimum(rq, wc + (tau_av - tl) / g['Jtot'] * dt)
        floor = np.maximum(wm - c['floor'], 0.0)
        up = np.where(rq >= floor, np.minimum(rq, np.maximum(up, floor)), up)
        dn = np.maximum(rq, wc - np.maximum((tau_brk + tl) / g['Jtot'], 0.0) * dt)
        wb = np.where(rq >= wc, up, dn)
        win = lambda x: np.clip(x, wm - c['window'], wm + c['window'])
        # ratio-preserving cap: moving wheels with unequal requests -> all capped at the smallest reachable fraction
        mv = rq > 0.05; nmv = mv.sum(1, keepdims=True)
        spread = np.where(mv, rq, -np.inf).max(1, keepdims=True) - np.where(mv, rq, np.inf).min(1, keepdims=True)
        frac = np.where(mv, np.clip(win(wb) / np.maximum(rq, 1e-9), 0.0, 1.0), 1.0).min(1, keepdims=True)
        capon = (nmv >= 2) & (spread >= 1e-6) & (frac < 1.0 - 1e-9) & mv
        wb = np.where(capon & (rq > 0) & (wb <= rq), np.minimum(wb, rq * frac), wb)
        g['w_c'] = s * win(wb)
        prev = g['w_out']; g['w_out'] = prev + dt / (c['te'] + dt) * (g['w_c'] - prev)
        g['acc_h'] = [g['acc_h'][1], (g['w_out'] - prev) / dt]
        return g['w_out'].copy()

    def _step(self):
        N, dt, r = self.N, self.dt, self.r
        alive = ~self.tipped
        # ---- driver, steering servo, lift / width actuators
        self.w_req = self._driver() * alive[:, None]
        self.w_tgt = self._gz_motor() if self.motor == 'gz' else self.w_req
        if self.steer_servo == 'gz':
            dd = (self.steer_cmd - self.delta) * min(1.0, self.kp_steer * dt)
        else:
            dd = (self.steer_cmd - self.delta) * min(1.0, dt / self.steer_tau)
        sdot = np.clip(dd, -self.steer_vmax * dt, self.steer_vmax * dt)
        self.delta = self.delta + sdot
        dl = np.clip(self.lift_t - self.lift, -self.lift_rate * dt, self.lift_rate * dt); self.lift = self.lift + dl
        dw = np.clip(self.width_t - self.width, -self.width_rate * dt, self.width_rate * dt); self.width = self.width + dw
        # ---- terrain under the wheels, attitude and loads (quasi-static)
        self._geometry(); self._attitude(1)
        Fz = self.Fz
        c, s = np.cos(self.delta), np.sin(self.delta)
        ge = self.gbx * c + self.gby * s; gl = -self.gbx * s + self.gby * c
        sxf = np.sqrt(1 + ge * ge); syf = np.sqrt(1 + gl * gl)
        # wheel Jacobians (contact velocity along heading e / lateral n per body twist V = (vx, vy, wz))
        Je = (c, s, -c * self.cy + s * self.cx)                                # rows of (N,4) arrays
        Jn = (-s, c, s * self.cy + c * self.cx)
        dot = lambda J, X: J[0] * X[:, :1] + J[1] * X[:, 1:2] + J[2] * X[:, 2:3]
        V = self.V; w = self.w
        # ---- implicit solve. Pass 1 linearises the motor / servo and the secant tyre gains at the current state;
        # further passes re-linearise at the predicted state (active set for the duty / torque / current limits,
        # Picard update of the tyre gains). This removes the 2-cycles explicit saturation decisions cause with the
        # tiny wheel inertia.
        Vp, wp = V, w; cl = np.maximum(self.cl_w, self.c_min); ct = np.maximum(self.ct_w, self.c_min)
        if self.grav_model == 'wheel':
            # lite2: gravity enters through each contact's normal force. Its part along the terrain plane (the
            # four-contact LSQ plane ag, bg) is the lite1 plane term; on top, a wheel whose local gradient differs
            # from that plane (bump, kerb edge, board kink) gets -Fz_i (grad h_i - plane gradient), applied at the
            # wheel (force + yaw moment). A wheel climbing a 1 cm bump now meets ~m g/4 x its local gradient (~30 N)
            # instead of the ~1 deg change of the plane. A uniform incline gives exactly lite1 (normal forces make no
            # yaw moment about the plane normal).
            nb = np.sqrt(1 + self.ag ** 2 + self.bg ** 2)
            Fg = -self.m * G / (1 + self.ag ** 2 + self.bg ** 2)
            Fgx = -Fz * (self.gbx - self.ag) / nb; Fgy = -Fz * (self.gby - self.bg) / nb
            gx = (Fg * self.ag)[:, 0] + Fgx.sum(1); gy = (Fg * self.bg)[:, 0] + Fgy.sum(1)
            gm = (self.cx * Fgy - self.cy * Fgx).sum(1)
        else:                                            # 'plane' (lite1): body-plane gravity only
            Fg = -self.m * G / (1 + self.ag ** 2 + self.bg ** 2)
            gx = (Fg * self.ag)[:, 0]; gy = (Fg * self.bg)[:, 0]; gm = 0.0
        rhs0 = np.empty((N, 3))
        rhs0[:, 0] = self.m[:, 0] * (V[:, 0] / dt + V[:, 2] * V[:, 1]) + gx + self.ext_force[:, 0]
        rhs0[:, 1] = self.m[:, 0] * (V[:, 1] / dt - V[:, 2] * V[:, 0]) + gy + self.ext_force[:, 1]
        rhs0[:, 2] = self.Izz[:, 0] * V[:, 2] / dt + gm + self.ext_force[:, 2]
        for it in range(max(1, self.passes)):
            tau, b, b_lin = self._motor_lin(wp, Fz, first=(it == 0))
            a = (tau + b_lin * wp) * alive[:, None]
            u = sxf * dot(Je, Vp); lat = syf * dot(Jn, Vp)
            vden = np.maximum(np.maximum(np.abs(u), np.abs(r * wp)), self.v_eps)
            kx = Fz / (cl * vden); ky = Fz / (ct * vden)
            fxl = kx * (r * wp - u); fyl = -ky * lat
            sc = np.minimum(1.0, self.mu_w * Fz / np.maximum(np.hypot(fxl, fyl), 1e-9))
            kx = kx * sc; ky = ky * sc
            Dw = self.Jw / dt + b + r * r * kx
            kxe = kx * (self.Jw / dt + b) / Dw
            Rw = self.Jw / dt * w + a
            # 3x3 symmetric system A V' = rhs, assembled and solved in closed form (no einsum / LAPACK overhead)
            A = [[None] * 3 for _ in range(3)]
            for i in range(3):
                for j in range(i, 3):
                    A[i][j] = A[j][i] = (kxe * Je[i] * Je[j] + ky * Jn[i] * Jn[j]).sum(1)
            A[0][0] = A[0][0] + self.m[:, 0] / dt; A[1][1] = A[1][1] + self.m[:, 0] / dt; A[2][2] = A[2][2] + self.Izz[:, 0] / dt
            g_ = kx * r * Rw / (sxf * Dw)
            b0 = rhs0[:, 0] + (g_ * Je[0]).sum(1); b1 = rhs0[:, 1] + (g_ * Je[1]).sum(1); b2 = rhs0[:, 2] + (g_ * Je[2]).sum(1)
            c00 = A[1][1] * A[2][2] - A[1][2] * A[1][2]; c01 = A[0][2] * A[1][2] - A[0][1] * A[2][2]
            c02 = A[0][1] * A[1][2] - A[0][2] * A[1][1]; c11 = A[0][0] * A[2][2] - A[0][2] * A[0][2]
            c12 = A[0][1] * A[0][2] - A[0][0] * A[1][2]; c22 = A[0][0] * A[1][1] - A[0][1] * A[0][1]
            det = A[0][0] * c00 + A[0][1] * c01 + A[0][2] * c02
            Vp = np.stack([c00 * b0 + c01 * b1 + c02 * b2, c01 * b0 + c11 * b1 + c12 * b2, c02 * b0 + c12 * b1 + c22 * b2], 1) / det[:, None]
            wp = (Rw + r * kx * sxf * dot(Je, Vp)) / Dw
        if self.motor == 'dc':                          # controller state update with the final speed
            e = self.w_req - wp
            self.integ = np.where(self._unsat, self.integ + self.ki_duty * e * dt, self.integ)
        Vn = np.where(alive[:, None], Vp, 0.0); wn = np.where(alive[:, None], wp, 0.0)
        # ---- outputs: tyre forces / slips at the new state
        u = sxf * dot(Je, Vn); lat = syf * dot(Jn, Vn)
        self.fx = kx * (r * wn - u); self.fy = -ky * lat
        den = np.maximum(np.maximum(np.abs(u), np.abs(r * wn)), self.v_eps)
        self.slip = (r * wn - u) / den; self.alpha = np.arctan2(lat, np.maximum(np.abs(u), self.v_eps))
        # ---- body acceleration (body-yaw axes, low-passed) for the next load transfer
        accn = np.stack([(Vn[:, 0] - V[:, 0]) / dt - V[:, 2] * V[:, 1], (Vn[:, 1] - V[:, 1]) / dt + V[:, 2] * V[:, 0]], 1)
        self.acc += (accn - self.acc) * min(1.0, dt / self.acc_tau)
        self.V, self.w = Vn, wn
        if self.load_filter_tau > 0:     # common wheel load as the gz motor model senses it
            al = self.acc[:, :1] * c + self.acc[:, 1:] * s          # gz: tau_L = effort - inertial_effort_ratio (0.5) J a
            d_ = np.where(self.w_req < 0, -1.0, 1.0)                 # gz load_sharing 'common': one magnitude, per-wheel sign
            self.tl_now = (r * (self.fx - 0.5 * self.m * al / 4.0) * d_).mean(1, keepdims=True) * d_
            self.tl_f += (self.tl_now - self.tl_f) * dt / (self.load_filter_tau + dt)
        # ---- pose
        cy_, sy_ = np.cos(self.yaw), np.sin(self.yaw)
        self.pos[:, 0] += (cy_ * Vn[:, 0] - sy_ * Vn[:, 1]) * dt
        self.pos[:, 1] += (sy_ * Vn[:, 0] + cy_ * Vn[:, 1]) * dt
        self.yaw = self.yaw + Vn[:, 2] * dt
        # ---- wheel odometry (least-squares twist from module velocities)
        mvx = wn * r * c; mvy = wn * r * s
        ovx = mvx.mean(1); ovy = mvy.mean(1)
        owz = (self.cx * mvy - self.cy * mvx).sum(1) / (self.cx ** 2 + self.cy ** 2).sum(1)
        co, so = np.cos(self.odom[:, 2]), np.sin(self.odom[:, 2])
        self.odom[:, 0] += (co * ovx - so * ovy) * dt; self.odom[:, 1] += (so * ovx + co * ovy) * dt
        self.odom[:, 2] += owz * dt
        # ---- battery
        if self.motor == 'gz':                       # joint effort as the gz motor model reads it (next step)
            eff = np.clip(self.kp_ideal * (self.w_tgt - wn), -self.effort_ideal, self.effort_ideal)
            self.gzm['eff'] = eff - self.gz_c['inertial_ratio'] * self.gzm['Jveh'] * (wn - w) / dt
        if self.motor == 'dc':
            Vm, Va = self._Vm, self._Va
            I = np.clip((Vm - self.Ko * wn) / self.Rt, -self.ilim, self.ilim); self.i_motor = I
            p = (np.abs(Vm) + np.where(np.abs(Va) > 0, self.drop, 0.0) * (np.abs(Vm) > 0)) * np.abs(I) * np.sign(Vm * I + 1e-12)
            p_w = np.where(p > 0, p / self.deff, 0.0).sum(1)
        else:
            p_w = np.maximum(self.fx * r * wn, 0).sum(1) / 0.5        # nominal: no electrical model
        sv, sbec, sidle, sstall = self.servo
        i_servo = 4 * sidle + sstall * np.clip(np.abs(sdot / dt) / self.steer_vmax, 0, 1).sum(1) * 0.25
        p_srv = sv * i_servo / sbec
        p_lift = np.where(np.abs(dl / dt) > 5e-4, self.lift_w[1], self.lift_w[0]).sum(1)
        p_lift += np.where(np.any(np.abs(dw / dt) > 5e-4, axis=1), self.width_w, 0.0)
        p_tot = np.where(self.cut, 0.0, p_w + self.p_elec + p_srv + p_lift)
        vb = np.maximum(self.vbat[:, 0], 1.0); i_b = p_tot / vb; self.ibat = i_b
        self.v1[:, 0] += dt / (self.tau1 + dt) * (i_b * self.r1 - self.v1[:, 0])
        self.soc[:, 0] = np.maximum(self.soc[:, 0] - i_b * dt / (3600 * self.cap), 0.0)
        self.vbat[:, 0] = np.maximum(self._ocv(self.soc[:, 0]) * self.cells - i_b * self.r0 - self.v1[:, 0], 0.0)
        low = self.vbat[:, 0] < self.cut_v; self.t_low = np.where(low, self.t_low + dt, 0.0)
        self.cut |= self.t_low > 1.0
        self.energy_j += p_tot * dt
        # ---- tip-over latch
        self.tipped |= self.margin_tip < 0
        self.t += dt

    # ------------------------------------------------------------------------------------------ helpers
    def static_tip_angle(self, direction='roll_right', lift=0.0, width=0.0, steer=0.0, iters=40):
        """Static tip angle (deg) on a uniform incline, wheels held (no sliding), spring-aware, by bisection.
        Uses env 0's parameters. direction: roll_right / roll_left / pitch_fwd / pitch_back."""
        from terrain import Incline
        lo, hi = 0.0, 80.0; keep = self.terrain
        for _ in range(iters):
            mid = 0.5 * (lo + hi); a = math.radians(mid)
            ax = {'pitch_fwd': -a, 'pitch_back': a}.get(direction, 0.0)       # nose-down slope = pitch_fwd
            ay = {'roll_right': a, 'roll_left': -a}.get(direction, 0.0)      # left side up = tips to the right
            self.terrain = Incline(ax, ay).bind(self.N)
            self.reset(lift=lift, width=width); self.delta[:] = steer; self.steer_cmd[:] = steer
            self.q[:] = 0.0; self._geometry(); self._attitude(iterations=30)
            if self.margin_tip[0] < 0: hi = mid
            else: lo = mid
        self.terrain = keep; self.reset()
        return 0.5 * (lo + hi)

    def obs_dict(self):
        return dict(x=self.pos[:, 0].copy(), y=self.pos[:, 1].copy(), yaw=self.yaw.copy(), V=self.V.copy(),
                    pitch=self.pitch.copy(), roll=self.roll.copy(), z=self.z.copy(), delta=self.delta.copy(),
                    w=self.w.copy(), Fz=self.Fz.copy(), slip=self.slip.copy(), vbat=self.vbat[:, 0].copy(),
                    ibat=self.ibat.copy(), tip_margin=self.margin_tip.copy(), tipped=self.tipped.copy())


if __name__ == '__main__':
    sim = MasqLite(4, surface='asphalt')
    sim.set_twist(np.array([0.3, 0.0, 0.0, 0.2]), np.array([0.0, 0.3, 0.0, 0.0]), np.array([0.0, 0.0, 0.8, 0.0]))
    sim.step(300)
    np.set_printoptions(precision=3, suppress=True)
    print('pos', sim.pos, '\nyaw', sim.yaw, '\nV', sim.V, '\nw', sim.w, '\ndelta', sim.delta, '\nFz', sim.Fz,
          '\nvbat', sim.vbat[:, 0], 'ibat', sim.ibat)
