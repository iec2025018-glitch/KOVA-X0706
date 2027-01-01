#!/usr/bin/env python3
"""Active posture for masqiller using the four corner lifts (lead screws).

Two slow integral loops write /lift_controller/commands (FL, FR, RL, RR):

1. Load balance (twist mode): on uneven ground a 4-wheel body rests on one diagonal pair, so those two
   springs bottom out while the other two hang. The diagonal difference of spring compression
       d = (s_FL + s_RR - s_FR - s_RL) / 4
   is driven to zero by shortening the overloaded diagonal and lengthening the other one. This is the
   single degree of freedom that redistributes load without moving the body (cf. SherpaTT force
   distribution, Cordes et al. IROS 2017).
2. Body levelling (optional, level_body): IMU roll and pitch are driven toward zero by tilting the lift
   plane, which moves the centre of gravity back over the support polygon on slopes.

The common (heave) part is the ride height from /ride_height (default base_height = 0, the normal ride
height). Corrections only ever RAISE corners above that (the lighter diagonal, the downhill side), so the
body is never lifted more than needed and the centre of gravity stays low; no corner ever goes below the
ride height. Every corner command is clamped to the lift travel 0..0.080 m with anti-windup.

Speed schedule (from /cmd_vel; the lifts are slow, 8 mm/s with the DC motors and 12 mm/s with the old steppers, so this is a slow posture loop):
  rest   |cmd| <= still_speed                       full gains, raw IMU tilt (unchanged behaviour)
  drive  still_speed < |v| <= drive_level_speed     gains x drive_gain_scale, low-passed tilt and spring
         and |wz| <= drive_max_yaw_rate              diagonal (drive_tilt_tau), wider deadbands, starts
                                                     drive_start_delay s after entering the band
  hold   faster, spinning in place, or turning hard  lifts frozen (adapting under way rolled v1 over)
Always frozen while the chassis width is changing (width_hold) and, in the drive band, for guard_hold_s
after |roll| or |pitch| > guard_tilt_deg or a tilt rate > guard_tilt_rate_deg_s.
drive_level_speed <= still_speed gives the old behaviour (hold whenever moving).

Subscribes : /joint_states, /imu/data, /ride_height (std_msgs/Float64), /cmd_vel, /track_width_offset
Publishes  : /lift_controller/commands (std_msgs/Float64MultiArray), /corner_leveler/mode (std_msgs/String)

Opt-in load-balancing extensions (12 Dec 2026, ~/swerve_metrics/research/load_balancing/ANALYSIS.md). Every default
below reproduces the behaviour above exactly; launch profile `leveler_profile:=load_balance` switches them on.
  imu_topic      ('/imu/data')  e.g. /imu/data_fused (triple-IMU fusion, which carries no orientation)
  tilt_source    orientation | accel | auto: roll/pitch from the quaternion, from the low-passed accelerometer
                 (gravity direction, accel_tau; valid for this slow posture loop), or orientation when the message
                 has one (orientation_covariance[0] != -1) and accel otherwise
  load_mode      spring | load: twist loop on the spring diagonal (m) or on the per-wheel load estimate
                 N_i = k (s_i - s_ref) (+ lift-joint effort when a spring is on a stop and lift_effort_load), as the
                 dimensionless diagonal e_d = (N_FL + N_RR - N_FR - N_RL) / sum N
  lean_mode      level | centre: IMU levelling only, or levelling plus a slow trim of the roll/pitch targets that
                 moves the gravity line to the centre of the wheel polygon (lateral / longitudinal load moments
                 e_y, e_x -> 0): equal wheel loads (traction) with an off-centre CoG on gentle ground. Clamped to +-centre_max_deg, no wind-up at the stops.
                 Only below centre_max_slope_deg (8) of ground tilt: on a slope, equal loads cost tip margin (the
                 downhill edge sits lower), so there the trim decays and the attitude loop alone sets the posture.
                 margin = centre + travel allocation: when the lift travel is used up (e.g. a diagonal slope), lean
                 is moved from the axis with the larger tip margin to the smaller one (margins estimated as
                 atan(d/h) - |tilt| per axis, d = half track or half wheelbase) instead of splitting it evenly.
                 Static model: +6 deg of margin for the mid track on a 20 deg diagonal slope.
  traction_mode  false | true: /terrain/wheel_states (masqiller_recovery) SLIPPING / STUCK on a wheel moves the twist
                 setpoint so that wheel and its diagonal partner carry more load (traction_shift of the total in
                 load mode, traction_shift_m of spring diagonal in spring mode), held traction_hold_s after the flag.
  yaw_feedforward false | true: while the body yaws (gyro z > 0.05 rad/s), rotate the lean plane by the same angle
                 in the opposite sense so the posture stays fixed in the world, in every band except hold_width. Without
                 it a spin on a side slope carries the levelled posture round: after 180 deg the raised side is the
                 uphill one (static model: a narrow robot levelled on 15-20 deg tips). The corners still move at most
                 8 mm/s (DC lifts; 12 mm/s steppers), so spins on slopes must also be slow (ANALYSIS.md: about 0.2 rad/s narrow).
  width_hint     false | true: publish /corner_leveler/width_hint (Float64, width offset) = narrowest track whose
                 static safe side slope (tip - 10 deg reserve, with leaning) covers the estimated ground roll;
                 width_command also publishes it on /track_width_offset (widening only).
Extra topics: /corner_leveler/loads (Float64MultiArray: N_FL N_FR N_RL N_RR e_d e_x e_y, load mode),
              /corner_leveler/ground_tilt (Float64MultiArray: ground roll, pitch in deg = body tilt - posture)
"""
import json
import math
import os
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
DIAG = [1, -1, -1, 1]                     # FL and RR form one diagonal, FR and RL the other
LIFT_MAX = 0.080
SLIPPY = ('SLIPPING', 'STUCK')


class CornerLeveler(Node):
    def __init__(self):
        super().__init__('corner_leveler')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.base = P('base_height', 0.0)
        self.still = P('still_speed', 0.03)                 # m/s (and rad/s): full-gain adaptation below this
        self.k_twist = P('k_twist', 1.5)                    # (m lift / s) per m of diagonal error
        self.k_level = P('k_level', 0.6)                    # (rad / s) per rad of tilt
        self.level = P('level_body', True)
        self.dead_s = P('deadband_susp', 0.001)             # m
        self.dead_t = math.radians(P('deadband_tilt_deg', 0.5))
        self.hx = P('half_wheelbase', 0.1403)
        self.hy0 = P('half_track_home', 0.238)
        # slow-drive levelling
        self.v_drive = P('drive_level_speed', 0.15)         # m/s; <= still_speed: hold whenever moving
        self.g_drive = P('drive_gain_scale', 0.4)
        self.tau = P('drive_tilt_tau', 0.8)                 # s, low-pass of roll/pitch and spring diagonal
        self.dead_s_drv = P('drive_deadband_susp', 0.003)   # m
        self.dead_t_drv = math.radians(P('drive_deadband_tilt_deg', 1.5))
        self.wz_drive = P('drive_max_yaw_rate', 0.15)       # rad/s: turning harder than this holds
        self.start_delay = P('drive_start_delay', 1.0)      # s: let the start-up pitch settle first
        self.g_tilt = math.radians(P('guard_tilt_deg', 20.0))
        self.g_rate = math.radians(P('guard_tilt_rate_deg_s', 15.0))
        self.g_hold = P('guard_hold_s', 2.0)
        self.width_hold = P('width_hold', True)
        self.width_vel = P('width_moving_speed', 0.01)      # m/s: arm faster than this = width changing
        self.width_settle = P('width_settle_s', 1.0)
        # ---- opt-in load-balancing extensions (defaults = behaviour above)
        # 1 Jan 2027 (change 65): 0 = off. > 0 = the corner commands move no faster than the lifts can, and the
        # integrators stop while a command runs more than lift_lag_max ahead of the measured lift (anti-windup)
        fix = os.environ.get('MASQ_PHYS_FIX', '1') in ('1', 'true', 'True')
        dflt = (0.012 if os.environ.get('MASQ_LIFT_MOTOR') == 'stepper' else 0.008) if fix else 0.0
        self.lift_speed = P('lift_speed', dflt)
        self.lag_max = P('lift_lag_max', 0.006)
        imu_topic = P('imu_topic', '/imu/data')
        self.tilt_src = P('tilt_source', 'orientation')       # orientation | accel | auto
        self.acc_tau = P('accel_tau', 0.5)                     # s
        self.load_mode = P('load_mode', 'spring')              # spring | load
        self.k_spring = P('spring_k', 1910.0)                  # N/m (URDF springStiffness)
        # m: effective reference for N = k (s - s_ref) = whole wheel load: the explicit spring's free position
        # -0.016426 (masqiller_gazebo.xacro, 11 Dec 2026) minus m_unsprung g / k (0.5414 kg: 2.78 mm) = -0.0192053
        # 1 Jan 2027 (change 65, MASQ_PHYS_FIX): 16.31 kg robot, 0.7214 kg unsprung -> -0.017236 - 0.003705 = -0.020941
        # and 2.347 kg below the lift screw; the values above (14.957 kg robot) are superseded
        self.s_ref = P('spring_ref', -0.020941 if fix else -0.0192053)
        self.s_hi = P('spring_bump', 0.0095)                   # m: bump stop
        self.eff_load = P('lift_effort_load', True)            # use the lift-joint force when a spring is on a stop
        self.m_below = P('mass_below_lift', 2.347 if fix else 2.17)             # kg per corner below the lift screw (carriage..wheel)
        self.k_twist_l = P('k_twist_load', 0.03)               # (m lift / s) per unit of e_d
        self.dead_l = P('deadband_load', 0.04)                 # e_d deadband (rest); x2.5 in the drive band
        self.load_tau = P('load_tau', 0.3)                     # s: low-pass of the load estimate at rest
        self.lean_mode = P('lean_mode', 'level')               # level | centre
        self.k_centre = math.radians(P('k_centre_deg_s', 4.0)) # rad/s of target per unit of e_x / e_y
        self.dead_c = P('deadband_centre', 0.03)
        self.c_max = math.radians(P('centre_max_deg', 8.0))
        self.c_slope = math.radians(P('centre_max_slope_deg', 8.0))  # steeper ground: trim decays, level only
        self.k_alloc = P('k_alloc', 0.5)                       # 1/s: lean moved between axes when saturated
        self.dm_alloc = math.radians(P('alloc_deadband_deg', 1.0))
        self.traction = P('traction_mode', False)
        self.tr_shift = P('traction_shift', 0.25)              # e_d setpoint (load mode)
        self.tr_shift_m = P('traction_shift_m', 0.004)         # spring-diagonal setpoint, m (spring mode)
        self.tr_hold = P('traction_hold_s', 3.0)
        self.tr_any_speed = P('traction_any_speed', True)      # twist-only correction also in the 'hold' band
        self.yaw_ff = P('yaw_feedforward', False)
        self.wz_meas = 0.0
        self.w_hint = P('width_hint', False)
        self.w_cmd = P('width_command', False)
        # narrowest-track table: width offset -> static safe side slope with leaning (deg), lb_analysis.py
        self.w_tab = list(P('width_table_offsets', [-0.120, -0.060, 0.0, 0.054, 0.108]))
        self.w_safe = list(P('width_table_safe_deg', [31.2, 39.5, 44.1, 48.6, 51.9]))
        self.w_margin = P('width_hint_margin_deg', 2.0)

        self.T = 0.0; self.theta = 0.0; self.phi = 0.0     # twist (m), pitch and roll of the lift plane (rad)
        self.susp = None; self.width = 0.0; self.rp = (0.0, 0.0); self.t_prev = None
        self.hy_ref = self.hy0                              # half track the roll angle phi refers to
        self.cmd = (0.0, 0.0, 0.0)                          # vx, vy, wz
        self.w_target = None; self.w_vel = [0.0, 0.0]; self.t_width = -1e9
        self.rp_f = None; self.d_f = None; self.rp_last = None; self.rate_f = [0.0, 0.0]
        self.t_guard = -1e9; self.t_drive = None
        self.lift = None; self.lift_eff = None; self.acc_f = None; self.t_acc = None
        self.N_f = None; self.ref = [0.0, 0.0]                 # centre trim of the (roll, pitch) targets, rad
        self.tr_target = 0.0; self.t_slip = -1e9; self.slip_wheel = None
        self.pub = self.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        self.pub_mode = self.create_publisher(String, '/corner_leveler/mode', 10)
        ext = self.load_mode != 'spring' or self.lean_mode != 'level' or self.traction or self.w_hint
        self.pub_loads = self.create_publisher(Float64MultiArray, '/corner_leveler/loads', 10) if ext else None
        self.pub_gt = self.create_publisher(Float64MultiArray, '/corner_leveler/ground_tilt', 10) if ext else None
        self.pub_wh = self.create_publisher(Float64, '/corner_leveler/width_hint', 10) if self.w_hint else None
        self.pub_wc = self.create_publisher(Float64, '/track_width_offset', 10) if self.w_hint and self.w_cmd else None
        if self.traction:
            self.create_subscription(String, '/terrain/wheel_states', self.on_wheels, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Imu, imu_topic, self.on_imu, 20)
        self.create_subscription(Float64, '/ride_height', self.on_height, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float64, '/track_width_offset', self.on_width, 10)
        self.create_timer(0.05, self.step)

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        names = [n + '_suspension_joint' for n in NAMES]
        if all(n in idx for n in names):
            self.susp = [m.position[idx[n]] for n in names]
        ln = [n + '_lift_joint' for n in NAMES]
        if all(n in idx for n in ln):
            self.lift = [m.position[idx[n]] for n in ln]
            if len(m.effort) == len(m.name):
                self.lift_eff = [m.effort[idx[n]] for n in ln]
        if 'width_left_joint' in idx:
            self.width = m.position[idx['width_left_joint']]
        for k, n in enumerate(('width_left_joint', 'width_right_joint')):
            if n in idx and len(m.velocity) > idx[n]:
                self.w_vel[k] = m.velocity[idx[n]]

    def on_imu(self, m):
        self.wz_meas = m.angular_velocity.z
        use_acc = self.tilt_src == 'accel' or (self.tilt_src == 'auto' and m.orientation_covariance[0] == -1.0)
        if not use_acc:
            q = m.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            self.rp = (roll, pitch)
            return
        # quasi-static tilt from the specific force (at rest a = +g along the body's up direction)
        a = (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.acc_f is None or self.t_acc is None:
            self.acc_f = list(a)
        else:
            dt = min(max(t - self.t_acc, 0.0), 0.2)
            k = dt / (self.acc_tau + dt) if self.acc_tau > 0 else 1.0
            self.acc_f = [f + k * (v - f) for f, v in zip(self.acc_f, a)]
        self.t_acc = t
        ax, ay, az = self.acc_f
        self.rp = (math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az)))

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def on_width(self, m):
        if self.w_target is None or abs(m.data - self.w_target) > 1e-4:
            self.t_width = self.get_clock().now().nanoseconds * 1e-9     # new width target: hold
        self.w_target = m.data

    def on_wheels(self, m):
        try:
            d = json.loads(m.data)
            states, wheels = d.get('states', []), d.get('wheels', [])
        except (ValueError, AttributeError):
            return
        worst, idx = 0.0, None
        for i, st in enumerate(states[:4]):
            if st in SLIPPY:
                sl = abs(float(wheels[i].get('slip', 1.0))) if i < len(wheels) and isinstance(wheels[i], dict) else 1.0
                if idx is None or sl > worst:
                    worst, idx = sl, i
        if idx is not None:
            self.slip_wheel = idx
            self.t_slip = self.get_clock().now().nanoseconds * 1e-9

    def loads(self):
        """per-wheel normal load estimate (N): spring force, or the lift-screw force + the mass below it when the
        spring sits on a stop (its force is then unknown) and the lift effort is available"""
        N = []
        for i, s in enumerate(self.susp):
            n = self.k_spring * (s - self.s_ref)
            sat = s >= self.s_hi - 0.0005 or s <= self.s_ref + 0.0005
            if sat and self.eff_load and self.lift_eff is not None:
                n = abs(self.lift_eff[i]) + self.m_below * 9.81
            N.append(max(0.0, n))
        return N

    def ground_tilt(self):
        """ground roll / pitch (rad) = body tilt minus the posture (leg lengths lift - spring) relative to the ground"""
        if self.lift is None:
            return None
        leg = [l - s for l, s in zip(self.lift, self.susp)]
        hy = self.hy0 + self.width
        r_rel = math.atan2((leg[0] + leg[2] - leg[1] - leg[3]) / 2, 2 * hy)       # left legs longer: left up (+)
        p_rel = math.atan2((leg[2] + leg[3] - leg[0] - leg[1]) / 2, 2 * self.hx)  # rear legs longer: nose down (+)
        return self.rp[0] - r_rel, self.rp[1] - p_rel

    def width_for(self, slope_deg):
        need = slope_deg + self.w_margin
        for w, sf in zip(self.w_tab, self.w_safe):
            if sf >= need:
                return w
        return self.w_tab[-1]

    def on_height(self, m):
        self.base = min(max(m.data, 0.0), LIFT_MAX)

    def lifts(self, T, theta, phi):
        hy = self.hy0 + self.width
        raw = [DIAG[i] * T + sx * self.hx * math.tan(theta) - sy * hy * math.tan(phi) for i, (sx, sy) in enumerate(SIGNS)]
        low = min(raw)
        return [self.base + r - low for r in raw]          # lowest corner stays at the ride height

    def width_moving(self, now):
        if any(abs(v) > self.width_vel for v in self.w_vel):
            self.t_width = now
        return now - self.t_width < self.width_settle   # until width_settle s after the arms stop

    def schedule(self, now, dt):
        """-> (mode, gain scale, deadband susp, deadband tilt, use filtered signals)"""
        vx, vy, wz = self.cmd
        if self.width_hold and self.width_moving(now):
            return 'hold_width', None
        if max(abs(vx), abs(vy), abs(wz)) <= self.still:
            self.t_drive = None
            return 'rest', (1.0, self.dead_s, self.dead_t, False)
        v = math.hypot(vx, vy)
        if self.v_drive <= self.still or v <= self.still or v > self.v_drive or abs(wz) > self.wz_drive:
            self.t_drive = None                            # fast, spin in place or hard turn: hold
            return 'hold', None
        roll, pitch = self.rp
        if (max(abs(roll), abs(pitch)) > self.g_tilt or max(abs(r) for r in self.rate_f) > self.g_rate):
            self.t_guard = now
        if now - self.t_guard < self.g_hold:
            return 'hold_guard', None
        if self.t_drive is None:
            self.t_drive = now
        if now - self.t_drive < self.start_delay:
            return 'drive_wait', None
        return 'drive', (self.g_drive, self.dead_s_drv, self.dead_t_drv, True)

    def step(self):
        if self.susp is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.t_prev, 0.0), 0.2) if self.t_prev is not None else 0.05
        self.t_prev = now
        s = self.susp                                  # + = spring compressed
        d = (s[0] + s[3] - s[1] - s[2]) / 4.0          # > 0: FL/RR diagonal carries more
        # low-passed tilt / diagonal for the drive band and a lightly filtered tilt rate for the guard
        a = dt / (self.tau + dt) if self.tau > 0 else 1.0
        if self.rp_f is None:
            self.rp_f, self.d_f, self.rp_last = list(self.rp), d, self.rp
        self.rp_f = [f + a * (r - f) for f, r in zip(self.rp_f, self.rp)]
        self.d_f += a * (d - self.d_f)
        if dt > 0:
            b = dt / (0.15 + dt)
            self.rate_f = [f + b * ((r - l) / dt - f) for f, r, l in zip(self.rate_f, self.rp, self.rp_last)]
        self.rp_last = self.rp

        hy = self.hy0 + self.width                     # width moved: keep the corner heights, not the angle,
        if abs(hy - self.hy_ref) > 1e-6:               # so a hold really freezes the lifts
            self.phi = math.atan(math.tan(self.phi) * self.hy_ref / hy)
            self.hy_ref = hy

        mode, sched = self.schedule(now, dt)
        if self.yaw_ff and abs(self.wz_meas) > 0.05 and mode != 'hold_width':
            # keep the lean plane fixed in the world: gradient (tan theta, -tan phi) rotated by -d(yaw)
            c, s_ = math.cos(-self.wz_meas * dt), math.sin(-self.wz_meas * dt)
            gx, gy = math.tan(self.theta), -math.tan(self.phi)
            gx, gy = c * gx - s_ * gy, s_ * gx + c * gy
            spread = lambda k: (lambda l: max(l) - min(l))(self.lifts(self.T, math.atan(k * gx), -math.atan(k * gy)))
            k = 1.0
            while k > 0.05 and spread(k) > LIFT_MAX - self.base + 1e-9:
                k *= 0.95                               # diagonal leans need more travel: shrink, keep the direction
            self.theta, self.phi = math.atan(k * gx), -math.atan(k * gy)
            mode += '+yaw_ff'
        N = self.ext_update(now, dt) if self.pub_loads is not None else None
        twist_only = False
        if self.traction and now - self.t_slip < self.tr_hold and self.slip_wheel is not None:
            mode += '+traction'
            if sched is None and self.tr_any_speed and mode.startswith('hold+') and not mode.startswith(('hold_width', 'hold_guard')):
                sched = (self.g_drive, self.dead_s_drv, self.dead_t_drv, True)
                twist_only = True
        self.pub_mode.publish(String(data=mode))
        T, th, ph = self.T, self.theta, self.phi
        if sched is None:                              # hold posture
            self.pub.publish(Float64MultiArray(data=[min(max(c, 0.0), LIFT_MAX) for c in self.lifts(T, th, ph)]))
            return
        g, dead_s, dead_t, filt = sched
        dd = self.d_f if filt else d
        roll, pitch = self.rp_f if filt else self.rp
        if self.load_mode == 'load' and N is not None:
            ed = (N[0] + N[3] - N[1] - N[2]) / max(sum(N), 1.0)
            err = ed - self.tr_target
            if abs(err) > self.dead_l * (1.0 if not filt else 2.5):
                T -= g * self.k_twist_l * err * dt     # shorten the loaded diagonal
        elif abs(dd - self.tr_target) > dead_s:
            T -= g * self.k_twist * (dd - self.tr_target) * dt   # shorten the loaded diagonal
        if self.level and not twist_only:
            roll -= self.ref[0]                        # lean_mode centre: trimmed targets (0 otherwise)
            pitch -= self.ref[1]
            give = None                                # lean_mode margin: axis whose lean is given up
            if self.lean_mode == 'margin':
                cmd0 = self.lifts(self.T, self.theta, self.phi)
                if max(cmd0) - min(cmd0) >= LIFT_MAX - self.base - 3e-3:
                    # travel (nearly) used up: estimate per-axis tip margins from the residual tilt and hand the travel
                    # to the poorer axis (its loop keeps integrating, the other axis's lean decays)
                    hgt = 0.1749 + 0.42 * (sum(cmd0) / 4.0)
                    hy = self.hy0 + self.width
                    r_w, p_w = (self.rp_f if filt else self.rp)
                    m_r = math.atan2(hy, hgt) - abs(r_w)
                    m_p = math.atan2(self.hx, hgt) - abs(p_w)
                    # only when the poorer axis still has residual tilt to take out (else it would chatter)
                    if m_p < m_r - self.dm_alloc and abs(p_w) > self.dm_alloc:
                        give = 'roll'
                    elif m_r < m_p - self.dm_alloc and abs(r_w) > self.dm_alloc:
                        give = 'pitch'
            shrink = max(0.0, 1.0 - g * self.k_alloc * dt)
            if give == 'pitch':
                th = self.theta * shrink
            elif abs(pitch) > dead_t:
                th += g * self.k_level * pitch * dt    # nose down (pitch > 0) -> raise the front corners
            if give == 'roll':
                ph = self.phi * shrink
            elif abs(roll) > dead_t:
                ph += g * self.k_level * roll * dt     # left side up (roll > 0) -> lower the left corners
            gt = self.ground_tilt() if self.lean_mode in ('centre', 'margin') else None
            steep = gt is not None and math.hypot(gt[0], gt[1]) > self.c_slope
            if steep:
                # on a real slope, equal loads cost tip margin (the downhill edge is lower than the uphill one):
                # let the trim decay so the attitude loop alone (level) sets the posture
                dec = max(0.0, 1.0 - g * 0.5 * dt)
                self.ref = [r * dec for r in self.ref]
            if self.lean_mode in ('centre', 'margin') and N is not None and not steep:
                ex = (N[0] + N[1] - N[2] - N[3]) / max(sum(N), 1.0)    # > 0: gravity line ahead of the centre
                ey = (N[0] + N[2] - N[1] - N[3]) / max(sum(N), 1.0)    # > 0: gravity line left of the centre
                cmd0 = self.lifts(self.T, self.theta, self.phi)
                sat = max(cmd0) >= LIFT_MAX - 1e-4 and min(cmd0) <= self.base + 1e-4 and max(cmd0) - min(cmd0) >= LIFT_MAX - self.base - 2e-4
                k = g * self.k_centre * dt
                if abs(ey) > self.dead_c and not (sat and abs(roll) > dead_t):
                    self.ref[0] = min(self.c_max, max(-self.c_max, self.ref[0] + k * ey))    # lean left up: CoG right
                if abs(ex) > self.dead_c and not (sat and abs(pitch) > dead_t):
                    self.ref[1] = min(self.c_max, max(-self.c_max, self.ref[1] - k * ex))    # nose-up target: CoG back

        # anti-windup: take the whole step if it stays inside the travel; otherwise take each axis on its own
        # (pitch, roll, then twist) where it fits, so one saturated corner does not freeze the other loops
        if self.lift_speed > 0:
            T, th, ph = self.limit_to_lifts((T, th, ph), dt)
        top = max(LIFT_MAX, max(self.lifts(self.T, self.theta, self.phi)))
        fits = lambda s: max(self.lifts(*s)) <= top + 1e-9
        if fits((T, th, ph)):
            self.T, self.theta, self.phi = T, th, ph
        else:
            acc = [self.T, self.theta, self.phi]
            for i, v in ((1, th), (2, ph), (0, T)):
                trial = list(acc); trial[i] = v
                if fits(trial):
                    acc = trial
            self.T, self.theta, self.phi = acc
        cmd = [min(max(c, 0.0), LIFT_MAX) for c in self.lifts(self.T, self.theta, self.phi)]
        self.pub.publish(Float64MultiArray(data=cmd))

    def limit_to_lifts(self, new, dt):
        """scale the posture step so no corner command outruns the lift speed; refuse it while the command is already
        lag_max ahead of a measured lift and the step would put it further ahead"""
        old = (self.T, self.theta, self.phi)
        a, b = self.lifts(*old), self.lifts(*new)
        big = max(abs(y - x) for x, y in zip(a, b))
        if big > self.lift_speed * dt:
            k = self.lift_speed * dt / big
            new = tuple(o + k * (n - o) for o, n in zip(old, new))
            b = self.lifts(*new)
        if self.lift is not None:
            lag = lambda c: max(abs(min(max(x, 0.0), LIFT_MAX) - m) for x, m in zip(c, self.lift))
            if lag(b) > self.lag_max and lag(b) > lag(a):
                return old
        return new

    def ext_update(self, now, dt):
        """load estimate, traction setpoint, ground tilt and width hint (only with an opt-in extension on)"""
        N = self.loads()
        a = dt / (self.load_tau + dt) if self.load_tau > 0 else 1.0
        self.N_f = list(N) if self.N_f is None else [f + a * (v - f) for f, v in zip(self.N_f, N)]
        N = self.N_f
        tot = max(sum(N), 1.0)
        ed = (N[0] + N[3] - N[1] - N[2]) / tot
        ex = (N[0] + N[1] - N[2] - N[3]) / tot
        ey = (N[0] + N[2] - N[1] - N[3]) / tot
        # traction: move the twist setpoint so the slipping wheel (and its diagonal partner) carries more
        tgt = 0.0
        if self.traction and now - self.t_slip < self.tr_hold and self.slip_wheel is not None:
            tgt = DIAG[self.slip_wheel] * (self.tr_shift if self.load_mode == 'load' else self.tr_shift_m)
        self.tr_target = tgt
        self.pub_loads.publish(Float64MultiArray(data=[float(v) for v in N] + [ed, ex, ey]))
        gt = self.ground_tilt()
        if gt is not None:
            self.pub_gt.publish(Float64MultiArray(data=[math.degrees(gt[0]), math.degrees(gt[1])]))
            if self.pub_wh is not None:
                w = self.width_for(abs(math.degrees(gt[0])))
                self.pub_wh.publish(Float64(data=float(w)))
                if self.pub_wc is not None and w > self.width + 0.002:
                    self.pub_wc.publish(Float64(data=float(w)))      # widen only (narrowing is the planner's call)
        return N


def main():
    rclpy.init(); n = CornerLeveler()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
