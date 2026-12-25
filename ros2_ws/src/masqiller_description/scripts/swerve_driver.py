#!/usr/bin/env python3
"""Swerve inverse kinematics for the masqiller rover.

Subscribes : /cmd_vel (geometry_msgs/Twist), /joint_states, /ride_height (std_msgs/Float64, 0..0.08 m),
             /track_width_offset (std_msgs/Float64, arm outward travel -0.120..0.108 m)
Publishes  : /steering_controller/commands, /wheel_controller/commands, /lift_controller/commands,
             /width_controller/commands  (std_msgs/Float64MultiArray)

Module order FL, FR, RL, RR.  Steering axes at x = +/-0.1403 m, y = +/-(0.238 + width offset) m from base_link.
Steering range is +/-90 deg: of the two equivalent module solutions (angle, speed) and (angle +/- 180 deg,
-speed) the one inside the range and nearest the current angle is used (no flip-flop near +/-90 deg).
While the width mechanism moves, each module adds its arm's sideways speed to its own velocity, so the
wheels roll (or steer and roll) with the arm instead of being scrubbed sideways (width_feedforward).
Real-motor limits: body acceleration is ramped (max_accel, max_alpha) and each steering command is slewed
at max_steer_rate (NEMA17 through 3:1), so a step on /cmd_vel never becomes an instant torque spike.
A wheel is held until its module is within steer_gate (0.3 rad) of the target angle, then driven at
cos(steering error) x its speed, so a module only
drives in the direction it actually points (no sideways/forward lurch when the direction changes).
Safety stops bypass the acceleration ramp (the body velocity and wheel commands go to zero in the same cycle):
  /hard_stop (std_msgs/Bool)         True latches a hard stop until False is received (e.g. a cliff detector);
  /collision_monitor_state           (nav2_msgs/CollisionMonitorState, if nav2_msgs is installed) while the Nav2
                                     collision monitor reports STOP or APPROACH and its output /cmd_vel is zero:
                                     the ToF cliff / obstacle stop of masqiller_navigation is applied at once
                                     instead of decelerating at max_accel (0.6 m/s^2 = 0.5 s / 7.5 cm from 0.3 m/s).
  parameters hard_stop_topic, monitor_state_topic ('' disables either), monitor_hard_stop (default true).
Ordinary stops (zero /cmd_vel, /cmd_vel timeout) still use the ramp.
Optional (steering encoders, default off): steer_rate_scale_topic (std_msgs/Float64MultiArray, 4 factors, e.g.
/stepper_model/steer_rate_scale from the board) scales each module's max_steer_rate, so after a detected step loss
the commands do not run ahead of a module the board has slowed down. '' (default) = not subscribed, unchanged.
Optional safety speed limit (masqiller_safety, default off): speed_scale_topic (std_msgs/Float64, 0..1) scales the
body velocity target (ramped: battery / thermal limit stages); with it set, no message for speed_scale_timeout
(0.3 s) hard-stops the robot (dead man on the safety node). '' (default) = not subscribed, unchanged.

Fault-tolerant 3-wheel mode (opt-in; fault_mode 'off' by default = none of this code runs, no extra parameters or
subscriptions). fault_mode 'aware': failed_wheels (parameter, settable at runtime) or fault_topic
(/fault/failed_wheels, std_msgs/String, e.g. from fault_detector.py) = "corner:mode[,corner:mode...]", "" = healthy:
  free         (drive dead, free-rolling)  the module is still steered along its own contact-point velocity so it
               rolls instead of scrubbing; it is left out of the wheel-speed normalisation; body acceleration x
               fault_accel_scale (3 motors carry the load)
  locked       (drive dead, locked)  treated as a drag constraint: twist limited to fault_locked_vmax /
               fault_locked_wmax, acceleration x fault_locked_accel_scale, and turns are moved toward the locked
               wheel: translation correction d = argmin |d|^2 + fault_drag_weight |d + wz x r_k|^2 (the sliding
               the rotation causes at the locked contact) = -lambda/(1 + lambda) wz x r_k: a spin becomes a turn
               about a point between the centre and the locked wheel, straight travel is unchanged; its steering is held (a locked wheel skids
               the same in any direction, steering it only scrubs)
  steer_stuck[:angle]  steering stuck (measured angle if none given), drive works: the commanded twist is projected
               (W-weighted least squares, W = diag(1, 1, fault_turn_length^2)) onto the twists whose contact
               velocity at that module is along the stuck angle, and that wheel is driven along it (no steer gate)
With no failed wheel the aware mode computes exactly what the default mode does.

Flip / jitter handling (steer_hysteresis, 12 Dec, DRIVER_FLIP_12DEC.md; false = the behaviour above, unchanged):
  (a) steer_hold_speed (m/s): a module slower than this keeps its steering angle (no re-steering for near-zero
      vectors, e.g. while the command passes through zero); its wheel gets the signed projection of its velocity on
      that heading (|.| < steer_hold_speed). Standard swerve practice (YAGSL antiJitter, WPILib cosine compensation).
  (b) flip hysteresis at the +/-90 deg steering stops: the solution on the module's current side is kept, clamped at
      the stop, while the required angle is at most flip_margin past it; if it stays more than limit_margin past for
      flip_persist seconds the module flips (it then swings like before; the new side is kept until it arrived).
      flip_clamp_mode 'project' (default): the body twist sent to the modules is projected (W-weighted least squares,
      the steer_stuck maths) so every clamped module moves exactly along its stop heading: no wheel scrubs, the robot
      does the nearest feasible twist for a moment and the planner corrects. 'cos': only the clamped wheel is scaled
      by max(0, cos(clamp error)) (it scrubs sideways). Any remaining clamp error is cos-scaled on that wheel. A clamp
      error is not a steering error: the common gate sees only |target - measured angle|.
  (c) steer_gate_soft (rad, > steer_gate): with the common gate, a largest steering error e in (steer_gate,
      steer_gate_soft] scales every wheel by cos(e) (steer_gate_soft - e) / (steer_gate_soft - steer_gate) instead of
      0 (continuous with the cos(e) factor below the gate); the body ramp still waits and the common_gate_timeout
      fallback still runs; e > steer_gate_soft = every wheel 0, as before.
  With a failed wheel (fault_mode aware) 'project' falls back to 'cos' (the fault allocation owns the twist).

Calibration (opt-in, masqiller_calibration): wheel_radii (4 values FL FR RL RR, default [] = wheel_radius for all) and
steer_offsets (4 values, rad, default [] = none; true module angle = joint angle + offset - only where the hardware
plugin does not already apply the steering zero offsets, e.g. in the simulation).
"""
import math
import os
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:                              # no Nav2 installed: only /hard_stop
    CollisionMonitorState = None

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]   # (x sign, y sign)
LIM = math.pi / 2                               # steering stops (URDF / hardware.yaml mech_min / mech_max)


def cut_command(data, hold):
    """Pack cut gate (25 Dec, change_reasons/24): hold is None (powered: the command passes) or the values the
    unpowered actuator stays at (steering / width: positions at the cut; wheels: 0)."""
    return list(data) if hold is None else list(hold)


class _CutGate:
    """Publisher wrapper: while the pack is cut every command on it is replaced by the hold values."""
    def __init__(self, pub, hold_fn):
        self.pub, self.hold_fn = pub, hold_fn

    def publish(self, msg):
        h = self.hold_fn()
        self.pub.publish(msg if h is None else Float64MultiArray(data=cut_command(msg.data, h)))

    def __getattr__(self, k):
        return getattr(self.pub, k)


def pick_solution(a, v, ref, window, lim=LIM):
    """Of the equivalent module solutions (a, v) / (a -/+ pi, -v) keep those at most `window` past +/-lim, clamp them
    onto the limit and return the one nearest `ref` as (target, signed speed, unclamped angle)."""
    alt = a - math.pi if a > 0 else a + math.pi
    cands = [(max(-lim, min(lim, c)), s, c) for c, s in ((a, v), (alt, -v)) if abs(c) <= lim + window]
    return min(cands, key=lambda cs: abs(cs[0] - ref))


def project_twist(t, rows, length):
    """W-weighted (W = diag(1, 1, length^2)) least-squares projection of the twist t = (vx, vy, wz) onto the affine
    set {A t = b}; rows = [(a_vector, b), ...]. Over-determined / dependent rows are handled by the pseudo-inverse."""
    A = np.array([r[0] for r in rows], float); b = np.array([r[1] for r in rows], float)
    Wi = np.array([1.0, 1.0, 1.0 / length ** 2]); t = np.asarray(t, float)
    lam = np.linalg.pinv((A * Wi) @ A.T) @ (A @ t - b)
    return t - Wi * (A.T @ lam)


def soft_gate_factor(e, gate, gate_soft):
    """common-gate wheel factor for the largest steering error e: cos(e) up to gate, then down to 0 at gate_soft."""
    if e <= gate:
        return math.cos(e)
    if gate_soft <= gate or e >= gate_soft:
        return 0.0
    return math.cos(e) * (gate_soft - e) / (gate_soft - gate)


class ModulePassthrough:
    """opt-in module passthrough (24 Dec, RL bridge): per-corner commands from rl_skill_runner go straight to the
    controllers while they keep coming; the twist IK is bypassed. ROS-free (unit-tested: test_module_passthrough.py).
    Message (Float64MultiArray, FL FR RL RR): 8 = steer 4 (rad) + wheel 4 (rad/s); 14 = + lift 4 (m) + width L R (m).
    NaN = no command for that value (steer: hold, wheel: 0, lift / width: unchanged).
    Limits: steer clamped to +-pi/2 and slewed at steer_rate (the driver's own 2.7 rad/s); wheel clamped to max_wheel;
    lift 0..0.08 m; width -0.120..+0.108 m (one width drive: mean of L and R). Watchdog: no message for > timeout
    (0.2 s) -> inactive, the driver drives from /cmd_vel again."""
    LIM = math.pi / 2

    def __init__(self, timeout=0.2, steer_rate=2.7, max_wheel=15.0):
        self.timeout = timeout; self.steer_rate = steer_rate; self.max_wheel = max_wheel
        self.t_last = None; self.steer = [float('nan')] * 4; self.wheel = [0.0] * 4
        self.lift = None; self.width = None

    def command(self, data, now):
        d = [float(v) for v in data]
        if len(d) not in (8, 14):
            return False
        ok = lambda v: v == v  # noqa: E731  (not NaN)
        self.steer = [max(-self.LIM, min(self.LIM, v)) if ok(v) else float('nan') for v in d[0:4]]
        self.wheel = [max(-self.max_wheel, min(self.max_wheel, v)) if ok(v) else 0.0 for v in d[4:8]]
        self.lift = self.width = None
        if len(d) == 14:
            if all(ok(v) for v in d[8:12]):
                self.lift = [max(0.0, min(0.080, v)) for v in d[8:12]]
            w = [v for v in d[12:14] if ok(v)]
            if w:
                self.width = max(-0.120, min(0.108, sum(w) / len(w)))
        self.t_last = now
        return True

    def active(self, now):
        return self.t_last is not None and now - self.t_last <= self.timeout

    def step(self, angles, dt, rate_scale=None):
        """-> new steering commands (slewed from `angles`), wheel speeds."""
        out = []
        for i, a in enumerate(angles):
            tgt = self.steer[i] if self.steer[i] == self.steer[i] else a
            lim = self.steer_rate * dt * (rate_scale[i] if rate_scale is not None else 1.0)
            out.append(a + max(-lim, min(lim, tgt - a)))
        return out, list(self.wheel)


class SwerveDriver(Node):
    def __init__(self):
        super().__init__('swerve_driver')
        self.r = self.declare_parameter('wheel_radius', 0.040).value
        radii = list(self.declare_parameter('wheel_radii', rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])
        self.rs = [float(v) for v in radii] if len(radii) == 4 else [self.r] * 4
        offs = list(self.declare_parameter('steer_offsets', rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])
        self.soff = [float(v) for v in offs] if len(offs) == 4 else [0.0] * 4
        self.hx = self.declare_parameter('half_wheelbase', 0.1403).value
        self.hy0 = self.declare_parameter('half_track_home', 0.238).value
        self.max_wheel = self.declare_parameter('max_wheel_speed', 15.0).value      # rad/s
        self.timeout = self.declare_parameter('cmd_timeout', 0.5).value
        self.gate = self.declare_parameter('steer_gate', 0.3).value            # rad: wheel held until this close
        # 11 Dec: one gate for all modules (default). Per-module gating let aligned modules drive while others were still
        # swinging (up to 120 deg at spin start) -> servo fight, +-1.5 N m, motor model capped all wheels ~0.3 s and
        # slip detection saw BLOCKED. Now: any working module > steer_gate off -> all wheels 0 and the body ramp waits;
        # otherwise all wheels share one cos(error) factor so the speed ratios stay rigid-body consistent. false = old.
        self.common_gate = self.declare_parameter('common_steer_gate', True).value
        # a module that cannot reach its angle (lost steps, jam) must not freeze the robot: after this long held the
        # driver falls back to per-module gating (old behaviour) until every module is back inside steer_gate
        self.cg_timeout = self.declare_parameter('common_gate_timeout', 1.5).value
        self.cg_since = None
        self.add_on_set_parameters_callback(self.on_params_cg)   # common_steer_gate switchable at runtime (A/B tests)
        self.margin = self.declare_parameter('limit_margin', 0.1).value       # rad, see step()
        # 12 Dec flip / jitter handling (module docstring); false = exactly the behaviour before 12 Dec
        # env MASQ_DRIVER_STEER_HYSTERESIS=1/0 overrides the built-in default (A/B runs through unchanged launch files);
        # an explicit parameter (launch / yaml / ros2 param set) still wins
        env = os.environ.get('MASQ_DRIVER_STEER_HYSTERESIS', '').strip().lower()
        self.hyst = self.declare_parameter('steer_hysteresis', (env in ('1', 'true', 'yes', 'on')) if env else False).value
        self.hold_speed = self.declare_parameter('steer_hold_speed', 0.01).value      # m/s (a)
        self.flip_margin = self.declare_parameter('flip_margin', 0.70).value          # rad (40 deg) past the stop (b)
        self.flip_persist = self.declare_parameter('flip_persist', 1.0).value         # s (b)
        self.flip_mode = self.declare_parameter('flip_clamp_mode', 'project').value   # project | cos (b)
        self.gate_soft = self.declare_parameter('steer_gate_soft', 0.61).value        # rad (35 deg) (c)
        self.flip_len = math.hypot(self.hx, self.hy0)                                 # m, rotation weight in W
        self.fl_t = [0.0] * 4                     # s, time the kept side has been > limit_margin past the stop
        self.fl_forced = [False] * 4              # flip_persist expired: old limit_margin rule until the swing is done
        if self.hyst:
            self.get_logger().info(f'steer_hysteresis on: hold {self.hold_speed} m/s, flip_margin {self.flip_margin} rad, '
                                   f'flip_persist {self.flip_persist} s, {self.flip_mode}, gate_soft {self.gate_soft} rad')
        self.ff = self.declare_parameter('width_feedforward', True).value
        self.w_rate = self.declare_parameter('width_rate', 0.05).value        # m/s, the width actuator's speed
        # width joint command ramp (24 Dec): a step target made gz_ros_control log 'Command of at least one joint is out
        # of limits: width_left_joint' every second (URDF velocity limit 0.05 m/s); the command now moves at this rate
        # (10 % under the limit, as max_steer_rate). <= 0: the old step command
        self.w_ramp = self.declare_parameter('width_cmd_rate', 0.045).value
        self.w_cmd = None                         # ramped width command (both sides)
        self.w_js = False                         # width measured at least once
        self.a_lin = self.declare_parameter('max_accel', 0.6).value              # m/s^2
        self.a_ang = self.declare_parameter('max_alpha', 2.0).value              # rad/s^2
        self.steer_rate = self.declare_parameter('max_steer_rate', 2.7).value    # rad/s: 10 % under the 3 rad/s limit (position loop overshoots)
        hs_topic = self.declare_parameter('hard_stop_topic', '/hard_stop').value
        cm_topic = self.declare_parameter('monitor_state_topic', '/collision_monitor_state').value
        rs_topic = self.declare_parameter('steer_rate_scale_topic', '').value
        self.rate_scale = None                    # per-module steer rate factors (only with steer_rate_scale_topic)
        ss_topic = self.declare_parameter('speed_scale_topic', '').value   # masqiller_safety; '' = off (default)
        self.ss_timeout = self.declare_parameter('speed_scale_timeout', 0.3).value
        self.ss_on, self.ss_value, self.ss_last = bool(ss_topic), 0.0, None   # no message yet = stopped
        self.declare_parameter('monitor_hard_stop', True)     # read every cycle: can be changed at runtime
        self.hard_stop = False                    # latched by /hard_stop
        self.monitor_action = 0                   # last CollisionMonitorState.action_type (0 = DO_NOTHING)
        self.stopped_hard = False                 # for the log line
        self.v = [0.0, 0.0, 0.0]                  # ramped body velocity actually commanded
        self.t_prev = None
        self.width = 0.0
        self.widths = [0.0, 0.0]                  # measured left, right arm travel
        self.w_target = None
        self.angles = [0.0] * 4
        self.steer_pos = None                     # measured steering angles, FL FR RL RR
        self.cmd = Twist(); self.last = self.get_clock().now()
        self.pub_s = self.create_publisher(Float64MultiArray, '/steering_controller/commands', 10)
        self.pub_w = self.create_publisher(Float64MultiArray, '/wheel_controller/commands', 10)
        self.pub_l = self.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        self.pub_t = self.create_publisher(Float64MultiArray, '/width_controller/commands', 10)
        # pack cut (25 Dec, change_reasons/24): BatteryState power_supply_health DEAD (the sim motor_model's BMS latch)
        # -> steering and width hold where they are and the wheels get 0, as on a robot whose pack is cut (the sim's
        # ros2_control servos would otherwise keep tracking their targets). Lifts: lift_actuator.py holds them.
        self.cut_hold = None                      # None = powered, else dict kind -> hold values
        self.pub_s = _CutGate(self.pub_s, lambda: None if self.cut_hold is None else self.cut_hold['steer'])
        self.pub_w = _CutGate(self.pub_w, lambda: None if self.cut_hold is None else self.cut_hold['wheel'])
        self.pub_t = _CutGate(self.pub_t, lambda: None if self.cut_hold is None else self.cut_hold['width'])
        bt = self.declare_parameter('battery_topic', '/battery_state').value
        if bt:
            self.create_subscription(BatteryState, bt, self.on_battery, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(Float64, '/ride_height', self.on_height, 10)
        self.create_subscription(Float64, '/track_width_offset', self.on_width, 10)
        if hs_topic:
            self.create_subscription(Bool, hs_topic, self.on_hard_stop, 10)
        if cm_topic and CollisionMonitorState is not None:
            self.create_subscription(CollisionMonitorState, cm_topic, self.on_monitor, 10)
        if rs_topic:
            self.create_subscription(Float64MultiArray, rs_topic, self.on_rate_scale, 10)
        if self.ss_on:
            self.create_subscription(Float64, ss_topic, self.on_speed_scale, 10)
        self.fault_mode = self.declare_parameter('fault_mode', 'off').value     # off (default) | aware
        self.failed = {}                          # module index -> (mode, angle or None); empty = healthy
        if self.fault_mode == 'aware':
            P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
            self.f_vmax = P('fault_locked_vmax', 0.15)            # m/s with a locked wheel
            self.f_wmax = P('fault_locked_wmax', 0.6)             # rad/s with a locked wheel
            self.f_acc = P('fault_accel_scale', 0.75)             # free-rolling dead wheel: 3 of 4 motors
            self.f_acc_l = P('fault_locked_accel_scale', 0.5)
            self.f_drag = P('fault_drag_weight', 1.0)
            self.f_len = P('fault_turn_length', math.hypot(self.hx, self.hy0))   # m, rotation weight in W
            self.set_failed(P('failed_wheels', ''))
            ft = P('fault_topic', '/fault/failed_wheels')
            if ft:
                self.create_subscription(String, ft, lambda m: self.set_failed(m.data), 10)
            self.add_on_set_parameters_callback(self.on_params)
            self.get_logger().info(f'fault-aware allocation on (fault topic {ft or "none"})')
        # opt-in module passthrough (24 Dec, RL bridge): '' (default) = off, nothing subscribed, behaviour unchanged.
        # env MASQ_DRIVER_MODULE_PASSTHROUGH sets the default topic (e.g. /rl_skill/module_cmd) without a launch edit
        pt_topic = self.declare_parameter('module_passthrough_topic',
                                          os.environ.get('MASQ_DRIVER_MODULE_PASSTHROUGH', '')).value
        self.pt = None; self.pt_on = False
        if pt_topic:
            self.pt = ModulePassthrough(self.declare_parameter('module_passthrough_timeout', 0.2).value,
                                        self.steer_rate, self.max_wheel)
            self.pt_lifts = self.declare_parameter('module_passthrough_lifts', False).value   # lift_arbiter owns lifts
            self.create_subscription(Float64MultiArray, pt_topic, self.on_passthrough, 10)
            self.get_logger().info(f'module passthrough on: {pt_topic} (watchdog {self.pt.timeout} s, '
                                   f'lifts {"direct" if self.pt_lifts else "via lift_arbiter"})')
        self.create_timer(0.02, self.step)

    def on_passthrough(self, m):
        if not self.pt.command(m.data, self.get_clock().now().nanoseconds * 1e-9):
            self.get_logger().warning(f'module passthrough: {len(m.data)} values ignored (8 or 14 expected)')

    def passthrough_step(self, now, dt):
        """one cycle of module passthrough; True if it drove the controllers (the twist path is skipped)."""
        if self.pt is None:
            return False
        if not self.pt.active(now):
            if self.pt_on:                        # watchdog: commands stopped -> normal driving from rest
                self.pt_on = False; self.v = [0.0, 0.0, 0.0]
                self.get_logger().warning(f'module passthrough: no command for > {self.pt.timeout} s, back to /cmd_vel')
            return False
        if not self.pt_on:
            self.pt_on = True
            if self.steer_pos is not None:
                self.angles = list(self.steer_pos)        # slew from where the modules are
            self.get_logger().info('module passthrough: driving the modules directly')
        self.angles, speeds = self.pt.step(self.angles, dt, self.rate_scale)
        if self.ss_on:
            speeds = [s * self.ss_value for s in speeds]
        self.v = [0.0, 0.0, 0.0]
        if self.pt.width is not None and self.pt.width != self.w_target:
            self.w_target = self.pt.width
            if self.w_cmd is None:
                self.w_cmd = self.width if self.w_js else self.pt.width
            if self.w_ramp <= 0:
                self.pub_t.publish(Float64MultiArray(data=[self.pt.width] * 2))
        if self.pt_lifts and self.pt.lift is not None:
            self.pub_l.publish(Float64MultiArray(data=list(self.pt.lift)))
        self.pub_s.publish(Float64MultiArray(data=[a - o for a, o in zip(self.angles, self.soff)]))
        self.pub_w.publish(Float64MultiArray(data=speeds))
        return True

    # ------------------------------------------------------------ fault-tolerant mode (fault_mode aware only)
    def set_failed(self, spec):
        new = {}
        for part in [p.strip() for p in (spec or '').split(',') if p.strip()]:
            f = part.split(':')
            if f[0] in NAMES and len(f) >= 2 and f[1] in ('free', 'locked', 'steer_stuck'):
                new[NAMES.index(f[0])] = (f[1], float(f[2]) if len(f) > 2 and f[2] else None)
            else:
                self.get_logger().warning(f'failed_wheels: ignored {part!r}')
        if new != self.failed:
            self.get_logger().warning('failed wheels: ' + (', '.join(f'{NAMES[k]} {m}' for k, (m, _) in new.items())
                                                            or 'none (healthy allocation)'))
        self.failed = new
        return True

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'failed_wheels':
                self.set_failed(p.value)
        return SetParametersResult(successful=True)

    def on_params_cg(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'common_steer_gate':
                self.common_gate = bool(p.value); self.cg_since = None
            elif p.name == 'common_gate_timeout':
                self.cg_timeout = float(p.value)
            elif p.name == 'steer_hysteresis':
                self.hyst = bool(p.value); self.fl_t = [0.0] * 4; self.fl_forced = [False] * 4
            elif p.name == 'steer_hold_speed':
                self.hold_speed = float(p.value)
            elif p.name == 'flip_margin':
                self.flip_margin = float(p.value)
            elif p.name == 'flip_persist':
                self.flip_persist = float(p.value)
            elif p.name == 'flip_clamp_mode':
                if p.value not in ('project', 'cos'):
                    return SetParametersResult(successful=False, reason='flip_clamp_mode: project | cos')
                self.flip_mode = p.value
            elif p.name == 'steer_gate_soft':
                self.gate_soft = float(p.value)
        return SetParametersResult(successful=True)

    def module_xy(self, i):
        sx, sy = SIGNS[i]
        return sx * self.hx, sy * (self.hy0 + self.widths[0 if sy > 0 else 1])

    def stuck_angle(self, i):
        ang = self.failed[i][1]
        if ang is None:
            ang = self.steer_pos[i] if self.steer_pos is not None else self.angles[i]
        return ang

    def fault_target(self, tx, ty, tw):
        """speed limits for a locked wheel; returns (tx, ty, tw, acceleration scale)."""
        modes = {m for m, _ in self.failed.values()}
        k = 1.0
        if 'free' in modes:
            k = min(k, self.f_acc)
        if 'locked' in modes:
            k = min(k, self.f_acc_l)
            v = math.hypot(tx, ty)
            if v > self.f_vmax:
                tx, ty = tx * self.f_vmax / v, ty * self.f_vmax / v
            tw = max(-self.f_wmax, min(self.f_wmax, tw))
        return tx, ty, tw, k

    def fault_twist(self, vx, vy, wz):
        """least-squares twist allocation under the faults (drag penalty, stuck-steering constraint)."""
        t = np.array([vx, vy, wz])
        W = np.diag([1.0, 1.0, self.f_len ** 2])
        for i, (mode, _) in self.failed.items():
            if mode == 'locked' and self.f_drag > 0:
                x, y = self.module_xy(i)
                k = self.f_drag / (1.0 + self.f_drag)
                t = t + np.array([k * wz * y, -k * wz * x, 0.0])      # -k (wz x r_k)
        for i, (mode, _) in self.failed.items():
            if mode == 'steer_stuck':
                x, y = self.module_xy(i)
                ph = self.stuck_angle(i)
                a = np.array([-math.sin(ph), math.cos(ph), math.sin(ph) * y + math.cos(ph) * x])
                Wi_a = np.linalg.solve(W, a)
                t = t - Wi_a * (a @ t) / (a @ Wi_a)
        return float(t[0]), float(t[1]), float(t[2])

    def fault_module(self, i, mx, my):
        """wheel speed (rad/s) for a failed module; also sets its steering command."""
        mode = self.failed[i][0]
        if mode == 'locked':
            return 0.0                                        # steering held where it is
        if mode == 'steer_stuck':
            ph = self.stuck_angle(i)
            self.angles[i] = ph
            return (mx * math.cos(ph) + my * math.sin(ph)) / self.rs[i]
        # free: steer along the contact velocity (nearest equivalent solution, slewed), report the rolling speed
        v = math.hypot(mx, my)
        if v < 1e-4:
            return 0.0
        a = math.atan2(my, mx)
        alt = a - math.pi if a > 0 else a + math.pi
        lim = math.pi / 2
        cands = [(max(-lim, min(lim, c)), sv) for c, sv in ((a, v), (alt, -v)) if abs(c) <= lim + self.margin]
        ref = self.steer_pos[i] if self.steer_pos is not None else self.angles[i]
        a, v = min(cands, key=lambda cs: abs(cs[0] - ref))
        step = self.steer_rate * 0.02
        self.angles[i] += max(-step, min(step, a - self.angles[i]))
        return v / self.rs[i]

    def modules_hyst(self, vx, vy, wz, wdot, dt):
        """steer_hysteresis: module targets / wheel speeds with (a) hold, (b) flip hysteresis, (c) is in step().
        Sets the steering commands; returns (wheel speeds rad/s, {module: steering error} for the gate)."""
        hold = max(self.hold_speed, 1e-4)
        speeds = [0.0] * 4
        mv = {}                                   # healthy module -> (mx, my)
        for i, (sx, sy) in enumerate(SIGNS):
            x, y = self.module_xy(i); side = 0 if sy > 0 else 1
            mx, my = vx - wz * y, vy + wz * x + sy * wdot[side]
            if self.failed and i in self.failed:
                speeds[i] = self.fault_module(i, mx, my)
            else:
                mv[i] = (mx, my)

        def ref_of(i):
            return self.steer_pos[i] if self.steer_pos is not None else self.angles[i]

        def pick(i, mx, my, timers):
            v = math.hypot(mx, my)
            if v < hold:
                return None                       # (a) held
            a = math.atan2(my, mx); ref = ref_of(i)
            tgt, sv, raw = pick_solution(a, v, ref, self.margin if self.fl_forced[i] else self.flip_margin)
            if timers:
                if abs(raw - tgt) > self.margin:  # kept side is past the stop by more than the old margin
                    self.fl_t[i] += dt
                    if self.fl_t[i] > self.flip_persist:
                        self.fl_forced[i] = True; self.fl_t[i] = 0.0
                        tgt, sv, raw = pick_solution(a, v, ref, self.margin)
                else:
                    self.fl_t[i] = 0.0
            return tgt, sv, raw

        sel = {i: pick(i, mx, my, True) for i, (mx, my) in mv.items()}
        for i, p in sel.items():
            if p is None:
                self.fl_t[i] = 0.0
        clamped = [i for i, p in sel.items() if p is not None and abs(p[2] - p[0]) > 1e-3]
        if clamped and self.flip_mode == 'project' and not self.failed:
            rows = []
            for i in clamped:
                ph = sel[i][0]; x, y = self.module_xy(i); sy = SIGNS[i][1]
                # module velocity perpendicular to the stop heading = 0 (a . t = b; b: the width feed-forward part)
                rows.append(((-math.sin(ph), math.cos(ph), math.sin(ph) * y + math.cos(ph) * x),
                             -math.cos(ph) * sy * wdot[0 if sy > 0 else 1]))
            pvx, pvy, pwz = project_twist((vx, vy, wz), rows, self.flip_len)
            for i in mv:
                x, y = self.module_xy(i); sy = SIGNS[i][1]
                mx, my = pvx - pwz * y, pvy + pwz * x + sy * wdot[0 if sy > 0 else 1]
                mv[i] = (mx, my)
                if i in clamped:              # keeps its stop heading; speed = the new velocity along it (exact)
                    ph = sel[i][0]
                    sel[i] = (ph, mx * math.cos(ph) + my * math.sin(ph), ph)
                else:
                    sel[i] = pick(i, mx, my, False)
        errs = {}
        for i, p in sel.items():
            mx, my = mv[i]
            if p is None:                         # (a) held: steering stays, wheel = projection on the heading
                ref = ref_of(i)
                speeds[i] = ((mx * math.cos(ref) + my * math.sin(ref)) if math.hypot(mx, my) >= 1e-4 else 0.0) / self.rs[i]
                continue
            tgt, sv, raw = p
            v = sv * max(0.0, math.cos(raw - tgt))     # remaining clamp error: this wheel only
            step = self.steer_rate * dt
            if self.rate_scale is not None:
                step *= self.rate_scale[i]
            self.angles[i] += max(-step, min(step, tgt - self.angles[i]))
            meas = self.steer_pos[i] if self.steer_pos is not None else self.angles[i]
            if abs(tgt - meas) <= self.gate:
                self.fl_forced[i] = False         # swing done
            if self.steer_pos is not None:
                err = abs(tgt - self.steer_pos[i])
                if self.common_gate:
                    errs[i] = err
                else:
                    v = 0.0 if err > self.gate else v * math.cos(err)
            speeds[i] = v / self.rs[i]
        return speeds, errs

    def on_cmd(self, m):
        self.cmd = m; self.last = self.get_clock().now()

    def on_hard_stop(self, m):
        self.hard_stop = bool(m.data)

    def on_rate_scale(self, m):
        if len(m.data) == 4:
            self.rate_scale = [min(1.0, max(0.05, float(v))) for v in m.data]

    def on_speed_scale(self, m):
        self.ss_value = min(max(float(m.data), 0.0), 1.0) if m.data == m.data else 0.0   # NaN -> 0
        self.ss_last = self.get_clock().now()

    def on_monitor(self, m):
        self.monitor_action = m.action_type

    def hard_stop_active(self, tx, ty, tw):
        if self.hard_stop:
            return True
        # collision monitor STOP (1) / APPROACH (3) with a zero output = the monitor is stopping the robot
        return (self.monitor_action in (1, 3) and max(abs(tx), abs(ty), abs(tw)) < 1e-3
                and self.get_parameter('monitor_hard_stop').value)

    def on_battery(self, m):
        cut = int(m.power_supply_health) == BatteryState.POWER_SUPPLY_HEALTH_DEAD
        if cut and self.cut_hold is None and self.steer_pos is not None:
            self.cut_hold = dict(steer=[p - o for p, o in zip(self.steer_pos, self.soff)], wheel=[0.0] * 4,
                                 width=list(self.widths))
            self.get_logger().warning('pack cut (battery health DEAD): steering / width hold, wheels 0')
        elif not cut and self.cut_hold is not None:
            self.cut_hold = None
            self.get_logger().warning('pack power back: commands pass again')

    def on_js(self, m):
        if 'width_left_joint' in m.name:
            self.width = m.position[m.name.index('width_left_joint')]
            self.w_js = True
            self.widths = [self.width, m.position[m.name.index('width_right_joint')]
                           if 'width_right_joint' in m.name else self.width]
        names = [n + '_steer_joint' for n in NAMES]
        if all(n in m.name for n in names):
            self.steer_pos = [m.position[m.name.index(n)] + o for n, o in zip(names, self.soff)]

    def on_height(self, m):
        h = min(max(m.data, 0.0), 0.080)
        self.pub_l.publish(Float64MultiArray(data=[h] * 4))

    def on_width(self, m):
        w = min(max(m.data, -0.120), 0.108)
        self.w_target = w
        if self.w_ramp <= 0:
            self.pub_t.publish(Float64MultiArray(data=[w, w]))
        elif self.w_cmd is None:
            self.w_cmd = self.width if self.w_js else w     # ramp from where the arms are (step() publishes)
            if not self.w_js:
                self.pub_t.publish(Float64MultiArray(data=[w, w]))

    def step(self):
        stale = (self.get_clock().now() - self.last).nanoseconds * 1e-9 > self.timeout
        tx, ty, tw = (0.0, 0.0, 0.0) if stale else (self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z)
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.t_prev, 0.0), 0.1) if self.t_prev is not None else 0.02
        self.t_prev = now
        if self.w_ramp > 0 and self.w_target is not None and self.w_cmd is not None and self.w_cmd != self.w_target:
            d, lim = self.w_target - self.w_cmd, self.w_ramp * dt
            self.w_cmd = self.w_target if abs(d) <= lim else self.w_cmd + math.copysign(lim, d)
            self.pub_t.publish(Float64MultiArray(data=[self.w_cmd, self.w_cmd]))
        ss_stop = False
        if self.ss_on:                            # opt-in safety speed limit / dead man
            ss_stop = self.ss_last is None or (self.get_clock().now() - self.ss_last).nanoseconds * 1e-9 > self.ss_timeout
            tx, ty, tw = tx * self.ss_value, ty * self.ss_value, tw * self.ss_value
        hard = self.hard_stop_active(tx, ty, tw) or ss_stop
        if hard != self.stopped_hard and (not hard or any(abs(c) > 1e-4 for c in self.v)):
            self.get_logger().warning('hard stop (ramp bypassed)' if hard else 'hard stop released')
            self.stopped_hard = hard
        if hard:
            self.v = [0.0, 0.0, 0.0]              # safety stop: no deceleration ramp
            self.pub_s.publish(Float64MultiArray(data=[a - o for a, o in zip(self.angles, self.soff)]))   # steering held where it is
            self.pub_w.publish(Float64MultiArray(data=[0.0] * 4))
            return
        if self.passthrough_step(now, dt):       # opt-in (module_passthrough_topic); safety stops above still win
            return
        ka = 1.0
        if self.failed:                           # fault_mode aware with a failed wheel only
            tx, ty, tw, ka = self.fault_target(tx, ty, tw)
        # acceleration ramp (the linear part as a vector, so the direction of travel is kept)
        dx, dy = tx - self.v[0], ty - self.v[1]
        dn = math.hypot(dx, dy); lim = self.a_lin * dt * ka
        if dn > lim: dx, dy = dx * lim / dn, dy * lim / dn
        dw = max(-self.a_ang * dt * ka, min(self.a_ang * dt * ka, tw - self.v[2]))
        v_prev = list(self.v)
        self.v = [self.v[0] + dx, self.v[1] + dy, self.v[2] + dw]
        vx, vy, wz = self.v
        if self.failed:
            vx, vy, wz = self.fault_twist(vx, vy, wz)
        # expected arm speed per side (outward +): the actuator runs at w_rate until close to the target
        wdot = [0.0, 0.0]
        if self.ff and self.w_target is not None:
            wr = min(self.w_rate, self.w_ramp) if self.w_ramp > 0 else self.w_rate     # the arms follow the ramp
            wdot = [max(-wr, min(wr, (self.w_target - w) / 0.1)) for w in self.widths]
            wdot = [d if abs(d) > 0.005 else 0.0 for d in wdot]
        speeds = []
        errs = {}                                 # module -> steering error, working modules that drive (common gate)
        if self.hyst:
            speeds, errs = self.modules_hyst(vx, vy, wz, wdot, dt)
        for i, (sx, sy) in enumerate(SIGNS if not self.hyst else []):
            side = 0 if sy > 0 else 1
            x, y = sx * self.hx, sy * (self.hy0 + self.widths[side])
            mx, my = vx - wz * y, vy + wz * x + sy * wdot[side]
            if self.failed and i in self.failed:
                speeds.append(self.fault_module(i, mx, my)); continue
            v = math.hypot(mx, my)
            if v < 1e-4:
                speeds.append(0.0); continue           # hold the last steering angle
            a = math.atan2(my, mx)
            # two equivalent solutions: (a, v) and (a -/+ pi, -v); keep those inside the +/-90 deg range and
            # pick the one nearest the module's current angle, so a command near exactly sideways (a ~ +/-90 deg)
            # never makes the module swing 180 deg back and forth
            alt = a - math.pi if a > 0 else a + math.pi
            # a solution up to `limit_margin` past the limit is clamped onto it (a few degrees of direction error,
            # removed by the cos(error) speed scaling) so both solutions exist near +/-90 deg -> hysteresis
            lim = math.pi / 2
            cands = [(max(-lim, min(lim, c)), s) for c, s in ((a, v), (alt, -v)) if abs(c) <= lim + self.margin]
            ref = self.steer_pos[i] if self.steer_pos is not None else self.angles[i]
            a, v = min(cands, key=lambda cs: abs(cs[0] - ref))
            # steering command slewed at the motor's real rate; the wheel gate below still compares the
            # measured angle with the final target a
            step = self.steer_rate * dt
            if self.rate_scale is not None:
                step *= self.rate_scale[i]
            self.angles[i] += max(-step, min(step, a - self.angles[i]))
            if self.steer_pos is not None:
                err = abs(a - self.steer_pos[i])
                if self.common_gate:
                    errs[i] = err                 # scaled after the loop, one factor for all
                else:
                    v = 0.0 if err > self.gate else v * math.cos(err)   # wait for the module to turn
            speeds.append(v / self.rs[i])
        if errs:
            emax = max(errs.values())
            if emax <= self.gate:
                self.cg_since = None
                c = math.cos(emax)
                speeds = [s * c if i in errs else s for i, s in enumerate(speeds)]
            else:
                if self.cg_since is None:
                    self.cg_since = now
                if now - self.cg_since <= self.cg_timeout:   # a module is still turning: every wheel waits, the ramp too
                    k = soft_gate_factor(emax, self.gate, self.gate_soft) if self.hyst else 0.0   # (c), else hard 0
                    speeds = [s * k if (i in errs or not self.failed or self.failed.get(i, ('',))[0] == 'steer_stuck') else s
                              for i, s in enumerate(speeds)]   # aware: a stuck-steer module's working drive waits too
                    self.v = v_prev
                else:                             # fallback: per-module gate, as before 11 Dec
                    if now - self.cg_since - dt <= self.cg_timeout:
                        self.get_logger().warning('common steer gate: module(s) %s not aligned after %.1f s, per-module gating'
                                                  % ([i for i, e in errs.items() if e > self.gate], self.cg_timeout))
                    speeds = [(0.0 if errs[i] > self.gate else s * math.cos(errs[i])) if i in errs else s
                              for i, s in enumerate(speeds)]
        else:
            self.cg_since = None
        if self.failed:                           # a dead drive does not limit the others
            top = max([abs(s) for i, s in enumerate(speeds) if self.failed.get(i, ('',))[0] not in ('free', 'locked')] + [1e-9])
        else:
            top = max([abs(s) for s in speeds] + [1e-9])
        if top > self.max_wheel: speeds = [s * self.max_wheel / top for s in speeds]
        self.pub_s.publish(Float64MultiArray(data=[a - o for a, o in zip(self.angles, self.soff)]))
        self.pub_w.publish(Float64MultiArray(data=speeds))


def main():
    rclpy.init(); n = SwerveDriver()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise                    # a real error, not Ctrl+C racing the executor
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
