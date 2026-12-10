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

Calibration (opt-in, masqiller_calibration): wheel_radii (4 values FL FR RL RR, default [] = wheel_radius for all) and
steer_offsets (4 values, rad, default [] = none; true module angle = joint angle + offset - only where the hardware
plugin does not already apply the steering zero offsets, e.g. in the simulation).
"""
import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:                              # no Nav2 installed: only /hard_stop
    CollisionMonitorState = None

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]   # (x sign, y sign)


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
        self.ff = self.declare_parameter('width_feedforward', True).value
        self.w_rate = self.declare_parameter('width_rate', 0.05).value        # m/s, the width actuator's speed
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
        self.create_timer(0.02, self.step)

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

    def on_js(self, m):
        if 'width_left_joint' in m.name:
            self.width = m.position[m.name.index('width_left_joint')]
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
        self.pub_t.publish(Float64MultiArray(data=[w, w]))

    def step(self):
        stale = (self.get_clock().now() - self.last).nanoseconds * 1e-9 > self.timeout
        tx, ty, tw = (0.0, 0.0, 0.0) if stale else (self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z)
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.t_prev, 0.0), 0.1) if self.t_prev is not None else 0.02
        self.t_prev = now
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
            wdot = [max(-self.w_rate, min(self.w_rate, (self.w_target - w) / 0.1)) for w in self.widths]
            wdot = [d if abs(d) > 0.005 else 0.0 for d in wdot]
        speeds = []
        errs = {}                                 # module -> steering error, working modules that drive (common gate)
        for i, (sx, sy) in enumerate(SIGNS):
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
                    speeds = [0.0 if (i in errs or not self.failed or self.failed.get(i, ('',))[0] == 'steer_stuck') else s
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
