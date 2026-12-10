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
"""
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray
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
        self.hx = self.declare_parameter('half_wheelbase', 0.1403).value
        self.hy0 = self.declare_parameter('half_track_home', 0.238).value
        self.max_wheel = self.declare_parameter('max_wheel_speed', 15.0).value      # rad/s
        self.timeout = self.declare_parameter('cmd_timeout', 0.5).value
        self.gate = self.declare_parameter('steer_gate', 0.3).value            # rad: wheel held until this close
        self.margin = self.declare_parameter('limit_margin', 0.1).value       # rad, see step()
        self.ff = self.declare_parameter('width_feedforward', True).value
        self.w_rate = self.declare_parameter('width_rate', 0.05).value        # m/s, the width actuator's speed
        self.a_lin = self.declare_parameter('max_accel', 0.6).value              # m/s^2
        self.a_ang = self.declare_parameter('max_alpha', 2.0).value              # rad/s^2
        self.steer_rate = self.declare_parameter('max_steer_rate', 2.7).value    # rad/s: 10 % under the 3 rad/s limit (position loop overshoots)
        hs_topic = self.declare_parameter('hard_stop_topic', '/hard_stop').value
        cm_topic = self.declare_parameter('monitor_state_topic', '/collision_monitor_state').value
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
        self.create_timer(0.02, self.step)

    def on_cmd(self, m):
        self.cmd = m; self.last = self.get_clock().now()

    def on_hard_stop(self, m):
        self.hard_stop = bool(m.data)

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
            self.steer_pos = [m.position[m.name.index(n)] for n in names]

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
        hard = self.hard_stop_active(tx, ty, tw)
        if hard != self.stopped_hard and (not hard or any(abs(c) > 1e-4 for c in self.v)):
            self.get_logger().warning('hard stop (ramp bypassed)' if hard else 'hard stop released')
            self.stopped_hard = hard
        if hard:
            self.v = [0.0, 0.0, 0.0]              # safety stop: no deceleration ramp
            self.pub_s.publish(Float64MultiArray(data=list(self.angles)))   # steering held where it is
            self.pub_w.publish(Float64MultiArray(data=[0.0] * 4))
            return
        # acceleration ramp (the linear part as a vector, so the direction of travel is kept)
        dx, dy = tx - self.v[0], ty - self.v[1]
        dn = math.hypot(dx, dy); lim = self.a_lin * dt
        if dn > lim: dx, dy = dx * lim / dn, dy * lim / dn
        dw = max(-self.a_ang * dt, min(self.a_ang * dt, tw - self.v[2]))
        self.v = [self.v[0] + dx, self.v[1] + dy, self.v[2] + dw]
        vx, vy, wz = self.v
        # expected arm speed per side (outward +): the actuator runs at w_rate until close to the target
        wdot = [0.0, 0.0]
        if self.ff and self.w_target is not None:
            wdot = [max(-self.w_rate, min(self.w_rate, (self.w_target - w) / 0.1)) for w in self.widths]
            wdot = [d if abs(d) > 0.005 else 0.0 for d in wdot]
        speeds = []
        for i, (sx, sy) in enumerate(SIGNS):
            side = 0 if sy > 0 else 1
            x, y = sx * self.hx, sy * (self.hy0 + self.widths[side])
            mx, my = vx - wz * y, vy + wz * x + sy * wdot[side]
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
            self.angles[i] += max(-step, min(step, a - self.angles[i]))
            if self.steer_pos is not None:
                err = abs(a - self.steer_pos[i])
                v = 0.0 if err > self.gate else v * math.cos(err)   # wait for the module to turn
            speeds.append(v / self.r)
        top = max([abs(s) for s in speeds] + [1e-9])
        if top > self.max_wheel: speeds = [s * self.max_wheel / top for s in speeds]
        self.pub_s.publish(Float64MultiArray(data=list(self.angles)))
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
