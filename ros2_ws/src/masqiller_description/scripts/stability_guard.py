#!/usr/bin/env python3
"""Live tip-over margin and command guard for masqiller (roadmap Stage D1).

Margin: force-angle style (Papadopoulos & Rey 1996, static form). For each edge of the support rectangle
(wheel contacts at x = +-half_wheelbase, y = +-half_track(width)), the tip angle about that edge is the
angle between gravity and the line from the edge to the CoG, measured in the plane normal to the edge.
Limits per edge (static slope angle at tip-over), limits_source:
  urdf (default)  computed at start-up from /robot_description (the masses actually spawned: electronics, battery,
                  payload) with tip_model.py, the A7-validated FK + spring model (springs, wheel-centre contact), on a
                  width x lift grid, interpolated live; asymmetric CoG (e.g. the 5000 mAh side pack) included. Until
                  the description arrives (or if it never does: description_timeout) the params below are used.
  params          the fixed 10 Dec values: CoG height from the A1 table (174.9 mm at lift 0, +0.42 mm per mm of
                  lift), rigid atan(d/h) minus the A7 spring losses (sides: 5.3 deg narrow, 1.9 mid, 1.4 wide;
                  front/back: 3.5 deg). Valid for the 14.96 kg CAD robot only (11 Dec: electronics cost up to 1 deg).
A7 checked the model against the sim tilt test within 0.6 deg.

Guard (sits between the commands and the driver; launch remaps the driver's inputs to *_safe):
  margin >= warn_deg          pass everything
  stop_deg <= margin < warn   scale speed (1 -> min_scale), block narrowing, refuse direction changes larger
                              than max_turn_deg (the module swing that triggered the Rubicon flip), refuse spins
  margin < stop_deg           zero velocity, block narrowing (widening is always allowed); backing straight out
                              (reverse of the last travel direction) is allowed at min_scale speed
Publishes /stability/margin_deg (Float64, worst edge), /stability/state (String).

Dynamic limits from the load-balancing study (research/load_balancing/ANALYSIS.md sections 5, 10). All opt-in
(defaults 0 / off: nothing below runs, outputs bit-identical); applied after the margin logic above, as the hard
backstop behind the planners' own caps. Ground slope = IMU body attitude plus the lean the corner lifts make
(atan of the left-right / front-rear lift difference over track / wheelbase), so a levelled body on a slope still
counts as on a slope. No raw accelerometer a_y is used (sim IMU accel issue): lateral accel = v (odometry) x wz.
  entry_speed_cap   m/s, > 0 enables: |v| capped when (contact track < entry_track_max (0.300 m) and |ground side
                    slope| >= entry_slope_deg (15)) or while any lift is > lift_settle_tol (0.010 m) from its target
                    (/lift_controller/commands). Study: 0.30 m/s onto 20 deg narrow leaves 9.1-9.7 deg, 0.15 -> 10.8.
  spin_lean_mode    off | forbid | cap: while the lift lean (roll or pitch) exceeds spin_lean_deg (3): forbid = no
                    yaw rate (|wz| <= 0.05 passes), cap = |wz| <= spin_lean_speed (0.012 m/s) / (r tan lean),
                    r = module radius (~0.19 rad/s on the narrow track). A frozen lean during a spin: 27.5 -> 2.4 deg.
  lat_accel_max     m/s^2, > 0 enables (study: 0.36): on slopes (|ground roll| or |pitch| >= slope_min_deg, 5),
                    |wz| <= lat_accel_max / max(|v_odom|, |v_cmd|).
State strings gain '+entry_cap', '+spin_lean', '+lat_acc' when one of them changed the command.
"""
import math
import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import tip_model  # noqa: E402

LIFTS = ('front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint')


def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


class Guard(Node):
    def __init__(self):
        super().__init__('stability_guard')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.hx = P('half_wheelbase', 0.1403)
        self.hy0 = P('half_track_home', 0.238)
        self.h0 = P('cog_height_lift0', 0.1749)
        self.dh = P('cog_height_per_lift', 0.42)
        self.warn = P('warn_deg', 15.0)
        self.stop = P('stop_deg', 5.0)
        self.min_scale = P('min_scale', 0.3)
        self.max_turn = math.radians(P('max_turn_deg', 30.0))
        self.enabled = P('enabled', True)
        self.source = P('limits_source', 'urdf')              # urdf | params
        self.grid_w = list(P('limit_widths', [-0.120, -0.060, 0.0, 0.054, 0.108]))
        self.grid_h = list(P('limit_lifts', [0.0, 0.02, 0.04, 0.06, 0.08]))
        self.desc_timeout = P('description_timeout', 30.0)
        self.table = None                    # {edge: grid[width][lift]} once computed from the URDF
        # dynamic limits (load-balancing study), all off by default
        self.entry_cap = P('entry_speed_cap', 0.0)
        self.entry_track = P('entry_track_max', 0.300)
        self.entry_slope = P('entry_slope_deg', 15.0)
        self.lift_tol = P('lift_settle_tol', 0.010)
        self.spin_mode = P('spin_lean_mode', 'off')
        self.spin_lean = P('spin_lean_deg', 3.0)
        self.spin_speed = P('spin_lean_speed', 0.012)
        self.lat_max = P('lat_accel_max', 0.0)
        self.slope_min = P('slope_min_deg', 5.0)
        self.dyn_on = self.entry_cap > 0 or self.spin_mode in ('forbid', 'cap') or self.lat_max > 0
        self.lifts = None                    # FL FR RL RR measured
        self.lift_tgt = None
        self.v_odom = 0.0
        self.rp = (0.0, 0.0)
        self.width = 0.0
        self.lift = 0.0
        self.margin = 90.0
        self.dir = None                      # direction of the last passed translation command
        self.width_cmd = None
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.pub_w = self.create_publisher(Float64, '/track_width_offset_safe', 10)
        self.pub_m = self.create_publisher(Float64, '/stability/margin_deg', 10)
        self.pub_s = self.create_publisher(String, '/stability/state', 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float64, '/track_width_offset', self.on_width, 10)
        self.state = 'ok'
        self.create_timer(0.1, self.tick)
        if self.dyn_on:
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Float64MultiArray
            self.create_subscription(Float64MultiArray, '/lift_controller/commands', self.on_lift_cmd, 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, 20)
            self.get_logger().info(f'dynamic limits: entry_speed_cap {self.entry_cap}, spin_lean_mode {self.spin_mode}, '
                                   f'lat_accel_max {self.lat_max}')
        if self.source == 'urdf':
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, '/robot_description', self.on_description, qos)
            self.t_start = self.get_clock().now()
            self.create_timer(1.0, self.check_description)
        self.get_logger().info(f'limits_source {self.source}: fixed params until the URDF limits are computed'
                               if self.source == 'urdf' else 'limits_source params (fixed 10 Dec values)')

    # ---------------- limits from the URDF
    def on_description(self, m):
        if self.table is not None:
            return
        try:
            mimic = None
            try:
                from ament_index_python.packages import get_package_share_directory
                mimic = open(os.path.join(get_package_share_directory('masqiller_description'), 'urdf',
                                          'masqiller.urdf')).read()
            except Exception:  # noqa: BLE001  mimic stages only move symmetric masses: < 0.01 deg without them
                pass
            mdl = tip_model.TipModel(m.data, mimic)
            self.table = mdl.table(self.grid_w, self.grid_h)
            c0 = mdl.cog(0.0, 0.0)
            self.get_logger().info(
                f'URDF limits: mass {mdl.mass:.3f} kg, CoG ({1e3*c0[0]:+.1f}, {1e3*c0[1]:+.1f}, {1e3*c0[2]:.1f}) mm '
                f'(width 0, lift 0), sprung={mdl.sprung}; tip deg at lift 0 / max lift, narrow / home / wide: ' +
                '; '.join(f"{e} " + ' '.join(f'{self.table[e][i][0]:.1f}/{self.table[e][i][-1]:.1f}'
                                             for i in (0, self.grid_w.index(0.0) if 0.0 in self.grid_w else 0, -1))
                          for e in tip_model.EDGES))
            self.margin = self.compute_margin()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'URDF limits failed ({e}); keeping the fixed params')
            self.table = False

    def check_description(self):
        if self.table is None and (self.get_clock().now() - self.t_start).nanoseconds * 1e-9 > self.desc_timeout:
            self.get_logger().warning(f'no /robot_description after {self.desc_timeout:.0f} s: fixed params in use')
            self.table = False

    # ---------------- inputs
    def on_imu(self, m):
        q = m.orientation
        self.rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                   math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        self.margin = self.compute_margin()

    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        if 'width_left_joint' in d:
            self.width = d['width_left_joint']
        ls = [d[k] for k in LIFTS if k in d]
        if ls:
            self.lift = sum(ls) / len(ls)
            if len(ls) == 4:
                self.lifts = ls

    # ---------------- dynamic limits (opt-in)
    def on_lift_cmd(self, m):
        if len(m.data) == 4:
            self.lift_tgt = list(m.data)

    def on_odom(self, m):
        self.v_odom = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)

    def lift_lean(self):
        """(roll, pitch) rad the lifts tilt the body against the ground (+roll = body left side up)."""
        if self.lifts is None:
            return 0.0, 0.0
        fl, fr, rl, rr = self.lifts
        track = 2 * (self.hy0 + self.width)
        return (math.atan2(0.5 * ((fl + rl) - (fr + rr)), track),
                math.atan2(0.5 * ((rl + rr) - (fl + fr)), 2 * self.hx))

    def dynamic_limits(self, o):
        tags = []
        lr, lp = self.lift_lean()
        g_roll = math.degrees(self.rp[0] - lr)                # ground side slope
        g_pitch = math.degrees(self.rp[1] - lp)
        v_cmd = math.hypot(o.linear.x, o.linear.y)
        if self.entry_cap > 0 and v_cmd > self.entry_cap:
            unsettled = (self.lifts is not None and self.lift_tgt is not None and
                         max(abs(a - b) for a, b in zip(self.lifts, self.lift_tgt)) > self.lift_tol)
            narrow_slope = 2 * (self.hy0 + self.width) < self.entry_track and abs(g_roll) >= self.entry_slope
            if unsettled or narrow_slope:
                k = self.entry_cap / v_cmd
                o.linear.x *= k
                o.linear.y *= k
                tags.append('entry_cap')
        lean = max(abs(lr), abs(lp))
        if self.spin_mode in ('forbid', 'cap') and math.degrees(lean) > self.spin_lean and abs(o.angular.z) > 0.05:
            if self.spin_mode == 'forbid':
                wmax = 0.05
            else:
                wmax = self.spin_speed / (math.hypot(self.hx, self.hy0 + self.width) * math.tan(lean))
            if abs(o.angular.z) > wmax:
                o.angular.z = math.copysign(wmax, o.angular.z)
                tags.append('spin_lean')
        if self.lat_max > 0 and max(abs(g_roll), abs(g_pitch)) >= self.slope_min:
            v = max(self.v_odom, math.hypot(o.linear.x, o.linear.y))
            if v * abs(o.angular.z) > self.lat_max:
                o.angular.z = math.copysign(self.lat_max / v, o.angular.z)
                tags.append('lat_acc')
        return tags

    # ---------------- margin
    def compute_margin(self):
        r, p = self.rp
        # gravity direction in the body frame (unit), body z up
        g = (math.sin(p), -math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p))
        hy = self.hy0 + self.width
        h = self.h0 + self.dh * self.lift
        side_loss = interp(self.width, [-0.12, 0.0, 0.108], [5.3, 1.9, 1.4])
        # edges: (outward normal in the ground plane, distance from the CoG projection, loss, tip_model edge)
        edges = (((1, 0), self.hx, 3.5, '+x'), ((-1, 0), self.hx, 3.5, '-x'), ((0, 1), hy, side_loss, '+y'),
                 ((0, -1), hy, side_loss, '-y'))
        worst = 90.0
        for (nx, ny), d, loss, e in edges:
            # tip angle about this edge: gravity's component toward the edge vs the vertical, compared with
            # the static limit: from the URDF table, else atan(d/h) (rigid) minus the measured compliance loss
            if self.table:
                lim = tip_model.bilinear(self.grid_w, self.grid_h, self.table[e], self.width, self.lift)
            else:
                lim = math.degrees(math.atan2(d, h)) - loss
            gout = g[0] * nx + g[1] * ny                     # gravity component pointing over the edge
            tilt = math.degrees(math.atan2(gout, -g[2]))     # tilt toward this edge
            worst = min(worst, lim - tilt)
        return worst

    # ---------------- guard
    def on_width(self, m):
        self.width_cmd = m.data
        out = m.data
        if self.enabled and self.margin < self.warn and m.data < self.width - 0.002:
            out = self.width                                 # no narrowing while the margin is low
        self.pub_w.publish(Float64(data=float(out)))

    def on_cmd(self, m):
        o = Twist()
        o.linear.x, o.linear.y, o.angular.z = m.linear.x, m.linear.y, m.angular.z
        sp = math.hypot(m.linear.x, m.linear.y)
        state = 'ok'
        if self.enabled and self.margin < self.warn:
            if self.margin < self.stop:
                # stop, except backing straight out the way it came (reverse of the last direction, no swing, slow)
                back = False
                if sp > 1e-3 and self.dir is not None:
                    dd = abs(math.atan2(math.sin(math.atan2(m.linear.y, m.linear.x) - self.dir),
                                        math.cos(math.atan2(m.linear.y, m.linear.x) - self.dir)))
                    back = dd > math.pi - math.radians(20.0)
                if back:
                    o.linear.x *= self.min_scale
                    o.linear.y *= self.min_scale
                    o.angular.z = 0.0
                    state = 'back_out'
                    self.pub_cmd.publish(o)
                    self.state = state
                    return                                   # keep the original travel direction as reference
                o.linear.x = o.linear.y = o.angular.z = 0.0
                state = 'stop'
            else:
                k = self.min_scale + (1 - self.min_scale) * (self.margin - self.stop) / (self.warn - self.stop)
                state = 'slow'
                if sp > 1e-3 and self.dir is not None:
                    dd = abs(math.atan2(math.sin(math.atan2(m.linear.y, m.linear.x) - self.dir),
                                        math.cos(math.atan2(m.linear.y, m.linear.x) - self.dir)))
                    if self.max_turn < dd < math.pi - self.max_turn:     # reversing is fine (no swing)
                        o.linear.x = o.linear.y = 0.0
                        state = 'no_swing'
                if abs(m.angular.z) > 0.05:
                    o.angular.z = 0.0
                    state = 'no_spin' if state == 'slow' else state
                o.linear.x *= k
                o.linear.y *= k
                o.angular.z *= k
        if self.dyn_on and self.enabled:
            tags = self.dynamic_limits(o)
            if tags:
                state = state + ''.join('+' + t for t in tags)
        if math.hypot(o.linear.x, o.linear.y) > 1e-3:
            self.dir = math.atan2(o.linear.y, o.linear.x)
        self.state = state
        self.pub_cmd.publish(o)

    def tick(self):
        self.pub_m.publish(Float64(data=float(self.margin)))
        self.pub_s.publish(String(data=self.state))


def main():
    rclpy.init()
    rclpy.spin(Guard())


if __name__ == '__main__':
    main()
