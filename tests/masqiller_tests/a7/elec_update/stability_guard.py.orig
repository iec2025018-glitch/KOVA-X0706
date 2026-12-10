#!/usr/bin/env python3
"""Live tip-over margin and command guard for masqiller (roadmap Stage D1).

Margin: force-angle style (Papadopoulos & Rey 1996, static form). For each edge of the support rectangle
(wheel contacts at x = +-half_wheelbase, y = +-half_track(width)), the tip angle about that edge is the
angle between gravity and the line from the edge to the CoG, measured in the plane normal to the edge.
CoG height from the A1 table (174.9 mm at lift 0, +0.42 mm per mm of lift). Spring/compliance losses from
the A7 tilt test are subtracted per edge (sides: 5.3 deg narrow, 1.9 mid, 1.4 wide; front/back: 3.5 deg).
A7 checked this model against the sim tilt test within 0.6 deg.

Guard (sits between the commands and the driver; launch remaps the driver's inputs to *_safe):
  margin >= warn_deg          pass everything
  stop_deg <= margin < warn   scale speed (1 -> min_scale), block narrowing, refuse direction changes larger
                              than max_turn_deg (the module swing that triggered the Rubicon flip), refuse spins
  margin < stop_deg           zero velocity, block narrowing (widening is always allowed); backing straight out
                              (reverse of the last travel direction) is allowed at min_scale speed
Publishes /stability/margin_deg (Float64, worst edge), /stability/state (String).
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, String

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

    # ---------------- margin
    def compute_margin(self):
        r, p = self.rp
        # gravity direction in the body frame (unit), body z up
        g = (math.sin(p), -math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p))
        hy = self.hy0 + self.width
        h = self.h0 + self.dh * self.lift
        side_loss = interp(self.width, [-0.12, 0.0, 0.108], [5.3, 1.9, 1.4])
        # edges: (outward normal in the ground plane, distance from the CoG projection, loss)
        edges = (((1, 0), self.hx, 3.5), ((-1, 0), self.hx, 3.5), ((0, 1), hy, side_loss), ((0, -1), hy, side_loss))
        worst = 90.0
        for (nx, ny), d, loss in edges:
            # tip angle about this edge: gravity's component toward the edge vs the vertical, compared with
            # the static limit atan(d/h) (rigid), minus the measured compliance loss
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
