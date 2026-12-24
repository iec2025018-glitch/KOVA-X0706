#!/usr/bin/env python3
"""Dynamic footprint from the measured track width (roadmap C3).

/joint_states width_left_joint / width_right_joint (prismatic, + = outward, -0.12..+0.108 m per side)
-> geometry_msgs/Polygon on every costmap's footprint topic (default /local_costmap/footprint and
/global_costmap/footprint). Costmap2DROS replaces its footprint parameter with it; the collision monitor
and the behaviours follow through local_costmap/published_footprint.

Shape: rectangle x = +-half_length (corner lift carriages / ToF pods, 0.24 m), y = +half_width_home + q_left
and -(half_width_home + q_right), at least min_half_width (body). At width offset 0 it equals the static
nav2_params.yaml footprint (0.48 x 0.72 m). Published on change > republish_delta or every republish_period.
"""
import rclpy
from geometry_msgs.msg import Point32, Polygon
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState


class FootprintPublisher(Node):
    def __init__(self):
        super().__init__('footprint_publisher')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.hl = P('half_length', 0.24)
        self.hw0 = P('half_width_home', 0.36)
        self.min_hw = P('min_half_width', 0.20)
        self.jl, self.jr = P('left_joint', 'width_left_joint'), P('right_joint', 'width_right_joint')
        self.delta = P('republish_delta', 0.005)
        self.period = P('republish_period', 1.0)
        topics = P('footprint_topics', ['/local_costmap/footprint', '/global_costmap/footprint'])
        self.pubs = [self.create_publisher(Polygon, t, QoSProfile(depth=1)) for t in topics]
        self.q = None
        self.sent = None
        self.create_subscription(JointState, P('joint_states_topic', '/joint_states'), self.on_js, qos_profile_sensor_data)
        self.create_timer(self.period, self.tick)

    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        if self.jl not in d and self.jr not in d:
            return
        ql = d.get(self.jl, d.get(self.jr))
        qr = d.get(self.jr, ql)
        self.q = (ql, qr)
        if self.sent is None or max(abs(ql - self.sent[0]), abs(qr - self.sent[1])) > self.delta:
            self.publish()

    def tick(self):
        if self.q is not None:
            self.publish()

    def publish(self):
        ql, qr = self.q
        yl = max(self.hw0 + ql, self.min_hw)
        yr = -max(self.hw0 + qr, self.min_hw)
        poly = Polygon(points=[Point32(x=self.hl, y=yl), Point32(x=self.hl, y=yr),
                               Point32(x=-self.hl, y=yr), Point32(x=-self.hl, y=yl)])
        for p in self.pubs:
            p.publish(poly)
        if self.sent is None or max(abs(ql - self.sent[0]), abs(qr - self.sent[1])) > self.delta:
            self.get_logger().info(f'footprint y {yr:+.3f}..{yl:+.3f} m (width joints {ql:+.3f} / {qr:+.3f})')
        self.sent = (ql, qr)


def main():
    rclpy.init()
    n = FootprintPublisher()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
