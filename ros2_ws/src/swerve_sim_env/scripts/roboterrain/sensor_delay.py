#!/usr/bin/env python3
"""A8: sensor latency relay. Started by spawn_masqiller.launch.py when sensor_noise != off (launch arg
sensor_delay:=auto|true|false, topics/delays from the sensor_delay block of config/masqiller_models/sensor_noise.yaml).

gz-sensors publishes every sensor with zero latency and stamps it with the sim time of the render/physics step.
Real drivers add transport + processing delay (L2 over Ethernet/UART ~10-30 ms plus the 5.55 Hz sweep, D435i
USB ~30-60 ms, VL53L1X I2C read-out after the timing budget ~33-100 ms). This node republishes topics after a
per-topic delay in SIM time, keeping the original header stamp (as a real driver stamps at acquisition), and can
add uniform jitter and drop messages.

  python3 sensor_delay.py --ros-args -p use_sim_time:=true \
      -p topics:="['/lidar/points:0.05', '/imu/data:0.004', '/tof/fl_obstacle:0.04']" \
      -p suffix:=/delayed -p jitter:=0.005 -p drop_p:=0.0

Each entry is <topic>:<delay_s>[:<type>]; the type is discovered from the graph when omitted (the topic must exist).
Output topic = <topic><suffix>. Remap the consumers to the delayed topics.
"""
import collections
import importlib
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def msg_class(type_name):
    pkg, _, name = type_name.replace('/msg/', '/').partition('/')
    return getattr(importlib.import_module(f'{pkg}.msg'), name)


class Delay(Node):
    def __init__(self):
        super().__init__('a8_sensor_delay')
        self.declare_parameter('topics', ['/lidar/points:0.05'])
        self.declare_parameter('suffix', '/delayed')
        self.declare_parameter('jitter', 0.0)
        self.declare_parameter('drop_p', 0.0)
        self.jitter = self.get_parameter('jitter').value
        self.drop = self.get_parameter('drop_p').value
        self.q = collections.deque()          # (release_time, publisher, msg)
        self.pending = [e.split(':') for e in self.get_parameter('topics').value]
        self.subs, self.pubs = [], {}
        self.create_timer(0.001, self.tick)
        self.create_timer(1.0, self.discover)

    def discover(self):
        types = dict(self.get_topic_names_and_types())
        left = []
        for e in self.pending:
            topic, delay = e[0], float(e[1])
            tname = e[2] if len(e) > 2 else (types.get(topic) or [None])[0]
            if tname is None:
                left.append(e)
                continue
            cls = msg_class(tname)
            pub = self.create_publisher(cls, topic + self.get_parameter('suffix').value, qos_profile_sensor_data)
            self.subs.append(self.create_subscription(cls, topic, lambda m, p=pub, d=delay: self.enqueue(m, p, d),
                                                      qos_profile_sensor_data))
            self.get_logger().info(f'{topic} [{tname}] -> +{delay * 1e3:.0f} ms')
        self.pending = left

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def enqueue(self, m, pub, delay):
        if self.drop and random.random() < self.drop:
            return
        t = self.now() + delay + (random.uniform(0, self.jitter) if self.jitter else 0.0)
        self.q.append((t, pub, m))

    def tick(self):
        if not self.q:
            return
        t = self.now()
        keep = collections.deque()
        while self.q:
            r, pub, m = self.q.popleft()
            if r <= t:
                pub.publish(m)
            else:
                keep.append((r, pub, m))
        self.q = keep


def main():
    rclpy.init()
    n = Delay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
