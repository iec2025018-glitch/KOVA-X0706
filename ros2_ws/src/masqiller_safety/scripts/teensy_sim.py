#!/usr/bin/env python3
"""Sim stand-in for the Teensy 4.1 drive board's link: publishes the same heartbeat as masqiller_hardware does on the
real robot (diagnostic_msgs/DiagnosticStatus on /hardware/heartbeat, 100 Hz), so safety_supervisor runs unchanged.

  currents   /motor_model/state i_motor (A) -> '<wheel joint>.effort_raw' in mA (what the VNH CS pins give)
  battery    /motor_model/state v_batt -> 'vbat_mV'
  status     STATUS bits of protocol.hpp: HW_ESTOP while the sim E-stop button is pressed
Test hooks (sim only):
  /sim/teensy/estop_button  std_msgs/Bool   true = mushroom pressed (loop open), false = released
  /sim/teensy/mute          std_msgs/Bool   true = the board goes silent (USB unplugged / firmware hang)
  /sim/teensy/inject        std_msgs/String 'diag:<0-3>' VNH EN/DIAG fault on that channel (latched like the chip
                                            until /safety/hw_reset), 'clear' drops every injection
The board's own motor cut is not modelled here: in sim the stop happens through safety_supervisor.
"""
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from std_msgs.msg import Bool, Empty, String

WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']
HW_ESTOP, FAULT, LATCHED = 0x01, 0x08, 0x10
AX_HOMED, AX_FAULT = 0x01, 0x10


class TeensySim(Node):
    def __init__(self):
        super().__init__('teensy_sim')
        self.rate = self.declare_parameter('rate', 100.0).value
        topic = self.declare_parameter('heartbeat_topic', '/hardware/heartbeat').value
        self.pub = self.create_publisher(DiagnosticStatus, topic, 20)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/motor_model/state', self.on_motor, 10)
        self.create_subscription(Bool, '/sim/teensy/estop_button', self.on_button, rel)
        self.create_subscription(Bool, '/sim/teensy/mute', self.on_mute, rel)
        self.create_subscription(String, '/sim/teensy/inject', self.on_inject, rel)
        self.create_subscription(Empty, '/safety/hw_reset', self.on_reset, rel)
        self.i = [0.0] * 4
        self.v = 0.0
        self.button = False
        self.estop_latched = False
        self.diag = [False] * 4
        self.mute = False
        self.n = 0
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f'teensy_sim: heartbeat on {topic} at {self.rate:.0f} Hz')

    def on_motor(self, m):
        try:
            d = json.loads(m.data)
            self.i = [float(x) for x in d['i_motor']]
            self.v = float(d['v_batt'])
        except (ValueError, KeyError, TypeError):
            pass

    def on_button(self, m):
        self.button = bool(m.data)
        if self.button:
            self.estop_latched = True
        self.get_logger().warning(f'sim E-stop button {"PRESSED" if self.button else "released"}')

    def on_mute(self, m):
        self.mute = bool(m.data)
        self.get_logger().warning('heartbeat ' + ('MUTED' if self.mute else 'resumed'))

    def on_inject(self, m):
        s = m.data.strip()
        if s.startswith('diag:'):
            k = int(s.split(':')[1])
            self.diag[k] = True
            self.get_logger().warning(f'injected VNH DIAG fault on channel {k}')
        elif s == 'clear':
            self.diag = [False] * 4

    def on_reset(self, _m):
        # CLEAR_FAULTS: the chip latch clears (the injected fault is assumed gone); the E-stop latch only with the
        # button released
        self.diag = [False] * 4
        if not self.button:
            self.estop_latched = False

    def tick(self):
        if self.mute:
            return
        self.n += 1
        status = (HW_ESTOP if self.button else 0) | (FAULT if any(self.diag) else 0) | \
            (LATCHED if (self.estop_latched or any(self.diag)) else 0)
        st = DiagnosticStatus(name='masqiller_hardware: heartbeat (teensy_sim)', hardware_id='sim',
                              message=f'rx {self.n}')
        st.level = bytes([2 if status & (HW_ESTOP | FAULT) else 0])
        kv = [KeyValue(key='rx_states', value=str(self.n)), KeyValue(key='status', value=str(status)),
              KeyValue(key='vbat_mV', value=str(int(self.v * 1000)))]
        for k, w in enumerate(WHEELS):
            kv.append(KeyValue(key=f'{w}.flags', value=str(AX_HOMED | (AX_FAULT if self.diag[k] else 0))))
            kv.append(KeyValue(key=f'{w}.effort_raw', value=f'{self.i[k] * 1000.0:.1f}'))
        st.values = kv
        self.pub.publish(st)


def main():
    rclpy.init()
    n = TeensySim()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
