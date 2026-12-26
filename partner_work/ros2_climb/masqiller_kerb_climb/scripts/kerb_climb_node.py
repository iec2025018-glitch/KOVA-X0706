#!/usr/bin/env python3
"""kerb_climb_node: climbs a kerb one wheel at a time (sensor_climb/climb_core.py) on the masqiller stack.

Nothing happens until a request arrives. JSON on std_msgs/String, like rl_skill_runner:
  /kerb_climb/request  {"start": true, "steps": 1}   stand 0.6 to 1.4 m in front of the kerb, facing it, on level ground
                       {"cancel": true}              stop
                       {"release": true}             after a failure half way up: let the leveler move the lifts again
  /kerb_climb/status   {"state": idle|waiting|running|holding|succeeded|failed, "reason", "phase", "wheel", "kerb_mm", ...} at 5 Hz
Out: /rl_skill/module_cmd (Float64MultiArray 14, swerve_driver's module passthrough), /reconfig/corner_override (lift_arbiter), both 20 Hz.
In : /joint_states, imu_topic, depth_topic, depth_info_topic, /robot_description, /battery_state, /motor_model/state, /hard_stop, /rl_skill/status.
Logic and safety are in climb_bridge.py. The commands do not pass through stability_guard; the 28 degree limit is checked here.
"""
import importlib.util
import json
import os
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, Image, Imu, JointState
from std_msgs.msg import Bool, Float64MultiArray, String

HERE = os.path.dirname(os.path.realpath(__file__)); sys.path.insert(0, HERE)
import climb_bridge as B  # noqa: E402


class KerbClimb(Node):
    def __init__(self):
        super().__init__('kerb_climb')
        P = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        d = P('climb_core_dir', '') or HERE                                 # installed next to this file by CMakeLists.txt
        sp = importlib.util.spec_from_file_location('climb_core', os.path.join(d, 'climb_core.py')); core = importlib.util.module_from_spec(sp); sp.loader.exec_module(core)
        with open(os.path.join(d, 'params.json')) as f: params = json.load(f)
        self.b = B.Bridge(core, params, tilt_deg=P('max_tilt_deg', 28.0), stale_s=P('stale_s', 0.5), start_wait_s=P('start_wait_s', 3.0), lift_max=P('lift_max', 0.080), lift_rate=P('lift_rate', 0.012),
                          max_kerb=P('max_kerb', 0.045), max_time=P('max_time', 400.0), wheel_from=P('wheel_from', 'position'))
        self.frame = P('camera_frame', 'camera_optical_frame'); self.tp_depth, self.tp_info = P('depth_topic', '/camera/depth/image_raw'), P('depth_info_topic', '/camera/depth/camera_info')
        self.rl_busy = False; self.was = 'idle'; self.cam_subs = []
        self.pub_mod = self.create_publisher(Float64MultiArray, P('module_topic', '/rl_skill/module_cmd'), 10)
        self.pub_ovr = self.create_publisher(Float64MultiArray, '/reconfig/corner_override', 10)
        self.pub_st = self.create_publisher(String, '/kerb_climb/status', 10)
        S = self.create_subscription
        S(String, '/kerb_climb/request', self.on_request, 10); S(JointState, '/joint_states', lambda m: self.b.on_joints(self.t(), m.name, m.position, m.velocity), qos_profile_sensor_data)
        S(Imu, P('imu_topic', '/imu/data'), self.on_imu, qos_profile_sensor_data); S(BatteryState, '/battery_state', self.on_battery, 10); S(String, '/motor_model/state', self.on_motor, 10)
        S(Bool, '/hard_stop', lambda m: setattr(self.b, 'hard_stop', bool(m.data)), 10); S(String, '/rl_skill/status', self.on_rl, 10)
        S(String, '/robot_description', self.on_urdf, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.05, self.tick); self.create_timer(0.2, lambda: self.pub_st.publish(String(data=self.b.status(self.t()))))
        self.get_logger().info('kerb_climb ready, waiting for a request')

    def t(self): return self.get_clock().now().nanoseconds * 1e-9
    def on_imu(self, m): q = m.orientation; self.b.on_imu(self.t(), (q.x, q.y, q.z, q.w), m.angular_velocity.z, m.orientation_covariance[0] != -1.0)
    def on_battery(self, m): self.batt = int(m.power_supply_health) == BatteryState.POWER_SUPPLY_HEALTH_DEAD; self.cut()
    def on_motor(self, m):
        try: self.bms = bool(json.loads(m.data).get('bms_cut', False))
        except (ValueError, AttributeError): return
        self.cut()
    def cut(self): self.b.battery_dead = getattr(self, 'batt', False) or getattr(self, 'bms', False)
    def on_rl(self, m):
        try: self.rl_busy = json.loads(m.data).get('state') == 'running'
        except (ValueError, AttributeError): pass
    def on_urdf(self, m):
        try: self.b.cam = B.camera_pose(m.data, self.frame)
        except Exception as e: self.get_logger().error(f'camera pose: {e}'); return
        R, t = self.b.cam; self.get_logger().info(f'camera at {np.round(t, 3).tolist()} m, looking {np.degrees(np.arcsin(-R[2, 2])):.0f} deg down')

    def camera(self, on):
        """the pictures are only received while climbing (they are large)"""
        for s in self.cam_subs: self.destroy_subscription(s)
        I = self.get_publishers_info_by_topic(self.tp_depth) if on else []      # best effort loses large pictures on small network buffers: use reliable when every sender offers it
        rel = ReliabilityPolicy.RELIABLE if I and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in I) else ReliabilityPolicy.BEST_EFFORT
        self.cam_subs = [] if not on else [
            self.create_subscription(CameraInfo, self.tp_info, lambda m: self.b.on_camera_info(m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height), qos_profile_sensor_data),
            self.create_subscription(Image, self.tp_depth, self.on_depth, QoSProfile(depth=1, reliability=rel))]
    def on_depth(self, m):
        try: self.b.on_depth(self.t(), B.depth_image(bytes(m.data), m.width, m.height, m.step, m.encoding, bool(m.is_bigendian)))
        except ValueError as e: self.get_logger().error(str(e), throttle_duration_sec=2.0)

    def on_request(self, m):
        try: r = json.loads(m.data); assert isinstance(r, dict)
        except (ValueError, AssertionError): self.get_logger().warning(f'bad request {m.data!r}'); return
        if r.get('cancel'): self.b.cancel(); return
        if r.get('release'): self.b.release(); return
        if r.get('start') is not True: self.get_logger().warning('request needs "start": true'); return
        n = lambda p: p.get_subscription_count()  # noqa: E731
        why = 'an RL skill is running' if self.rl_busy else f'nobody listens on {self.pub_mod.topic_name}: start swerve_driver with MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd' if not n(self.pub_mod) else 'lift_arbiter is not running (reconfig.launch.py)' if not n(self.pub_ovr) else ''
        if not why:
            try: ok, why = self.b.start(self.t(), int(r.get('steps', 1)), r.get('params_key'))
            except (TypeError, ValueError): why = 'bad request'
        if why: self.get_logger().warning(f'not started: {why}'); (self.b.busy() or self.b.__dict__.update(state='failed', reason=why)); return
        self.camera(True); self.get_logger().info('kerb climb requested')

    def tick(self):
        c = self.b.tick(self.t()); s = self.b.state
        if c is not None: self.pub_mod.publish(Float64MultiArray(data=B.module_message(c))); self.pub_ovr.publish(Float64MultiArray(data=[float(x) for x in c['lift']]))
        if s != self.was:
            if s in ('succeeded', 'failed') and self.was in ('running', 'waiting', 'holding'):      # hand back: wheels 0, steering held; the driver's watchdog returns to /cmd_vel after 0.2 s
                self.pub_mod.publish(Float64MultiArray(data=[B.NAN] * 4 + [0.0] * 4 + [B.NAN] * 6)); self.pub_ovr.publish(Float64MultiArray(data=[B.NAN] * 4))
            if s in ('succeeded', 'failed', 'holding'): self.camera(False)
            if s in ('failed', 'holding'): self.get_logger().warning(f'kerb climb {s}: {self.b.reason}')
            else: self.get_logger().info(f'kerb climb {s} {self.b.reason}')
            self.was = s; self.pub_st.publish(String(data=self.b.status(self.t())))


def main():
    rclpy.init(); n = KerbClimb()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    finally:
        try:
            if n.b.busy() and rclpy.ok(): n.pub_mod.publish(Float64MultiArray(data=[B.NAN] * 4 + [0.0] * 4 + [B.NAN] * 6))
            n.destroy_node()
        except Exception: pass
        rclpy.try_shutdown()


if __name__ == '__main__': main()
