#!/usr/bin/env python3
"""No-sim plumbing test: fake joints/IMU/TF/elevation cells (560 mm gap 1.5 m ahead, then a 20 deg side slope);
checks the policy, arbiter, leveler and BT outputs. ROS_DOMAIN_ID 34 (or RECONF_DOMAIN) only."""
import json, math, sys, time, threading
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Float64, Float64MultiArray, String
from tf2_ros import TransformBroadcaster

F = ('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y')
J = ['width_left_joint', 'width_right_joint'] + [f'{c}_{k}' for c in ('front_left', 'front_right', 'rear_left', 'rear_right')
                                                   for k in ('lift_joint', 'steer_joint', 'suspension_joint')]


class Fake(Node):
    def __init__(self):
        super().__init__('smoke_fake')
        self.w = 0.0; self.lifts = [0.0] * 4; self.x = 0.0; self.wt = 0.0
        self.tfb = TransformBroadcaster(self)
        self.pj = self.create_publisher(JointState, '/joint_states', 10)
        self.pi = self.create_publisher(Imu, '/imu/data', 10)
        self.pc = self.create_publisher(PointCloud2, '/elevation_map/cells', 2)
        self.pm = self.create_publisher(Float64, '/stability/margin_deg', 10)
        self.got = {}
        for t, T in (('/track_width_offset', Float64), ('/reconfig/ride_height', Float64), ('/lift_controller/commands', Float64MultiArray),
                     ('/reconfig/status', String), ('/bt/status', String), ('/cmd_vel', Twist), ('/corner_leveler/lift_commands', Float64MultiArray),
                     ('/reconfig/speed_limit', Float64)):
            self.create_subscription(T, t, lambda m, t=t: self.got.__setitem__(t, m), 10)
        self.create_timer(0.02, self.step)
        self.create_timer(0.25, self.cells)

    def step(self):
        if '/track_width_offset' in self.got:
            self.wt = self.got['/track_width_offset'].data
        self.w += max(-0.001, min(0.001, self.wt - self.w))          # 0.05 m/s
        if '/lift_controller/commands' in self.got:
            tgt = self.got['/lift_controller/commands'].data
            self.lifts = [l + max(-0.00024, min(0.00024, t - l)) for l, t in zip(self.lifts, tgt)]
        cv = self.got.get('/cmd_vel')
        if cv is not None:
            self.x += cv.linear.x * 0.02
        js = JointState(); js.header.stamp = self.get_clock().now().to_msg(); js.name = J
        pos = [self.w, self.w]
        for i in range(4):
            pos += [self.lifts[i], 0.0, -0.01]
        js.position = pos; js.velocity = [0.0] * len(J); self.pj.publish(js)
        im = Imu(); im.orientation.w = 1.0; self.pi.publish(im)
        self.pm.publish(Float64(data=40.0))
        tf = TransformStamped(); tf.header.stamp = js.header.stamp; tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = self.x; tf.transform.rotation.w = 1.0; self.tfb.sendTransform(tf)

    def cells(self):
        xs, ys = np.meshgrid(np.arange(-0.5, 6.0, 0.05) + 0.025, np.arange(-1.0, 1.0, 0.05) + 0.025)
        x, y = xs.ravel(), ys.ravel()
        z = np.where((x > 1.5) & (x < 2.5) & (np.abs(y) > 0.255), 0.3, 0.0)
        sl = np.clip((x - 3.5) / 0.4, 0, 1) * math.tan(math.radians(20))
        z = z + sl * y
        gy = sl; gx = np.zeros_like(x)
        st = np.zeros_like(x)
        arr = np.stack([x, y, z, z * 0 + 1e-4, np.degrees(np.arctan(gy)), st, st, gx, gy], 1).astype(np.float32)
        m = PointCloud2(); m.header.frame_id = 'odom'; m.header.stamp = self.get_clock().now().to_msg()
        m.height, m.width = 1, len(x)
        m.fields = [PointField(name=f, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, f in enumerate(F)]
        m.point_step = 36; m.row_step = 36 * len(x); m.data = arr.tobytes(); self.pc.publish(m)


rclpy.init(); n = Fake()
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
t0 = time.time()
while time.time() - t0 < float(sys.argv[1] if len(sys.argv) > 1 else 40):
    time.sleep(2.0)
    st = n.got.get('/reconfig/status'); bt = n.got.get('/bt/status'); cv = n.got.get('/cmd_vel')
    s = json.loads(st.data) if st else {}
    print(f"t {time.time()-t0:5.1f} x {n.x:5.2f} w {n.w:+.3f} lifts {[round(l,3) for l in n.lifts]} target {s.get('width')},{s.get('height')} "
          f"v_lim {s.get('speed_limit')} caps {s.get('caps')} flags {s.get('flags')} | bt {bt.data[:110] if bt else None} | vx {cv.linear.x if cv else None:.3}", flush=True)
rclpy.try_shutdown()
