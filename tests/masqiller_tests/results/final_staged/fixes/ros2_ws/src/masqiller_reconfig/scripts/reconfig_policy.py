#!/usr/bin/env python3
"""reconfig_policy: target track width and ride height for masqiller (roadmap D2; anticipation E3).

Decision logic: reconfig_core.py (features from the elevation map + live state -> width, height, speed limit).

Inputs
  /elevation_map/cells        sensor_msgs/PointCloud2 (elevation_mapper.py, frame odom): terrain ahead
  TF odom -> base_footprint   robot pose (map frame of the cells)
  /joint_states               measured width (width_left/right_joint) and lifts; steering angles
  /steering_controller/commands  steering targets (width changes are held while a module swings)
  imu_topic (/imu/data)       roll / pitch (proprioceptive side slope)
  /stability/margin_deg, /stability/state   live tip margin (stability_guard.py)
  /terrain/wheel_states       per-wheel OK / SLIPPING / STUCK / HANGING / BLOCKED (terrain_proprioception.py)
  /perception/mu_ahead        std_msgs/Float32 friction ahead (masqiller_perception; NaN / stale = mu_default)
  /perception/terrain_ahead   vision_msgs/Classification (optional: a no-go class ahead is flagged)
  travel_topic (/cmd_vel)     direction of travel (the last non-zero command, latched while stopped)
  /corner_leveler/width_hint  std_msgs/Float64 (corner_leveler width_hint:=true): a minimum-width requirement
  /reconfig/command           std_msgs/String JSON from the behaviour tree: {"mode": "auto" | "hold" | "set",
                              "width": m, "height": m, "heading": rad (odom, optional travel direction hint)}
Outputs
  /track_width_offset         std_msgs/Float64 (through stability_guard.py when it runs: no narrowing at low margin)
  height_topic (/ride_height) std_msgs/Float64: the base of corner_leveler.py (it adds the lean / load-balance
                              corrections on top; per-corner overrides go through lift_arbiter.py)
  /reconfig/speed_limit       std_msgs/Float64 m/s (the BT caps its velocity commands with it)
  /reconfig/ready             std_msgs/Bool: measured configuration = target
  /reconfig/status            std_msgs/String JSON: target, flags, reasons, active requirements, features summary
Parameters: reconfig_core.DEFAULTS (mode anticipatory | reactive | fixed, ...), plus imu_topic, travel_topic,
  rate (Hz), tip_from_urdf (bool), mu_timeout_s.
  Direction-aware (24 Dec): the terrain is read along the travel direction (BT heading hint, else /cmd_vel), and
  status.clear = path_clearance() (clear_m to the first never-drivable cell in the swept corridor, seen share)
  feeds the obstacle stop / blind creep (obstacle_stop, v_blind) and the BT's path_blocked check.
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import Bool, Float32, Float64, Float64MultiArray, String
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import reconfig_core as rc  # noqa: E402

LIFTS = ('front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint')
STEERS = ('front_left_steer_joint', 'front_right_steer_joint', 'rear_left_steer_joint', 'rear_right_steer_joint')
FIELDS = ('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y')
FIELDS += ('veg', 'veg_h', 'crr')   # optional (elevation_mapper veg_enabled): vegetation, see rc.vegetation_ahead


def cloud_to_cells(m):
    names = [f.name for f in m.fields]
    if not all(f in names for f in ('x', 'y', 'z', 'step_m', 'rough_m', 'grad_x', 'grad_y')):
        return None
    n = m.width * m.height
    if n == 0:
        return None
    arr = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(n, m.point_step // 4)
    off = {f.name: f.offset // 4 for f in m.fields}
    return {k: arr[:, off[k]].astype(np.float64) for k in FIELDS if k in off}


def map_fresh(now_s, recv_s, stamp_s, timeout_s, stale_s):
    """Map freshness (25 Dec, change_reasons/23) -> (fresh, why). recv_s: arrival of the last map (this node's clock),
    stamp_s: its header stamp = the mapper's DATA time (newest sensor input it fused). A map that keeps arriving with a
    stamp that stops advancing is a frozen sensor, not a fresh map. stale_s <= 0: data-time check off (old behaviour)."""
    if recv_s is None:
        return False, 'no_map'
    if now_s - recv_s >= timeout_s:
        return False, f'no_map (last map {now_s - recv_s:.1f} s ago)'
    if stale_s > 0 and stamp_s is not None and stamp_s > 0 and now_s - stamp_s > stale_s:
        return False, f'map_stale (data {now_s - stamp_s:.2f} s old > {stale_s:.2f} s: frozen sensor?)'
    return True, ''


class ReconfigPolicy(Node):
    def __init__(self):
        super().__init__('reconfig_policy')
        P = {}
        for k, v in rc.DEFAULTS.items():
            P[k] = self.declare_parameter(k, v).value
        self.pol = rc.Policy(P)
        self.P = self.pol.P
        self.rate = self.declare_parameter('rate', 5.0).value
        imu_topic = self.declare_parameter('imu_topic', '/imu/data').value
        travel_topic = self.declare_parameter('travel_topic', '/cmd_vel').value
        self.mu_timeout = self.declare_parameter('mu_timeout_s', 1.0).value
        self.map_timeout = self.declare_parameter('map_timeout_s', 2.0).value
        # 25 Dec (change_reasons/23): map data age limit (header stamp = sensor data time) and the speed cap while the
        # map is missing or stale (0 = stop; before this no_map only set a flag and the robot drove on)
        self.map_stale = self.declare_parameter('map_stale_s', 0.5).value
        self.stale_v = self.declare_parameter('stale_speed', 0.0).value
        self.t_cells_stamp = None; self.stale_why = ''
        self.steer_gate = self.declare_parameter('swing_gate_rad', 0.3).value
        self.frame_map = self.declare_parameter('map_frame', 'odom').value
        self.frame_base = self.declare_parameter('base_frame', 'base_footprint').value
        self.no_go = set(self.declare_parameter('no_go_classes', ['riverbed']).value)
        # drive-motor climb limit (climb_max_deg <= 0): derived from motor_model.yaml, re-derived with the URDF mass
        self.motor_cfg_path = self.declare_parameter('motor_model_config', '').value
        self.motor_variant = self.declare_parameter('motor_variant', '').value
        self.climb_manual = float(self.P['climb_max_deg']) > 0
        self.motor_cfg = None
        self.derive_climb(None)
        self.cells = None; self.t_cells = None
        self.js = {}; self.steer_cmd = None
        self.rp = None; self.margin = None; self.guard_state = None
        self.ws = None; self.mu = None; self.t_mu = None; self.ahead = None
        self.heading_body = None              # last travel direction in the body frame
        self.heading_hint = None              # odom-frame heading from the BT
        self.v = 0.0
        self.cmd = {}
        self.target = None                    # (w, h) last published
        self.wgate = {}                       # rc.width_gate state (last width-target change: t, direction, pose)
        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=5))
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.tip_ready = False
        self.create_subscription(PointCloud2, '/elevation_map/cells', self.on_cells, 2)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Float64MultiArray, '/steering_controller/commands', self.on_steer, 10)
        self.create_subscription(Imu, imu_topic, self.on_imu, 20)
        self.create_subscription(Float64, '/stability/margin_deg', lambda m: setattr(self, 'margin', m.data), 10)
        self.create_subscription(String, '/stability/state', lambda m: setattr(self, 'guard_state', m.data), 10)
        self.create_subscription(String, '/terrain/wheel_states', self.on_ws, 10)
        self.create_subscription(Float32, '/perception/mu_ahead', self.on_mu, 5)
        try:
            from vision_msgs.msg import Classification
            self.create_subscription(Classification, '/perception/terrain_ahead', self.on_ahead, 5)
        except ImportError:
            pass
        self.create_subscription(Twist, travel_topic, self.on_travel, 10)
        self.create_subscription(String, '/reconfig/command', self.on_command, 10)
        # corner_leveler (load_balance profile, width_hint:=true) suggests a minimum width; consumed as a requirement
        self.w_hint = None; self.t_hint = None
        self.create_subscription(Float64, '/corner_leveler/width_hint', self.on_hint, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.declare_parameter('tip_from_urdf', True).value:
            self.create_subscription(String, '/robot_description', self.on_description, qos)
        self.pub_w = self.create_publisher(Float64, '/track_width_offset', 10)
        # '/ride_height' (default): the driver applies it to all four lifts (no leveler / arbiter running). With the
        # reconfig launch: '/reconfig/ride_height', the base of corner_leveler + lift_arbiter, so the driver never
        # writes the lifts and nothing fights the leveler.
        self.pub_h = self.create_publisher(Float64, self.declare_parameter('height_topic', '/ride_height').value, 10)
        self.pub_v = self.create_publisher(Float64, '/reconfig/speed_limit', 10)
        self.pub_r = self.create_publisher(Bool, '/reconfig/ready', 10)
        self.pub_s = self.create_publisher(String, '/reconfig/status', 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f"reconfig_policy mode {self.P['mode']}, lookahead "
                               f"{self.P['lookahead'] if self.P['mode'] == 'anticipatory' else self.P['reactive_reach']} m")

    # ---------------------------------------------------------------- inputs
    def derive_climb(self, mass):
        if self.climb_manual:
            if mass is None:
                self.get_logger().info(f"climb limit {self.P['climb_max_deg']:.1f} deg (manual climb_max_deg)")
            return
        try:
            if self.motor_cfg is None:
                import yaml
                path = self.motor_cfg_path
                if not path or not os.path.exists(path):
                    from ament_index_python.packages import get_package_share_directory
                    path = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models',
                                        'motor_model.yaml')
                self.motor_cfg = yaml.safe_load(open(path))
                self.motor_cfg_path = path
            consts = None
            try:   # the A5 model's own constants function, so a bench_fit variant form is read identically
                from ament_index_python.packages import get_package_prefix
                sys.path.insert(0, os.path.join(get_package_prefix('swerve_sim_env'), 'lib', 'swerve_sim_env'))
                from motor_model import motor_constants as consts  # noqa: F811
            except Exception:  # noqa: BLE001
                consts = None
            th, info = rc.climb_limit_from_motor(self.motor_cfg, self.motor_variant, mass, self.P['v_climb'],
                                                 self.P['climb_torque_margin'], self.P['climb_v_batt'], consts=consts)
            self.P['climb_max_deg'] = th
            self.climb_info = info
            # policyfix: the speed-dependent climb limit (the governor caps the speed where the motors still climb
            # the grade; climb_limited only where not even v_creep does)
            self.P['climb_curve'] = rc.climb_curve_from_motor(
                self.motor_cfg, self.motor_variant, mass, self.P['climb_torque_margin'], self.P['climb_v_batt'],
                consts=consts, v_max=max(0.3, float(self.P['v_nominal']) + 0.02))
            info['curve'] = {f'{v:.2f}': d for v, d in self.P['climb_curve'][::5]}
            # static climb caps (24 Dec): the drive-train torque the gearbox / the URDF wheel joints allow, as a grade;
            # grip and fore-aft tip are applied per tick (Policy.climb_static: mu, width, lift)
            taus = [t for t in (float(self.P['climb_tau_cap_nm']), getattr(self, 'wheel_effort', None)) if t and t > 0]
            if taus:
                r_w = float(dict(self.motor_cfg['motor_model']).get('wheel_radius', 0.040))
                sn = 4 * self.P['climb_torque_margin'] * min(taus) / (r_w * info['mass_kg'] * rc.G)
                self.P['climb_torque_deg'] = math.degrees(math.asin(min(1.0, sn)))
                info['torque_cap_nm'] = round(min(taus), 3)
            cap, which = self.pol.climb_static(None, 0.0)
            info['static_cap'] = dict(deg=round(cap, 2), limit=which, torque_deg=round(self.P.get('climb_torque_deg', 90.0), 2))
            self.P['veg_thrust'], self.P['veg_mass'] = rc.thrust_table(   # vegetation drag check (grass fix)
                self.motor_cfg, self.motor_variant, mass, consts=consts, v_batt=self.P['climb_v_batt'])
            self.get_logger().info(f'climb limit derived from {self.motor_cfg_path}: {th:.2f} deg at '
                                   f"{info['v']} m/s ({json.dumps(info)})")
        except Exception as e:  # noqa: BLE001
            self.P['climb_max_deg'] = rc.CLIMB_FALLBACK_DEG
            self.get_logger().warning(f'climb limit not derived from motor_model.yaml ({e}); '
                                      f'fallback {rc.CLIMB_FALLBACK_DEG} deg')

    def on_description(self, m):
        try:
            import xml.etree.ElementTree as ET
            root = ET.fromstring(m.data)
            mass = sum(float(i.find('mass').get('value')) for i in root.iter('inertial') if i.find('mass') is not None)
            eff = [float(j.find('limit').get('effort')) for j in root.iter('joint') if j.get('name', '').endswith(
                '_wheel_joint') and j.find('limit') is not None and j.find('limit').get('effort')]
            self.wheel_effort = min(eff) if eff else None     # N m: the sim's wheel torque limit (climb torque cap)
            if mass > 1.0:
                self.derive_climb(mass)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'robot_description mass not read ({e})')
        if self.tip_ready:
            return
        try:
            sys.path.insert(0, self._desc_scripts())
            import tip_model
            mdl = tip_model.TipModel(m.data)
            widths = [-0.12, -0.09, -0.06, -0.03, 0.0, 0.027, 0.054, 0.081, 0.108]
            lifts = [0.0, 0.02, 0.04, 0.06, 0.08]
            self.pol.tip = rc.TipTable(mdl.table(widths, lifts), widths, lifts)
            self.tip_ready = True
            t = self.pol.tip
            self.get_logger().info('tip limits from the URDF (tip_model.py): side tip narrow/home/wide at lift 0: '
                                   f'{t.side_tip(-0.12, 0):.1f} / {t.side_tip(0, 0):.1f} / {t.side_tip(0.108, 0):.1f} deg')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'tip limits from the URDF failed ({e}); analytic A7 fallback in use')
            self.tip_ready = True

    @staticmethod
    def _desc_scripts():
        try:
            from ament_index_python.packages import get_package_prefix
            return os.path.join(get_package_prefix('masqiller_description'), 'lib', 'masqiller_description')
        except Exception:  # noqa: BLE001
            return os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts')

    def on_cells(self, m):
        c = cloud_to_cells(m)
        if c is not None:
            self.cells = c
            self.t_cells = self.get_clock().now()
            self.t_cells_stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9

    def on_js(self, m):
        for i, n in enumerate(m.name):
            self.js[n] = m.position[i]

    def on_steer(self, m):
        if len(m.data) == 4:
            self.steer_cmd = list(m.data)

    def on_imu(self, m):
        q = m.orientation
        self.rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                   math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    def on_ws(self, m):
        try:
            self.ws = json.loads(m.data)
        except ValueError:
            pass

    def on_mu(self, m):
        if math.isfinite(m.data):
            self.mu, self.t_mu = float(m.data), self.get_clock().now()

    def on_ahead(self, m):
        try:
            best = max(m.results, key=lambda r: r.score)
            self.ahead = (best.class_id, float(best.score))
        except ValueError:
            self.ahead = None

    def on_travel(self, m):
        sp = math.hypot(m.linear.x, m.linear.y)
        self.v = sp
        if sp > 0.02:
            self.heading_body = math.atan2(m.linear.y, m.linear.x)

    def on_hint(self, m):
        if math.isfinite(m.data):
            self.w_hint, self.t_hint = float(m.data), self.get_clock().now()

    def on_command(self, m):
        try:
            self.cmd = json.loads(m.data)
        except ValueError:
            return
        if 'heading' in self.cmd and self.cmd['heading'] is not None:
            self.heading_hint = float(self.cmd['heading'])

    # ---------------------------------------------------------------- helpers
    def pose(self):
        try:
            t = self.tf.lookup_transform(self.frame_map, self.frame_base, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def measured(self):
        wl, wr = self.js.get('width_left_joint'), self.js.get('width_right_joint', self.js.get('width_left_joint'))
        w = None if wl is None else 0.5 * (wl + wr)
        ls = [self.js[k] for k in LIFTS if k in self.js]
        h = min(ls) if ls else None              # the leveler only raises corners above the base: min = base
        return w, h

    def swinging(self):
        if self.steer_cmd is None or not all(k in self.js for k in STEERS):
            return False
        return max(abs(c - self.js[k]) for c, k in zip(self.steer_cmd, STEERS)) > self.steer_gate

    def worst_edge(self):
        if self.rp is None:
            return None
        r, p = self.rp
        # tilt toward each edge relative to that edge's tip limit (roll > 0: left side up -> tips to the right, '-y')
        w, h = self.measured()
        w, h = w or 0.0, h or 0.0
        t = self.pol.tip
        m_side = t.side_tip(w, h) - abs(math.degrees(r))
        m_fore = t.fore_tip(w, h) - abs(math.degrees(p))
        if m_side <= m_fore:
            return '-y' if r > 0 else '+y'
        return '+x' if p > 0 else '-x'

    # ---------------------------------------------------------------- decision
    def tick(self):
        now = self.get_clock().now()
        w_m, h_m = self.measured()
        if w_m is None or h_m is None:
            return
        bins, summary, clear = None, {}, None
        veg = None
        pose = self.pose()
        heading = None
        fresh, self.stale_why = map_fresh(now.nanoseconds * 1e-9,
                                          None if self.cells is None else self.t_cells.nanoseconds * 1e-9,
                                          self.t_cells_stamp, self.map_timeout, self.map_stale)
        if self.P['mode'] != 'fixed' and fresh and pose is not None:
            if self.heading_hint is not None and self.cmd.get('heading') is not None:
                heading = self.heading_hint
            elif self.heading_body is not None:
                heading = pose[2] + self.heading_body
            else:
                heading = pose[2]
            # travel direction in the body frame (0 forward, pi reversing, +-pi/2 sideways): the wheel bands, the
            # stop distance and the swept-corridor check (path_clearance) follow it instead of the body +x
            self.P['travel_body'] = math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))
            P = dict(self.P)
            P['width_now'] = w_m
            bins, _ = rc.features(self.cells, pose, heading, P)
            summary = self.summarize(bins)
            clear = rc.path_clearance(self.cells, pose, heading, P, w_m)
            veg = rc.vegetation_ahead(self.cells, pose, heading, P, w_m)
        mu = self.mu if (self.t_mu is not None and (now - self.t_mu).nanoseconds * 1e-9 < self.mu_timeout) else None
        states = (self.ws or {}).get('states') or []
        st = dict(w=w_m, h=h_m, v=self.v, margin=self.margin, worst_edge=self.worst_edge(),
                  roll_deg=math.degrees(self.rp[0]) if self.rp else None,
                  pitch_deg=math.degrees(self.rp[1]) if self.rp else None, mu=mu,
                  slip_count=sum(1 for s in states if s == 'SLIPPING'),
                  stuck=any(s in ('STUCK', 'HANGING', 'BLOCKED') for s in states), cmd=self.cmd, clear=clear,
                  w_hint=self.w_hint if (self.t_hint is not None and (now - self.t_hint).nanoseconds * 1e-9 < 1.0) else None)
        # policyfix: requirement memory (odom pose, travel heading, time) and the lift lean / pitch the IMU grade and
        # the ground roll are corrected by
        st.update(pose=pose if bins is not None else None, heading=heading, t=now.nanoseconds * 1e-9)
        # lift memory (rc.Policy.lift_memory): odom pose / travel heading also without a fresh map
        st['pose_odom'] = pose
        st['heading_odom'] = heading if heading is not None else (
            None if pose is None else pose[2] + (self.heading_body if self.heading_body is not None else 0.0))
        ls = [self.js.get(k) for k in LIFTS]
        if all(x is not None for x in ls):
            hx, hy = self.P['half_wheelbase'], self.P['half_track_home'] + w_m
            st['lift_pitch_deg'] = math.degrees(math.atan((ls[0] + ls[1] - ls[2] - ls[3]) / 2 / (2 * hx)))
            st['lift_roll_deg'] = math.degrees(math.atan((ls[0] + ls[2] - ls[1] - ls[3]) / 2 / (2 * hy)))
            st['lift_spread'] = max(ls) - min(ls)
        if self.target is not None:
            st['w_target'], st['h_target'] = self.target
        st['veg'] = veg
        out = self.pol.decide(bins, st)
        flags = set(out['flags'])
        if not fresh and self.P['mode'] != 'fixed':
            flags.add('no_map')
            if self.stale_why.startswith('map_stale'):
                flags.add('map_stale')
            # 25 Dec: no (fresh) map = no terrain information: cap the speed (stale_speed, default stop) and say why
            out['speed_limit'] = min(out['speed_limit'], self.stale_v)
            out['reasons'] = list(out['reasons']) + ['map_stale' if 'map_stale' in flags else 'no_map']
            self.get_logger().warning(f'{self.stale_why}: speed limit {self.stale_v:.2f} m/s until the map is fresh',
                                      throttle_duration_sec=2.0)
        if self.ahead and self.ahead[0] in self.no_go and self.ahead[1] > 0.5:
            flags.add('no_go_ahead')
        w, h = out['width'], out['height']
        if self.cmd.get('freeze_width') and self.target is not None:
            w = self.target[0]                  # wheel fault: the BT keeps the width (no dragging a dead wheel sideways)
            flags.add('width_frozen')
        # hysteresis, and no width change while a steering module swings (the width feed-forward of the driver
        # assumes the modules point where they are told)
        if self.target is not None:
            w0, h0 = self.target
            if abs(w - w0) < self.P['hysteresis_w']:
                w = w0
            if abs(h - h0) < self.P['hysteresis_h']:
                h = h0
            if w != w0 and self.swinging():
                w = w0
                flags.add('width_hold_swing')
            # stationary width gate (no width-target limit cycle while parked / blocked)
            # a narrowing a passage asks for is never held (R6: the gate's reversal hold kept 476 mm while the gap
            # requirement came back with the wheels already against the wall)
            narrow_gap = w < w0 and any(k in out['reasons'] for k in ('gap', 'gap_memory'))
            w, held = rc.width_gate(self.wgate, w, w0, now.nanoseconds * 1e-9, pose, self.v, self.P,
                                    critical='margin_critical' in flags or narrow_gap)
            if held:
                flags.add(held)
        self.target = (w, h)
        self.pub_w.publish(Float64(data=float(w)))
        self.pub_h.publish(Float64(data=float(h)))
        self.pub_v.publish(Float64(data=float(out['speed_limit'])))
        ready = abs(w_m - w) < self.P['hysteresis_w'] + 0.002 and abs(h_m - h) < self.P['hysteresis_h'] + 0.002
        self.pub_r.publish(Bool(data=bool(ready)))
        status = dict(t=round(now.nanoseconds * 1e-9, 2), mode=self.P['mode'], width=w, height=h,
                      measured=[round(w_m, 4), round(h_m, 4)], speed_limit=out['speed_limit'], ready=ready,
                      t_remaining=out['t_remaining'], flags=sorted(flags), reasons=out['reasons'], caps=out['caps'],
                      margin=None if self.margin is None else round(self.margin, 1), mu=mu, features=summary,
                      active=out['active'][:6], climb_max_deg=round(float(self.P['climb_max_deg']), 2),
                      grade_bias=getattr(self.pol, 'grade_bias', None),
                      clear=clear, heading=None if clear is None else round(heading, 3))
        status['veg'] = veg
        self.pub_s.publish(String(data=json.dumps(status)))

    @staticmethod
    def summarize(bins):
        """compact view of the bins for logging: maxima over 0-1 m and 1-2.5 m ahead."""
        out = {}
        for name, lo, hi in (('near', -0.35, 1.0), ('far', 1.0, 3.0)):
            sel = [b for b in bins if lo <= b['u'] < hi and b.get('n', 0) > 0]
            if not sel:
                continue
            f = lambda k: [b[k] for b in sel if k in b and isinstance(b[k], float) and math.isfinite(b[k])]  # noqa: E731
            out[name] = dict(
                side=round(max(f('side_deg'), key=abs), 1) if f('side_deg') else None,
                grade=round(max(f('grade_deg'), key=abs), 1) if f('grade_deg') else None,
                step=round(max(f('step_m'), key=abs), 3) if f('step_m') else None,
                rough=round(max(f('rough_m')), 3) if f('rough_m') else None,
                gap=round(min(f('gap_m')), 3) if f('gap_m') else None,
                hole=round(max([b.get('hole_m', 0.0) for b in sel]), 2))
        return out


def main():
    rclpy.init()
    n = ReconfigPolicy()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGINT shuts the context down while spin()/a timer is mid-call: rclpy then raises RCLError
        # ('context is not valid' / 'publisher's context is invalid') instead of ExternalShutdownException.
        if rclpy.ok():
            raise                      # a real error while running: keep the traceback
    finally:
        try:
            n.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
