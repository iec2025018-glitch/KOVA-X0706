#!/usr/bin/env python3
"""rl_skill_runner: run a trained RL skill policy (numpy npz actor) on the robot / in Gazebo (24 Dec 2026).

Contract: ~/swerve_metrics/fastsim/POLICY_CONTRACT.md. Obs building / policy / skill table: rl_skill_core.py (ROS-free,
unit-tested against the fastsim env by test/test_rl_obs.py).

Interface (JSON on std_msgs/String, like /reconfig/status and /bt/goal: no new interface package)
  /rl_skill/request  {"skill": "slope_climb", "params": {...}}  start (a running skill is replaced)
                     {"cancel": true}                            stop, status 'failed' reason 'cancelled'
     params (all optional): npz, angle_deg (slope: board angle if a map / the operator knows it), axis_yaw (odom rad:
     skill x axis = uphill / line heading; default the current heading) or axis_yaw_rel (rad, relative to the current
     heading), pos0 [x, y] (robot position in the skill frame at the start, default [0, 0]), foot_dist (m to the slope foot, default 1.0 as
     in training), success_up, corridor, max_time, goal [x, y, yaw] (mt), corner (mt stuck), payload_kg
  /rl_skill/status   {"state": idle|running|succeeded|failed, "skill", "reason", "t", "elapsed", "steps", "progress",
                      "action", "flags"} at 5 Hz and on every transition
Outputs: lite_twist -> /cmd_vel (Twist) at the policy rate (20 Hz) through the swerve driver;
         mt_modules -> /rl_skill/module_cmd (Float64MultiArray 14: steer 4 rad, wheel 4 rad/s, lift 4 m, width L R m)
         at 20 Hz, applied by swerve_driver's opt-in module passthrough (module_passthrough_topic:=/rl_skill/module_cmd
         or env MASQ_DRIVER_MODULE_PASSTHROUGH; watchdog 0.2 s -> back to /cmd_vel); lifts also on
         /reconfig/corner_override (lift_arbiter owns the lifts), released (NaN) at the end.
Inputs : /imu/data (roll, pitch, gyro, specific force), odom_topic (/odom; /odometry/filtered preferred when fresh),
         /joint_states (steer, wheel, lift, suspension, width), /battery_state, /motor_model/state (currents, BMS cut),
         /reconfig/status (features.near/far.grade).
Safety (hands back = zero twist, overrides released, status failed + reason): |roll| or |pitch| > max_tilt_deg,
  tip margin < min_margin, any drive current > i_max_a for i_over_s, BMS cut, a sensor stale > stale_s, non-finite
  obs / action, max_time, the task's own failure (corridor), cancel.
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState, PointCloud2
from std_msgs.msg import Float64, Float64MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import rl_skill_core as C  # noqa: E402

NAN = float('nan')


class RLSkillRunner(Node):
    def __init__(self):
        super().__init__('rl_skill_runner')
        P = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        self.skills = {k: dict(v) for k, v in C.SKILLS.items()}
        for k, v in json.loads(P('skills_json', '{}')).items():   # overrides / new skills
            self.skills.setdefault(k, {}).update(v)
        self.max_tilt = math.radians(P('max_tilt_deg', 28.0))
        self.min_margin = P('min_margin', 0.05)
        self.i_max = P('i_max_a', 8.0)
        self.i_over_s = P('i_over_s', 2.0)
        self.stale_s = P('stale_s', 0.5)
        self.start_wait_s = P('start_wait_s', 2.0)
        self.imu_gravity = P('imu_includes_gravity', True)
        self.odom_topic = P('odom_topic', '/odom')
        self.filtered_topic = P('filtered_odom_topic', '/odometry/filtered')
        self.st = C.RobotState()
        self.active = None                     # dict while running
        self.status = dict(state='idle', skill=None, reason=None)
        self.policies = {}
        self.acc_lp = np.zeros(2)
        self.t_filtered = -1e9
        self.anchor = C.OdomAnchor()
        self.pub_cmd = self.create_publisher(Twist, P('cmd_topic', '/cmd_vel'), 10)
        self.pub_st = self.create_publisher(String, '/rl_skill/status', 10)
        self.pub_mod = self.create_publisher(Float64MultiArray, '/rl_skill/module_cmd', 10)
        self.pub_ovr = self.create_publisher(Float64MultiArray, '/reconfig/corner_override', 10)
        self.create_subscription(String, '/rl_skill/request', self.on_request, 10)
        self.create_subscription(Imu, P('imu_topic', '/imu/data'), self.on_imu, 50)
        self.create_subscription(Odometry, self.odom_topic, lambda m: self.on_odom(m, False), 50)
        if self.filtered_topic and self.filtered_topic != self.odom_topic:
            self.create_subscription(Odometry, self.filtered_topic, lambda m: self.on_odom(m, True), 50)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(BatteryState, '/battery_state', self.on_batt, 10)
        self.create_subscription(String, P('motor_state_topic', '/motor_model/state'), self.on_motor, 10)
        self.create_subscription(String, '/reconfig/status', self.on_rstatus, 10)
        self.elev = C.ElevGrid(P('elevation_resolution', 0.05)); self.elev_max_age = P('elevation_max_age_s', 2.0)
        self.create_subscription(PointCloud2, P('elevation_topic', '/elevation_map/cells'), self.on_cells, 2)
        self.ctl_timer = None
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(f'rl_skill_runner: skills {sorted(self.skills)}')

    # ------------------------------------------------------------------ time / io
    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def mark(self, k):
        self.st.stamp[k] = self.t()

    def publish_status(self, extra=None):
        s = dict(self.status, t=round(self.t(), 2))
        if self.active:
            a = self.active
            s.update(elapsed=round(self.t() - a['t0'], 2), steps=a['k'], progress=a['obs'].progress(),
                     action=[round(float(v), 3) for v in a['a']], flags=sorted(a['flags']))
        if extra:
            s.update(extra)
        self.pub_st.publish(String(data=json.dumps(s)))

    def send(self, vx, vy, wz):
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub_cmd.publish(m)

    # ------------------------------------------------------------------ subscriptions
    def on_imu(self, m):
        q = m.orientation; st = self.st
        st.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        st.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        st.gyro = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        f = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
        if np.isfinite(f).all() and np.linalg.norm(f) > 1e-3:
            cr, sr = math.cos(st.roll), math.sin(st.roll); cp, sp = math.cos(st.pitch), math.sin(st.pitch)
            Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]); Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            a = Ry @ Rx @ f - (np.array([0, 0, C.G]) if self.imu_gravity else 0.0)   # level, body-yaw axes
            now = self.t(); dt = min(max(now - getattr(self, 't_imu', now - 0.01), 1e-3), 0.1); self.t_imu = now
            self.acc_lp += (a[:2] - self.acc_lp) * min(1.0, dt / C.GEOM['acc_tau'])
            st.acc_h = self.acc_lp.copy()
        self.mark('imu')

    def on_odom(self, m, filtered):
        now = self.t()
        if not filtered:                        # contract v2 obs: the wheel-odometry twist as is
            t = m.twist.twist
            self.st.vb_wheel = np.array([t.linear.x, t.linear.y, t.angular.z])
        st = self.st; q = m.pose.pose.orientation
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if filtered:
            self.t_filtered = now
            self.anchor.filtered(x, y, yaw)
        else:
            x, y, yaw = self.anchor.from_raw(x, y, yaw)    # raw /odom pose moved into the map's frame
            if now - self.t_filtered < 0.3:     # a fresh /odometry/filtered wins (sees slip, unlike wheel odometry)
                return
        st.yaw = yaw
        st.odom_xy = np.array([x, y])
        st.vb = np.array([m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z])
        self.mark('odom')

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}; st = self.st
        def get(names, arr, default):
            if all(n in idx for n in names) and len(arr) >= len(m.name):
                return np.array([arr[idx[n]] for n in names], float)
            return default
        st.steer = get([c + '_steer_joint' for c in C.CORNERS], m.position, st.steer)
        st.w = get([c + '_wheel_joint' for c in C.CORNERS], m.velocity, st.w)
        st.lift = get([c + '_lift_joint' for c in C.CORNERS], m.position, st.lift)
        st.susp = get([c + '_suspension_joint' for c in C.CORNERS], m.position, st.susp)
        st.width = get(['width_left_joint', 'width_right_joint'], m.position, st.width)
        if all(c + '_steer_joint' in idx for c in C.CORNERS):
            self.mark('joints')

    def on_batt(self, m):
        if m.voltage == m.voltage and m.voltage > 1.0:
            self.st.vbat = float(m.voltage)

    def on_motor(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if 'i_motor' in d:
            self.st.i_motor = np.array(d['i_motor'], float)
        self.bms_cut = bool(d.get('bms_cut', False))
        if self.st.vbat is None and d.get('v_batt'):
            self.st.vbat = float(d['v_batt'])

    def on_cells(self, m):
        """/elevation_map/cells (PointCloud2 float32 x y z ..., frame odom) -> ElevGrid."""
        off = {f.name: f.offset for f in m.fields}
        if not all(k in off for k in 'xyz') or m.width * m.height == 0:
            return
        a = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
        col = lambda k: a[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0]  # noqa: E731
        self.elev.update(col('x'), col('y'), col('z'), self.t())

    def scan_fn(self, pts):
        """body-yaw points -> map heights (NaN unknown); None when the map is missing or stale."""
        if self.elev.t is None or self.t() - self.elev.t > self.elev_max_age:
            return None
        st = self.st; c, s = math.cos(st.yaw), math.sin(st.yaw)
        px = st.odom_xy[0] + c * pts[:, 0] - s * pts[:, 1]; py = st.odom_xy[1] + s * pts[:, 0] + c * pts[:, 1]
        return self.elev.sample(px, py)

    def on_rstatus(self, m):
        try:
            f = (json.loads(m.data).get('features') or {})
        except ValueError:
            return
        g = [v.get('grade') for v in f.values() if isinstance(v, dict) and v.get('grade') is not None]
        self.st.grade_deg = max(g) if g else None

    # ------------------------------------------------------------------ requests
    def on_request(self, m):
        try:
            req = json.loads(m.data)
        except ValueError:
            self.get_logger().warning(f'bad request {m.data!r}')
            return
        if req.get('cancel'):
            if self.active:
                self.finish('failed', 'cancelled')
            return
        name = req.get('skill'); params = req.get('params') or {}
        if self.active:
            self.finish('failed', 'replaced')
        spec = self.skills.get(name)
        if spec is None:
            return self.reject(name, 'unknown_skill')
        path = os.path.expanduser(params.get('npz', spec['npz']))
        try:
            if path not in self.policies:
                self.policies[path] = C.Policy(path)
            pol = self.policies[path]
        except (OSError, ValueError, KeyError) as e:
            return self.reject(name, f'no_policy: {e}')
        fam = spec['family']
        na = pol.out_dim; od = (pol.in_dim - na) // 2
        if fam == 'lite_twist':
            ob, need, ver = C.LiteObs(spec, params), (22, 3), 'lite'
        elif C.mt_version(pol) == 2:            # contract v2: tasks_env 'deployable-v1', 160
            ob, need, ver = C.MTObsV2(spec, params, scan_fn=self.scan_fn), (160, 14), 'v2'
        else:
            ob, need, ver = C.MTObs(spec, params), (87, 14), 'v1'
        if (od, na) != need:
            return self.reject(name, f'policy shape obs {od} act {na} != contract {need}')
        self.active = dict(name=name, spec=spec, params=params, pol=pol, obs=ob, stack=C.Stack(na), fam=fam,
                           t0=self.t(), t_req=self.t(), k=0, a=np.zeros(na), flags=set(), t_over=None, started=False,
                           max_time=float(params.get('max_time', spec['max_time'])))
        self.status = dict(state='running', skill=name, reason='waiting_for_sensors')
        dt = float(spec.get('dt', 0.05))
        if self.ctl_timer is not None:
            self.destroy_timer(self.ctl_timer)
        self.ctl_timer = self.create_timer(dt, self.step)
        self.get_logger().info(f'skill {name} requested ({fam} contract {ver}, {os.path.basename(path)}, params {params})')
        self.publish_status()

    def reject(self, name, reason):
        self.get_logger().warning(f'skill {name}: {reason}')
        self.status = dict(state='failed', skill=name, reason=reason)
        self.publish_status()

    def finish(self, state, reason):
        a = self.active
        self.active = None
        if self.ctl_timer is not None:
            self.destroy_timer(self.ctl_timer); self.ctl_timer = None
        for _ in range(3):
            self.send(0.0, 0.0, 0.0)
        if a and a['fam'] == 'mt_modules':
            # passthrough: wheels 0 at once, steering held (NaN); the driver's watchdog returns to /cmd_vel 0.2 s later
            self.pub_mod.publish(Float64MultiArray(data=[NAN] * 4 + [0.0] * 4 + [NAN] * 6))
            self.pub_ovr.publish(Float64MultiArray(data=[NAN] * 4))
        self.status = dict(state=state, skill=a['name'] if a else None, reason=reason)
        extra = dict(elapsed=round(self.t() - a['t0'], 2), steps=a['k'], progress=a['obs'].progress()) if a else None
        # one call site per severity (25 Dec, change_reasons/34): rclpy keys its logger context on the call site and
        # raises 'Logger severity cannot be changed between calls' when one site logs INFO and then WARN -> the runner
        # died at the first success-after-failure / failure-after-success (Yosemite steps runs: bt_timeout, then
        # no_runner_status for every later RL attempt)
        msg = f'skill {self.status["skill"]} {state}: {reason} {extra}'
        if state == 'succeeded':
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)
        self.publish_status(extra)

    # ------------------------------------------------------------------ control step
    def stale(self, now):
        for k in ('imu', 'odom', 'joints'):
            if now - self.st.stamp.get(k, -1e9) > self.stale_s:
                return k
        return None

    def step(self):
        a = self.active
        if a is None:
            return
        now = self.t(); st = self.st; ob = a['obs']; dt = float(a['spec'].get('dt', 0.05))
        s = self.stale(now)
        if not a['started']:
            if s:
                if now - a['t_req'] > self.start_wait_s:
                    self.finish('failed', f'no_{s}')
                return
            pr = a['params']; ax = pr.get('axis_yaw')
            if ax is None and pr.get('axis_yaw_rel') is not None:     # skill axis relative to the current heading
                ax = st.yaw + float(pr['axis_yaw_rel'])
            ob.start(st, axis_yaw=ax, pos0=tuple(pr.get('pos0', (0.0, 0.0))))
            a['started'] = True; a['t0'] = now
            self.status['reason'] = None
        elif s:
            return self.finish('failed', f'stale_{s}')
        else:
            ob.integrate(st, dt)
        # ---- safety
        if abs(st.roll) > self.max_tilt or abs(st.pitch) > self.max_tilt:
            return self.finish('failed', f'tilt roll {math.degrees(st.roll):.1f} pitch {math.degrees(st.pitch):.1f} deg')
        if getattr(self, 'bms_cut', False):
            return self.finish('failed', 'bms_cut')
        if st.i_motor is not None and np.max(np.abs(st.i_motor)) > self.i_max:
            a['t_over'] = a['t_over'] or now
            if now - a['t_over'] > self.i_over_s:
                return self.finish('failed', f'overcurrent {np.max(np.abs(st.i_motor)):.1f} A for {self.i_over_s} s')
        else:
            a['t_over'] = None
        if now - a['t0'] > a['max_time']:
            return self.finish('failed', f'timeout {a["max_time"]:.0f} s')
        # ---- observation, outcome, policy
        o = ob.obs(st) if a['fam'] == 'lite_twist' else ob.obs_t(st, now - a['t0'])
        margin = o[14] if a['fam'] == 'lite_twist' else (o[32] if len(o) == 87 else ob.margin(st))
        if margin < self.min_margin:
            return self.finish('failed', f'tip_margin {margin:.3f}')
        res, why = ob.outcome()
        if res:
            return self.finish(res, why)
        if not np.isfinite(o).all():
            return self.finish('failed', 'nonfinite_obs')
        x = a['stack'].first(o) if a['k'] == 0 else a['stack'].step(o, a['a'])
        act = a['pol'](x)
        if not np.isfinite(act).all():
            return self.finish('failed', 'nonfinite_action')
        a['a'] = act; a['k'] += 1
        if a['fam'] == 'lite_twist':
            self.send(*ob.action_to_twist(act))
        else:
            steer, wheel, lifts, widths = ob.action_split(act)
            self.pub_mod.publish(Float64MultiArray(data=[float(v) for v in np.concatenate([steer, wheel, lifts, widths])]))
            self.pub_ovr.publish(Float64MultiArray(data=[float(v) for v in lifts]))
            if ob.no_scan:
                a['flags'].add('no_scan')
            elif getattr(ob, 'ref_estimated', False):
                a['flags'].add('map_ref_estimated')


def main():
    rclpy.init()
    n = RLSkillRunner()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGINT shuts the context down while a control timer is mid-publish: rclpy raises RCLError ("publisher's
        # context is invalid") instead of ExternalShutdownException (same fix as reconfig_policy, 25 Dec)
        if rclpy.ok():
            raise                      # a real error while running: keep the traceback
    finally:
        try:
            if n.active and rclpy.ok():
                n.send(0.0, 0.0, 0.0)
            n.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
