#!/usr/bin/env python3
"""Active posture for masqiller using the four corner lifts (lead screws).

Two slow integral loops write /lift_controller/commands (FL, FR, RL, RR):

1. Load balance (twist mode): on uneven ground a 4-wheel body rests on one diagonal pair, so those two
   springs bottom out while the other two hang. The diagonal difference of spring compression
       d = (s_FL + s_RR - s_FR - s_RL) / 4
   is driven to zero by shortening the overloaded diagonal and lengthening the other one. This is the
   single degree of freedom that redistributes load without moving the body (cf. SherpaTT force
   distribution, Cordes et al. IROS 2017).
2. Body levelling (optional, level_body): IMU roll and pitch are driven toward zero by tilting the lift
   plane, which moves the centre of gravity back over the support polygon on slopes.

The common (heave) part is the ride height from /ride_height (default base_height = 0, the normal ride
height). Corrections only ever RAISE corners above that (the lighter diagonal, the downhill side), so the
body is never lifted more than needed and the centre of gravity stays low; no corner ever goes below the
ride height. Every corner command is clamped to the lift travel 0..0.080 m with anti-windup.

Speed schedule (from /cmd_vel; the lead screws move at only 12 mm/s, so this is a slow posture loop):
  rest   |cmd| <= still_speed                       full gains, raw IMU tilt (unchanged behaviour)
  drive  still_speed < |v| <= drive_level_speed     gains x drive_gain_scale, low-passed tilt and spring
         and |wz| <= drive_max_yaw_rate              diagonal (drive_tilt_tau), wider deadbands, starts
                                                     drive_start_delay s after entering the band
  hold   faster, spinning in place, or turning hard  lifts frozen (adapting under way rolled v1 over)
Always frozen while the chassis width is changing (width_hold) and, in the drive band, for guard_hold_s
after |roll| or |pitch| > guard_tilt_deg or a tilt rate > guard_tilt_rate_deg_s.
drive_level_speed <= still_speed gives the old behaviour (hold whenever moving).

Subscribes : /joint_states, /imu/data, /ride_height (std_msgs/Float64), /cmd_vel, /track_width_offset
Publishes  : /lift_controller/commands (std_msgs/Float64MultiArray), /corner_leveler/mode (std_msgs/String)
"""
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
DIAG = [1, -1, -1, 1]                     # FL and RR form one diagonal, FR and RL the other
LIFT_MAX = 0.080


class CornerLeveler(Node):
    def __init__(self):
        super().__init__('corner_leveler')
        P = lambda n, v: self.declare_parameter(n, v).value
        self.base = P('base_height', 0.0)
        self.still = P('still_speed', 0.03)                 # m/s (and rad/s): full-gain adaptation below this
        self.k_twist = P('k_twist', 1.5)                    # (m lift / s) per m of diagonal error
        self.k_level = P('k_level', 0.6)                    # (rad / s) per rad of tilt
        self.level = P('level_body', True)
        self.dead_s = P('deadband_susp', 0.001)             # m
        self.dead_t = math.radians(P('deadband_tilt_deg', 0.5))
        self.hx = P('half_wheelbase', 0.1403)
        self.hy0 = P('half_track_home', 0.238)
        # slow-drive levelling
        self.v_drive = P('drive_level_speed', 0.15)         # m/s; <= still_speed: hold whenever moving
        self.g_drive = P('drive_gain_scale', 0.4)
        self.tau = P('drive_tilt_tau', 0.8)                 # s, low-pass of roll/pitch and spring diagonal
        self.dead_s_drv = P('drive_deadband_susp', 0.003)   # m
        self.dead_t_drv = math.radians(P('drive_deadband_tilt_deg', 1.5))
        self.wz_drive = P('drive_max_yaw_rate', 0.15)       # rad/s: turning harder than this holds
        self.start_delay = P('drive_start_delay', 1.0)      # s: let the start-up pitch settle first
        self.g_tilt = math.radians(P('guard_tilt_deg', 20.0))
        self.g_rate = math.radians(P('guard_tilt_rate_deg_s', 15.0))
        self.g_hold = P('guard_hold_s', 2.0)
        self.width_hold = P('width_hold', True)
        self.width_vel = P('width_moving_speed', 0.01)      # m/s: arm faster than this = width changing
        self.width_settle = P('width_settle_s', 1.0)

        self.T = 0.0; self.theta = 0.0; self.phi = 0.0     # twist (m), pitch and roll of the lift plane (rad)
        self.susp = None; self.width = 0.0; self.rp = (0.0, 0.0); self.t_prev = None
        self.hy_ref = self.hy0                              # half track the roll angle phi refers to
        self.cmd = (0.0, 0.0, 0.0)                          # vx, vy, wz
        self.w_target = None; self.w_vel = [0.0, 0.0]; self.t_width = -1e9
        self.rp_f = None; self.d_f = None; self.rp_last = None; self.rate_f = [0.0, 0.0]
        self.t_guard = -1e9; self.t_drive = None
        self.pub = self.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        self.pub_mode = self.create_publisher(String, '/corner_leveler/mode', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 20)
        self.create_subscription(Float64, '/ride_height', self.on_height, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float64, '/track_width_offset', self.on_width, 10)
        self.create_timer(0.05, self.step)

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        names = [n + '_suspension_joint' for n in NAMES]
        if all(n in idx for n in names):
            self.susp = [m.position[idx[n]] for n in names]
        if 'width_left_joint' in idx:
            self.width = m.position[idx['width_left_joint']]
        for k, n in enumerate(('width_left_joint', 'width_right_joint')):
            if n in idx and len(m.velocity) > idx[n]:
                self.w_vel[k] = m.velocity[idx[n]]

    def on_imu(self, m):
        q = m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.rp = (roll, pitch)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def on_width(self, m):
        if self.w_target is None or abs(m.data - self.w_target) > 1e-4:
            self.t_width = self.get_clock().now().nanoseconds * 1e-9     # new width target: hold
        self.w_target = m.data

    def on_height(self, m):
        self.base = min(max(m.data, 0.0), LIFT_MAX)

    def lifts(self, T, theta, phi):
        hy = self.hy0 + self.width
        raw = [DIAG[i] * T + sx * self.hx * math.tan(theta) - sy * hy * math.tan(phi) for i, (sx, sy) in enumerate(SIGNS)]
        low = min(raw)
        return [self.base + r - low for r in raw]          # lowest corner stays at the ride height

    def width_moving(self, now):
        if any(abs(v) > self.width_vel for v in self.w_vel):
            self.t_width = now
        return now - self.t_width < self.width_settle   # until width_settle s after the arms stop

    def schedule(self, now, dt):
        """-> (mode, gain scale, deadband susp, deadband tilt, use filtered signals)"""
        vx, vy, wz = self.cmd
        if self.width_hold and self.width_moving(now):
            return 'hold_width', None
        if max(abs(vx), abs(vy), abs(wz)) <= self.still:
            self.t_drive = None
            return 'rest', (1.0, self.dead_s, self.dead_t, False)
        v = math.hypot(vx, vy)
        if self.v_drive <= self.still or v <= self.still or v > self.v_drive or abs(wz) > self.wz_drive:
            self.t_drive = None                            # fast, spin in place or hard turn: hold
            return 'hold', None
        roll, pitch = self.rp
        if (max(abs(roll), abs(pitch)) > self.g_tilt or max(abs(r) for r in self.rate_f) > self.g_rate):
            self.t_guard = now
        if now - self.t_guard < self.g_hold:
            return 'hold_guard', None
        if self.t_drive is None:
            self.t_drive = now
        if now - self.t_drive < self.start_delay:
            return 'drive_wait', None
        return 'drive', (self.g_drive, self.dead_s_drv, self.dead_t_drv, True)

    def step(self):
        if self.susp is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(max(now - self.t_prev, 0.0), 0.2) if self.t_prev is not None else 0.05
        self.t_prev = now
        s = self.susp                                  # + = spring compressed
        d = (s[0] + s[3] - s[1] - s[2]) / 4.0          # > 0: FL/RR diagonal carries more
        # low-passed tilt / diagonal for the drive band and a lightly filtered tilt rate for the guard
        a = dt / (self.tau + dt) if self.tau > 0 else 1.0
        if self.rp_f is None:
            self.rp_f, self.d_f, self.rp_last = list(self.rp), d, self.rp
        self.rp_f = [f + a * (r - f) for f, r in zip(self.rp_f, self.rp)]
        self.d_f += a * (d - self.d_f)
        if dt > 0:
            b = dt / (0.15 + dt)
            self.rate_f = [f + b * ((r - l) / dt - f) for f, r, l in zip(self.rate_f, self.rp, self.rp_last)]
        self.rp_last = self.rp

        hy = self.hy0 + self.width                     # width moved: keep the corner heights, not the angle,
        if abs(hy - self.hy_ref) > 1e-6:               # so a hold really freezes the lifts
            self.phi = math.atan(math.tan(self.phi) * self.hy_ref / hy)
            self.hy_ref = hy

        mode, sched = self.schedule(now, dt)
        self.pub_mode.publish(String(data=mode))
        T, th, ph = self.T, self.theta, self.phi
        if sched is None:                              # hold posture
            self.pub.publish(Float64MultiArray(data=[min(max(c, 0.0), LIFT_MAX) for c in self.lifts(T, th, ph)]))
            return
        g, dead_s, dead_t, filt = sched
        dd = self.d_f if filt else d
        roll, pitch = self.rp_f if filt else self.rp
        if abs(dd) > dead_s:
            T -= g * self.k_twist * dd * dt            # shorten the loaded diagonal
        if self.level:
            if abs(pitch) > dead_t:
                th += g * self.k_level * pitch * dt    # nose down (pitch > 0) -> raise the front corners
            if abs(roll) > dead_t:
                ph += g * self.k_level * roll * dt     # left side up (roll > 0) -> lower the left corners
        # anti-windup: take the whole step if it stays inside the travel; otherwise take each axis on its own
        # (pitch, roll, then twist) where it fits, so one saturated corner does not freeze the other loops
        top = max(LIFT_MAX, max(self.lifts(self.T, self.theta, self.phi)))
        fits = lambda s: max(self.lifts(*s)) <= top + 1e-9
        if fits((T, th, ph)):
            self.T, self.theta, self.phi = T, th, ph
        else:
            acc = [self.T, self.theta, self.phi]
            for i, v in ((1, th), (2, ph), (0, T)):
                trial = list(acc); trial[i] = v
                if fits(trial):
                    acc = trial
            self.T, self.theta, self.phi = acc
        cmd =[min(max(c, 0.0), LIFT_MAX) for c in self.lifts(self.T, self.theta, self.phi)]
        self.pub.publish(Float64MultiArray(data=cmd))


def main():
    rclpy.init(); n = CornerLeveler()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    except Exception:
        if rclpy.ok(): raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
