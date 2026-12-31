#!/usr/bin/env python3
"""Sim-only DC-gearmotor lift (opt-in, motor_profile:=oneleg): 25GA-370 + Hall encoder on the T8x2 screw per corner,
replacing the NEMA17 lift stepper (partner's one-leg plan, 31 Dec 2026). Stands in for lift_actuator.py:
  /lift_controller/commands (target m) -> PID on encoder counts -> PWM -> motor + screw -> /lift_controller/slewed
MOTOR NUMBERS ARE ASSUMED (cheap 25GA-370 have no datasheet; sellers give stall 1.2 .. 2 A). Gains: tuned offline by
masqiller_tests/pid/lift_tune.py, PROVISIONAL, untested on hardware. Publishes /lift_encoders and /lift_dc/state.
The classes below have no ROS imports so that lift_tune.py tunes exactly this code."""
import json
import math

# 12 V, ~400 rpm no load, 0.1 A no load, 1.5 A stall, gearbox efficiency 0.70 (assumed)
MOTOR = dict(v_nom=12.0, no_load_rpm=400.0, i0=0.10, i_stall=1.5, eta_gb=0.70, j_out=4.0e-4,
             counts_per_rev=880)        # 11 PPR x 4 x 1:20 (assumed; MEASURE) -> 440 counts/mm
LEAD = 0.002          # T8x2
ETA_SCREW = 0.30      # self-locking trapezoidal screw
TAU_0 = 0.01          # N m, bearing / screw drag without load
# 400 rpm on a 2 mm screw is only 13.3 mm/s no-load: under 40..80 N at a low battery it cannot hold the stepper
# lift's 12 mm/s, so the DC profile moves at 8 mm/s (lift_tune.py). 12 mm/s would need about a 600 rpm motor.
SPEED = 0.008
D_TAU = 0.005         # s, derivative low-pass (encoder quantisation)
ACC = 0.05            # m/s2, target ramp: without it the stop at arrival reverses the motor (2.2 A, stall is 1.5)
# provisional PID (lift_tune.py): duty per mm, per mm s, per mm/s
GAINS = dict(kp=1.0, ki=2.0, kd=0.12, kv=0.076, deadband_mm=0.02, i_max=0.6)


class DcLift:
    """Motor + self-locking screw. step() integrates at 1 ms; load_n = force the carriage carries (N, + = down)."""

    def __init__(self, x0=0.0, r_scale=1.0, k_scale=1.0, j_scale=1.0, motor=MOTOR):
        m = motor
        r = m['v_nom'] / m['i_stall']
        k = (m['v_nom'] - m['i0'] * r) / (m['no_load_rpm'] * math.pi / 30)
        self.m, self.r, self.k, self.j = m, r * r_scale, k * k_scale, m['j_out'] * j_scale
        self.theta = x0 / LEAD * 2 * math.pi
        self.w = 0.0
        self.i = 0.0

    def position(self):
        return self.theta / (2 * math.pi) * LEAD

    def counts(self):
        return int(math.floor(self.theta / (2 * math.pi) * self.m['counts_per_rev']))

    def step(self, dt, duty, v_bat, load_n=0.0):
        v = max(-1.0, min(1.0, duty)) * v_bat
        self.i = (v - self.k * self.w) / self.r if duty else 0.0
        tau_m = self.k * self.i * self.m['eta_gb']
        tau_id = load_n * LEAD / (2 * math.pi)                        # gravity: drives the screw down
        tau_f = abs(tau_id) * (1.0 / ETA_SCREW - 1.0) + TAU_0         # self-locking: friction > ideal torque
        drive = tau_m - tau_id
        if self.w == 0.0 and abs(drive) <= tau_f:
            return self.position()
        s = math.copysign(1.0, self.w if self.w else drive)
        w = self.w + dt * (drive - s * tau_f) / self.j
        if self.w * w < 0 or (self.w == 0.0 and w * s < 0):
            w = 0.0
        self.w = w
        self.theta += dt * w
        return self.position()


class LiftPID:
    """Board position loop (1 kHz): target ramped (speed, ACC) -> PID on encoder position + velocity feed-forward."""

    def __init__(self, x0_counts=0, speed=SPEED, gains=None, cpr=MOTOR['counts_per_rev']):
        self.g = dict(GAINS, **(gains or {}))
        self.mm_per_count = LEAD * 1000.0 / cpr
        self.speed = speed * 1000.0
        self.ref = x0_counts * self.mm_per_count
        self.integ = 0.0
        self.v_ref = 0.0
        self.prev = self.ref
        self.dmeas = 0.0

    def step(self, dt, target_m, counts):
        g = self.g
        meas = counts * self.mm_per_count
        rem = target_m * 1000.0 - self.ref
        acc = ACC * 1000.0
        v_des = math.copysign(min(self.speed, math.sqrt(2 * acc * abs(rem))), rem)
        self.v_ref += max(-acc * dt, min(acc * dt, v_des - self.v_ref))
        d = self.v_ref * dt
        if rem == 0.0 or (abs(rem) <= abs(d) + 1e-4 and abs(self.v_ref) <= 2 * acc * dt + 0.2):
            d, self.v_ref = rem, 0.0
        self.ref += d
        v_ref = self.v_ref
        e = self.ref - meas
        self.dmeas += dt / (D_TAU + dt) * ((meas - self.prev) / dt - self.dmeas)
        self.prev = meas
        if d == 0.0 and abs(e) <= g['deadband_mm']:
            self.integ = 0.0
            return 0.0                                                # screw self-locks: motor off
        u = g['kp'] * e + g['kv'] * v_ref + self.integ - g['kd'] * (self.dmeas - v_ref)
        if -1.0 < u < 1.0 or u * e < 0:
            self.integ = max(-g['i_max'], min(g['i_max'], self.integ + g['ki'] * e * dt))
        return max(-1.0, min(1.0, u))


JOINTS = ['front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint']


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import BatteryState, JointState
    from std_msgs.msg import Float64MultiArray, String
    rclpy.init()
    n = rclpy.create_node('lift_dc')
    # the lift joint effort is the actuator force and already excludes the sim's 150 N LIFT_SELF_LOCK friction
    # (measured 31 Dec: 16.9 N per leg = the weight above the lifts / 4), so nothing is subtracted by default
    friction = n.declare_parameter('sim_friction_n', 0.0).value
    st = dict(target=None, lifts=None, pids=None, meas=None, load=[0.0] * 4, v=11.1, cut=False, t=None, peak=0.0, k=0)
    pub = n.create_publisher(Float64MultiArray, '/lift_controller/slewed', 10)
    pub_enc = n.create_publisher(JointState, '/lift_encoders', 20)
    pub_st = n.create_publisher(String, '/lift_dc/state', 10)

    def start():
        x = st['meas'] or [0.0] * 4
        st['lifts'] = [DcLift(v) for v in x]
        st['pids'] = [LiftPID(d.counts()) for d in st['lifts']]

    def on_target(m):
        if st['cut'] or len(m.data) != 4:
            return
        st['target'] = [min(0.080, max(0.0, v)) for v in m.data]
        if st['lifts'] is None:
            start()

    def on_js(m):
        pos = dict(zip(m.name, m.position))
        if not all(j in pos for j in JOINTS):
            return
        st['meas'] = [pos[j] for j in JOINTS]
        if len(m.effort) == len(m.name):
            eff = dict(zip(m.name, m.effort))
            for i, j in enumerate(JOINTS):
                e = 0.0 if math.isnan(eff[j]) else eff[j]
                e = math.copysign(max(0.0, abs(e) - friction), e)
                st['load'][i] += 0.25 * (e - st['load'][i])

    def on_batt(m):
        cut = int(m.power_supply_health) == BatteryState.POWER_SUPPLY_HEALTH_DEAD
        if m.voltage > 6.0:
            st['v'] = float(m.voltage)
        if cut and not st['cut']:
            st['target'] = st['lifts'] = None            # unpowered: the screws hold, old targets forgotten
        st['cut'] = cut

    def step():
        now = n.get_clock().now().nanoseconds * 1e-9
        t, st['t'] = st['t'], now
        if t is None or st['lifts'] is None or st['target'] is None or now <= t:
            return
        steps = int(round(min(now - t, 0.05) * 1000))
        for _ in range(steps):
            for i, (d, p) in enumerate(zip(st['lifts'], st['pids'])):
                d.step(0.001, p.step(0.001, st['target'][i], d.counts()), st['v'], st['load'][i])
                st['peak'] = max(st['peak'], abs(d.i))
        pub.publish(Float64MultiArray(data=[d.position() for d in st['lifts']]))
        js = JointState()
        js.header.stamp = n.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [d.counts() * p.mm_per_count / 1000.0 for d, p in zip(st['lifts'], st['pids'])]
        pub_enc.publish(js)
        st['k'] += 1
        if st['k'] % 10 == 0:
            pub_st.publish(String(data=json.dumps(dict(
                t=round(now, 3), pos=[round(d.position(), 6) for d in st['lifts']], target=st['target'],
                load_n=[round(v, 1) for v in st['load']], amps=[round(d.i, 3) for d in st['lifts']],
                peak_amps=round(st['peak'], 3), v=round(st['v'], 2)))))

    n.create_subscription(Float64MultiArray, '/lift_controller/commands', on_target, 10)
    n.create_subscription(JointState, '/joint_states', on_js, 20)
    n.create_subscription(BatteryState, '/battery_state', on_batt, 10)
    n.create_timer(0.01, step)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:      # rclpy raises RCLError if SIGINT lands while it builds the wait set (shutdown only)
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
