"""Offline unit tests (no sim) for the board output stage: teensy_sim.py BoardModel + motor_model.py Motor.passive.

  source /opt/ros/lyrical/setup.bash; python3 test_board_mode.py [-v]
Paths can be overridden (to test a candidate before installing it): MM_PATH, TS_PATH, MM_REF_PATH.

  A  7.5 rad/s wheel, no load, rigid servo: stop time / distance / decel in DRIVE (target 0) vs BRAKE vs DISABLE,
     against the closed-form solutions of J dw/dt = -b w - a J (hand calcs in expected()).
  B  stall at the wall -> the board's own I2t trips -> BRAKE -> I2t below the re-arm level (1.0) within ~2 s, and
     CLEAR_FAULTS then re-arms the board.
  C  mode mapping of the board model (cause -> DRIVE / BRAKE / DISABLE), as in safety_core.cpp / main.cpp.
  D  bit-identity: the MotorModel node without the mode topic, and with it always 'DRIVE', publishes exactly what
     motor_model.py.pre_brake publishes on a scripted input sequence (straight, arc -> ratio caps, reversal, kerb).
  E  teensy_sim node: suite events -> output mode, and the heartbeat 'status' / '<wheel>.flags' bits it reports.
  F  board reference stage in motor_model: |target| capped at cap=, ramped at slew= (40 rad/s^2), 0 when not driven.
  G  passive load path (11 Dec T4: 11.9 rad/s 1 s after the trip): a gz-like rigid velocity joint (|effort| <= 1.5 N m)
     stalls the robot against a compliant wall, then BRAKE. The released wall preload must give only the physical
     rebound (~x wn), not the 0.3 s filtered phantom load; a constant load (slope) settles at the hand-calc speed.
"""
import importlib.util
import json
import math
import os
import random
import sys
import types
import unittest

import yaml

HOME = os.path.expanduser('~')
MM_PATH = os.environ.get('MM_PATH', f'{HOME}/ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py')
MM_REF_PATH = os.environ.get('MM_REF_PATH', f'{HOME}/swerve_metrics/masqiller_tests/results/motor_model.py.pre_brake')
TS_PATH = os.environ.get('TS_PATH', f'{HOME}/ros2_ws/src/masqiller_safety/scripts/teensy_sim.py')
CFG = f'{HOME}/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml'
sys.path.insert(0, f'{HOME}/ros2_ws/src/masqiller_safety/scripts')     # safety_core for teensy_sim


def load(name, path):
    spec = importlib.util.spec_from_loader(name, importlib.machinery.SourceFileLoader(name, path))
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


mm = load('mm_new', MM_PATH)
ts = load('teensy_sim_new', TS_PATH)
DT = 0.01
V_BATT = 3 * 4.11            # 90 % SoC OCV (yaml battery), unloaded


def yaml_cfg():
    cfg = yaml.safe_load(open(CFG))
    c = cfg['motor_model']                        # the variant name lives under the motor_model: key
    if c.get('driver'):
        c.update(cfg['drivers'][c['driver']])
    return cfg, c, cfg['variants'][c['variant']]


def motor():
    cfg, c, var = yaml_cfg()
    return mm.Motor(var, c, DT)


def ideal_effort(m):
    """the effort the sim's rigid servo shows when the external load is 0: only its inertial share (delayed as the
    model expects), so tau_L == 0 and the stop is the motor's own"""
    return m.c.get('inertial_effort_ratio', 1.0) * m.Jveh * m.acc_hist[0]


def run_stop(mode, w0=7.5, T=4.0):
    """settle at w0, then stop in `mode`; rigid servo (wheel speed = last command). Returns (t to |w| < 0.05,
    t to w == 0, wheel angle travelled, initial decel, max |current|, battery energy J)."""
    m = motor(); w = 0.0
    for _ in range(300):                                     # 3 s driving at w0
        m.filt(DT, ideal_effort(m)); w = m.step(DT, w0, w, V_BATT)
    assert abs(w - w0) < 1e-3, w
    t = 0.0; th = 0.0; t05 = t0 = None; dec0 = None; imax = 0.0; e = 0.0
    while t < T:
        m.filt(DT, ideal_effort(m)); wc0 = m.w_c
        wn = m.step(DT, 0.0, w, V_BATT) if mode == mm.DRIVE else m.passive(DT, mode, w)
        if dec0 is None: dec0 = (wc0 - m.w_c) / DT             # model state (w_out adds the 2 ms lag)
        th += 0.5 * (w + wn) * DT; t += DT; w = wn
        imax = max(imax, abs(m.i)); e += m.p_batt * DT
        if t05 is None and abs(w) < 0.05: t05 = t
        if t0 is None and m.w_c == 0.0: t0 = t                  # model state stopped (w_out lags 2 ms)
    return t05, t0, th, dec0, imax, e, m


def expected(mode, w0=7.5):
    """hand calcs, continuous time: J dw/dt = -b w - a J, b = Ko^2/R (BRAKE, DRIVE) or 0, a = Coulomb (+ supply)."""
    m = motor(); Rm, R, Ko = m.consts(); J = m.Jtot
    if mode == mm.DISABLE:
        a = Ko * m.I0 / J
        return dict(t=w0 / a, th=w0 * w0 / (2 * a), dec0=a)
    a = Ko * m.I0 / J + (Ko * V_BATT / R / J if mode == mm.DRIVE else 0.0)
    tau = J * R / (Ko * Ko)
    t = tau * math.log(1 + w0 / (a * tau))
    th = (w0 + a * tau) * tau * (1 - math.exp(-t / tau)) - a * tau * t
    return dict(t=t, th=th, dec0=w0 / tau + a, tau=tau, a=a)


class A_StopModes(unittest.TestCase):
    def test_stop_times(self):
        r = 0.04
        rows = {}
        for mode in (mm.DRIVE, mm.BRAKE, mm.DISABLE):
            t05, t0, th, dec0, imax, e, m = run_stop(mode)
            ex = expected(mode)
            rows[mode] = (t05, t0, th * r, dec0, imax, e, ex)
            print(f'  {mode:8s} model: |w|<0.05 at {t05:.3f} s, w=0 at {t0:.3f} s, {th * r * 100:.1f} cm, '
                  f'decel0 {dec0:.1f} rad/s^2, |I|max {imax:.3f} A, battery {e:+.3f} J | hand: {ex["t"]:.3f} s, '
                  f'{ex["th"] * r * 100:.1f} cm, decel0 {ex["dec0"]:.1f}')
            self.assertAlmostEqual(t0, ex['t'], delta=0.02 + 0.03 * ex['t'])         # +-1 tick + 3 % (lag, tanh)
            self.assertAlmostEqual(th * r, ex['th'] * r, delta=0.002 + 0.04 * ex['th'] * r)
            self.assertAlmostEqual(dec0, ex['dec0'], delta=0.03 * ex['dec0'] + 0.5)
        Rm, R, Ko = motor().consts()
        self.assertAlmostEqual(rows[mm.BRAKE][4], Ko * 7.5 / R, delta=0.01)          # I = Ko w / R at the start
        self.assertEqual(rows[mm.BRAKE][5], 0.0)                                      # no battery energy in BRAKE
        self.assertEqual(rows[mm.DISABLE][4], 0.0)                                    # no current when open
        self.assertLess(rows[mm.DRIVE][1], rows[mm.BRAKE][1])
        self.assertLess(rows[mm.BRAKE][1], rows[mm.DISABLE][1])

    def test_standstill_hold(self):
        """a stopped shorted motor holds a load only up to the friction Ko I0"""
        m = motor(); Rm, R, Ko = m.consts(); hold = Ko * m.I0
        for frac, moves in ((0.8, False), (1.5, True)):
            m = motor(); w = 0.0
            m.filt(DT, 0.0); m.step(DT, 0.0, 0.0, V_BATT)
            for _ in range(600):
                m.eff_p = frac * hold; m.acc_p = 0.0                  # steady external load (passive path), + = against + rotation
                w = m.passive(DT, mm.BRAKE, w)
            self.assertEqual(w != 0.0, moves, (frac, w))
            if moves:   # terminal speed of the short: Ko^2 w / R = load - friction
                self.assertAlmostEqual(abs(w), (frac - 1) * hold * R / Ko ** 2, delta=0.05)


class B_StallI2t(unittest.TestCase):
    def test_stall_then_brake(self):
        cfg, c, var = yaml_cfg()
        m = mm.Motor(var, c, DT); b = ts.BoardModel()
        frame = dict(enable=True, sw_estop=False, clear=False, axis_velocity=[True] * 4, cmd_abs=7.5 * ts.WHEEL_SCALE)
        zero = dict(frame, cmd_abs=0.0)
        t = 0.0; t_trip = None; t_rearm = None; out = ts.DRIVE; i2t_true = 0.0
        b.step(t, zero, v_batt=V_BATT)                   # armed from a zero command
        for k in range(1, 1201):                         # 12 s, 100 Hz host / motor ticks, 1 kHz board
            m.filt(DT, 0.0)
            m.step(DT, 7.5, 0.0, V_BATT) if out == ts.DRIVE else m.passive(DT, out, 0.0)           # wheel blocked
            for j in range(10):
                t += 0.001
                out = b.step(t, frame if j == 0 else None, i_motor=[m.i] * 4, v_batt=V_BATT)[0]
            if t_trip is None:
                i2t_true = max(0.0, i2t_true + (m.i ** 2 - 0.64) * DT)   # firmware I2t on the TRUE current
            if t_trip is None and b.latched & ts.F_OVERCURRENT:
                t_trip = t; i_stall = m.i; e_trip = b.i2t[0].e
            if t_trip is not None and t_rearm is None and b.i2t[0].e <= 1.0:
                t_rearm = t
                break
        print(f'  stall {i_stall:.3f} A at trip: board I2t trip after {t_trip:.2f} s, integral of the true current '
              f'{i2t_true:.3f} A^2 s (CS filter lag); BRAKE current {m.i:.3f} A; '
              f'I2t <= 1.0 after {t_rearm - t_trip:.2f} s')
        self.assertEqual(out, ts.BRAKE)
        self.assertAlmostEqual(i2t_true, 2.0, delta=0.03)
        self.assertEqual(m.i, 0.0)                                   # shorted but stopped: no current
        self.assertLess(t_rearm - t_trip, 2.0)
        self.assertAlmostEqual(t_rearm - t_trip, (e_trip - 1.0) / 0.64, delta=0.05)
        for j in range(5):                                           # CLEAR_FAULTS frames (plugin: command 0)
            t += 0.001; b.step(t, dict(zero, clear=True, axis_velocity=[False] * 4), v_batt=V_BATT)
        self.assertEqual(b.latched, 0)
        t += 0.001; self.assertEqual(b.step(t, zero, v_batt=V_BATT)[0], ts.DRIVE)


def board_run(b, t, dur, frame_fn, **kw):
    """step the board at 1 kHz with a frame every 10 ms; returns (t, output at the end, first time output changed)"""
    first = None; out0 = b.output[0]
    n = int(round(dur / 0.001))
    for j in range(n):
        t += 0.001
        f = frame_fn() if j % 10 == 0 else None
        out = b.step(t, f, **kw)[0]
        if first is None and out != out0: first = t
    return t, out, first


class C_ModeMapping(unittest.TestCase):
    def setUp(self):
        self.ok = dict(enable=True, sw_estop=False, clear=False, axis_velocity=[True] * 4, cmd_abs=0.0)
        self.b = ts.BoardModel(); self.t, out, _ = board_run(self.b, 0.0, 0.1, lambda: self.ok, v_batt=V_BATT)
        self.assertEqual(out, ts.DRIVE)

    def test_jetson_only_stop_stays_drive(self):        # cmd_vel watchdog / supervisor hard stop: target 0
        t, out, _ = board_run(self.b, self.t, 1.0, lambda: dict(self.ok, cmd_abs=0.0), v_batt=V_BATT)
        self.assertEqual(out, ts.DRIVE)

    def test_heartbeat_loss_brakes_after_100ms(self):
        last = self.b.t_host                                 # last CMD frame the board got
        t, out, first = board_run(self.b, self.t, 0.5, lambda: None, v_batt=V_BATT)
        self.assertEqual(out, ts.BRAKE); self.assertAlmostEqual(first - last, 0.101, delta=0.0011)
        self.assertEqual(self.b.state, 'WATCHDOG')

    def test_sw_estop_brakes(self):
        t, out, first = board_run(self.b, self.t, 0.1, lambda: dict(self.ok, enable=False, sw_estop=True), v_batt=V_BATT)
        self.assertEqual(out, ts.BRAKE); self.assertLessEqual(first - self.t, 0.0011)

    def test_plugin_mode_stop_brakes_wheel(self):       # plugin disarmed wheels: MODE_STOP -> vnh_brake per wheel
        t, out, _ = board_run(self.b, self.t, 0.1, lambda: dict(self.ok, axis_velocity=[False] * 4), v_batt=V_BATT)
        self.assertEqual(out, ts.BRAKE); self.assertEqual(self.b.mode, ts.DRIVE)

    def test_hw_estop_disables(self):
        t, out, first = board_run(self.b, self.t, 0.1, lambda: self.ok, estop_open=True, v_batt=V_BATT)
        self.assertEqual(out, ts.DISABLE); self.assertIn('ESTOP_HW', ts.fault_names(self.b.latched))
        t, out, _ = board_run(self.b, t, 0.1, lambda: dict(self.ok, clear=True), estop_open=True, v_batt=V_BATT)
        self.assertEqual(out, ts.DISABLE)                                    # not while pressed
        t, out, _ = board_run(self.b, t, 0.1, lambda: dict(self.ok, clear=True), v_batt=V_BATT)
        self.assertEqual(out, ts.DRIVE)

    def test_diag_disables_all(self):
        t, out, _ = board_run(self.b, self.t, 0.1, lambda: self.ok, diag_low=(False, False, True, False), v_batt=V_BATT)
        self.assertEqual(self.b.output, [ts.DISABLE] * 4)
        t, out, _ = board_run(self.b, t, 0.1, lambda: dict(self.ok, clear=True), v_batt=V_BATT)
        self.assertEqual(out, ts.DRIVE)

    def test_overcurrent_brakes(self):
        t, out, _ = board_run(self.b, self.t, 0.1, lambda: self.ok, i_motor=(6.0, 0, 0, 0), v_batt=V_BATT)
        self.assertEqual(out, ts.BRAKE); self.assertIn('OVERCURRENT', ts.fault_names(self.b.latched))

    def test_lv_stop_brakes(self):
        t, out, _ = board_run(self.b, self.t, 10.0, lambda: self.ok, v_batt=3 * 3.25)
        self.assertEqual(out, ts.BRAKE); self.assertIn('LV_STOP', ts.fault_names(self.b.latched))

    def test_no_rearm_with_nonzero_command(self):
        t, _, _ = board_run(self.b, self.t, 0.3, lambda: None, v_batt=V_BATT)            # heartbeat loss
        t, out, _ = board_run(self.b, t, 0.2, lambda: dict(self.ok, cmd_abs=500.0), v_batt=V_BATT)
        self.assertEqual(out, ts.BRAKE)
        t, out, _ = board_run(self.b, t, 0.05, lambda: self.ok, v_batt=V_BATT)
        self.assertEqual(out, ts.DRIVE)


class D_BitIdentity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import rclpy
        cls.rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
        cls.ref_mod = load('mm_ref', MM_REF_PATH)

    def run_node(self, mod, feed_mode=None):
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        n = mod.MotorModel()
        T = [1_000_000_000]
        clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
        n.get_clock = lambda: clock
        rec = []
        n.pub.publish = lambda m: rec.append(('w', list(m.data)))
        n.pub_b.publish = lambda m: rec.append(('b', m.voltage, m.current, m.percentage))
        n.pub_s.publish = lambda m: rec.append(('s', m.data))
        rnd = random.Random(7)
        names = n.W + n.ST + n.LI + n.WI
        w = [0.0] * 4; out = [0.0] * 4
        for k in range(1500):                                       # 15 s scripted
            t = k * 0.01
            if t < 3: req = [6.0] * 4                               # straight
            elif t < 6: req = [4.0, 7.5, 4.0, 7.5]                  # arc: unequal -> ratio caps
            elif t < 7: req = [0.0] * 4                             # stop
            elif t < 10: req = [-5.0, -5.0, -5.0, -5.0]             # reverse
            elif t < 12: req = [7.5] * 4                            # into a kerb below
            else: req = [rnd.uniform(-8, 8)] * 4
            if k % 2 == 0:
                n.on_cmd(types.SimpleNamespace(data=req))
            kerb = 10 <= t < 12
            w = [0.0 if kerb else (0.7 * wi + 0.3 * oi + rnd.gauss(0, 0.02)) for wi, oi in zip(w, out)]
            eff = [rnd.gauss(0.05, 0.3) + (1.2 if kerb else 0.0) for _ in range(4)]
            js = JointState(name=names, position=[rnd.uniform(-0.2, 0.2) for _ in names],
                            velocity=w + [rnd.gauss(0, 0.1) for _ in names[4:]],
                            effort=eff + [rnd.gauss(0, 0.3) for _ in names[4:]])
            n.on_js(js)
            if k == 800:               # opt-in fault path (same code in both)
                n.on_fault(types.SimpleNamespace(data=json.dumps({'faults': {'rear_left': {'mode': 'locked'}}})))
            if feed_mode is not None:
                n.on_board_mode(String(data=feed_mode))
            T[0] += 10_000_000
            n.step()
            o = [r for r in rec if r[0] == 'w']
            out = o[-1][1] if o else out
        n.destroy_node()
        return rec

    def test_identical(self):
        ref = self.run_node(self.ref_mod)
        new = self.run_node(mm)
        new_drive = self.run_node(mm, feed_mode='DRIVE')
        strip = lambda rec: [(r[0], json.dumps({k: v for k, v in json.loads(r[1]).items() if k not in ('board_mode', 'board_ref', 'board_cap')}))
                             if r[0] == 's' else r for r in rec]  # noqa: E731
        n_w = sum(1 for r in ref if r[0] == 'w')
        print(f'  {len(ref)} messages ({n_w} wheel commands) compared')
        self.assertGreater(n_w, 1400)
        # no mode topic: the wheel commands are bit-identical (== on every float). Since the 11 Dec mix2 fix (H below)
        # the motor current is kept electrically feasible, so in the reversal / random parts the reference drew a
        # phantom current: battery and current diagnostics may differ there, but only by LESS battery draw.
        wo = lambda rec: [r for r in rec if r[0] == 'w']                                  # noqa: E731
        bo = lambda rec: [r for r in rec if r[0] == 'b']                                  # noqa: E731
        # the battery voltage feeds the motor speed, so once the reference's phantom draw has sagged its battery the
        # commands drift apart slightly: bit-identical through straight / arc / stop / reverse (first 1000), close after
        self.assertEqual(wo(ref)[:1000], wo(new)[:1000])
        self.assertEqual(len(wo(ref)), len(wo(new)))
        for a, b in zip(wo(ref), wo(new)):
            for x, y in zip(a[1], b[1]):
                self.assertLess(abs(x - y), 0.05 + 0.02 * abs(x))
        self.assertEqual(len(bo(ref)), len(bo(new)))
        for a, b in zip(bo(ref), bo(new)):
            self.assertGreaterEqual(b[1], a[1] - 1e-9)       # voltage never lower than the reference's
        self.assertEqual(strip(new), strip(new_drive))       # always DRIVE: bit-identical to no topic (+ board_mode key)
        self.assertTrue(any(r[0] == 's' and 'board_mode' in r[1] for r in new_drive))
        brk = self.run_node(mm, feed_mode='BRAKE')
        self.assertNotEqual(strip(ref), strip(brk))          # sanity: the mode input is live


class E_TeensySimNode(unittest.TestCase):
    """the node's host-link mirror (plugin flags, wheel arming, mute) driving BoardModel: scripted suite events"""

    def test_events(self):
        import rclpy
        from rclpy.time import Time
        from std_msgs.msg import Bool, Empty, String
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '--log-level', 'error'])
        n = ts.TeensySim()
        T = [1_000_000_000]
        clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
        n.get_clock = lambda: clock
        modes = []
        n.pub_mode.publish = lambda m: modes.append((T[0] * 1e-9 - 1.0, m.data.split(';')[0]))
        self.assertEqual(n.pub_mode.topic_name, '/board/output_mode')
        hb = {}
        n.pub.publish = lambda m: hb.update({kv.key: kv.value for kv in m.values})
        n.pub_state.publish = lambda m: None
        n.on_motor(String(data=json.dumps(dict(i_motor=[0.3] * 4, v_batt=V_BATT))))

        def run(dur, cmd=7.5):
            for _ in range(int(round(dur / 0.01))):
                n.on_wheel_cmd(types.SimpleNamespace(data=[cmd] * 4))
                T[0] += 10_000_000; n.tick()
            return modes[-1][1]

        def first(after, mode):
            return next(t for t, m in modes if t > after and m == mode) - after
        self.assertEqual(run(0.05, 0.0), ts.DRIVE)                  # armed from zero commands
        self.assertEqual(run(1.0), ts.DRIVE)
        t = modes[-1][0]; n.on_estop(Bool(data=True))               # T2: /estop
        self.assertEqual(run(0.5), ts.BRAKE); self.assertLessEqual(first(t, ts.BRAKE), 0.0101)
        n.on_estop(Bool(data=False)); n.on_reset(Empty())
        self.assertEqual(run(0.2), ts.BRAKE)                        # plugin re-arms only from a zero command
        self.assertEqual(run(0.1, 0.0), ts.DRIVE); run(1.0)
        t = modes[-1][0]; n.on_mute(Bool(data=True))                # T1b: board silent
        self.assertEqual(run(0.5), ts.BRAKE); self.assertAlmostEqual(first(t, ts.BRAKE), 0.11, delta=0.0101)
        n.on_mute(Bool(data=False)); run(0.2, 0.0)
        self.assertEqual(run(0.5), ts.DRIVE)
        t = modes[-1][0]; n.on_button(Bool(data=True))              # T2b: mushroom
        self.assertEqual(run(0.5), ts.DISABLE); self.assertLessEqual(first(t, ts.DISABLE), 0.0101)
        n.on_reset(Empty()); self.assertEqual(run(0.2, 0.0), ts.DISABLE)          # refused while pressed
        n.on_button(Bool(data=False)); run(0.1, 0.0); n.on_reset(Empty())
        self.assertEqual(run(0.2, 0.0), ts.DRIVE)
        run(1.0)
        t = modes[-1][0]; n.on_inject(String(data='diag:2'))       # T5
        self.assertEqual(run(0.3), ts.DISABLE); self.assertLessEqual(first(t, ts.DISABLE), 0.0101)
        st = int(hb['status']); fl = [int(v) for k, v in sorted(hb.items()) if k.endswith('.flags')]
        self.assertTrue(st & ts.ST_FAULT and st & ts.ST_LATCHED, hex(st))      # what the supervisor latches on
        self.assertEqual(sum(1 for f in fl if f & ts.AX_FAULT), 1)
        n.on_reset(Empty()); self.assertEqual(run(0.2, 0.0), ts.DRIVE)
        self.assertEqual(int(hb['status']) & (ts.ST_FAULT | ts.ST_LATCHED), 0)
        t = modes[-1][0]                                            # cmd_vel watchdog: the Jetson only zeroes
        self.assertEqual(run(1.0, 0.0), ts.DRIVE)
        n.destroy_node()


class F_BoardReference(unittest.TestCase):
    def test_cap_and_ramp(self):
        import rclpy
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
        n = mm.MotorModel()
        n.on_board_mode(String(data='DRIVE;cap=7.5000;slew=40.0000'))
        self.assertEqual((n.bm_cap, n.bm_slew), (7.5, 40.0))
        n.req = [0.0] * 4; n.board_req(DT, [mm.DRIVE] * 4)
        n.req = [12.0, 4.0, -12.0, 0.0]
        refs = [n.board_req(DT, [mm.DRIVE] * 4) for _ in range(30)]
        self.assertAlmostEqual(refs[0][0], 0.4, places=9)                  # 40 rad/s^2 x 10 ms
        self.assertEqual(refs[-1], [7.5, 4.0, -7.5, 0.0])                  # capped, uncapped below, symmetric
        self.assertEqual(next(j for j, r in enumerate(refs) if r[0] == 7.5), 18)
        r = n.board_req(DT, [mm.BRAKE, mm.DRIVE, mm.DRIVE, mm.DRIVE])
        self.assertEqual(r[0], 0.0)                                        # not driven: the board resets its ref
        n.on_board_mode(String(data='DRIVE'))                              # no keys: both stages off
        n.req = [11.0] * 4
        self.assertEqual(n.board_req(DT, [mm.DRIVE] * 4), [11.0] * 4)
        n.destroy_node()


def wall_plant(mode=None, T=8.0, t_brake=6.0, k=1e5, cdamp=300.0, tau_ext=0.0, gz_ratio=0.5):
    """4 equal wheels, straight. Model at 100 Hz (MotorModel.step / step_board's common load share), plant at 1 kHz:
    rigid velocity joint limited to the URDF 1.5 N m, no slip, a wall (spring k, damper) at x = 0 and a constant
    per-wheel load tau_ext. The effort shows gz_ratio of the vehicle's inertial torque (sim: ~0.5). Returns rows
    (t, w, x)."""
    cfg, c, var = yaml_cfg()
    ms = [mm.Motor(var, c, DT) for _ in range(4)]
    r = c.get('wheel_radius', 0.04); m = c.get('vehicle_mass_kg', 14.96); Jv = m * r * r / 4
    Je = c.get('wheel_inertia', 1.45e-4) + Jv
    x, w, e_rep, t, rows = -0.05, 0.0, 0.0, 0.0, []
    while t < T - 1e-9:
        for mo in ms: mo.filt(DT, e_rep)
        if mode is None or t < t_brake:
            cm = sum(mo.direction(7.5) * mo.eff_f for mo in ms) / 4
            cmd = [mo.step(DT, 7.5, w, V_BATT, cm) for mo in ms][0]
        else:
            cp = sum(mo.direction(0.0) * mo.eff_p for mo in ms) / 4
            cmd = [mo.passive(DT, mode, w, cp) for mo in ms][0]
        es = acc = 0.0
        for _ in range(10):
            F = max(k * x + cdamp * w * r, 0.0) if x > 0 else 0.0
            tw = F * r / 4 + tau_ext
            e = max(-1.5, min(1.5, Je * (cmd - w) / 0.001 + tw)); a = (e - tw) / Je
            w += a * 0.001; x += w * r * 0.001; es += e / 10; acc += a / 10
        e_rep = es - (1 - gz_ratio) * Jv * acc
        t += DT; rows.append((t, w, x))
    return rows


class G_PassiveLoad(unittest.TestCase):
    def test_wall_preload_release(self):
        for mode in (mm.BRAKE, mm.DISABLE):
            rows = wall_plant(mode)
            pre = [rw for rw in rows if rw[0] <= 6.0 + 1e-9]; post = [rw for rw in rows if rw[0] > 6.0 + 1e-9]
            self.assertGreater(pre[-1][2], 0.0003)                   # stalled, wall compressed (preload held)
            peak = max(abs(rw[1]) for rw in post)
            w1 = abs([rw for rw in post if rw[0] <= 7.0 + 1e-9][-1][1])
            reb = pre[-1][2] - post[-1][2]
            print(f'  {mode}: preload x {pre[-1][2] * 1e3:.2f} mm, peak {peak:.2f} rad/s, |w| at +1 s {w1:.3f}, '
                  f'rebound {reb * 1e3:.1f} mm')
            self.assertLess(peak, 3.0)            # ~ the spring release x wn = 1.8 rad/s (was 20)
            self.assertLess(w1, 0.3)              # (was 12.4: the vanished preload kept driving the wheel)
            self.assertLess(reb, 0.04)            # (was 0.86 m)

    def test_constant_load_steady_state(self):
        m = motor(); Rm, R, Ko = m.consts(); kb = Ko * Ko / R
        tau = 0.128                                               # 5 deg slope per wheel (motor_model.yaml note)
        rows = wall_plant(mm.BRAKE, T=6.0, t_brake=0.0, k=0.0, tau_ext=tau)
        w_exp = -(tau - Ko * m.I0) / (kb + Ko * m.cv)
        print(f'  BRAKE on a 0.128 N m load: {rows[-1][1]:.3f} rad/s (hand calc {w_exp:.3f})')
        self.assertAlmostEqual(rows[-1][1], w_exp, delta=0.02 * abs(w_exp))
        rows = wall_plant(mm.BRAKE, T=3.0, t_brake=0.0, k=0.0, tau_ext=0.9 * Ko * m.I0)
        self.assertEqual(rows[-1][1], 0.0)                        # below the friction: held (stiction)


class H_CurrentFeasible(unittest.TestCase):
    """11 Dec mix2 dead drive: the DRIVE current is one the bridge can drive at the wheel's real speed,
    |Ko w + i R| <= V, so a wheel's battery power is <= V ilim / eta_d. The reference (pre_brake) asked up to the
    2 A limit at ~23.6 V terminal voltage when a wheel turned against its request (reverse motoring): ~52 W per wheel
    on a 12.3 V pack, which pulled the battery model under its cut-off and latched the BMS off."""
    def sweep(self, mod, n=1500):
        cfg, c, var = yaml_cfg()
        rnd = random.Random(3); worst_v = 0.0; worst_p = 0.0
        for _ in range(n):
            m = mod.Motor(var, c, DT)
            for _ in range(20):
                req = rnd.uniform(-40, 40); wm = rnd.choice([rnd.uniform(-40, 40), rnd.uniform(-300, 300)])
                m.filt(DT, rnd.uniform(-5, 5)); m.step(DT, req, wm, V_BATT)
                Rm, R, Ko = m.consts()
                worst_v = max(worst_v, abs(Ko * wm + m.i * R) - max(V_BATT - m.drop - m.vb, 0.0))
                worst_p = max(worst_p, m.p_batt)
        return worst_v, worst_p

    def test_terminal_voltage_within_supply(self):
        cfg, c, var = yaml_cfg()
        dv, p = self.sweep(mm)
        pmax = V_BATT * c.get('current_limit_a', 2.5) / c.get('driver_efficiency', 0.95)
        print(f'  feasible current: max terminal excess {dv:+.2e} V, max wheel battery power {p:.1f} W (bound {pmax:.1f})')
        self.assertLessEqual(dv, 1e-3)                       # R(T) is updated after the current: < 1 mV
        self.assertLessEqual(p, pmax + 1e-6)

    def test_reference_had_phantom_power(self):
        dv, p = self.sweep(load('mm_ref_h', MM_REF_PATH), n=300)
        print(f'  reference: terminal excess {dv:+.1f} V, wheel battery power {p:.1f} W')
        self.assertGreater(dv, 5.0)


if __name__ == '__main__':
    unittest.main(verbosity=2 if '-v' in sys.argv else 1, argv=[sys.argv[0]])
