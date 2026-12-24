"""Offline unit tests (no sim) for the board output stage: teensy_sim.py BoardModel + motor_model.py Motor.passive.

  source /opt/ros/lyrical/setup.bash; python3 test_board_mode.py [-v]
Paths can be overridden (to test a candidate before installing it): MM_PATH, TS_PATH, MM_REF_PATH, and MASQ_SRC
(the workspace src the defaults and the motor_model.yaml / safety_core come from; default ~/ros2_ws/src).

  A  7.5 rad/s wheel, no load, rigid servo: stop time / distance / decel in DRIVE (target 0) vs BRAKE vs DISABLE,
     against the closed-form solutions of J dw/dt = -b w - a J (hand calcs in expected()).
  B  stall at the wall -> the board's own I2t trips -> BRAKE -> I2t below the re-arm level (1.0) within ~2 s, and
     CLEAR_FAULTS then re-arms the board.
  C  mode mapping of the board model (cause -> DRIVE / BRAKE / DISABLE), as in safety_core.cpp / main.cpp.
  D  identity: the MotorModel node without the mode topic, and with it always 'DRIVE', publishes exactly what
     motor_model.py.pre_brake publishes on a scripted input sequence (straight, arc -> ratio caps, reversal, kerb)
     until the first braking event (arc start, 3 s), close after it (currents are feasible + counted in plugging).
  E  teensy_sim node: suite events -> output mode, and the heartbeat 'status' / '<wheel>.flags' bits it reports.
  F  board reference stage in motor_model: |target| capped at cap=, ramped at slew= (40 rad/s^2), 0 when not driven.
  G  passive load path (11 Dec T4: 11.9 rad/s 1 s after the trip): a gz-like rigid velocity joint (|effort| <= 1.5 N m)
     stalls the robot against a compliant wall, then BRAKE. The released wall preload must give only the physical
     rebound (~x wn), not the 0.3 s filtered phantom load; a constant load (slope) settles at the hand-calc speed.
  H  DRIVE current feasible at the wheel's real speed (mix2) + plugging current (post-group-3 bundle).
  I  standstill load (self-lock fix, Rubicon A2): a wheel the rigid servo holds at 0 shows a constraint reaction with
     4-wheel preload; zero command -> ~0 A on flat / gravity hold current on 1.16 deg (was stall current), a command
     breaks away (was a deadlock: never moved), slope ladder climb / hold limits unchanged (<= 0.3 deg), a real stall
     stays stalled (no creep), steer / direction change drops the stall memory, node wiring (IMU slope, URDF mass).
  J  gravity load source (terrain-load fix, 11 Dec: regress 18:22 motor tau_load 0.3044 N m on the 10 deg board =
     m g r sin(11.97 deg body pitch) / 4, joint effort 0.2548): contact-plane correction with the real URDF (xacro)
     -- body leaning 2 deg on its suspension / lifts on a 10 deg slope (pitch and roll) -> the load is m g r sin 10 / 4;
     flat plane under the body -> the old formula exactly; gz ground-truth fallback (no /imu/data, sensors:=false:
     the slope load was 0) with a real gz.msgs Pose_V; IMU preferred in auto, 'imu' ignores gt, no source -> 0 + one
     warning; the gz-transport subscription thread (own partition, no sim).
  K  roll-back (11 Dec, slope ladder 15-25 deg: creep 0.0 / v_end ~0 = the rigid servo holding an overloaded wheel):
     back-driven gain G_b from the yaml (hand calc), DRIVE roll-back at full command / zero command / downhill request
     -> the quasi-static equilibrium speed by hand calc, 10 deg held in the gearbox dead band (and rolled back with a
     better mesh), 3 deg held in DRIVE, BRAKE 25 / 3 deg and DISABLE at the hand-calc speed / acceleration, kerb
     reaction never rolls back, flat DRIVE bit-identical to the pre-rollback model, rollback: false bit-identical
     (node incl. BRAKE / DISABLE on a slope, Motor fuzz), node wiring (IMU slope -> roll-back, plugging current, diag).
  Classes A / G use the passive gain gbp (G_b with roll-back, exactly 1.0 without) in their hand calcs.
  Env (staged candidates): MM_CFG = the motor_model.yaml to use (default: the one under MASQ_SRC), MM_PREROLL_PATH =
  the pre-rollback motor_model.py for the K identities (default: bundle/staging_rollback/base/motor_model.py).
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
SRC = os.path.expanduser(os.environ.get('MASQ_SRC', f'{HOME}/ros2_ws/src'))
MM_PATH = os.environ.get('MM_PATH', f'{SRC}/swerve_sim_env/scripts/roboterrain/motor_model.py')
MM_REF_PATH = os.environ.get('MM_REF_PATH', f'{HOME}/swerve_metrics/masqiller_tests/results/motor_model.py.pre_brake')
TS_PATH = os.environ.get('TS_PATH', f'{SRC}/masqiller_safety/scripts/teensy_sim.py')
CFG = os.environ.get('MM_CFG', f'{SRC}/swerve_sim_env/config/masqiller_models/motor_model.yaml')
# 24 Dec 2026: motor_model.yaml default became the 555 (gm37_555pm_12v_250rpm_enc). These board-mode / stall / roll-back
# scenarios are dimensioned on the JGB37-520 330 rpm (e.g. 4.9 deg = its hold + 0.5, 20/25 deg roll-back, back-driven
# wheel speeds to 300 rad/s, URDF 14.957 / 15.587 kg), so the fixture pins that motor: a copy of the yaml with
# motor_model.variant = MM_VARIANT (default jgb37_520_12v_330rpm; MM_VARIANT='' = the yaml default as is) and the URDF
# with drive_motor:=MM_DRIVE_MOTOR (default 520). They test the model logic, not the motor choice.
FIXTURE_VARIANT = os.environ.get('MM_VARIANT', 'jgb37_520_12v_330rpm')
FIXTURE_DRIVE_MOTOR = os.environ.get('MM_DRIVE_MOTOR', '520')
if FIXTURE_VARIANT:
    import tempfile
    _fc = yaml.safe_load(open(CFG)); _fc['motor_model']['variant'] = FIXTURE_VARIANT
    _fd, _fp = tempfile.mkstemp(prefix='test_board_mode_cfg_', suffix='.yaml')
    with os.fdopen(_fd, 'w') as _f:
        yaml.safe_dump(_fc, _f)
    CFG = _fp
    import atexit
    atexit.register(lambda p=_fp: os.path.exists(p) and os.unlink(p))
MM_PREROLL_PATH = os.environ.get('MM_PREROLL_PATH', f'{HOME}/swerve_metrics/bundle/staging_rollback/base/motor_model.py')
sys.path.insert(0, f'{SRC}/masqiller_safety/scripts')     # safety_core for teensy_sim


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
    gp = 1.0 if mode == mm.DRIVE else getattr(m, 'gbp', 1.0)      # passive: back-driven gearbox gain (class K)
    if mode == mm.DISABLE:
        a = gp * Ko * m.I0 / J
        return dict(t=w0 / a, th=w0 * w0 / (2 * a), dec0=a)
    a = gp * Ko * m.I0 / J + (Ko * V_BATT / R / J if mode == mm.DRIVE else 0.0)
    tau = J * R / (gp * Ko * Ko)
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
        """a stopped shorted motor holds a load only up to the friction gbp Ko I0 (gbp: back-driven gain, class K)"""
        m = motor(); Rm, R, Ko = m.consts(); gp = getattr(m, 'gbp', 1.0); hold = gp * Ko * m.I0
        for frac, moves in ((0.8, False), (1.5, True)):
            m = motor(); w = 0.0
            m.filt(DT, 0.0); m.step(DT, 0.0, 0.0, V_BATT)
            for _ in range(600):
                m.eff_p = frac * hold; m.acc_p = 0.0                  # steady external load (passive path), + = against + rotation
                w = m.passive(DT, mm.BRAKE, w)
            self.assertEqual(w != 0.0, moves, (frac, w))
            if moves:   # terminal speed of the short: gbp Ko^2 w / R = load - friction
                self.assertAlmostEqual(abs(w), (frac - 1) * hold * R / (gp * Ko ** 2), delta=0.05)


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

    def run_node(self, mod, feed_mode=None, sl=False):
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        n = mod.MotorModel()
        if hasattr(n, 'sl_on'):        # standstill_load: 'reaction' for the identity (the fix is class I)
            n.sl_on = sl
            for mo in n.m: mo.sl_on = sl
        if hasattr(n, 'rb_on'):        # roll-back off for the identity (its physics + identities are class K; on, the
            n.rb_on = False            # node would look for an attitude source: gz ground truth after 0.5 s)
            for mo in n.m: mo.init_rollback(dict(mo.c, rollback=False))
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
        # no mode topic: the wheel commands are bit-identical (== on every float) until the battery paths part.
        # The current only reaches the wheel dynamics through the battery voltage. Two current changes since the
        # reference: the 11 Dec mix2 fix (H below) keeps the current electrically feasible, so in the reversal /
        # random parts the reference drew a phantom current (its battery sags far more); and the plugging fix
        # (post-group-3 bundle, bms_cut_audit.md) no longer caps braking / back-driven currents at the forward-motoring
        # torque bound, so from the first braking event (arc start, 3 s: two wheels slow from 6 to 4 rad/s) the new
        # model draws the plugging current the reference hid (here <= 0.11 mV of pack sag, |dw| <= 0.0011 rad/s).
        wo = lambda rec: [r for r in rec if r[0] == 'w']                                  # noqa: E731
        bo = lambda rec: [r for r in rec if r[0] == 'b']                                  # noqa: E731
        self.assertEqual(wo(ref)[:300], wo(new)[:300])       # straight: bit-identical up to the first braking
        self.assertEqual(len(wo(ref)), len(wo(new)))
        for a, b in zip(wo(ref), wo(new)):
            for x, y in zip(a[1], b[1]):
                self.assertLess(abs(x - y), 0.05 + 0.02 * abs(x))
        self.assertEqual(len(bo(ref)), len(bo(new)))
        dv = [b[1] - a[1] for a, b in zip(bo(ref), bo(new))]
        print(f'  pack voltage new - reference: min {1e3 * min(dv):+.3f} mV (plugging counted), '
              f'max {1e3 * max(dv):+.1f} mV (reference phantom)')
        self.assertGreaterEqual(min(dv), -1e-3)              # extra plugging draw: < 1 mV of pack sag
        self.assertGreater(max(dv), 0.05)                    # the reference's phantom sag is still avoided
        self.assertEqual(strip(new), strip(new_drive))       # always DRIVE: bit-identical to no topic (+ board_mode key)
        self.assertTrue(any(r[0] == 's' and 'board_mode' in r[1] for r in new_drive))
        brk = self.run_node(mm, feed_mode='BRAKE')
        self.assertNotEqual(strip(ref), strip(brk))          # sanity: the mode input is live
        # standstill_load motion (the default; its physics is class I) on the same script: it changes only what a HELD
        # wheel uses as load, and this script's efforts are noise (no inertial share, no physics), so it is held to a
        # sanity band only: the old path let the held noise (+0.1 N m) and the decaying commanded deceleration assist
        # the reverse start at 7 s (up to ~1.8 rad/s faster ramp) and the random part (12-15 s) inherit the kerb load
        sl = wo(self.run_node(mm, sl=True))
        self.assertEqual(len(sl), len(wo(ref)))
        dd = [max(abs(x - y) for x, y in zip(a[1], b[1])) for a, b in zip(wo(ref), sl)]
        print(f'  standstill_load motion vs reference: max |dw| {max(dd):.2f} rad/s (straight 0-3 s: '
              f'{max(dd[:300]):.3f}, kerb 10-12 s: {max(dd[1000:1200]):.3f})')
        self.assertTrue(all(math.isfinite(x) and abs(x) <= 8.05 for b in sl for x in b[1]))
        self.assertLess(max(dd[:300]), 0.3)                  # straight start: only the held first sample differs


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


def wall_plant(mode=None, T=8.0, t_brake=6.0, k=1e5, cdamp=300.0, tau_ext=0.0, gz_ratio=0.5, cx=None):
    """4 equal wheels, straight. Model at 100 Hz (MotorModel.step / step_board's common load share), plant at 1 kHz:
    rigid velocity joint limited to the URDF 1.5 N m, no slip, a wall (spring k, damper) at x = 0 and a constant
    per-wheel load tau_ext. The effort shows gz_ratio of the vehicle's inertial torque (sim: ~0.5). Returns rows
    (t, w, x)."""
    cfg, c, var = yaml_cfg()
    c = dict(c, **(cx or {}))                                 # cx: extra config (class K)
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
        m = motor(); Rm, R, Ko = m.consts(); gp = getattr(m, 'gbp', 1.0); kb = gp * Ko * Ko / R
        tau = 0.128                                               # 5 deg slope per wheel (motor_model.yaml note)
        rows = wall_plant(mm.BRAKE, T=6.0, t_brake=0.0, k=0.0, tau_ext=tau)
        w_exp = -(tau - gp * Ko * m.I0) / (kb + gp * Ko * m.cv)
        print(f'  BRAKE on a 0.128 N m load: {rows[-1][1]:.3f} rad/s (hand calc {w_exp:.3f})')
        self.assertAlmostEqual(rows[-1][1], w_exp, delta=0.02 * abs(w_exp))
        rows = wall_plant(mm.BRAKE, T=3.0, t_brake=0.0, k=0.0, tau_ext=0.9 * gp * Ko * m.I0)
        self.assertEqual(rows[-1][1], 0.0)                        # below the friction: held (stiction)


class H_CurrentFeasible(unittest.TestCase):
    """11 Dec mix2 dead drive: the DRIVE current is one the bridge can drive at the wheel's real speed,
    |Ko w + i R| <= V, so a wheel's battery power is <= V ilim / eta_d. The reference (pre_brake) asked up to the
    2 A limit at ~23.6 V terminal voltage when a wheel turned against its request (reverse motoring): ~52 W per wheel
    on a 12.3 V pack, which pulled the battery model under its cut-off and latched the BMS off."""
    def sweep(self, mod, n=1500, plug=None):
        """worst terminal-voltage excess (V) and wheel battery power (W). The bound uses the resistance the step
        itself used (R(T) is updated after the current: with the plugging currents the heating of one 10 ms step
        moves R by up to ~25 mV x i). plug: list that collects (stall power V^2/R, battery power) per sample."""
        cfg, c, var = yaml_cfg()
        rnd = random.Random(3); worst_v = 0.0; worst_p = 0.0
        for _ in range(n):
            m = mod.Motor(var, c, DT)
            for _ in range(20):
                req = rnd.uniform(-40, 40); wm = rnd.choice([rnd.uniform(-40, 40), rnd.uniform(-300, 300)])
                m.filt(DT, rnd.uniform(-5, 5))
                Rm, R, Ko = m.consts()
                m.step(DT, req, wm, V_BATT)
                Vd = max(V_BATT - m.drop - m.vb, 0.0)
                worst_v = max(worst_v, abs(Ko * wm + m.i * R) - Vd)
                worst_p = max(worst_p, m.p_batt)
                if plug is not None:
                    plug.append((Vd * Vd / R, m.p_batt))
        return worst_v, worst_p

    def test_terminal_voltage_within_supply(self):
        cfg, c, var = yaml_cfg()
        dv, p = self.sweep(mm)
        pmax = V_BATT * c.get('current_limit_a', 2.5) / c.get('driver_efficiency', 0.95)
        print(f'  feasible current: max terminal excess {dv:+.2e} V, max wheel battery power {p:.1f} W (bound {pmax:.1f})')
        self.assertLessEqual(dv, 1e-9)                       # with the R the step used: exact
        self.assertLessEqual(p, pmax + 1e-6)

    def test_plugging_current(self):
        """post-group-3 bundle (bms_cut_audit.md): braking / back-driven, a real bridge drives up to the feasible
        bound (V + Ko|w|) / R (capped at the driver limit), and the pack then supplies more than the stall power
        V^2 / R. The former torque clip held these currents at ~eta i_rm / ~eta^2 i_fm: never above the stall power
        (sweep: 16.0 W max). The bound itself is test_terminal_voltage_within_supply."""
        eta_d = yaml_cfg()[1].get('driver_efficiency', 0.95)
        plug = []
        self.sweep(mm, n=400, plug=plug)
        p_stall = max(p[0] for p in plug) / eta_d
        n_above = sum(1 for p in plug if p[1] > p_stall + 1.0)
        print(f'  plugging: {n_above} of {len(plug)} samples above the stall power {p_stall:.1f} W '
              f'(max {max(p[1] for p in plug):.1f} W)')
        self.assertGreater(n_above, 0)

    def test_reference_had_phantom_power(self):
        dv, p = self.sweep(load('mm_ref_h', MM_REF_PATH), n=300)
        print(f'  reference: terminal excess {dv:+.1f} V, wheel battery power {p:.1f} W')
        self.assertGreater(dv, 5.0)


def held_plant(segs, grade_deg=0.0, P0=(0.0,) * 4, delta=0.002, mode='motion', imu=True, var=None, V=V_BATT,
               gz_ratio=0.5, cx=None):
    """4 wheels, straight, the node's DRIVE common-load path (filt with w_meas / request, mean load, step), plant at
    1 kHz: rigid velocity joint (|effort| <= 1.5 N m), no slip, slope load tg (+ = against forward) and a per-wheel
    preload P0 that the rigid servos hold at standstill and that is released by delta (m) of travel (the wind-up of
    four velocity-held wheels on a rigid chassis; Rubicon A2: +0.08 / 0.16 / 0.14 / 0.08 N m held, gravity -0.03).
    The joint effort shows the external torque + gz_ratio of the vehicle's inertial torque. segs: (seconds, request
    rad/s). Returns rows (t, req, w, x, [i], tau_L, tau_av) and the motors."""
    cfg, c, v0 = yaml_cfg()
    c = dict(c, standstill_load=mode, **(cx or {}))         # cx: extra config (class K)
    ms = [mm.Motor(var or v0, c, DT) for _ in range(4)]
    r = c.get('wheel_radius', 0.04); m = c.get('vehicle_mass_kg', 14.96); Jv = m * r * r / 4
    Je = c.get('wheel_inertia', 1.45e-4) + Jv
    tg = m / 4 * 9.81 * r * math.sin(math.radians(grade_deg))
    w = x = t = 0.0; e_rep = [tg + p for p in P0]; rows = []
    for dur, req in segs:
        for _ in range(int(round(dur / DT))):
            for mo, e in zip(ms, e_rep):
                mo.g_static = tg if imu else 0.0
                mo.filt(DT, e, w, req)
            cm = sum(mo.direction(req) * (mo.eff_f + mo.grav) for mo in ms) / 4
            cmd = [mo.step(DT, req, w, V, cm) for mo in ms][0]
            es = [0.0] * 4; acc = 0.0
            for _ in range(10):
                rel = max(0.0, 1 - abs(x) / delta) if delta > 0 else 0.0
                ext = [tg + p * rel for p in P0]; me = sum(ext) / 4
                e = max(-1.5, min(1.5, Je * (cmd - w) / 0.001 + me)); a = (e - me) / Je
                w += a * 0.001; x += w * r * 0.001; acc += a / 10
                for k in range(4): es[k] += (e - me + ext[k]) / 10
            e_rep = [v - (1 - gz_ratio) * Jv * acc for v in es]
            t += DT; rows.append((t, req, w, x, [mo.i for mo in ms], ms[0].tau_L, ms[0].tau_av))
    return rows, ms


A2_PRELOAD = (0.13, 0.21, 0.19, 0.13)       # held reaction on -1.16 deg: mean 0.135 N m > the ~0.118 available


class I_StandstillLoad(unittest.TestCase):
    def test_zero_command_current(self):
        m = motor(); Rm, R, Ko = m.consts()
        K = m.c.get('vehicle_mass_kg', 14.96) / 4 * 9.81 * m.c.get('wheel_radius', 0.04)
        for grade in (0.0, -1.16):
            res = {}
            for mode in ('reaction', 'motion'):
                rows, _ = held_plant([(2.0, 0.0)], grade, A2_PRELOAD, mode=mode)
                res[mode] = sum(sum(abs(i) for i in rw[4]) / 4 for rw in rows[-50:]) / 50
            hold = K * abs(math.sin(math.radians(grade))) / (Ko * m.eta)   # gravity share, the step() convention
            print(f'  {grade:+.2f} deg, preload {sum(A2_PRELOAD) / 4:.3f} N m, zero command: |I| reaction '
                  f'{res["reaction"]:.3f} A, motion {res["motion"]:.3f} A (gravity hold {hold:.3f} A)')
            self.assertGreater(res['reaction'], 1.0)                  # the bug: stall current at zero command
            self.assertAlmostEqual(res['motion'], hold, delta=0.02)   # flat: 0 A
            self.assertLess(res['motion'], 0.4)

    def test_breakaway_with_preload(self):
        for mode, imu in (('reaction', True), ('motion', True), ('motion', False)):
            rows, _ = held_plant([(1.0, 0.0), (3.0, 5.0)], -1.16, A2_PRELOAD, mode=mode, imu=imu)
            print(f'  vx 0.2 on -1.16 deg with preload, {mode} imu={imu}: {rows[-1][3]:.3f} m, w {rows[-1][2]:.2f}')
            if mode == 'reaction':
                self.assertLess(rows[-1][3], 0.005)                   # the deadlock (A2: 0.00 m)
            else:
                self.assertGreater(rows[-1][3], 0.45)                 # breaks away, cruises at the request
                self.assertAlmostEqual(rows[-1][2], 5.0, delta=0.05)

    def test_slope_limits_unchanged(self):
        """slope ladder (start held 1 s, then 0.1 m/s uphill): the max grade that still reaches 0.1 m/s and the max
        grade that moves at all, motion vs reaction (<= 0.3 deg) and vs the steady-line hand calc (<= 0.5 deg)"""
        cfg, c, _ = yaml_cfg()

        def limit(pred, lo=0.0, hi=15.0):
            for _ in range(14):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if pred(mid) else (lo, mid)
            return lo
        for vn in ('jgb37_520_12v_330rpm', 'jgb37_520_12v_330rpm_eta06'):
            var = cfg['variants'][vn]; m = mm.Motor(var, c, DT); Rm, R, Ko = m.consts()
            K = c.get('vehicle_mass_kg', 14.96) / 4 * 9.81 * c.get('wheel_radius', 0.04)
            hand = [math.degrees(math.asin(Ko * m.eta * ((V_BATT - Ko * w) / R - m.I0) / K)) for w in (2.5, 0.0)]
            lim = {}
            for mode, imu in (('reaction', True), ('motion', True), ('motion', False)):
                run = lambda g: held_plant([(1.0, 0.0), (6.0, 2.5)], g, mode=mode, imu=imu, var=var)[0]  # noqa: E731
                lim[(mode, imu)] = (limit(lambda g: sum(rw[2] for rw in run(g)[-100:]) / 100 >= 2.45),
                                    limit(lambda g: run(g)[-1][2] > 0.05))
            print(f'  {vn}: climb@0.1 m/s / moves  hand {hand[0]:.2f} / {hand[1]:.2f}, ' +
                  ', '.join(f'{md}{"" if imu else " no-IMU"} {a:.2f} / {b:.2f}' for (md, imu), (a, b) in lim.items()))
            for key in (('motion', True), ('motion', False)):
                for j in (0, 1):
                    self.assertAlmostEqual(lim[key][j], lim[('reaction', True)][j], delta=0.3)
                    self.assertAlmostEqual(lim[key][j], hand[j], delta=0.5)

    def test_real_stall_stays(self):
        """too steep (hold + 0.5 deg), no IMU (worst case: the first start does not know the slope): one short lurch,
        then the motion load keeps it stalled at stall current, no creep cycle"""
        rows, _ = held_plant([(1.0, 0.0), (12.0, 2.5)], 4.9, mode='motion', imu=False)
        x3 = [rw[3] for rw in rows if rw[0] <= 4.0 + 1e-9][-1]
        print(f'  4.9 deg no IMU: lurch {x3 * 100:.1f} cm, then {(rows[-1][3] - x3) * 1e3:.2f} mm in 9 s, '
              f'|I| {abs(rows[-1][4][0]):.2f} A')
        self.assertLess(x3, 0.15)
        self.assertLess(abs(rows[-1][3] - x3), 1e-3)
        self.assertGreater(abs(rows[-1][4][0]), 1.0)
        rows, _ = held_plant([(1.0, 0.0), (6.0, 2.5)], 4.9, mode='motion', imu=True)
        self.assertLess(rows[-1][3], 0.002)                          # with the IMU slope: no lurch at all

    def test_memory_released(self):
        """the stall memory applies only to the same request direction and steer angle; zero request -> static"""
        m = motor(); m.filt(DT, 0.0, 0.0, 0.0)
        m.mv = (0.5, 0.0, 1.0, 0.0); m.g_static = 0.02
        m.filt(DT, 0.9, 0.0, 3.0); self.assertEqual(m.eff_f, 0.5)            # same direction / steer: the stall load
        m.filt(DT, 0.9, 0.0, -3.0); self.assertEqual(m.eff_f, 0.02)          # reversed: static (slope) only
        m.filt(DT, 0.9, 0.0, 0.0); self.assertEqual(m.eff_f, 0.02)           # zero request: static
        m.steer = 0.5; m.filt(DT, 0.9, 0.0, 3.0); self.assertEqual(m.eff_f, 0.02)   # steered away
        m.steer = 0.0; m.filt(DT, 0.9, 0.0, 3.0); self.assertEqual(m.eff_f, 0.5)
        m.filt(DT, 0.9, 1.0, 3.0); self.assertNotEqual(m.eff_f, 0.5)        # turning: the effort is a load again

    def test_node_wiring(self):
        """MotorModel node: IMU slope (URDF mass), steer from /joint_states, held reaction ignored, breakaway"""
        import rclpy
        from rclpy.time import Time
        from sensor_msgs.msg import Imu, JointState
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
        n = mm.MotorModel()
        self.assertTrue(n.sl_on)
        T = [1_000_000_000]
        clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
        n.get_clock = lambda: clock
        out = [[0.0] * 4]; st = []
        n.pub.publish = lambda msg: out.append(list(msg.data))
        n.pub_b.publish = lambda msg: None
        n.pub_s.publish = lambda msg: st.append(json.loads(msg.data))
        n.on_urdf(String(data='<robot><link name="a"><inertial><mass value="15.587"/></inertial></link></robot>'))
        self.assertAlmostEqual(n.mass, 15.587)
        th = math.radians(1.16) / 2                     # nose down 1.16 deg (A2): gravity pulls forward
        imu = Imu(); imu.orientation.w = math.cos(th); imu.orientation.y = math.sin(th)
        names = n.W + n.ST + n.LI + n.WI
        w = 0.0
        for k in range(300):                            # 1 s zero command, then vx 0.2 (5 rad/s)
            req = 0.0 if k < 100 else 5.0
            n.on_cmd(types.SimpleNamespace(data=[req] * 4)); n.on_imu(imu)
            moving = abs(w) > 0.05
            eff = [0.0] * 4 if moving else [-0.03 + p for p in A2_PRELOAD]
            n.on_js(JointState(name=names, position=[0.0] * len(names), velocity=[w] * 4 + [0.0] * (len(names) - 4),
                               effort=eff + [0.0] * (len(names) - 4)))
            T[0] += 10_000_000; n.step()
            w = out[-1][0]                              # rigid servo: the wheel turns at the model's command
            if k == 99:
                i0 = st[-1]['i_motor']
        g = 15.587 / 4 * 9.81 * 0.04 * math.sin(math.radians(1.16))
        print(f'  node: g_static {n.m[0].g_static:+.4f} N m (URDF mass: {-g:+.4f}), zero-command I {i0}, '
              f'cmd after 2 s {out[-1][0]:.2f} rad/s')
        self.assertAlmostEqual(n.m[0].g_static, -g, delta=2e-4)
        self.assertTrue(all(abs(i) < 0.4 for i in i0))
        self.assertAlmostEqual(out[-1][0], 5.0, delta=0.05)
        n.destroy_node()


_URDF = {}


def real_urdf():
    """the robot_description the spawn launch builds from (xacro sim:=true; fix_urdf adds no mass / joints)"""
    if 'x' not in _URDF:
        import xacro
        _URDF['x'] = xacro.process_file(f'{SRC}/masqiller_description/urdf/masqiller.urdf.xacro',
                                        mappings={'sim': 'true', 'drive_motor': FIXTURE_DRIVE_MOTOR}).toxml()
    return _URDF['x']


def q_axis(axis, ang):
    s = math.sin(ang / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(ang / 2))


class J_TerrainLoad(unittest.TestCase):
    CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')

    def node(self, src='auto', plane=True, urdf=True):
        import rclpy
        from rclpy.time import Time
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
        n = mm.MotorModel()
        n.att_src = src; n.plane_on = plane
        T = [1_000_000_000]
        clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
        n.get_clock = lambda: clock
        warns = []
        lg = n.get_logger()
        n.get_logger = lambda: types.SimpleNamespace(warning=lambda s, **k: warns.append(s), info=lambda s, **k: None,
                                                     error=lg.error)
        n.pub.publish = lambda msg: None; n.pub_b.publish = lambda msg: None
        st = []; n.pub_s.publish = lambda msg: st.append(json.loads(msg.data))
        if urdf:
            n.on_urdf(String(data=real_urdf()))
        n._T, n._warns, n._st = T, warns, st
        return n

    def js(self, n, pos, steer=0.0):
        from sensor_msgs.msg import JointState
        names = list(n.W) + list(n.ST) + list(n.LI) + list(n.WI) + [f'{c}_suspension_joint' for c in self.CORNERS]
        P = [pos.get(j, steer if j in n.ST else 0.0) for j in names]
        n.on_js(JointState(name=names, position=P, velocity=[0.0] * len(names), effort=[0.0] * len(names)))

    def imu(self, n, q):
        from sensor_msgs.msg import Imu
        m = Imu(); m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
        n.on_imu(m)

    def lean_pitch(self, n, d):
        """suspension positions that put the wheel-centre plane at +d about y relative to the body (front wheels
        lower: body nose up by d more than the ground): z_i = -x_i tan d"""
        cs = mm.CornerGeometry(real_urdf(), n.W).corners(lambda j: 0.0)
        return {f'{c}_suspension_joint': -p[0] * math.tan(d) for c, (p, _) in zip(self.CORNERS, cs)}

    def test_mass_and_geometry(self):
        n = self.node()
        self.assertAlmostEqual(n.mass, 14.957, delta=0.01)          # regress m 14.96: the mass did not change
        self.assertIsNotNone(n.geom)
        cs = n.geom.corners(lambda j: 0.0)
        print('  URDF mass %.3f kg, wheel centres in base_link %s' % (n.mass, [[round(v, 4) for v in p] for p, _ in cs]))
        for (p, a), sx, sy in zip(cs, (1, 1, -1, -1), (1, -1, 1, -1)):
            self.assertAlmostEqual(p[0], sx * 0.1403, delta=1e-6); self.assertAlmostEqual(p[1], sy * 0.238, delta=1e-6)
            self.assertAlmostEqual(p[2], -0.08, delta=1e-6)          # base_link 0.12 above the ground, r 0.04
            self.assertAlmostEqual(a[1], 1.0, delta=1e-9)
        n.destroy_node()

    def test_pitch_lean_on_10deg(self):
        """robot facing up a 10 deg slope, body pitched 12 deg (2 deg lean on the suspension, as the regress board):
        corrected load = m g r sin 10 / 4 (the joint effort), body-attitude load = sin 12 (the 18:22 FAIL)"""
        th, d = math.radians(10.0), math.radians(2.0)
        res = {}
        for plane in (True, False):
            n = self.node(src='imu', plane=plane)
            self.js(n, self.lean_pitch(n, d)); self.imu(n, q_axis((0, 1, 0), -(th + d)))
            res[plane] = n.slope_torques(n.get_clock().now().nanoseconds * 1e-9)
            if plane: corr = n.plane_corr_deg
            mass = n.mass
            n.destroy_node()
        K = mass / 4 * 9.81 * 0.04
        print(f'  10 deg slope, body 12 deg: plane {[round(v, 4) for v in res[True]]} (corr {corr:.2f} deg), '
              f'body {[round(v, 4) for v in res[False]]}; hand sin10 {K * math.sin(th):.4f}, sin12 {K * math.sin(th + d):.4f}')
        for v in res[True]:
            self.assertAlmostEqual(v, K * math.sin(th), delta=2e-4)    # + = wheel-forward: holds against gravity
        for v in res[False]:
            self.assertAlmostEqual(v, K * math.sin(th + d), delta=2e-4)
        self.assertAlmostEqual(corr, 2.0, delta=0.01)

    def test_roll_lean_lifts_crab(self):
        """cross slope 10 deg (left side up), body rolled 12 deg by the lifts (left lifts out 2 deg worth), wheels
        steered +90 deg (rolling along +y, up the slope): load = m g r sin 10 / 4; crab along the slope (steer 0) ~0"""
        th, d = math.radians(10.0), math.radians(2.0)
        n = self.node(src='imu')
        cs = n.geom.corners(lambda j: 0.0)
        # plane at -d about x relative to the body: z_i = -y_i tan d; lift axis is -z (positive = wheel down)
        # wheel centre z_i = z0 - lift_i must be z0' - y_i tan d -> lift_i = y_i tan d + const (all >= 0)
        base = min(p[1] * math.tan(d) for p, _ in cs)
        lifts = {f'{c}_lift_joint': p[1] * math.tan(d) - base for c, (p, _) in zip(self.CORNERS, cs)}
        self.assertTrue(all(0.0 <= v <= 0.08 for v in lifts.values()), lifts)
        K = n.mass / 4 * 9.81 * 0.04
        now = lambda: n.get_clock().now().nanoseconds * 1e-9           # noqa: E731
        self.imu(n, q_axis((1, 0, 0), th + d))
        self.js(n, lifts, steer=math.pi / 2)
        up = n.slope_torques(now())
        self.js(n, lifts, steer=0.0)
        along = n.slope_torques(now())
        print(f'  cross slope 10 deg, body roll 12 deg on the lifts: steer 90 {[round(v, 4) for v in up]}, steer 0 '
              f'{[round(v, 5) for v in along]}, hand {K * math.sin(th):.4f}, corr {n.plane_corr_deg:.2f} deg')
        for v in up: self.assertAlmostEqual(v, K * math.sin(th), delta=2e-4)
        for v in along: self.assertAlmostEqual(v, 0.0, delta=2e-4)
        n.destroy_node()

    def test_flat_plane_is_old_formula(self):
        """wheel plane parallel to the body (no lean): identical to the body-attitude formula for any attitude/steer"""
        rnd = random.Random(3)
        for _ in range(20):
            ax = [rnd.uniform(-1, 1) for _ in range(3)]; nn = math.sqrt(sum(c * c for c in ax)); ax = [c / nn for c in ax]
            q = q_axis(ax, rnd.uniform(-0.4, 0.4)); steer = rnd.uniform(-1.5, 1.5)
            vals = []
            for plane in (True, False):
                n = self.node(src='imu', plane=plane)
                self.imu(n, q); self.js(n, {}, steer=steer)
                vals.append(n.slope_torques(n.get_clock().now().nanoseconds * 1e-9)); n.destroy_node()
            for a, b in zip(*vals): self.assertAlmostEqual(a, b, delta=1e-9)

    def gt_msg(self, q, name='masqiller'):
        from gz.msgs.pose_v_pb2 import Pose_V
        m = Pose_V()
        for nm in ('ground_plane', name, 'base_footprint'):
            p = m.pose.add(); p.name = nm
            if nm == name:
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
            else:
                p.orientation.w = 1.0
        return m

    def run_held(self, n, segs, q_imu=None, q_gt=None, pos=None):
        """zero command, the node's step: returns the last state"""
        for k in range(segs):
            n.on_cmd(types.SimpleNamespace(data=[0.0] * 4))
            if q_imu is not None: self.imu(n, q_imu)
            if q_gt is not None: n.on_gt_pose(self.gt_msg(q_gt))
            self.js(n, pos or {})
            n._T[0] += 10_000_000; n.step()
        return n._st[-1] if n._st else {}

    def test_gt_fallback_no_imu(self):
        """sensors:=false (no /imu/data): auto falls back to the gz pose (real Pose_V), same plane correction. 10 deg
        board, body 12 deg: g_static = m g r sin 10 / 4 (> the 330 rpm hold: stall current); 3 deg board, body 4 deg:
        the gravity hold current (was ~0 A without the IMU: a free hold)"""
        out = {}
        for grade, lean in ((10.0, 2.0), (3.0, 1.0)):
            th, d = math.radians(grade), math.radians(lean)
            q = q_axis((0, 1, 0), -(th + d))
            for src in ('auto', 'gt', 'imu'):
                n = self.node(src=src)
                started = []
                n._gt_start = lambda started=started: started.append(1) or True    # no gz-transport here
                s = self.run_held(n, 600 if src == 'imu' else 100, q_gt=q, pos=self.lean_pitch(n, d))   # warning at 5 s
                K = n.mass / 4 * 9.81 * 0.04
                out[(grade, src)] = (n.m[0].g_static, s.get('att_src'), max(abs(i) for i in s['i_motor']),
                                     bool(started), list(n._warns), s.get('plane_corr_deg'))
                n.destroy_node()
        m = motor(); Rm, R, Ko = m.consts()
        for (grade, src), v in out.items():
            hold = K * math.sin(math.radians(grade)) / (Ko * m.eta)
            print(f'  no IMU, {grade:.0f} deg board, {src}: g_static {v[0]:+.4f} N m (hand {K * math.sin(math.radians(grade)):.4f}),'
                  f' src {v[1]}, plane corr {v[5]} deg, |I| {v[2]:.3f} A (hold {hold:.3f} A, stall {V_BATT / R:.3f} A)')
            if src == 'imu':
                self.assertEqual(v[0], 0.0); self.assertIsNone(v[1]); self.assertFalse(v[3])
                self.assertLess(v[2], 0.1)                              # the old free hold
                self.assertEqual(len(v[4]), 1)                          # one warning (no source), not repeated
                self.assertIn('no gravity attitude', v[4][0])
                continue
            self.assertAlmostEqual(v[0], K * math.sin(math.radians(grade)), delta=2e-4)
            self.assertEqual(v[1], 'gt'); self.assertTrue(v[3]); self.assertEqual(v[4], [])
            if grade == 3.0:
                self.assertAlmostEqual(v[2], hold, delta=0.03)
            else:
                self.assertGreater(v[2], 1.0)                           # beyond the motor: stall current

    def test_imu_preferred_and_gt_model_filter(self):
        """auto: IMU present -> IMU used, gt never started; other model names in the Pose_V ignored"""
        th = math.radians(10.0)
        n = self.node(src='auto')
        started = []
        n._gt_start = lambda: started.append(1) or True
        s = self.run_held(n, 60, q_imu=q_axis((0, 1, 0), -th), q_gt=q_axis((0, 1, 0), -0.5))
        K = n.mass / 4 * 9.81 * 0.04
        self.assertEqual(s['att_src'], 'imu'); self.assertFalse(started)
        self.assertAlmostEqual(n.m[0].g_static, K * math.sin(th), delta=2e-4)
        n.on_gt_pose(self.gt_msg(q_axis((0, 1, 0), 0.3), name='other_robot'))
        self.assertAlmostEqual(n.gt[0][1], math.sin(-0.25), delta=1e-9)  # unchanged by the other model
        n.destroy_node()

    def test_gt_transport_thread(self):
        """the real gz-transport path in its own partition (no sim): gt_world given -> subscribed off the timer thread;
        no messages -> one warning after 5 s sim, slope 0"""
        os.environ['GZ_PARTITION'] = f'motor_model_unittest_{os.getpid()}'
        n = self.node(src='gt')
        n.gt_world = 'unit_test_world'
        import time as _t
        t0 = _t.monotonic(); s = None
        for k in range(70):                                         # 7 s sim, state every 10 steps
            s = self.run_held(n, 10)
            if k < 10: _t.sleep(0.05)
        self.assertEqual(n.gt_topics, ['/world/unit_test_world/pose/info'])
        self.assertIn('att_src', s); self.assertIsNone(s['att_src']); self.assertEqual(n.m[0].g_static, 0.0)
        self.assertEqual(sum('no gravity attitude' in w for w in n._warns), 1)
        print(f'  gz thread: subscribed {n.gt_topics} in {_t.monotonic() - t0:.2f} s wall, warning: {n._warns[-1][:90]}...')
        n._gt_stop(); n.destroy_node()


    def test_gt_discovery_end_to_end(self):
        """auto, no IMU, gt_world '' : the thread discovers /world/<w>/pose/info via topic_list (a fake gz publisher in
        this test's own partition, real Pose_V), the held load then follows the published attitude"""
        os.environ['GZ_PARTITION'] = f'motor_model_unittest_{os.getpid()}'
        from gz.transport import Node as GzNode
        from gz.msgs.pose_v_pb2 import Pose_V
        import time as _t
        gzp = GzNode(); pub = gzp.advertise('/world/fake_e2e/pose/info', Pose_V)
        th, d = math.radians(5.0), math.radians(1.0)
        n = self.node(src='auto')
        pos = self.lean_pitch(n, d); msg = self.gt_msg(q_axis((0, 1, 0), -(th + d)))
        t0 = _t.monotonic(); s = {}
        while _t.monotonic() - t0 < 15.0:
            pub.publish(msg)
            s = self.run_held(n, 10, pos=pos); _t.sleep(0.02)
            if s.get('att_src') == 'gt' and n.gt_n > 5: break
        K = n.mass / 4 * 9.81 * 0.04
        print(f'  discovery: {n.gt_topics} after {_t.monotonic() - t0:.1f} s wall, g_static {n.m[0].g_static:+.4f} '
              f'(hand sin5 {K * math.sin(th):.4f}), src {s.get("att_src")}')
        self.assertEqual(n.gt_topics, ['/world/fake_e2e/pose/info'])
        self.assertEqual(s.get('att_src'), 'gt')
        self.assertAlmostEqual(n.m[0].g_static, K * math.sin(th), delta=2e-4)
        n._gt_stop(); n.destroy_node()


# ------------------------------------------------------------------------------------------------------------------
# K  roll-back (module doc "Roll-back" in motor_model.py)
FROZEN = {'thermal_capacitance_j_per_k': 1e12}      # winding temperature fixed: R, Ko constant -> exact hand calcs


def rb_hand(m, G, V=V_BATT):
    """hand calc, full duty in the hold direction: G = G_b Ko ((V + Ko u) / R + I0 + cv u) -> (u_eq >= 0, tau_hold)"""
    Rm, R, Ko = m.consts()
    hold = m.gb * Ko * (V / R + m.I0)
    return max(0.0, (G - hold) / (m.gb * (Ko * Ko / R + Ko * m.cv))), hold


def slope_load(deg, c=None):
    c = c or yaml_cfg()[1]
    return c.get('vehicle_mass_kg', 14.96) / 4 * 9.81 * c.get('wheel_radius', 0.04) * math.sin(math.radians(deg))


def k_script(t, rnd):
    if t < 3: return [6.0] * 4
    if t < 6: return [4.0, 7.5, 4.0, 7.5]
    if t < 7: return [0.0] * 4
    if t < 10: return [-5.0] * 4
    if t < 12: return [7.5] * 4
    return [rnd.uniform(-8, 8)] * 4


def k_node(mod, steps=1500, pitch_deg=0.0, rb=None, modes=None, rigid=False, script=k_script, seed=7, frozen=False):
    """MotorModel node on a scripted input (D-like: blended wheel speed + noise efforts + a kerb 10-12 s, or rigid =
    the wheel turns at the model's command, efforts 0), IMU pitched nose-up by pitch_deg (att_src imu: never the gz
    ground truth), optional board modes(t) -> string. rb: force roll-back on / off. Returns the published records."""
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import String
    if not rclpy.ok():
        rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
    n = mod.MotorModel()
    n.att_src = 'imu'
    if frozen: n.c.update(FROZEN)
    if rb is not None and hasattr(n, 'rb_on'):
        n.rb_on = rb
        for mo in n.m: mo.init_rollback(dict(mo.c, rollback=rb))
    T = [1_000_000_000]
    clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
    n.get_clock = lambda: clock
    rec = []
    n.pub.publish = lambda m: rec.append(('w', list(m.data)))
    n.pub_b.publish = lambda m: rec.append(('b', m.voltage, m.current, m.percentage))
    n.pub_s.publish = lambda m: rec.append(('s', m.data))
    rnd = random.Random(seed)
    names = n.W + n.ST + n.LI + n.WI
    imu = Imu(); q = q_axis((0, 1, 0), -math.radians(pitch_deg))
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = q
    w = [0.0] * 4; out = [0.0] * 4
    for k in range(steps):
        t = k * 0.01
        req = script(t, rnd)
        if k % 2 == 0:
            n.on_cmd(types.SimpleNamespace(data=req))
        if rigid:
            w = list(out); eff = [0.0] * 4; pos = [0.0] * len(names)
        else:
            kerb = 10 <= t < 12
            w = [0.0 if kerb else (0.7 * wi + 0.3 * oi + rnd.gauss(0, 0.02)) for wi, oi in zip(w, out)]
            eff = [rnd.gauss(0.05, 0.3) + (1.2 if kerb else 0.0) for _ in range(4)]
            pos = [rnd.uniform(-0.2, 0.2) for _ in names]
        n.on_js(JointState(name=names, position=pos, velocity=w + [0.0] * (len(names) - 4),
                           effort=eff + [0.0] * (len(names) - 4)))
        n.on_imu(imu)
        if modes is not None:
            md = modes(t)
            if md: n.on_board_mode(String(data=md))
        T[0] += 10_000_000
        n.step()
        o = [r for r in rec[-3:] if r[0] == 'w']
        out = o[-1][1] if o else out
    n.destroy_node()
    return rec


class K_RollBack(unittest.TestCase):
    def test_backdrive_gain(self):
        """G_b = k_m / eta_bg by hand from the yaml (Coulomb mesh per stage), overrides, switch off -> gbp exactly 1"""
        cfg, c, var = yaml_cfg()
        eg, n = c.get('gearbox_mesh_efficiency', 0.6), c.get('gearbox_stages', 3)
        ebg = (2 - 1 / eg ** (1 / n)) ** n
        res = {}
        for vn in ('jgb37_520_12v_330rpm', 'jgb37_520_12v_330rpm_eta06'):
            m = mm.Motor(cfg['variants'][vn], c, DT); Rm, R, Ko = m.consts()
            gb = min(1.0, m.eta / eg) / ebg
            u, hold = rb_hand(m, 0.0)
            K = c.get('vehicle_mass_kg', 14.96) / 4 * 9.81 * c.get('wheel_radius', 0.04)
            res[vn] = gb
            print(f'  {vn}: eta {m.eta:.3f}, mesh {eg} x {n} stages -> eta_bg {ebg:.3f}, k_m {min(1, m.eta / eg):.3f}, '
                  f'G_b {gb:.3f}; hold at full duty {hold:.3f} N m ({math.degrees(math.asin(min(1, hold / K))):.1f} deg),'
                  f' forward stall {m.eta * Ko * (V_BATT / R - m.I0):.3f}, BRAKE hold {gb * Ko * m.I0:.4f} N m')
            self.assertAlmostEqual(m.gb, gb, places=12); self.assertEqual(m.gbp, m.gb); self.assertTrue(m.rb_on)
            self.assertLess(m.eta * Ko * (V_BATT / R - m.I0), hold)          # dead band: stall < back-drive hold
        self.assertAlmostEqual(res['jgb37_520_12v_330rpm'], 0.917, delta=0.002)
        self.assertAlmostEqual(res['jgb37_520_12v_330rpm_eta06'], 1.852, delta=0.002)
        m = motor()
        m.init_rollback(dict(m.c, backdrive_efficiency=0.8)); self.assertAlmostEqual(m.gb, m.k_m / 0.8, places=12)
        m.init_rollback(dict(m.c, backdrive_in_passive=False)); self.assertTrue(m.rb_on); self.assertEqual(m.gbp, 1.0)
        m.init_rollback(dict(m.c, rollback=False)); self.assertFalse(m.rb_on); self.assertEqual(m.gbp, 1.0)

    def drive(self, grade, segs, var=None, cx=None):
        rows, ms = held_plant(segs, grade, var=var, cx=dict(FROZEN, **(cx or {})))
        m = ms[0]; Rm, R, Ko = m.consts()
        u, hold = rb_hand(m, slope_load(grade))
        return rows, m, u, hold, R, Ko

    def test_drive_full_command(self):
        """uphill full command (7.5 rad/s) on 20 / 25 deg: -> -u_eq (hand), plugging current (V + Ko u) / R, terminal
        voltage = V; 10 deg: held in the dead band (default mesh), rolled back with mesh 0.8; eta06 holds 25 deg"""
        cfg = yaml_cfg()[0]
        for grade, cx, var, held in ((20.0, None, None, False), (25.0, None, None, False), (10.0, None, None, True),
                                     (10.0, {'gearbox_mesh_efficiency': 0.8}, None, False),
                                     (25.0, None, cfg['variants']['jgb37_520_12v_330rpm_eta06'], True)):
            rows, m, u, hold, R, Ko = self.drive(grade, [(1.0, 0.0), (8.0, 7.5)], var, cx)
            w, x, i = rows[-1][2], rows[-1][3], rows[-1][4][0]
            print(f'  {grade:.0f} deg full command{" " + str(cx) if cx else ""}{" eta06" if var else ""}: load '
                  f'{slope_load(grade):.3f} N m vs hold {hold:.3f} (G_b {m.gb:.3f}): w {w:+.3f} rad/s (hand '
                  f'{-u:+.3f}), x {x:+.3f} m, I {i:.3f} A (hand {(V_BATT + Ko * u) / R:.3f})')
            if held:
                self.assertEqual(u, 0.0); self.assertEqual(w, 0.0); self.assertLess(abs(x), 0.002)
                continue
            self.assertGreater(u, 1.0)
            self.assertAlmostEqual(w, -u, delta=0.01 * u + 0.02)
            self.assertAlmostEqual(i, (V_BATT + Ko * abs(w)) / R, delta=0.01)
            # full duty: terminal voltage = V at the wheel speed the step used (the plant's previous sample)
            self.assertAlmostEqual(Ko * rows[-2][2] + i * R, V_BATT, delta=1e-6)
            self.assertTrue(m.limited); self.assertAlmostEqual(m.w_line, -u, delta=1e-6)

    def test_drive_zero_command_and_downhill(self):
        """zero command (the board PI winds up to full duty): 25 deg -> the same -u_eq; 3 deg -> held (below the
        forward stall: no creep at all). Downhill request -7.5 on 25 deg: gravity beats full braking -> -u_eq; on
        10 deg the brake holds the request exactly."""
        for grade, req, kind in ((25.0, 0.0, 'eq'), (3.0, 0.0, 'held'), (25.0, -7.5, 'eq'), (10.0, -7.5, 'req')):
            rows, m, u, hold, R, Ko = self.drive(grade, [(9.0, req)])
            w, x = rows[-1][2], rows[-1][3]
            print(f'  {grade:.0f} deg request {req:+.1f}: w {w:+.3f} (hand {-u if kind == "eq" else req if kind == "req" else 0:+.3f})'
                  f', x {x * 1e3:+.1f} mm, I {rows[-1][4][0]:.3f} A')
            if kind == 'eq':
                self.assertGreater(u, 7.5)
                self.assertAlmostEqual(w, -u, delta=0.01 * u)
            elif kind == 'held':
                self.assertEqual(w, 0.0); self.assertEqual(x, 0.0)
                self.assertLess(slope_load(grade), m.eta * Ko * (V_BATT / R - m.I0))   # justified: below stall
            else:
                self.assertAlmostEqual(w, req, delta=0.01)

    def test_brake_disable(self):
        """BRAKE (shorted) 25 / 3 deg: terminal speed (G - G_b Ko I0) / (G_b (Ko^2/R + Ko cv)); a load below the
        friction G_b Ko I0 holds; DISABLE (open) 3 deg: free roll, acceleration (G - G_b Ko I0) / J_tot"""
        for grade in (25.0, 3.0):
            G = slope_load(grade)
            rows = wall_plant(mm.BRAKE, T=8.0, t_brake=0.0, k=0.0, tau_ext=G, cx=FROZEN)
            m = motor(); Rm, R, Ko = m.consts(); gp = m.gbp
            w_exp = -(G - gp * Ko * m.I0) / (gp * (Ko * Ko / R + Ko * m.cv))
            print(f'  BRAKE {grade:.0f} deg: w {rows[-1][1]:+.3f} rad/s (hand {w_exp:+.3f}, gain {gp:.3f}; '
                  f'gain 1 = old: {-(G - Ko * m.I0) * R / Ko ** 2:+.3f})')
            self.assertAlmostEqual(rows[-1][1], w_exp, delta=0.01 * abs(w_exp))
        m = motor(); Rm, R, Ko = m.consts()
        rows = wall_plant(mm.BRAKE, T=3.0, t_brake=0.0, k=0.0, tau_ext=0.95 * m.gbp * Ko * m.I0, cx=FROZEN)
        self.assertEqual(rows[-1][1], 0.0)
        G = slope_load(3.0)
        rows = wall_plant(mm.DISABLE, T=1.0, t_brake=0.0, k=0.0, tau_ext=G, cx=FROZEN)
        a = (rows[99][1] - rows[49][1]) / 0.5; a_exp = -(G - m.gbp * Ko * m.I0) / m.Jtot
        print(f'  DISABLE 3 deg: accel {a:+.2f} rad/s^2 (hand {a_exp:+.2f})')
        self.assertAlmostEqual(a, a_exp, delta=0.03 * abs(a_exp))

    def test_kerb_never_rolls_back(self):
        """a wall / kerb reaction (0.9 N m per wheel, > the hold) is not gravity: DRIVE into the wall is identical
        with and without roll-back"""
        a = wall_plant(None, T=6.0); b = wall_plant(None, T=6.0, cx={'rollback': False})
        self.assertGreater(a[-1][2], 0.0003)
        self.assertEqual(a, b)

    def test_flat_drive_identical_to_pre_rollback(self):
        """level IMU, DRIVE script (straight, arc, stop, reverse, kerb 1.2 N m, random): wheel commands and battery
        bit-identical to the pre-rollback model; state identical but for the new diag keys"""
        ref = load('mm_preroll', MM_PREROLL_PATH)
        a = k_node(ref, pitch_deg=0.0); b = k_node(mm, pitch_deg=0.0)
        strip = lambda rec: [(r[0], json.dumps({k: v for k, v in json.loads(r[1]).items() if k not in ('rollback', 'g_static')}))   # noqa: E731
                             if r[0] == 's' else r for r in rec]
        self.assertTrue(any(r[0] == 's' and 'rollback' in r[1] for r in b))
        self.assertGreater(sum(1 for r in a if r[0] == 'w'), 1400)
        self.assertEqual(strip(a), strip(b))

    def test_rollback_false_identical(self):
        """rollback: false == the pre-rollback model on a 20 deg slope with DRIVE -> BRAKE -> DISABLE -> DRIVE (node,
        every record), and on a Motor fuzz (step / passive, random slope loads); rollback on differs (sanity)"""
        ref = load('mm_preroll2', MM_PREROLL_PATH)
        modes = lambda t: 'DRIVE' if t < 4 else 'BRAKE' if t < 7 else 'DISABLE' if t < 9 else 'DRIVE'   # noqa: E731
        a = k_node(ref, pitch_deg=20.0, modes=modes); b = k_node(mm, pitch_deg=20.0, modes=modes, rb=False)
        c = k_node(mm, pitch_deg=20.0, modes=modes)
        self.assertEqual(a, b)
        self.assertNotEqual([r for r in a if r[0] == 'w'], [r for r in c if r[0] == 'w'])
        cfg, cc, var = yaml_cfg(); cf = dict(cc, rollback=False)
        rnd = random.Random(11); n_cmp = 0
        for _ in range(200):
            m0, m1 = ref.Motor(var, cf, DT), mm.Motor(var, cf, DT)
            for _ in range(30):
                g = rnd.uniform(-0.8, 0.8); wm = rnd.uniform(-30, 30); e = rnd.uniform(-2, 2)
                req = rnd.choice([0.0, rnd.uniform(-10, 10)]); V = rnd.uniform(9, 12.6)
                md = rnd.choice([mm.DRIVE, mm.DRIVE, mm.BRAKE, mm.DISABLE])
                outs = []
                for mo in (m0, m1):
                    mo.g_static = g
                    mo.filt(DT, e, wm, req)
                    o = mo.step(DT, req, wm, V) if md == mm.DRIVE else mo.passive(DT, md, wm)
                    outs.append((o, mo.w_c, mo.i, mo.T, mo.p_batt, mo.tau_L))
                self.assertEqual(outs[0], outs[1]); n_cmp += 1
        print(f'  rollback false: node 20 deg DRIVE/BRAKE/DISABLE {len(a)} records identical; Motor fuzz {n_cmp} steps identical')

    def test_node_wiring(self):
        """node, IMU 20 deg nose-up, zero command, rigid wheel: the output rolls back to -u_eq (hand calc at the
        battery voltage), plugging current, diag rollback / g_static; 5 deg: held"""
        for pitch, rolls in ((20.0, True), (5.0, False)):
            rec = k_node(mm, steps=900, pitch_deg=pitch, rigid=True, script=lambda t, rnd: [0.0] * 4, frozen=True)
            st = [json.loads(r[1]) for r in rec if r[0] == 's'][-1]
            w = [r for r in rec if r[0] == 'w'][-1][1]
            m = motor(); Rm, R, Ko = m.consts()
            G = st['g_static'][0]
            u, hold = rb_hand(m, G, V=st['v_batt'])
            print(f'  node {pitch:.0f} deg zero command: g_static {G:.4f} (hand {slope_load(pitch):.4f}), cmd '
                  f'{[round(v, 3) for v in w]} (hand {-u:+.3f}), rollback {st["rollback"]}, I {st["i_motor"]}')
            self.assertAlmostEqual(G, slope_load(pitch), delta=2e-4)
            if rolls:
                for v, i, rb in zip(w, st['i_motor'], st['rollback']):
                    self.assertAlmostEqual(v, -u, delta=0.02 * u)
                    self.assertGreater(rb, 0.0)
                    self.assertAlmostEqual(i, (st['v_batt'] + Ko * u) / R, delta=0.03)
            else:
                self.assertEqual(w, [0.0] * 4); self.assertEqual(st['rollback'], [0.0] * 4)


if __name__ == '__main__':
    unittest.main(verbosity=2 if '-v' in sys.argv else 1, argv=[sys.argv[0]])
