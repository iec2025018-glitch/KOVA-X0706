"""555 variant of test_board_mode.py (risk suite m2, 25 Dec): the same board-mode / stall / roll-back scenarios on the
motor the sim and the exhibition use, GM37-555PM 1:19 250 rpm (motor_model variant gm37_555pm_12v_250rpm_enc, URDF
drive_motor:=555), with the real robot's planned firmware current limit of ~6.5 A (motor_model.yaml 555 notes /
DEFERRED.md: keeps the gearbox under its 15 kg.cm momentary limit).

  source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash; python3 test_board_mode_555.py [-v]

test_board_mode.py (the 520-pinned suite) is NOT modified: this file imports it with the 555 fixture and re-derives
only the scenarios whose numbers were 520 numbers. Every class / test not overridden here runs unchanged on the 555.

Fixture (env overrides as in the 520 suite: MASQ_SRC, MM_PATH, TS_PATH, MM_REF_PATH):
  motor     MM_VARIANT_555 (default gm37_555pm_12v_250rpm_enc), the yaml's driver preset (vnh5019) with
            current_limit_a = MM_ILIM_555 (default 6.5 A = the firmware limit; the VNH5019's own 12 A is not reached)
  URDF      drive_motor 555, electronics as the xacro default (false): 14.957 + 4 x 0.18 = 15.677 kg
  board     teensy_sim BoardModel(profile='gm37_555') = safety_core.MOTOR_PROFILES['gm37_555'] (ASSUMED, need a
            555 bench test: i_peak 7.0 A, i_cont 3.5 A, i2t_max 30 A^2 s, motor R 1.41 ohm); env MM_BOARD_555 = JSON
            dict of overrides. BoardModel() / FW_CFG stay the JGB37-520 values.

Re-derived for the 555 (why the 520 numbers do not apply):
  A  stop times / distances: DRIVE decelerates at the model's track window (3 rad/s per 10 ms tick = 300 rad/s^2),
     not at the 555's physical 644 rad/s^2; BRAKE is integrated implicitly with dt / tau = 0.29 (520: ~0.02), so its
     first-tick decel is 184 vs 237 rad/s^2. The continuous hand calc is therefore a LOWER bound of the model's stop
     time / distance (the model is conservative) and the 555 test checks [hand, hand + discretisation bound].
     Standstill hold: the hold / creep threshold (gbp Ko I0) and the creep speed (continuous 0.41 rad/s) are checked.
  B  stall -> I2t with the 555 board values above; re-arm time = (e_trip - rearm_frac i2t_max) / i_cont^2.
  D  identity vs motor_model.py.pre_brake: the plugging sag bound (1 mV on the 520) scales with the plugging current
     (V + Ko w) / R: x 7.2 on the 555 (computed in the test); the 520 reference phantom (+95 mV) does not exist at the
     555's current levels, so 'phantom avoided' becomes 'never sags more than the reference beyond the plugging bound'.
  J  URDF mass 15.677 kg (555 carriers), geometry unchanged.
  G  0.128 N m (the 520's 5 deg) is below the 555's BRAKE friction gbp Ko I0 = 0.177 N m: held (w 0, was 0.227
     rad/s); wall-preload release unchanged (passes: peak 1.98 / 2.81 rad/s with the 6.5 A limit).
  H  feasibility: with R 1.46 ohm the band [i_rm, i_fm] is empty for |Ko w| > V + ilim R (|w| > 49 rad/s, only gz
     wheel-speed spikes): terminal voltage exact inside the band, battery power capped at V ilim / eta (84 W per
     wheel) on the spikes. Plugging: capped at V ilim / eta (< the stall power V^2 / R, the 520 premise).
  I  the A2 preload is far below the 555 stall torque: 'reaction' draws preload / (Ko eta) ~0.7 A (not stall
     current) and does not deadlock; the 4.9 deg "real stall" is climbed (the 555 stall grade is beyond any slope
     the 1.5 N m plant joint can carry).
  K  the 555 holds 20 / 25 deg (hold at full duty 6.1 N m >> 0.62 N m): full command climbs, zero command holds,
     downhill -7.5 is braked exactly, the node shows no roll-back; DISABLE 10 deg free-roll acceleration by hand.
Former expected failures (A / G / K BRAKE creep speed) pass since the 25 Dec Motor.passive fix (Coulomb impulse
inside the implicit step): 0.41 / -2.06 rad/s = the continuous hand calcs, with the 520 suite's tolerances.
Board profile: a 25 deg climb + 60 s hold at 16.307 kg does not latch the 555 profile (it latches the 520 FW_CFG);
a locked wheel at the limit trips I2t in ~1.1 s (B). Battery power: spikes draw 0 W; eta p_batt <= V_pack |i| (H).
"""
import json
import math
import os
import random
import sys
import tempfile
import unittest

import yaml

HOME = os.path.expanduser('~')
SRC = os.path.expanduser(os.environ.get('MASQ_SRC', f'{HOME}/ros2_ws/src'))
VARIANT = os.environ.get('MM_VARIANT_555', 'gm37_555pm_12v_250rpm_enc')
ILIM = float(os.environ.get('MM_ILIM_555', '6.5'))
PROFILE = 'gm37_555'                 # safety_core.MOTOR_PROFILES (assumed values, need a 555 bench test)
BOARD = json.loads(os.environ.get('MM_BOARD_555', '{}'))      # optional overrides of the profile
MASS_555 = 14.957 + 4 * 0.18          # URDF, drive_motor 555, electronics false (xacro default)

# ---- fixture: a motor_model.yaml copy with the 555 variant and the firmware current limit, BEFORE the base import
_src_cfg = os.environ.get('MM_CFG', f'{SRC}/swerve_sim_env/config/masqiller_models/motor_model.yaml')
_c = yaml.safe_load(open(_src_cfg))
_c['motor_model']['variant'] = VARIANT
_drv = _c['motor_model'].get('driver')
if _drv:
    _c['drivers'][_drv]['current_limit_a'] = ILIM
else:
    _c['motor_model']['current_limit_a'] = ILIM
_fd, _fp = tempfile.mkstemp(prefix='test_board_mode_555_cfg_', suffix='.yaml')
with os.fdopen(_fd, 'w') as _f:
    yaml.safe_dump(_c, _f)
import atexit  # noqa: E402
atexit.register(lambda p=_fp: os.path.exists(p) and os.unlink(p))
os.environ['MM_CFG'] = _fp
os.environ['MM_VARIANT'] = ''          # the base suite uses MM_CFG as is (variant already set above)
os.environ['MM_DRIVE_MOTOR'] = '555'
sys.path.insert(0, os.environ.get('BOARD_BASE_DIR', f'{HOME}/swerve_metrics/masqiller_tests/safety'))   # the 520 suite
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_board_mode as base  # noqa: E402
from test_board_mode import *  # noqa: E402,F401,F403  every 520 scenario that is motor-independent runs as is

mm, ts, DT, V_BATT = base.mm, base.ts, base.DT, base.V_BATT
assert base.yaml_cfg()[1]['variant'] == VARIANT and abs(base.motor().ilim - ILIM) < 1e-9


class A_StopModes(base.A_StopModes):
    def test_stop_times(self):
        """continuous hand calc = lower bound; model within the discretisation bound above it (conservative)"""
        r = 0.04; rows = {}
        win = base.motor().c.get('track_window', 3.0)
        for mode in (mm.DRIVE, mm.BRAKE, mm.DISABLE):
            t05, t0, th, dec0, imax, e, m = base.run_stop(mode)
            ex = base.expected(mode)
            rows[mode] = (t05, t0, th * r, dec0, imax, e, ex)
            print(f'  {mode:8s} 555 model: w=0 at {t0:.3f} s, {th * r * 1000:.1f} mm, decel0 {dec0:.1f} rad/s^2, '
                  f'|I|max {imax:.3f} A | hand (lower bound): {ex["t"]:.3f} s, {ex["th"] * r * 1000:.1f} mm, '
                  f'decel0 {ex["dec0"]:.1f}')
            if mode == mm.DISABLE:                  # no stiff term: the hand calc holds as on the 520
                self.assertAlmostEqual(t0, ex['t'], delta=0.02 + 0.03 * ex['t'])
                self.assertAlmostEqual(th * r, ex['th'] * r, delta=0.002 + 0.04 * ex['th'] * r)
                self.assertAlmostEqual(dec0, ex['dec0'], delta=0.03 * ex['dec0'] + 0.5)
                continue
            # never faster than physics (-1 tick), never slower than the window / implicit-step bound
            self.assertGreaterEqual(t0, ex['t'] - DT)
            self.assertGreaterEqual(th * r, ex['th'] * r * 0.97)
            self.assertLessEqual(dec0, ex['dec0'] * 1.01)
            if mode == mm.DRIVE:                    # track window: <= win per tick, + 2 ticks of output lag
                t_win = 7.5 / (win / DT)
                self.assertAlmostEqual(dec0, min(ex['dec0'], win / DT), delta=0.5)
                self.assertLessEqual(t0, max(ex['t'], t_win) + 2 * DT + 1e-9)
                self.assertLessEqual(th * r, (7.5 ** 2 / (2 * win / DT) + 7.5 * 2 * DT) * r)
            else:                                   # BRAKE: implicit Euler, k = dt / tau
                k = DT / ex['tau']
                # first implicit step with the friction inside it: (w0 k + a dt) / (1 + k) / dt
                self.assertAlmostEqual(dec0, (7.5 * k + ex['a'] * DT) / (1 + k) / DT, delta=0.01 * ex['dec0'])
                self.assertLessEqual(t0, ex['t'] * (1 + k) + 2 * DT)
                self.assertLessEqual(th * r, ex['th'] * r * (1 + k) + 7.5 * DT * r)
        Rm, R, Ko = base.motor().consts()
        self.assertAlmostEqual(rows[mm.BRAKE][4], Ko * 7.5 / R, delta=0.01)          # I = Ko w / R at the start
        self.assertLess(rows[mm.BRAKE][4], ILIM)
        self.assertEqual(rows[mm.BRAKE][5], 0.0)
        self.assertEqual(rows[mm.DISABLE][4], 0.0)
        self.assertLessEqual(rows[mm.DRIVE][4], ILIM + 1e-9)                         # firmware current limit
        self.assertLess(rows[mm.DRIVE][1], rows[mm.BRAKE][1])
        self.assertLess(rows[mm.BRAKE][1], rows[mm.DISABLE][1])

    def test_standstill_hold(self):
        """hold / creep threshold gbp Ko I0 (the creep speed itself: test_standstill_creep_speed)"""
        m = base.motor(); gp = getattr(m, 'gbp', 1.0); hold = gp * m.consts()[2] * m.I0
        for frac, moves in ((0.8, False), (1.5, True)):
            m = base.motor(); w = 0.0
            m.filt(DT, 0.0); m.step(DT, 0.0, 0.0, V_BATT)
            for _ in range(600):
                m.eff_p = frac * hold; m.acc_p = 0.0
                w = m.passive(DT, mm.BRAKE, w)
            self.assertEqual(w != 0.0, moves, (frac, w))
            if moves:
                self.assertLess(w, 0.0)             # pushed back by the load

    def test_standstill_creep_speed(self):
        """BRAKE creep speed under a load 1.5 x the hold = the continuous (frac - 1) hold R / (gbp Ko^2) = 0.41 rad/s
        (the 520 suite's own assertion, delta 0.05). Was 0.18 before the 25 Dec Motor.passive fix (Coulomb impulse
        applied after the implicit division by 1 + dt kb / J; k = 0.29 on the 555)."""
        base.A_StopModes.test_standstill_hold(self)


class B_StallI2t(unittest.TestCase):
    def test_stall_then_brake(self):
        cfg, c, var = base.yaml_cfg()
        m = mm.Motor(var, c, DT); b = ts.BoardModel(BOARD, profile=PROFILE); bc = b.c
        frame = dict(enable=True, sw_estop=False, clear=False, axis_velocity=[True] * 4, cmd_abs=7.5 * ts.WHEEL_SCALE)
        zero = dict(frame, cmd_abs=0.0)
        t = 0.0; t_trip = None; t_rearm = None; out = ts.DRIVE; i2t_true = 0.0; i_stall = None; e_trip = None
        rearm = bc['i2t_rearm_frac'] * bc['i2t_max']
        b.step(t, zero, v_batt=V_BATT)
        for k in range(1, 3001):                         # 30 s max, 100 Hz host / motor ticks, 1 kHz board
            m.filt(DT, 0.0)
            m.step(DT, 7.5, 0.0, V_BATT) if out == ts.DRIVE else m.passive(DT, out, 0.0)           # wheel blocked
            for j in range(10):
                t += 0.001
                out = b.step(t, frame if j == 0 else None, i_motor=[m.i] * 4, v_batt=V_BATT)[0]
            if t_trip is None:
                i2t_true = max(0.0, i2t_true + (m.i ** 2 - bc['i_cont_a'] ** 2) * DT)
            if t_trip is None and b.latched & ts.F_OVERCURRENT:
                t_trip = t; i_stall = m.i; e_trip = b.i2t[0].e; why = b.i2t[0].why
            if t_trip is not None and t_rearm is None and b.i2t[0].e <= rearm:
                t_rearm = t
                break
        self.assertIsNotNone(t_trip); self.assertIsNotNone(t_rearm)
        hand_trip = bc['i2t_max'] / (i_stall ** 2 - bc['i_cont_a'] ** 2)
        print(f'  555 stall {i_stall:.3f} A (limit {ILIM}) : {why} after {t_trip:.2f} s (hand {hand_trip:.2f} s), '
              f'true-current integral {i2t_true:.2f} A^2 s; BRAKE current {m.i:.3f} A; I2t <= {rearm:.1f} after '
              f'{t_rearm - t_trip:.2f} s')
        self.assertLessEqual(i_stall, ILIM + 1e-9)                          # within the firmware limit
        self.assertGreater(i_stall, 0.9 * ILIM)                             # a real stall: near the limit
        self.assertTrue(why.startswith('I2t'), why)                         # I2t trip, not the peak trip
        self.assertEqual(out, ts.BRAKE)
        # the board integrates the CS-filtered current (10 ms lag at 1 kHz): it trips up to ~i^2 x 25 ms late
        self.assertGreaterEqual(i2t_true, bc['i2t_max'] - 1e-6)
        self.assertLessEqual(i2t_true, bc['i2t_max'] + i_stall ** 2 * 0.025)
        self.assertAlmostEqual(t_trip, hand_trip, delta=0.05 + 0.03 * hand_trip)
        self.assertEqual(m.i, 0.0)
        self.assertAlmostEqual(t_rearm - t_trip, (e_trip - rearm) / bc['i_cont_a'] ** 2, delta=0.05)
        for j in range(5):
            t += 0.001; b.step(t, dict(zero, clear=True, axis_velocity=[False] * 4), v_batt=V_BATT)
        self.assertEqual(b.latched, 0)
        t += 0.001; self.assertEqual(b.step(t, zero, v_batt=V_BATT)[0], ts.DRIVE)

    def test_profiles(self):
        """FW_CFG stays the 520 (BoardModel() unchanged); the 555 profile's peak trip is at / above the 6.5 A limit"""
        self.assertEqual(ts.FW_CFG['i_peak_a'], 5.0); self.assertEqual(ts.BoardModel().c['i_cont_a'], 0.8)
        self.assertEqual(ts.profile_for_variant(VARIANT), PROFILE)
        bc = ts.BoardModel(profile=PROFILE).c
        self.assertGreaterEqual(bc['i_peak_a'], ILIM)
        self.assertEqual(ts.BoardModel(profile='jgb37_520').c, ts.BoardModel().c)

    def board_latches(self, rows, profile):
        """feed the 4 motor currents of a plant run (100 Hz rows) into a board at 1 kHz; first overcurrent time or None"""
        b = ts.BoardModel(profile=profile)
        frame = dict(enable=True, sw_estop=False, clear=False, axis_velocity=[True] * 4, cmd_abs=0.0)
        t = 0.0; b.step(t, frame, v_batt=V_BATT)
        for rw in rows:
            for j in range(10):
                t += 0.001
                b.step(t, frame if j == 0 else None, i_motor=rw[4], v_batt=V_BATT)
                if b.latched & ts.F_OVERCURRENT:
                    return t, b
        return None, b

    def test_slope_hold_does_not_trip_stall_does(self):
        """finding 3: 25 deg at the URDF 16.307 kg (electronics on): 1 s held, 8 s climb at full command 7.5 rad/s,
        60 s hold at zero command. 555 profile: no I2t / peak latch; the old 520 FW_CFG latches the same run. A
        locked wheel at the limit still trips: test_stall_then_brake"""
        cx = dict(base.FROZEN, vehicle_mass_kg=16.307)
        rows, ms = base.held_plant([(1.0, 0.0), (8.0, 7.5), (60.0, 0.0)], 25.0, cx=cx)
        i_hold = sum(abs(i) for i in rows[-1][4]) / 4; i_max = max(abs(i) for rw in rows for i in rw[4])
        t555, b555 = self.board_latches(rows, PROFILE)
        t520, _ = self.board_latches(rows, None)
        print(f'  555 25 deg 16.3 kg climb + 60 s hold: hold {i_hold:.2f} A, max {i_max:.2f} A, x {rows[-1][3]:.2f} m; '
              f'555 profile latch {t555}, I2t {max(x.e for x in b555.i2t):.2f}; 520 FW_CFG latch at {t520:.2f} s')
        self.assertGreater(rows[-1][3], 1.5); self.assertLess(abs(rows[-1][2]), 1e-3)     # climbed, then held
        self.assertIsNone(t555)
        self.assertLess(i_hold, b555.c['i_cont_a'])
        self.assertIsNotNone(t520)


class D_BitIdentity(base.D_BitIdentity):
    def test_identical(self):
        ref = self.run_node(self.ref_mod)
        new = self.run_node(mm)
        new_drive = self.run_node(mm, feed_mode='DRIVE')
        strip = lambda rec: [(r[0], json.dumps({k: v for k, v in json.loads(r[1]).items() if k not in ('board_mode', 'board_ref', 'board_cap')}))
                             if r[0] == 's' else r for r in rec]  # noqa: E731
        wo = lambda rec: [r for r in rec if r[0] == 'w']                                  # noqa: E731
        bo = lambda rec: [r for r in rec if r[0] == 'b']                                  # noqa: E731
        self.assertGreater(len(wo(ref)), 1400)
        self.assertEqual(wo(ref)[:300], wo(new)[:300])
        self.assertEqual(len(wo(ref)), len(wo(new)))
        for a, b in zip(wo(ref), wo(new)):
            for x, y in zip(a[1], b[1]):
                self.assertLess(abs(x - y), 0.05 + 0.02 * abs(x))
        self.assertEqual(len(bo(ref)), len(bo(new)))
        dv = [b[1] - a[1] for a, b in zip(bo(ref), bo(new))]
        # plugging sag bound: 1 mV on the 520, scaled by the plugging current ratio (V + Ko w) / R at the script's 6 rad/s
        cfg, c, _ = base.yaml_cfg()
        R5, Ko5 = base.motor().consts()[1:]
        c520 = dict(c, current_limit_a=c.get('current_limit_a', 12.0))
        R2, Ko2 = mm.Motor(cfg['variants']['jgb37_520_12v_330rpm'], c520, DT).consts()[1:]
        scale = ((V_BATT + Ko5 * 6.0) / R5) / ((V_BATT + Ko2 * 6.0) / R2)
        bound = 1e-3 * scale
        print(f'  555 pack voltage new - reference: min {1e3 * min(dv):+.3f} mV (bound -{1e3 * bound:.2f} mV = 1 mV x '
              f'plugging-current ratio {scale:.2f}), max {1e3 * max(dv):+.2f} mV')
        self.assertGreaterEqual(min(dv), -bound)
        self.assertGreaterEqual(max(dv), 0.0)
        self.assertEqual(strip(new), strip(new_drive))
        self.assertTrue(any(r[0] == 's' and 'board_mode' in r[1] for r in new_drive))
        brk = self.run_node(mm, feed_mode='BRAKE')
        self.assertNotEqual(strip(ref), strip(brk))


class J_TerrainLoad(base.J_TerrainLoad):
    def test_mass_and_geometry(self):
        n = self.node()
        self.assertAlmostEqual(n.mass, MASS_555, delta=0.01)        # 555 carriers (+4 x 0.18 kg), no electronics
        self.assertIsNotNone(n.geom)
        cs = n.geom.corners(lambda j: 0.0)
        print('  555 URDF mass %.3f kg' % n.mass)
        for (p, a), sx, sy in zip(cs, (1, 1, -1, -1), (1, -1, 1, -1)):
            self.assertAlmostEqual(p[0], sx * 0.1403, delta=1e-6); self.assertAlmostEqual(p[1], sy * 0.238, delta=1e-6)
            self.assertAlmostEqual(p[2], -0.08, delta=1e-6)
            self.assertAlmostEqual(a[1], 1.0, delta=1e-9)
        n.destroy_node()


class G_PassiveLoad(base.G_PassiveLoad):
    # test_wall_preload_release: unchanged (passes on the 555 with the 6.5 A limit: peak 1.98 / 2.81 rad/s < 3.0)
    def test_constant_load_steady_state(self):
        """the 520's 0.128 N m (5 deg) is BELOW the 555's BRAKE friction gbp Ko I0 (0.177 N m): held. 0.9 x friction:
        held. The creep speed above the friction: test_constant_load_creep_speed"""
        m = base.motor(); Ko = m.consts()[2]; gp = m.gbp; fr = gp * Ko * m.I0
        for tau in (0.128, 0.9 * fr):
            rows = base.wall_plant(mm.BRAKE, T=3.0, t_brake=0.0, k=0.0, tau_ext=tau)
            print(f'  555 BRAKE on {tau:.3f} N m (friction {fr:.3f}): w {rows[-1][1]:.4f} rad/s (held)')
            self.assertLess(tau, fr)
            self.assertEqual(rows[-1][1], 0.0)

    def test_constant_load_creep_speed(self):
        """1.5 x friction: the continuous hand calc within 2 % (was -0.18 vs -0.41 before the Motor.passive fix)"""
        m = base.motor(); Rm, R, Ko = m.consts(); gp = m.gbp; kb = gp * Ko * Ko / R; tau = 1.5 * gp * Ko * m.I0
        rows = base.wall_plant(mm.BRAKE, T=6.0, t_brake=0.0, k=0.0, tau_ext=tau)
        w_exp = -(tau - gp * Ko * m.I0) / (kb + gp * Ko * m.cv)
        print(f'  555 BRAKE on {tau:.3f} N m: {rows[-1][1]:.3f} rad/s (continuous hand {w_exp:.3f})')
        self.assertAlmostEqual(rows[-1][1], w_exp, delta=0.02 * abs(w_exp))


class H_CurrentFeasible(base.H_CurrentFeasible):
    def test_terminal_voltage_within_supply(self):
        """555: the feasible band [i_rm, i_fm] is empty once |Ko w| > V + ilim R (|w| > ~49 rad/s, twice the no-load
        speed: only gz wheel-speed spikes). Below that the terminal voltage stays within the supply exactly; on the
        spikes the wheel GENERATES (terminal voltage beyond the pack, opposing current): battery power exactly 0 (the
        84 W maximum is the legitimate full-duty V ilim / eta of feasible samples, not a spike load). Every sample:
        eta p_batt <= V_pack |i|."""
        cfg, c, var = base.yaml_cfg()
        rnd = random.Random(3); worst_in = worst_sp = p_max = p_spike = 0.0; n_sp = 0; bound_viol = -1e9
        for _ in range(1500):
            m = mm.Motor(var, c, DT)
            for _ in range(20):
                req = rnd.uniform(-40, 40); wm = rnd.choice([rnd.uniform(-40, 40), rnd.uniform(-300, 300)])
                m.filt(DT, rnd.uniform(-5, 5))
                Rm, R, Ko = m.consts()
                m.step(DT, req, wm, V_BATT)
                Vd = max(V_BATT - m.drop - m.vb, 0.0)
                ex = abs(Ko * wm + m.i * R) - Vd
                if abs(Ko * wm) <= Vd + m.ilim * R - 1e-9:
                    worst_in = max(worst_in, ex)
                else:
                    worst_sp = max(worst_sp, ex); n_sp += 1
                p_max = max(p_max, m.p_batt)
                bound_viol = max(bound_viol, m.p_batt * c.get('driver_efficiency', 0.95) - V_BATT * abs(m.i))
                if abs(Ko * wm) > Vd + m.ilim * R - 1e-9:
                    p_spike = max(p_spike, m.p_batt)
        pmax = V_BATT * m.ilim / c.get('driver_efficiency', 0.95)
        print(f'  555 feasible current: max terminal excess {worst_in:+.2e} V inside the feasible band, {worst_sp:+.1f} V on '
              f'{n_sp} spike samples (|w| > {(V_BATT + m.ilim * R) / Ko:.1f} rad/s); max wheel battery power {p_max:.1f} W '
              f'(bound V ilim / eta {pmax:.1f})')
        self.assertLessEqual(worst_in, 1e-9)
        self.assertGreater(n_sp, 0)
        self.assertLessEqual(p_max, pmax + 1e-6)
        self.assertEqual(p_spike, 0.0)                 # spikes: generating, never a battery load
        self.assertLessEqual(bound_viol, 1e-9)         # every sample: eta_d p_batt <= V_pack |i|

    def test_power_bound_guard(self):
        """finding 4: the battery-side power is clamped to V_pack |i| (|i| <= ilim): a state whose terminal voltage
        exceeds the pack (forced here: +300 rad/s with +ilim, which step()'s clamp never produces) draws V ilim / eta,
        not (Ko w + i R) i (~950 W); a feasible full-duty sample is untouched"""
        cfg, c, var = base.yaml_cfg()
        m = mm.Motor(var, c, DT); m.step(DT, 5.0, 5.0, V_BATT)
        Rm, R, Ko = m.consts(); eta = c.get('driver_efficiency', 0.95)
        m.i = m.ilim; m._power_heat(DT, 300.0, Rm, R, Ko)
        print(f'  555 forced spike: raw {(Ko * 300 + m.i * R) * m.i:.0f} W -> battery {m.p_batt:.1f} W (V ilim / eta '
              f'{V_BATT * m.ilim / eta:.1f})')
        self.assertAlmostEqual(m.p_batt, V_BATT * m.ilim / eta, places=9)
        m.i = (V_BATT - Ko * 5.0) / R; m._power_heat(DT, 5.0, Rm, R, Ko)       # full duty forward at 5 rad/s
        self.assertAlmostEqual(m.p_batt, (Ko * 5.0 + m.i * R) * m.i / eta, places=12)

    def test_plugging_current(self):
        """555 with the 6.5 A limit: V ilim / eta (84 W) < the stall power V^2 / R (110 W), so plugging can never
        reach the stall power (the 520 premise); check it is capped at V ilim / eta instead"""
        eta_d = base.yaml_cfg()[1].get('driver_efficiency', 0.95)
        plug = []
        self.sweep(mm, n=400, plug=plug)
        p_stall = max(p[0] for p in plug) / eta_d; p_lim = V_BATT * ILIM / eta_d
        n_above = sum(1 for p in plug if p[1] > p_lim + 1e-6); pm = max(p[1] for p in plug)
        print(f'  555 plugging: max {pm:.1f} W, cap V ilim / eta {p_lim:.1f} W, stall power {p_stall:.1f} W')
        self.assertLess(p_lim, p_stall)
        self.assertEqual(n_above, 0)
        self.assertGreater(pm, 0.9 * p_lim)          # the cap is reached (plugging does happen)


class I_StandstillLoad(base.I_StandstillLoad):
    def test_zero_command_current(self):
        """555: the A2 preload (mean 0.165 N m) is far below the 555 stall torque, so the old 'reaction' path draws
        preload / (Ko eta) (~0.7 A), not stall current; 'motion' draws only the gravity hold (flat: 0)"""
        m = base.motor(); Rm, R, Ko = m.consts()
        K = m.c.get('vehicle_mass_kg', 14.96) / 4 * 9.81 * m.c.get('wheel_radius', 0.04)
        pre = sum(base.A2_PRELOAD) / 4
        for grade in (0.0, -1.16):
            res = {}
            for mode in ('reaction', 'motion'):
                rows, _ = base.held_plant([(2.0, 0.0)], grade, base.A2_PRELOAD, mode=mode)
                res[mode] = sum(sum(abs(i) for i in rw[4]) / 4 for rw in rows[-50:]) / 50
            hold = K * abs(math.sin(math.radians(grade))) / (Ko * m.eta)
            print(f'  555 {grade:+.2f} deg zero command: |I| reaction {res["reaction"]:.3f} A (> motion), motion '
                  f'{res["motion"]:.3f} A (gravity hold {hold:.3f} A)')
            self.assertGreater(res['reaction'], res['motion'] + 0.3)    # the held preload is still (wrongly) driven
            self.assertLess(res['reaction'], ILIM)
            self.assertAlmostEqual(res['motion'], hold, delta=0.02)
            self.assertLess(res['motion'], 0.4)
        self.assertLess(pre, Ko * m.eta * (ILIM - m.I0))                 # why: the preload is below the stall torque

    def test_breakaway_with_preload(self):
        """555: even the old 'reaction' path breaks away (no A2 deadlock: torque >> preload); all modes cruise at 5"""
        for mode, imu in (('reaction', True), ('motion', True), ('motion', False)):
            rows, _ = base.held_plant([(1.0, 0.0), (3.0, 5.0)], -1.16, base.A2_PRELOAD, mode=mode, imu=imu)
            print(f'  555 vx 0.2 on -1.16 deg with preload, {mode} imu={imu}: {rows[-1][3]:.3f} m, w {rows[-1][2]:.2f}')
            self.assertGreater(rows[-1][3], 0.45)
            self.assertAlmostEqual(rows[-1][2], 5.0, delta=0.05)

    def test_real_stall_stays(self):
        """555: the 520 scenario (4.9 deg = its hold + 0.5) is climbed easily; the 555 stall needs a load the rigid
        1.5 N m plant joint cannot carry on any slope. Kept: at 4.9 deg the 555 reaches the request, no stall"""
        rows, _ = base.held_plant([(1.0, 0.0), (6.0, 2.5)], 4.9, mode='motion', imu=False)
        print(f'  555 4.9 deg no IMU: w {rows[-1][2]:.3f} rad/s, |I| {abs(rows[-1][4][0]):.2f} A')
        self.assertAlmostEqual(rows[-1][2], 2.5, delta=0.05)
        self.assertLess(abs(rows[-1][4][0]), ILIM)
        rows, _ = base.held_plant([(1.0, 0.0), (6.0, 2.5)], 4.9, mode='motion', imu=True)
        self.assertAlmostEqual(rows[-1][2], 2.5, delta=0.05)


class K_RollBack(base.K_RollBack):
    def test_drive_full_command(self):
        """555 at full command 7.5 rad/s uphill on 10 / 20 / 25 deg: hold at full duty >> the slope load (u_eq 0), it
        CLIMBS (the 520 rolled back at 20 / 25 deg); current within the firmware limit"""
        for grade in (10.0, 20.0, 25.0):
            rows, m, u, hold, R, Ko = self.drive(grade, [(1.0, 0.0), (8.0, 7.5)])
            w, x, i = rows[-1][2], rows[-1][3], rows[-1][4][0]
            print(f'  555 {grade:.0f} deg full command: load {base.slope_load(grade):.3f} N m vs hold {hold:.3f}: '
                  f'w {w:+.3f} rad/s, x {x:+.2f} m, I {i:.3f} A')
            self.assertEqual(u, 0.0)
            self.assertGreater(w, 7.0); self.assertGreater(x, 1.5)
            self.assertLessEqual(abs(i), ILIM + 1e-9)

    def test_drive_zero_command_and_downhill(self):
        """555: zero command on 25 / 3 deg -> held; downhill request -7.5 on 25 / 10 deg -> the brake holds it"""
        for grade, req in ((25.0, 0.0), (3.0, 0.0), (25.0, -7.5), (10.0, -7.5)):
            rows, m, u, hold, R, Ko = self.drive(grade, [(9.0, req)])
            w, x = rows[-1][2], rows[-1][3]
            print(f'  555 {grade:.0f} deg request {req:+.1f}: w {w:+.3f}, x {x * 1e3:+.1f} mm, I {rows[-1][4][0]:.3f} A')
            self.assertEqual(u, 0.0)
            if req == 0.0:
                self.assertLess(abs(w), 1e-3); self.assertLess(abs(x), 0.002)
            else:
                self.assertAlmostEqual(w, req, delta=0.01)

    def test_brake_disable(self):
        """555: BRAKE 3 deg and 0.95 x friction held (both below gbp Ko I0); DISABLE 10 deg: free roll at
        (G - gbp Ko I0) / J_tot (exact: no stiff term). BRAKE creep above the friction: test_brake_creep_25deg"""
        m = base.motor(); Rm, R, Ko = m.consts(); fr = m.gbp * Ko * m.I0
        for tau in (base.slope_load(3.0), 0.95 * fr):
            rows = base.wall_plant(mm.BRAKE, T=3.0, t_brake=0.0, k=0.0, tau_ext=tau, cx=base.FROZEN)
            self.assertLess(tau, fr); self.assertEqual(rows[-1][1], 0.0)
        G = base.slope_load(10.0)
        rows = base.wall_plant(mm.DISABLE, T=1.0, t_brake=0.0, k=0.0, tau_ext=G, cx=base.FROZEN)
        a = (rows[99][1] - rows[49][1]) / 0.5; a_exp = -(G - fr) / m.Jtot
        print(f'  555 DISABLE 10 deg: accel {a:+.2f} rad/s^2 (hand {a_exp:+.2f})')
        self.assertAlmostEqual(a, a_exp, delta=0.03 * abs(a_exp))

    def test_brake_creep_25deg(self):
        """BRAKE on 25 deg: terminal speed = the continuous hand calc within 1 % (was -1.82 vs -2.06 before the fix)"""
        G = base.slope_load(25.0)
        rows = base.wall_plant(mm.BRAKE, T=8.0, t_brake=0.0, k=0.0, tau_ext=G, cx=base.FROZEN)
        m = base.motor(); Rm, R, Ko = m.consts(); gp = m.gbp
        w_exp = -(G - gp * Ko * m.I0) / (gp * (Ko * Ko / R + Ko * m.cv))
        print(f'  555 BRAKE 25 deg: w {rows[-1][1]:+.3f} rad/s (continuous hand {w_exp:+.3f})')
        self.assertAlmostEqual(rows[-1][1], w_exp, delta=0.01 * abs(w_exp))

    def test_node_wiring(self):
        """node, IMU 20 / 5 deg nose-up, zero command, rigid wheel: the 555 holds both (no roll-back), g_static from
        the URDF mass"""
        for pitch in (20.0, 5.0):
            rec = base.k_node(mm, steps=900, pitch_deg=pitch, rigid=True, script=lambda t, rnd: [0.0] * 4, frozen=True)
            st = [json.loads(r[1]) for r in rec if r[0] == 's'][-1]
            w = [r for r in rec if r[0] == 'w'][-1][1]
            m = base.motor()
            G = st['g_static'][0]
            u, hold = base.rb_hand(m, G, V=st['v_batt'])
            print(f'  555 node {pitch:.0f} deg zero command: g_static {G:.4f} (hand {base.slope_load(pitch):.4f}), cmd '
                  f'{[round(v, 3) for v in w]}, rollback {st["rollback"]}, I {st["i_motor"]}')
            self.assertAlmostEqual(G, base.slope_load(pitch), delta=2e-4)   # no URDF fed: the yaml's 14.96 kg
            self.assertEqual(u, 0.0)
            self.assertEqual(w, [0.0] * 4); self.assertEqual(st['rollback'], [0.0] * 4)
            self.assertTrue(all(abs(i) <= ILIM for i in st['i_motor']))


if __name__ == '__main__':
    unittest.main(verbosity=2 if '-v' in sys.argv else 1, argv=[sys.argv[0]])
