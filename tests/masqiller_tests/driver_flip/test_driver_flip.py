#!/usr/bin/env python3
"""Unit tests for the swerve_driver.py flip / jitter handling (steer_hysteresis, 12 Dec, DRIVER_FLIP_12DEC.md).

    source /opt/ros/lyrical/setup.bash; python3 test_driver_flip.py [-v]

No simulator: the real SwerveDriver node is constructed (rclpy, never spun), its clock and publishers are replaced by
fakes and step() is called directly at 50 Hz; steering joints follow a P 10/s servo clipped at 3 rad/s (the gz model).
DRIVER (env) = driver under test (default: the source file); LEGACY (env) = the pre-change backup.
"""
import importlib.util
import math
import os
import sys
import unittest

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from geometry_msgs.msg import Twist

DRIVER = os.environ.get('DRIVER', os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts/swerve_driver.py'))
LEGACY = os.environ.get('LEGACY', os.path.expanduser(
    '~/swerve_metrics/masqiller_tests/results/masqiller_description_swerve_driver.py.pre_drvA'))
LITE = os.path.expanduser('~/swerve_metrics/fastsim/lite')
D2R = math.pi / 180


def load(path, name):
    spec = importlib.util.spec_from_loader(name, importlib.machinery.SourceFileLoader(name, path))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


SD = load(DRIVER, 'swerve_driver_new')
OLD = load(LEGACY, 'swerve_driver_old')


class Clock:
    def __init__(self): self.ns = 1_000_000_000
    def now(self): return Time(nanoseconds=self.ns)


class Pub:
    def __init__(self): self.data = None
    def publish(self, m): self.data = list(m.data)


class Rig:
    """one driver node + a steering servo model; tick() = one 20 ms driver cycle."""
    def __init__(self, mod, **params):
        self.n = mod.SwerveDriver(); self.clk = Clock()
        self.n.get_clock = lambda: self.clk
        self.n.last = self.clk.now(); self.n.t_prev = None
        self.n.pub_s, self.n.pub_w = Pub(), Pub()
        if params:
            self.n.set_parameters([Parameter(k, value=v) for k, v in params.items()])
        self.delta = [0.0] * 4
        self.n.steer_pos = list(self.delta)

    def tick(self, vx=0.0, vy=0.0, wz=0.0, servo=True):
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.n.on_cmd(m)
        self.clk.ns += 20_000_000
        self.n.steer_pos = list(self.delta)
        self.n.step()
        steer, wheel = self.n.pub_s.data, self.n.pub_w.data
        if servo:                                  # P 10/s clipped 3 rad/s, 2 x 10 ms (as lite's gz servo)
            for _ in range(2):
                self.delta = [d + max(-0.03, min(0.03, (c - d) * 0.1)) for d, c in zip(self.delta, steer)]
        return steer, wheel

    def close(self): self.n.destroy_node()


def jitter(n=400, seed=3):
    rng = np.random.default_rng(seed); out = []; sgn = 1
    while len(out) < n:
        for _ in range(rng.integers(1, 5)):        # MPPI at 10 Hz -> 5 driver ticks per command
            c = (sgn * rng.uniform(0.03, 0.12), 0.12, 0.3 if sgn > 0 else 0.12)
            out += [c] * 5
        sgn = -sgn
    return out[:n]


class PureHelpers(unittest.TestCase):
    def test_pick_solution(self):
        P = SD.pick_solution
        t, s, raw = P(30 * D2R, 0.2, 0.0, 0.1); self.assertAlmostEqual(t, 30 * D2R); self.assertGreater(s, 0)
        # 10 deg past the stop, module at 85 deg: today (window 0.1 rad) flips, hysteresis keeps +90 clamped
        t, s, raw = P(100 * D2R, 0.2, 85 * D2R, 0.1); self.assertAlmostEqual(t, -80 * D2R); self.assertLess(s, 0)
        t, s, raw = P(100 * D2R, 0.2, 85 * D2R, 40 * D2R)
        self.assertAlmostEqual(t, math.pi / 2); self.assertAlmostEqual(raw, 100 * D2R); self.assertGreater(s, 0)
        # module near the middle: the feasible side is nearer -> no clamp even inside the window
        t, s, raw = P(100 * D2R, 0.2, 2 * D2R, 40 * D2R); self.assertAlmostEqual(t, -80 * D2R)
        # 50 deg past: outside a 40 deg window -> flip
        t, s, raw = P(140 * D2R, 0.2, 88 * D2R, 40 * D2R); self.assertAlmostEqual(t, -40 * D2R)

    def test_project_twist(self):
        hx, hy = 0.1403, 0.238; L = math.hypot(hx, hy)
        ph = math.pi / 2; x, y = -hx, -hy                    # RR clamped at +90 deg
        row = ((-math.sin(ph), math.cos(ph), math.sin(ph) * y + math.cos(ph) * x), 0.0)
        t = SD.project_twist((-0.06, 0.12, 0.10), [row], L)
        mx = t[0] - t[2] * y; self.assertAlmostEqual(mx, 0.0, places=12)   # RR velocity exactly along +90 deg
        self.assertAlmostEqual(t[1], 0.12)                   # vy untouched (it is along the heading)
        # FL and FR both clamped at +90 deg -> pure vy
        rows = [((-1.0, 0.0, hy), 0.0), ((-1.0, 0.0, -hy), 0.0)]
        t = SD.project_twist((0.05, 0.12, 0.3), rows, L)
        self.assertTrue(np.allclose(t, (0.0, 0.12, 0.0), atol=1e-12))

    def test_soft_gate_factor(self):
        g, gs = 0.3, 0.61; f = SD.soft_gate_factor
        self.assertAlmostEqual(f(0.1, g, gs), math.cos(0.1))
        self.assertAlmostEqual(f(g + 1e-9, g, gs), math.cos(g), places=6)     # continuous at the gate
        self.assertEqual(f(gs, g, gs), 0.0); self.assertEqual(f(1.0, g, gs), 0.0)
        self.assertEqual(f(0.31, g, g), 0.0)                                   # gate_soft <= gate: hard gate
        e = np.linspace(g, gs, 50); k = [f(x, g, gs) for x in e]
        self.assertTrue(all(a >= b for a, b in zip(k, k[1:])))                 # monotone


class Node(unittest.TestCase):
    @classmethod
    def setUpClass(cls): rclpy.init()

    @classmethod
    def tearDownClass(cls): rclpy.try_shutdown()

    def run_seq(self, rig, seq):
        return [rig.tick(*c) for c in seq]

    def test_switch_off_is_bit_identical(self):
        rng = np.random.default_rng(7)
        seq = jitter(300) + [tuple(rng.normal(0, [0.15, 0.15, 0.6])) for _ in range(300)] + [(0, 0, 0)] * 30
        a, b = Rig(OLD), Rig(SD)
        try:
            self.assertFalse(b.n.hyst)
            for c in seq:
                ra, rb = a.tick(*c), b.tick(*c)
                self.assertEqual(ra, rb)
        finally:
            a.close(); b.close()

    def test_runtime_switch_back_off(self):
        a, b = Rig(OLD), Rig(SD, steer_hysteresis=True)
        try:
            b.n.set_parameters([Parameter('steer_hysteresis', value=False)])
            for c in jitter(200):
                self.assertEqual(a.tick(*c), b.tick(*c))
        finally:
            a.close(); b.close()

    def test_jitter_no_end_to_end_swings(self):
        seq = jitter(600)
        res = {}
        for name, rig in (('old', Rig(SD)), ('new', Rig(SD, steer_hysteresis=True))):
            try:
                out = self.run_seq(rig, seq)
            finally:
                rig.close()
            st = np.array([o[0] for o in out]); wh = np.array([o[1] for o in out])
            travel = np.abs(np.diff(st, axis=0)).sum()                   # rad of steering command travel
            zero = np.mean(np.all(np.abs(wh) < 1e-9, axis=1))
            rng_ = np.degrees(st.max(0) - st.min(0))
            res[name] = (travel, zero, float(np.abs(wh).mean()), rng_.max())
        old, new = res['old'], res['new']
        self.assertLess(new[1], 0.5 * old[1])                             # wheels zeroed far less often
        self.assertGreater(new[2], 1.5 * old[2])                          # mean wheel speed
        self.assertLessEqual(new[0], old[0])                              # no more steering travel than today
        self.assertLessEqual(new[3], old[3] + 1e-6)
        print(f'\n  jitter: steering travel {old[0]:.1f} -> {new[0]:.1f} rad, wheels-zero fraction {old[1]:.2f} -> '
              f'{new[1]:.2f}, mean |wheel| {old[2]:.2f} -> {new[2]:.2f} rad/s, max module range {old[3]:.0f} -> {new[3]:.0f} deg')

    def test_near_sideways_no_flips(self):
        """vy 0.15 with vx noise (sd 0.06 as in the 12 Dec live probe, new value every 0.1 s): today the modules flip end
        to end (180 deg); with hysteresis they stay on the + side (follow the in-range direction, clamp past the stop)."""
        rng = np.random.default_rng(5); seq = []
        for _ in range(120):
            seq += [(rng.normal(0, 0.06), 0.15, 0.0)] * 5
        res = {}
        for name, rig in (('old', Rig(SD)), ('new', Rig(SD, steer_hysteresis=True))):
            try:
                out = self.run_seq(rig, [(0.0, 0.15, 0.0)] * 100 + seq)
            finally:
                rig.close()
            st = np.array([o[0] for o in out[100:]]); wh = np.array([o[1] for o in out[100:]])
            res[name] = (np.degrees(st.max(0) - st.min(0)).max(), np.mean(np.all(np.abs(wh) < 1e-9, axis=1)))
        self.assertGreater(res['old'][0], 150)                            # today: end-to-end swings
        self.assertLess(res['new'][0], 40)                                # no flip
        self.assertLess(res['new'][1], 0.01)
        print(f"\n  near sideways: steering range {res['old'][0]:.0f} -> {res['new'][0]:.1f} deg, wheels-zero "
              f"{res['old'][1]:.2f} -> {res['new'][1]:.2f}")

    def test_hold_near_zero(self):
        rig = Rig(SD, steer_hysteresis=True)
        try:
            for _ in range(100):
                rig.tick(0.2, 0.0, 0.0)                                   # aligned at 0 deg
            s0 = list(rig.n.angles)
            rng = np.random.default_rng(1)
            for _ in range(100):                                          # tiny vectors in random directions
                c = rng.normal(0, 0.003, 3); c[2] *= 0.1
                rig.n.v = [0.0, 0.0, 0.0]                                 # no ramp memory: the vector itself is tiny
                s, w = rig.tick(*c)
                self.assertEqual(list(rig.n.angles), s0)                  # steering held
                self.assertTrue(all(abs(x) * 0.04 < 0.01 for x in w))     # |wheel| < hold_speed
        finally:
            rig.close()

    def test_persistent_crossing_flips_after_persist(self):
        rig = Rig(SD, steer_hysteresis=True)
        try:
            for _ in range(150):
                rig.tick(0.05, 0.2, 0.0)                                  # 76 deg, all modules
            # 20 deg past the stop (110 deg) and held: clamped at +90 until flip_persist, then the flip to -70 deg
            flip_tick = None
            for k in range(200):
                s, w = rig.tick(-0.0728, 0.2, 0.0)
                if flip_tick is None and s[0] < 1.2:
                    flip_tick = k
            self.assertIsNotNone(flip_tick)
            self.assertGreater(flip_tick * 0.02, 0.95)                    # not before flip_persist (1.0 s)
            self.assertLess(flip_tick * 0.02, 1.3)
            self.assertAlmostEqual(rig.delta[0], -70 * D2R, delta=0.03)   # ended on the other side
            rig2 = Rig(SD, steer_hysteresis=True)
            for _ in range(150):
                rig2.tick(0.05, 0.2, 0.0)
            s, _ = rig2.tick(-0.2, 0.2, 0.0)                              # 135 deg: 45 deg past > flip_margin 40
            s, _ = rig2.tick(-0.2, 0.2, 0.0)
            self.assertLess(s[0], rig2.n.angles[0] + 1e-9); self.assertLess(s[0], 1.5)   # flips at once
            rig2.close()
        finally:
            rig.close()

    def test_gate_guarantee_kept(self):
        """a module more than steer_gate_soft off -> every wheel 0 and the body ramp waits (11 Dec guarantee)."""
        rig = Rig(SD, steer_hysteresis=True)
        try:
            for _ in range(100):
                rig.tick(0.2, 0.0, 0.0)
            rig.delta = [1.2] * 4                                          # 69 deg off (> steer_gate_soft 0.61)
            v_before = list(rig.n.v)
            s, w = rig.tick(0.2, 0.0, 0.0, servo=False)
            self.assertTrue(all(x == 0.0 for x in w))
            self.assertEqual(rig.n.v, v_before)
            # in the soft band: every wheel scaled by one factor, nonzero, ramp frozen
            rig2 = Rig(SD, steer_hysteresis=True)
            for _ in range(100):
                rig2.tick(0.2, 0.0, 0.0)
            rig2.delta = [0.45, 0.45, 0.45, 0.45]                          # 26 deg off, all modules
            s, w = rig2.tick(0.2, 0.0, 0.0, servo=False)
            k = SD.soft_gate_factor(0.45, 0.3, 0.61)
            self.assertTrue(all(abs(x - k * 0.2 / 0.04) < 1e-6 for x in w), (w, k))
            self.assertEqual(rig2.n.v, [0.2, 0.0, 0.0])
            rig2.close()
        finally:
            rig.close()

    def test_phase1_moves_unchanged(self):
        seq = [(0.30, 0, 0)] * 250 + [(0, 0, 0)] * 50 + [(0, 0.30, 0)] * 250 + [(0, 0, 0)] * 50 + [(0, 0, 0.8)] * 250
        a, b = Rig(SD), Rig(SD, steer_hysteresis=True)
        try:
            oa = self.run_seq(a, seq); ob = self.run_seq(b, seq)
        finally:
            a.close(); b.close()
        for end in (250, 550, 850):                                       # steady state at the end of each move
            self.assertTrue(np.allclose(oa[end - 1][0], ob[end - 1][0], atol=1e-9))
            self.assertTrue(np.allclose(oa[end - 1][1], ob[end - 1][1], atol=1e-9))
        self.assertTrue(np.allclose(ob[249][1], [7.5] * 4))               # 0.30 m/s / 0.04 m
        self.assertTrue(np.allclose(ob[549][0], [math.pi / 2] * 4))

    def test_lite_port_matches_node(self):
        sys.path.insert(0, LITE); sys.path.insert(0, os.path.dirname(LITE))
        from masq_lite import MasqLite
        for hyst in (False, True):
            sim = MasqLite(1, driver_rev='drvA' if hyst else 'common_gate', motor='ideal')
            rig = Rig(SD, steer_hysteresis=hyst)
            rng = np.random.default_rng(11)
            seq = jitter(400) + [tuple(rng.normal(0, [0.12, 0.12, 0.5])) for _ in range(250)] + \
                [(0.15, 0.10, 0)] * 100 + [(-0.15, 0.10, 0)] * 100
            try:
                for c in seq:
                    sim.set_twist(*c)
                    rig.delta = list(sim.delta[0])                        # node sees lite's measured angles
                    s, w = rig.tick(*c, servo=False)
                    sim.step(2)                                           # lite driver runs on the first sub-step
                    self.assertTrue(np.allclose(w, sim.spd_hold[0], atol=1e-9), (hyst, c, w, sim.spd_hold[0]))
                    self.assertTrue(np.allclose(s, sim.steer_cmd[0], atol=1e-9))
            finally:
                rig.close()


if __name__ == '__main__':
    unittest.main()
