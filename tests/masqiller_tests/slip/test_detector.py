"""Offline unit tests of the terrain_proprioception detector core (no ROS, no sim): python3 test_detector.py"""
import math
import os
import sys

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_recovery/scripts'))
import terrain_proprioception as TP  # noqa: E402

NAMES = ([c + '_wheel_joint' for c in TP.CORNERS] + [c + '_steer_joint' for c in TP.CORNERS]
         + [c + '_suspension_joint' for c in TP.CORNERS])
R = 0.04
G = 9.80665


def run(profile, T=4.0, params=None, motor=None, dt_imu=0.005):
    """profile(t) -> dict(w=[4] rad/s, cmd=[4], ekf=(vx,vy,wz), acc=(ax,ay), spring=[4], effort=[4], tof=[4],
    steer=[4], width=(left, right) arm travel m: optional, adds width_*_joint). Returns (core, events, outputs)."""
    c = TP.Core(params)
    c.set_geometry(None, [-0.068] * 4 + [], [((0.37, 0.24, 0.03), (0.0, 0.5, 0.0, 0.866))] * 4)
    outs = []
    pos = [0.0] * 4
    n = int(T / dt_imu)
    for k in range(n):
        t = k * dt_imu
        p = profile(t)
        q = (0.0, 0.0, 0.0, 1.0)
        c.on_imu(t, q, (p.get('acc', (0, 0))[0], p.get('acc', (0, 0))[1], G), (0.0, 0.0, p['ekf'][2]))
        pos = [pos[i] + p['w'][i] * dt_imu for i in range(4)]
        if k % 2 == 0:
            st = p.get('steer', [0.0] * 4)
            wd = list(p['width']) if 'width' in p else []
            names = NAMES + (['width_left_joint', 'width_right_joint'] if wd else [])
            c.on_js(t, names, list(pos) + list(st) + list(p.get('spring', [-0.010] * 4)) + wd,
                    list(p['w']) + [0.0] * (8 + len(wd)), list(p.get('effort', [0.3] * 4)) + [0.0] * (8 + len(wd)))
            c.on_ekf(t, *p['ekf'])
            c.on_cmd(t, p['cmd'])
            for i, r in enumerate(p.get('tof', [0.09] * 4)):
                c.on_tof(t, i, r)
            if motor:
                c.on_motor(t, motor(t))
        if k % 4 == 0:
            o = c.tick(t)
            if o:
                outs.append(o)
    return c, c.det.events, outs


def first(events, state):
    return next((e[0] for e in events if e[3] == state), None)


def test_normal_drive():
    def prof(t):
        v = min(0.3, 0.6 * t)
        a = 0.6 if t < 0.5 else 0.0
        return dict(w=[v / R] * 4, cmd=[v / R] * 4, ekf=(v, 0.0, 0.0), acc=(a, 0.0))
    c, ev, _ = run(prof)
    assert not ev, ev


def test_near_zero_speed_noise():
    def prof(t):
        n = 0.004 * math.sin(37 * t)
        return dict(w=[n / R, -n / R, n / R, 0.0], cmd=[0.0] * 4, ekf=(0.001, 0.0, 0.0), acc=(0.05 * math.sin(50 * t), 0))
    c, ev, _ = run(prof)
    assert not ev, ev


def test_stuck_spinning():
    """drives at 0.2, at t=1 the body stops dead (decel spike), front wheels blocked, rear spin, EKF says 0.1"""
    def prof(t):
        moving = t < 1.0
        return dict(w=[5.0] * 4 if moving else [0.0, 0.0, 5.0, 5.0], cmd=[5.0] * 4,
                    ekf=(0.2 if moving else 0.1, 0.0, 0.0), acc=(-2.0 if 1.0 <= t < 1.1 else 0.0, 0.0),
                    effort=[0.4] * 4 if moving else [1.2, 1.2, 1.45, 1.45])
    c, ev, _ = run(prof)
    ts, tb = first(ev, 'STUCK'), first(ev, 'BLOCKED')
    assert ts is not None and ts - 1.0 < 0.5, ev
    assert tb is not None and tb - 1.0 < 0.5, ev


def test_stuck_without_torque():
    def prof(t):
        moving = t < 1.0
        return dict(w=[5.0] * 4 if moving else [0.0, 0.0, 5.0, 5.0], cmd=[5.0] * 4,
                    ekf=(0.2 if moving else 0.1, 0.0, 0.0), acc=(-2.0 if 1.0 <= t < 1.1 else 0.0, 0.0))
    c, ev, _ = run(prof, params=dict(torque_source='none'))
    assert first(ev, 'STUCK') is not None, ev


def test_motor_torque_first_class():
    """with motor-model torque available, STUCK is refused while the measured load is low"""
    def prof(t):
        moving = t < 1.0
        return dict(w=[5.0] * 4 if moving else [5.0, 5.0, 5.0, 5.0], cmd=[5.0] * 4,
                    ekf=(0.2, 0.0, 0.0), acc=(-2.0 if 1.0 <= t < 1.1 else 0.0, 0.0))
    low = lambda t: dict(tau_load=[0.05] * 4, tau_avail=[1.0] * 4, i_motor=[0.1] * 4, limited=[False] * 4)  # noqa
    high = lambda t: dict(tau_load=[0.9] * 4, tau_avail=[1.0] * 4, i_motor=[2.0] * 4, limited=[True] * 4)  # noqa
    _, ev_low, o = run(prof, motor=low)
    assert first(ev_low, 'STUCK') is None, ev_low
    assert o[-1]['wheels'][0]['torque_source'] == 'motor'
    _, ev_high, _ = run(prof, motor=high)
    assert first(ev_high, 'STUCK') is not None, ev_high


def test_hanging():
    def prof(t):
        drop = t >= 1.0
        return dict(w=[5.0] * 4, cmd=[5.0] * 4, ekf=(0.2, 0.0, 0.0),
                    spring=[-0.0249 if drop else -0.01, -0.01, -0.01, -0.01],
                    tof=[0.20 if drop else 0.09, 0.09, 0.09, 0.09],
                    effort=[0.02 if drop else 0.3, 0.3, 0.3, 0.3])
    c, ev, _ = run(prof)
    th = first(ev, 'HANGING')
    assert th is not None and th - 1.0 < 0.3, ev
    assert all(e[1] == 'front_left' for e in ev if e[3] == 'HANGING')


def test_slipping_hysteresis():
    """wheels run 50 % ahead of the body for 1 s (spin-up on low mu), then roll again"""
    def prof(t):
        sl = 1.0 <= t < 2.0
        return dict(w=[(0.3 if sl else 0.2) / R] * 4, cmd=[0.2 / R] * 4, ekf=(0.2, 0.0, 0.0))
    # EKF = wheels here would hide it; give the EKF the true body speed as a well-aiding estimator would
    c, ev, _ = run(prof)
    ton = first(ev, 'SLIPPING')
    assert ton is not None and 1.0 < ton < 1.4, ev
    toff = next((e[0] for e in ev if e[2] == 'SLIPPING' and e[3] == 'OK'), None)
    assert toff is not None and toff > 2.0, ev
    assert sum(1 for e in ev if e[3] == 'SLIPPING') == 4, ev   # one episode per wheel, no chatter


def width_profile(t, t_end=2.4, rate=0.05, drive_at=None, with_width=True):
    """body still; both arms move inward at `rate` from t = 0.2 to t_end (0.1 s ramps), modules at +90 deg and the
    wheels rolling with the arms, as swerve_driver's width feed-forward does (FL/RL roll -y, FR/RR +y). From
    drive_at: modules at 0, wheels commanded 5 rad/s forward, body still (a real stuck)."""
    if drive_at is not None and t >= drive_at:
        d = dict(w=[5.0] * 4, cmd=[5.0] * 4, ekf=(0.0, 0.0, 0.0), steer=[0.0] * 4,
                 effort=[1.2] * 4, acc=(-2.0 if t - drive_at < 0.1 else 0.0, 0.0))
        if with_width:
            x = -rate * (t_end - 0.2 - 0.1)
            d['width'] = (x, x)
        return d
    ramp = lambda u: max(0.0, min(1.0, u / 0.1))  # noqa: E731
    k = min(ramp(t - 0.2), ramp(t_end - t))       # arm speed profile 0..1
    # arm travel: exact integral of the trapezoid (ramp up from 0.2 minus ramp up from t_end - 0.1)
    g = lambda u: 0.0 if u < 0 else (u * u / 0.2 if u < 0.1 else u - 0.05)  # noqa: E731
    x = -rate * (g(t - 0.2) - g(t - (t_end - 0.1)))
    v = rate * k                                  # inward arm speed
    w = [-v / R, v / R, -v / R, v / R]            # left wheels roll -y, right +y, at +90 deg
    d = dict(w=w, cmd=list(w), ekf=(0.0, 0.0, 0.0), steer=[math.pi / 2] * 4)
    if with_width:
        d['width'] = (x, x)
    return d


def test_width_change_standing_still():
    """11 Dec mix1: the BT stopped for 'narrow_for_gap', the width feed-forward rolled all four wheels with the
    arms (0.05 m/s) while the body stood still -> SLIPPING then STUCK on all four, a recovery and a lost mission.
    The arm speed is now part of the contact-point speed: no state change at all."""
    _, ev, o = run(width_profile, T=3.5)
    assert not ev, ev
    # the finite-difference arm rate lags the wheels by ~width_rate_tau: short slip blips at the 0.1 s speed ramps
    # only (well under slip_on for the 0.2 s SLIPPING needs); in the steady part the slip is ~0
    ramps = lambda t: 0.2 <= t <= 0.55 or 2.25 <= t <= 2.6  # noqa: E731
    steady = [abs(wh['slip']) for out in o if not ramps(out['t']) for wh in out['wheels']]
    assert max(steady) < 0.05, max(steady)
    assert max(abs(wh['slip']) for out in o for wh in out['wheels']) < 0.6


def test_width_change_without_width_joints_still_flags():
    """test power: the same wheel motion without width joint states reads as spinning in place (the old behaviour)"""
    _, ev, _ = run(lambda t: width_profile(t, with_width=False), T=3.5)
    assert first(ev, 'SLIPPING') is not None or first(ev, 'STUCK') is not None, ev


def test_stuck_after_width_change():
    """a real stuck right after a width change is still caught (width_settle gate 0.4 s)"""
    _, ev, _ = run(lambda t: width_profile(t, drive_at=2.6), T=4.5)
    early = [e for e in ev if e[0] < 2.6]
    assert not early, early
    ts = first(ev, 'STUCK') or first(ev, 'BLOCKED')
    assert ts is not None and ts - 2.6 < 1.0, ev


DEG = dict(degrade=True)


def test_degraded_normal_drive_330_and_107():
    def prof(t):
        v = min(0.3, 0.6 * t)
        return dict(w=[v / R] * 4, cmd=[v / R] * 4, ekf=(v, 0.0, 0.0), acc=(0.6 if t < 0.5 else 0.0, 0.0))
    cur = lambda t: dict(tau_load=[0.03] * 4, tau_avail=[0.1] * 4, i_motor=[0.4] * 4, limited=[False] * 4)  # noqa
    for cpr in (827.0, 2464.0):
        _, ev, o = run(prof, T=6.0, params=dict(DEG, enc_cpr=cpr), motor=cur)
        assert not ev, (cpr, ev)
        assert o[-1]['wheels'][0]['torque_source'] == 'current', o[-1]['wheels'][0]


def test_degraded_stuck_latency():
    def prof(t):
        moving = t < 1.0
        return dict(w=[5.0] * 4 if moving else [0.0, 0.0, 5.0, 5.0], cmd=[5.0] * 4,
                    ekf=(0.2 if moving else 0.1, 0.0, 0.0), acc=(-2.0 if 1.0 <= t < 1.1 else 0.0, 0.0))
    cur = lambda t: dict(tau_load=[0.1] * 4, tau_avail=[0.1] * 4, i_motor=[0.5 if t < 1.0 else 1.15] * 4,  # noqa
                         limited=[t >= 1.0] * 4)
    _, ev, _ = run(prof, params=DEG, motor=cur)
    ts = first(ev, 'STUCK')
    assert ts is not None and ts - 1.0 < 0.5, ev


def test_observer_imu_stamps_under_link_jitter():
    """Realistic timing (research/timing_model): 100 Hz IMU samples reach the detector after the Teensy frame wait
    U(0, 10 ms) + USB U(2, 5 ms) + 3 ms filter (FIFO). Body at a steady 0.2 m/s; the sampled accel carries 50 Hz-phase
    impulses with zero mean (2, -0.5, -0.5, -0.5, -0.5 m/s^2, under the acc_spike gate). Integrating over the sample
    stamps keeps the observer on the EKF; over receipt intervals it random-walks to the decouple gate (0.07 m/s),
    which is how it came to report a 'stopped' body at full speed (11 Dec timing-model false alarms)."""
    import random

    def drift(stamped, seed):
        o = TP.Observer(dict(TP.DEFAULTS))
        rng, last, mx = random.Random(seed), 0.0, 0.0
        for k in range(600):
            ts = k * 0.01
            rc = max(last, ts + rng.uniform(0, 0.010) + rng.uniform(0.002, 0.005) + 0.003)
            last = rc
            a = (2.0, -0.5, -0.5, -0.5, -0.5)[k % 5]
            o.imu(rc, (0, 0, 0, 1), (a, 0.0, G), (0, 0, 0), (0.2, 0.0), dict(cmd_steady=True), ts if stamped else None)
            mx = max(mx, o.innov)
        return mx
    for seed in (1, 2, 3):
        s, r = drift(True, seed), drift(False, seed)
        assert s < 0.035, f'seed {seed}: stamped innovation {s:.3f}'
        assert r > 1.5 * s, f'seed {seed}: receipt-time innovation {r:.3f} vs stamped {s:.3f} (test lost its power)'


def test_degrader_encoder_windows_on_sample_clock():
    """The sim-only Degrader (Teensy emulation) closes its 20 ms encoder windows on the plant sample clock, as the
    Teensy does on its own clock. Joint states received with the Jetson read() lateness U(0, 10 ms) + 1 ms jitter must
    not change the reported speed: windows on receipt times read 0.2 m/s as 0.14-0.29 m/s (11 Dec timing-model
    false STUCK on slope_5)."""
    import random
    names = NAMES
    for seed in (1, 2):
        c = TP.Core(dict(degrade=True, degrade_seed=seed, link_drop=0.0))
        rng, w, worst = random.Random(seed), 5.0, 0.0       # 5 rad/s = 0.2 m/s rim
        for k in range(1, 400):
            ts = k * 0.002                                  # 500 Hz plant joint states
            if k % 5:
                continue                                    # read() at 100 Hz
            t = ts + rng.uniform(0, 0.010) + rng.uniform(0, 0.001)
            c.on_js(t, names, [w * ts] * 4 + [0.0] * 8, [w] * 4 + [0.0] * 8, [0.0] * 12, None, ts)
            if c.js is not None and ts > 0.1:
                worst = max(worst, max(abs(x - w) for x in c.js['w']) * R)
        # quantisation alone: 1 count / 20 ms = 2 pi / 827 / 0.02 rad/s x r = 0.015 m/s
        assert worst < 0.016, f'seed {seed}: worst wheel-speed error {worst:.3f} m/s'


if __name__ == '__main__':
    fails = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_') and callable(f):
            try:
                f()
                print(f'PASS {k}')
            except AssertionError as e:
                fails += 1
                print(f'FAIL {k}: {e}')
    sys.exit(1 if fails else 0)
