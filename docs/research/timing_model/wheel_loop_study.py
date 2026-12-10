#!/usr/bin/env python3
"""Offline wheel-speed loop under the timing model (research/timing_model): reuses the PID pre-tune simulator
~/swerve_metrics/masqiller_tests/pid/wheelsim.py (JGB37-520 330 rpm + VNH5019 + 3S, Teensy PI at 1 kHz with the
gains chosen by tune.py) and adds what the timing model says about its inputs:
  speed feedback   MT_fast (the pid agent's firmware estimator) vs MA 20 ms window (the 20 ms encoder windows of the
                   timing model / slip work), 40 ms (x2)
  setpoint path    Jetson ros2_control writes at cmd_rate (100 Hz; x2 = 50 Hz), USB latency U(2, 5) ms (x2 = U(4, 10)),
                   1 % CMD frames lost (the Teensy keeps the previous setpoint)
Metrics per case (mean over seeds): raw step 0 -> 7.5 rad/s (no firmware slew): overshoot %, 10-90 % rise, 5 % settling;
Nav2-style trapezoid (0.6 m/s^2 ramp, firmware slew on): RMS and max |w - ref(t)| against the UNdelayed command.
The Gazebo sim itself has an ideal velocity servo: these numbers are what the sim does not show.
Output: results/wheel_loop.json + console table.
"""
import json
import math
import os
import random
import sys
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
PID = os.path.expanduser('~/swerve_metrics/masqiller_tests/pid')
sys.path.insert(0, PID)
import wheelsim as ws    # noqa: E402
import tune as TU        # noqa: E402

S = json.load(open(os.path.join(PID, 'results', 'summary.json')))
VAR = 'jgb37_520_12v_330rpm'; DRV = 'vnh5019'; F = 1000.0
CH = S['chosen'][f'{DRV}|{VAR}|{int(F)}']
W = TU.W_MAX


class Est(ws.SpeedEstimator):
    """wheelsim estimator with a configurable MA window (wheelsim fixes it at max(T, 20 ms))."""
    def __init__(self, mode, T, cpr, ma_window=None, **kw):
        super().__init__(mode, T, cpr, **kw)
        if ma_window:
            self.hist = deque(maxlen=int(round(ma_window / T)) + 1)


ws.SpeedEstimator = Est


def run_case(case, ref, use_slew, duration, seed, w0=None, load=None):
    p = ws.motor_params(VAR, DRV)
    kw = TU.ctrl_kw(CH)
    est = case.get('est', TU.EST)
    est_kw = {'ma_window': case['ma_window']} if case.get('ma_window') else None
    lat = case.get('lat'); drop = case.get('drop', 0.0); cmd_rate = case.get('cmd_rate', 100.0)
    rng = random.Random(seed)
    if lat:
        # the Jetson writes at cmd_rate; each written value becomes effective at t_w + U(lat) (FIFO, 1 ms tick)
        period = 1.0 / cmd_rate
        events = []; t = 0.0; last = 0.0
        while t < duration + 0.1:
            if rng.random() >= drop:
                d = max(t + rng.uniform(*lat), last); last = d
                events.append((math.ceil(d * 1000 - 1e-9) / 1000.0, ref(t)))
            t += period
        import bisect
        ts = [e[0] for e in events]

        def eff(t):
            j = bisect.bisect_right(ts, t + 1e-12) - 1
            return events[j][1] if j >= 0 else 0.0
        r_eff, rate = eff, F                      # sampled every loop tick
    else:
        r_eff, rate = ref, cmd_rate
    L = ws.run(p, kw, f_loop=F, est=est, est_kw=est_kw, duration=duration, ref=r_eff, cmd_rate=rate,
               use_slew=use_slew, ocv=lambda t: TU.OCV_NOM, tau_roll=TU.ROLL, seed=seed, w0=w0,
               load=load or (lambda t, w: 0.0))
    return L


W0, W1 = 5.0, 5.75          # small-signal step (0.20 -> 0.23 m/s): the loop is not torque-limited


def step_metrics(L, t0=0.2, a=W0, b=W1):
    """Small step a -> b: overshoot % of the step, 10-90 % rise, settling into +-5 % of the step (0.04 rad/s)."""
    t, w = L['t'], L['w']
    after = [(ti, wi) for ti, wi in zip(t, w) if ti >= t0]
    h = b - a
    peak = max(wi for _, wi in after)
    t10 = next(ti for ti, wi in after if wi >= a + 0.1 * h)
    t90 = next(ti for ti, wi in after if wi >= a + 0.9 * h)
    settle = t0
    for ti, wi in after:
        if abs(wi - b) > 0.05 * h:
            settle = ti
    return dict(overshoot_pct=round(100 * (peak - b) / h, 1), rise_ms=round(1000 * (t90 - t10), 1),
                settle_ms=round(1000 * (settle - t0), 1), delay_10pct_ms=round(1000 * (t10 - t0), 1))


def load_metrics(L, t0=0.5, w=W0):
    """Load step (0.10 N m per wheel at t0, ~4 deg slope) at constant command: speed dip, recovery into 2 %."""
    after = [(ti, wi) for ti, wi in zip(L['t'], L['w']) if ti >= t0]
    dip = w - min(wi for _, wi in after)
    rec = t0
    for ti, wi in after:
        if abs(wi - w) > 0.02 * w:
            rec = ti
    return dict(dip=round(dip, 3), recover_ms=round(1000 * (rec - t0), 1))


def track_metrics(L, ref):
    e = [wi - ref(ti) for ti, wi in zip(L['t'], L['w']) if ti > 0.2]
    return dict(rms=round(math.sqrt(sum(x * x for x in e) / len(e)), 4), max=round(max(abs(x) for x in e), 4))


CASES = {
    'design (MT_fast, no link)': dict(),
    'MT_fast + link': dict(lat=(0.002, 0.005), drop=0.01),
    'MA20 (no link)': dict(est='MA'),
    'MA20 + link (timing model)': dict(est='MA', lat=(0.002, 0.005), drop=0.01),
    'x2 window MA40 + link': dict(est='MA', ma_window=0.040, lat=(0.002, 0.005), drop=0.01),
    'x2 latency MA20 + link U(4,10)': dict(est='MA', lat=(0.004, 0.010), drop=0.01),
    'x2 Jetson period (50 Hz) MA20 + link': dict(est='MA', lat=(0.002, 0.005), drop=0.01, cmd_rate=50.0),
    'x2 drops MA20 + link 2 %': dict(est='MA', lat=(0.002, 0.005), drop=0.02),
}


def main():
    seeds = [1, 2, 3, 4, 5]
    step = lambda t: W1 if t >= 0.2 else W0      # noqa: E731
    const = lambda t: W0                         # noqa: E731
    lstep = lambda t, w: 0.10 if t >= 0.5 else 0.0   # noqa: E731
    res = {}
    for name, c in CASES.items():
        sm, tm, lm = [], [], []
        for sd in seeds:
            sm.append(step_metrics(run_case(c, step, False, 1.5, sd, w0=W0)))
            lm.append(load_metrics(run_case(c, const, False, 1.5, sd, w0=W0, load=lstep)))
            tm.append(track_metrics(run_case(c, TU.trapezoid, True, 4.5, sd), TU.trapezoid))
        avg = lambda xs, k: round(sum(x[k] for x in xs) / len(xs), 2)    # noqa: E731
        res[name] = dict(case=c, step={k: avg(sm, k) for k in sm[0]}, step_worst_overshoot=max(x['overshoot_pct'] for x in sm),
                         track={k: avg(tm, k) for k in tm[0]}, load={k: avg(lm, k) for k in lm[0]})
        r = res[name]
        print(f"{name:40s} overshoot {r['step']['overshoot_pct']:6.2f} % (worst {r['step_worst_overshoot']:5.2f})  "
              f"rise {r['step']['rise_ms']:6.1f} ms  settle(5%) {r['step']['settle_ms']:6.1f} ms  "
              f"dead {r['step']['delay_10pct_ms']:5.1f} ms | load dip {r['load']['dip']:.3f} rad/s rec {r['load']['recover_ms']:6.1f} ms"
              f" | ramp track rms {r['track']['rms']:.3f} max {r['track']['max']:.3f} rad/s",
              flush=True)
    json.dump(dict(gains=CH, variant=VAR, driver=DRV, loop_hz=F, results=res),
              open(os.path.join(HERE, 'results', 'wheel_loop.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
