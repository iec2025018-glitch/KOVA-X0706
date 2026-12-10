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


# COPY of wheelsim.run() (pid agent) with one change: the acceleration feed-forward filter is tied to ff_rate (the
# Jetson write rate) instead of cmd_rate, so a link case can sample its delayed reference at the 1 kHz loop rate
# without changing the controller itself.
def run_ff(p, ctrl_kw, ff_rate=100.0, f_loop=200.0, est='MT_tick', est_kw=None, duration=5.0, ref=lambda t: 0.0, load=lambda t, w: 0.0,
        ocv=lambda t: 11.7, cmd_rate=100.0, slew_rate=18.75, use_slew=True, plant_hz=None, friction='coulomb',
        tau_roll=0.03, ctrl_model=None, i_noise=0.01, seed=1, w0=None, log_every=1):
    """Closed loop. ref(t): wheel speed command [rad/s] as sent by the ROS side (sampled at cmd_rate, held);
    firmware slews it at slew_rate (rad/s^2) and uses the slew as acceleration FF. load(t, w): external torque
    [N m, + opposes forward]. ctrl_model: the parameter dict the firmware believes (default = nominal plant).
    Returns dict of lists (t, w, w_meas, ref, duty, i, vb, tau_hat, tau_model)."""
    import random
    rnd = random.Random(seed)
    T = 1.0 / f_loop
    if plant_hz is None: plant_hz = max(1000.0, 4.0 * f_loop)
    nsub = max(1, int(round(plant_hz / f_loop))); dt = T / nsub
    pl = ws.Plant(p, friction=friction, tau_roll=tau_roll)
    cm = ctrl_model or p
    ctrl = ws.WheelPI(T, cm, **ctrl_kw)
    enc = ws.Encoder(p['cpr']); es = ws.SpeedEstimator(est, T, p['cpr'], **(est_kw or {}))
    if w0:
        pl.w = w0; es.w = w0
        ctrl.I = 0.0
    t = 0.0; ref_held = 0.0; next_cmd = 0.0; r_s = w0 or 0.0; a_f = 0.0
    vmeas = ocv(0.0); imeas = 0.0
    L = dict(t=[], w=[], w_meas=[], ref=[], ref_s=[], duty=[], i=[], vb=[], tau_hat=[], tau_model=[], load=[])
    count = enc.count_at(pl.th * enc.k)
    n = int(round(duration * f_loop))
    edges_view = enc.edges
    for k in range(n):
        if t >= next_cmd - 1e-12:
            ref_held = ref(t); next_cmd += 1.0 / cmd_rate
        r_prev = r_s
        r_s = ws.slew(r_s, ref_held, slew_rate, T) if use_slew else ref_held
        # acceleration FF from the slewed reference, low-passed over ~2 command periods (the 100 Hz command
        # staircase makes the raw slew rate alternate between the limit and 0)
        a_f += T / (2.0 / ff_rate + T) * ((r_s - r_prev) / T - a_f)
        a_ref = a_f
        wm = es.update(t, count, edges_view)
        vmeas += T / (0.02 + T) * (pl.vb - vmeas)
        if p['sense']:
            # CS = |d| |i| (drive direction only), noise, ADC quantisation; firmware divides by |d| (min 0.05)
            cs = imeas + rnd.gauss(0, ws.CS_NOISE_A)
            cs = max(0.0, round(cs / ws.ADC_LSB_A) * ws.ADC_LSB_A)
            im = math.copysign(cs / max(abs(ctrl.duty), 0.05), ctrl.duty) if ctrl.duty != 0 else 0.0
        else:
            im = None
        duty = ctrl.update(r_s, a_ref, wm, vmeas, im)
        if k % log_every == 0:
            L['t'].append(t); L['w'].append(pl.w); L['w_meas'].append(wm); L['ref'].append(ref_held)
            L['ref_s'].append(r_s); L['duty'].append(duty); L['i'].append(pl.i); L['vb'].append(pl.vb)
            L['tau_hat'].append(ctrl.tau_hat); L['tau_model'].append(ctrl.tau_model)
        for j in range(nsub):
            tl = load(t, pl.w)
            th0, th1 = pl.step(dt, duty, ocv(t), tl)
            count = enc.update(t, th0, t + dt, th1)
            hs = abs(duty * pl.i) if duty * pl.i > 0 else 0.0     # high-side current, averaged
            imeas += dt / (0.001 + dt) * (hs - imeas)
            t += dt
        if k % log_every == 0:
            L['load'].append(load(t, pl.w))
    return L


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
            return events[j][1] if j >= 0 else ref(0.0)
        r_eff, rate = eff, F                      # sampled every loop tick
    else:
        r_eff, rate = ref, cmd_rate
    L = run_ff(p, kw, ff_rate=cmd_rate, f_loop=F, est=est, est_kw=est_kw, duration=duration, ref=r_eff, cmd_rate=rate,
               use_slew=use_slew, ocv=lambda t: TU.OCV_NOM, tau_roll=TU.ROLL, seed=seed, w0=w0,
               load=load or (lambda t, w: 0.0))
    return L


W0, W1 = 5.0, 5.75          # small-signal step (0.20 -> 0.23 m/s): the loop is not torque-limited


def step_metrics(L, t0=0.4, a=W0, b=W1):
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
    """Load step (0.03 N m per wheel at t0, 28 % of stall, ~1 deg slope) at constant command: speed dip, recovery into 2 %."""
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
    seeds = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
    const = lambda t: W0                         # noqa: E731
    lstep = lambda t, w: 0.03 if t >= 0.5 else 0.0   # noqa: E731
    res = {}
    for name, c in CASES.items():
        sm, tm, lm = [], [], []
        for sd in seeds:
            ts = 0.4 + 0.0019 * sd                  # step time spread over the 10 ms Jetson write period
            sm.append(step_metrics(run_case(c, lambda t, ts=ts: W1 if t >= ts else W0, False, 1.7, sd, w0=W0), t0=ts))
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
