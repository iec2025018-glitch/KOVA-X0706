#!/usr/bin/env python3
"""Driver flip study (12 Dec, DRIVER_FLIP_12DEC.md): replay command streams through lite's swerve driver ports and
measure how often the wheels are zeroed and how often modules swing end to end.

    python3 driver_flip_replay.py [--mode main|sweep]   -> results/driver_flip_<mode>.md

Command streams (zero-order hold, open loop, FLAT ground: this isolates the driver; terrain and closed-loop
navigation are not reproduced):
  gz traces  planning/logs/trace_gate_rubicon1_*.jsonl 'cmd' records (/cmd_vel_nav, 2 Hz decimated by trace_rec.py)
  synthetic  10 Hz (the MPPI controller rate): mppi_jitter (vy 0.12, wz 0.2-0.4, vx sign flipping every 1-4 cycles,
             as in the 12 Dec live probe), side_noise (vy 0.15, vx noise sd 0.03), turn_cross (a real, persistent
             change of direction across sideways every 5 s), creep (vx ramps through 0 with tiny vy noise), phase1
             (forward 0.30, sideways 0.30, spin 0.80: steady values must not change).
Driver revs: common_gate (today's swerve_driver.py), drvA (steer_hysteresis true; DEFAULT below; ablations of (a) (b) (c);
--mode sweep: one parameter at a time). Motors: ideal (Gazebo velocity servo, no motor model) and dc (JGB37-520 12 V 330 rpm, eta 0.297).

Metrics per stream (driver ticks with a moving command, |v| > 0.01 m/s or |wz| > 0.02 rad/s):
  zero      fraction of ticks with ALL wheel requests 0
  zero_side the same, restricted to ticks with some module direction within 20 deg of sideways
  swings/min  steering-target jumps > 90 deg between ticks (a module going end to end), per minute
  fallback  common-gate fallback entries (= the driver's "per-module gating" warning)
  lin_eff   integral of body velocity along the commanded direction / integral of |commanded v|
  yaw_eff   integral of wz_actual * wz_cmd / integral of wz_cmd^2
  I_mot     mean motor current per wheel (A, dc only): stall heating proxy
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(HERE))
from masq_lite import MasqLite, SX, SY        # noqa: E402

LOGS = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/logs')
TRACES = ['slope2planner_p4trace', 'slope2planner_p6', 'planner_ideal_p7', 'planner_ideal_p9']   # real p4trace / p6,
# ideal p7 (PathAngleCritic, mechanism A seen live) / p9 (current ideal overlay); the others are partial repeats
MOTORS = {'ideal': dict(motor='ideal'), 'dc330': dict(motor='dc', variant='jgb37_520_12v_330rpm')}


def trace_stream(tag):
    f = os.path.join(LOGS, f'trace_gate_rubicon1_{tag}.jsonl')
    if not os.path.exists(f):
        return None
    C = [json.loads(l) for l in open(f) if '"k": "cmd"' in l]
    if len(C) < 10:
        return None
    t = np.array([c['t'] for c in C]); t -= t[0]
    return t, np.array([[c['vx'], c['vy'], c['wz']] for c in C])


def synth(name, seed=1):
    rng = np.random.default_rng(seed)
    if name == 'mppi_jitter':                     # 12 Dec live probe: (0.12, 0.12, 0.25) / (-0.06, 0.12, 0.10)
        n = 600; out = []; sgn = 1; k = 0; wz = 0.3
        while len(out) < n:
            run = rng.integers(1, 5); wz = rng.uniform(0.2, 0.4) if rng.random() < 0.3 else wz
            for _ in range(run):
                vx = sgn * (rng.uniform(0.03, 0.12) if sgn > 0 else rng.uniform(0.03, 0.08))
                out.append([vx, 0.12 + rng.normal(0, 0.01), wz * (1.0 if sgn > 0 else 0.4)])
            sgn = -sgn
        c = np.array(out[:n])
    elif name == 'side_noise':
        n = 300; c = np.stack([rng.normal(0, 0.03, n), np.full(n, 0.15), np.zeros(n)], 1)
    elif name == 'turn_cross':                    # a real heading change across sideways, held 5 s each
        blk = [[0.15, 0.10, 0.0], [-0.15, 0.10, 0.0]] * 3
        c = np.repeat(np.array(blk), 50, axis=0)
    elif name == 'creep':                         # decelerate through zero: near-zero vectors in random directions
        vx = np.concatenate([np.linspace(0.1, -0.1, 100), np.linspace(-0.1, 0.1, 100)])
        c = np.stack([vx, rng.normal(0, 0.003, 200), rng.normal(0, 0.01, 200)], 1)
    elif name == 'phase1':
        c = np.repeat(np.array([[0.30, 0, 0], [0, 0, 0], [0, 0.30, 0], [0, 0, 0], [0, 0, 0.80], [0, 0, 0]]), 50, axis=0)
    else:
        raise ValueError(name)
    return np.arange(len(c)) * 0.1, c


DEFAULT = dict(H=math.degrees(0.70), T=1.0, hold=0.01, soft=math.degrees(0.61), mode='project')   # = driver defaults
GATE_DEG = math.degrees(0.3)
ABLATION = {                                                            # one feature at a time (others = today)
    'a_hold': dict(H=math.degrees(0.1), hold=0.01, soft=GATE_DEG, mode='cos'),
    'b_hyst_cos': dict(H=40.0, hold=1e-4, soft=GATE_DEG, mode='cos'),
    'b_hyst_proj': dict(H=40.0, hold=1e-4, soft=GATE_DEG, mode='project'),
    'c_soft': dict(H=math.degrees(0.1), hold=1e-4, soft=35.0, mode='cos'),
    'abc_cos': dict(mode='cos'),
    'abc_proj': dict(),
}


def cfg(**kw):
    c = dict(DEFAULT); c.update(kw); return c


def run(t, C, rev, motor, cfgs=(None,), tail=2.0):
    """Replay one command stream; cfgs = list of drvA config dicts (see DEFAULT), run as parallel envs.
    Returns one metrics dict per cfg."""
    cfgs = [cfg(**(c or {})) for c in cfgs]; N = len(cfgs)
    sim = MasqLite(N, driver_rev=rev, **MOTORS[motor])
    col = lambda k, f=1.0: np.array([[c[k] * f] for c in cfgs])          # noqa: E731
    sim.flip_H, sim.flip_T, sim.hold_speed = col('H', math.pi / 180), col('T'), col('hold')
    sim.gate_soft = col('soft', math.pi / 180); sim.flip_mode = np.array([[c['mode']] for c in cfgs])
    t_end = t[-1] + tail; n = int(round(t_end / sim.dt)); k = 0
    zero = np.zeros(N); side = 0; side_zero = np.zeros(N); moving = 0; swings = np.zeros(N); prev_tgt = None
    lin_num = np.zeros(N); lin_den = 0.0; yaw_num = np.zeros(N); yaw_den = 0.0; cur = np.zeros(N)
    vel = []; steer = []
    for s in range(n):
        tt = s * sim.dt
        while k + 1 < len(t) and t[k + 1] <= tt:
            k += 1
        c = C[k] if tt <= t[-1] else np.zeros(3)
        sim.set_twist(c[0], c[1], c[2]); sim.step(1)
        if s % 2:                                  # driver ticks (50 Hz)
            continue
        tg = sim.drv_tgt.copy()
        if prev_tgt is not None:
            swings += np.sum(np.abs(tg - prev_tgt) > math.pi / 2, axis=1)
        prev_tgt = tg
        if math.hypot(c[0], c[1]) > 0.01 or abs(c[2]) > 0.02:
            moving += 1
            z = np.all(np.abs(sim.w_req) < 1e-6, axis=1); zero += z
            mx = c[0] - c[2] * sim.cy[0]; my = c[1] + c[2] * sim.cx[0]
            ang = np.abs(np.arctan2(my, mx)); near = np.any((np.abs(ang - math.pi / 2) < math.radians(20))
                                                            & (np.hypot(mx, my) > 0.01))
            side += near; side_zero += near * z
            vb = sim.V; cv = math.hypot(c[0], c[1])
            if cv > 1e-6:
                lin_num += (vb[:, 0] * c[0] + vb[:, 1] * c[1]) / cv; lin_den += cv
            yaw_num += vb[:, 2] * c[2]; yaw_den += c[2] * c[2]
            cur += np.mean(np.abs(sim.i_motor), axis=1)
        vel.append(sim.V.copy()); steer.append(sim.delta.copy())
    dur = t_end / 60.0; vel = np.array(vel); steer = np.array(steer)
    return [dict(zero=zero[j] / max(moving, 1), zero_side=side_zero[j] / max(side, 1), n_side=side,
                 swings_min=swings[j] / dur, fallback=int(sim.fallback_n[j]),
                 lin_eff=lin_num[j] / lin_den if lin_den else float('nan'),
                 yaw_eff=yaw_num[j] / yaw_den if yaw_den else float('nan'),
                 I_mot=cur[j] / max(moving, 1), vel=vel[:, j], steer=steer[:, j]) for j in range(N)]


def streams(with_traces=True):
    S = {}
    if with_traces:
        for tag in TRACES:
            st = trace_stream(tag)
            if st is not None:
                S['gz:' + tag] = st
    for nm in ('mppi_jitter', 'side_noise', 'turn_cross', 'creep'):
        S['syn:' + nm] = synth(nm)
    return S


def fmt(r, motor):
    s = f"{r['zero']:.2f} | {r['zero_side']:.2f} | {r['swings_min']:.1f} | {r['fallback']} | {r['lin_eff']:.2f} | {r['yaw_eff']:.2f}"
    return s + (f" | {r['I_mot']:.2f}" if motor == 'dc330' else ' | -')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=('main', 'sweep'), default='main')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    out = a.out or os.path.join(HERE, 'results', f'driver_flip_{a.mode}.md')
    hdr = '| stream | motor | config | zero | zero_side | swings/min | fallback | lin_eff | yaw_eff | I_mot A |'
    L = [f'drvA default: {DEFAULT} (flip_margin deg, flip_persist s, hold_speed m/s, steer_gate_soft deg). '
         'Flat ground, open loop, 50 Hz driver, gz steering servo model.', '', hdr, '|---|---|---|---|---|---|---|---|---|---|']
    S = streams()
    if a.mode == 'sweep':
        S = {k: v for k, v in S.items() if k in ('gz:slope2planner_p4trace', 'syn:mppi_jitter', 'syn:turn_cross',
                                                  'syn:side_noise', 'syn:creep')}
        names = ['default'] + [f'H{h}' for h in (20, 30, 60, 80)] + [f'T{x}' for x in (0.5, 2.0)] + \
                [f'soft{x}' for x in (25, 45, 60)] + [f'hold{x}' for x in (0.005, 0.02)] + ['cos']
        cf = [cfg()] + [cfg(H=h) for h in (20, 30, 60, 80)] + [cfg(T=x) for x in (0.5, 2.0)] + \
             [cfg(soft=x) for x in (25, 45, 60)] + [cfg(hold=x) for x in (0.005, 0.02)] + [cfg(mode='cos')]
    else:
        names = ['drvA'] + list(ABLATION); cf = [cfg()] + [cfg(**v) for v in ABLATION.values()]
    for nm, (t, C) in S.items():
        for motor in MOTORS:
            r = run(t, C, 'common_gate', motor)[0]
            L.append(f'| {nm} | {motor} | today | {fmt(r, motor)} |'); print(L[-1], flush=True)
            for n_, r in zip(names, run(t, C, 'drvA', motor, cf)):
                L.append(f'| {nm} | {motor} | {n_} | {fmt(r, motor)} |'); print(L[-1], flush=True)
    if a.mode == 'main':                          # phase-1 steady moves (last 1 s of each 5 s block)
        t, C = synth('phase1'); L += ['', 'phase-1 steady moves (mean V of the last 1 s of each 5 s block; final steering deg):']
        for motor in MOTORS:
            for rev in ('common_gate', 'drvA'):
                r = run(t, C, rev, motor)[0]; V, D = r['vel'], np.degrees(r['steer']); o = []
                for b, nm in ((0, 'fwd'), (2, 'side'), (4, 'spin')):
                    i1 = int((b * 5 + 5) / 0.02); i0 = i1 - 50
                    o.append(f"{nm} V {np.round(V[i0:i1].mean(0), 3).tolist()} steer {np.round(D[i1 - 1], 1).tolist()}")
                L.append(f"- {motor} {rev}: " + '; '.join(o)); print(L[-1], flush=True)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, 'w').write('\n'.join(L) + '\n')
    print('wrote', out)


if __name__ == '__main__':
    main()
