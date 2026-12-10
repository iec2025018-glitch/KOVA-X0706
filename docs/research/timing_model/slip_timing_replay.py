#!/usr/bin/env python3
"""Slip / stuck detection latency under the timing model: offline replay of the slip agent's recorded runs
(~/swerve_metrics/masqiller_tests/slip/data/<tag>.jsonl, recorded in the ideal sim) through
terrain_proprioception.Core, with the slip agent's own analysis (analyze.py: replay + scenario_metrics + summarize).

Configs (330 rpm motor, VNH5019 current sense):
  ideal       slip agent's 'ideal' (sim truth)
  degraded    slip agent's 'degraded': encoder counts + 20 ms windows, VNH5019 CS, Teensy link 100 Hz U(2,5) ms 1 % drop
  timing      degraded + the rest of the timing model, as the detector node receives its inputs (it stamps every input
              with its receipt time):
                /joint_states   + Jetson ros2_control read() sampling U(0, 1/cycle_hz) + jitter U(0, 1 ms)
                /imu/data       frame wait U(0, 10 ms) + link U(2, 5) ms + BMI088 filter 3 ms, 1 % lost
                /odometry/filtered  + ekf_lag s (EKF twist lag measured in the sim evaluation, realistic - ideal)
              /wheel_controller/commands (Jetson side) and the ToF (sensor board) unchanged
  timing_x2   every one of those delays doubled (and the slip agent's link latency / encoder window doubled)
Usage: python3 slip_timing_replay.py [--ekf-lag 0.02] [--seeds 1,2,3] [files...]
Output: results/slip_timing.json + console lines in the slip agent's format.
"""
import argparse
import json
import os
import random
import sys

SLIP = os.path.expanduser('~/swerve_metrics/masqiller_tests/slip')
sys.path.insert(0, SLIP)
import analyze as A   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def shift_rows(rows, seed, x=1.0, ekf_lag=0.02, cycle=0.01, jitter=0.001, frame=0.01, link=(0.002, 0.005),
               filt=0.003, drop=0.01, only=None):
    rng = random.Random(seed)
    out = []
    for r in rows:
        t, k = r[0], r[1]
        if only and k in ('js', 'imu', 'ekf') and k != only:
            pass
        elif k == 'js':
            t = t + x * (rng.uniform(0, cycle) + rng.uniform(0, jitter))
        elif k == 'imu':
            if rng.random() < drop * x:
                continue
            t = t + x * (rng.uniform(0, frame) + rng.uniform(*link) + filt)
        elif k == 'ekf':
            t = t + x * ekf_lag
        out.append([t] + r[1:])
    out.sort(key=lambda r: r[0])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='*', default=[os.path.join(SLIP, 'data', 'v330.jsonl')])
    ap.add_argument('--ekf-lag', type=float, default=0.02)
    ap.add_argument('--seeds', default='1,2,3')
    a = ap.parse_args()
    rows = []
    for f in a.files:
        rows += A.load(f)
    rows.sort(key=lambda r: r[0])
    names = [d['name'] for t, k, d, sc in rows if k == 'scenario']
    m = A.MOTOR['330']
    base = dict(current_kout=m['current_kout'], current_i0=m['current_i0'], current_stall_torque=m['current_stall_torque'])
    deg = dict(base, degrade=True, enc_cpr=m['enc_cpr'])
    deg2 = dict(deg, link_latency=[0.004, 0.010], enc_window=0.040, link_drop=0.02)
    seeds = [int(s) for s in a.seeds.split(',')]
    cfgs = [('ideal', base, None, [1], None), ('degraded', deg, None, seeds, None), ('timing', deg, 1.0, seeds, None),
            ('timing_x2', deg2, 2.0, seeds, None),
            # attribution: degraded + one input path of the timing model at a time
            ('deg+js_cycle', deg, 1.0, seeds, 'js'), ('deg+imu_path', deg, 1.0, seeds, 'imu'),
            ('deg+ekf_lag', deg, 1.0, seeds, 'ekf'), ('deg+ekf_lag_x2', deg, 2.0, seeds, 'ekf')]
    out = {}
    for name, prm, x, sds, only in cfgs:
        runs = []
        for sd in sds:
            rr = rows if x is None else shift_rows(rows, sd, x=x, ekf_lag=a.ekf_lag, only=only)
            outs, _ = A.replay(rr, dict(prm, degrade_seed=sd))
            res = [A.scenario_metrics(nm, rows, outs) for nm in names]
            sm = A.summarize(res)
            runs.append(dict(seed=sd, summary=sm,
                             false_alarm_episodes=[(r['scenario'], e) for r in res if r['expect'] == 'none'
                                                   for e in r.get('episodes', []) if e[4] == 'false']))
            ss = sm['slip']
            print(f"{name:10s} seed {sd}: stuck detected {sm['detected']}/{sm['n_stuck']} max latency {sm['max_latency']} "
                  f"| {sm['latencies']} | false alarms normal {sm['false_alarms_normal']} | slip episodes {ss['n_gt']} "
                  f"detected {ss['detected']} latency median {ss['median_latency']} max {ss['max_latency']} "
                  f"false slip {len(ss['false_slip'])}", flush=True)
        out[name] = runs
    json.dump(dict(ekf_lag=a.ekf_lag, files=a.files, results=out),
              open(os.path.join(HERE, 'results', 'slip_timing.json'), 'w'), indent=1, default=str)


if __name__ == '__main__':
    main()
