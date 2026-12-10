#!/usr/bin/env python3
"""Slip / stuck detector under the timing model (offline): every recorded run replayed through Core with the
timing layer's input delays (research/timing_model/slip_timing_replay.shift_rows: /joint_states read() sampling +
jitter, IMU frame wait + link + filter + drops, EKF lag), per data file (each file is its own sim clock).

  python3 timing_check.py [--seeds 1,2,3] [--only v330L] [--json out.json] [--params '{}']

Configs: ideal (no shift), degraded (Teensy/encoder/VNH5019, no shift), timing (degraded + realistic timing),
timing_x2 (every delay doubled, 40 ms encoder window), ideal_timing (sim-truth inputs + realistic timing).
Prints per config/seed: false alarms in normal driving (and before the event), stuck max latency, stall max latency,
and the false-alarm episodes.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/research/timing_model'))
import analyze as A   # noqa: E402
from slip_timing_replay import shift_rows   # noqa: E402

SETS = [('v330', '330', ['v330.jsonl', 'v330s.jsonl']), ('v330L', '330', ['v330L.jsonl']), ('v06', '330e6', ['v06.jsonl'])]


def run(seeds, only, extra, ekf_lag, keep=('js', 'imu', 'ekf')):
    out = {}
    for tag, motor, files in SETS:
        if only and tag not in only:
            continue
        data = [(f, A.load(os.path.join(HERE, 'data', f))) for f in files]
        last = {}
        for f, rows in data:
            for t, k, d, sc in rows:
                if k == 'scenario':
                    last[d['name']] = f
        m = A.MOTOR[motor]
        base = dict(current_kout=m['current_kout'], current_i0=m['current_i0'],
                    current_stall_torque=m['current_stall_torque'], **extra)
        deg = dict(base, degrade=True, enc_cpr=m['enc_cpr'])
        deg2 = dict(deg, link_latency=[0.004, 0.010], enc_window=0.040, link_drop=0.02)
        cfgs = [('ideal', base, None, [1]), ('degraded', deg, None, seeds), ('ideal_timing', base, 1.0, seeds),
                ('timing', deg, 1.0, seeds), ('timing_x2', deg2, 2.0, seeds)]
        for cname, prm, x, sds in cfgs:
            for sd in sds:
                res = []
                for f, rows in data:
                    names = [d['name'] for t, k, d, sc in rows if k == 'scenario' and last[d['name']] == f]
                    rr = rows if x is None else shift_rows(rows, sd, x=x, ekf_lag=ekf_lag)
                    drop = {'js', 'imu', 'ekf'} - set(keep)   # stamps withheld: receipt times only (as before)
                    if drop:
                        rr = [[t, k, {kk: vv for kk, vv in d.items() if kk != 'ts'}, sc] if k in drop and k != 'ekf'
                              else [t, k, d[:3], sc] if k == 'ekf' and 'ekf' in drop else [t, k, d, sc]
                              for t, k, d, sc in rr]
                    outs, _ = A.replay(rr, dict(prm, degrade_seed=sd))
                    res += [A.scenario_metrics(nm, rows, outs) for nm in names]
                sm = A.summarize(res)
                stall = {r['scenario']: r.get('stall_latency') for r in res if r.get('stall_latency') is not None}
                fae = [(r['scenario'], e) for r in res for e in r.get('episodes', [])
                       if e[4] == 'false' and r['expect'] == 'none']
                fae_before = [(r['scenario'], e) for r in res if r['expect'] != 'none' for e in r.get('episodes', [])
                              if e[4] == 'false']
                lat = [v for v in sm['latencies'].values() if v is not None]
                print(f"{tag:6s} {cname:12s} seed {sd}: FA normal {sm['false_alarms_normal']} before-event "
                      f"{sm['false_alarms_before_event']} | stuck {sm['detected']}/{sm['n_stuck']} max lat "
                      f"{max(lat) if lat else None} | stall max lat {max(stall.values()) if stall else None} | "
                      f"slip det {sm['slip']['detected']}/{sm['slip']['n_gt']} false slip {len(sm['slip']['false_slip'])}"
                      + (f" | FA {fae}" if fae else ''), flush=True)
                out.setdefault(tag, {}).setdefault(cname, []).append(dict(
                    seed=sd, false_alarms_normal=sm['false_alarms_normal'],
                    false_alarms_before_event=sm['false_alarms_before_event'], latencies=sm['latencies'],
                    stall_latencies=stall, max_latency=max(lat) if lat else None,
                    false_alarm_episodes=fae, false_before_event=fae_before, slip=sm['slip']))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='1,2,3')
    ap.add_argument('--only', default='')
    ap.add_argument('--params', default='{}')
    ap.add_argument('--ekf-lag', type=float, default=0.02)
    ap.add_argument('--json', default='')
    ap.add_argument('--nostamp', action='store_true', help='drop every sample / header stamp (receipt times only)')
    ap.add_argument('--keep', default='js,imu,ekf', help='inputs whose sample / header stamps the replay passes')
    a = ap.parse_args()
    out = run([int(s) for s in a.seeds.split(',')], [x for x in a.only.split(',') if x], json.loads(a.params),
              a.ekf_lag, () if a.nostamp else tuple(x for x in a.keep.split(',') if x))
    if a.json:
        json.dump(out, open(a.json, 'w'), indent=1, default=str)


if __name__ == '__main__':
    main()
