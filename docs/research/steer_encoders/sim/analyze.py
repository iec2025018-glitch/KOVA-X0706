#!/usr/bin/env python3
"""Steering-encoder study: metrics per run and scenario from data/<tag>.jsonl + data/<tag>_gt.jsonl.

  python3 analyze.py A_ideal B_open C_closed [--ref A_ideal] [--json results/summary.json]

Per scenario (window: 'drive' mark .. 'end' mark):
  belief err   |true axis angle - angle the board reports| (stepper state, 10 Hz), mean / max / final, deg
               (true axis angle = the stepper plant output; without the stepper model the gz joint angle)
  point err    |true axis angle - driver target| at the end of the scenario (modules at rest), deg
  lost steps   full steps lost by the motors in this scenario (sum of |delta| over the 4 modules), and
               the board's loss events / re-sync (closed loop)
  odom err     wheel odometry vs ground truth, both in the start frame: final and max position error (m), final yaw
  path err     ground-truth path vs the reference run's path (same command script, ideal steering):
               mean / max distance to the reference polyline (m), final position difference (m)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = ['front_left', 'front_right', 'rear_left', 'rear_right']


def load(tag):
    rows = [json.loads(l) for l in open(os.path.join(HERE, 'data', f'{tag}.jsonl')) if l.strip()]
    # rows logged before the first /clock message carry t = 0 (C_closed3: 4 stp rows): they have no valid time, and
    # their t = 0 made t_first 0 below, which excluded the whole boot file and put the homing at t = 0 (12 Dec fix)
    if any(r[0] > 0 for r in rows):
        rows = [r for r in rows if r[0] > 0]
    boot = os.path.join(HERE, 'data', f'{tag}_stp_boot.jsonl')   # power-up homing, before enc_test.py started
    if os.path.exists(boot):
        t_first = min((r[0] for r in rows if r[1] == 'stp'), default=float('inf'))
        rows = [r for r in (json.loads(l) for l in open(boot) if l.strip()) if 0 < r[0] < t_first] + rows
    gt = []
    for l in open(os.path.join(HERE, 'data', f'{tag}_gt.jsonl')):
        if l.strip():
            r = json.loads(l)
            p = r[2].get('masqiller')
            if p:
                gt.append((r[0], p[0], p[1], 2 * math.atan2(p[5], p[6])))
    return rows, np.array(gt)


def windows(rows):
    w = {}
    for t, k, d, sc in rows:
        if k == 'mark' and d.get('ev') == 'drive':
            w.setdefault(sc, [t, None])
        if k == 'mark' and d.get('ev') == 'end' and sc in w:
            w[sc][1] = t
    return w


def frame(xyyaw, x0, y0, yaw0):
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    dx, dy = xyyaw[:, 0] - x0, xyyaw[:, 1] - y0
    yaw = (xyyaw[:, 2] - yaw0 + np.pi) % (2 * np.pi) - np.pi
    return np.stack([c * dx - s * dy, s * dx + c * dy, yaw], axis=1)


def poly_dist(pts, ref):
    """distance of each point to the polyline ref (N x 2)."""
    a, b = ref[:-1], ref[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-12)
    out = []
    for p in pts:
        t = np.clip(((p - a) * ab).sum(1) / L2, 0, 1)
        q = a + ab * t[:, None]
        out.append(np.sqrt(((q - p) ** 2).sum(1)).min())
    return np.array(out)


def scen_paths(rows, gt, w):
    paths = {}
    for sc, (t0, t1) in w.items():
        g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
        if len(g) < 2:
            continue
        paths[sc] = (g[:, 0] - t0, frame(g[:, 1:4], *g[0, 1:4]))
    return paths


def metrics(tag, ref_paths=None):
    rows, gt = load(tag)
    w = windows(rows)
    paths = scen_paths(rows, gt, w)
    res = {}
    for sc, (t0, t1) in w.items():
        if t1 is None:
            continue
        R = [r for r in rows if r[3] == sc]
        st = [r for r in R if r[1] == 'stp' and t0 <= r[0] <= t1 and 'steer' in r[2]]
        st_before = [r for r in rows if r[1] == 'stp' and r[0] < t0 and 'steer' in r[2]]
        m = dict()
        if st:
            tr = np.array([r[2]['steer']['plant'] for r in st])
            rp = np.array([r[2]['steer']['report'] for r in st])
            e = np.degrees(np.abs(tr - rp))
            m['belief_err_mean_deg'] = float(e.mean())
            m['belief_err_rms_deg'] = float(np.sqrt((e ** 2).mean()))
            m['belief_err_max_deg'] = float(e.max())
            m['belief_err_final_deg'] = float(e[-1].max())
            tg = st[-1][2]['steer']['target']
            m['point_err_final_deg'] = float(max(abs(math.degrees(a - b)) for a, b in zip(st[-1][2]['steer']['plant'], tg)
                                                 if b is not None))
            l1 = np.array(st[-1][2]['steer']['lost_full_steps'])
            l0 = np.array(st_before[-1][2]['steer']['lost_full_steps']) if st_before else np.zeros(4)
            m['lost_full_steps'] = float(np.abs(l1 - l0).sum())
            m['lost_full_steps_net_per_module'] = [float(v) for v in (l1 - l0)]
            s1 = np.array(st[-1][2]['steer']['slips'])
            s0 = np.array(st_before[-1][2]['steer']['slips']) if st_before else np.zeros(4)
            m['slip_events'] = int((s1 - s0).sum())
            e1 = np.array(st[-1][2]['steer']['loss_events'])
            e0 = np.array(st_before[-1][2]['steer']['loss_events']) if st_before else np.zeros(4)
            m['loss_events_detected'] = int((e1 - e0).sum())
            m['peak_load_nm'] = float(np.abs(np.array([r[2]['steer']['load'] for r in st])).max())
            m['min_margin'] = float(min(min(a / max(b, 1e-9) for a, b in zip(r[2]['steer']['tau_av'], r[2]['steer']['tau_req']))
                                        for r in st))
        else:
            # no stepper model: gz joint angle vs the driver command at the end
            js = [r for r in R if r[1] == 'js' and t0 <= r[0] <= t1]
            sc_cmd = [r for r in R if r[1] == 'scmd' and t0 <= r[0] <= t1]
            effs = [abs(r[2][f'{c}_steer_joint'][2] or 0.0) for r in js for c in MOD if f'{c}_steer_joint' in r[2]]
            m['peak_load_nm'] = float(max(effs)) if effs else None
            m['p99_load_nm'] = float(np.percentile(effs, 99)) if effs else None
            m['p90_load_nm'] = float(np.percentile(effs, 90)) if effs else None
            if js and sc_cmd:
                m['point_err_final_deg'] = float(max(abs(math.degrees(js[-1][2][f'{c}_steer_joint'][0] - sc_cmd[-1][2][i]))
                                                     for i, c in enumerate(MOD)))
            m['belief_err_max_deg'] = 0.0
            m['lost_full_steps'] = 0.0
        # odometry vs ground truth
        od = np.array([[r[0]] + r[2] for r in R if r[1] == 'odom' and t0 <= r[0] <= t1])
        if sc in paths and len(od) > 2:
            tg, P = paths[sc]
            O = frame(od[:, 1:4], *od[0, 1:4])
            ot = od[:, 0] - t0
            gx = np.interp(ot, tg, P[:, 0]); gy = np.interp(ot, tg, P[:, 1])
            gyaw = np.interp(ot, tg, np.unwrap(P[:, 2]))
            pe = np.hypot(O[:, 0] - gx, O[:, 1] - gy)
            m['odom_err_final_m'] = float(pe[-1])
            m['odom_err_max_m'] = float(pe.max())
            m['odom_yaw_err_final_deg'] = float(abs(math.degrees((np.unwrap(O[:, 2])[-1] - gyaw[-1] + np.pi) % (2 * np.pi) - np.pi)))
            m['distance_m'] = float(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])).sum())
        if ref_paths and sc in ref_paths and sc in paths:
            _, P = paths[sc]
            _, Q = ref_paths[sc]
            d = poly_dist(P[::5, :2], Q[:, :2])
            m['path_err_mean_m'] = float(d.mean())
            m['path_err_max_m'] = float(d.max())
            m['path_final_diff_m'] = float(np.hypot(*(P[-1, :2] - Q[-1, :2])))
            m['path_final_yaw_diff_deg'] = float(abs(math.degrees((P[-1, 2] - Q[-1, 2] + np.pi) % (2 * np.pi) - np.pi)))
        res[sc] = m
    # homing at start-up (closed loop): time from the first state to HOMED on all axes, error at that moment
    st = [r for r in rows if r[1] == 'stp' and 'steer' in r[2]]
    if st:
        t_first = st[0][0]
        homed = [r for r in st if all(f & 1 for f in r[2]['steer']['flags'])]
        if homed:
            h = homed[0][2]['steer']
            res['_homing'] = dict(t_homed_s=round(homed[0][0] - t_first, 3),
                                  err_at_homing_deg=[round(math.degrees(a - b), 3) for a, b in zip(h['plant'], h['report'])],
                                  initial_true_deg=[round(math.degrees(v), 2) for v in st[0][2]['steer']['plant']])
            # belief error (plant - report) during the power-up homing only: the rows of <tag>_stp_boot.jsonl
            # (before enc_test.py started). Later pre-test rows include spawn settling (A_ideal: 5.4 deg with zero
            # steering commands), so without a boot file these stay None. Peak during the swing, time after which it
            # stays < 1 deg (end of the swing) and the steady error after that (C_closed3: ~0.4 deg residual, so a
            # 0.35 deg threshold is never 'settled').
            boot = os.path.join(HERE, 'data', f'{tag}_stp_boot.jsonl')
            t_main = min((r[0] for r in rows if r[1] == 'stp' and r[3] != 'boot'), default=None) \
                if os.path.exists(boot) else None
            e = [(r[0] - t_first, max(abs(math.degrees(a - b)) for a, b in zip(r[2]['steer']['plant'], r[2]['steer']['report'])))
                 for r in st if t_main is not None and r[0] < t_main]
            late = [t for t, x in e if x >= 1.0]
            ts = (late[-1] if late else 0.0) if e else None
            res['_homing']['err_peak_deg'] = round(max(x for _, x in e), 3) if e else None
            res['_homing']['t_settle_1deg_s'] = round(ts, 3) if e else None
            res['_homing']['err_steady_deg'] = round(max((x for t, x in e if t > ts), default=0.0), 3) if e else None
    return res, paths


def main():
    """analyze.py [run ...] [--ref A_ideal,A_kerb] [--json out.json]: the reference may be several runs; a later one
    replaces the earlier one's scenarios (A_kerb is the clean re-run of A_ideal's kerb scenario)."""
    argv = sys.argv[1:]
    ref = 'A_ideal,A_kerb'
    out = None
    if '--ref' in argv:
        k = argv.index('--ref'); ref = argv[k + 1]; del argv[k:k + 2]
    if '--json' in argv:
        k = argv.index('--json'); out = argv[k + 1]; del argv[k:k + 2]
    ref_res, ref_paths = {}, {}
    for r in ref.split(','):
        if os.path.exists(os.path.join(HERE, 'data', f'{r}.jsonl')):
            rr, rp = metrics(r)
            ref_res.update({k: v for k, v in rr.items() if not k.startswith('_')})
            ref_paths.update(rp)
    allr = {'A_ideal': ref_res}
    for tag in argv:
        allr[tag] = metrics(tag, ref_paths)[0]
    print(json.dumps(allr, indent=1))
    if out:
        json.dump(allr, open(out, 'w'), indent=1)


if __name__ == '__main__':
    main()
