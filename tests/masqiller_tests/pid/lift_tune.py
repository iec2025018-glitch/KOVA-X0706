#!/usr/bin/env python3
"""Offline tuning of the DC lift position loop (25GA-370 + encoder on T8x2), 31 Dec 2026. Same spirit as tune.py:
gains picked for margins over an uncertainty set, then checked in the time domain on the sim code itself
(swerve_sim_env/scripts/roboterrain/lift_dc.py). ASSUMED motor numbers, UNTESTED ON HARDWARE: PROVISIONAL.
usage: lift_tune.py   -> results/lift_dc.json"""
import itertools
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import lift_dc as L  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
W = np.logspace(0, 3.7, 3000)          # rad/s
T_LOOP, DELAY = 0.001, 0.0025          # s: 1 kHz loop; delay = sample/hold + computation + PWM + margin
SCALES = [(r, k, j, v) for r, k, j, v in itertools.product((0.7, 1.0, 1.3), (0.7, 1.0, 1.3), (0.7, 1.0, 2.0),
                                                          (9.9, 11.1, 12.6))]


def margins(kp, ki, kd, r_s, k_s, j_s, v):
    """Linear loop, frictionless (the screw friction only adds damping): duty -> position in mm."""
    d = L.DcLift(0.0, r_s, k_s, j_s)
    eta = d.m['eta_gb']
    tau = d.j * d.r / (d.k ** 2 * eta)
    s = 1j * W
    G = (v / d.k) / (s * (tau * s + 1)) * L.LEAD * 1000 / (2 * math.pi)     # mm per unit duty
    C = kp + ki / s + kd * s / (1 + s * L.D_TAU)
    Lo = C * G * np.exp(-s * DELAY)
    mag, ph = np.abs(Lo), np.degrees(np.unwrap(np.angle(Lo)))
    ph -= 360 * round((ph[0] + 180) / 360)
    i = int(np.argmax(mag < 1))
    pm = 180 + ph[i] if i else -180.0
    cross = np.where(np.diff(np.sign(ph + 180)) != 0)[0]
    gms = [-20 * math.log10(mag[c]) for c in cross if W[c] > W[i] * 0.5]
    return pm, min(gms) if gms else 99.0, W[i]


def worst(kp, ki, kd):
    m = [margins(kp, ki, kd, *s) for s in SCALES]
    return min(x[0] for x in m), min(x[1] for x in m), max(x[2] for x in m)


def move(gains, load_n, r_s=1.0, k_s=1.0, j_s=1.0, v=11.1, path=((12.0, 0.080), (10.0, 0.020), (3.0, 0.021)),
         speed=L.SPEED):
    """Full time simulation (quantised encoder, screw friction, saturation). Returns errors in mm."""
    d = L.DcLift(0.0, r_s, k_s, j_s)
    p = L.LiftPID(0, speed=speed, gains=gains)
    peak_i = track = over = 0.0
    finals = []
    for dur, tgt in path:
        x0 = d.position()
        sign = 1 if tgt > x0 else -1
        for n in range(int(dur / T_LOOP)):
            d.step(T_LOOP, p.step(T_LOOP, tgt, d.counts()), v, load_n)
            x = d.position()
            peak_i = max(peak_i, abs(d.i))
            track = max(track, abs(p.ref - x * 1000))
            over = max(over, sign * (x - tgt) * 1000)
        finals.append(abs(d.position() - tgt) * 1000)
    return dict(track_mm=round(track, 3), overshoot_mm=round(over, 3), final_mm=round(max(finals), 3),
                peak_a=round(peak_i, 2))


def main():
    PM_MIN, GM_MIN = 45.0, 6.0
    cand = []
    for kp, ki, kd in itertools.product((0.3, 0.5, 1, 1.5, 2, 3, 4, 6), (0, 0.5, 1, 2, 4, 8), (0.0, 0.02, 0.05, 0.08, 0.12, 0.16, 0.24)):
        pm, gm, wc = worst(kp, ki, kd)
        if pm >= PM_MIN and gm >= GM_MIN:
            cand.append((kp, ki, kd, pm, gm, wc))
    d = L.DcLift()
    kv = round(1.0 / (L.LEAD * 1000 / (2 * math.pi) * 11.1 / d.k), 3)     # duty per mm/s at 11.1 V
    scored = []
    for kp, ki, kd, pm, gm, wc in cand:
        g = dict(kp=kp, ki=ki, kd=kd, kv=kv)
        runs = [move(g, f) for f in (0.0, 40.0, 80.0)]
        score = max(r['track_mm'] for r in runs) + 3 * max(r['overshoot_mm'] for r in runs) \
            + 5 * max(r['final_mm'] for r in runs) \
            + 2 * max(0.0, max(r['peak_a'] for r in runs) - L.MOTOR['i_stall'])   # no current spikes past stall
        scored.append((score, kp, ki, kd, pm, gm, wc))
    scored.sort()
    used = {k: L.GAINS[k] for k in ('kp', 'ki', 'kd', 'kv')}
    pm, gm, wc = worst(used['kp'], used['ki'], used['kd'])
    corners = [move(used, f, r, k, j, v) for f in (0.0, 40.0, 80.0) for r, k, j, v in SCALES]
    slow = [move(used, f, r, k, j, v, path=((22.0, 0.080), (18.0, 0.020), (3.0, 0.021)), speed=0.004)
            for f in (0.0, 40.0, 80.0) for r, k, j, v in SCALES]
    out = dict(status='PROVISIONAL: assumed 25GA-370 numbers, untested on hardware', motor=L.MOTOR, kv_computed=kv,
               n_gain_sets_meeting_margins=len(cand),
               best_five=[dict(kp=c[1], ki=c[2], kd=c[3], pm_deg=round(c[4], 1), gm_db=round(c[5], 1),
                               score=round(c[0], 3)) for c in scored[:5]],
               used_gains=used, used_worst_pm_deg=round(float(pm), 1), used_worst_gm_db=round(float(gm), 1),
               used_max_crossover_rad_s=round(float(wc), 1),
               nominal={str(f): move(used, f) for f in (0, 40, 80)},
               worst_over_corners={k: max(c[k] for c in corners) for k in corners[0]},
               n_corners=len(corners),
               worst_over_corners_at_4mm_s={k: max(c[k] for c in slow) for k in slow[0]})
    json.dump(out, open(f'{HERE}/results/lift_dc.json', 'w'), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
