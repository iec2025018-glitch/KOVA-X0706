#!/usr/bin/env python3
"""AI designs the body, version 2: every body is scored on the sensor-only climb of 60, 80 and 100 mm kerbs (../sensor_climb).
  climb_design.py <kit> <out dir> [generations] [population] [processes] [robots per kerb]
Variables: wheel radius 30-55 mm, wheelbase 240-360 mm, lift travel 90-220 mm. Score = share of climbs, minus a small cost for size and for lift travel above the
160 mm that fit under the hexagon arm. Energy is left out: the simulator's lift power counts vibration as movement. Room for the wheel in the CAD is not checked."""
import csv, json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
kit, out = map(os.path.abspath, sys.argv[1:3]); G, P, PR, NR = [int(v) for v in (sys.argv[3:7] + ['5', '10', '4', '3'][len(sys.argv[3:7]):])]; H = os.path.dirname(os.path.abspath(__file__)); lo, hi = np.array([.030, .240, 90.]), np.array([.055, .360, 220.]); KB = (60, 80, 100)
def climb(a):
    d, k, seed, n = a; tmp = f'{out}/tmp'; os.makedirs(tmp, exist_ok=True); tag = f'd{d[0]*1e4:.0f}_{d[1]*1e4:.0f}_{d[2]*10:.0f}'
    env = dict(os.environ, BODY=json.dumps(dict(r=float(d[0]), wb=float(d[1]))), LIFT_MM=str(float(d[2])), LIFT_SPEED='20', OPENBLAS_NUM_THREADS='1')
    r = subprocess.run([sys.executable, f'{H}/../sensor_climb/climb_mujoco.py', kit, tmp, str(k), str(n), str(seed), '1', '', tag], env=env, capture_output=True, text=True)
    try: return sum(int(q['really_on_top']) for q in csv.DictReader(open(f'{tmp}/{tag}_{k}x1_s{seed}.csv'))) / n
    except OSError: print(r.stderr[-300:], flush=True); return 0.
cost = lambda d: .3 * max(0, d[1] - .281) + .2 * max(0, d[0] - .04) * 10 + .004 * max(0, d[2] - 160)
mu, sd, rng, log, t0 = np.array([.040, .281, 160.]), (hi - lo) * .25, np.random.default_rng(3), [], time.time()
with ThreadPoolExecutor(PR) as ex:
    for g in range(G):
        X = np.clip(mu + sd * rng.standard_normal((P, 3)), lo, hi); X[0] = mu; R = np.array(list(ex.map(climb, [(d, k, 300 + g, NR) for d in X for k in KB]))).reshape(P, 3); J = R.mean(1) - np.array([cost(d) for d in X]); el = X[np.argsort(-J)[:4]]
        mu = .3 * mu + .7 * el.mean(0); sd = np.maximum(.3 * sd + .7 * el.std(0), (hi - lo) * .05); log += [[g, *d.round(4), *r.round(2), round(float(j), 3)] for d, r, j in zip(X, R, J)]
        print(time.strftime('%H:%M:%S'), f'gen {g+1}/{G} best {J.max():.2f} mean body: wheel {mu[0]*1000:.0f} mm, wheelbase {mu[1]*1000:.0f}, lift {mu[2]:.0f} ({time.time()-t0:.0f} s)', flush=True)
    if os.environ.get('FOUND'): mu = np.array([float(v) for v in os.environ['FOUND'].split(',')])      # generations 0 and FOUND=.035,.296,155: only the final check
    D = {'today': (.040, .281, 80.), 'today + 160 mm lift': (.040, .281, 160.), 'found': tuple(mu)}; F = list(ex.map(climb, [(d, k, 900 + s, 10) for d in D.values() for k in KB for s in range(2)]))
if G: csv.writer(open(f'{out}/climb_designs.csv', 'w', newline='')).writerows([['generation', 'wheel_radius_m', 'wheelbase_m', 'lift_mm', 'climb60', 'climb80', 'climb100', 'score']] + log)
for i, (n, d) in enumerate(D.items()): f = np.array(F[i * 6:i * 6 + 6]).reshape(3, 2).mean(1); print(f'CHECK {n}: wheel {d[0]*1000:.0f} mm, wheelbase {d[1]*1000:.0f}, lift {d[2]:.0f} | climbed of 20: ' + ', '.join(f'{k} mm {round(v*20)}' for k, v in zip(KB, f)), flush=True)
