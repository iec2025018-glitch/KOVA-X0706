"""Offline spring-load correction of finished results (11 Dec 2026 spring-load audit). Writes *_springfix.json."""
import json, math, os, sys
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm, yaml
K, REF, MU, MC, D, G = 1910.0, -0.0192053, 0.541, 1.625, 67.0, 9.81
beta = lambda h: (h * D + h * h * K) * (1 / MU + 1 / MC)
WT = 15.38 * G
TM = os.path.expanduser('~/swerve_metrics/research/terramechanics')
Z = yaml.safe_load(open(f'{TM}/soil_zones.yaml')); B = {z['name']: z for z in Z['zones']}
def soil_obj(n):
    if n in Z.get('soils', {}):
        d = dict(Z['soils'][n]); return tm.replace(tm.SOILS[d.pop('base')], name=n, **d)
    return tm.SOILS[n]
fixW = lambda w, h: None if w is None else round((w - MU * G) / (1 + beta(h)) + MU * G, 2)
ms = lambda so, W, dp: (lambda s: None if s != s else round(s, 4))(tm.free_rolling_slip(W, so, tm.Wheel(), dp))
out = {}
for tag, h in (('A', .002), ('B', .002), ('C', .001)):
    r = json.load(open(f'{TM}/results/results_{tag}.json')); o = {'h_ms': h * 1e3, 'beta': round(beta(h), 4)}
    for bed, d in r['tests'].get('rest', {}).items():
        o.setdefault('rest', {})[bed] = dict(W_raw=d['W'], W_fixed=[fixW(w, h) for w in d['W']],
                                            sum_raw=round(sum(d['W']), 1), sum_fixed=round(sum(fixW(w, h) for w in d['W']), 1))
    for bed, rows in r['tests'].get('dp', {}).items():
        if bed == 'rigid': continue
        so = soil_obj(B[bed]['soil'])
        for x in rows:
            Wb = (x['W_sum'] or WT) / 4
            o.setdefault('dp', {}).setdefault(bed, []).append(dict(
                k=x['k'], slip_sim=x['slip'], s_model_reported=x.get('s_model'),
                s_model_coupling=ms(so, Wb, x['k'] * WT / 4), s_model_trueW=ms(so, WT / 4, x['k'] * WT / 4)))
    out[tag] = o
json.dump(out, open(f'{TM}/results/springload_fix.json', 'w'), indent=1)
LB = os.path.expanduser('~/swerve_metrics/research/load_balancing/sim')
t = json.load(open(f'{LB}/tilt_results.json')); b1 = beta(0.001)
wheel = lambda s: [round(K * (v * 1e-3 - REF) / (1 + b1) + MU * G, 1) if v < 9.45 else None for v in s]
for c in t.values():
    for sn in [c.get('start')] + c.get('steps', []) + c.get('ramp', []) + [c['result'].get('at')]:
        if sn and 'susp_mm' in sn:
            sn['load_wheel_N'] = wheel(sn['susp_mm'])
json.dump(t, open(f'{LB}/tilt_results_springfix.json', 'w'), indent=1)
for n, c in t.items():
    a = c['result'].get('at')
    print(n, c['result'].get('outcome'), c['result'].get('tip_deg'), 'start', c['start']['load_wheel_N'], round(sum(c['start']['load_wheel_N']), 1),
          '| at tip:', a and a['load_wheel_N'])
print(json.dumps({k: v.get('rest', {}).get('rigid') for k, v in out.items()}))
for tag in 'AC':
    for bed, rows in out[tag].get('dp', {}).items():
        print(tag, bed, [(x['k'], x['slip_sim'], x['s_model_reported'], x['s_model_coupling'], x['s_model_trueW']) for x in rows])
