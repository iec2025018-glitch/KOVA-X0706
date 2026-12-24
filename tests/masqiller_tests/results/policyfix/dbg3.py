import glob, importlib.util, math, os, pickle, sys
import numpy as np, yaml
run, code, cfgp = sys.argv[1:4]; xs = [float(a) for a in sys.argv[4].split(',')]
spec = importlib.util.spec_from_file_location('rcd', os.path.join(code, 'reconfig_core.py'))
rc = importlib.util.module_from_spec(spec); spec.loader.exec_module(rc)
cfg = yaml.safe_load(open(cfgp))['reconfig_policy']['ros__parameters']
pol = rc.Policy({k: cfg[k] for k in rc.DEFAULTS if k in cfg}); P = pol.P
frames = []
for f in sorted(glob.glob(os.path.join(run, 'rec_*.pkl'))):
    frames += pickle.load(open(f, 'rb'))
LIFTS = ('front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint')
for xq in xs:
    fr = min((f for f in frames if f['cells'] is not None), key=lambda f: abs(f['pose'][0] - xq))
    js = fr['js']; w = 0.5 * (js['width_left_joint'] + js['width_right_joint']); PP = dict(P); PP['width_now'] = w
    hd = fr['cmd'].get('heading', fr['pose'][2])
    bins, _ = rc.features({k: v.astype(float) for k, v in fr['cells'].items()}, fr['pose'], hd, PP)
    hx = P['half_wheelbase']
    st = dict(pitch_deg=math.degrees(fr['rp'][1]), roll_deg=math.degrees(fr['rp'][0]),
              lift_pitch_deg=math.degrees(math.atan((js[LIFTS[0]] + js[LIFTS[1]] - js[LIFTS[2]] - js[LIFTS[3]]) / 2 / (2 * hx))))
    pol.P['travel_body'] = math.atan2(math.sin(hd - fr['pose'][2]), math.cos(hd - fr['pose'][2]))
    b2 = pol.anchor_grade(bins, st)
    print('tb', round(math.degrees(pol.P['travel_body']), 1), 'roll', round(st['roll_deg'], 1))
    print(f"x {fr['pose'][0]:.2f} pitch {st['pitch_deg']:+.2f} liftpitch {st['lift_pitch_deg']:+.2f} bias {pol.grade_bias}")
    print('  raw ', ' '.join(f"{b.get('grade_deg', float('nan')):4.1f}" for b in bins))
    print('  corr', ' '.join(f"{b.get('grade_deg', float('nan')):4.1f}" for b in b2))
