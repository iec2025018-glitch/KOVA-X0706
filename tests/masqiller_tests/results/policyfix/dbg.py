import glob, importlib.util, math, os, pickle, sys
import numpy as np, yaml
run, code, cfgp, xq = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
spec = importlib.util.spec_from_file_location('rcd', os.path.join(code, 'reconfig_core.py'))
rc = importlib.util.module_from_spec(spec); spec.loader.exec_module(rc)
cfg = yaml.safe_load(open(cfgp))['reconfig_policy']['ros__parameters']
P = dict(rc.DEFAULTS); P.update({k: cfg[k] for k in rc.DEFAULTS if k in cfg})
frames = []
for f in sorted(glob.glob(os.path.join(run, 'rec_*.pkl'))):
    frames += pickle.load(open(f, 'rb'))
fr = min((f for f in frames if f['cells'] is not None), key=lambda f: abs(f['pose'][0] - xq))
js = fr['js']; w = 0.5 * (js['width_left_joint'] + js['width_right_joint'])
P['width_now'] = w
hd = fr['cmd'].get('heading', fr['pose'][2])
print('pose', [round(a, 3) for a in fr['pose']], 'heading', round(math.degrees(hd), 2), 'w', round(w, 3), 'status', fr['status']['reasons'], fr['status']['flags'])
bins, _ = rc.features({k: v.astype(float) for k, v in fr['cells'].items()}, fr['pose'], hd, P)
for b in bins:
    print(' '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in b.items()))
