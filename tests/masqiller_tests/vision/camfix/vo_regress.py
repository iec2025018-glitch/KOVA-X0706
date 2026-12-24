"""old vs new VisualOdomCore on the loc-arena recordings (textured, VO known good) via loc/replay.py run_vo"""
import sys, json, pathlib, importlib.util
from importlib.machinery import SourceFileLoader
L = pathlib.Path.home() / 'swerve_metrics/masqiller_tests/loc'
sys.path.insert(0, str(L))
import replay, analyze
def load(path, name):
    spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, str(path)))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m
old = load(pathlib.Path.home() / 'swerve_metrics/masqiller_tests/results/visual_odometry.py.pre_camfix', 'vo_old')
new = load(pathlib.Path.home() / 'ros2_ws/src/masqiller_localization/scripts/visual_odometry.py', 'vo_new')
for tag in sys.argv[1:]:
    gt = analyze.load(str(L / 'data' / f'{tag}.jsonl'))[0]
    for name, mod in (('old', old), ('new', new)):
        replay.VisualOdomCore = mod.VisualOdomCore
        r = replay.run_vo(tag, gt, {})
        print(tag, name, json.dumps({k: r[k] for k in ('published', 'frames', 'rejected', 'cpu_ms')}), json.dumps(r.get('drift'))[:400], flush=True)
