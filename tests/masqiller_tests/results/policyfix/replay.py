#!/usr/bin/env python3
"""Offline replay of recorded policy inputs (pf_rec.py) through a reconfig_core version.
replay.py RUN_DIR CODE_DIR CFG [out.csv] : per frame -> x, recorded vs replayed width/height/speed/reasons/flags."""
import csv, glob, importlib.util, math, os, pickle, sys
import yaml
run, code, cfgp = sys.argv[1:4]
out = sys.argv[4] if len(sys.argv) > 4 else None
spec = importlib.util.spec_from_file_location('rc_replay', os.path.join(code, 'reconfig_core.py'))
rc = importlib.util.module_from_spec(spec); spec.loader.exec_module(rc)
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts'))
import tip_model  # noqa: E402
cfg = yaml.safe_load(open(cfgp))['reconfig_policy']['ros__parameters']
P = {k: cfg[k] for k in rc.DEFAULTS if k in cfg}
pol = rc.Policy(P)
urdf = open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'urdf.xml')).read()
widths = [-0.12, -0.09, -0.06, -0.03, 0.0, 0.027, 0.054, 0.081, 0.108]; lifts = [0.0, 0.02, 0.04, 0.06, 0.08]
MOTOR = os.environ.get('MOTOR', 'jgb37_520_12v_330rpm')
if hasattr(rc, 'climb_curve_from_motor') and cfg.get('climb_max_deg', -1) <= 0:
    mcfg = yaml.safe_load(open(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml')))
    pol.P['climb_curve'] = rc.climb_curve_from_motor(mcfg, MOTOR, 14.96, pol.P['climb_torque_margin'], pol.P['climb_v_batt'],
                                                     v_max=max(0.3, pol.P['v_nominal'] + 0.02))
    pol.P['climb_max_deg'] = rc.climb_limit_from_motor(mcfg, MOTOR, 14.96, pol.P['v_climb'], pol.P['climb_torque_margin'])[0]
pol.tip = rc.TipTable(tip_model.TipModel(urdf).table(widths, lifts), widths, lifts)
frames = []
for f in sorted(glob.glob(os.path.join(run, 'rec_*.pkl'))):
    frames += pickle.load(open(f, 'rb'))
LIFTS = ('front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint')
target = None
rows = []
for fr in frames:
    s = fr['status']
    if 'climb_curve' not in pol.P:
        pol.P['climb_max_deg'] = s.get('climb_max_deg', pol.P['climb_max_deg']) if cfg.get('climb_max_deg', -1) <= 0 else cfg['climb_max_deg']
    if 'climb_deg_v' in s:   # new node: speed curve stored in status
        pass
    js = fr['js']
    wl = js.get('width_left_joint'); wr = js.get('width_right_joint', wl)
    if wl is None:
        continue
    w_m = 0.5 * (wl + wr); h_m = min(js[k] for k in LIFTS if k in js)
    pose = fr['pose']; cmd = fr['cmd'] or {}
    heading = cmd.get('heading') if cmd.get('heading') is not None else pose[2]
    pol.P['travel_body'] = math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))
    bins = None
    if fr['cells'] is not None and 'no_map' not in s.get('flags', []):
        PP = dict(pol.P); PP['width_now'] = w_m
        c = {k: v.astype(float) for k, v in fr['cells'].items()}
        bins, _ = rc.features(c, pose, heading, PP)
    rp = fr['rp']
    st = dict(w=w_m, h=h_m, v=0.0, margin=fr['margin'], worst_edge=None,
              roll_deg=math.degrees(rp[0]) if rp else None, pitch_deg=math.degrees(rp[1]) if rp else None, mu=None,
              slip_count=0, stuck=False, cmd=cmd, w_hint=None, pose=pose, heading=heading, t=s['t'])
    hx = pol.P['half_wheelbase']; hy = pol.P['half_track_home'] + w_m
    st['lift_pitch_deg'] = math.degrees(math.atan((js[LIFTS[0]] + js[LIFTS[1]] - js[LIFTS[2]] - js[LIFTS[3]]) / 2 / (2 * hx)))
    st['lift_spread'] = max(js[k] for k in LIFTS) - min(js[k] for k in LIFTS)
    st['lift_roll_deg'] = math.degrees(math.atan((js[LIFTS[0]] + js[LIFTS[2]] - js[LIFTS[1]] - js[LIFTS[3]]) / 2 / (2 * hy)))
    if target is not None:
        st['w_target'], st['h_target'] = target
    o = pol.decide(bins, st)
    w, h = o['width'], o['height']
    if target is not None:
        if abs(w - target[0]) < pol.P['hysteresis_w']:
            w = target[0]
        if abs(h - target[1]) < pol.P['hysteresis_h']:
            h = target[1]
    target = (w, h)
    feat = {}
    if bins:
        near = [b for b in bins if 0 <= b['u'] < 1.0 and 'grade_deg' in b and math.isfinite(b['grade_deg'])]
        feat['grade_near'] = round(max([b['grade_deg'] for b in near], key=abs), 2) if near else None
    rows.append(dict(t=s['t'], x=round(pose[0], 3), y=round(pose[1], 3), yaw=round(math.degrees(pose[2]), 1),
                     hd=round(math.degrees(heading), 1), w_meas=round(1000 * (0.476 + 2 * w_m)), h_meas=round(1000 * h_m),
                     rec_w=round(1000 * (0.476 + 2 * s['width'])), rec_h=round(1000 * s['height']), rec_v=s['speed_limit'],
                     rec_reasons='|'.join(s['reasons']), rec_flags='|'.join(s['flags']),
                     w=round(1000 * (0.476 + 2 * w)), h=round(1000 * h), v=o['speed_limit'], reasons='|'.join(o['reasons']),
                     flags='|'.join(o['flags']), caps='|'.join(o['caps']), bt=fr.get('bt'), grade_near=feat.get('grade_near'),
                     rec_grade=(s.get('features', {}).get('near') or {}).get('grade'), gbias=getattr(pol, 'grade_bias', None)))
if out:
    with open(out, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys())); wr.writeheader(); wr.writerows(rows)
# summary: agreement and jitter
agree = sum(1 for r in rows if r['w'] == r['rec_w'] and r['h'] == r['rec_h']) / max(1, len(rows))
print(f'{len(rows)} frames, target agreement with the recorded status {100 * agree:.0f}%')
