"""Tables from grip_test.py runs: python3 summarize.py run_default.out run_asphalt.out ...  (markdown to stdout)"""
import json, math, sys

reps = []
for f in sys.argv[1:]:
    for line in open(f):
        if line.startswith('REPORT '):
            reps.append(json.loads(line[7:]))
import os, yaml
PR = yaml.safe_load(open(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/grip_presets.yaml')))['presets']
for p in reps:
    p['mu'] = float(PR.get(p['surface'].split(',')[0], {}).get('mu', float('nan')))

def first(rows, cond):
    return next((r for r in rows if cond(r)), None)

print('### A drawbar pull vs slip (drive 0.3 m/s, backward force on base_link)\n')
ks = sorted({r['DP_W'] for p in reps for r in p['A_drawbar']})
print('| DP/W | ' + ' | '.join(p['surface'] for p in reps) + ' |')
print('|---|' + '---|' * len(reps))
for k in ks:
    cells = []
    for p in reps:
        r = first(p['A_drawbar'], lambda r: r['DP_W'] == k)
        cells.append('' if r is None else (f"s {r['slip']:.3f} (v {r['v']:.3f})" if r['v'] > -0.02 else f"pushed back v {r['v']:.2f}"))
    print(f'| {k:.1f} | ' + ' | '.join(cells) + ' |')

print('\n### B climb (emulated slope, drive 0.3 m/s up) and C hold (wheels braked)\n')
print('| surface | expected tan th = mu | climbs up to | first fail | hold up to | first slide (v m/s) |')
print('|---|---|---|---|---|---|')
for p in reps:
    ok = [r for r in p['B_climb'] if r['v'] > 0.02]
    fail = first(p['B_climb'], lambda r: r['v'] <= 0.02)
    hold = [r for r in p['C_hold'] if r['slide_v'] <= 0.005]
    sl = first(p['C_hold'], lambda r: r['slide_v'] > 0.005)
    mu = p.get('mu', '?')
    print(f"| {p['surface']} | {mu} (atan {math.degrees(math.atan(mu)):.1f} deg) | "
          f"{ok[-1]['deg'] if ok else '-'} deg (slip {ok[-1]['slip'] if ok else '-'}) | "
          f"{(str(fail['deg']) + ' deg (v ' + str(fail['v']) + ')') if fail else '-'} | "
          f"{hold[-1]['deg'] if hold else '-'} deg | {(str(sl['deg']) + ' deg (' + str(sl['slide_v']) + ')') if sl else '-'} |"
          if isinstance(mu, float) else f"| {p['surface']} | ? | | | | |")

print('\n### B climb detail: slip vs slope\n')
for p in reps:
    print(f"- {p['surface']}: " + ', '.join(f"{r['deg']} deg: s {r['slip']} v {r['v']}" for r in p['B_climb']))

print('\n### D lateral (0.3 m/s crab, side force on base_link)\n')
print('| steer deg | Fy/W | ' + ' | '.join(p['surface'] for p in reps) + ' |')
print('|---|---|' + '---|' * len(reps))
rows = [(r['steer_deg'], r['Fy_W']) for r in reps[0]['D_lateral']] if reps else []
for d, k in rows:
    cells = []
    for p in reps:
        r = first(p['D_lateral'], lambda r: r['steer_deg'] == d and r['Fy_W'] == k)
        cells.append('' if r is None else f"drift {r['drift_deg']:+.1f} deg, v_side {r['v_side']:+.3f}, s_long {r['slip_long']}")
    print(f'| {d} | {k} | ' + ' | '.join(cells) + ' |')
