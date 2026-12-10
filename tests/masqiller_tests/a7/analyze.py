"""Merge cog_analytic.json and sim_*.json into a7_results.json + markdown tables (printed)."""
import glob, json, math, os
D = os.path.dirname(os.path.abspath(__file__))
ana = json.load(open(f'{D}/cog_analytic.json'))
rows = {(round(r['width_offset'], 3), round(r['ride_height'], 3)): r for r in ana['rows']}
WN = {-0.12: 'narrow', 0.0: 'mid', 0.108: 'wide'}

sims = []
for f in sorted(glob.glob(f'{D}/sim_*.json')):
    tag = os.path.basename(f)[4:-5]
    if tag.startswith('shake'): continue
    d = json.load(open(f))
    rigid = 'rigid' in tag
    for r in d['runs']:
        mv = next((x[1] for x in r['rec'] if x[5] - r['rec'][0][5] > 15.0 and x[1] > 20), None)   # run-away: moved > 15 mm
        sims.append(dict(tag=tag, rigid=rigid, case=r['case'], w=round(r['width'], 3), h=round(r['h'], 3),
                         tip=r['tip_deg'], reason=r['reason'] if r['tip_deg'] is not None else f"no lift-off; slid/rolled away from {mv:.1f} deg",
                         moved_deg=mv, slide_mm=r['slide_mm_at_tip'],
                         body=r['body_at_tip_deg'], static=r['static']))

out = []
for s in sims:
    a = rows[(s['w'], s['h'])]
    an = a['analytic']
    if s['case'] == 'roll_right':
        tb = a['textbook']['roll_right']
        lip = s['w'] > -0.1
        model = an['roll_right']['rigid_edge' if s['rigid'] else ('sprung_edge_lip3mm' if lip else 'sprung_edge')]
        rigid_model = an['roll_right']['rigid_edge']
    elif s['case'] in ('pitch_fwd', 'pitch_back'):
        tb = a['textbook'][s['case']]
        model = an[s['case']]['rigid_edge_steer90' if s['rigid'] else 'sprung_edge_steer90']
        rigid_model = an[s['case']]['rigid_edge_steer90']
    else:  # pitch_fwd_steer0: wheels rolling direction downhill, held by the 1.5 N m wheel servo
        tb = a['textbook']['pitch_fwd']
        model = an['pitch_fwd']['sprung_edge']
        rigid_model = an['pitch_fwd']['rigid_edge']
    tip = s['tip']
    if tip is None and s['moved_deg'] is not None:
        tip = s['moved_deg']            # instability shows as slip/roll-away instead of lift-off: use its onset
        s['reason'] += ' (limit = run-away onset)'
    e = dict(s, sim=tip, textbook=round(tb, 2), model=round(model, 2), rigid_model=round(rigid_model, 2),
             d_textbook=None if tip is None else round(tip - tb, 2), d_model=None if tip is None else round(tip - model, 2))
    e['pass_textbook'] = tip is not None and abs(tip - tb) <= 2.0
    e['pass_model'] = tip is not None and abs(tip - model) <= 2.0
    out.append(e)

json.dump(dict(cog=ana, sim=out), open(f'{D}/a7_results.json', 'w'), indent=1)

print('| width offset | track | ride h | CoG x | CoG y | CoG z (above ground) | wheelbase | support polygon (x, ±y) |')
print('|---|---|---|---|---|---|---|---|')
for (w, h), r in sorted(rows.items()):
    print(f"| {w:+.3f} | {r['track_m']:.3f} | {h:.2f} | {1e3*r['cog_x']:+.1f} mm | {1e3*r['cog_y']:+.1f} mm | {1e3*r['cog_z_above_ground']:.1f} mm "
          f"| {r['wheelbase_m']:.3f} | ±{r['contact_polygon']['front_left'][0]:.4f}, ±{r['contact_polygon']['front_left'][1]:.3f} |")
print()
print('| config | case | sim | textbook atan(d/h) | Δ | pass ±2° | sim-geometry model | Δ | pass ±2° | note |')
print('|---|---|---|---|---|---|---|---|---|---|')
for e in sorted(out, key=lambda e: (e['rigid'], e['case'], e['w'], e['h'])):
    t = '—' if e['sim'] is None else f"{e['sim']:.1f}°"
    print(f"| {WN[e['w']]} w{e['w']:+.3f} h{e['h']:.2f}{' RIGID' if e['rigid'] else ''} | {e['case']} | {t} | {e['textbook']:.1f}° | "
          f"{'' if e['d_textbook'] is None else f'{e['d_textbook']:+.1f}'} | {'PASS' if e['pass_textbook'] else 'FAIL'} | {e['model']:.1f}° | "
          f"{'' if e['d_model'] is None else f'{e['d_model']:+.1f}'} | {'PASS' if e['pass_model'] else 'FAIL'} | {e['reason']}, slid {e['slide_mm']} mm, body {e['body']}° |")

# ---- longitudinal hold limit with wheels rolling downhill (steer 0): wheel servo torque cap 1.5 N m each, mu 1
def brake_limit(hz, xcg=0.0009, a=0.1403, m=ana['mass'], tau=1.5, r=0.040, mu=1.0):
    W = m * 9.81
    for i in range(0, 9000):
        th = math.radians(i / 100)
        nf = W * (math.cos(th) * (a + xcg) + math.sin(th) * hz) / (2 * a) / 2      # per downhill (front) wheel
        nr = W * math.cos(th) / 2 - nf
        cap = 2 * min(tau, mu * max(nf, 0) * r) + 2 * min(tau, mu * max(nr, 0) * r)
        if cap < W * r * math.sin(th): return i / 100
    return None
print()
for (w, h), r in sorted(rows.items()):
    if w == 0.0:
        print(f"brake-limited hold (steer 0, pitch fwd) h={h}: {brake_limit(r['cog_z_above_ground'])} deg")
