# ---- policyfix (24 Dec): wall halo, map noise, requirement memory, motor climb curve, IMU grade, ground roll
def run_t(fz, st=None, P=None, cl=None, pol=None, t=None, pose=(0.0, 0.0, 0.0)):
    pol = pol or rc.Policy(P or {})
    c = cells(fz) if cl is None else cl
    bins, _ = rc.features(c, pose, 0.0, pol.P)
    s = dict(w=0.0, h=0.0, v=0.2, margin=40.0)
    if t is not None:
        s.update(pose=pose, heading=0.0, t=t)
    s.update(st or {})
    return pol.decide(bins, s), pol


c = cells(walls)
near = (c['x'] > 1.5) & (c['x'] < 2.5) & (np.abs(c['y']) > 0.06) & (np.abs(c['y']) <= 0.255)
c['rough_m'] = np.where(near, 0.06, 0.0)                          # the mapper's rough window straddles the walls
o, _ = run_t(walls, cl=c)
assert 'rough' not in o['reasons'] and o['height'] == 0.0, o      # was: rough -> lift 40 mm in the passage
print('passage, walls in the rough window: no lift', o['reasons'])
c = cells(step30); c['variance'] = np.full_like(c['x'], 0.0004)  # sigma 2 cm (D435i at ~2.5 m)
o, _ = run_t(step30, cl=c)
assert 'step_up' not in o['reasons'], o
o, _ = run_t(step45)
assert 'step_too_high' in o['flags']
print('30 mm step at 2 cm map sigma: no step; 45 mm noise-free: step_too_high')
pol = rc.Policy({})
o, pol = run_t(step45, pol=pol, t=0.0)
assert 'step_too_high' not in o['flags'] and 'step_up' not in o['reasons'], o     # first sighting: not yet
o, pol = run_t(step45, pol=pol, t=0.2)
o, pol = run_t(step45, pol=pol, t=0.4)
assert 'step_too_high' in o['flags'], o                                           # confirmed after 3 ticks
o, pol = run_t(flat, pol=pol, t=0.6)
assert 'step_too_high' in o['flags'], o                                           # held when the map drops it
o, pol = run_t(flat, pol=pol, t=1.8)
assert 'step_too_high' not in o['flags'], o                                       # released after mem_hold_s
print('requirement memory: confirm 3 ticks, hold 1 s, release')
curve = [[v, th] for v, th in zip(np.arange(0, 0.82, 0.02).round(2),
                                  np.interp(np.arange(0, 0.82, 0.02), [0, 0.1, 0.2, 0.35, 0.5, 0.8], [3.47, 3.2, 2.92, 2.49, 2.1, 1.28]))]
ramp = lambda deg, x0=1.0: (lambda x, y: np.clip(x - x0, 0, None) * math.tan(math.radians(deg)))
o, _ = run_t(ramp(2.0), P=dict(climb_curve=curve, v_nominal=0.75))
assert 'climb_limited' not in o['flags'] and 0.45 < o['speed_limit'] < 0.6, o    # was: 0.1 crawl / flag
o, _ = run_t(ramp(5.0), P=dict(climb_curve=curve, v_nominal=0.75))
assert 'climb_limited' in o['flags'] and o['speed_limit'] <= 0.04 + 1e-9, o
o, _ = run_t(ramp(5.0, -1.0), P=dict(climb_curve=curve, v_nominal=0.75, lookahead=0.2))
assert 'climb_limited' not in o['flags'], o                                       # on it: crawl, no stop
print('motor curve: 2 deg -> %.2f m/s, 5 deg ahead -> climb_limited at creep' % run_t(ramp(2.0), P=dict(climb_curve=curve, v_nominal=0.75))[0]['speed_limit'])
o, _ = run_t(ramp(6.0, -2.0), st=dict(pitch_deg=-1.5), P=dict(climb_curve=curve, v_nominal=0.75, lookahead=0.3))
assert 'climb_limited' not in o['flags'] and o['speed_limit'] > 0.6, o            # map 6 deg, IMU 1.5 deg under it
print('map grade under the robot 6 deg, IMU 1.5 deg: IMU wins', o['speed_limit'])
o, _ = run_t(flat, st=dict(roll_deg=-7.7, lift_roll_deg=-8.7))
assert 'roll' not in o['reasons'], o                                              # lean frozen on flat ground
o, _ = run_t(flat, st=dict(lift_spread=0.07), P=dict(v_nominal=0.75))
assert 'lean_settle' in o['reasons'] and o['speed_limit'] <= 0.14 + 1e-9, o
print('frozen lean is no side slope; lean_settle caps at v_level until it is out')
o, _ = run_t(rock_slope, P=dict(lookahead=3.5))
assert o['height'] >= 0.025 and 'height_conflict' in o['flags'] and \
    any(r['kind'] == 'side_slope' and r.get('pending') == 'height' for r in o['active']), o   # its width still applies
print('rock then 25 deg slope: rock lift %.3f, slope width part active (was: slope dropped whole)' % o['height'])
