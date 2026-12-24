# lift memory (Yosemite Y3): reversing blind over a step mapped on the way out keeps the lift it needed; a blind
# travel direction never lowers the lift; a STUCK wheel with the body low latches H_MAX at that spot
pol = rc.Policy({})
for k in range(4):
    o, pol = run_t(step45, pol=pol, t=0.2 * k)
h_out = o['height']; assert h_out > 0.02, o
rev = dict(w=0.0, h=0.0, v=0.08, margin=40.0, pose_odom=(2.4, 0.0, 0.0), heading_odom=math.pi, t=60.0, clear=dict(seen=0.0))
o = pol.decide([], dict(rev))
assert 'lift_memory' in o['reasons'] and o['height'] >= h_out - 1e-6, o           # was: lift 0 on the blind leg
o = rc.Policy({}).decide([], dict(rev, h_target=0.05))
assert o['height'] >= 0.05 - 1e-9 and 'blind_hold' in o['reasons'], o              # blind: never lowered
pl = rc.Policy({})
pl.decide([], dict(rev, stuck=True, h=0.0, clear=dict(seen=1.0)))
o = pl.decide([], dict(rev, t=70.0, h=0.0, clear=dict(seen=1.0)))
assert o['height'] >= rc.H_MAX - 1e-9, o                                           # stuck latch, even with a map
print('lift memory: reversing blind over the 45 mm step -> lift %.3f (out: %.3f); blind hold; stuck latch H_MAX'
      % (pol.decide([], dict(rev))['height'], h_out))
