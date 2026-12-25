#!/usr/bin/env python3
"""38 grass turn-round: vegetation_layer veg_solid_ok_exempt (wheel-confirmed cells are never hidden solids).
Scenes and the observe() loop come from grassfix/staged_v9/test_rear_colour.py (synthetic L2 + rear camera).
  test_rock_unconfirmed_kept        a grey rock under green blades, never driven over: still kept solid (as v9)
  test_confirmed_rock_cells_exempt  the same cells marked STATE_OK (the body drove over them): support at the ground
  test_partial_confirm              only the rock's edge column confirmed: the rest of the rock stays solid
  test_patch_rule_after_exempt      all but one rock cell confirmed: the lone cell fails the 3-cell patch rule
  test_param_off_is_v9              veg_solid_ok_exempt=False with confirmed cells == the live (v9) layer bit for bit
  test_no_confirmed_is_v9           no confirmed cells: staged == live bit for bit on 4 scenes
  test_on_wheels_then_exempt        on_wheels 'confirmed' over the rock's cells (as the live robot did) -> exempt
Run: python3 test_solid_ok_exempt.py [staged dir] [live dir]"""
import importlib.util, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
STAGED = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'src', 'masqiller_navigation', 'scripts')
LIVE = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts')


def load(name, d):
    spec = importlib.util.spec_from_file_location(name, os.path.join(d, 'vegetation_layer.py'))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


VS, VLV = load('vegetation_layer', STAGED), load('vl_live', LIVE)
sys.modules['vegetation_layer'] = VS                  # the scaffold's own import picks the staged module
_argv = sys.argv; sys.argv = [sys.argv[0]]
spec = importlib.util.spec_from_file_location('scaf', os.path.expanduser(
    '~/swerve_metrics/masqiller_tests/grassfix/staged_v9/test_rear_colour.py'))
T = importlib.util.module_from_spec(spec); spec.loader.exec_module(T); sys.argv = _argv
ROCK = dict(rock=True, tuft=False, cover=True)


def run(mod, scene_kw, params=None, state_mask=None, seed=0, rear=False):
    T.VL = mod
    pw, c = T.scene(np.random.default_rng(seed), **scene_kw)
    v, h, s, ex = T.run(pw, c, rear=rear)
    if params:
        v.P.update(params)
    if state_mask is not None:
        v.state[state_mask] = mod.STATE_OK
        s, ex = v.support(h)
    return v, h, s, ex


def rockm(h):
    return T.box(-1.6, -0.45, 0.12, 0.12) & np.isfinite(h)


def test_rock_unconfirmed_kept():
    v, h, s, _ = run(VS, ROCK)
    m = rockm(h); frac = np.mean(s[m] > 0.10)
    assert frac >= 0.9 and v.stats['kept_solid'] > 0 and v.stats['solid_ok_exempt'] == 0, (frac, v.stats)
    print(f'PASS test_rock_unconfirmed_kept (rock cells at >= 0.10 m: {frac:.2f}, kept_solid {v.stats["kept_solid"]})')


def test_confirmed_rock_cells_exempt():
    v0, h0, s0, _ = run(VS, ROCK)
    m = rockm(h0)
    v, h, s, ex = run(VS, ROCK, state_mask=T.box(-1.6, -0.45, 0.2, 0.2))
    kept = s0[m] > 0.10                                  # cells v9 keeps as the hidden solid
    assert kept.sum() >= 5 and np.all(s[m][kept] <= 0.06) and v.stats['solid_ok_exempt'] > 0, (s[m][kept], v.stats)
    assert np.all(ex['veg'][m][kept] == VS.STATE_OK)
    print(f'PASS test_confirmed_rock_cells_exempt ({kept.sum()} kept cells -> support max {s[m][kept].max():.3f} m, '
          f'exempt {v.stats["solid_ok_exempt"]})')


def test_partial_confirm():
    v0, h0, s0, _ = run(VS, ROCK)
    k = rockm(h0) & (s0 > 0.10)                            # cells v9 keeps as the hidden solid
    col = np.argwhere(k)[:, 1].max()                       # their last map column (one x row of the rock)
    edge = np.zeros_like(k); edge[:, col] = True
    v, h, s, _ = run(VS, ROCK, state_mask=edge)
    m = k & ~edge
    frac = np.mean(s[m] > 0.10)
    assert frac >= 0.9 and v.stats['solid_ok_exempt'] > 0, (frac, v.stats)
    print(f'PASS test_partial_confirm (unconfirmed rock cells still solid: {frac:.2f}, exempt {v.stats["solid_ok_exempt"]})')


def test_patch_rule_after_exempt():
    v0, h0, s0, _ = run(VS, ROCK)
    m = rockm(h0) & (s0 > 0.10)
    iy, ix = np.argwhere(m)[len(np.argwhere(m)) // 2]
    conf = T.box(-1.6, -0.45, 0.2, 0.2); conf[iy, ix] = False
    v, h, s, _ = run(VS, ROCK, state_mask=conf)
    assert s[iy, ix] <= 0.06, (s[iy, ix], v.stats)
    print(f'PASS test_patch_rule_after_exempt (lone unconfirmed cell support {s[iy, ix]:.3f} m)')


def same(a, b):
    return np.array_equal(np.nan_to_num(a, nan=-9), np.nan_to_num(b, nan=-9))


def test_param_off_is_v9():
    conf = T.box(-1.6, -0.45, 0.2, 0.2)
    _, _, s1, e1 = run(VS, ROCK, params=dict(veg_solid_ok_exempt=False), state_mask=conf)
    _, _, s0, e0 = run(VLV, ROCK, state_mask=conf)
    assert same(s1, s0) and same(e1['veg'], e0['veg']), np.nanmax(np.abs(s1 - s0))
    print('PASS test_param_off_is_v9 (confirmed cells, param off: identical to live)')


def test_no_confirmed_is_v9():
    for kw in (ROCK, dict(rock=True), dict(ring=True), dict()):
        _, _, s1, e1 = run(VS, kw)
        _, _, s0, e0 = run(VLV, kw)
        assert same(s1, s0) and same(e1['veg'], e0['veg']), (kw, np.nanmax(np.abs(s1 - s0)))
    print('PASS test_no_confirmed_is_v9 (4 scenes, no confirmed cells: identical to live)')


def test_on_wheels_then_exempt():
    v, h, s0, _ = run(VS, ROCK)
    m = rockm(h) & (s0 > 0.10)
    ws = dict(wheels=[dict(cmd_v=0.15, load=0.3, torque=0.02, torque_saturated=False)] * 4, body=dict(vx=0.15, pitch=0.0))
    v.porous[:] = True                                  # in_veg >= veg_in_frac (the cells under the body were vegetation)
    ev = v.on_wheels(1.0, (-1.6, -0.45, 0.0), ws)
    s, _ = v.support(h)
    assert ev and ev['kind'] == 'confirmed' and np.all(s[m] <= 0.06), (ev, s[m])
    print(f'PASS test_on_wheels_then_exempt (on_wheels confirmed {ev["cells"]} cells; {m.sum()} kept rock cells -> support max {s[m].max():.3f} m)')


if __name__ == '__main__':
    for t in (test_rock_unconfirmed_kept, test_confirmed_rock_cells_exempt, test_partial_confirm,
              test_patch_rule_after_exempt, test_param_off_is_v9, test_no_confirmed_is_v9,
              test_on_wheels_then_exempt):
        t()
    print('ALL OK')
