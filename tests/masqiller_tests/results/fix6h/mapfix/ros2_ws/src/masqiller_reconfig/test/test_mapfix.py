#!/usr/bin/env python3
"""mapfix (25 Dec, change_reasons/35 + 36): obstacle stop confirmed over maps + sigma-discounted stop test, and the
camera-blind speed cap. Synthetic course as risk_suite/rocks_margin_offline.py: flat deck, a 160 x 80 mm box rock 0.6 m
ahead of the footprint edge, 5 cm cells, Gaussian z noise sigma, variance layer sigma^2.
Run: python3 -m pytest -q test_mapfix.py (ROS sourced: reconfig_policy imports rclpy)."""
import math, os, sys
import numpy as np
import pytest
H = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(H, '..', 'scripts'))
import reconfig_core as rc  # noqa: E402
import reconfig_policy as rp  # noqa: E402

RES = 0.05
POSE = (0.0, 0.0, 0.0)


def cellmap(h, sigma, rng, x_rock=0.24 + 0.6, phantom=None):
    xs = np.arange(-0.6, 2.5, RES) + RES / 2
    ys = np.arange(-1.0, 1.0, RES) + RES / 2
    X, Y = np.meshgrid(xs, ys)
    Z = np.where((np.abs(X - x_rock) < 0.08 + RES / 2) & (np.abs(Y) < 0.04 + RES / 2), h, 0.0)
    if phantom is not None:                 # one-map phantom step (doubled depth noise, risk f3): 0.15 m patch
        px, ph = phantom
        Z = np.where((np.abs(X - px) < 0.06) & (np.abs(Y) < 0.06), ph, Z)
    Z = Z + rng.normal(0.0, sigma, Z.shape)
    gy, gx = np.gradient(Z, RES)
    st = np.zeros_like(Z)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        st = np.maximum(st, Z - np.roll(np.roll(Z, dx, 1), dy, 0))
    st = np.where(st > 0.015, st, 0.0)
    return dict(x=X.ravel(), y=Y.ravel(), z=Z.ravel(), grad_x=gx.ravel(), grad_y=gy.ravel(), step_m=st.ravel(),
                rough_m=np.zeros(Z.size), slope_deg=np.degrees(np.arctan(np.hypot(gx, gy))).ravel(),
                variance=np.full(Z.size, sigma * sigma))


def confirmer(P=None):
    P = P or rc.DEFAULTS
    return rp.ObstacleConfirm(P['obstacle_confirm_n'], P['obstacle_confirm_m'], P['obstacle_confirm_window_s'])


def blocks(h, sigma, N=60, P=None, seed=1):
    """(single-map blocks, confirmed blocks) per N maps, robot standing 0.6 m before the rock."""
    P = dict(P or rc.DEFAULTS)
    rng = np.random.default_rng(seed); cf = confirmer(P); a = b = 0; first = None
    for i in range(N):
        r = rc.path_clearance(cellmap(h, sigma, rng), POSE, 0.0, P)
        o, _ = cf.update(i, 0.25 * i, r, POSE, 0.0)
        a += math.isfinite(r['clear_m']); ok = math.isfinite(o['clear_m']); b += ok
        if ok and first is None:
            first = i
    return a, b, first


# ------------------------------------------------------------------ change 17 + confirm on the rocks course
def test_defaults():
    assert rc.DEFAULTS['obstacle_noise_k'] == 1.0          # change 17 as designed
    assert (rc.DEFAULTS['obstacle_confirm_n'], rc.DEFAULTS['obstacle_confirm_m']) == (2, 3)


def test_100mm_rock_passes_sigma10():
    a, b, _ = blocks(0.100, 0.010)
    assert b <= 3, (a, b)                                  # live single-map test: 36/60


def test_105mm_rock_sigma10_much_reduced():
    a, b, _ = blocks(0.105, 0.010)
    live = blocks(0.105, 0.010, P=dict(rc.DEFAULTS, obstacle_noise_k=0.0))[0]
    assert live >= 50 and b <= 15 and b < a, (live, a, b)   # live 55/60; k 1.0 alone 18/60; + confirm 14/60


@pytest.mark.xfail(strict=True, reason='k 1.0 + 2-of-3 still detects the 105 mm rock in ~14/60 maps at sigma 10 mm '
                                        '(k 1.5 would give 2/60); change_reasons/35 open item')
def test_105mm_rock_passes_sigma10():
    assert blocks(0.105, 0.010)[1] <= 3


@pytest.mark.parametrize('h', [0.120, 0.130])
@pytest.mark.parametrize('sigma', [0.0, 0.005, 0.010, 0.015])
def test_120mm_and_up_always_stop(h, sigma):
    a, b, first = blocks(h, sigma)
    assert a == 60 and b == 59 and first == 1, (a, b, first)   # every map from the 2nd on (1 map period latency)


def test_single_noisy_map_never_latches_path_blocked():
    """a phantom 0.15 m step 0.05 m ahead in ONE map (2 policy ticks on it), clean maps around it: path_clearance alone
    would give path_blocked; with the confirm no tick does, and decide() never sets path_blocked."""
    rng = np.random.default_rng(3); cf = confirmer(); pol = rc.Policy({})
    for i in range(12):
        ph = (0.24 + 0.05 + 0.03, 0.15) if i == 6 else None
        c = cellmap(0.0, 0.010, rng, phantom=ph)
        for tick in range(2):
            r = rc.path_clearance(c, POSE, 0.0, dict(rc.DEFAULTS))
            if i == 6:
                assert math.isfinite(r['clear_m']) and rc.obstacle_vcap(rc.DEFAULTS, r['clear_m']) == 0.0, r
            o, unconf = cf.update(i, 0.25 * i, r, POSE, 0.0, vcap=lambda x: rc.obstacle_vcap(rc.DEFAULTS, x))
            assert not math.isfinite(o['clear_m']) and 'v_cap' not in o, (i, o)
            assert unconf == (i == 6)
            out = pol.decide([], dict(w=0.0, h=0.0, v=0.1, margin=40.0, clear=o, t=0.25 * i))
            assert 'path_blocked' not in out['flags'], out
    # without the confirm (n 1 = off) the same map latches path_blocked
    off = rp.ObstacleConfirm(1, 3)
    c = cellmap(0.0, 0.010, np.random.default_rng(3), phantom=(0.32, 0.15))
    o, _ = off.update(0, 0.0, rc.path_clearance(c, POSE, 0.0, dict(rc.DEFAULTS)), POSE, 0.0)
    assert 'path_blocked' in rc.Policy({}).decide([], dict(w=0.0, h=0.0, v=0.1, margin=40.0, clear=o))['flags']


# ------------------------------------------------------------------ ObstacleConfirm logic
def C(x):
    return dict(clear_m=x, seen=1.0) if x is None else dict(clear_m=float(x), seen=1.0)


INF = float('inf')


def test_real_obstacle_latches_at_second_map_and_path_blocked():
    cf = confirmer(); vc = lambda x: rc.obstacle_vcap(rc.DEFAULTS, x)  # noqa: E731
    o, u = cf.update(1, 0.00, C(0.10), POSE, 0.0, vcap=vc); assert not math.isfinite(o['clear_m']) and u
    o, u = cf.update(1, 0.00, C(0.10), POSE, 0.0, vcap=vc); assert not math.isfinite(o['clear_m'])   # same map twice
    o, u = cf.update(2, 0.25, dict(C(0.10), v_cap=0.0), POSE, 0.0, vcap=vc)
    assert o['clear_m'] == 0.10 and o['v_cap'] == 0.0 and not u and o['confirm'] == '2/3'
    out = rc.Policy({}).decide([], dict(w=0.0, h=0.0, v=0.1, margin=40.0, clear=o))
    assert 'path_blocked' in out['flags'] and out['speed_limit'] == 0.0


def test_intermittent_obstacle_latches_within_two_map_periods():
    cf = confirmer()
    assert not math.isfinite(cf.update(1, 0.00, C(0.5), POSE, 0.0)[0]['clear_m'])
    assert not math.isfinite(cf.update(2, 0.25, C(INF), POSE, 0.0)[0]['clear_m'])
    o, _ = cf.update(3, 0.50, C(0.45), POSE, 0.0)
    assert o['clear_m'] == 0.45                                      # 3rd map = 2 periods after the first sighting


def test_confirmed_obstacle_missed_in_one_map_held_from_memory_minus_travel():
    cf = confirmer()
    cf.update(1, 0.00, C(0.50), (0.0, 0.0, 0.0), 0.0)
    cf.update(2, 0.25, C(0.47), (0.03, 0.0, 0.0), 0.0)
    o, _ = cf.update(3, 0.50, C(INF), (0.08, 0.0, 0.0), 0.0, vcap=lambda x: rc.obstacle_vcap(rc.DEFAULTS, x))
    assert o['clear_from'] == 'memory' and abs(o['clear_m'] - 0.42) < 1e-6 and 'v_cap' in o, o   # never optimistic
    o, _ = cf.update(4, 0.75, C(INF), (0.10, 0.0, 0.0), 0.0)
    assert not math.isfinite(o['clear_m'])                           # 2 misses of 3: released


def test_heading_change_and_old_maps_do_not_confirm():
    cf = confirmer()
    cf.update(1, 0.0, C(0.3), POSE, 0.0)
    assert not math.isfinite(cf.update(2, 0.25, C(0.3), POSE, math.pi)[0]['clear_m'])   # reversed: new direction
    cf = confirmer()
    cf.update(1, 0.0, C(0.3), POSE, 0.0)
    assert not math.isfinite(cf.update(2, 5.0, C(0.3), POSE, 0.0)[0]['clear_m'])       # 5 s gap (stale map)


def test_confirm_off_is_passthrough():
    cf = rp.ObstacleConfirm(1, 3)
    o, u = cf.update(1, 0.0, C(0.2), POSE, 0.0)
    assert o['clear_m'] == 0.2 and not u
    assert cf.update(2, 0.0, None, POSE, 0.0) == (None, False)


# ------------------------------------------------------------------ camera-blind speed cap (change_reasons/36)
ST_OK = dict(t=10.0, warn_s=2.0, primary='/camera/depth/image_raw', silent=[])
ST_CAM = dict(ST_OK, silent=[dict(name='/camera/depth/image_raw', age_s=3.4)])
ST_MISS = dict(ST_OK, silent=[dict(name='/camera/depth/image_raw', age_s=None)])
ST_LIDAR = dict(ST_OK, silent=[dict(name='/lidar/points', age_s=5.0)])


def test_blind_cam_rule():
    assert rp.blind_cam(ST_CAM, 10.5, 10.0)[0]
    assert 'camera_silent' in rp.blind_cam(ST_CAM, 10.5, 10.0)[1]
    assert rp.blind_cam(ST_MISS, 10.5, 10.0) == (True, 'camera_missing (/camera/depth/image_raw: no message since start)')
    assert rp.blind_cam(ST_OK, 10.5, 10.0) == (False, '')
    assert rp.blind_cam(ST_LIDAR, 10.5, 10.0) == (False, '')         # lidar silent: the camera still sees ahead
    assert rp.blind_cam(ST_CAM, 14.0, 10.0) == (False, '')           # old status (> 3 s): unknown, no cap
    assert rp.blind_cam(None, 10.0, None) == (False, '')             # older mapper without the topic


@pytest.fixture(scope='module')
def node():
    import rclpy
    os.environ.setdefault('ROS_DOMAIN_ID', '47')
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    n = rp.ReconfigPolicy()
    yield n
    n.destroy_node()
    rclpy.try_shutdown()


def tick(n, status, cells):
    out = []
    n.pub_s.publish = lambda m: out.append(__import__('json').loads(m.data))
    n.js = {'width_left_joint': 0.0, 'width_right_joint': 0.0}
    n.js.update({k: 0.0 for k in rp.LIFTS})
    n.margin = 40.0
    n.pose = lambda: (0.0, 0.0, 0.0)
    now = n.get_clock().now()
    n.cells, n.t_cells, n.t_cells_stamp = cells, now, now.nanoseconds * 1e-9
    n.map_seq += 1
    n.in_status, n.t_in_status = status, (None if status is None else now)
    n.tick()
    return out[-1]


def test_policy_caps_speed_while_camera_silent(node):
    flat = cellmap(0.0, 0.0, np.random.default_rng(0))
    s0 = tick(node, ST_OK, flat)
    assert s0['speed_limit'] > 0.08 and 'camera_blind' not in s0['flags'], s0['speed_limit']
    s1 = tick(node, ST_CAM, flat)
    assert s1['speed_limit'] == pytest.approx(0.08) and 'camera_blind' in s1['flags']
    assert 'camera_blind' in s1['reasons'] and 'camera_silent' in s1['inputs']['why']
    s2 = tick(node, ST_LIDAR, flat)
    assert s2['speed_limit'] == pytest.approx(s0['speed_limit']) and 'camera_blind' not in s2['flags']
    s3 = tick(node, None, flat)
    assert s3['speed_limit'] == pytest.approx(s0['speed_limit']) and s3['inputs'] is None


def test_policy_blind_cap_off_and_never_raises(node):
    flat = cellmap(0.0, 0.0, np.random.default_rng(0))
    v0 = node.blind_cam_v
    try:
        node.blind_cam_v = 0.0
        s = tick(node, ST_CAM, flat)
        assert s['speed_limit'] > 0.08 and 'camera_blind' not in s['flags']
        node.blind_cam_v = 5.0                                   # a cap above the policy's own limit never raises it
        assert tick(node, ST_CAM, flat)['speed_limit'] == pytest.approx(tick(node, ST_OK, flat)['speed_limit'])
    finally:
        node.blind_cam_v = v0


def test_policy_single_phantom_map_no_path_blocked(node):
    rng = np.random.default_rng(5)
    for i in range(6):
        c = cellmap(0.0, 0.005, rng, phantom=(0.32, 0.15) if i == 3 else None)
        s = tick(node, ST_OK, c)
        assert 'path_blocked' not in s['flags'], (i, s['flags'], s['clear'])
        if i == 3:
            assert 'obstacle_unconfirmed' in s['flags'] and s['clear']['clear_raw_m'] < 0.2
