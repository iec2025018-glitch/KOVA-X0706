#!/usr/bin/env python3
"""25 Dec (change_reasons/23): the elevation map must not present a frozen input as fresh.
Frozen-input test of map_data_stamp() / silent_inputs() (elevation_mapper.py) and, end to end with the consumer rule,
reconfig_policy.map_fresh(). Run: python3 -m pytest -q test_map_freshness.py (ROS sourced)."""
import os, sys
H = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(H, '..', 'scripts'))
sys.path.insert(0, os.path.join(H, '..', '..', 'masqiller_reconfig', 'scripts'))
sys.path.append(os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))   # staged copy: vegetation_layer
sys.path.append(os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))     # staged copy: reconfig_core
import elevation_mapper as em  # noqa: E402
import reconfig_policy as rp  # noqa: E402

STALE = 1.0          # reconfig_policy map_stale_s default (25 Dec 07:25: 1.0 s, Yosemite mapper lag)


def run(freeze_from=None, freeze_to=None, t_end=12.0, dt=0.05, depth_hz=10.0, imu_hz=100.0, freeze_imu=True):
    """simulate inputs (depth 10 Hz, fused at <= 6 Hz like max_update_rate, IMU 100 Hz) and a map published at 4 Hz;
    returns [(t, fresh, why)] as reconfig_policy would judge each map (received 20 ms after publish)."""
    seen = fused = imu = None; last_fuse = -1e9; out = []; t = 0.0; nxt_pub = 0.25
    while t < t_end:
        frozen = freeze_from is not None and freeze_from <= t < freeze_to
        if not frozen and abs((t * depth_hz) - round(t * depth_hz)) < 1e-6:
            seen = t
            if t - last_fuse >= 1.0 / 6.0 - 1e-3:
                fused = last_fuse = t
        if not (frozen and freeze_imu):
            imu = t
        if t >= nxt_pub - 1e-9:
            nxt_pub += 0.25
            st = em.map_data_stamp(seen, fused, 0.5, imu, 0.5)
            if st is not None:
                fresh, why = rp.map_fresh(t + 0.02, t + 0.02, st, 2.0, STALE)
                out.append((round(t, 2), fresh, why))
        t = round(t + dt, 6)
    return out


def test_normal_inputs_stay_fresh():
    res = run()
    assert res and all(f for _, f, _ in res), [r for r in res if not r[1]][:3]


def test_frozen_sensors_go_stale_within_one_second_and_recover():
    res = run(freeze_from=5.0, freeze_to=8.0)
    stale = [t for t, f, _ in res if not f]
    assert stale, 'a 3 s freeze was never reported'
    assert min(stale) <= 5.0 + STALE + 0.25 + 0.05, min(stale)        # stale_s + one publish period
    assert all(5.0 + STALE - 0.1 < t < 8.3 for t in stale), stale        # only during the freeze (+ one period)
    assert all(f for t, f, _ in res if t >= 8.5)                        # recovers once data flows again
    assert any('map_stale' in w for _, f, w in res if not f)


def test_frozen_imu_alone_ages_the_map():
    seen = fused = 10.0
    assert em.map_data_stamp(seen, fused, 0.5, imu_t=8.0, imu_gap_s=0.5) == 8.5
    assert em.map_data_stamp(seen, fused, 0.5, imu_t=None) == 10.0      # no attitude input used: no IMU cap


def test_failing_fusion_ages_the_map():
    # camera alive (frames received) but nothing fused since 6.0 (e.g. TF lookups failing)
    assert em.map_data_stamp(10.0, 6.0, 0.5) == 6.5


def test_short_freeze_below_threshold_is_tolerated():
    res = run(freeze_from=5.0, freeze_to=5.6)          # 0.6 s hiccup < map_stale_s 1.0: no stop
    assert all(f for _, f, _ in res)


def test_default_param_is_one_second():
    import inspect
    assert "'map_stale_s', 1.0" in inspect.getsource(rp.ReconfigPolicy.__init__)


def test_old_contract_map_with_now_stamp_would_pass():
    # documents the F2 bug: with stamp = now() a frozen sensor looked fresh
    assert rp.map_fresh(20.0, 20.0, 20.0, 2.0, 0.5)[0]
    assert not rp.map_fresh(20.0, 20.0, 14.0, 2.0, 0.5)[0]
    assert rp.map_fresh(20.0, 20.0, 14.0, 2.0, 0.0)[0]                  # map_stale_s 0 = check off
    assert not rp.map_fresh(20.0, None, None, 2.0, 0.5)[0]
    assert not rp.map_fresh(20.0, 17.0, 17.0, 2.0, 0.5)[0]


def test_silent_and_missing_inputs_are_reported():
    seen = {'/camera/depth/image_raw': None, '/lidar/points': 9.0}
    assert em.silent_inputs(1.0, seen, 0.0, 2.0) == []                  # start-up grace
    out = dict(em.silent_inputs(12.0, seen, 0.0, 2.0))
    assert out['/camera/depth/image_raw'] is None and out['/lidar/points'] == 3.0
    assert em.silent_inputs(10.0, {'/lidar/points': 9.5}, 0.0, 2.0) == []


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main([__file__, '-q']))
