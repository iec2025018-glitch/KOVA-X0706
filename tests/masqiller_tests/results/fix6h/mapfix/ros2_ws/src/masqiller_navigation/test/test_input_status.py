#!/usr/bin/env python3
"""mapfix (25 Dec, change_reasons/36): /elevation_map/input_status payload (elevation_mapper.input_status_msg) and, end to
end, reconfig_policy.blind_cam() on it. Run: python3 -m pytest -q test_input_status.py (ROS sourced)."""
import json, os, sys
H = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(H, '..', 'scripts'))
sys.path.insert(0, os.path.join(H, '..', '..', 'masqiller_reconfig', 'scripts'))
import elevation_mapper as em  # noqa: E402
import reconfig_policy as rp  # noqa: E402

CAM, LID = '/camera/depth/image_raw', '/lidar/points'


def status(now, seen, t_start=0.0, warn=2.0):
    m = em.input_status_msg(now, em.silent_inputs(now, seen, t_start, warn), CAM, warn, {})
    return json.loads(json.dumps(m))          # as the policy receives it


def test_camera_frozen_reported_and_capped():
    s = status(10.0, {CAM: 7.5, LID: 9.9})
    assert s['primary_silent'] and s['silent'] == [dict(name=CAM, age_s=2.5)]
    assert rp.blind_cam(s, 10.2, 10.0)[0]


def test_camera_live_lidar_frozen_no_cap():
    s = status(10.0, {CAM: 9.95, LID: 5.0})
    assert not s['primary_silent'] and [e['name'] for e in s['silent']] == [LID]
    assert rp.blind_cam(s, 10.2, 10.0) == (False, '')


def test_camera_missing_after_grace_only():
    assert status(1.5, {CAM: None, LID: 1.4})['silent'] == []                 # start-up grace
    s = status(3.0, {CAM: None, LID: 2.9})
    assert s['primary_silent'] and s['silent'][0]['age_s'] is None and rp.blind_cam(s, 3.1, 3.0)[0]


def test_short_hiccup_no_cap():
    s = status(10.0, {CAM: 8.5, LID: 9.9})          # 1.5 s < input_warn_s 2.0
    assert s['silent'] == [] and not rp.blind_cam(s, 10.1, 10.0)[0]
