"""Automated robot sequences shared by several tools (record only; the tools solve from the session directory).

tilt sequence (calib_imu.py robot-run, calib_lidar.py tilt): level static, slow spin, then the corner lifts tilt the
chassis (nose down / up, roll left / right). Each static state records the 3 IMUs, /scan, /joint_states and the
chassis inclination; each transition records the gyros (slow rotations about the body x / y axes).
"""
import math

import numpy as np

from .rosio import imu_arrays, incl_from_truth, js_arrays, scans_to_arrays, truth_arrays, ask_incl

# lift targets FL FR RL RR (m). Chassis pitch / roll at 80 mm over the 281 mm wheelbase / 476 mm track: ~16 / ~9.5 deg
TILT_STATES = [
    ('level', [0.0, 0.0, 0.0, 0.0]),
    ('nose_down', [0.0, 0.0, 0.08, 0.08]),
    ('level_b', [0.0, 0.0, 0.0, 0.0]),
    ('nose_up', [0.08, 0.08, 0.0, 0.0]),
    ('level_c', [0.0, 0.0, 0.0, 0.0]),
    ('roll_right', [0.08, 0.0, 0.08, 0.0]),     # left side up -> chassis rolls right (positive roll)
    ('level_d', [0.0, 0.0, 0.0, 0.0]),
    ('roll_left', [0.0, 0.08, 0.0, 0.08]),
    ('level_e', [0.0, 0.0, 0.0, 0.0]),
]


def get_incl(node, mode, name, rec=None):
    """chassis (roll, pitch) for a static state: 'topic' (truth/inclinometer PoseStamped recorded as 'truth'),
    'prompt' (type it), 'level' (0, 0: only for the level states on a level floor)."""
    if mode == 'topic':
        rows = (rec or {}).get('truth') or []
        if not rows:
            node.node.get_logger().warning(f'{name}: no inclinometer/truth messages, using 0 0')
            return 0.0, 0.0
        q = np.mean(np.array(rows)[:, 4:8], axis=0)
        return incl_from_truth(q)
    if mode == 'level':
        return 0.0, 0.0
    return ask_incl(f'[{name}]')


def static_state(node, session, name, dur, incl_mode, lifts=None, extra_meta=None):
    rec = node.record(dur)
    r, p = get_incl(node, incl_mode, name, rec)
    arr = {}
    arr.update(imu_arrays(rec)); arr.update(scans_to_arrays(rec.get('scan', []))); arr.update(js_arrays(rec.get('js', [])))
    if rec.get('truth'):
        arr.update(truth_arrays(rec['truth']))
    meta = dict(kind='static', name=name, roll=r, pitch=p, lifts=lifts, duration=dur)
    meta.update(extra_meta or {})
    session.save('static_' + name, arr, meta)
    node.node.get_logger().info(f'static {name}: roll {math.degrees(r):.2f} pitch {math.degrees(p):.2f} deg, '
                                f'{len(rec.get("imu_a", []))} IMU / {len(rec.get("scan", []))} scans')
    return r, p


def run_tilt_sequence(node, session, incl_mode='prompt', static_s=15.0, spin=True, spin_rate=0.3, states=None):
    states = states or TILT_STATES
    node.wait_for(['imu_a', 'imu_b', 'imu_c', 'js'])
    node.stop(2.0)
    prev = None
    for i, (name, lifts) in enumerate(states):
        if i > 0:
            # transition: record the gyros while the lifts move
            node.recording = True
            for k in node.buf:
                node.buf[k] = []
            node.lifts(lifts)
            node.recording = False
            rec = {k: list(v) for k, v in node.buf.items()}
            arr = imu_arrays(rec); arr.update(js_arrays(rec.get('js', [])))
            session.save(f'motion_{i:02d}_{prev}_to_{name}', arr, dict(kind='transition', frm=prev, to=name))
        else:
            node.lifts(lifts)
        static_state(node, session, name, static_s, incl_mode if not (incl_mode == 'level' and not name.startswith('level')) else 'prompt',
                     lifts=lifts)
        if spin and name == 'level':
            dur = 2 * math.pi / spin_rate
            node.recording = True
            for k in node.buf:
                node.buf[k] = []
            node.drive(0.0, 0.0, spin_rate, dur + 0.5, settle=2.0)
            node.recording = False
            rec = {k: list(v) for k, v in node.buf.items()}
            arr = imu_arrays(rec); arr.update(scans_to_arrays(rec.get('scan', []))); arr.update(js_arrays(rec.get('js', [])))
            if rec.get('truth'):
                arr.update(truth_arrays(rec['truth']))
            session.save('motion_spin', arr, dict(kind='spin', rate=spin_rate))
            static_state(node, session, 'level_after_spin', static_s, incl_mode, lifts=lifts)
        prev = name
    node.lifts([0.0] * 4)
