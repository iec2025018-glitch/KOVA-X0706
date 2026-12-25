"""python -m pytest test_bridge.py   (or run it directly). No ROS, no simulator."""
import json, math, os, sys
from types import SimpleNamespace as NS
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, '..', '..', '..', 'sensor_climb'); sys.path[:0] = [os.path.join(HERE, '..', 'scripts'), D]
import climb_bridge as B, climb_core as C
URDF = '''<robot name="r"><joint name="a" type="fixed"><origin xyz="0 0 0.12"/><parent link="base_footprint"/><child link="base_link"/></joint>
<joint name="b" type="fixed"><origin rpy="0 0.523599 0" xyz="0.2 0 0.4"/><parent link="base_link"/><child link="camera_link"/></joint>
<joint name="c" type="fixed"><origin rpy="-1.570796 0 -1.570796"/><parent link="camera_link"/><child link="camera_optical_frame"/></joint></robot>'''
NAMES = [f'{c}_{k}_joint' for k in ('wheel', 'lift', 'suspension', 'steer') for c in reversed(B.CORNERS)] + ['width_right_joint', 'extra_joint', 'width_left_joint']


class Fake:                                    # stands in for the Climber, so each safety rule can be tested alone
    def __init__(s, *a, **k): s.res, s.ph, s.on, s.k, s.done_steps, s.H, s.want_depth, s.last = '', 'edge', np.zeros(4, bool), 0, 0, None, True, None
    def step(s, t, q): s.last = q; return dict(vx=.05, vy=0., wz=0., lift=np.array([.08, .0, .04, .04]), width=-.03, drive=True)
CORE = NS(Climber=Fake, modules=C.modules)


def feed(b, t, roll=0., steer=0., wheel=0.):
    p = {n: 0. for n in NAMES}; p.update({f'{c}_lift_joint': .04 + .001 * i for i, c in enumerate(B.CORNERS)}); p.update({f'{c}_steer_joint': steer for c in B.CORNERS}); p.update({f'{c}_wheel_joint': wheel for c in B.CORNERS}); p['width_left_joint'] = .01; p['width_right_joint'] = .02
    b.on_joints(t, NAMES, [p[n] for n in NAMES], [0.] * len(NAMES)); b.on_imu(t, (math.sin(roll / 2), 0, 0, math.cos(roll / 2)), .1); b.on_depth(t, np.full((48, 64), 1.))
def ready(**k):
    b = B.Bridge(CORE, {'40': [0] * 15}, **k); b.cam = B.camera_pose(URDF); b.on_camera_info(50, 50, 32, 24, 64, 48); feed(b, 0.); return b
def run(b, t0=0., n=10, **k):
    c = None
    for i in range(n): feed(b, t0 + .05 * i, **k); c = b.tick(t0 + .05 * i)
    return c


def test_camera():
    R, t = B.camera_pose(URDF); assert np.allclose(t, [.2, 0, .52]); f = R @ [0, 0, 1]; assert np.allclose(f, [math.cos(math.pi / 6), 0, -.5], atol=1e-5); assert np.allclose(R @ [1, 0, 0], [0, -1, 0], atol=1e-5)
def test_depth_formats():
    a = np.array([[1.5, np.nan], [0, 2]], np.float32); assert np.allclose(B.depth_image(a.tobytes(), 2, 2, 8, '32FC1'), a, equal_nan=True)
    pad = np.array([[1500, 0, 9], [2000, 3, 9]], np.uint16); assert np.allclose(B.depth_image(pad.tobytes(), 2, 2, 6, '16UC1'), [[1.5, 0], [2, .003]])
    try: B.depth_image(b'', 0, 0, 0, 'rgb8'); assert False
    except ValueError: pass
def test_points(): P = B.depth_points(np.full((480, 640), 2.), 337., 337., 320., 240.); assert P.shape == (72 * 54, 3) and P[0, 0] < 0 and P[0, 1] < 0 and P[0, 2] == 2.
def test_joint_order_and_signs():
    b = ready(); b.start(0.); run(b); q = b.cl.last; assert np.allclose(q['lift'], [.04, .041, .042, .043]); assert np.allclose(q['width'], [.01, .02]); assert q['gyro_z'] == .1
def test_roll_sign(): b = ready(); feed(b, 0., roll=.2); assert abs(b.v['roll'] - .2) < 1e-9 and abs(b.v['pitch']) < 1e-9
def test_nothing_without_request(): b = ready(); assert run(b) is None and b.state == 'idle'
def test_command():
    b = ready(); assert b.start(0.)[0]; c = run(b, n=1); assert np.allclose(c['wheel'], 1.25); assert np.all(np.abs(c['lift'] - [.04, .041, .042, .043]) <= .012 * .05 + 1e-9); m = B.module_message(run(b, .05, 60)); assert len(m) == 14 and m[12] == m[13] == -.03 and abs(m[8] - (.04 + .012 * 3.05)) < .001
def test_wheels_wait_for_steering(): b = ready(); b.start(0.); assert np.all(run(b, steer=.5)['wheel'] == 0)
def test_wheel_speed_from_position():
    b = ready(); b.start(0.)
    for i in range(5): feed(b, .05 * i, wheel=.1 * i); b.tick(.05 * i)
    assert np.allclose(b.cl.last['w'], 2.)
def test_tilt():
    b = ready(); b.start(0.); run(b); assert run(b, .5, 1, roll=math.radians(29)) is None and b.state == 'failed' and 'tilt' in b.reason
def halfway(): b = ready(); b.start(0.); run(b); b.cl.on[0] = True; return b
def test_hold_half_way():
    b = halfway(); run(b, .5, 2); lift = b.v['lift'].copy(); assert np.abs(b.sp - lift).max() > .003; b.cancel(); c = b.tick(.7); assert b.state == 'holding' and np.all(c['wheel'] == 0) and np.allclose(c['lift'], lift) and np.isnan(c['steer']).all(); assert not b.start(1.)[0]; assert np.allclose(b.tick(9.)['lift'], lift); b.release(); assert b.tick(9.1) is None and b.state == 'failed'
def test_hold_while_repeating_a_wheel():
    b = ready(); b.start(0.); run(b); b.cl.ph = 'down'; run(b, .5, 1); b.cl.ph = 'edge'; run(b, .55, 1); b.cancel(); assert b.state == 'holding'
    b = ready(); b.start(0.); run(b); b.cancel(); assert b.state == 'failed'        # before the first wheel is lifted: nothing to hold
def test_stops():
    for f, why in ((lambda b: setattr(b, 'battery_dead', True), 'battery'), (lambda b: setattr(b, 'hard_stop', True), 'hard stop')):
        b = halfway(); f(b); run(b, .5, 1); assert b.state == 'holding' and why in b.reason
        b = ready(); f(b); assert not b.start(0.)[0]
def test_stale():
    b = halfway(); c = [b.tick(.45 + .05 * i) for i in range(1, 14)]; assert b.state == 'holding' and 'stale' in b.reason and np.all(c[-1]['wheel'] == 0)
def test_stale_camera():
    b = ready(); b.start(0.); run(b); b.cl.ph = 'approach'
    for i in range(30): t = .5 + .05 * i; d = b.depth; feed(b, t); b.depth = d; b.stamp['depth'] = .4; b.tick(t)
    assert b.state == 'failed' and b.reason == 'stale depth'
def test_no_sensors(): b = B.Bridge(CORE, {'40': [0] * 15}); b.cam = B.camera_pose(URDF); b.start(0.); [b.tick(.1 * i) for i in range(40)]; assert b.state == 'failed' and 'no joints' in b.reason
def test_wrong_camera_info(): b = ready(); b.on_camera_info(50, 50, 32, 24, 640, 480); b.start(0.); run(b, n=70); assert b.state == 'failed' and 'camera_info' in b.reason
def test_too_high(): b = ready(); b.start(0.); run(b); b.cl.H = .06; run(b, .5, 1); assert b.state == 'failed' and '60 mm' in b.reason
def test_clock_jump(): b = ready(); b.start(0.); run(b); feed(b, .1); b.tick(.1); assert b.state == 'failed' and 'clock' in b.reason
def test_success(): b = ready(); b.start(0.); run(b); b.cl.res = 'CLIMBED'; assert run(b, .5, 1) is None and b.state == 'succeeded' and json.loads(b.status(1.))['state'] == 'succeeded'
def test_nan_sensor_ignored(): b = ready(); b.on_imu(5., (float('nan'), 0, 0, 1), 0.); b.on_imu(5., (0, 0, 0, 1), 0., orientation_ok=False); assert b.stamp['imu'] == 0.


if __name__ == '__main__':
    n = 0
    for k, f in list(globals().items()):
        if k.startswith('test_') and callable(f): f(); n += 1; print('ok', k)
    print(n, 'tests passed')
