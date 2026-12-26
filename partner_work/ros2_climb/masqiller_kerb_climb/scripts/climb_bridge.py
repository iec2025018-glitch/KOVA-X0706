#!/usr/bin/env python3
"""Everything between ROS messages and climb_core.Climber that does not need ROS, so it can be tested alone.

Bridge collects sensor values, runs the Climber once per tick and returns one command per tick:
  dict(steer 4 rad, wheel 4 rad/s, lift 4 m, width m), order FL FR RL RR, or None = say nothing (control is handed back).
States: idle, waiting (for sensors), running, holding (failed half way up: wheels 0, lifts frozen until release()), succeeded, failed.
"""
import json
import math
import xml.etree.ElementTree as ET

import numpy as np

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
NAN = float('nan')
COLS, ROWS = 72, 54                       # the picture is thinned to the size used in all climb tests


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def camera_pose(urdf, frame='camera_optical_frame', base='base_footprint'):
    """(R, t) of the optical frame (x right, y down, z forward) in the base frame, from the robot description. Fixed joints only."""
    J = {j.find('child').get('link'): j for j in ET.fromstring(urdf).findall('joint')}
    R, t, f = np.eye(3), np.zeros(3), frame
    while f != base:
        if f not in J:
            raise ValueError(f'{frame} is not connected to {base}')
        j = J[f]
        if j.get('type') != 'fixed':
            raise ValueError(f'joint {j.get("name")} between {base} and {frame} is not fixed')
        o = j.find('origin'); v = lambda k: [float(x) for x in (o.get(k) if o is not None and o.get(k) else '0 0 0').split()]
        Rj = rpy_matrix(*v('rpy')); R, t = Rj @ R, Rj @ t + np.array(v('xyz')); f = j.find('parent').get('link')
    return R, t


def quat_roll_pitch(x, y, z, w):
    """same convention as rl_skill_runner.on_imu"""
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(max(-1., min(1., 2 * (w * y - z * x)))))


def depth_image(data, width, height, step, encoding, big_endian=False):
    """raw sensor_msgs/Image bytes -> metres (rows, columns), NaN = no reading"""
    e = '>' if big_endian else '<'
    if encoding == '32FC1': d = np.frombuffer(data, e + 'f4').reshape(height, step // 4)[:, :width].astype(float)
    elif encoding in ('16UC1', 'mono16'): d = np.frombuffer(data, e + 'u2').reshape(height, step // 2)[:, :width] * .001
    else: raise ValueError(f'depth encoding {encoding}')
    return d


def depth_points(D, fx, fy, cx, cy):
    """thinned picture -> points in the optical frame, NaN where the camera saw nothing between 0.2 and 8 m"""
    h, w = D.shape; r, c = np.meshgrid(np.linspace(0, h - 1, ROWS).round().astype(int), np.linspace(0, w - 1, COLS).round().astype(int), indexing='ij')
    z = D[r, c].ravel(); z = np.where(np.isfinite(z) & (z > .2) & (z < 8.), z, NAN)
    return np.c_[(c.ravel() - cx) / fx * z, (r.ravel() - cy) / fy * z, z]


class Bridge:
    def __init__(s, core, params, tilt_deg=28., stale_s=.5, start_wait_s=3., lift_max=.08, lift_rate=.012, max_kerb=.045, max_time=400.,
                 wheel_radius=.040, half_wheelbase=.1403, half_track=.238, wheel_from='position', steer_gate=.25):
        s.core, s.params, s.tilt, s.stale_s, s.wait_s, s.lmax, s.lrate = core, params, math.radians(tilt_deg), stale_s, start_wait_s, lift_max, lift_rate
        s.max_kerb, s.max_time, s.r, s.Lh, s.Th0, s.wheel_from = max_kerb, max_time, wheel_radius, half_wheelbase, half_track, wheel_from
        s.gate = steer_gate; s.cam = None; s.K = None; s.stamp = {}; s.v = {}; s.depth = None; s.battery_dead = False; s.hard_stop = False
        s.state, s.reason, s.cl, s.cmd = 'idle', '', None, None

    # ---- sensors; t = time of arrival (s)
    def on_joints(s, t, names, position, velocity):
        i = {n: k for k, n in enumerate(names)}
        def get(js, arr): return np.array([arr[i[j]] for j in js], float) if len(arr) >= len(names) and all(j in i for j in js) else None
        g = {k: get([f'{c}_{k}_joint' for c in CORNERS], position) for k in ('steer', 'lift', 'suspension', 'wheel')}
        g['width'] = get(('width_left_joint', 'width_right_joint'), position); g['wv'] = get([f'{c}_wheel_joint' for c in CORNERS], velocity)
        s.missing = [k for k in ('steer', 'lift', 'suspension', 'width') if g[k] is None] + (['wheel'] if g['wv'] is None and g['wheel'] is None else [])
        if s.missing or not all(np.isfinite(x).all() for x in g.values() if x is not None): return
        s.v.update(g); s.stamp['joints'] = t

    def on_imu(s, t, quat, gyro_z, orientation_ok=True):
        x = (*quat, gyro_z)
        if not orientation_ok or not all(map(math.isfinite, x)) or abs(sum(q * q for q in quat) - 1) > .1: return
        s.v['roll'], s.v['pitch'] = quat_roll_pitch(*quat); s.v['gyro_z'] = float(gyro_z); s.stamp['imu'] = t

    def on_camera_info(s, fx, fy, cx, cy, width=None, height=None):
        if fx > 0 and fy > 0: s.K = (fx, fy, cx, cy); s.size = (height, width)

    def on_depth(s, t, D):
        if s.K is None: return
        if None not in s.size and tuple(D.shape) != s.size: s.bad_info = True; return      # this camera_info belongs to another picture
        s.depth = (t, D); s.stamp['depth'] = t

    # ---- requests
    def busy(s): return s.state in ('waiting', 'running', 'holding')
    def start(s, t, steps=1, key=None):
        """key: which entry of params.json (default: by lift travel)"""
        if s.state == 'holding': return False, 'holding after a failure: send release first'
        if s.busy(): return False, 'already running'
        if s.cam is None: return False, 'no camera pose yet (robot_description)'
        if s.battery_dead: return False, 'battery cut'
        if s.hard_stop: return False, 'hard stop is active'
        key = key or ('40' if s.lmax < .081 else '80')
        if key not in s.params or not 1 <= int(steps) <= 10: return False, 'bad request'
        s.hw = False; s.steps, s.key, s.t_req, s.cl, s.cmd, s.depth, s.last, s.bad_info = int(steps), key, t, None, None, None, None, False
        s.stamp.pop('depth', None); s.state, s.reason = 'waiting', ''; return True, ''

    def cancel(s): return s._end('cancelled') if s.busy() and s.state != 'holding' else None
    def release(s):
        """operator says the body may move again: stop holding the lifts"""
        if s.state == 'holding': s.state = 'failed'; s.cmd = None

    def _half_way(s):
        """from the first lifted wheel until all four are up; stays true while the climber goes back to repeat a wheel"""
        if s.cl is None: return False
        if s.cl.ph in ('look', 'approach', 'clear', 'turn'): s.hw = False
        elif bool(np.any(s.cl.on)) or s.cl.ph in ('lift', 'carry', 'down', 'leave'): s.hw = True
        return s.hw
    def _end(s, why):
        s.reason = why
        if why == 'CLIMBED': s.state = 'succeeded'; s.cmd = None; return
        if s._half_way():                                     # lifts stop where they are measured now, not at their targets: letting them or the leveler move could tip the rover
            s.state = 'holding'; s.cmd = dict(steer=np.full(4, NAN), wheel=np.zeros(4), lift=np.clip(s.v['lift'], 0, s.lmax), width=NAN)
        else: s.state = 'failed'; s.cmd = None

    def _stale(s, t):
        for k in ('joints', 'imu') + (('depth',) if s.cl is None or s.cl.ph in ('look', 'approach') else ()):
            if t - s.stamp.get(k, -1e9) > (s.stale_s if k != 'depth' else 2 * s.stale_s): return k
        return None

    def tick(s, t):
        """one control step (20 Hz)"""
        if s.state == 'holding': return s.cmd
        if s.state not in ('waiting', 'running'): return None
        old = s._stale(t)
        if s.state == 'waiting':
            if old:
                if t - s.t_req > s.wait_s: s.reason = f'no {old} data' + (f' (missing {s.missing})' if old == 'joints' and getattr(s, 'missing', None) else ' (camera_info size does not match)' if s.bad_info else ''); s.state = 'failed'
                return s.cmd
            s.cl = s.core.Climber(np.array(s.params[s.key], float), r=s.r, Lh=s.Lh, Th0=s.Th0, cam=s.cam, steps=s.steps, lift_max=s.lmax, tilt_deg=math.degrees(s.tilt))
            s.sp = np.clip(s.v['lift'], 0, s.lmax); s.t0 = t; s.state = 'running'; s.prev = None; s.used = -1.; s.t_pic = -1.
        # ---- safety first
        v = s.v
        if s.last is not None and not 0 < t - s.last < .5: s._end('clock jumped or the node was too slow'); return s.cmd
        for bad, why in ((s.battery_dead, 'battery cut'), (s.hard_stop, 'hard stop'), (old, f'stale {old}'), (max(abs(v['roll']), abs(v['pitch'])) > s.tilt, 'over the tilt limit'), (t - s.t0 > s.max_time * s.steps, 'time up')):
            if bad: s._end(why); return s.cmd
        dt = .05 if s.last is None else t - s.last; s.last = t
        # ---- the sensors dictionary climb_core expects
        if s.wheel_from == 'position' and v['wheel'] is not None:
            w = np.zeros(4) if s.prev is None else (v['wheel'] - s.prev) / dt; s.prev = v['wheel'].copy()
            if np.abs(w).max() > 25.: w = v['wv'] if v['wv'] is not None else np.zeros(4)      # counter was reset
        else: w = v['wv']
        q = dict(steer=v['steer'], w=w, lift=v['lift'], susp=v['suspension'], width=v['width'], roll=v['roll'], pitch=v['pitch'], gyro_z=v['gyro_z'], depth=None)
        if s.cl.want_depth and s.depth and s.depth[0] > s.used and t - s.t_pic > .19: q['depth'] = depth_points(s.depth[1], *s.K); s.used = s.depth[0]; s.t_pic = t
        c = s.cl.step(t, q); s._half_way()
        if s.cl.H is not None and s.cl.H > s.max_kerb and not s._half_way() and not s.cl.res: s._end(f'kerb is {s.cl.H * 1000:.0f} mm, limit {s.max_kerb * 1000:.0f} mm'); return s.cmd
        if s.cl.res: s._end(s.cl.res); return s.cmd
        # ---- command: wheels wait for the steering, lift set points move at the lift's real speed
        a, wh = s.core.modules(c['vx'], c['vy'], c['wz'], v['width'], s.Lh, s.Th0, s.r)
        if not c['drive'] or np.abs(a - v['steer']).max() > s.gate: wh = np.zeros(4)
        s.sp += np.clip(np.clip(c['lift'], 0, s.lmax) - s.sp, -s.lrate * dt, s.lrate * dt)
        s.cmd = dict(steer=a, wheel=wh, lift=s.sp.copy(), width=float(c['width']))
        if not np.isfinite(np.concatenate([a, wh, s.sp, [s.cmd['width']]])).all(): s._end('bad command')
        return s.cmd

    def status(s, t):
        d = dict(state=s.state, skill='kerb_climb', reason=s.reason, t=round(t, 2))
        if s.cl is not None: d.update(phase=s.cl.ph, wheel=min(s.cl.k + 1, 4), steps_done=s.cl.done_steps, kerb_mm=None if s.cl.H is None else round(s.cl.H * 1000, 1), elapsed=round((s.last or t) - s.t0, 1))
        return json.dumps(d)


def module_message(c):
    """14 values for /rl_skill/module_cmd: steer 4, wheel 4, lift 4, width L R (swerve_driver.ModulePassthrough)"""
    return [float(x) for x in (*c['steer'], *c['wheel'], *c['lift'], c['width'], c['width'])]
