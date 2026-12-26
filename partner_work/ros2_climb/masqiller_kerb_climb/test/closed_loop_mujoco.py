#!/usr/bin/env python3
"""closed_loop_mujoco.py <kit> <kerb mm> <seed> [steps] [position|velocity]: a climb through climb_bridge (no ROS). BRIDGE='{"steer_gate": 9}' changes Bridge settings. The driver and lift arbiter are copied here as simple limits."""
import json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.environ.get('CLIMB_CORE_DIR') or os.path.join(HERE, '..', '..', '..', 'sensor_climb'); sys.path[:0] = [HERE, os.path.join(HERE, '..', 'scripts'), D]
os.nice(10); import climb_bridge as B, climb_core as C
from sim_robot import SimRobot
kit, H, seed = os.path.abspath(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]); n = int((sys.argv[4:5] or ['1'])[0]); wf = (sys.argv[5:6] or ['position'])[0]
r = SimRobot(kit, H, seed, n); b = B.Bridge(C, json.load(open(os.path.join(D, 'params.json'))), wheel_from=wf, **json.loads(os.environ.get('BRIDGE', '{}'))); b.cam = B.camera_pose(r.urdf); b.on_camera_info(*r.K, 640, 480)
steer, wheel, lift, width, k, peak = np.zeros(4), np.zeros(4), np.full(4, .04), 0., 0, 0.
while r.time() < 480 * n:
    t = r.time(); b.on_joints(t, *r.joints()); b.on_imu(t, *r.imu())
    if k % 4 == 0 and (b.cl is None or b.cl.want_depth): D_ = r.depth(); b.on_depth(t, B.depth_image(D_.tobytes(), 640, 480, 2560, '32FC1'))
    elif k % 4 == 0: b.stamp['depth'] = t
    if k == 20: print(b.start(t, n))
    c = b.tick(t)
    if c is not None:
        m = np.array(B.module_message(c)); steer = np.where(np.isfinite(m[:4]), np.clip(m[:4], -1.5708, 1.5708), steer); wheel = np.clip(m[4:8], -15, 15); lift = np.clip(m[8:12], 0, .08); width = width if np.isnan(m[12]) else float(np.clip(m[12], -.12, .108))
    elif k > 20 and b.state not in ('waiting', 'running', 'holding'): break
    r.step(steer, wheel, lift, width); k += 1; peak = max(peak, r.tilt()) if k > 20 else 0.
    if b.state == 'holding': break
print(json.dumps(dict(kerb_mm=H, seed=seed, steps=n, wheel_from=wf, on_top=r.on_top(), state=b.state, reason=b.reason, time_s=round(t), peak_tilt=round(peak, 1), status=json.loads(b.status(t)))))
