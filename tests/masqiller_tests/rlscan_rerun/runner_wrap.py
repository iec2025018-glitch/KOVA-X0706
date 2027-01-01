#!/usr/bin/env python3
"""rl_skill_runner, unchanged, except (MAP=1 only): position/yaw/velocity come only from /odom_gt, never from wheel odometry when a
gt message is >0.3 s late (the map is in the gt frame; wheel odometry does not know about teleports). Each such case is logged."""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/install/masqiller_reconfig/lib/masqiller_reconfig'))
import rl_skill_runner as R
if os.environ.get('MAP', '1') == '1':
    orig = R.RLSkillRunner.on_odom
    def on_odom(s, m, filtered):
        if filtered:
            return orig(s, m, True)
        t = m.twist.twist; s.st.vb_wheel = np.array([t.linear.x, t.linear.y, t.angular.z])
        late = s.t() - s.t_filtered
        if late >= 0.3 and getattr(s.st, 'odom_xy', None) is not None and s.active:
            p = m.pose.pose.position; d = math.hypot(p.x - s.st.odom_xy[0], p.y - s.st.odom_xy[1])
            s.get_logger().warning(f'gt odom {late:.2f} s late; the unwrapped runner would have jumped {d:.2f} m off the map', throttle_duration_sec=1.0)
    R.RLSkillRunner.on_odom = on_odom
osc = R.RLSkillRunner.scan_fn
def scan_fn(s, pts):
    h = osc(s, pts)
    if len(pts) == 4 and (h is None or not np.isfinite(h).any()):
        age = None if s.elev.t is None else s.t() - s.elev.t
        k = np.array(list(s.elev.cells)) * s.elev.res if s.elev.cells else None
        s.get_logger().warning(f'no wheel scan: map age {age}, cells {len(s.elev.cells)}, robot {np.round(s.st.odom_xy, 2)} yaw {s.st.yaw:.2f}, map x/y range {None if k is None else (k.min(0).round(2).tolist(), k.max(0).round(2).tolist())}', throttle_duration_sec=2.0)
    return h
R.RLSkillRunner.scan_fn = scan_fn
R.main()
