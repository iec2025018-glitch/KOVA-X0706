import sys, re
src = '/home/asus_kash/ros2_ws/src/masqiller_reconfig/scripts/mission_bt.py'
s = open(src).read()
def rep(old, new):
    global s
    assert s.count(old) == 1, ('count', s.count(old), old[:60])
    s = s.replace(old, new)
rep("""        self.hold_heading = P('hold_heading', True)
""", """        self.hold_heading = P('hold_heading', True)
        # policyfix 24 Dec (Y3): 'lane' = hold the BODY on the lane axis (the path segment, either end leading: the end
        # nearer the yaw when a new goal arrives; a resent goal keeps it), every error corrected, |wz| <= heading_wz_max
        # slewed at heading_alpha; the travel direction stays the path's (swerve). 'travel' = the old rule: face the
        # travel direction, errors > 60 deg ignored -> on the Y3 reverse leg (travel 180 deg) the body a recovery had
        # yawed to 52 deg was never straightened and a blocked push crept the yaw 52 -> 61 deg in 4 s, uncorrected.
        # A goal may give 'body_heading' (rad, odom) to override the lane axis.
        self.heading_mode = P('heading_mode', 'lane')
        self.heading_wz_max = P('heading_wz_max', 0.15)          # rad/s (the old small-correction clamp)
        self.heading_alpha = P('heading_alpha', 0.3)             # rad/s^2
        self.lane_flip = None; self.lane_key = None; self.body_heading = None
        self.wz_nav = 0.0; self.wz_nav_t = None
""")
rep("""        self.waypoints = [tuple(p) for p in d.get('waypoints', [])]
        self.wp_i = 0
        self.bb.clear()
""", """        self.waypoints = [tuple(p) for p in d.get('waypoints', [])]
        self.wp_i = 0
        key = tuple(round(c, 2) for c in self.waypoints[-1]) if self.waypoints else None
        if key != self.lane_key:                  # a new goal: choose the leading end again (a resend keeps it)
            self.lane_flip, self.lane_key = None, key
        bh = d.get('body_heading')
        self.body_heading = float(bh) if bh is not None else None
        self.bb.clear()
""")
rep("""        if self.hold_heading:
            e = math.atan2(math.sin(th - yaw), math.cos(th - yaw))
            if abs(e) < math.radians(60):          # small corrections only: the swerve translates anyway
                wz = max(-0.15, min(0.15, self.k_yaw * e))
        self.send(v * math.cos(a), v * math.sin(a), wz)
""", """        if self.hold_heading and self.heading_mode == 'lane':
            wz = self.lane_wz(th, yaw)
        elif self.hold_heading:
            e = math.atan2(math.sin(th - yaw), math.cos(th - yaw))
            if abs(e) < math.radians(60):          # small corrections only: the swerve translates anyway
                wz = max(-0.15, min(0.15, self.k_yaw * e))
        self.send(v * math.cos(a), v * math.sin(a), wz)
        return bt.RUNNING

    def lane_wz(self, th, yaw):
        \"\"\"heading_mode 'lane': yaw rate holding the body on the lane axis (see heading_mode); th: travel direction.\"\"\"
        i = self.wp_i
        if i > 0 and math.dist(self.waypoints[i - 1], self.waypoints[i]) > 1e-3:
            (ax, ay), (bx, by) = self.waypoints[i - 1], self.waypoints[i]
            lane = math.atan2(by - ay, bx - ax)
        else:
            lane = th
        if self.body_heading is not None:
            psi = self.body_heading
        else:
            if self.lane_flip is None:
                self.lane_flip = abs(math.atan2(math.sin(yaw - lane), math.cos(yaw - lane))) > math.pi / 2
            psi = lane + (math.pi if self.lane_flip else 0.0)
        e = math.atan2(math.sin(psi - yaw), math.cos(psi - yaw))
        w = max(-self.heading_wz_max, min(self.heading_wz_max, self.k_yaw * e))
        t = self.t(); dt = 1.0 / self.rate
        if self.wz_nav_t is None or t - self.wz_nav_t > 3.0 * dt:
            self.wz_nav = 0.0                       # navigation (re)starts from rest
        self.wz_nav_t = t
        step = self.heading_alpha * dt
        self.wz_nav += max(-step, min(step, w - self.wz_nav))
        return self.wz_nav
""")
# the old return after send must not be duplicated: remove the original 'return bt.RUNNING' that followed send
rep("""        return self.wz_nav
        return bt.RUNNING
""", """        return self.wz_nav
""")
open(sys.argv[1], 'w').write(s)
