"""policyfix 24 Dec (Y3): nav_step heading_mode 'lane' - the body is held on the lane axis (either end leading), large
errors corrected at <= heading_wz_max, slewed; the old 'travel' rule ignored errors > 60 deg."""
import json, math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import mission_bt as M  # noqa: E402


class Msg:
    def __init__(self, d): self.data = json.dumps(d)


class Fake:
    rate = 10.0; backend = 'follow'; lookahead = 0.4; goal_tol = 0.12; k_yaw = 1.0; hold_heading = True
    heading_mode = 'lane'; heading_wz_max = 0.15; heading_alpha = 0.3

    def __init__(self, yaw_deg, mode='lane'):
        self.heading_mode = mode
        self.x, self.y, self.yaw_ = 9.5, 0.0, math.radians(yaw_deg); self.tt = 0.0
        self.lane_flip = None; self.lane_key = None; self.body_heading = None; self.wz_nav = 0.0; self.wz_nav_t = None
        self.bb = {}; self.margin_latched = False; self.prog = []; self.cmd = (0, 0, 0); self.v_cap = 0.08
        self.waypoints = []; self.wp_i = 0; self.last_dir = 0.0

    def t(self): return self.tt
    def pose(self): return (self.x, self.y, self.yaw_)
    def blocked_toward(self, th): return False
    def speed_cap(self): return self.v_cap
    def event(self, *a): pass
    def send(self, vx, vy, wz): self.cmd = (vx, vy, wz)
    def stop(self): self.send(0.0, 0.0, 0.0)
    nav_step = M.MissionBT.nav_step
    lane_wz = M.MissionBT.lane_wz
    on_goal = M.MissionBT.on_goal


REV = dict(waypoints=[[15.0 - i, 0.0] for i in range(16)])       # reverse leg: travel -x


def run(n, secs, creep_dps=0.0, move=False):
    for _ in range(int(secs * n.rate)):
        n.nav_step()
        n.tt += 1.0 / n.rate
        n.yaw_ += (n.cmd[2] + math.radians(creep_dps)) / n.rate     # blocked push: the body creeps 2 deg/s
        if move:
            n.x -= 0.08 / n.rate


def test_reverse_leg_yawed_body_straightened():
    n = Fake(0.0); n.x = 15.0; n.on_goal(Msg(REV)); run(n, 1.0, move=True)     # reverse leg started rear-first (yaw 0)
    assert n.lane_flip is True
    n.yaw_ = math.radians(52.0)                                      # a recovery yawed the body
    n.on_goal(Msg(REV))                                              # the lap driver resends the same goal
    assert n.lane_flip is True, 'a resend keeps the leading end'
    run(n, 12.0, creep_dps=2.0)
    yaw = math.degrees(n.yaw_)
    assert abs(yaw) < 15.0, yaw                                      # creep 2 deg/s vs wz <= 8.6 deg/s: held
    assert max(abs(n.cmd[2]), 0) <= 0.15 + 1e-9


def test_old_travel_mode_ignored_it():
    n = Fake(52.0, mode='travel'); n.on_goal(Msg(REV)); n.wp_i = 6; run(n, 4.0, creep_dps=2.0)   # wp (9, 0) ahead
    assert math.degrees(n.yaw_) > 59.0                               # the Y3 trace: 52 -> 61 deg in 4 s


def test_slew_and_limit():
    n = Fake(52.0); n.lane_flip = True; n.lane_key = (0.0, 0.0); n.waypoints = [tuple(p) for p in REV['waypoints']]; n.wp_i = 6
    ws = []
    for _ in range(30):
        n.nav_step(); n.tt += 0.1; ws.append(n.cmd[2])
    steps = [abs(b - a) for a, b in zip([0.0] + ws, ws)]
    assert max(steps) <= 0.3 * 0.1 + 1e-9 and max(abs(w) for w in ws) <= 0.15 + 1e-9 and ws[-1] < 0


def test_forward_and_new_goal_and_override():
    n = Fake(3.0); n.x = 0.0
    n.on_goal(Msg(dict(waypoints=[[float(i), 0.0] for i in range(16)]))); run(n, 3.0)
    assert n.lane_flip is False and abs(math.degrees(n.yaw_)) < 2.0
    n.x = 15.0; n.on_goal(Msg(REV)); n.nav_step(); assert n.lane_flip is True    # a new goal chooses again (rear-first, yaw ~0)
    n.on_goal(Msg(dict(REV, body_heading=math.pi))); n.yaw_ = 0.0; run(n, 25.0)
    assert abs(abs(math.degrees(n.yaw_)) - 180.0) < 5.0              # explicit body heading wins


if __name__ == '__main__':
    for k, f in list(globals().items()):
        if k.startswith('test_'):
            f(); print('PASS', k)
