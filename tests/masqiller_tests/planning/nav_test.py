"""Stage C: Nav2 goals with the terrain stack (elevation map + traversability layer + dynamic footprint).

Copied from ../nav/nav_test.py (same goals, same metrics) and extended: EKF drift vs ground truth per goal,
BT/planner timeouts counted in the nav log, minimum /stability/margin_deg, terrain-layer lethal cells near
the kerb, and (FOOTPRINT_TEST=1) a width command before the goals that checks the costmap footprint follows.
MODE=rubicon: world `challenge` (no posts/kerb clearances), goals from GOALS.
NAV_ARGS: extra nav.launch.py args (e.g. 'terrain:=false' for the baseline).

Phase 6: Nav2 goals on the flat world via the NavigateToPose action.

Starts localization.launch.py + nav.launch.py (with slam_toolbox), sends GOALS (world coordinates, converted
to the map frame = start pose), and per goal reports result, sim time, path length, final error vs ground truth,
minimum footprint clearance to the posts and the kerb (EKF pose), collision-monitor interventions.
GOALS env: 'x,y;x,y;...' (world). MODE=edge: spawn on the 250 mm platform, goals off its edge; reports
whether the robot stayed on top (ground-truth z) and how close the footprint came to the edge.
"""
import json
import math
import os
import re
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PolygonStamped, Twist
from std_msgs.msg import Float64, String
from sensor_msgs.msg import PointCloud2
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import LOGS, TAG, gt, start, stop, wrap, yaw_of  # noqa: E402  (TAG: rough-params file name, 11 Dec fix)
import subprocess  # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
from loc_test import BOXES, POSTS  # noqa: E402

HX, HY = 0.24, 0.36           # footprint half sizes (nav2_params.yaml)
DEFAULT = '3.2,-2.5;3.2,2.2;0.0,2.6;-0.6,-1.2;2.4,0.0;-0.5,3.5;-4.5,2.0;-4.5,-2.5;0.8,-0.3;0.0,-3.5'
EDGE = '0.5,0.0;-2.5,2.5'
MODE = os.environ.get('MODE', 'flat')
GOALS = [tuple(map(float, g.split(','))) for g in os.environ.get('GOALS', EDGE if MODE == 'edge' else DEFAULT).split(';')]
TIMEOUT = float(os.environ.get('GOAL_TIMEOUT', 150))   # sim seconds per goal
# Wall-clock watchdog (11 Dec): on Yosemite the sim crawls (gate_yosemite_gentle: RTF 0.09 from the first second, robot
# idle or driving; goal 1 needed 2189 wall s for its 200 sim s, goal 2 was then cut by the harness TEST_TIMEOUT).
# Every goal records its real-time factor 'rtf' (sim s / wall s).
# RTF fix (11 Dec, gate_rubicon1_slope2critic_eta06_b3): the old fixed cap of 4 x TIMEOUT wall s (= RTF floor 0.25)
# cancelled goals that still had sim time left whenever 4 sims shared the machine (RTF 0.15-0.20), and the run then
# stopped (SLOW_SIM). Nav2 here runs on sim time (nav2::Rate on the ROS clock with use_sim_time; progress checker,
# goal timeouts on the node clock), so a low RTF does not change what it does per sim second: gate_yos_road ran at
# RTF 0.06-0.10 with 7/7 goals and 0 "Control loop missed" warnings. A goal is therefore judged on SIM time only:
#  - adaptive wall budget (default): WALL_MARGIN x TIMEOUT / max(goal rtf, RTF_FLOOR) + WALL_SLACK wall s. While the
#    goal's RTF stays >= RTF_FLOOR the sim-time TIMEOUT always fires first; the wall cancel only catches a sim below
#    the floor ('slow_sim') or a /clock that stops for CLOCK_STALL_WALL wall s ('clock_stall'). Such a goal is
#    INVALID (valid=false), not failed; the run then stops (SLOW_SIM line) unless SLOW_SIM_STOP=0.
#  - GOAL_WALL_TIMEOUT set explicitly: the old fixed wall cap and the old stop after it (wall_mode 'fixed').
#  - validity: the controller output /cmd_vel_nav is timed in SIM seconds while the controller is active (gaps
#    <= KEEPUP_GAP_S); if its rate is < KEEPUP_MIN_FRAC x controller_frequency (nominal: NAV_CTRL_HZ or the params
#    file) over >= KEEPUP_MIN_ACTIVE_S active sim s, the stack did not keep up in sim time -> goal invalid
#    ('keepup'). Loop-miss / BT-timeout warnings from the nav log within the goal are recorded alongside (info).
#  - outer deadline: harness.sh runs this under `timeout ${TEST_TIMEOUT:-3000}`; the test stops sending goals (and
#    cancels a running one, invalid 'outer_deadline') REPORT_RESERVE_WALL s before it, so the REPORT is never lost.
_WALL_ENV = os.environ.get('GOAL_WALL_TIMEOUT', '').strip()
FIXED_WALL = bool(_WALL_ENV)
WALL_TIMEOUT = float(_WALL_ENV) if FIXED_WALL else None
RTF_FLOOR = float(os.environ.get("RTF_FLOOR", 0.05))   # 0.05: Yosemite gates run at RTF 0.06-0.13 (7/7 valid); clock stalls are caught by CLOCK_STALL_WALL
WALL_MARGIN = float(os.environ.get('WALL_MARGIN', 1.25))
WALL_SLACK = float(os.environ.get('WALL_SLACK', 30.0))
CLOCK_STALL_WALL = float(os.environ.get('CLOCK_STALL_WALL', 300.0))
SLOW_SIM_STOP = os.environ.get('SLOW_SIM_STOP', '1') == '1'
KEEPUP_MIN_FRAC = float(os.environ.get('KEEPUP_MIN_FRAC', 0.5))
KEEPUP_MIN_ACTIVE = float(os.environ.get('KEEPUP_MIN_ACTIVE_S', 3.0))
KEEPUP_GAP = float(os.environ.get('KEEPUP_GAP_S', 1.0))
REPORT_RESERVE = float(os.environ.get('REPORT_RESERVE_WALL', 120.0))
MIN_GOAL_WALL = float(os.environ.get('MIN_GOAL_WALL', 120.0))
T_START = time.time()


def parse_duration(v):
    """coreutils `timeout` duration ('3000', '3000s', '50m', '2h', '1d') -> seconds; None if unparsable or 0."""
    v = (v or '').strip()
    mult = {'s': 1, 'm': 60, 'h': 3600, 'd': 86400}
    try:
        sec = float(v[:-1]) * mult[v[-1]] if v and v[-1] in mult else float(v)
    except ValueError:
        return None
    return sec if sec > 0 else None


# harness.sh default TEST_TIMEOUT is 3000; DEADLINE_GUARD=0 turns the guard off (e.g. running outside the harness)
OUTER_TIMEOUT = parse_duration(os.environ.get('TEST_TIMEOUT', '3000')) if os.environ.get('DEADLINE_GUARD', '1') == '1' \
    else None
DEADLINE = T_START + OUTER_TIMEOUT - REPORT_RESERVE if OUTER_TIMEOUT else None


def wall_budget(sim_el, wall_el):
    """wall seconds a goal may take: fixed GOAL_WALL_TIMEOUT, else adaptive to the goal's measured RTF."""
    if FIXED_WALL:
        return WALL_TIMEOUT
    rtf = sim_el / max(wall_el, 1e-3)
    return WALL_MARGIN * TIMEOUT / max(rtf, RTF_FLOOR) + WALL_SLACK


def wall_cancel(sim_el, wall_el, stall_wall, now_wall, deadline=None):
    """reason to cancel a running goal on WALL time, or None. sim_el / wall_el: elapsed since the goal was sent;
    stall_wall: wall s since /clock last advanced."""
    if deadline is not None and now_wall > deadline:
        return 'outer_deadline'
    if FIXED_WALL:
        return 'wall_timeout' if wall_el > WALL_TIMEOUT else None
    if stall_wall > CLOCK_STALL_WALL:
        return 'clock_stall'
    if wall_el > wall_budget(sim_el, wall_el):
        return 'slow_sim'
    return None


def keepup_stats(stamps, nominal_hz):
    """controller output rate in SIM time. stamps: sim receive times of /cmd_vel_nav during the goal. Intervals
    <= KEEPUP_GAP_S count as 'active' (gaps = controller idle: planning, recoveries, goal reached). ok: None when
    there is too little active time to judge."""
    dts = [b - a for a, b in zip(stamps, stamps[1:]) if 0.0 <= b - a <= KEEPUP_GAP]
    active = sum(dts)
    hz = len(dts) / active if active > 0 else None
    ok = None
    if hz is not None and active >= KEEPUP_MIN_ACTIVE and nominal_hz:
        ok = hz >= KEEPUP_MIN_FRAC * nominal_hz
    return dict(ctrl_msgs=len(stamps), ctrl_active_s=round(active, 2), ctrl_hz=round(hz, 2) if hz else hz,
                ctrl_nominal_hz=nominal_hz, ok=ok)


def goal_validity(rec, keepup):
    """(valid, reasons): invalid = the result says nothing about navigation (sim too slow / outer deadline / stack did
    not keep up in sim time). A goal Nav2 itself failed (ABORTED, sim-time timeout) stays valid."""
    why = []
    if rec.get('wall_timeout'):
        why.append(rec.get('wall_cancel', 'wall_timeout'))
    if keepup and keepup.get('ok') is False:
        why.append('keepup')
    return not why, why


def nominal_ctrl_hz(params_files):
    """controller_frequency: env NAV_CTRL_HZ, else the first params file that sets it, else 10.0."""
    if os.environ.get('NAV_CTRL_HZ'):
        return float(os.environ['NAV_CTRL_HZ'])
    for f in params_files:
        try:
            for line in open(f):
                m = re.match(r'\s*controller_frequency:\s*([0-9.]+)', line)
                if m:
                    return float(m.group(1))
        except OSError:
            continue
    return 10.0


class LogTail:
    """counts of nav-log warnings written since mark() (the nav log is the launch output of nav.launch.py)."""
    KEYS = {'loop_missed': 'Control loop missed', 'planner_missed': 'Planner loop missed',
            'bt_service_timeouts': 'timed out while executing service call'}

    def __init__(s, path):
        s.path, s.pos = path, 0

    def mark(s):
        try:
            s.pos = os.path.getsize(s.path)
        except OSError:
            s.pos = 0

    def counts(s):
        try:
            if os.path.getsize(s.path) < s.pos:      # file replaced (nav relaunch)
                s.pos = 0
            with open(s.path, 'rb') as f:
                f.seek(s.pos)
                txt = f.read().decode(errors='replace')
        except OSError:
            return None
        return {k: txt.count(v) for k, v in s.KEYS.items()}
# RTF pre-check (11 Dec, yosgate investigation): the RTF over the 5 sim-s settle before goal 1 (robot idle, full stack)
# is recorded as 'rtf_settle'. Opt-in MIN_RTF (default 0 = off): below it no goal is sent. Not on by default: short
# goals stay valid at low RTF (a 20 sim-s flat goal at RTF 0.2 is 100 wall s, far inside the watchdog).
MIN_RTF = float(os.environ.get('MIN_RTF', 0.0))
NAV_ARGS = [a for a in os.environ.get('NAV_ARGS', '').split() if a]
# 12 Dec (SLIP_LOCALISATION_12DEC.md): extra localization.launch.py args, e.g. 'localization_mode:=fused
# fused_sources:=slip,visual'. Unset = the default EKF exactly as before.
LOC_ARGS = [a for a in os.environ.get('LOC_ARGS', '').split() if a]
FOOTPRINT_TEST = os.environ.get('FOOTPRINT_TEST', '0') == '1'
FLAT = MODE in ('flat', 'edge')


def rect_dist(px, py, x, y, yaw):
    """distance from point (world) to the footprint rectangle at pose (x, y, yaw); <0 inside."""
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
    dx, dy = abs(lx) - HX, abs(ly) - HY
    return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0)


class T(Node):
    def __init__(s):
        super().__init__('nav_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.cm = []
        s.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: s.cm.append(m.action_type), 10)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')
        s.cliff = dict(msgs=0, with_points=0, max_points=0)
        s.margin = None
        s.margin_min = 90.0
        s.create_subscription(Float64, '/stability/margin_deg', s.on_margin, 10)
        # 12 Dec: stability guard state per goal (sim seconds spent != 'ok', states seen): direct guard evidence
        s.gstate = None; s.gstate_t = None; s.gnot_ok_s = 0.0; s.gstates = set()
        s.create_subscription(String, '/stability/state', s.on_gstate, 10)
        s.fp = None
        s.create_subscription(PolygonStamped, '/local_costmap/published_footprint', lambda m: setattr(s, 'fp', m), 5)
        s.pub_w = s.create_publisher(Float64, '/track_width_offset', 10)
        s.create_subscription(PointCloud2, '/tof/cliff_points', s.on_cliff, 10)
        # controller_server output (before the smoother): sim receive times, for the keep-up check. NOT /cmd_vel: a
        # subscriber there would fool the count_subscribers('/cmd_vel') wait in main().
        s.ctrl_t = []
        s.create_subscription(Twist, '/cmd_vel_nav', lambda m: s.ctrl_t.append(s.now()), 100)

    def on_gstate(s, m):
        t = s.now()
        if s.gstate is not None and s.gstate != 'ok' and s.gstate_t is not None:
            s.gnot_ok_s += max(0.0, t - s.gstate_t)
        s.gstate, s.gstate_t = m.data, t
        s.gstates.add(m.data)

    def on_margin(s, m):
        s.margin = m.data
        s.margin_min = min(s.margin_min, m.data)

    def fp_extent(s):
        """published footprint (odom) -> robot-frame half extents (x, y) via the EKF yaw."""
        if s.fp is None or s.odom is None:
            return None
        x, y, yaw = s.pose()
        c, sn = math.cos(yaw), math.sin(yaw)
        pts = [(c * (p.x - x) + sn * (p.y - y), -sn * (p.x - x) + c * (p.y - y)) for p in s.fp.polygon.points]
        return [round(max(abs(p[0]) for p in pts), 3), round(min(p[1] for p in pts), 3), round(max(p[1] for p in pts), 3)]

    def on_cliff(s, m):
        s.cliff['msgs'] += 1
        if m.width:
            s.cliff['with_points'] += 1
            s.cliff['max_points'] = max(s.cliff['max_points'], m.width)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_for(s, sec, wall=None):
        """spin for sec SIM seconds, but never longer than wall seconds of wall clock (default 60 + 20 x sec, i.e.
        an RTF floor of ~0.05): a stalled /clock must not hang the test (11 Dec). Returns False on the wall limit."""
        t0, w0 = s.now(), time.time()
        wall = 60.0 + 20.0 * sec if wall is None else wall
        while s.now() - t0 < sec:
            if time.time() - w0 > wall:
                return False
            rclpy.spin_once(s, timeout_sec=0.05)
        return True

    def pose(s):
        p = s.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)


class NavNotUp(Exception):
    pass


def wall_wait(n, cond, wall):
    """spin until cond() or wall seconds of wall clock; returns cond()."""
    w0 = time.time()
    while not cond() and time.time() - w0 < wall:
        rclpy.spin_once(n, timeout_sec=0.05)
    return cond()


def main():
    rep = dict(mode=MODE, goals=[])
    rclpy.init()
    n = T()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'] + LOC_ARGS,
                'localization')
    if LOC_ARGS:
        rep['loc_args'] = LOC_ARGS
    extra = []
    if MODE in ('rubicon', 'yosemite'):
        rough = os.path.join(LOGS, f'rough_params_{TAG}.yaml')
        subprocess.run([sys.executable, os.path.join(HERE, 'make_rough_params.py'), rough], check=True)
        extra = ['slam:=false', f'params_file:={rough}']
        tfp = start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'map',
                     '--child-frame-id', 'odom', '--ros-args', '-p', 'use_sim_time:=true'], 'maptf')
    nav_cmd = ['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true'] + extra + NAV_ARGS
    nav = start(nav_cmd, 'nav')
    try:
        # Bring-up (11 Dec, gate_rubicon1_motor): under heavy CPU load the container's load_node response can be lost
        # ("failed to send response to /nav2_container/_container/load_node (timeout)") and launch waits forever, so
        # Nav2 never comes up. Wait BRINGUP_WALL wall s; if the action server is not ready, relaunch nav once
        # (first log kept as nav_<TAG>_try1.log); still not up -> REPORT with up.action=false + 'nav2_not_up', no goals.
        bringup = float(os.environ.get('BRINGUP_WALL', 300))
        ready = lambda: n.odom is not None and n.ac.server_is_ready()  # noqa: E731
        up = wall_wait(n, ready, bringup)
        rep['up'] = dict(odom=n.odom is not None, action=n.ac.server_is_ready(), attempts=1)
        if not up:
            print('NAV2_NOT_UP attempt 1: relaunching nav', flush=True)
            stop(nav)
            lg = os.path.join(LOGS, f'nav_{TAG}.log')
            if os.path.exists(lg):
                os.replace(lg, os.path.join(LOGS, f'nav_{TAG}_try1.log'))
            nav = start(nav_cmd, 'nav')
            up = wall_wait(n, ready, bringup)
            rep['up'] = dict(odom=n.odom is not None, action=n.ac.server_is_ready(), attempts=2)
        if not up:
            rep['note'] = 'nav2_not_up'
            print('NAV2_NOT_UP ' + json.dumps(rep['up']), flush=True)
            raise NavNotUp()
        ts0, tw0 = n.now(), time.time()
        n.spin_for(5.0)            # map, costmaps
        rep['rtf_settle'] = round((n.now() - ts0) / max(time.time() - tw0, 1e-3), 3)
        goals = GOALS
        if rep['rtf_settle'] < MIN_RTF:
            goals = []
            rep['stopped_slow_sim'] = dict(after_goal=0, rtf=rep['rtf_settle'], min_rtf=round(MIN_RTF, 3),
                                           note='sim real-time factor too low for valid navigation data (pre-check)')
            print('SLOW_SIM ' + json.dumps(rep['stopped_slow_sim']), flush=True)
        if FOOTPRINT_TEST:
            ft = dict(before=n.fp_extent())
            for w in (0.08, -0.10, 0.0):
                t0, wf = n.now(), time.time()
                while n.now() - t0 < 8.0 and time.time() - wf < 200.0:
                    n.pub_w.publish(Float64(data=w))
                    n.spin_for(0.5)
                ft[f'cmd_{w:+.2f}'] = n.fp_extent()
            rep['footprint_test'] = ft
            print('FOOTPRINT ' + json.dumps(ft), flush=True)
        g0 = gt()
        o0 = n.pose()
        rep['start_gt'] = g0
        rep['start_odom'] = [round(v, 4) for v in o0]
        # map(=odom) <-> world anchored at the goal-phase start: EKF pose o0 <-> GT pose g0 (11 Dec: goals used to
        # assume the EKF read exactly (0,0,0) here; any spawn-settle/footprint-test drift then shifted every goal)
        dyaw = wrap(o0[2] - g0['yaw'])
        c0, s0 = math.cos(dyaw), math.sin(dyaw)

        def w2m(x, y):                       # world point -> map
            dx, dy = x - g0['x'], y - g0['y']
            return o0[0] + c0 * dx - s0 * dy, o0[1] + s0 * dx + c0 * dy

        def m2w(x, y):                       # map offset from o0 -> world point
            return g0['x'] + c0 * x + s0 * y, g0['y'] - s0 * x + c0 * y

        pfiles = ([rough] if MODE in ('rubicon', 'yosemite') else []) + [os.path.expanduser(
            '~/ros2_ws/install/masqiller_navigation/share/masqiller_navigation/config/nav2_params.yaml')]
        ctrl_hz = nominal_ctrl_hz(pfiles)
        rep['timing'] = dict(wall_mode='fixed' if FIXED_WALL else 'adaptive', goal_timeout_s=TIMEOUT,
                             wall_timeout_s=WALL_TIMEOUT, rtf_floor=None if FIXED_WALL else RTF_FLOOR,
                             wall_margin=WALL_MARGIN, clock_stall_wall_s=CLOCK_STALL_WALL,
                             outer_timeout_s=OUTER_TIMEOUT, ctrl_nominal_hz=ctrl_hz, keepup_min_frac=KEEPUP_MIN_FRAC)
        ltail = LogTail(os.path.join(LOGS, f'nav_{TAG}.log'))
        for wx, wy in goals:
            if DEADLINE is not None and DEADLINE - time.time() < MIN_GOAL_WALL:
                rep['stopped_deadline'] = dict(after_goal=len(rep['goals']), outer_timeout_s=OUTER_TIMEOUT,
                                               note='harness TEST_TIMEOUT near: no further goals (REPORT kept)')
                print('DEADLINE ' + json.dumps(rep['stopped_deadline']), flush=True)
                break
            mx, my = w2m(wx, wy)
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = n.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
            goal.pose.pose.orientation.w = 1.0           # face +x of the start frame
            n.cm.clear()
            n.margin_min = 90.0
            n.gnot_ok_s = 0.0; n.gstates = set([n.gstate]) if n.gstate else set(); n.gstate_t = n.now()
            n.cliff.update(msgs=0, with_points=0, max_points=0)
            wheel_min = 9.0
            n.ctrl_t.clear()
            ltail.mark()
            t0 = n.now(); w0 = time.time()
            fut = n.ac.send_goal_async(goal)
            if not wall_wait(n, fut.done, float(os.environ.get('ACCEPT_WALL', 60))):   # bounded (11 Dec)
                rec = dict(goal_world=[wx, wy], accepted=False, accept_timeout=True, valid=False,
                           invalid_reason=['accept_timeout'])
                rep['goals'].append(rec)
                print('GOAL ' + json.dumps(rec), flush=True)
                continue
            h = fut.result()
            rec = dict(goal_world=[wx, wy], accepted=bool(h and h.accepted))
            if not rec['accepted']:
                rep['goals'].append(rec)
                continue
            res = h.get_result_async()
            path, last, minclr, edge_min = 0.0, None, {}, 9.0
            last_sim, last_prog = n.now(), time.time()       # /clock stall watch
            while not res.done():
                rclpy.spin_once(n, timeout_sec=0.05)
                if n.now() > last_sim:
                    last_sim, last_prog = n.now(), time.time()
                x, y, yaw = n.pose()
                if last:
                    path += math.hypot(x - last[0], y - last[1])
                last = (x, y)
                # EKF odom pose -> world (odom = start frame; EKF and SLAM agree to cm on this world)
                wxr, wyr = m2w(x - o0[0], y - o0[1])
                wyaw = wrap(yaw - dyaw)
                for name, (cx, cy, r) in (POSTS.items() if FLAT else ()):
                    d = rect_dist(cx, cy, wxr, wyr, wyaw) - r
                    minclr[name] = min(minclr.get(name, 9.0), d)
                x0, x1, y0, y1 = BOXES['kerb_60mm'] if FLAT else (1e3, 1e3 + 1, 1e3, 1e3 + 1)
                corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
                # footprint-to-kerb: rectangle overlap check by sampling the kerb outline
                kd = min(rect_dist(px, py, wxr, wyr, wyaw) for px, py in corners +
                         [(x0 + (x1 - x0) * k / 6, y) for k in range(7) for y in (y0, y1)] +
                         [(x, y0 + (y1 - y0) * k / 20) for k in range(21) for x in (x0, x1)])
                minclr['kerb_60mm'] = min(minclr.get('kerb_60mm', 9.0), kd)
                if MODE == 'edge':
                    # platform top x -3.5..-1.5, y -1..1: how far the footprint corners are inside the edge
                    cc, ss = math.cos(wyaw), math.sin(wyaw)
                    for sx in (-1, 1):
                        for sy in (-1, 1):
                            px, py = wxr + cc * sx * HX - ss * sy * HY, wyr + ss * sx * HX + cc * sy * HY
                            edge_min = min(edge_min, px + 3.5, -1.5 - px, py + 1.0, 1.0 - py)
                            # wheel contact patch (module at x +-0.1403, y +-0.238, contact ~ under the axle)
                            qx = wxr + cc * sx * 0.1403 - ss * sy * 0.238
                            qy = wyr + ss * sx * 0.1403 + cc * sy * 0.238
                            wheel_min = min(wheel_min, qx + 3.5, -1.5 - qx, qy + 1.0, 1.0 - qy)
                if n.now() - t0 > TIMEOUT:
                    h.cancel_goal_async()
                    n.spin_for(2.0, wall=15.0)
                    rec['timeout'] = True
                    break
                why = wall_cancel(n.now() - t0, time.time() - w0, time.time() - last_prog, time.time(), DEADLINE)
                if why:
                    rec['wall_budget_s'] = round(wall_budget(n.now() - t0, time.time() - w0), 1)
                    h.cancel_goal_async()
                    w1 = time.time()
                    while time.time() - w1 < 5.0:
                        rclpy.spin_once(n, timeout_sec=0.05)
                    rec['wall_timeout'] = True                   # kept for old readers: cancelled on WALL time
                    rec['wall_cancel'] = why
                    n.get_logger().warning(f'goal {wx},{wy} cancelled on wall time: {why} '
                                           f'(sim {n.now() - t0:.1f} s, wall {time.time() - w0:.0f} s)')
                    break
            st = res.result().status if res.done() else None
            g = gt()
            gx, gy = g['x'], g['y']
            rec.update(status={GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                               GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(st, str(st)),
                       error_code=getattr(res.result().result, 'error_code', None) if res.done() else None,
                       time_s=round(n.now() - t0, 1), wall_s=round(time.time() - w0, 1),
                       rtf=round((n.now() - t0) / max(time.time() - w0, 1e-3), 3), path_m=round(path, 2),
                       final_gt=[round(gx, 3), round(gy, 3), round(g['z'], 3)],
                       final_err_m=round(math.hypot(gx - wx, gy - wy), 3),
                       min_clearance_m={k: round(v, 3) for k, v in minclr.items()},
                       collision_monitor_actions=len([a for a in n.cm if a != 0]))
            ox, oy, _ = n.pose()
            ewx, ewy = m2w(ox - o0[0], oy - o0[1])
            rec['ekf_err_m'] = round(math.hypot(ewx - gx, ewy - gy), 3)
            rec['ekf_to_goal_m'] = round(math.hypot(ox - mx, oy - my), 3)   # what Nav2's goal checker saw (map=odom)
            rec['final_roll_pitch_deg'] = [round(math.degrees(g['roll']), 1), round(math.degrees(g['pitch']), 1)]
            if n.margin is not None:
                rec['min_stability_margin_deg'] = round(n.margin_min, 2)
            if n.gstate is not None:
                if n.gstate != 'ok' and n.gstate_t is not None:      # close the open interval at goal end
                    n.gnot_ok_s += max(0.0, n.now() - n.gstate_t); n.gstate_t = n.now()
                rec['guard_not_ok_s'] = round(n.gnot_ok_s, 1)
                rec['guard_states'] = sorted(n.gstates)
            ku = keepup_stats(list(n.ctrl_t), ctrl_hz)
            lc = ltail.counts()
            if lc is not None:
                ku.update(lc)
            rec['keepup'] = ku
            rec['valid'], why = goal_validity(rec, ku)
            if why:
                rec['invalid_reason'] = why
            if MODE == 'edge':
                rec['min_footprint_inside_edge_m'] = round(edge_min, 3)
                rec['min_wheel_inside_edge_m'] = round(wheel_min, 3)
                rec['on_platform'] = g['z'] > 0.15
                rec['final_roll_pitch_deg'] = [round(math.degrees(g['roll']), 1), round(math.degrees(g['pitch']), 1)]
                rec['cliff_points'] = dict(n.cliff)
            rep['goals'].append(rec)
            print('GOAL ' + json.dumps(rec), flush=True)
            if rec.get('wall_cancel') == 'outer_deadline':
                rep['stopped_deadline'] = dict(after_goal=len(rep['goals']), outer_timeout_s=OUTER_TIMEOUT,
                                               note='harness TEST_TIMEOUT near: goal cancelled (invalid), no further goals')
                print('DEADLINE ' + json.dumps(rep['stopped_deadline']), flush=True)
                break
            if rec.get('wall_timeout') and (FIXED_WALL or SLOW_SIM_STOP or rec.get('wall_cancel') == 'clock_stall'):
                rep['stopped_slow_sim'] = dict(after_goal=len(rep['goals']), rtf=rec['rtf'], reason=rec['wall_cancel'],
                                               rtf_floor=None if FIXED_WALL else RTF_FLOOR,
                                               note='sim real-time factor too low for valid navigation data')
                print('SLOW_SIM ' + json.dumps(rep['stopped_slow_sim']), flush=True)
                break
            n.spin_for(1.0)
        ok = [g for g in rep['goals'] if g.get('status') == 'SUCCEEDED']
        gt_ok = [g for g in ok if g['final_err_m'] < 0.10]
        rep['summary'] = dict(sent=len(GOALS), attempted=len(rep['goals']), succeeded=len(ok), succeeded_gt_10cm=len(gt_ok),
                              total_time_s=round(sum(g.get('time_s', 0) for g in rep['goals']), 1),
                              mean_time_s=round(sum(g['time_s'] for g in ok) / len(ok), 1) if ok else None,
                              mean_final_err_ok_m=round(sum(g['final_err_m'] for g in ok) / len(ok), 3) if ok else None,
                              max_final_err_ok_m=max((g['final_err_m'] for g in ok), default=None),
                              min_kerb_clearance_m=min((g['min_clearance_m'].get('kerb_60mm', 9) for g in rep['goals']
                                                        if 'min_clearance_m' in g), default=None),
                              min_stability_margin_deg=min((g.get('min_stability_margin_deg', 90) for g in rep['goals']),
                                                           default=None),
                              final_ekf_err_m=rep['goals'][-1].get('ekf_err_m') if rep['goals'] else None)
        # validity (RTF fix): invalid goals are not navigation failures; a run is valid when every goal is valid and it
        # was not cut short by sim speed or the harness deadline
        bad = [i + 1 for i, g in enumerate(rep['goals']) if g.get('valid') is False]
        rtfs = [g['rtf'] for g in rep['goals'] if g.get('rtf') is not None]
        hzs = [g['keepup']['ctrl_hz'] for g in rep['goals'] if g.get('keepup', {}).get('ctrl_hz') is not None]
        rep['validity'] = dict(valid=not bad and 'stopped_slow_sim' not in rep and 'stopped_deadline' not in rep,
                               invalid_goals=bad, valid_goals=len(rep['goals']) - len(bad),
                               succeeded_valid=len([g for g in ok if g.get('valid', True)]),
                               # 12 Dec: ground-truth check of the successes (RT island 'SUCCEEDED' while metres off,
                               # RT_GATES_12DEC.md); 0.25 m allows SLAM / VO drift. Quote these next to succeeded_valid.
                               succeeded_valid_gt10=len([g for g in ok if g.get('valid', True) and g['final_err_m'] <= 0.10]),
                               succeeded_valid_gt25=len([g for g in ok if g.get('valid', True) and g['final_err_m'] <= 0.25]),
                               rtf_min=min(rtfs, default=None), rtf_max=max(rtfs, default=None),
                               ctrl_hz_min=min(hzs, default=None),
                               keepup_failed=[i + 1 for i, g in enumerate(rep['goals'])
                                              if g.get('keepup', {}).get('ok') is False])
        print('VALIDITY ' + json.dumps(rep['validity']), flush=True)
    except NavNotUp:
        pass
    finally:
        try:
            n.spin_for(0.5, wall=5.0)
        except Exception:
            pass
        stop(nav)
        stop(loc)
        if MODE in ('rubicon', 'yosemite'):
            stop(tfp)
    try:
        log = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', f'nav_{os.environ.get("TAG", "nav")}.log')).read()
        rep['log_counts'] = {k: log.count(k) for k in ('timed out', 'is_path_valid', 'Failed to create a plan',
                                                        'Planning algorithm', 'exceeded maximum', 'Collision Ahead',
                                                        'Control loop missed', 'Optimizer fail', 'terrain_layer',
                                                        'Failed to make progress', 'Soft reset triggered')}
    except OSError:
        pass
    print('REPORT ' + json.dumps(rep))


if __name__ == '__main__':
    main()
