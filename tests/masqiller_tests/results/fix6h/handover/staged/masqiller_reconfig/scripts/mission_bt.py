#!/usr/bin/env python3
"""mission_bt: behaviour tree tying navigation, reconfiguration and recovery together (roadmap D5).

Executor: bt_lite.py (py_trees is not installed). Ticked at `rate` Hz. Priority (re-checked every tick, higher
pre-empts lower):

  root (ReactiveFallback)
  1 safety          /safety/state reports an E-stop / stop          -> EStopHold: zero velocity, /hard_stop, policy hold
  2 margin_critical tip margin < margin_crit (latched until > +hyst) -> StopAndLower: stop, lift to 0, widen toward the
                                                                       worst side edge, wait for the margin
  3 failed          mission failed (extraction exhausted, impassable) -> hold still, report
  4 recovery        a wheel STUCK / HANGING (terrain_proprioception), two BLOCKED, or no progress while driven
                    -> Sequence(memory): Stop -> Classify -> Extract (Fallback over the RQ2 strategies that apply:
                       reverse, push_pull, unload_reverse, traction_vector) -> Resume (cautious: raised, slow)
                    stuck_escape:=true (default false) puts EscapeStuckWheel first in that Fallback for one-corner
                    classes (stuck_escape.py: lean -> tripod -> lift the stuck wheel out -> 3-wheel pull -> place)
                    rl_skills:=true (default false) puts RLSkill (rl_skill_runner: learned stuck_escape / ditch_cross /
                    slope_climb) FIRST in that Fallback; if it fails, the HeadingGuard escape and extractions run
                    escape_heading_guard (default true, 24 Dec Y3 fix): every extraction holds the heading it had
                    when the recovery began (stuck_escape.HeadingGuard); a heading trip fails that strategy and
                    leaves only lift + straight ones (unload_reverse, lift_forward); traction_vector (sideways pull)
                    only with a known corridor escape_lane_width wide enough to yaw in place
  5 wheel_fault     new entry on /fault/failed_wheels (fault_detector.py) -> EnterThreeWheel: stop, freeze width,
                    speed cap (driver fault_mode aware does the 3-wheel allocation; warned if it is not)
  6 goal_reached    -> Idle (SUCCESS)
  7 navigate (ReactiveSequence)
      PolicyAuto                        policy in auto, travel-heading hint
      terrain_gate (ReactiveFallback)   the policy's speed governor says "wait" for ...
         step_ahead  -> WaitForConfig('raise_for_step')    then cross (FollowPath at the step speed cap)
         side_slope  -> WaitForConfig('widen_and_lean')    then cross at <= 0.14 m/s so corner_leveler keeps leaning
         gap_ahead   -> WaitForConfig('narrow_for_gap')
         path_blocked -> BlockedStop: the policy's swept-corridor check (along the ACTUAL travel direction: reversing
                        and sideways too) sees a never-drivable obstacle obstacle_stop_m ahead: stop, no attempt;
                        mission failed 'path_blocked' after blocked_wait_s (obstacle_guard:=false: old behaviour)
                        rl_blocked_recover (default true, only with rl_skills; 25 Dec change_reasons/34): a block on a
                        NEW obstacle after a successful extraction (the next kerb after an RL steps_cross) starts a
                        recovery instead (trigger 'path_blocked', class blocked_front -> steps_cross); retried on that
                        obstacle within max_recoveries. Budget: max_recoveries is per obstacle (new_obstacle_m),
                        max_recoveries_total per mission (new_obstacle_m 0 = one mission-wide count, the old rule)
         impassable  -> Impassable: stop, re-check, then one cautious attempt (stuck detection is the backstop)
         clear       -> SUCCESS
      Navigate      backend 'follow' (pure pursuit on waypoints in odom; used in the sim evaluation) or 'nav2'
                    (NavigateToPose action, speed cap on /speed_limit; paused by cancelling while waiting)

Inputs : /safety/state (any message type: a 'state' / 'data' / 'level' field, or the type name, matched against
         estop_words), /stability/margin_deg, /reconfig/status (JSON), /terrain/wheel_states (JSON),
         /fault/failed_wheels, TF odom -> base_footprint, /bt/goal (String JSON {"waypoints": [[x, y], ...]})
Outputs: /cmd_vel (follow backend and all stops / recoveries), /reconfig/command (JSON), /reconfig/corner_override
         (Float64MultiArray, NaN = leveler keeps the corner), /hard_stop (Bool, only if estop_hard_stop),
         /speed_limit (nav2_msgs/SpeedLimit, nav2 backend), /bt/status (JSON: active branch, events)
"""
import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, Float64MultiArray, String
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import bt_lite as bt  # noqa: E402

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SIGNS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
NAN = float('nan')


def battery_dead(m):
    """BatteryState -> True when the pack is cut (power_supply_health DEAD). 25 Dec, change_reasons/24."""
    try:
        from sensor_msgs.msg import BatteryState
        return int(m.power_supply_health) == BatteryState.POWER_SUPPLY_HEALTH_DEAD
    except (AttributeError, ImportError, TypeError, ValueError):
        return False


# ====================================================================== leaves
class Leaf(bt.Action):
    def __init__(self, name, n):
        super().__init__(name)
        self.n = n                              # the ROS node (publishers, clock, state)

    def now(self):
        return self.n.t()


class EStopHold(Leaf):
    def on_start(self):
        self.n.event('estop', self.n.safety_state)
        self.n.policy({'mode': 'hold'})
        if self.n.estop_hard_stop:
            self.n.pub_hard.publish(Bool(data=True)); self.n.hard_sent = True

    def update(self):
        self.n.stop()
        return bt.RUNNING

    def on_stop(self, s):
        if self.n.hard_sent:
            self.n.pub_hard.publish(Bool(data=False)); self.n.hard_sent = False
        self.n.event('estop_released')


class StopAndLower(Leaf):
    def on_start(self):
        st = self.n.rstatus or {}
        w = (st.get('measured') or [0.0, 0.0])[0]
        self.n.event('margin_critical', round(self.n.margin, 1) if self.n.margin is not None else None)
        # lowest CoG; widen by 3 cm if a side edge is the worst one (the guard only allows widening now)
        self.widen = abs(self.n.roll_deg()) > abs(self.n.pitch_deg())
        self.cmd = {'mode': 'set', 'width': min(0.108, w + 0.03) if self.widen else w, 'height': 0.0}

    def update(self):
        self.n.stop()
        self.n.policy(self.cmd)
        return bt.RUNNING                        # pre-empted when the latched margin condition clears


class Hold(Leaf):
    def update(self):
        self.n.stop()
        return bt.RUNNING


class Idle(Leaf):
    def on_start(self):
        if not self.bb.get('goal_logged'):
            self.n.event('goal_reached')
            self.bb['goal_logged'] = True

    def update(self):
        self.n.stop()
        self.n.policy({'mode': 'auto'})
        return bt.SUCCESS


class StopRobot(Leaf):
    def __init__(self, name, n, settle=0.6):
        super().__init__(name, n)
        self.settle = settle

    def on_start(self):
        self.t0 = self.now()
        self.n.nav_pause()
        self.n.policy({'mode': 'hold'})

    def update(self):
        self.n.stop()
        return bt.SUCCESS if self.now() - self.t0 > self.settle else bt.RUNNING


class Classify(Leaf):
    """which corners are in trouble -> bb['stuck_class'], bb['stuck_corners'], bb['strategies'] (ordered)."""
    def update(self):
        bb = self.bb
        snap = bb.get('stuck_snapshot') or []
        idx = [i for i, s in enumerate(snap) if s in ('STUCK', 'HANGING', 'BLOCKED')]
        hanging = [i for i, s in enumerate(snap) if s == 'HANGING']
        blocked = [i for i, s in enumerate(snap) if s == 'BLOCKED']
        front = all(i in (0, 1) for i in idx) and idx
        if not idx and bb.get('stuck_trigger') == 'path_blocked':
            cls = 'blocked_front'           # rl_blocked_recover: the policy's block ahead (the next kerb), wheels OK
        elif not idx:
            cls = 'no_progress'
        elif len(hanging) == 1 and len(idx) <= 2:
            cls = 'corner_in_hole'
        elif front and len(blocked) >= 1 and not hanging:
            cls = 'blocked_front'           # a step / kerb or rock the front wheels cannot climb
        elif len(idx) >= 2 and (set(idx) in ({0, 1}, {2, 3})):
            cls = 'axle_in_ditch'
        else:
            cls = 'stuck_corner'
        order = self.n.strategy_table.get(cls, self.n.strategy_table['default'])
        bb.update(stuck_class=cls, stuck_corners=idx or [0], strategies=list(order),
                  recover_count=bb.get('recover_count', 0) + 1)
        if hasattr(self.n, 'obstacle_count'):
            self.n.obstacle_count(bb)       # per-obstacle budget (change_reasons/34)
        self.n.event('classify', dict(cls=cls, corners=[CORNERS[i] for i in idx], states=snap, strategies=order))
        return bt.SUCCESS


class Extract(Leaf):
    """one RQ2 extraction behaviour; FAILURE at once if the classifier did not list it, or after its budget.
    reverse          back out along the reverse of the last travel direction (RQ2 S0r: 1/1 in the C8 pit, ideal motor)
    push_pull        1.2 s back / 0.8 s forward rocking (RQ2 S1: 1/1 in the C8 pit)
    unload_reverse   trapped corner(s) lift 0, the others 80 mm, then reverse (RQ2 S2b)
    traction_vector  trapped corner unloaded, all modules steered to pull away from it through the body centre (S3)
    lift_forward     unload posture as unload_reverse, then straight FORWARD along the travel direction (wheel carried
                     over the trap; 24 Dec, the straight fallback after a heading trip)
    Heading guard (escape_heading_guard, 24 Dec Yosemite Y3: rear wheels hooked on 90 mm rocks, the open-loop
    'reverse' yawed the body 1 -> 49 deg in 2 s, parked at 63 deg in a 1.45 m lane): wz holds the heading the robot had
    when the recovery began; a heading trip (error or uncommanded yaw rate) stops this strategy and only lift +
    straight strategies remain; the sideways traction_vector needs a known corridor wide enough to yaw in place.
    Success: no wheel STUCK / HANGING / BLOCKED for clear_s, and the body moved >= min_move m."""
    BUDGET = dict(reverse=5.0, push_pull=10.0, unload_reverse=14.0, traction_vector=14.0, lift_forward=14.0)
    STRAIGHT_LIFT = ('unload_reverse', 'lift_forward')     # what may still run after a heading trip

    def __init__(self, name, n, strategy):
        super().__init__(name, n)
        self.s = strategy

    def on_start(self):
        self.t0 = self.now()
        self.p0 = self.n.xy()
        self.clear_since = None
        self.applicable = self.s in (self.bb.get('strategies') or [])
        self.hg = self.n.extract_heading_guard(self.bb) if self.applicable else None
        if self.applicable:
            why = self.n.extract_skip_reason(self.s, self.bb)
            if why:
                self.applicable = False
                self.n.event('extract_skip', dict(strategy=self.s, why=why))
        if self.applicable:
            self.n.event('extract_start', self.s)

    def update(self):
        if not self.applicable:
            return bt.FAILURE
        n, t = self.n, self.now() - self.t0
        if t > self.BUDGET[self.s]:
            n.event('extract_fail', self.s)
            n.override(None)
            n.stop()
            return bt.FAILURE
        back = n.last_dir + math.pi                    # odom-frame direction out of the trap
        V = n.v_extract
        wz = 0.0
        if self.hg is not None:
            wz = self.hg.step(self.now(), n.yaw())
            if self.hg.tripped:                        # the body rotates: stop pushing, lift + straight only from now
                self.bb['heading_tripped'] = True
                n.event('heading_trip', dict(strategy=self.s, why=self.hg.reason,
                                             err_deg=round(math.degrees(self.hg.err), 1)))
                n.override(None)
                n.stop()
                return bt.FAILURE
        if self.s == 'lift_forward' and n.blocked_toward(n.last_dir):
            n.event('extract_blocked', dict(strategy=self.s, clear=(n.rstatus or {}).get('clear')))
            n.override(None)
            n.stop()
            return bt.FAILURE
        if self.s in ('reverse', 'push_pull', 'unload_reverse') and n.blocked_toward(back):
            n.event('extract_blocked', dict(strategy=self.s, clear=(n.rstatus or {}).get('clear')))
            n.override(None)
            n.stop()
            return bt.FAILURE                          # never back out into an obstacle the map shows
        tr = self.bb.get('stuck_corners', [0])
        lifts = None
        if self.s == 'reverse':
            n.drive_dir(back, V, wz)
        elif self.s == 'push_pull':
            ph = t % 2.0
            n.drive_dir(back if ph < 1.2 else back + math.pi, V, wz)
        else:
            lifts = [0.0 if i in tr else 0.08 for i in range(4)]
            ready = t > 5.0 or all(abs(n.lift(i) - lifts[i]) < 0.008 for i in range(4))
            if not ready:
                n.stop()
            elif self.s == 'unload_reverse':
                n.drive_dir(back, V, wz)
            elif self.s == 'lift_forward':
                n.drive_dir(n.last_dir, V, wz)
            else:
                sx = sum(SIGNS[i][0] for i in tr) / len(tr)
                sy = sum(SIGNS[i][1] for i in tr) / len(tr)
                body = math.atan2(-sy * 0.238, -sx * 0.1403) if (sx or sy) else math.pi
                n.drive_dir(n.yaw() + body, V, wz)
        n.override(lifts)
        # success test
        moved = math.dist(n.xy(), self.p0) if self.p0 and n.xy() else 0.0
        bad = any(s in ('STUCK', 'HANGING', 'BLOCKED') for s in n.wheel_states())
        if not bad and moved >= n.min_move:
            self.clear_since = self.clear_since or self.now()
            if self.now() - self.clear_since > n.clear_s:
                n.event('extract_ok', dict(strategy=self.s, t=round(t, 2), moved=round(moved, 3)))
                self.bb['last_extract'] = self.s
                return bt.SUCCESS
        else:
            self.clear_since = None
        return bt.RUNNING

    def on_stop(self, s):
        self.n.override(None)
        if s is None:
            self.n.stop()


class EscapeStuckWheel(Leaf):
    """coordinated one-wheel escape (stuck_escape.EscapeCore); only with the parameter stuck_escape (default false).
    Applies to one-corner classes; the corner is the classifier's, else the lowest corner from IMU attitude + legs.
    SUCCESS when the core placed the wheel back on the plane of the other three, FAILURE (-> the RQ2 strategies)
    otherwise. Lifts through /reconfig/corner_override (lift_arbiter), motion through /cmd_vel like Extract."""
    def on_start(self):
        import stuck_escape as se
        n, bb = self.n, self.bb
        tr = bb.get('stuck_corners') or []
        self.core = None
        if bb.get('stuck_class') not in n.escape_classes:
            return
        c, depth = se.low_corner(n.js, *n.rp)
        if len(tr) == 1:
            c = tr[0]
        elif len(tr) > 1 or depth < n.escape_depth_min:
            return
        a = n.last_dir - n.yaw()
        cls = se.SelectCore if n.escape_mode == 'select' else se.EscapeCore   # select: roll probe, then lift
        prm = dict(n.escape_params)
        prm.setdefault('lane_width', n.escape_lane_width or None)            # unknown -> straight exits only
        if n.heading_guard_on:
            n.extract_heading_guard(bb)                                       # sets bb['heading0'] for this recovery
        self.core = cls(c, (math.cos(a), math.sin(a)), None, prm, log=lambda s: n.event('escape', s))
        n.event('escape_start', dict(corner=CORNERS[c], depth=round(depth, 3)))

    def update(self):
        n = self.n
        if self.core is None:
            return bt.FAILURE
        p = n.xy()
        if p is None:
            n.stop(); return bt.RUNNING
        out = self.core.step(self.now(), p, n.yaw(), n.rp[0], n.rp[1], n.js, n.motor_state)
        if self.core.done:
            n.event('escape_ok' if self.core.ok else 'escape_fail', self.core.reason)
            if not self.core.ok and str(self.core.reason).startswith('heading not held'):
                self.bb['heading_tripped'] = True
            n.override(None); n.stop()
            if self.core.ok:
                self.bb['last_extract'] = 'stuck_escape'
                return bt.SUCCESS
            return bt.FAILURE
        n.send(*out['twist'])
        n.override(out['lifts'])
        return bt.RUNNING

    def on_stop(self, s):
        self.n.override(None)
        if s is None:
            self.n.stop()


class RLSkill(Leaf):
    """learned skill through rl_skill_runner (opt-in: rl_skills, default false; 24 Dec RL bridge).
    skill None = chosen at start: 'slope_climb' when pitched >= rl_slope_deg, else rl_skill_for_class[stuck_class]
    (stuck_escape / ditch_cross ...). It records the recovery heading first (HeadingGuard heading0), so the guarded
    extractions that follow it in the Fallback hold the heading the robot had when the recovery began.
    Publishes /rl_skill/request and follows /rl_skill/status: RUNNING while the runner drives (no /cmd_vel from here),
    SUCCESS / FAILURE as the runner reports; no runner answer in 3 s, rl_max_s, unknown skill / no npz, a safety
    hand-back -> FAILURE, so the scripted HeadingGuard escape runs next. Halted -> cancel request."""
    def __init__(self, name, n, skill=None):
        super().__init__(name, n)
        self.skill = skill

    def on_start(self):
        n, bb = self.n, self.bb
        if n.heading_guard_on:
            n.extract_heading_guard(bb)
        cls = bb.get('stuck_class') or 'default'
        self.sk = self.skill or ('slope_climb' if abs(n.pitch_deg()) >= n.rl_slope_deg
                                 else n.rl_skill_for_class.get(cls, n.rl_skill_for_class.get('default')))
        self.t0 = self.now()
        if not self.sk:
            self.sk = None
            return
        params = dict(n.rl_params.get(self.sk, {}))
        tr = bb.get('stuck_corners') or []
        if self.sk == 'stuck_escape' and len(tr) == 1:
            params.setdefault('corner', int(tr[0]))
        if self.sk in ('ditch_cross', 'steps_cross'):
            params.setdefault('axis_yaw', float(n.last_dir))           # goal ahead along the travel direction
        bb['rl_running'] = self.sk
        n.rl_status = None
        n.pub_rl.publish(String(data=json.dumps(dict(skill=self.sk, params=params))))
        n.event('rl_skill_start', dict(skill=self.sk, cls=cls, params=params))

    def update(self):
        if self.sk is None:
            return bt.FAILURE                                          # no learned skill for this class
        n, t = self.n, self.now() - self.t0
        s = n.rl_status or {}
        if s.get('skill') == self.sk and s.get('t', -1) >= self.t0 - 0.05:
            if s.get('state') == 'succeeded':
                return self.end('rl_skill_ok', s, bt.SUCCESS)
            if s.get('state') == 'failed':
                return self.end('rl_skill_fail', s, bt.FAILURE)
        elif t > 3.0:
            return self.end('rl_skill_fail', dict(reason='no_runner_status'), bt.FAILURE)
        if t > n.rl_max_s:
            n.pub_rl.publish(String(data=json.dumps(dict(cancel=True))))
            return self.end('rl_skill_fail', dict(reason='bt_timeout'), bt.FAILURE)
        return bt.RUNNING

    def end(self, kind, s, res):
        self.n.event(kind, dict(skill=self.sk, reason=s.get('reason'), elapsed=s.get('elapsed')))
        self.bb['rl_running'] = None
        self.bb['rl_cooldown_until'] = self.now() + self.n.rl_cooldown_s
        if res == bt.SUCCESS:
            self.bb['last_extract'] = 'rl_' + self.sk
        self.n.override(None)
        self.n.stop()
        return res

    def on_stop(self, s):
        if s is None and self.bb.get('rl_running'):
            self.n.pub_rl.publish(String(data=json.dumps(dict(cancel=True))))
            self.bb['rl_running'] = None
            self.n.override(None)
            self.n.stop()


class Resume(Leaf):
    def update(self):
        bb = self.bb
        bb['recovering'] = False
        bb['cautious_until'] = self.now() + self.n.cautious_s
        n = self.n
        n.prog = []    # the extraction's reverse samples must not enter the no-progress window (see nav_resume)
        bb['recover_ok'] = True        # this recovery succeeded (the next one's new-obstacle test, change_reasons/34)
        # max_recoveries per obstacle (obstacle_n; without the per-obstacle count: the mission-wide recover_count)
        if bb.get('obstacle_n', bb.get('recover_count', 0)) > n.max_recoveries:
            bb['failed'] = 'too_many_recoveries'
            n.event('mission_failed', bb['failed'])
        elif bb.get('recover_count', 0) > getattr(n, 'max_recoveries_total', float('inf')):
            bb['failed'] = 'too_many_recoveries_total'
            n.event('mission_failed', bb['failed'])
        n.policy({'mode': 'auto'})
        n.event('resume', dict(cautious_s=n.cautious_s))
        return bt.SUCCESS


class RecoveryFailed(Leaf):
    def update(self):
        self.bb['failed'] = 'extraction_exhausted'
        self.bb['recovering'] = False
        self.n.event('mission_failed', self.bb['failed'])
        return bt.FAILURE


class EnterThreeWheel(Leaf):
    def on_start(self):
        self.t0 = self.now()
        self.n.nav_pause()
        self.fut = self.n.query_fault_mode()       # asynchronous: the answer is read after the 1 s stop

    def update(self):
        n = self.n
        n.stop()
        if self.now() - self.t0 < 1.0:
            return bt.RUNNING
        spec = n.failed_wheels
        aware = False
        try:
            r = self.fut.result() if self.fut is not None and self.fut.done() else None
            aware = bool(r and r.values and r.values[0].string_value == 'aware')
        except Exception:  # noqa: BLE001
            pass
        self.bb['fault_cap'] = (0.15 if 'locked' in spec else 0.20) if aware else 0.10
        self.bb['fault_ack'] = spec
        n.event('wheel_fault', dict(spec=spec, driver_aware=aware, speed_cap=self.bb['fault_cap']))
        if not aware:
            n.get_logger().warning('wheel fault reported but swerve_driver is not in fault_mode aware: '
                                   'the 3-wheel allocation is not active (launch the driver with fault_mode:=aware)')
        return bt.SUCCESS


class PolicyAuto(Leaf):
    def update(self):
        n = self.n
        cmd = {'mode': 'auto', 'heading': n.path_heading()}
        if self.bb.get('fault_ack'):
            cmd['freeze_width'] = True           # never drag a dead wheel sideways with the width mechanism
        n.policy(cmd)
        return bt.SUCCESS


class WaitForConfig(Leaf):
    """robot stopped while the policy reaches the configuration it needs before the feature ahead."""
    def __init__(self, name, n, flow):
        super().__init__(name, n)
        self.flow = flow

    def on_start(self):
        self.t0 = self.now()
        self.n.nav_pause()
        st = self.n.rstatus or {}
        self.n.event('wait_config', dict(flow=self.flow, target=[st.get('width'), st.get('height')],
                                          measured=st.get('measured'), reasons=st.get('reasons')))

    def update(self):
        self.n.stop()
        if self.now() - self.t0 > self.n.max_wait:  # e.g. the guard refuses to narrow at low margin: go on slowly
            self.bb['ignore_wait_until'] = self.now() + self.n.attempt_s
            self.n.event('wait_timeout', dict(flow=self.flow, status=(self.n.rstatus or {}).get('reasons')))
            return bt.SUCCESS
        return bt.RUNNING                        # pre-empted when the policy lifts the wait

    def on_stop(self, s):
        self.n.event('config_done', dict(flow=self.flow, waited=round(self.now() - self.t0, 2)))


class Impassable(Leaf):
    """policy flags something it cannot configure for (step too high, gap too narrow, ditch wider than the wheelbase,
    climb above the motor limit): stop, let the map firm up, then allow one cautious attempt (stuck detection and
    recovery are the backstop; with Nav2 this is where a replan would go)."""
    def on_start(self):
        self.t0 = self.now()
        self.n.nav_pause()
        self.n.event('impassable', (self.n.rstatus or {}).get('flags'))

    def update(self):
        self.n.stop()
        if self.now() - self.t0 > self.n.impassable_wait:
            self.bb['attempt_until'] = self.now() + self.n.attempt_s
            self.n.event('attempt', (self.n.rstatus or {}).get('flags'))
            return bt.SUCCESS
        return bt.RUNNING


class BlockedStop(Leaf):
    """never-drivable obstacle in the swept corridor along the travel direction (reconfig_policy path_clearance):
    stop and wait (a person / object may move away); after blocked_wait_s the mission fails ('path_blocked') so a
    planner can choose another route. Unlike Impassable there is no cautious attempt: it would drive into it."""
    def on_start(self):
        self.t0 = self.now()
        self.n.nav_pause()
        self.n.event('path_blocked', (self.n.rstatus or {}).get('clear'))

    def update(self):
        self.n.stop()
        if self.n.blocked_wait > 0 and self.now() - self.t0 > self.n.blocked_wait:
            self.bb['failed'] = 'path_blocked'
            self.n.event('mission_failed', 'path_blocked')
        return bt.RUNNING


class Navigate(Leaf):
    def on_start(self):
        self.n.nav_resume()

    def update(self):
        return self.n.nav_step()

    def on_stop(self, s):
        if s is None:
            self.n.nav_pause()


# ====================================================================== node
class MissionBT(Node):
    def __init__(self):
        super().__init__('mission_bt')
        P = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
        self.rate = P('rate', 10.0)
        self.backend = P('backend', 'follow')                    # follow | nav2
        self.v_nominal = P('v_nominal', 0.20)
        self.lookahead = P('lookahead', 0.4)
        self.goal_tol = P('goal_tolerance', 0.12)
        self.k_yaw = P('k_yaw', 1.0)
        self.hold_heading = P('hold_heading', True)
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
        self.margin_crit = P('margin_crit', 8.0)
        self.margin_hyst = P('margin_hysteresis', 4.0)
        self.estop_words = [w.lower() for w in P('estop_words', ['estop', 'e_stop', 'e-stop', 'emergency', 'stop',
                                                                  'fault', 'critical'])]
        self.safety_ok_words = [w.lower() for w in P('safety_ok_words', ['ok', 'normal', 'nominal', 'run', 'running',
                                                                          'warn', 'warning', 'limit', 'derate'])]
        self.estop_hard_stop = P('estop_hard_stop', True)
        self.no_progress_s = P('no_progress_s', 4.0)
        self.no_progress_m = P('no_progress_m', 0.04)
        self.blocked_s = P('blocked_s', 0.6)
        self.v_extract = P('v_extract', 0.2)
        self.min_move = P('extract_min_move', 0.12)
        self.clear_s = P('extract_clear_s', 0.8)
        self.cautious_s = P('cautious_s', 8.0)
        self.v_cautious = P('v_cautious', 0.10)
        self.max_recoveries = P('max_recoveries', 4)             # per obstacle (see new_obstacle_m)
        # 25 Dec (change_reasons/34, Yosemite kerbs 40/60/80 mm): every recovery, RL successes included, counted in one
        # mission-wide recover_count, so crossing kerb 1 and 2 used the budget kerb 3 needed. A recovery that starts
        # >= new_obstacle_m ahead (along the previous recovery's travel direction) of where the previous, successful,
        # one began is on a NEW obstacle: its count restarts. max_recoveries_total caps the whole mission.
        # new_obstacle_m <= 0: one mission-wide count (the old rule).
        self.new_obstacle_m = P('new_obstacle_m', 0.5)
        self.max_recoveries_total = P('max_recoveries_total', 12)
        self.impassable_wait = P('impassable_wait_s', 2.0)
        self.attempt_s = P('attempt_s', 12.0)
        self.max_wait = P('max_wait_s', 30.0)
        self.v_attempt = P('v_attempt', 0.10)
        self.use_policy_speed = P('use_policy_speed', True)
        self.react_wait = P('react_to_policy_wait', True)        # explicit wait branches (else only the speed cap)
        # direction-aware obstacle guard (24 Dec): stop for reconfig_policy's 'path_blocked' when its check was made
        # along our travel direction (status heading within blocked_heading_tol)
        self.obstacle_guard = P('obstacle_guard', True)
        self.blocked_wait = P('blocked_wait_s', 20.0)
        self.blocked_tol = P('blocked_heading_tol', 0.6)
        self.strategy_table = json.loads(P('strategy_table', json.dumps({
            'corner_in_hole': ['reverse', 'push_pull', 'unload_reverse', 'traction_vector', 'lift_forward'],
            'stuck_corner': ['reverse', 'push_pull', 'unload_reverse', 'traction_vector', 'lift_forward'],
            'axle_in_ditch': ['reverse', 'push_pull', 'unload_reverse', 'lift_forward'],
            'blocked_front': ['reverse'],
            'no_progress': ['reverse', 'push_pull'],
            'default': ['reverse', 'push_pull', 'unload_reverse']})))
        self.stuck_escape_setup(P)
        self.heading_guard_setup(P)
        self.rl_skills_setup(P)
        self.waypoints = [tuple(map(float, p.split(','))) for p in P('waypoints', ['']) if p]
        # state
        self.margin = None; self.margin_latched = False; self.t_margin_ok = None
        self.rstatus = None; self.ws = None; self.failed_wheels = ''
        self.safety_state = None; self.estop = False
        self.rp = (0.0, 0.0); self.js = {}
        self.wp_i = 0; self.last_dir = 0.0; self.nav_active = False
        self.hard_sent = False
        self.events = []
        self.prog = []                           # (t, x, y, commanded speed)
        self.t_blocked = None
        self.goal_handle = None
        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=5))
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.pub_cmd = self.create_publisher(Twist, P('cmd_topic', '/cmd_vel'), 10)
        self.pub_pol = self.create_publisher(String, '/reconfig/command', 10)
        self.pub_ovr = self.create_publisher(Float64MultiArray, '/reconfig/corner_override', 10)
        self.pub_hard = self.create_publisher(Bool, '/hard_stop', 10)
        self.pub_st = self.create_publisher(String, '/bt/status', 10)
        self.create_subscription(Float64, '/stability/margin_deg', self.on_margin, 10)
        self.create_subscription(String, '/reconfig/status', self.on_rstatus, 10)
        self.create_subscription(String, '/terrain/wheel_states', self.on_ws, 10)
        self.create_subscription(String, '/fault/failed_wheels', lambda m: setattr(self, 'failed_wheels', m.data), 10)
        self.create_subscription(String, '/bt/goal', self.on_goal, 10)
        from sensor_msgs.msg import Imu, JointState
        self.create_subscription(Imu, P('imu_topic', '/imu/data'), self.on_imu, 20)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.safety_topic = P('safety_topic', '/safety/state')
        # 25 Dec (change_reasons/24): pack cut (BMS / LV latch). sensor_msgs/BatteryState power_supply_health DEAD (the
        # sim motor_model sets it when its BMS latches) -> the safety branch: zero velocity, /hard_stop, policy hold,
        # no recovery attempts against motors that have no power. '' = off.
        self.power_cut = False
        bat_topic = P('battery_topic', '/battery_state')
        if bat_topic:
            from sensor_msgs.msg import BatteryState
            self.create_subscription(BatteryState, bat_topic, self.on_battery, 10)
        self.safety_sub = None
        self.create_timer(1.0, self.attach_safety)
        if self.backend == 'nav2':
            self.setup_nav2()
        self.bb = {}
        self.tree = bt.Tree(self.build(), self.bb)
        self.last_branch = None
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f'mission_bt: backend {self.backend}, {len(self.waypoints)} waypoints')

    # ------------------------------------------------------------------ tree
    def build(self):
        C = bt.Condition
        recovery = bt.Sequence('recover', [
            StopRobot('stop', self), Classify('classify', self),
            bt.Fallback('extract', self.rl_leaves() + self.stuck_escape_leaves() + [Extract(f'extract_{s}', self, s)
                                    for s in ('reverse', 'push_pull', 'unload_reverse', 'traction_vector',
                                              'lift_forward')]
                        + [RecoveryFailed('extraction_exhausted', self)]),
            Resume('resume', self)])
        caps = lambda bb: set((self.rstatus or {}).get('caps') or [])  # noqa: E731
        flags = lambda bb: set((self.rstatus or {}).get('flags') or [])  # noqa: E731
        wait = lambda kinds: (lambda bb: self.react_wait and self.t() > bb.get('ignore_wait_until', -1)  # noqa: E731
                              and bool(caps(bb) & {'wait_' + k for k in kinds}))
        impass = {'step_too_high', 'gap_too_narrow', 'ditch_wide', 'climb_limited', 'no_go_ahead',
                  'veg_motor_limited',   # wheels stalled at the torque limit in vegetation (grass fix)
                  'config_stalled'}      # policy speed cap 0 for zero_cap_s with no BT stop (slope deadlock fix)
        terrain = bt.ReactiveFallback('terrain_gate', [
            bt.ReactiveSequence('step_ahead', [C('step_or_rough_wait', wait(('step_up', 'step_down', 'rough', 'ditch'))),
                                               WaitForConfig('raise_then_cross', self, 'raise_for_step')]),
            bt.ReactiveSequence('side_slope', [C('side_slope_wait', wait(('side_slope', 'roll'))),
                                               WaitForConfig('widen_and_lean', self, 'widen_and_lean')]),
            bt.ReactiveSequence('gap_ahead', [C('gap_wait', wait(('gap',))),
                                              WaitForConfig('narrow_for_gap', self, 'narrow_for_gap')]),
            bt.ReactiveSequence('path_blocked', [
                C('blocked_ahead', lambda bb: self.blocked_toward(self.path_heading())),
                BlockedStop('blocked_stop', self)]),
            *self.rl_slope_branch(flags),
            bt.ReactiveSequence('impassable', [
                C('impassable_flag', lambda bb: bool(flags(bb) & impass) and self.t() > bb.get('attempt_until', -1)),
                Impassable('impassable_stop', self)]),
            C('clear', lambda bb: True)])
        return bt.ReactiveFallback('root', [
            bt.ReactiveSequence('safety', [C('estop_active', lambda bb: self.estop or self.power_cut),
                                           EStopHold('estop_hold', self)]),
            bt.ReactiveSequence('margin_critical', [C('margin_low', lambda bb: self.margin_check()),
                                                    StopAndLower('stop_and_lower', self)]),
            bt.ReactiveSequence('failed', [C('mission_failed', lambda bb: bool(bb.get('failed'))), Hold('hold', self)]),
            bt.ReactiveSequence('recovery', [C('stuck', lambda bb: self.stuck_check()), recovery]),
            bt.ReactiveSequence('wheel_fault', [C('new_fault', lambda bb: bool(self.failed_wheels)
                                                  and self.failed_wheels != bb.get('fault_ack')),
                                                EnterThreeWheel('enter_three_wheel', self)]),
            bt.ReactiveSequence('goal', [C('goal_reached', lambda bb: self.goal_reached()), Idle('idle', self)]),
            bt.ReactiveSequence('navigate', [PolicyAuto('policy_auto', self), terrain, Navigate('navigate', self)]),
        ])

    # ------------------------------------------------------------------ stuck-wheel escape (opt-in, 24 Dec)
    def stuck_escape_setup(self, P):
        """parameters of the coordinated one-wheel escape; stuck_escape false (default) = nothing changes."""
        self.stuck_escape = P('stuck_escape', False)
        self.motor_state = None
        if not self.stuck_escape:
            return
        self.escape_classes = list(P('escape_classes', ['corner_in_hole', 'stuck_corner', 'no_progress']))
        self.escape_depth_min = P('escape_depth_min', 0.015)
        self.escape_mode = P('escape_mode', 'select')                # select (roll probe, then lift) | lift
        self.escape_params = json.loads(P('escape_params', '{}'))   # overrides of stuck_escape.DEFAULTS
        self.create_subscription(String, P('motor_state_topic', '/motor_model/state'), self.on_motor_state, 10)
        self.get_logger().info('stuck_escape on: EscapeStuckWheel first in the extraction fallback')

    def heading_guard_setup(self, P):
        """Y3 fix (24 Dec): heading guard for every extraction / escape + the lane-room rule for sideways strategies."""
        self.heading_guard_on = P('escape_heading_guard', True)
        self.escape_lane_width = P('escape_lane_width', 0.0)        # m free corridor across the body; 0 = unknown
        self.heading_guard_params = json.loads(P('escape_guard', '{}'))   # overrides of HeadingGuard (trip_deg ...)

    def extract_heading_guard(self, bb):
        """a HeadingGuard toward the heading the robot had when this recovery began (None if disabled)."""
        if not self.heading_guard_on:
            return None
        import stuck_escape as se
        rc = bb.get('recover_count')
        if bb.get('heading0_rc') != rc or bb.get('heading0') is None:
            bb['heading0'], bb['heading0_rc'] = self.yaw(), rc
            bb['heading_tripped'] = False
        g = dict(se.DEFAULTS['guard']); g.update(self.heading_guard_params)
        if bb.get('heading_tripped'):
            g['wz_max'] = min(g.get('wz_max', 0.3), 0.15)             # after a trip: correct back slowly
        return se.HeadingGuard(bb['heading0'], **g)

    def extract_skip_reason(self, strategy, bb):
        """None, or why this extraction must not run: after a heading trip only lift + straight strategies; the
        sideways traction_vector only in a known corridor wide enough to yaw in place."""
        if not self.heading_guard_on:
            return None
        import stuck_escape as se
        if bb.get('heading_tripped') and strategy not in Extract.STRAIGHT_LIFT:
            return 'heading_tripped'
        if strategy == 'traction_vector' and not se.turn_room_ok(self.escape_lane_width):
            return 'lane_narrow_or_unknown'
        return None

    def on_motor_state(self, m):
        try:
            self.motor_state = json.loads(m.data)
        except ValueError:
            pass

    def stuck_escape_leaves(self):
        return [EscapeStuckWheel('escape_stuck_wheel', self)] if self.stuck_escape else []

    # ------------------------------------------------------------------ RL skills (opt-in, 24 Dec RL bridge)
    def rl_skills_setup(self, P):
        """rl_skills false (default) = the tree is unchanged. true: RLSkill FIRST in the extraction fallback (the
        HeadingGuard escape / guarded extractions run if it fails) and a terrain branch running slope_climb on the
        policy's climb_limited flag. Needs rl_skill_runner running."""
        self.rl_skills = P('rl_skills', False)
        self.rl_status = None
        self.rl_blocked_recover = False
        if not self.rl_skills:
            return
        # 25 Dec (change_reasons/34): path_blocked on a new obstacle after a successful extraction -> recovery
        # (blocked_front -> steps_cross) instead of BlockedStop -> mission_failed 'path_blocked' 20 s later
        self.rl_blocked_recover = P('rl_blocked_recover', True)
        self.rl_slope_deg = P('rl_slope_deg', 8.0)
        self.rl_max_s = P('rl_max_s', 50.0)
        self.rl_cooldown_s = P('rl_cooldown_s', 10.0)
        self.rl_terrain = P('rl_terrain_slope', True)
        self.rl_skill_for_class = json.loads(P('rl_skill_for_class', json.dumps({
            'corner_in_hole': 'stuck_escape', 'stuck_corner': 'stuck_escape', 'no_progress': 'stuck_escape',
            'axle_in_ditch': 'ditch_cross', 'blocked_front': 'steps_cross', 'default': 'stuck_escape'})))
        # per-skill request params; slope_climb started ON the slope: foot under the robot, 1.5 m more to climb
        self.rl_params = json.loads(P('rl_params', json.dumps({'slope_climb': {'foot_dist': 0.0, 'success_up': 1.5}})))
        self.pub_rl = self.create_publisher(String, '/rl_skill/request', 10)
        self.create_subscription(String, '/rl_skill/status', self.on_rl_status, 10)
        self.get_logger().info('rl_skills on: RLSkill first in the extraction fallback')

    def on_rl_status(self, m):
        try:
            self.rl_status = json.loads(m.data)
        except ValueError:
            pass

    def rl_leaves(self):
        return [RLSkill('rl_skill', self)] if self.rl_skills else []

    def rl_slope_branch(self, flags):
        if not (self.rl_skills and self.rl_terrain):
            return []
        need = lambda bb: bool(bb.get('rl_running')) or ('climb_limited' in flags(bb)  # noqa: E731
                                                         and self.t() > bb.get('rl_cooldown_until', -1))
        return [bt.ReactiveSequence('rl_slope', [bt.Condition('rl_slope_needed', need),
                                                 RLSkill('rl_slope_climb', self, 'slope_climb')])]

    # ------------------------------------------------------------------ conditions
    def margin_check(self):
        m = self.margin
        if m is None:
            return False
        if m < self.margin_crit:
            self.margin_latched = True; self.t_margin_ok = None
        elif self.margin_latched and m > self.margin_crit + self.margin_hyst:
            self.t_margin_ok = self.t_margin_ok or self.t()
            if self.t() - self.t_margin_ok > 1.0:
                self.margin_latched = False
                self.event('margin_recovered', round(m, 1))
        return self.margin_latched

    def stuck_check(self):
        bb = self.bb
        if bb.get('recovering'):
            return True
        states = self.wheel_states()
        t = self.t()
        trig = None
        if any(s in ('STUCK', 'HANGING') for s in states):
            trig = 'detector'
        nb = sum(1 for s in states if s == 'BLOCKED')
        if nb >= 2:
            self.t_blocked = self.t_blocked or t
            if t - self.t_blocked > self.blocked_s:
                trig = 'blocked'
        else:
            self.t_blocked = None
        # no progress: driven above 0.05 m/s for no_progress_s with < no_progress_m of travel
        if self.prog and self.nav_active:
            old = [p for p in self.prog if t - p[0] >= self.no_progress_s]
            if old and all(p[3] > 0.05 for p in self.prog if t - p[0] <= self.no_progress_s) and \
                    math.dist(old[-1][1:3], self.prog[-1][1:3]) < self.no_progress_m:
                trig = trig or 'no_progress'
        if not trig and getattr(self, 'rl_blocked_recover', False) and self.blocked_recover_check(bb):
            trig = 'path_blocked'           # the next kerb after a successful extraction (change_reasons/34)
        if trig:
            bb['recovering'] = True
            bb['stuck_snapshot'] = list(states)
            bb['stuck_trigger'] = trig
            self.prog = []
            self.event('stuck', dict(trigger=trig, states=states))
            return True
        return False

    # ------------------------------------------------------------------ per-obstacle budget (change_reasons/34)
    def obstacle_progress(self, bb):
        """m travelled along the previous recovery's travel direction since it began (None: none yet / no pose)."""
        p0, d0, p = bb.get('recover_xy'), bb.get('recover_dir'), self.xy()
        if p0 is None or d0 is None or p is None:
            return None
        return (p[0] - p0[0]) * math.cos(d0) + (p[1] - p0[1]) * math.sin(d0)

    def new_obstacle(self, bb):
        """True: the previous recovery succeeded and the robot is >= new_obstacle_m ahead of where it began (a reverse
        extraction followed by the drive back to the same kerb stays the same obstacle)."""
        if self.new_obstacle_m <= 0 or not bb.get('recover_ok'):
            return False
        d = self.obstacle_progress(bb)
        return d is not None and d >= self.new_obstacle_m

    def obstacle_count(self, bb):
        """Classify: count this recovery on its obstacle (bb obstacle_n; a new obstacle restarts it at 1) and record
        where / along which direction it began."""
        if 'obstacle_n' not in bb or self.new_obstacle(bb):
            if 'obstacle_n' in bb:
                self.event('new_obstacle', dict(id=bb.get('obstacle_id', 0) + 1, trigger=bb.get('stuck_trigger'),
                                                progress=round(self.obstacle_progress(bb), 2),
                                                total=bb.get('recover_count')))
            bb['obstacle_id'] = bb.get('obstacle_id', 0) + 1
            bb['obstacle_n'] = 0
            bb['obstacle_by_block'] = bb.get('stuck_trigger') == 'path_blocked'
        bb['obstacle_n'] += 1
        bb['recover_xy'], bb['recover_dir'], bb['recover_ok'] = self.xy(), self.last_dir, False

    def blocked_recover_check(self, bb):
        """rl_blocked_recover: the policy's path_blocked along the path starts a recovery instead of BlockedStop when
        it is a new obstacle after a successful extraction, or a retry on an obstacle such a block opened, within
        max_recoveries (that obstacle) and max_recoveries_total. Anything else: BlockedStop as before."""
        if not self.blocked_toward(self.path_heading()) or self.goal_reached():
            return False
        if not bb.get('recover_ok') or bb.get('recover_count', 0) >= self.max_recoveries_total:
            return False
        if self.new_obstacle(bb):
            return True
        return bool(bb.get('obstacle_by_block')) and bb.get('obstacle_n', 0) < self.max_recoveries

    def goal_reached(self):
        if self.backend == 'nav2':
            return self.bb.get('nav2_done', False)
        if not self.waypoints:
            return True
        p = self.xy()
        return p is not None and self.wp_i >= len(self.waypoints) - 1 and math.dist(p, self.waypoints[-1]) < self.goal_tol

    # ------------------------------------------------------------------ io helpers
    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, data=None):
        e = dict(t=round(self.t(), 2), e=kind, d=data)
        self.events.append(e)
        self.get_logger().info(f'{kind}: {data}')
        self.pub_st.publish(String(data=json.dumps(dict(event=e))))

    def pose(self):
        try:
            tr = self.tf.lookup_transform('odom', 'base_footprint', Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def xy(self):
        p = self.pose()
        return None if p is None else (p[0], p[1])

    def yaw(self):
        p = self.pose()
        return 0.0 if p is None else p[2]

    def lift(self, i):
        return self.js.get(f'{CORNERS[i]}_lift_joint', 0.0)

    def roll_deg(self):
        return math.degrees(self.rp[0])

    def pitch_deg(self):
        return math.degrees(self.rp[1])

    def wheel_states(self):
        return (self.ws or {}).get('states') or []

    def policy(self, cmd):
        self.pub_pol.publish(String(data=json.dumps(cmd)))

    def override(self, lifts):
        self.pub_ovr.publish(Float64MultiArray(data=[NAN] * 4 if lifts is None else [float(v) for v in lifts]))

    def send(self, vx, vy, wz):
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub_cmd.publish(m)
        p = self.xy()
        if p is not None:
            self.prog.append((self.t(), p[0], p[1], math.hypot(vx, vy)))
            self.prog = [q for q in self.prog if self.t() - q[0] < self.no_progress_s + 1.0]

    def stop(self):
        self.send(0.0, 0.0, 0.0)

    def drive_dir(self, theta_odom, v, wz=0.0):
        """translate along an odom-frame direction at v; wz: heading correction (HeadingGuard), 0 = open loop."""
        a = theta_odom - self.yaw()
        self.send(v * math.cos(a), v * math.sin(a), wz)

    def query_fault_mode(self):
        """async GetParameters(fault_mode) on the driver; None if the service is not there."""
        try:
            from rcl_interfaces.srv import GetParameters
            if not hasattr(self, '_pcli'):
                self._pcli = self.create_client(GetParameters, '/swerve_driver/get_parameters')
            if not self._pcli.service_is_ready():
                return None
            return self._pcli.call_async(GetParameters.Request(names=['fault_mode']))
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------------ subscriptions
    def on_margin(self, m):
        self.margin = m.data

    def on_rstatus(self, m):
        try:
            self.rstatus = json.loads(m.data)
        except ValueError:
            pass

    def on_ws(self, m):
        try:
            self.ws = json.loads(m.data)
        except ValueError:
            pass

    def on_imu(self, m):
        q = m.orientation
        self.rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                   math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    def on_js(self, m):
        for i, nm in enumerate(m.name):
            self.js[nm] = m.position[i]

    def on_goal(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        self.waypoints = [tuple(p) for p in d.get('waypoints', [])]
        self.wp_i = 0
        key = tuple(round(c, 2) for c in self.waypoints[-1]) if self.waypoints else None
        if key != self.lane_key:                  # a new goal: choose the leading end again (a resend keeps it)
            self.lane_flip, self.lane_key = None, key
        bh = d.get('body_heading')
        self.body_heading = float(bh) if bh is not None else None
        self.bb.clear()
        self.margin_latched = False
        self.prog = []
        self.event('goal', dict(n=len(self.waypoints)))
        if self.backend == 'nav2' and self.waypoints:
            self.nav2_goal = self.waypoints[-1]
            self.bb['nav2_done'] = False

    def attach_safety(self):
        """subscribe to /safety/state with whatever type its publisher uses (the safety node is built elsewhere)."""
        if self.safety_sub is not None:
            return
        types = dict(self.get_topic_names_and_types()).get(self.safety_topic)
        if not types:
            return
        try:
            from rosidl_runtime_py.utilities import get_message
            T = get_message(types[0])
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'{self.safety_topic}: cannot load type {types[0]} ({e})')
            return
        self.safety_sub = self.create_subscription(T, self.safety_topic, self.on_safety, 10)
        self.get_logger().info(f'safety input {self.safety_topic} [{types[0]}]')

    def on_battery(self, m):
        cut = battery_dead(m)
        if cut and not self.power_cut:
            self.get_logger().warning(f'battery: pack cut (power_supply_health DEAD, {m.voltage:.2f} V, '
                                      f'{100.0 * m.percentage:.1f} %): holding, no recovery')
            self.safety_state = dict(state='POWER_CUT', voltage=round(float(m.voltage), 2))
        elif self.power_cut and not cut:
            self.get_logger().warning('battery: power back (health no longer DEAD)')
        self.power_cut = cut

    def on_safety(self, m):
        val = None
        for f in ('state', 'data', 'level', 'mode', 'status'):
            if hasattr(m, f):
                val = getattr(m, f)
                break
        if isinstance(val, (bytes, bytearray)):
            val = val[0] if val else 0
        if isinstance(val, str):
            try:
                d = json.loads(val)
                val = d.get('state', d.get('level', val)) if isinstance(d, dict) else val
            except ValueError:
                pass
        s = str(val).strip().lower()
        if isinstance(val, bool):
            est = val
        elif isinstance(val, (int, float)):
            est = val >= 2                        # diagnostic-style level: 2 = ERROR
        else:
            est = not any(s == w or s.startswith(w + ' ') for w in self.safety_ok_words) and \
                any(w in s for w in self.estop_words)
        if est != self.estop:
            self.get_logger().warning(f'safety state {s!r}: {"E-STOP" if est else "released"}')
        self.estop = est
        self.safety_state = s

    # ------------------------------------------------------------------ navigation backends
    def path_heading(self):
        if self.backend == 'follow' and self.waypoints:
            p = self.xy()
            if p is not None:
                tgt = self.waypoints[min(self.wp_i, len(self.waypoints) - 1)]
                return math.atan2(tgt[1] - p[1], tgt[0] - p[0])
        return None

    def blocked_toward(self, theta):
        """policy reports 'path_blocked' for a check made along odom direction theta (None: unknown -> False)."""
        st = self.rstatus or {}
        if not self.obstacle_guard or theta is None or 'path_blocked' not in (st.get('flags') or []):
            return False
        h = st.get('heading')
        return h is not None and abs(math.atan2(math.sin(h - theta), math.cos(h - theta))) < self.blocked_tol

    def speed_cap(self):
        v = self.v_nominal
        st = self.rstatus or {}
        if self.use_policy_speed and st.get('speed_limit') is not None:
            v = min(v, st['speed_limit'])
        t = self.t()
        if t < self.bb.get('cautious_until', -1):
            v = min(v, self.v_cautious)
        if t < self.bb.get('attempt_until', -1) or t < self.bb.get('ignore_wait_until', -1):
            v = max(min(v, self.v_attempt), self.v_attempt if v < 0.02 else 0.0)   # the attempt may move at creep
        if self.bb.get('fault_cap') is not None:
            v = min(v, self.bb['fault_cap'])
        oc = self.obstacle_cap()
        if oc is not None:
            v = min(v, oc)
        return v

    def obstacle_cap(self):
        """the policy's approach cap before a never-drivable obstacle in the swept corridor (status clear.v_cap =
        obstacle_gain x (clear - stop)), if that check was made along the current path heading; else None. Applied
        AFTER the attempt / cautious floors (24 Dec, rear_lidar default-mount run: the 'impassable' flags of the box
        ahead set the policy speed to 0, the attempt floor then reversed at v_attempt 0.3 m/s into it, 0.09 m gap)."""
        st = self.rstatus or {}
        vc, h, th = (st.get('clear') or {}).get('v_cap'), st.get('heading'), self.path_heading()
        if not self.obstacle_guard or vc is None or h is None or th is None:
            return None
        if abs(math.atan2(math.sin(h - th), math.cos(h - th))) >= self.blocked_tol:
            return None
        return max(0.0, float(vc))

    def nav_resume(self):
        # fresh no-progress window whenever navigation (re)starts. 11 Dec mix1: the window still held the reverse
        # extraction's samples, so driving forward back over the spot passed ~4 s earlier read as < no_progress_m
        # of travel -> 'no_progress' 3 s into every cautious resume -> 5 recoveries -> mission_failed in all 4 modes.
        # (Samples taken before a config wait would do the same: the robot is still near them when it restarts.)
        self.prog = []
        self.nav_active = True
        if self.backend == 'nav2':
            self.nav2_send()

    def nav_pause(self):
        if self.nav_active and self.backend == 'nav2':
            self.nav2_cancel()
        self.nav_active = False

    def nav_step(self):
        if self.backend == 'nav2':
            return self.nav2_step()
        p = self.pose()
        if p is None or not self.waypoints:
            self.stop()
            return bt.RUNNING
        x, y, yaw = p
        # advance along the polyline: the target is the first waypoint farther than lookahead (or the last)
        while self.wp_i < len(self.waypoints) - 1 and math.dist((x, y), self.waypoints[self.wp_i]) < self.lookahead:
            self.wp_i += 1
        tx, ty = self.waypoints[self.wp_i]
        d = math.dist((x, y), (tx, ty))
        if self.wp_i == len(self.waypoints) - 1 and d < self.goal_tol:
            self.stop()
            return bt.SUCCESS
        th = math.atan2(ty - y, tx - x)
        self.last_dir = th
        if self.blocked_toward(th):                # the attempt / ignore-wait floor in speed_cap must not override it
            self.stop()
            return bt.RUNNING
        v = self.speed_cap()
        if self.wp_i == len(self.waypoints) - 1:
            v = min(v, max(0.05, 0.8 * d))
        if v < 0.02:
            self.stop()
            return bt.RUNNING
        a = th - yaw
        wz = 0.0
        if self.hold_heading and self.heading_mode == 'lane':
            wz = self.lane_wz(th, yaw)
        elif self.hold_heading:
            e = math.atan2(math.sin(th - yaw), math.cos(th - yaw))
            if abs(e) < math.radians(60):          # small corrections only: the swerve translates anyway
                wz = max(-0.15, min(0.15, self.k_yaw * e))
        self.send(v * math.cos(a), v * math.sin(a), wz)
        return bt.RUNNING

    def lane_wz(self, th, yaw):
        """heading_mode 'lane': yaw rate holding the body on the lane axis (see heading_mode); th: travel direction."""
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

    # nav2 backend (NavigateToPose); implemented, not exercised in the reconfig_bt sim evaluation
    def setup_nav2(self):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.msg import SpeedLimit
        self.NavigateToPose, self.SpeedLimit = NavigateToPose, SpeedLimit
        self.nav2 = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pub_sl = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.nav2_goal = self.waypoints[-1] if self.waypoints else None

    def nav2_send(self):
        if self.nav2_goal is None or self.goal_handle is not None or not self.nav2.server_is_ready():
            return
        g = self.NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = self.nav2_goal
        g.pose.pose.orientation.w = 1.0
        fut = self.nav2.send_goal_async(g)
        fut.add_done_callback(self._nav2_accepted)
        self.goal_handle = 'pending'

    def _nav2_accepted(self, fut):
        h = fut.result()
        if not h.accepted:
            self.goal_handle = None
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(self._nav2_result)

    def _nav2_result(self, fut):
        from action_msgs.msg import GoalStatus
        st = fut.result().status
        if st == GoalStatus.STATUS_SUCCEEDED:
            self.bb['nav2_done'] = True
        self.goal_handle = None

    def nav2_cancel(self):
        if self.goal_handle not in (None, 'pending'):
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None

    def nav2_step(self):
        v = self.speed_cap()
        if v < 0.02:
            self.nav2_cancel()
            return bt.RUNNING
        self.pub_sl.publish(self.SpeedLimit(percentage=False, speed_limit=float(v)))
        if self.goal_handle is None:
            self.nav2_send()
        return bt.SUCCESS if self.bb.get('nav2_done') else bt.RUNNING

    # ------------------------------------------------------------------ tick
    def tick(self):
        s = self.tree.tick()
        trace = self.tree.trace()
        branch = next((n for n in ('safety', 'margin_critical', 'failed', 'recovery', 'wheel_fault', 'goal',
                                   'step_ahead', 'side_slope', 'gap_ahead', 'path_blocked', 'impassable', 'navigate') if n in trace), None)
        if branch != self.last_branch:
            self.pub_st.publish(String(data=json.dumps(dict(branch=branch, status=s, trace=trace[-6:],
                                                            t=round(self.t(), 2)))))
            self.last_branch = branch
        self.bb['branch'] = branch


def main():
    rclpy.init()
    n = MissionBT()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
