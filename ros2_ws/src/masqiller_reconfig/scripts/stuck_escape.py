#!/usr/bin/env python3
"""stuck_escape: coordinated one-wheel escape (wheel-walking style) for masqiller. Pure Python, no ROS imports.

Problem (24 Dec 2026). One corner wheel drops into a pothole / ditch / soft pocket. With the real drive
(JGB37-520 12 V 330 rpm, stall 0.108 N m = 2.7 N rim force per wheel, ~0.07 of the wheel load) no rolling strategy can
pull it out: climbing a step of height h with a wheel of radius r needs a horizontal push of about
W tan(acos(1 - h/r)) = 3.9 W at h = 30 mm, r = 40 mm, i.e. ~150 N for one corner against ~11 N from all four motors.
(RQ2 pilot: 0/19 rolling escapes with the motor model.) The lift lead screws (400 N, 12 mm/s) are the strong
actuators, so the escape lets the LIFTS do all vertical work and the wheels only roll on flat ground:

  0 ORIENT  all four modules steer to the exit vector at a creep speed while every wheel still carries its share
            of the load (steering in place later, with half the robot on one wheel, stalls the NEMA17 steering: sim
            24 Dec, P60 v1). The driver then holds the angles while the twist is zero.
  1 LEAN    stuck corner extends (pushes its wheel onto the trap floor), the diagonally opposite corner and the two
            adjacent corners retract: the body tips away from the trap about the adjacent diagonal and its centre of
            mass moves over the triangle of the three good wheels.
  2 TRIPOD  the adjacent corners extend to the top, the stuck corner retracts fully (the opposite corner stays low).
            The opposite corner stays fully retracted. Sim 24 Dec: the body then stands level on the adjacent
            diagonal (the 30 mm tread widths give it a few degrees of roll stiffness) with BOTH the stuck and the
            opposite wheel in the air. Extending the opposite corner instead (v2, 60 mm) pushes the body over that
            diagonal INTO the trap (m107 P45: pitch 25 deg, stuck wheel back on the trap floor).
            (The RQ2 S2b/S3 posture - stuck corner 0, all others 80 mm - is the same leg twist but starts from the body
            tilted INTO the trap: the rocking body then stays on the stuck wheel. Order matters, not just the end pose.)
  3 CHECK   proprioceptive clearance: h_rel = height of the stuck wheel bottom above the plane through the three
            other contacts, from lift + suspension joint positions only (4 contacts form a parallelogram, so the plane
            value at the 4th corner is z_a + z_b - z_opposite). Pull only when h_rel > clear_min (wheel above the rim)
            AND the IMU says the body does not lean toward the stuck corner (lean_ok: h_rel alone is fooled when the
            opposite wheel, not the stuck one, is the one off the ground).
  4 PULL    the three ground wheels steer to one translation vector (rigid twist: no wheel fights another) toward the
            exit: back along the stuck wheel's own track (known solid ground, the Opportunity/Purgatory doctrine)
            turned exit_outward_deg toward the stuck wheel's outer side, so the same-side rear wheel's track no longer
            runs through the trap. Slow (v_pull), heading held. Monitored: progress along the exit vector, wheel
            current / limit flags (stall = currents high and no progress -> next exit direction), and h_rel (body tipped
            back onto the stuck wheel -> re-posture).
  5 PLACE   stuck corner back to nominal (wheel set down beside the trap, others still holding), then
  6 RESTORE all corners nominal; VERIFY h_rel ~ 0 (wheel on the same plane = solid ground), else lift again and pull
            further (max place_retries).

Literature: ExoMars wheel-walking (legs + wheel rotation coordinated so nothing slips; ESA 2021 sand-trap egress),
Scarab inching / push-pull (Moreland et al. 2011; Creager et al. 2015 J. Terramechanics: anchored wheels react more
thrust; extricated an entrapped vehicle), ATHLETE wheel-on-leg (lift the wheel, walk past what it cannot roll over),
MER Opportunity at Purgatory dune (back out along the entry track).

v3.1 (24 Dec, Yosemite Y3): HEADING GUARD. Rear wheels caught at the 90 mm rocks on the reverse leg; the BT's straight
extraction sent wz = 0 open-loop and the body yawed 1 -> 49 deg in 2 s (one wheel anchored, the others pushing = a
yaw moment nothing corrected), ended at 63 deg parked sideways in a 1.45 m lane. Now every escape / extraction
closes the loop on heading (HeadingGuard: wz toward the heading at the start, trips on a heading error or an
uncommanded yaw rate) and uses only STRAIGHT exits (retrace / forward along the body axis, wheel lifted) unless a
known free corridor is wide enough to yaw in place (turn_room_ok). A trip in side-exit mode drops to the straight
exits (lift again, then straight); a trip in straight mode stops the escape (FAILED 'heading not held') instead of
letting the body rotate further.

Used by: mission_bt.py (EscapeStuckWheel leaf, parameter stuck_escape, default false) and the sim rig
~/swerve_metrics/research/stuck_wheel/sw_trials.py. Inputs are passed in per tick; outputs are a body twist, four lift
targets and the phase.
"""
import collections
import math

VERSION = 'v3.1'

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SIGNS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
HX, HY0, R = 0.1403, 0.238, 0.040


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def diag_of(i):
    return 3 - i


def adj_of(i):
    return [k for k in range(4) if k not in (i, 3 - i)]


def leg_z(js, i):
    """wheel bottom height in the body frame up to a common constant: lift + = wheel down, suspension + = wheel up."""
    return js.get(f'{CORNERS[i]}_suspension_joint', 0.0) - js.get(f'{CORNERS[i]}_lift_joint', 0.0)


def h_rel(js, i):
    """height of wheel i above the plane of the other three contacts (m), joint positions only."""
    a, b = adj_of(i)
    return leg_z(js, i) - (leg_z(js, a) + leg_z(js, b) - leg_z(js, diag_of(i)))


def corner_ground_z(js, roll, pitch):
    """approximate world height of each wheel bottom (common constant removed): body attitude + leg."""
    wl = js.get('width_left_joint', 0.0); wr = js.get('width_right_joint', wl)
    out = []
    for i, (sx, sy) in enumerate(SIGNS):
        hy = HY0 + (wl if sy > 0 else wr)
        out.append(-sx * HX * math.sin(pitch) + sy * hy * math.sin(roll) + leg_z(js, i))
    return out


def low_corner(js, roll, pitch):
    """(corner index, depth estimate m): the corner whose wheel sits lowest relative to the other three."""
    z = corner_ground_z(js, roll, pitch)
    i = min(range(4), key=lambda k: z[k])
    others = sorted(z[k] for k in range(4) if k != i)
    return i, others[1] - z[i]


class StuckDetector:
    """'one wheel stuck in a trap': driven (|cmd| > v_cmd_min) for window s, body moved < ratio of the commanded
    distance (body motion from a source that is NOT wheel odometry: IMU observer / VO in the robot, ground truth in
    the rig) AND one corner sits > depth_min below the others. Remembers where that corner dropped (travel_since_drop)."""

    def __init__(self, window=2.0, v_cmd_min=0.03, ratio=0.25, move_max=0.03, depth_min=0.010):
        self.window, self.v_cmd_min, self.ratio, self.move_max, self.depth_min = window, v_cmd_min, ratio, move_max, depth_min
        self.hist = collections.deque()
        self.drop = None                    # (corner, xy) where the low-corner anomaly appeared

    def update(self, t, cmd_xy, xy, yaw, roll, pitch, js):
        v = math.hypot(*cmd_xy)
        self.hist.append((t, xy[0], xy[1], v, cmd_xy))
        while self.hist and t - self.hist[0][0] > self.window + 0.5:
            self.hist.popleft()
        c, d = low_corner(js, roll, pitch)
        if d > self.depth_min and (self.drop is None or self.drop[0] != c):
            self.drop = (c, xy)
        elif d < 0.5 * self.depth_min:
            self.drop = None
        old = [h for h in self.hist if t - h[0] >= self.window]
        if not old or d <= self.depth_min:
            return None
        recent = [h for h in self.hist if t - h[0] <= self.window]
        if not all(h[3] > self.v_cmd_min for h in recent):
            return None
        moved = math.dist(old[-1][1:3], xy)
        expect = sum(h[3] for h in recent) / len(recent) * self.window
        if moved > self.move_max or moved > self.ratio * expect:
            return None
        cx, cy = cmd_xy
        n = math.hypot(cx, cy) or 1.0
        travel = math.dist(self.drop[1], xy) if self.drop and self.drop[0] == c else None
        return dict(corner=c, depth=d, approach=(cx / n, cy / n), travel_since_drop=travel, moved=moved)


DEFAULTS = dict(
    lift_nom=0.04,
    lean=dict(stuck=0.08, adj=0.0, diag=0.0),       # m targets per role
    tripod=dict(stuck=0.0, adj=0.08, diag=0.0),
    lean_tol=0.012,
    gate=True,                                     # False (ablation): pull as soon as the tripod is commanded
    v_orient=0.01, orient_tol=0.12, orient_timeout=3.0,
    lift_tol=0.005, lift_timeout=13.0,   # 80 mm at the DC lift's 8 mm/s takes 10 s (was 9.0 at 12 mm/s)
    clear_min=0.015, clear_hold=0.5,
    v_pull=0.06, exit_outward_deg=30.0, k_yaw=1.0,
    d_min=0.15, d_margin=0.08, d_max=0.45, d_lateral=0.14,
    stall_s=2.5, stall_frac=0.25, stall_current=0.85,
    retip_s=0.4, max_reposture=2, place_retries=2, extra_pull=0.10,
    budget=75.0,
    lane_width=None,      # m, known free corridor across the body; None/0 = unknown = narrow: straight exits only
    lane_margin=0.10,
    yaw_ref=None,         # rad, target heading if not the heading at the start (hand-over after a heading trip)
    guard=dict(k=1.5, wz_max=0.3, trip_deg=12.0, rate_deg_s=20.0, rate_s=0.2),
)


# ------------------------------------------------------------------ heading guard + lane room (v3.1)
def sweep_radius(width_off=0.0):
    """radius of the circle the outermost wheel edge sweeps when the body yaws in place (0.331 m at nominal width)."""
    return math.hypot(HX + R, HY0 + width_off + R)


def turn_room_ok(lane_width, width_off=0.0, margin=0.10):
    """True only for a KNOWN free corridor (m across the body) wide enough to yaw in place, which also leaves room
    for the sideways exits: lane_width >= 2 (sweep radius + margin) = 0.86 m nominal. Unknown -> False (narrow)."""
    try:
        lw = float(lane_width)
    except (TypeError, ValueError):
        return False
    return math.isfinite(lw) and lw > 0 and lw >= 2.0 * (sweep_radius(width_off) + margin)


class HeadingGuard:
    """hold the body heading while an escape / extraction moves the robot. step(t, yaw) -> wz (rad/s, body) toward
    yaw0, capped at wz_max (17 deg/s). tripped (latched) when the heading error grows past trip_deg beyond the
    error at the start (a guard started already off-heading may bring it back, not lose more), or when the measured
    yaw rate stays above rate_deg_s for rate_s: rotation the guard did not command (Y3: 24-27 deg/s).
    yaw from the IMU attitude / odometry, whichever the caller has; t in s."""

    def __init__(self, yaw0, k=1.5, wz_max=0.3, trip_deg=12.0, rate_deg_s=20.0, rate_s=0.2):
        self.yaw0, self.k, self.wz_max = yaw0, k, wz_max
        self.trip, self.rate_max, self.rate_s = math.radians(trip_deg), math.radians(rate_deg_s), rate_s
        self.prev = None; self.rate = 0.0; self.fast_since = None
        self.e0 = None; self.err = 0.0; self.err_max = 0.0
        self.tripped = False; self.reason = ''

    def step(self, t, yaw):
        e = wrap(yaw - self.yaw0)
        if self.e0 is None:
            self.e0 = abs(e)
        self.err = e; self.err_max = max(self.err_max, abs(e))
        if self.prev is not None and t > self.prev[0]:
            r = wrap(yaw - self.prev[1]) / (t - self.prev[0])
            self.rate = 0.5 * self.rate + 0.5 * r
            if abs(self.rate) > self.rate_max:
                self.fast_since = self.fast_since if self.fast_since is not None else self.prev[0]
                if t - self.fast_since >= self.rate_s and not self.tripped:
                    self.tripped = True
                    self.reason = f'yaw rate {math.degrees(self.rate):.0f} deg/s (heading error {math.degrees(e):.0f} deg)'
            else:
                self.fast_since = None
        self.prev = (t, yaw)
        if not self.tripped and abs(e) > self.e0 + self.trip:
            self.tripped = True
            self.reason = f'heading error {math.degrees(e):.0f} deg'
        if self.tripped:
            return 0.0
        return max(-self.wz_max, min(self.wz_max, -self.k * e))


class EscapeCore:
    """state machine; call step() at >= 10 Hz. corner 0..3; approach = unit body-frame direction the robot was driven in
    when it got stuck; travel = distance driven since the corner dropped (None = unknown)."""

    def __init__(self, corner, approach=(1.0, 0.0), travel=None, params=None, log=None):
        self.P = dict(DEFAULTS); self.P.update(params or {})
        self.c = corner
        self.ax, self.ay = approach
        self.travel = travel
        self.log = log or (lambda *a: None)
        self.phase = 'STOP'; self.t_phase = None; self.t0 = None
        self.done = False; self.ok = False; self.reason = ''
        self.wide = turn_room_ok(self.P['lane_width'], margin=self.P['lane_margin'])
        self.exits = self.exit_dirs()
        self.exit_i = 0
        self.hg = None
        self.reposture = 0; self.retries = 0
        self.clear_since = None; self.tip_since = None
        self.pull = None
        self.d_req = self.req_distance()
        self.stats = dict(h_rel_max=-1.0, i_peak=0.0, limited_s=0.0, phases=[], exit_used=None, yaw_dev_max=0.0,
                          heading_trips=0, lane='wide' if self.wide else 'narrow')

    # ------------------------------------------------------------------ geometry
    def roles(self, posture):
        P = self.P[posture] if isinstance(posture, str) else posture
        L = [0.0] * 4
        L[self.c] = P['stuck']; L[diag_of(self.c)] = P['diag']
        for k in adj_of(self.c):
            L[k] = P['adj']
        return L

    def exit_dirs(self):
        """body-frame unit exit vectors, tried in order. Wide (known room): retrace turned outward, pure outward,
        straight retrace. Narrow / unknown (v3.1): straight retrace, then straight forward over the trap (wheel lifted),
        both along the travel axis, so the footprint never moves toward the lane edges."""
        sy = SIGNS[self.c][1]
        bx, by = -self.ax, -self.ay                      # retrace
        if not self.wide:
            return [('retrace', (bx, by)), ('forward', (self.ax, self.ay))]
        ox, oy = 0.0, float(sy)                          # outward side of the stuck corner
        phi = math.radians(self.P['exit_outward_deg'])
        e1 = (math.cos(phi) * bx + math.sin(phi) * ox, math.cos(phi) * by + math.sin(phi) * oy)
        n = math.hypot(*e1) or 1.0
        return [('retrace_outward', (e1[0] / n, e1[1] / n)), ('outward', (ox, oy)), ('retrace', (bx, by))]

    def req_distance(self, name='retrace_outward'):
        P = self.P
        if name == 'outward':
            return P['d_lateral']
        if name == 'forward':
            return P['d_max']                            # trap length unknown: carry the lifted wheel the full d_max
        base = (self.travel if self.travel is not None else P['d_min'] - P['d_margin']) + P['d_margin']
        if name == 'retrace_outward':
            base = min(base / math.cos(math.radians(P['exit_outward_deg'])), base + P['d_lateral'])
        return max(P['d_min'], min(P['d_max'], base))

    # ------------------------------------------------------------------ helpers
    def goto(self, t, ph, why=''):
        self.log(f'phase {self.phase} -> {ph} {why}'.strip())
        self.stats['phases'].append((round(t - self.t0, 2), ph))
        self.phase = ph; self.t_phase = t

    def lean_ok(self, roll, pitch):
        """body attitude: the stuck corner is not lower than its diagonal opposite (body not tipped into the trap)."""
        z = [-sx * HX * math.sin(pitch) + sy * HY0 * math.sin(roll) for sx, sy in SIGNS]
        return z[self.c] - z[diag_of(self.c)] > -self.P['lean_tol']

    def at(self, js, L, idx=None):
        idx = range(4) if idx is None else idx
        return all(abs(js.get(f'{CORNERS[k]}_lift_joint', 0.0) - L[k]) < self.P['lift_tol'] for k in idx)

    def finish(self, t, ok, reason):
        self.done, self.ok, self.reason = True, ok, reason
        self.goto(t, 'DONE' if ok else 'FAILED', reason)

    # ------------------------------------------------------------------ main
    def step(self, t, xy, yaw, roll, pitch, js, motor=None):
        """returns dict(twist=(vx, vy, wz) body frame, lifts=[4], phase)."""
        P = self.P
        if self.t0 is None:
            self.t0 = self.t_phase = t
            self.yaw0 = yaw if P.get('yaw_ref') is None else P['yaw_ref']    # yaw_ref: heading before an earlier trip
            g = dict(P['guard'])
            if P.get('yaw_ref') is not None:
                g['wz_max'] = min(g.get('wz_max', 0.3), 0.15)
            self.hg = HeadingGuard(self.yaw0, **g)
            self.stats['phases'].append((0.0, 'STOP'))
        dt_ph = t - self.t_phase
        h = h_rel(js, self.c)
        self.stats['h_rel_max'] = max(self.stats['h_rel_max'], h)
        if motor:
            im = motor.get('i_motor') or []
            if im:
                self.stats['i_peak'] = max(self.stats['i_peak'], max(abs(v) for v in im))
        twist = (0.0, 0.0, 0.0)
        nom = [P['lift_nom']] * 4
        lifts = nom
        if not self.done and t - self.t0 > P['budget']:
            self.finish(t, False, 'budget')
        wz = self.hg.step(t, yaw)                           # every tick: the guard sees rotation in any phase
        self.stats['yaw_dev_max'] = max(self.stats['yaw_dev_max'], abs(wrap(yaw - self.yaw0)))
        if self.hg.tripped and not self.done:
            self.heading_trip(t, yaw)
            return dict(twist=(0.0, 0.0, 0.0), lifts=nom if self.done else self.roles('lean'), phase=self.phase, h_rel=h)
        ph = self.phase
        if self.done:
            lifts = nom
        elif ph == 'STOP':
            lifts = None                                    # keep whatever the corners have
            if dt_ph > 0.8:
                self.goto(t, 'ORIENT')
        elif ph == 'ORIENT':
            lifts = None
            name, e = self.exits[0]
            twist = (P['v_orient'] * e[0], P['v_orient'] * e[1], wz)
            a = math.atan2(e[1], e[0])
            a = a - math.pi if a > math.pi / 2 else a + math.pi if a < -math.pi / 2 else a
            err = max(abs(js.get(f'{c}_steer_joint', 0.0) - a) for c in CORNERS)
            if err < P['orient_tol'] or dt_ph > P['orient_timeout']:
                self.goto(t, 'LEAN', f'(steer error {err:.2f} rad)')
                twist = (0.0, 0.0, 0.0)
        elif ph == 'LEAN':
            lifts = self.roles('lean')
            if self.at(js, lifts) or dt_ph > P['lift_timeout']:
                self.goto(t, 'TRIPOD', '' if self.at(js, lifts) else '(lean timeout)')
        elif ph == 'TRIPOD':
            lifts = self.roles('tripod')
            if not P['gate']:
                self.start_pull(t, xy, yaw, 'no clearance gate (ablation)')
            elif self.at(js, lifts) or dt_ph > P['lift_timeout']:
                self.goto(t, 'CHECK'); self.clear_since = None
        elif ph == 'CHECK':
            lifts = self.roles('tripod')
            if h > P['clear_min'] and self.lean_ok(roll, pitch):
                self.clear_since = self.clear_since or t
                if t - self.clear_since >= P['clear_hold']:
                    self.start_pull(t, xy, yaw, 'clear')
            else:
                self.clear_since = None
                if dt_ph > 2.0:                              # not clear: re-posture once, then pull dragging
                    if self.reposture < P['max_reposture']:
                        self.reposture += 1
                        self.goto(t, 'LEAN', f'(not clear, h_rel {h:.3f}, lean ok {self.lean_ok(roll, pitch)})')
                    else:
                        self.start_pull(t, xy, yaw, f'drag (h_rel {h:.3f})')
        elif ph == 'PULL':
            lifts = self.roles('tripod')
            twist = self.pull_step(t, xy, yaw, h if self.lean_ok(roll, pitch) else -1.0, motor, wz)
        elif ph == 'PLACE':
            lifts = self.roles('tripod'); lifts[self.c] = P['lift_nom']
            if self.at(js, lifts, [self.c]) or dt_ph > 5.0:
                self.goto(t, 'RESTORE')
        elif ph == 'RESTORE':
            lifts = nom
            if self.at(js, nom) or dt_ph > P['lift_timeout']:
                self.goto(t, 'VERIFY')
        elif ph == 'VERIFY':
            lifts = nom
            if dt_ph > 0.6:
                if h > -0.012:
                    self.finish(t, True, f'placed (h_rel {h:.3f})')
                elif self.retries < P['place_retries']:
                    self.retries += 1
                    self.d_req = P['extra_pull']; self.exit_i = max(0, self.exit_i)
                    self.goto(t, 'LEAN', f'(wheel low after placing, h_rel {h:.3f}: lift and pull further)')
                else:
                    self.finish(t, False, f'still low after {self.retries} retries (h_rel {h:.3f})')
        return dict(twist=twist, lifts=lifts, phase=self.phase, h_rel=h)

    def heading_trip(self, t, yaw):
        """the body rotated during the escape: never keep pushing. Side exits -> straight exits (lift again, then
        straight); already straight -> stop the escape so the BT does not rotate it any further."""
        self.stats['heading_trips'] += 1
        why = self.hg.reason
        if self.wide:
            self.wide = False; self.stats['lane'] = 'narrow (heading trip)'
            self.exits = self.exit_dirs(); self.exit_i = 0; self.pull = None
            self.d_req = self.req_distance(self.exits[0][0])
            g = dict(self.P['guard']); g['wz_max'] = min(g.get('wz_max', 0.3), 0.15)
            self.hg = HeadingGuard(self.yaw0, **g)          # same target heading: correct back slowly while straight
            self.goto(t, 'LEAN', f'(heading trip: {why}; straight exits only)')
        else:
            self.finish(t, False, f'heading not held: {why}')

    def start_pull(self, t, xy, yaw, why):
        name, e = self.exits[self.exit_i]
        if self.retries == 0 and self.pull is None:
            self.d_req = self.req_distance(name)
        self.pull = dict(xy0=xy, ew=yaw + math.atan2(e[1], e[0]), name=name, hist=collections.deque(), t0=t,
                         drag=why.startswith('drag'))
        self.stats['exit_used'] = name
        self.tip_since = None
        self.goto(t, 'PULL', f'{why}; exit {name}, {self.d_req:.2f} m')

    def pull_step(self, t, xy, yaw, h, motor, wz=0.0):
        P, pl = self.P, self.pull
        prog = (xy[0] - pl['xy0'][0]) * math.cos(pl['ew']) + (xy[1] - pl['xy0'][1]) * math.sin(pl['ew'])
        pl['hist'].append((t, prog))
        while pl['hist'] and t - pl['hist'][0][0] > P['stall_s']:
            pl['hist'].popleft()
        if prog >= self.d_req:
            self.goto(t, 'PLACE', f'(pulled {prog:.2f} m)')
            return (0.0, 0.0, 0.0)
        # body tipped back onto the stuck wheel (it touches something): stop and re-posture
        if h < 0.5 * P['clear_min'] and not pl['drag']:
            self.tip_since = self.tip_since or t
            if t - self.tip_since > P['retip_s'] and self.reposture < P['max_reposture']:
                self.reposture += 1
                self.goto(t, 'LEAN', f'(stuck wheel down again during pull, h_rel {h:.3f})')
                return (0.0, 0.0, 0.0)
        else:
            self.tip_since = None
        # stall: little progress over stall_s (and, if known, the free wheels at their current / torque limit)
        if t - pl['t0'] > P['stall_s'] + 1.0 and len(pl['hist']) > 2:
            gain = prog - pl['hist'][0][1]
            hot = True
            if motor and motor.get('limited'):
                free = [k for k in range(4) if k != self.c]
                hot = any(motor['limited'][k] for k in free) or (
                    bool(motor.get('i_motor')) and max(abs(motor['i_motor'][k]) for k in free) > P['stall_current'] * 1.2)
            if gain < P['stall_frac'] * P['v_pull'] * P['stall_s'] and hot:
                if self.exit_i + 1 < len(self.exits):
                    self.exit_i += 1
                    self.log(f'stall on exit {pl["name"]} (gain {gain:.3f} m): next exit {self.exits[self.exit_i][0]}')
                    self.d_req = self.req_distance(self.exits[self.exit_i][0])
                    self.start_pull(t, xy, yaw, 'stall')
                else:
                    self.finish(t, False, 'stalled on every exit direction')
                return (0.0, 0.0, 0.0)
        a = pl['ew'] - yaw
        return (P['v_pull'] * math.cos(a), P['v_pull'] * math.sin(a), wz)   # wz: HeadingGuard toward yaw0


class SelectCore:
    """motor-aware roll-or-lift selector (v3, 24 Dec). Rolling out costs ~1.5 s when the drive can do it (107 rpm / 555
    motors reverse out of 45-60 mm pits; the 330 rpm one cannot), the lift escape ~20 s. So: PROBE = reverse along the
    retrace at v_probe for probe_s; if the body moved >= probe_move back AND no corner is low any more, done ('rolled').
    Otherwise stop and run EscapeCore. The probe measures the drive's real capability on this trap (battery, motor,
    soil), which a static torque table cannot."""

    def __init__(self, corner, approach=(1.0, 0.0), travel=None, params=None, log=None, probe_s=3.0, v_probe=0.2,
                 probe_move=0.10):
        self.args = (corner, approach, travel, params, log)
        self.log = log or (lambda *a: None)
        self.probe_s, self.v_probe, self.probe_move = probe_s, v_probe, probe_move
        self.esc = None; self.t0 = None; self.xy0 = None
        self.done = False; self.ok = False; self.reason = ''
        self.stats = dict(h_rel_max=None, exit_used='roll', phases=[(0.0, 'PROBE')], yaw_dev_max=0.0, heading_trips=0)
        self.hg = None

    def step(self, t, xy, yaw, roll, pitch, js, motor=None):
        if self.esc is not None:
            out = self.esc.step(t, xy, yaw, roll, pitch, js, motor)
            self.done, self.ok, self.reason = self.esc.done, self.esc.ok, self.esc.reason
            self.stats = dict(self.esc.stats); self.stats['phases'] = [(0.0, 'PROBE')] + [
                (round(a + self.t_esc, 2), b) for a, b in self.esc.stats['phases']]
            return out
        if self.t0 is None:
            self.t0, self.xy0, self.yaw0 = t, xy, yaw
            P = dict(DEFAULTS); P.update(self.args[3] or {})
            self.hg = HeadingGuard(yaw, **P['guard'])
        wz = self.hg.step(t, yaw)
        self.stats['yaw_dev_max'] = max(self.stats['yaw_dev_max'], abs(wrap(yaw - self.yaw0)))
        if self.hg.tripped:                                  # the probe rotates the body: stop it, lift, straight only
            self.log(f'probe: heading trip ({self.hg.reason}): lift escape, straight exits')
            self.t_esc = t - self.t0
            prm = dict(self.args[3] or {}); prm['lane_width'] = None; prm['yaw_ref'] = self.yaw0
            self.esc = EscapeCore(self.args[0], self.args[1], self.args[2], prm, self.args[4])
            self.esc.stats['heading_trips'] = 1
            return dict(twist=(0.0, 0.0, 0.0), lifts=None, phase='PROBE', h_rel=h_rel(js, self.args[0]))
        ax, ay = self.args[1]
        back_w = yaw + math.atan2(-ay, -ax)
        moved = (xy[0] - self.xy0[0]) * math.cos(back_w) + (xy[1] - self.xy0[1]) * math.sin(back_w)
        _, depth = low_corner(js, roll, pitch)
        if moved >= self.probe_move and depth < 0.010:
            self.done, self.ok, self.reason = True, True, f'rolled out ({moved:.2f} m)'
            self.stats['phases'].append((round(t - self.t0, 2), 'DONE'))
            return dict(twist=(0.0, 0.0, 0.0), lifts=None, phase='DONE', h_rel=h_rel(js, self.args[0]))
        if t - self.t0 > self.probe_s:
            self.log(f'probe: moved {moved:.3f} m, depth {depth:.3f}: lift escape')
            self.t_esc = t - self.t0
            self.esc = EscapeCore(*self.args)
            return dict(twist=(0.0, 0.0, 0.0), lifts=None, phase='PROBE', h_rel=h_rel(js, self.args[0]))
        a = back_w - yaw
        return dict(twist=(self.v_probe * math.cos(a), self.v_probe * math.sin(a), wz), lifts=None, phase='PROBE',
                    h_rel=h_rel(js, self.args[0]))
