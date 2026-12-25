"""Width / height policy core for masqiller (roadmap D2 + E3). Pure Python + numpy, no ROS: unit-testable offline.

1. features(): elevation-map cells (odom frame) -> per-bin terrain features along the travel direction, in path
   coordinates u (ahead of the robot centre, m) and v (to the left, m):
     side_deg   cross slope (+ = ground rises to the left), median of the cells' lateral gradient in the corridor
     grade_deg  slope along the travel direction (+ = uphill)
     step_m     largest edge height in the corridor (mapper step layer), sign from the height profile (+ up, - down)
     rough_m    90th percentile of the roughness layer
     protrude_m highest point in the belly band above the bin's ground (rocks between the wheel tracks)
     hole_m     length of an unseen band flanked by seen ground (a ditch / hole the D435i cannot see into)
     gap_m      free width between obstacles (cells > obstacle_h above ground) left and right, inf if open
2. Policy.decide(): features + live state -> target width offset, ride height, speed limit, flags, reasons.
   Rules (ROADMAP D2, RQ1 result research/rq1_analysis):
     side slope   widen to the narrowest track whose tip limit minus the reserve covers the slope; never wider than
                  the grip crossover track (past it the wheels slide before the robot tips: widening buys nothing);
                  ride height low so the corner leveler has travel to lean (level) the body
     gap          narrow so the overall width clears the gap by gap_clearance per side
     step / rocks raise for belly / bumper clearance (66 mm at lift 0); slow down; flag steps above climb_max
     ditch        raise (belly clearance at the rim while one wheel is down), slow down; flag ditches >= hole_max
                  (0.20 m: a single wheel drops in; conservative against the 0.281 m wheelbase)
     grade        lower (fore/aft tip and leveler pitch travel); speed capped where the drive motors still climb it
                  (speed-dependent motor line, climb_curve); flag climb_limited ahead if not even v_creep climbs it
     default      lower and home width (lowest CoG, fastest)
     live margin  below margin_low: lower and widen toward the worst edge; below margin_crit: flag for the BT
     slip         slow; with a side slope flag grip-limited
   Noise / stability (policyfix, 24 Dec): step / protrude / rough discounted by the map sigma; floor cells next to
   walls / logs left out of step / protrude / rough (wall halo); requirements confirmed over confirm_n ticks and held
   mem_hold_s at their odom spot (requirement memory); map grade under the robot checked against the IMU.
   Anticipation (E3): requirements ahead are applied when the robot is within lookahead of them (anticipatory:
   2.5 m, reactive: footprint + 0.2 m, i.e. what the ToFs / wheels feel), and a speed governor slows (or stops)
   the robot so the configuration is reached before the feature arrives.
"""
import math

import numpy as np

W_MIN, W_MAX = -0.120, 0.108          # width offset (arm travel per side), m

KGCM = 0.0980665
CLIMB_FALLBACK_DEG = 12.0             # only if motor_model.yaml cannot be read: the default GM37-555PM 1:19's limit at
                                      # 0.75 m/s (16.3 kg; 24 Dec, was 4.0 = the 330 rpm 520), with v_climb on any uphill
                                      # grade and the grip / tip / gearbox caps (climb_static) on top
G = 9.81


def _motor_constants(v):
    """Same as swerve_sim_env motor_model.motor_constants (A5 model; the node imports that one when it can):
    variant dict -> (N, R25, Kt motor side, I0, eta, v_nom)."""
    N = float(v['ratio']); vn = float(v.get('v_nom', 12.0)); i0 = float(v.get('no_load_current_a', 0.08))
    if 'resistance_ohm' in v:
        R = float(v['resistance_ohm']); kt = float(v['kt_nm_per_a']); eta = float(v.get('efficiency', 0.6))
    else:
        R = vn / float(v['stall_current_a'])
        kt = (vn - i0 * R) / (float(v['no_load_rpm']) * 2 * math.pi / 60 * N)
        if 'efficiency_override' in v:
            eta = float(v['efficiency_override'])
        else:
            eta = float(v['stall_torque_kgcm']) * KGCM / (kt * N * (float(v['stall_current_a']) - i0))
    return N, R, kt, i0, min(max(eta, 0.05), 1.0), vn


def climb_limit_from_motor(cfg, variant='', mass=None, v=0.10, margin=0.9, v_batt=0.0, wheel_r=None, consts=None):
    """Steepest grade (deg) the four drive motors can climb at speed v, from the motor_model.yaml dict `cfg`.
    Per wheel at w = v / r (steady line of the A5 model): tau = Ko eta ((V - drop - Ko w) / (R + R_drv) - I0), the
    current capped at the driver limit; 4 margin tau / r = m g sin(theta). Returns (theta_deg, info dict)."""
    c = dict(cfg['motor_model'])
    drv = c.get('driver', '')
    if drv:
        c.update(cfg.get('drivers', {}).get(drv, {}))
    var = variant or c['variant']
    vd = cfg['variants'][var]
    N, R, kt, i0, eta, vn = (consts or _motor_constants)(vd)
    r = float(wheel_r or c.get('wheel_radius', 0.040))
    m = float(mass or c.get('vehicle_mass_kg', 14.96))
    if v_batt <= 0:
        v_batt = 3.7 * float(cfg.get('battery', {}).get('cells_series', 3))
    V = v_batt - float(c.get('driver_drop_v', 0.0)) - float(vd.get('brush_drop_v', 0.0))
    Rt = R + float(c.get('driver_resistance_ohm', 0.0))
    Ko = kt * N

    def theta(w):
        i = min((V - Ko * w) / Rt, float(c.get('current_limit_a', 1e9)))
        tau = max(0.0, Ko * eta * (i - i0))
        return math.degrees(math.asin(min(1.0, 4 * margin * tau / (r * m * G)))), tau
    th, tau = theta(v / r)
    th0, tau0 = theta(0.0)
    return th, dict(variant=var, driver=drv, eta=round(eta, 3), v_batt=round(v_batt, 2), mass_kg=round(m, 2),
                    margin=margin, v=v, tau_wheel_nm=round(tau, 4), climb_deg=round(th, 2),
                    stall_tau_nm=round(tau0, 4), hold_deg=round(th0, 2))


def climb_curve_from_motor(cfg, variant='', mass=None, margin=0.9, v_batt=0.0, consts=None, v_max=1.0, dv=0.02):
    """[[v, climb deg], ...] for v = 0 .. v_max (policyfix: the speed-dependent climb limit the policy governs with;
    the motor line falls with speed: 330 rpm 3.47 deg held, 3.20 at 0.1 m/s, 2.1 at 0.5 m/s)."""
    out = []
    for v in np.arange(0.0, v_max + 1e-9, dv):
        th, _ = climb_limit_from_motor(cfg, variant, mass, float(v), margin, v_batt, consts=consts)
        out.append([round(float(v), 3), round(th, 3)])
        if th <= 0:
            break
    return out


H_MIN, H_MAX = 0.0, 0.080             # ride height (lift), m

DEFAULTS = dict(
    mode='anticipatory',              # anticipatory | reactive | fixed
    fixed_width=0.0, fixed_height=0.0,
    default_width=0.0, default_height=0.0,
    half_wheelbase=0.1403, half_track_home=0.238, half_body_home=0.353, half_length=0.24,
    belly_clearance=0.066,            # m at lift 0 (battery tray)
    belly_half_width=0.12,            # m, chassis underside (fixed, not telescopic)
    wheel_band=0.06,                  # m either side of the wheel track where an edge counts as a step
    clearance=0.035,                  # m wanted under belly / bumper (static + spring bounce + pitch)
    gap_clearance=0.017,              # m per side in a passage (C6 envelope)
    w_rate=0.05, h_rate=0.012,        # m/s width offset and lift actuator speeds
    settle_s=1.0,
    # zones
    lookahead=2.5,                    # m ahead of the robot centre (anticipatory)
    reactive_reach=0.45,              # m ahead of the robot centre (reactive: footprint front 0.24 + ToF reach)
    behind=0.35,                      # m behind the centre still considered (the robot is on it)
    bin=0.10,                         # m
    corridor=0.40,                    # m half width of the terrain corridor (widest wheel 0.346 + tyre)
    gap_search=0.80,                  # m half width searched for passage walls
    obstacle_h=0.10,                  # m above ground = wall / obstacle (not drivable)
    slope_cap_yield_m=0.0,            # change 40: side-slope lift cap yields to a clearance lift within this many m (0 = off)
    min_cells=6,
    edge_grad=0.70,
    map_res=0.05,                     # elevation map cell size, m                   # |gradient| above this (35 deg) is an edge cell, not a slope
    # thresholds
    side_on_deg=3.0,                  # below this a side slope is ignored
    tip_reserve_deg=10.0,             # RQ1 / A7 reserve
    grip_reserve_deg=2.0,
    grade_on_deg=3.0,
    climb_max_deg=-1.0,               # <= 0: derived at start-up from motor_model.yaml (climb_limit_from_motor: the
                                      # active variant's stall torque x efficiency / efficiency_override, the driver
                                      # preset, wheel r, URDF mass, climb_torque_margin) so a bench_fit variant
                                      # propagates. > 0: manual override. Above it: flag climb_limited.
    climb_torque_margin=0.9,          # use this share of the available wheel torque
    climb_v_batt=0.0,                 # V at the battery for the derivation; <= 0: cells x 3.7 V (nominal, conservative)
    v_climb=0.10,                     # m/s on grades between grade_on_deg and climb_max_deg (the motor is near stall)
    # climb caps that do not depend on the speed (24 Dec, 555 motor: its torque line exceeds grip, tip and the gearbox
    # rating): climb limit = min(motor at speed, gearbox / wheel effort torque, grip atan(mu) - grip_reserve_deg,
    # fore-aft tip - climb_tip_reserve_deg). P['climb_torque_deg'] (the torque cap as a grade) is set by the node.
    climb_tau_cap_nm=1.471,           # N m per wheel the drive train may deliver (GM37-555PM gearbox max momentary
                                      # 15 kg.cm); the node also caps it at the URDF wheel joint effort limit; <= 0: URDF only
    climb_tip_reserve_deg=5.0,        # deg kept below the static fore-aft tip angle (TipTable.fore_tip) on a climb
    step_on=0.020, step_climb_max=0.040,   # m; climb_max from the probe (see REPORT); above: flag step_too_high
    rough_on=0.010, rough_raise=0.020,
    hole_on=0.08, hole_max=0.20,      # m unseen band: >= hole_on is a ditch, >= hole_max swallows an axle
    hole_depth_assumed=0.06,
    mu_default=0.8,
    # speed caps (m/s)
    v_nominal=0.20, v_step=0.12, v_ditch=0.12, v_rough=0.15, v_side_lean=0.14, v_grip=0.10, v_slip=0.10,
    v_low_mu=0.15, low_mu=0.35, v_creep=0.04,
    stop_buffer=0.15,                 # m before a feature where the configuration must be complete
    # live margin
    margin_low=15.0, margin_crit=8.0,
    tip_crawl_v=0.06,                 # deadlock fix (24 Dec R1 lap 2): a roll / side-slope WIDTH wait at a live tip margin
    tip_crawl_margin_deg=20.0,        # >= tip_crawl_margin_deg crawls at tip_crawl_v instead of 0 (moving also lets the
                                      # stationary width gate pass); below it the wait stops the robot as before
    zero_cap_s=10.0,                  # speed cap 0 for this long without the robot moving 5 cm (and no margin_critical /
                                      # path_blocked) -> flag 'config_stalled' (mission_bt: impassable -> attempt /
                                      # recovery); <= 0 off
    lean=True,                        # leave lift travel for the corner leveler to lean (level) on slopes
    hysteresis_w=0.008, hysteresis_h=0.004,
    # direction-aware path check (24 Dec, blind reversing): looked along the actual travel direction (body frame
    # travel_body, rad: 0 forward, pi reversing, +-pi/2 sideways), footprint extent along / across it from the
    # rectangle half_length x (half_body_home + width)
    travel_body=0.0,                  # set per tick by reconfig_policy (direction of /cmd_vel or the BT heading)
    obstacle_stop=True,               # stop before an obstacle in the swept corridor (False: old behaviour)
    obstacle_stop_h=0.11,             # m above the ground plane / step: never drivable (belly 66 + lift 80 - 35)
    obstacle_stop_m=0.20,             # m between the footprint edge and the obstacle where the robot stops
    obstacle_check_m=1.2,             # m beyond the footprint edge searched
    obstacle_side_margin=0.0,         # m added either side of the swept corridor (passage clearance: gap logic)
    ground_pct=15.0,                  # path_clearance ground plane: start percentile of the smooth cells within 2 m
    ground_band=0.02,                 # ... least-squares refit on the cells within this of it (0 = old median plane)
    ground_back_m=0.2,                # m: the plane is fitted on the cells ahead of u > -this (travel side; < 0: all
    ground_side_m=0.15,               #    cells of the disc) and within ground_side_m beside the swept corridor
    obstacle_step_tol=0.02,           # m: a step-layer cell alone needs step >= stop_h + this, or also stop_h above
                                      #    the plane (rocks 25 Dec: the step layer is the largest drop to 16 neighbours,
                                      #    on a 1 cm noisy deck a 90 mm rock read 0.111: 27 of 40 noisy maps blocked)
    obstacle_edge_tol=0.06,           # m: cells this close inside the corridor edge count only if the obstacle is
                                      # one-sided; walls on BOTH sides (a passage) are the gap logic's (narrow /
                                      # gap_too_narrow): a 560 mm passage leaves 35 mm a side, under one 5 cm cell
    obstacle_min_cells=2,
    # mapfix (change_reasons/35, with 17): the stop test is discounted by the map sigma like the lift plan (step by
    # sqrt(2) k sigma, height above the plane by k sigma); 0 = the old undiscounted test
    obstacle_noise_k=1.0,
    # ... and confirmed over maps (reconfig_policy.ObstacleConfirm): a NEW obstacle stop / path_blocked counts only when
    # path_clearance sees it in obstacle_confirm_n of the last obstacle_confirm_m maps (within
    # obstacle_confirm_window_s, same travel heading); n <= 1 = off (every single map acts, the old behaviour)
    obstacle_confirm_n=2, obstacle_confirm_m=3, obstacle_confirm_window_s=1.0,
    obstacle_gain=0.8,                # 1/s: speed cap = gain x (clear - stop) (stops smoothly)
    blind_check_m=0.6,                # m beyond the footprint edge where the map must have cells
    blind_min_seen=0.3,               # share of the swept corridor cells that must be known
    v_blind=0.08,                     # m/s cap while driving into unmapped ground (<= 0: no cap)
    hole_outside_footprint=True,      # ditch rims only from seen ground outside the footprint (False: old rule)
    # policyfix (24 Dec): map noise, wall halo, requirement memory, IMU grade anchor (+ P['climb_curve'], set by
    # the node: [[v m/s, climb deg], ...] from climb_limit_from_motor; absent = the old fixed climb_max_deg rule)
    noise_k=1.0,                      # step / protrude / rough discounted by noise_k x the cell's map sigma (variance
                                      # layer: ~1.5 cm at 2-3 m) so depth / attitude noise far ahead is no step
    wall_margin_step=0.10,            # m: floor cells this close (across) to an obstacle cell (wall, log) are left out
    wall_margin_rough=0.225,          # of step / protrude (mixed depth pixels) and of rough (the mapper's rough is a
                                      # 5 x 5 std about a 5 x 5 mean: a wall shows up to 4 cells = 0.2 m away; walls read
                                      # as rough ground -> lift 40 mm in every passage)
    confirm_n=3,                      # observations of a terrain requirement (same kind, same odom spot) before it acts
    mem_hold_s=1.0,                   # s a confirmed requirement is kept after its last observation (no flip-flop)
    mem_match=0.15,                   # m: observations closer than this (odom) are the same requirement
    mem_n=5,                          # last observations per requirement; values = their median, flags = majority
    grade_trust_u=0.45,               # m: map grade up to here (footprint front + 0.2: out of the camera view, stitched
                                      # from older frames) replaced by the IMU grade under the robot; <= 0: off
    v_level=0.14,                     # m/s: corner_leveler leans only at or below its drive_level_speed (0.15): side
                                      # slope / roll / lean_settle caps never exceed this (<= 0: v_side_lean as before)
    lean_settle_m=0.01,               # m corner-lift spread (lean_settle cap: a lean left in after a slope, frozen at
    lean_settle_deg=1.5,              # speed) and deg of body tilt the lean ADDS (|body| - |ground| roll / pitch): on
                                      # above it, off below half of it; a lean that levels the body never caps
    lean_body_deg=2.0,                # lean-then-go: side slope / roll caps are v_level only while the leveler still has
    lean_sat_m=0.070,                 # work (body roll above this, off below half, and the lift spread below lean_sat_m,
                                      # i.e. not saturated; or a lean that adds tilt); else v_side_lean (lean frozen)
    lift_mem=True,                    # lift memory (lift_memory): the lift the terrain needed, stored on an odom grid
    lift_mem_res=0.20,                # m cell; while the travel direction is blind (reversing without a rear map, no
    lift_mem_keep_s=900.0,            # map) the stored lift along the corridor applies and the lift is never lowered;
    lift_mem_reach=1.5,               # m beyond the footprint edge. A wheel STUCK with the body low stores H_MAX there
    gap_mem=True,                     # passage memory (gap_memory, 25 Dec R6): the confirmed gap w_max on an odom grid;
    gap_mem_res=0.10,                 # m cell; it applies while any of it lies under the footprint (both travel
    gap_mem_keep_s=900.0,             # directions), so the width stays narrow until the TRAILING end left the passage
    width_dwell_s=3.0,                # stationary width gate (width_gate): while not driving, the width target changes at
    width_reverse_m=0.10,             # most once per width_dwell_s, and reverses direction only after the robot moved
    v_still=0.02,                     # width_reverse_m (no 250 <-> 500 mm limit cycle when parked; tip-critical exempt)
    width_reverse_persist_s=1.0,      # s a REVERSAL of the last width change must be wanted continuously (also driving:
                                      # Y2 meadow, target 236 <-> 476 mm every 0.1-0.2 s from a flickering gap)
    grade_reach=2.5,                  # m: map grade used up to here (robot-scale median of 3 bins); <= 0: old per bin
)


# ------------------------------------------------------------------ tip limits
class TipTable:
    """side / fore-aft static tip angle (deg) vs width offset and lift. From tip_model.TipModel.table() when the
    URDF is available (the A7-validated model the stability guard uses), else the guard's fixed-parameter formula."""

    def __init__(self, table=None, widths=None, lifts=None):
        self.widths = list(widths) if widths else [W_MIN, -0.06, 0.0, 0.054, W_MAX]
        self.lifts = list(lifts) if lifts else [0.0, 0.02, 0.04, 0.06, 0.08]
        self.side = self.fore = None
        if table:
            self.side = np.minimum(np.array(table['+y']), np.array(table['-y']))
            self.fore = np.minimum(np.array(table['+x']), np.array(table['-x']))
        else:
            hy = np.array(self.widths) + 0.238
            h = 0.1749 + 0.42 * np.array(self.lifts)
            loss = np.interp(self.widths, [-0.12, 0.0, 0.108], [5.3, 1.9, 1.4])
            self.side = np.degrees(np.arctan2(hy[:, None], h[None, :])) - loss[:, None]
            self.fore = np.degrees(np.arctan2(0.1403, h))[None, :].repeat(len(self.widths), 0) - 3.5

    def _bil(self, a, w, h):
        w = min(max(w, self.widths[0]), self.widths[-1])
        h = min(max(h, self.lifts[0]), self.lifts[-1])
        col = np.array([np.interp(h, self.lifts, a[i]) for i in range(len(self.widths))])
        return float(np.interp(w, self.widths, col))

    def side_tip(self, w, h):
        return self._bil(self.side, w, h)

    def fore_tip(self, w, h):
        return self._bil(self.fore, w, h)

    def width_for_side(self, phi_deg, h, reserve):
        """narrowest width offset with side tip - reserve >= phi (None if even the widest is not enough)."""
        for w in np.arange(W_MIN, W_MAX + 1e-9, 0.004):
            if self.side_tip(w, h) - reserve >= phi_deg:
                return float(w)
        return None

    def width_crossover(self, mu, h):
        """narrowest width whose tip limit reaches the slide limit atan(mu): widening past it buys nothing."""
        slide = math.degrees(math.atan(max(mu, 0.01)))
        for w in np.arange(W_MIN, W_MAX + 1e-9, 0.004):
            if self.side_tip(w, h) >= slide:
                return float(w)
        return W_MAX


# ------------------------------------------------------------------ terrain features
def features(cells, pose, heading, P, z_ref=None, u_max=None):
    """cells: dict of 1-D arrays x y z slope_deg step_m rough_m grad_x grad_y (odom). pose (x, y, yaw); heading:
    travel direction in odom (rad). Returns a list of bins (dicts, ascending u) and the ground reference z."""
    x, y = cells['x'], cells['y']
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = x - pose[0], y - pose[1]
    u = dx * c + dy * s
    v = -dx * s + dy * c
    u_max = P['lookahead'] if u_max is None else u_max
    sel = (u > -P['behind'] - 0.3) & (u < u_max + 0.3) & (np.abs(v) < P['gap_search'] + 0.1)
    u, v = u[sel], v[sel]
    z = cells['z'][sel]
    step = cells['step_m'][sel]
    rough = cells['rough_m'][sel]
    # vegetation (mapper's vegetation layer, 0 none / 1 veg / 2 confirmed / 3 proprioceptively blocked): vegetation alone
    # never makes a ditch -- tufts cast occlusion shadows (unseen bands) and their support estimate lies a little low
    vg = np.nan_to_num(cells['veg'][sel]) if 'veg' in cells else np.zeros_like(z)
    vegc = (vg >= 1) & (vg < 3)
    # map sigma per cell (variance layer; 0 if absent): step / protrude / rough are discounted by noise_k sigma
    var = cells['variance'][sel] if 'variance' in cells else np.zeros_like(step)
    sig = P.get('noise_k', 0.0) * np.sqrt(np.clip(np.nan_to_num(var), 0.0, None))
    step = np.where(np.isfinite(step), np.maximum(step - math.sqrt(2.0) * sig, 0.0), step)   # difference of 2 cells
    rough = np.sqrt(np.clip(rough * rough - sig * sig, 0.0, None))
    gv = -cells['grad_x'][sel] * s + cells['grad_y'][sel] * c          # lateral gradient (+ rises to the left)
    gu = cells['grad_x'][sel] * c + cells['grad_y'][sel] * s           # along-track gradient (+ uphill)
    cor0 = np.abs(v) <= P['corridor']
    edge_ok = np.isfinite(gv) & np.isfinite(gu) & (step < P['step_on']) & (np.hypot(gu, gv) < P['edge_grad'])
    b = P['bin']
    edges = np.arange(-P['behind'], u_max + 1e-9, b)
    out = []
    hy = P['half_track_home'] + P.get('width_now', 0.0)
    # where the wheels roll at the current width, across the actual travel direction (sideways: the tracks are at
    # +-half_wheelbase; forward / reverse: +-hy, identical to the pre-24-Dec band)
    tb = P.get('travel_body', 0.0)
    wv = [-sx * P['half_wheelbase'] * math.sin(tb) + sy * hy * math.cos(tb) for sx in (1, -1) for sy in (1, -1)]
    wheels = np.min([np.abs(v - w) for w in wv], axis=0) <= P['wheel_band'] if len(v) else np.zeros(0, bool)
    belly = np.abs(v) < P['belly_half_width']                   # the fixed chassis / battery tray
    prev_ground = None
    for e0 in edges:
        mg = (u >= e0) & (u < e0 + b)
        m0 = cor0 & mg
        d = dict(u=round(float(e0 + b / 2), 3), n=0)
        # cross / along slope over a 0.3 m window; edge cells (step layer, or steeper than a drivable slope) left out
        ok = cor0 & (u >= e0 - b) & (u < e0 + 2 * b) & edge_ok
        side = float(np.degrees(np.arctan(np.median(gv[ok])))) if ok.sum() >= P['min_cells'] else float('nan')
        grade = float(np.degrees(np.arctan(np.median(gu[ok])))) if ok.sum() >= P['min_cells'] else float('nan')
        tilt = math.tan(math.radians(side)) if math.isfinite(side) else 0.0
        if m0.sum() >= P['min_cells']:
            # ground: lower half of the detrended heights (walls / posts in the corridor are not ground)
            zd = z - v * tilt
            g0 = float(np.percentile(zd[m0], 30))
            m = m0 & (zd - g0 < P['obstacle_h'])
        else:
            m, g0 = m0, None
        n = int(m.sum())
        d['n'] = n
        if n >= P['min_cells']:
            zd_m = (z - v * tilt)[m]
            ground = float(np.median(zd_m))
            d['side_deg'], d['grade_deg'] = side, grade
            # wall halo: floor cells next to an obstacle cell (wall / log, > obstacle_h) carry mixed depth pixels
            # (step, protrude) and the wall inside the mapper's rough window: left out of those features
            near_s = near_r = np.zeros(len(v), bool)
            if g0 is not None and (P.get('wall_margin_step', 0) > 0 or P.get('wall_margin_rough', 0) > 0):
                # walls / logs beside the lane only: a rock under the belly is never a halo source
                mr = max(P.get('wall_margin_step', 0.0), P.get('wall_margin_rough', 0.0))
                ob = (np.abs(v) > P['belly_half_width']) & (np.abs(v) < P['gap_search']) & (u >= e0 - mr) \
                    & (u < e0 + b + mr) & (zd - g0 >= P['obstacle_h'])
                if ob.any():
                    idx = np.where(m)[0]
                    dmin = np.min(np.hypot(u[idx][:, None] - u[ob][None, :], v[idx][:, None] - v[ob][None, :]), axis=1)
                    near_s = np.zeros(len(v), bool); near_r = np.zeros(len(v), bool)
                    near_s[idx] = dmin < P.get('wall_margin_step', 0.0)
                    near_r[idx] = dmin < P.get('wall_margin_rough', 0.0)
            st = step[m & wheels & ~near_s]
            st = st[np.isfinite(st)]
            smax = float(st.max()) if len(st) else 0.0
            ref = prev_ground if prev_ground is not None else ground
            d['step_m'] = (1.0 if ground >= ref - 0.005 else -1.0) * smax
            rr = rough[m & ~near_r]
            rr = rr[np.isfinite(rr)]
            d['rough_m'] = float(np.percentile(rr, 90)) if len(rr) else 0.0
            mb = m & belly & ~near_s
            d['protrude_m'] = float(np.max(z[mb] - v[mb] * tilt - math.sqrt(2.0) * sig[mb]) - ground) if mb.sum() else 0.0
            d['ground'] = ground
            prev_ground = ground
        # passage walls: cells well above the (detrended) ground, inside or outside the corridor
        gref = d.get('ground', g0 if g0 is not None else prev_ground)
        if gref is not None:
            obst = mg & (z - (gref + v * tilt) > P['obstacle_h'])
            # policyfix: passage walls only beside the wheel tracks: a rock between the wheels (|v| < belly + wheel
            # band) is no wall (course rocks 85-90 mm + map noise read as a 50 mm 'gap' -> gap_too_narrow)
            obst &= np.abs(v) > P['belly_half_width'] + P['wheel_band']
            left = v[obst & (v > 0)]
            right = v[obst & (v < 0)]
        else:
            left = right = []
        if len(left) and len(right):
            d['gap_m'] = float(left.min() - right.max())
            d['gap_centre'] = float(0.5 * (left.min() + right.max()))
        else:
            d['gap_m'] = float('inf')
        out.append(d)
    if z_ref is None:
        under = [d['ground'] for d in out if 'ground' in d and abs(d['u']) < 0.25]
        z_ref = float(np.median(under)) if under else None
    # step direction from the ground on either side of the edge (the step layer marks only the high side)
    for i, d in enumerate(out):
        if abs(d.get('step_m', 0.0)) >= P['step_on']:
            before = [out[k]['ground'] for k in range(max(0, i - 2), i) if 'ground' in out[k]]
            after = [out[k]['ground'] for k in range(i + 1, min(len(out), i + 3)) if 'ground' in out[k]]
            if before and after:
                d['step_m'] = abs(d['step_m']) * (1.0 if np.mean(after) >= np.mean(before) - 0.5 * abs(d['step_m']) else -1.0)
    # dips: a short run of seen bins lower than the ground before and after it (a ditch seen from close up)
    for i in range(1, len(out)):
        if 'ground' not in out[i] or 'ground' not in out[i - 1]:
            continue
        if out[i]['ground'] < out[i - 1]['ground'] - 0.03:
            j = i
            while j < len(out) and 'ground' in out[j] and out[j]['ground'] < out[i - 1]['ground'] - 0.03:
                j += 1
            dip_veg = any(np.mean(vegc[cor0 & (u >= out[k]['u'] - b / 2) & (u < out[k]['u'] + b / 2)]) >= P.get('veg_dip_share', 0.3)
                          for k in range(i, j) if (cor0 & (u >= out[k]['u'] - b / 2) & (u < out[k]['u'] + b / 2)).any())
            if dip_veg and P.get('veg_dip_share', 0.3) < 1.0:
                for k in range(i, j):
                    out[k]['veg_dip_m'] = max(out[k].get('veg_dip_m', 0.0), (j - i) * b)
            elif j < len(out) and 'ground' in out[j] and (j - i) * b <= 0.5:
                for k in range(i, j):
                    out[k]['hole_m'] = max(out[k].get('hole_m', 0.0), (j - i) * b)
    # holes: unseen bands across the wheel corridor flanked by seen ground (the D435i cannot see into a ditch),
    # on map-resolution slices (a 120 mm ditch is only 2-3 cells long)
    r = P['map_res']
    foot_along = footprint_extent(P, tb, P.get('width_now', 0.0))[0] if P.get('hole_outside_footprint', True) else -1e9
    sl = np.arange(-P['behind'], u_max + 1e-9, r)
    wheel_band = cor0 & (np.abs(v) <= P['corridor'] - 0.05)
    full = 2 * (P['corridor'] - 0.05) / r
    cnt = np.histogram(u[wheel_band], bins=np.append(sl, sl[-1] + r))[0]
    seen = cnt >= 0.4 * full
    i = 0
    while i < len(sl):
        if not seen[i]:
            j = i
            while j < len(sl) and not seen[j]:
                j += 1
            # the seen slice before the band must lie outside the footprint (along the travel direction): stale cells
            # under the robot + the body's own sensor shadow (inverted / 3D lidar) are not a ditch rim (24 Dec)
            if i > 0 and j < len(sl) and sl[i - 1] >= foot_along:
                L = (j - i) * r
                # occlusion shadow of vegetation: vegetation cells in the corridor just before the band (tufts hide
                # the ground behind them from a camera ~0.3 m up) explain the unseen band; it is no ditch rim
                near = wheel_band & (u >= sl[i] - P.get('veg_shadow_m', 0.30)) & (u < sl[i])
                shadow = int(np.count_nonzero(vegc[near])) >= P.get('veg_shadow_cells', 3)
                key = 'veg_shadow_m' if shadow else 'hole_m'
                for d in out:
                    if d['u'] - b / 2 < sl[j] and d['u'] + b / 2 > sl[i]:
                        d[key] = max(d.get(key, 0.0), L)
            i = j
        else:
            i += 1
    return out, z_ref


def width_gate(gs, w, w_prev, t, pos, v, P, critical=False):
    """stationary width-target gate (24 Dec, anti limit cycle). Parked before a passage, two requirements that want
    different widths (gap: narrow, roll / grip: wide) made the target cycle 250 <-> 500 mm every ~4.5 s for minutes: the
    arms (and the steered wheels the width feed-forward rolls sideways) scrubbed at 4 x 5.5 A and the robot crept into
    the wall. While the commanded speed is below v_still the target changes at most once per width_dwell_s and never
    reverses its last change before the robot has moved width_reverse_m; driving, or a tip-critical margin, passes.
    gs: state dict (kept by the caller). -> (w, held flag or None)"""
    if w_prev is None or w == w_prev:
        gs['rev_since'] = None
        return w, None
    d = 1 if w > w_prev else -1
    if gs.get('t') is not None and d != gs['dir'] and not critical:
        if gs.get('rev_since') is None:
            gs['rev_since'] = t
        if t - gs['rev_since'] < P['width_reverse_persist_s']:
            return w_prev, 'width_hold_reverse'
    if v < P['v_still'] and not critical and gs.get('t') is not None:
        moved = math.hypot(pos[0] - gs['pos'][0], pos[1] - gs['pos'][1]) if pos is not None and gs.get('pos') is not None \
            else 0.0
        if t - gs['t'] < P['width_dwell_s'] or (d != gs['dir'] and moved < P['width_reverse_m']):
            return w_prev, 'width_hold_still'
    gs.update(t=t, dir=d, pos=None if pos is None else (float(pos[0]), float(pos[1])), rev_since=None)
    return w, None


def footprint_extent(P, travel_body, width=0.0):
    """(along, across) half extent of the body rectangle for a body-frame travel direction (rad)."""
    a, b = P['half_length'], P['half_body_home'] + width
    c, s = abs(math.cos(travel_body)), abs(math.sin(travel_body))
    return a * c + b * s, a * s + b * c


def obstacle_vcap(P, clear_m):
    """approach speed cap before a never-drivable obstacle clear_m ahead (gain x (clear - stop), 0 below v_creep);
    None if none within obstacle_check_m."""
    if not math.isfinite(clear_m):
        return None
    vo = max(0.0, clear_m - P['obstacle_stop_m']) * P['obstacle_gain']
    return 0.0 if vo < P['v_creep'] else vo


def path_clearance(cells, pose, heading, P, width=0.0):
    """direction-aware check of the swept corridor along the travel direction (odom heading, rad).
    -> dict(clear_m: free distance from the footprint edge to the first never-drivable cell (inf if none within
    obstacle_check_m), seen: known share of the corridor cells in the first blind_check_m, along / across extents).
    Obstacle cell: step layer >= obstacle_stop_h, or >= obstacle_stop_h above the ground plane under the robot AND
    steep or isolated (unknown / > edge_grad gradient: a smooth slope never counts)."""
    tb = math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))
    along, across = footprint_extent(P, tb, width)
    out = dict(clear_m=float('inf'), seen=None, along=round(along, 3), across=round(across, 3), travel_body=round(tb, 3))
    if cells is None or not len(cells['x']):
        out['seen'] = 0.0
        return out
    dx, dy = cells['x'] - pose[0], cells['y'] - pose[1]
    c, s = math.cos(heading), math.sin(heading)
    u, v = dx * c + dy * s, -dx * s + dy * c
    lat = across + P['obstacle_side_margin']
    win = (u > along - 0.05) & (u < along + P['obstacle_check_m']) & (np.abs(v) < lat)
    # ground plane under / around the robot: smooth, step-free cells within 1 m, detrended by the median gradient
    gx, gy, z = cells['grad_x'], cells['grad_y'], cells['z']
    smooth = np.isfinite(gx) & np.isfinite(gy) & (np.nan_to_num(cells['step_m']) < P['step_on']) \
        & (np.hypot(np.nan_to_num(gx), np.nan_to_num(gy)) < P['edge_grad'])
    d2 = dx * dx + dy * dy
    # rocks 25 Dec (e1_soak / R4, reverse at x 8.2 / 9.2): the map patch on the far side of the robot read 5 cm lower
    # than the travel side (map patches fused at different base z / attitude), the 1 m disc plane settled between them
    # (-0.105 vs deck -0.075) and a 90 mm rock stood 0.125 'above' it -> path_blocked for good. Obstacles stand on the
    # ground of the travel side: fit the plane there (u > -ground_back_m).
    # ... and within ground_side_m of the corridor: the disc also held the floor BESIDE a raised course (reconf slope
    # entry x 12.5: ground 0.25 m below the boards at |y| > 0.7 -> plane -0.25, clear 0 in the synthetic map)
    fwd = (u > -P['ground_back_m']) & (np.abs(v) < lat + P['ground_side_m']) if P['ground_back_m'] >= 0 \
        else np.ones(len(u), bool)
    near = (d2 < 1.0) & smooth & fwd
    if near.sum() < 10:                  # 3D lidar only (its ground ring starts 0.2-1 m out): look up to 2 m
        near = (d2 < 4.0) & smooth & fwd
    if near.sum() < 10:
        near = (d2 < 4.0) & smooth
    st = np.nan_to_num(cells['step_m'][win])
    # rocks margin (change_reasons/17 + 35): discount the stop test by the map sigma like features() does for the lift
    # plan (step: difference of 2 cells -> sqrt(2) sigma; above: 1 cell -> sigma), so a rock the lift can clear
    # (<= belly + H_MAX - clearance = 111 mm) is not stopped for depth noise; obstacle_noise_k 0 = the old test.
    # Paired with the n-of-m map confirm in reconfig_policy (ObstacleConfirm).
    kq = P.get('obstacle_noise_k', 1.0)
    sgw = kq * np.sqrt(np.clip(np.nan_to_num(cells['variance'][win]), 0.0, None)) if 'variance' in cells else np.zeros_like(st)
    st = np.maximum(st - math.sqrt(2.0) * sgw, 0.0)
    tol = P.get('obstacle_step_tol', 0.0)
    obst = st >= P['obstacle_stop_h'] + tol
    stp = st >= P['obstacle_stop_h']          # ... or step >= stop_h and also stop_h above the plane (below)
    if near.sum() >= 10:
        g0, g1 = float(np.median(gx[near])), float(np.median(gy[near]))
        z0 = float(np.median(z[near] - g0 * dx[near] - g1 * dy[near]))
        # lower envelope (3D lidar): its near ring is unseen, so box tops next to the robot can be most of the 'near'
        # cells, and the per-cell gradients of a sparse scan are noisy (rig 24 Dec: plane at the 0.12 m box top, or
        # tilted 2-13 deg on a flat floor). Obstacles stand ON the ground: start at a low percentile of the smooth
        # cells within 2 m, then least-squares refit the plane on the band within ground_band of it.
        # (policyfix 24 Dec: the cells 'near' already chose, 1 m or the 2 m fallback; always 2 m took the floor BESIDE
        # a raised deck / bank as the ground plane: reconf course at x 12.5, plane -0.257 m, every deck cell 0.25 m
        # 'above' it -> path_blocked for good)
        far = near
        if P['ground_band'] > 0 and far.sum() >= 10:
            A = np.stack([np.ones(len(z)), dx, dy], 1)
            zl = float(np.percentile(z[far] - g0 * dx[far] - g1 * dy[far], P['ground_pct']))
            sol = np.array([min(z0, zl), g0, g1])
            for _ in range(3):
                m = far & (np.abs(z - A @ sol) < P['ground_band'])
                if m.sum() < 10:
                    break
                sol = np.linalg.lstsq(A[m], z[m], rcond=None)[0]
            z0, g0, g1 = (float(q) for q in sol)
        above = z[win] - (z0 + g0 * dx[win] + g1 * dy[win]) - sgw
        gw = np.hypot(gx[win], gy[win])
        steep = ~np.isfinite(gw) | (gw > P['edge_grad'])
        # a high cell the ground does not reach continuously: an unknown gap before it (its foot is in the body's /
        # its own shadow) or a jump > obstacle_stop_h / 2 from the previous known profile bin. A ramp mapped all the
        # way stays drivable; one whose start is hidden counts as an obstacle (conservative).
        r = P['map_res']
        hi = above >= P['obstacle_stop_h']
        if hi.any():
            kb = np.floor((u[win] - along) / r).astype(np.int64)
            prof = {}
            for k, a_ in zip(kb, above):
                prof[k] = max(prof.get(k, -1e9), a_)
            prev, gap, jump, plateau = 0.0, 0, set(), False
            for k in range(-1, int(P['obstacle_check_m'] / r) + 1):
                if k not in prof:
                    gap += 1
                    continue
                high = prof[k] >= P['obstacle_stop_h']
                if high and (gap >= 2 or prof[k] - prev >= 0.5 * P['obstacle_stop_h']):
                    plateau = True                     # the jump ...
                plateau = plateau and high             # ... and the high bins behind it (the top of the box)
                if plateau:
                    jump.add(k)
                prev, gap = prof[k], 0
            steep |= np.isin(kb, list(jump))
        obst |= hi & (steep | stp)
        out['ground_z'] = round(z0, 3)
    # passage: obstacle cells in the outer band on both sides at the same u (+-0.15 m) are passage walls -> gap logic
    vw, uw = v[win], u[win]
    edge = obst & (np.abs(vw) > across - P['obstacle_edge_tol'])
    if edge.any():
        L, Rt = edge & (vw > 0), edge & (vw < 0)
        iu = uw[obst & ~edge]           # a full-width wall (obstacle between the two sides too) is no passage
        near_u = lambda a, b: np.min(np.abs(a[:, None] - b[None, :]), axis=1) < 0.15 if len(b) else np.zeros(len(a), bool)
        two = np.zeros(len(uw), bool)
        two[L] = near_u(uw[L], uw[Rt]) & ~near_u(uw[L], iu)
        two[Rt] = near_u(uw[Rt], uw[L]) & ~near_u(uw[Rt], iu)
        if two.any():
            out['passage_cells'] = int(two.sum())
            obst &= ~two
    if obst.sum() >= P['obstacle_min_cells']:
        uo = np.sort(u[win][obst])
        out['clear_m'] = round(float(max(0.0, uo[P['obstacle_min_cells'] - 1] - along)), 3)
        # published with the status: mission_bt caps its attempt / cautious speed floors with it (24 Dec)
        out['v_cap'] = round(obstacle_vcap(P, out['clear_m']), 3)
    # known share of the corridor right ahead (cells on a res grid inside the window)
    r = P['map_res']
    nb = (win & (u < along + P['blind_check_m'])).sum()
    full = max(1.0, (P['blind_check_m'] / r) * (2 * lat / r))
    out['seen'] = round(float(min(1.0, nb / full)), 3)
    return out


# ------------------------------------------------------------------ policy
class Policy:
    def __init__(self, params=None, tip=None):
        self.P = dict(DEFAULTS)
        if params:
            self.P.update(params)
        self.tip = tip or TipTable()

    def v_lean(self):
        """speed cap while leaning on a side slope: v_level (<= the corner leveler's drive_level_speed, 0.15 m/s: above
        it the leveler holds the lifts, a faster cap freezes the lean half-way) while the leveler still has work
        (lean_work), else v_side_lean: a finished or saturated lean is meant to stay frozen."""
        P = self.P
        if P['v_level'] > 0 and getattr(self, 'lean_work', True):
            return min(P['v_side_lean'], P['v_level'])
        return P['v_side_lean']

    def _lean_work(self, st):
        """True while the corner leveler can still improve the body roll: body roll > lean_body_deg (off below half)
        and the lean not saturated (lift spread < lean_sat_m), or the lean adds tilt (lean_settle_deg). Unknown roll:
        True (conservative: v_level)."""
        P = self.P
        roll = st.get('roll_deg')
        if roll is None:
            return True
        on = getattr(self, 'lean_work', True)
        k = 0.5 if on else 1.0
        ground = roll - st.get('lift_roll_deg', 0.0)
        added = abs(roll) - abs(ground)
        # saturated only matters while UNDER-leaned (body still tilts the ground's way); an over-lean unwinds
        stuck = st.get('lift_spread', 0.0) >= P['lean_sat_m'] and roll * ground > 0
        return bool((abs(roll) > P['lean_body_deg'] * k and not stuck) or added > P['lean_settle_deg'] * k)

    def climb_static(self, mu=None, h=0.0):
        """(deg, which): the speed-independent climb caps: drive-train torque (P['climb_torque_deg'], gearbox / wheel
        effort limit), grip atan(mu) - grip_reserve_deg, fore-aft tip at the current width / lift - climb_tip_reserve_deg."""
        P = self.P
        mu = P['mu_default'] if mu is None else mu
        caps = [(float(P.get('climb_torque_deg', 90.0)), 'torque'),
                (math.degrees(math.atan(max(mu, 0.01))) - P['grip_reserve_deg'], 'grip'),
                (self.tip.fore_tip(P.get('width_now', 0.0), h) - P['climb_tip_reserve_deg'], 'tip')]
        return min(caps)

    def climb_speed(self, grade, mu=None, h=0.0):
        """fastest speed (m/s) at which the robot climbs `grade` deg: the speed-dependent A5 motor line (P['climb_curve'])
        under the static caps (climb_static); None if not even at v_creep (self.climb_which: the binding limit)."""
        c = sorted(self.P['climb_curve'])
        vs, th = [float(a[0]) for a in c], [float(a[1]) for a in c]
        cap, which = self.climb_static(mu, h)
        self.climb_which = which if grade > cap else 'motor'
        if grade > min(cap, float(np.interp(self.P['v_creep'], vs, th))):
            return None
        if grade <= th[-1]:
            return float('inf')                 # climbs it at any speed of the curve (no cap)
        return float(np.interp(grade, th[::-1], vs[::-1]))

    def anchor_grade(self, bins, st):
        """IMU anchor of the map grade under the robot (policyfix). The cells under / just ahead of the robot are no
        longer in the camera view; they were stitched from frames of different times, and the mapper's base z
        (integrated along the mapped grade, camera height not following the lifts) drifts between those frames, so
        they read up to 5-8 deg too steep (Yosemite bank: map 5-7 deg, IMU / ground truth 1-2.6 deg; flat course after
        lowering: 7.7 deg). The IMU grade along the travel direction (body pitch / roll minus the lift pitch / roll the
        corner leveler adds) is the second estimate there, but it fails on a twist (20 deg twist-out: body pitch 4.5 deg
        on a path that is level at the centre). Bins with u <= grade_trust_u take the LESS steep of the two: a grade
        both see is real; one seen by only one of them is that sensor's error."""
        P = self.P
        self.grade_bias = None
        if not bins or st.get('pitch_deg') is None or P.get('grade_trust_u', 0) <= 0:
            return bins
        tb = P.get('travel_body', 0.0)
        nose = -st['pitch_deg'] - st.get('lift_pitch_deg', 0.0)          # ground nose-up under the robot
        left = (st.get('roll_deg') or 0.0) - st.get('lift_roll_deg', 0.0)   # ground left-up
        g_imu = math.cos(tb) * nose + math.sin(tb) * left
        under = [b['grade_deg'] for b in bins if abs(b['u']) <= P['half_length'] and math.isfinite(b.get('grade_deg', float('nan')))]
        if under:
            self.grade_bias = round(float(np.median(under)) - g_imu, 2)   # diagnostics (status)
        pick = lambda gm: min((gm, g_imu), key=abs)                          # noqa: E731
        return [dict(b, grade_deg=pick(b['grade_deg'])) if b['u'] <= P['grade_trust_u']
                and math.isfinite(b.get('grade_deg', float('nan'))) else b for b in bins]

    def remember(self, R, st, update):
        """requirement memory (policyfix): terrain requirements are stamped into an odom grid (bin-sized cells, one per
        kind). A requirement acts once seen in confirm_n ticks around that spot (a one-frame phantom never does), is
        kept mem_hold_s after its last sighting (no flip-flop when the map drops it for a frame), with its values the
        median of its last mem_n sightings and its flag by majority. Needs st pose / heading / t; else pass-through."""
        P = self.P
        pose, hd, t = st.get('pose'), st.get('heading'), st.get('t')
        if pose is None or hd is None or t is None or P.get('confirm_n', 1) <= 1 and P.get('mem_hold_s', 0) <= 0:
            return R
        mem = {k: list(v) for k, v in getattr(self, 'mem', {}).items()}
        c, s = math.cos(hd), math.sin(hd)
        g = P['bin']
        seen_now = set()
        for r in R:
            px, py = pose[0] + r['u'] * c, pose[1] + r['u'] * s
            key = (r['kind'], int(math.floor(px / g)), int(math.floor(py / g)))
            obs = mem.setdefault(key, [])
            if obs and obs[-1][0] == t:
                obs[-1] = (t, px, py, r) if r.get('flag') or not obs[-1][3].get('flag') else obs[-1]
            else:
                obs.append((t, px, py, r))
            mem[key] = obs[-P['mem_n']:]
            seen_now.add(key)
        vg = st.get('veg') or {}
        veg_on = P.get('veg_confirm_s', 0.0) > 0 and (vg.get('n') or 0) >= P.get('veg_min_cells', 15)
        damp = set(P.get('veg_damp_kinds', ()))
        # in vegetation a damped requirement is also held longer after its last sighting (veg_hold_s): Y2b v3 leg 1 still
        # toggled the lift 0 <-> 40 mm (rough, every ~1.5 s) with the 1 s hold
        hold = lambda k: max(P['mem_hold_s'], P.get('veg_hold_s', 0.0)) if veg_on and k[0] in damp else P['mem_hold_s']  # noqa: E731
        for k in [k for k, o in mem.items() if t - o[-1][0] > hold(k) or t < o[-1][0] - 1.0]:
            del mem[k]
        # grass fix (Y2b v2): in vegetation a gap / step / ditch / rough requirement changes the shape only after it was
        # seen continuously for veg_confirm_s around that spot (tuft remnants flicker in the map; the lift / width
        # flicked 0 <-> 74 mm, 476 <-> 250 mm). Obstacles (path_clearance) and proprioceptive requirements are not delayed.
        first = {k: v for k, v in getattr(self, 'mem_first', {}).items() if k in mem}
        for k in mem:
            first.setdefault(k, t)
        out = []
        for key, obs in mem.items():
            kind, ix, iy = key
            ticks = set()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for o in mem.get((kind, ix + dx, iy + dy), ()):
                        if t - o[0] <= hold(key) + 1e-6:
                            ticks.add(o[0])
            if len(ticks) < P['confirm_n']:
                continue
            if veg_on and kind in damp:
                t_first = min((first[(kind, ix + dx, iy + dy)] for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                               if (kind, ix + dx, iy + dy) in first), default=t)
                if t - t_first < P['veg_confirm_s'] - 1e-6:
                    continue
            px = float(np.mean([o[1] for o in obs])); py = float(np.mean([o[2] for o in obs]))
            u = (px - pose[0]) * c + (py - pose[1]) * s
            if u < -P['behind'] - g:
                continue
            rs = [o[3] for o in obs]
            m = dict(u=round(u, 3), kind=kind, mem=len(rs), fresh=key in seen_now)
            for f in ('val', 'w_min', 'w_max', 'h_min', 'h_max', 'v_cap'):
                vals = [x[f] for x in rs if x.get(f) is not None]
                if 2 * len(vals) >= len(rs) and vals:
                    m[f] = float(np.median(vals))
            fl = [x['flag'] for x in rs if x.get('flag')]
            if fl and 2 * len(fl) >= len(rs):
                m['flag'] = max(set(fl), key=fl.count)
            if any(x.get('no_wait') for x in rs):
                m['no_wait'] = True
            out.append(m)
        if update:
            self.mem = mem
            self.mem_first = first
        return out

    def requirements(self, bins, mu, h_plan):
        """-> list of dicts (u, kind, w_min, w_max, h_min, h_max, v_cap, flag) from terrain bins."""
        P = self.P
        R = []
        hx, hy0 = P['half_wheelbase'], P['half_track_home']
        for d in bins:
            u = d['u']
            if d.get('n', 0) >= P['min_cells']:
                side = d.get('side_deg', float('nan'))
                if math.isfinite(side) and abs(side) >= P['side_on_deg']:
                    phi = abs(side)
                    r = dict(u=u, kind='side_slope', val=round(side, 1), v_cap=self.v_lean() if P['lean'] else None)
                    w = self.tip.width_for_side(phi, h_plan, P['tip_reserve_deg'])
                    slide = math.degrees(math.atan(mu))
                    wx = self.tip.width_crossover(mu, h_plan)
                    if phi > slide - P['grip_reserve_deg']:
                        r['flag'] = 'grip_limited'
                        r['v_cap'] = P['v_grip']
                        w = wx if w is None else min(w, wx)
                    elif w is None:
                        r['flag'] = 'tip_limited'
                        w = W_MAX
                    r['w_min'] = w
                    # common lift to 0 on any side slope: it leaves the leveler all 80 mm to lean, and the static
                    # model (load-balancing agent, 11 Dec) puts the cost of a 40 mm base at 5-11 deg of tip margin
                    r['h_max'] = H_MIN
                    R.append(r)
                grade = d.get('grade_deg', float('nan'))
                if P.get('grade_reach', 0) > 0:
                    # robot-scale grade (policyfix): median over the bin and its neighbours (0.5 m, ~ the footprint),
                    # and none past grade_reach (map edge: few, far readings gave 4-6 deg on a 1.3 deg bank)
                    gs = [x.get('grade_deg', float('nan')) for x in bins if abs(x['u'] - u) <= P['bin'] * 1.01
                          and x.get('n', 0) >= P['min_cells']]
                    gs = [x for x in gs if math.isfinite(x)]
                    grade = float(np.median(gs)) if len(gs) >= 2 and u <= P['grade_reach'] else float('nan')
                curve = P.get('climb_curve')          # set by the node only when climb_max_deg is derived
                v_g = self.climb_speed(grade, mu, h_plan) if (curve and math.isfinite(grade) and grade > 0) else -1.0
                motor_cap = curve and math.isfinite(grade) and grade > 0 and (v_g is None or v_g < P['v_nominal'])
                if math.isfinite(grade) and (abs(grade) >= P['grade_on_deg'] or motor_cap):
                    r = dict(u=u, kind='grade', val=round(grade, 1))
                    if abs(grade) >= P['grade_on_deg']:
                        r['h_max'] = max(H_MIN, H_MAX - 2 * hx * math.tan(math.radians(abs(grade)))) if P['lean'] else H_MIN
                    if curve:
                        # speed-dependent motor limit (policyfix): the fastest speed at which the drive motors still
                        # climb this grade; climb_limited only if not even v_creep does, and only AHEAD of the
                        # wheels: on the grade the robot crawls on (stopping there rolls it back past the hold limit)
                        if v_g is None:
                            r['v_cap'] = P['v_creep']
                            r['limit'] = self.climb_which       # motor / torque / grip / tip
                            if u > P['half_length']:
                                r['flag'] = 'climb_limited'
                        elif v_g < P['v_nominal']:
                            r['v_cap'] = max(P['v_creep'], v_g)
                    else:
                        if grade > 0:
                            r['v_cap'] = P['v_climb']
                        if grade > min(P['climb_max_deg'] if P['climb_max_deg'] > 0 else CLIMB_FALLBACK_DEG,
                                       self.climb_static(mu, h_plan)[0]):
                            r['flag'] = 'climb_limited'
                    R.append(r)
                st = d.get('step_m', 0.0)
                if abs(st) >= P['step_on']:
                    need = abs(st) + P['clearance'] - P['belly_clearance']
                    r = dict(u=u, kind='step_up' if st > 0 else 'step_down', val=round(st, 3),
                             h_min=min(H_MAX, max(H_MIN, need + 0.02)), v_cap=P['v_step'])
                    if st > P['step_climb_max']:
                        r['flag'] = 'step_too_high'
                    R.append(r)
                pr = d.get('protrude_m', 0.0)
                rough = d.get('rough_m', 0.0)
                if rough >= P['rough_on'] or pr > P['belly_clearance'] - P['clearance'] - 0.02:
                    need = pr + P['clearance'] - P['belly_clearance']
                    hmin = max(need, 0.04 if rough >= P['rough_raise'] else 0.0)
                    R.append(dict(u=u, kind='rough', val=round(max(rough, pr), 3), h_min=min(H_MAX, max(H_MIN, hmin)),
                                  v_cap=P['v_rough']))
            if d.get('hole_m'):
                L = d['hole_m']
                if L >= P['hole_on']:
                    r = dict(u=u, kind='ditch', val=round(L, 2), v_cap=P['v_ditch'],
                             h_min=min(H_MAX, max(H_MIN, P['hole_depth_assumed'] * 0.5 + P['clearance']
                                                  - P['belly_clearance'] + 0.04)))
                    if L >= P['hole_max']:
                        r['flag'] = 'ditch_wide'
                    R.append(r)
            g = d.get('gap_m', float('inf'))
            if math.isfinite(g) and g < 2 * (P['half_body_home'] + W_MAX) + 2 * P['gap_clearance'] + 0.05:
                wmax = (g - 2 * P['gap_clearance'] - 2 * P['half_body_home']) / 2.0
                r = dict(u=u, kind='gap', val=round(g, 3), w_max=wmax)
                if wmax < W_MIN:
                    r['flag'] = 'gap_too_narrow'
                    r['w_max'] = W_MIN
                R.append(r)
        return R

    def slope_yield(self, R):
        """change 40 (25 Dec), opt-in: the side-slope 'lift to 0' cap is a preference (lean room for the leveler), so it
        yields to a belly-clearance lift needed within slope_cap_yield_m, if the tip model still finds a width for that
        slope at that lift. Applied to the REMEMBERED requirements (after remember(): confirmed and veg-damped), in both
        passes of decide(). Y2b_meadow_v10 return leg: 3 deg slope bins nearer than the 90 mm granite rocks held the
        lift at 0 until the rear edge was on the rocks -> path_blocked to the end. 0 = off (old behaviour)."""
        P = self.P
        y = P.get('slope_cap_yield_m', 0.0)
        if y <= 0:
            return R
        need = max((r['h_min'] for r in R if r['u'] <= y and (r.get('h_min') or H_MIN) > H_MIN
                    and r['kind'] in ('step_up', 'step_down', 'rough', 'ditch')), default=H_MIN)
        if need > H_MIN:
            for r in R:
                if r['kind'] == 'side_slope' and r.get('h_max') is not None and r['h_max'] < need and \
                        r.get('flag') != 'grip_limited' and math.isfinite(r.get('val', float('nan'))) and \
                        self.tip.width_for_side(abs(r['val']), need, P['tip_reserve_deg']) is not None:
                    r['h_max'] = need
                    r['yield'] = round(need, 3)
        return R

    def decide(self, bins, st):
        """bins: features() output (may be empty / None). st: live state dict with keys
           w, h (measured width offset and mean lift), v (speed, m/s), margin (deg or None), worst_edge ('+y'..),
           roll_deg, pitch_deg, mu (or None), slip_count, stuck (bool), cmd (dict from the BT or None).
        -> dict(width, height, speed_limit, ready, flags, reasons, active)"""
        P = self.P
        flags, reasons = set(), []
        cmd = st.get('cmd') or {}
        mu = st.get('mu') if st.get('mu') is not None else P['mu_default']
        self.lean_work = self._lean_work(st)          # lean-then-go (v_lean)
        if P['mode'] == 'fixed' or cmd.get('mode') == 'set':
            w = cmd.get('width', P['fixed_width']) if cmd.get('mode') == 'set' else P['fixed_width']
            h = cmd.get('height', P['fixed_height']) if cmd.get('mode') == 'set' else P['fixed_height']
            return self._out(w, h, None, st, flags, ['fixed' if P['mode'] == 'fixed' else 'bt_set'], [])
        reach = P['lookahead'] if P['mode'] == 'anticipatory' else P['reactive_reach']
        bins = self.anchor_grade([b for b in (bins or []) if b['u'] <= reach], st)
        # pass 1: lift interval (needs only terrain); pass 2: widths with the planned lift
        R1 = self.slope_yield(self.remember(self.requirements(bins, mu, P['default_height']), st, False))
        Hlo, Hhi = H_MIN, H_MAX
        for r in sorted(R1, key=lambda r: r['u']):
            lo, hi = max(Hlo, r.get('h_min', H_MIN)), min(Hhi, r.get('h_max', H_MAX))
            if lo <= hi + 1e-9:
                Hlo, Hhi = lo, hi
            else:   # conflicting: the nearer feature wins, the farther one waits until it is passed
                flags.add('height_conflict')
        h = min(max(P['default_height'], Hlo), Hhi)
        R = self.slope_yield(self.remember(self.requirements(bins, mu, h), st, True))
        # proprioceptive (both modes): the measured roll is a side slope under the robot
        roll = st.get('roll_deg')
        if roll is not None:
            # policyfix: the GROUND roll (body roll minus the lean the corner leveler adds with the lifts; a lean
            # frozen after a slope read as a 7.7 deg side slope on flat ground -> width / speed flip every tick),
            # on at side_on + 2 deg, off below side_on + 1 deg, width from the peak over mem_hold_s
            roll = roll - st.get('lift_roll_deg', 0.0)
            t = st.get('t')
            if t is not None:
                hist = [(a, b) for a, b in getattr(self, 'roll_hist', []) if t - P['mem_hold_s'] <= a <= t] + [(t, abs(roll))]
                self.roll_hist = hist
                on = getattr(self, 'roll_on', False)
                self.roll_on = abs(roll) >= P['side_on_deg'] + (1.0 if on else 2.0)
                peak = max(b for a, b in hist)
            else:
                self.roll_on, peak = abs(roll) >= P['side_on_deg'] + 2.0, abs(roll)
            if self.roll_on:
                w_need = self.tip.width_for_side(peak, h, P['tip_reserve_deg'])
                R.append(dict(u=0.0, kind='roll', val=round(roll, 1), w_min=W_MAX if w_need is None else w_need,
                              v_cap=self.v_lean() if P['lean'] else None))
        # policyfix: after a slope the corner lifts still hold the lean; the leveler only moves them at or below its
        # drive_level_speed, so stay at v_level until the lean has come back (else it stays frozen at speed)
        # (only while the lean makes the body MORE tilted than the ground: leveling on uneven ground never caps)
        # (ground roll = roll - lift_roll, ground pitch = pitch + lift_pitch: the signs anchor_grade uses)
        added = max((abs(st[a]) - abs(st[a] + k * st.get(b, 0.0)) for a, b, k in (('roll_deg', 'lift_roll_deg', -1.0),
                     ('pitch_deg', 'lift_pitch_deg', 1.0)) if st.get(a) is not None), default=0.0)
        on = getattr(self, 'settle_on', False)
        self.settle_on = st.get('lift_spread', 0.0) > P['lean_settle_m'] and \
            added > P['lean_settle_deg'] * (0.5 if on else 1.0)
        if P['lean'] and P['v_level'] > 0 and self.settle_on and \
                not any(r['kind'] in ('side_slope', 'roll') for r in R):
            R.append(dict(u=0.0, kind='lean_settle', val=round(added, 1), v_cap=P['v_level'], no_wait=True))
        # corner_leveler width hint (load-balancing profile: narrowest track that covers the ground roll with
        # leaning). The leveler never writes the width itself under this stack: its hint is one more requirement.
        if st.get('w_hint') is not None:
            R.append(dict(u=0.0, kind='leveler_hint', val=round(st['w_hint'], 3), w_min=min(W_MAX, st['w_hint']), no_wait=True))
        # live margin
        m = st.get('margin')
        if m is not None and m < P['margin_low']:
            r = dict(u=0.0, kind='margin', val=round(m, 1), h_max=max(H_MIN, st.get('h', 0.0) - 0.02), no_wait=True)
            if st.get('worst_edge') in ('+y', '-y'):
                r['w_min'] = min(W_MAX, st.get('w', 0.0) + 0.03)
            R.append(r)
            if m < P['margin_crit']:
                flags.add('margin_critical')
        if st.get('slip_count', 0) >= 2:
            R.append(dict(u=0.0, kind='slip', val=st['slip_count'], v_cap=P['v_slip'], no_wait=True))
            if any(r['kind'] in ('side_slope', 'roll') for r in R):
                flags.add('grip_limited')
        if st.get('mu') is not None and st['mu'] < P['low_mu']:
            R.append(dict(u=0.5, kind='low_mu', val=round(st['mu'], 2), v_cap=P['v_low_mu'], no_wait=True))
        # direction-aware path check (path_clearance along the travel direction): stop before a never-drivable
        # obstacle, creep into unmapped ground (reversing / sideways without a sensor that direction)
        cl = st.get('clear') or {}
        if P['obstacle_stop'] and math.isfinite(cl.get('clear_m', float('inf'))):
            vo = obstacle_vcap(P, cl['clear_m'])
            r = dict(u=0.0, kind='obstacle', val=cl['clear_m'], v_cap=vo, no_wait=True)
            if vo == 0.0:
                r['flag'] = 'path_blocked'
            R.append(r)
        if P['v_blind'] > 0 and cl.get('seen') is not None and cl['seen'] < P['blind_min_seen']:
            R.append(dict(u=0.0, kind='blind', val=cl['seen'], v_cap=P['v_blind'], no_wait=True, flag='blind_ahead'))
        R += veg_requirements(P, st.get('veg'))   # vegetation speed governor / motor limit (grass fix, see below)
        blind = (cl.get('seen') is not None and cl['seen'] < P['blind_min_seen']) or not bins
        R += self.lift_memory(R, st, blind)
        R += self.gap_memory(R, st)
        if not bins and st.get('w_target') is not None:
            # no map at all (stale cells): never widen on no information (R6 reverse leg, x 21.2: no_map -> the target
            # went home 250 -> 476 mm with the trailing end still between the passage walls -> wedged 182 s)
            R.append(dict(u=0.0, kind='blind_width', val=round(st['w_target'], 3), w_max=st['w_target'], no_wait=True))
        # intersect, nearest first; a farther requirement that conflicts waits until the nearer one is passed
        Wlo, Whi, Hlo, Hhi = W_MIN, W_MAX, H_MIN, H_MAX
        active = []
        for r in sorted(R, key=lambda r: r['u']):
            wlo, whi = max(Wlo, r.get('w_min', W_MIN)), min(Whi, r.get('w_max', W_MAX))
            hlo, hhi = max(Hlo, r.get('h_min', H_MIN)), min(Hhi, r.get('h_max', H_MAX))
            w_ok, h_ok = wlo <= whi + 1e-9, hlo <= hhi + 1e-9
            if not w_ok:
                flags.add('width_conflict')
            if not h_ok:
                flags.add('height_conflict')
            if not (w_ok or h_ok):
                r['pending'] = True
                continue
            if not (w_ok and h_ok):
                # policyfix: only the conflicting axis waits; the other still applies (a step just before a 20 deg
                # slope dropped the slope's whole requirement -> the width target fell to home while on the slope)
                r = {k: x for k, x in r.items() if k not in (('w_min', 'w_max') if not w_ok else ('h_min', 'h_max'))}
                r['pending'] = 'width' if not w_ok else 'height'
            if w_ok:
                Wlo, Whi = wlo, whi
            if h_ok:
                Hlo, Hhi = hlo, hhi
            active.append(r)
            if r.get('flag') and w_ok and h_ok:
                flags.add(r['flag'])
        w = min(max(P['default_width'], Wlo), Whi)
        h = min(max(P['default_height'], Hlo), Hhi)
        if st.get('stuck') or cmd.get('mode') == 'hold':
            w, h = st.get('w_target', st.get('w', 0.0)), st.get('h_target', st.get('h', 0.0))
            reasons.append('hold')
        reasons += sorted({r['kind'] for r in active})
        return self._out(w, h, active, st, flags, reasons, R)

    def gap_memory(self, R, st):
        """odom-grid memory of the passages (25 Dec, R6_live_lean_rep3: reversing out of passage 2 the gap requirement
        ended with the trailing end still between the walls (the walls beside / behind the body are in the lidar's
        self-filter zone and the map timed out: no_map), the width went home and the wheels wedged on the wall for
        182 s). Records each confirmed 'gap' w_max at its odom spot; while a stored spot lies under the footprint
        (+- along, +- across, at the current travel direction) its w_max is a requirement again, map or not."""
        P = self.P
        pose = st.get('pose_odom', st.get('pose'))
        hd, t = st.get('heading_odom', st.get('heading')), st.get('t')
        if not P.get('gap_mem') or pose is None or hd is None or t is None:
            return []
        mem = self.__dict__.setdefault('gprof', {})
        c, s, res = math.cos(hd), math.sin(hd), P['gap_mem_res']
        # never store a 'gap' read in vegetation (Y2b meadow v7z, 25 Dec: tufts either side read as passage walls on leg
        # 0, the memory forced width_conflict / gap_too_narrow and a 236 mm target on the reverse leg): a passage worth
        # remembering has solid walls; with a vegetation requirement active the gap is not recorded
        veg = any(r['kind'] == 'vegetation' for r in R) or bool((st.get('veg') or {}).get('veg_h'))
        for r in R:
            if r['kind'] == 'gap' and r.get('w_max') is not None and not veg:
                k = (int(round((pose[0] + r['u'] * c) / res)), int(round((pose[1] + r['u'] * s) / res)))
                old = mem.get(k)
                fresh = old is not None and t - old[1] < 5.0
                mem[k] = (min(old[0], r['w_max']) if fresh else r['w_max'], t)
        if len(mem) > 4000:
            for k in [k for k, e in mem.items() if t - e[1] > P['gap_mem_keep_s']]:
                del mem[k]
        along, across = footprint_extent(P, P.get('travel_body', 0.0), st.get('w', 0.0))
        wmax = None
        for (i, j), (w, tt) in mem.items():
            if t - tt > P['gap_mem_keep_s']:
                continue
            dx, dy = i * res - pose[0], j * res - pose[1]
            u, v = dx * c + dy * s, -dx * s + dy * c
            if abs(u) <= along + res and abs(v) <= across + res:
                wmax = w if wmax is None else min(wmax, w)
        return [] if wmax is None else [dict(u=0.0, kind='gap_memory', val=round(wmax, 3), w_max=wmax, no_wait=True)]

    def lift_memory(self, R, st, blind):
        """odom-grid memory of the lift the terrain asked for (24 Dec, Yosemite Y3: reversing over the rocks mapped on
        the way out, no rear map -> lift target 0, body on the 90 mm rocks, 4 x stuck / recovery / retry). Records the
        confirmed lift requirements (h_min of step / rough / protrude / ditch) at their odom spot, and H_MAX under the
        footprint when a wheel is STUCK with the body low (proprioceptive latch). Blind (corridor seen < blind_min_seen
        or no map): the stored lifts along the corridor (footprint .. + lift_mem_reach) are requirements again and the
        lift target is held (never lowered while blind). Not blind: only the STUCK latches apply (the map rules)."""
        P = self.P
        pose = st.get('pose_odom', st.get('pose'))
        hd, t = st.get('heading_odom', st.get('heading')), st.get('t')
        if not P.get('lift_mem') or pose is None or hd is None or t is None:
            return []
        mem = self.__dict__.setdefault('hprof', {})
        c, s, res = math.cos(hd), math.sin(hd), P['lift_mem_res']
        key = lambda x, y: (int(round(x / res)), int(round(y / res)))                  # noqa: E731
        for r in R:
            if r.get('h_min', 0.0) > 0.0 and r['kind'] in ('step_up', 'step_down', 'rough', 'protrude', 'ditch'):
                k = key(pose[0] + r['u'] * c, pose[1] + r['u'] * s)
                old = mem.get(k)
                keep = old is not None and (old[2] or t - old[1] < 5.0) and old[0] >= r['h_min']
                mem[k] = old if keep else (r['h_min'], t, False)
        along, across = footprint_extent(P, P.get('travel_body', 0.0), st.get('w', 0.0))
        if st.get('stuck') and st.get('h', 0.0) < H_MAX - 0.01:
            for a in np.arange(-along, along + 1e-9, res):
                mem[key(pose[0] + a * c, pose[1] + a * s)] = (H_MAX, t, True)
        if len(mem) > 4000:
            for k in [k for k, e in mem.items() if t - e[1] > P['lift_mem_keep_s']]:
                del mem[k]
        out = []
        for (i, j), (h, tt, latch) in mem.items():
            if t - tt > P['lift_mem_keep_s'] or not (blind or latch):
                continue
            dx, dy = i * res - pose[0], j * res - pose[1]
            u, v = dx * c + dy * s, -dx * s + dy * c
            if -along - res <= u <= along + P['lift_mem_reach'] and abs(v) <= across + res:
                out.append(dict(u=round(max(0.0, u), 3), kind='lift_memory', val=round(h, 3), h_min=h))
        if blind and st.get('h_target') is not None and st['h_target'] > H_MIN:
            out.append(dict(u=0.0, kind='blind_hold', val=st['h_target'], h_min=st['h_target'], no_wait=True))
        return out

    def _out(self, w, h, active, st, flags, reasons, R):
        P = self.P
        w = min(max(w, W_MIN), W_MAX)
        h = min(max(h, H_MIN), H_MAX)
        # speed governor: reach the configuration stop_buffer before each active feature
        t_w = abs(w - st.get('w', w)) / P['w_rate']
        t_h = abs(h - st.get('h', h)) / P['h_rate']
        t_rem = max(t_w, t_h)
        ready = t_w < P['hysteresis_w'] / P['w_rate'] + 0.2 and t_h < P['hysteresis_h'] / P['h_rate'] + 0.2
        v = P['v_nominal']
        caps = []
        # configuration still missing: the COMMANDED target (st w_target / h_target) is short of the requirement by the
        # node's hysteresis or more (the node then commands it: same test as its 'abs(w - w0) < hysteresis' hold), or
        # the actuator still lags that target by more than the hysteresis. Deadlock fix (24 Dec R1 lap 2): the measured
        # width 0.0998 vs w_min 0.108 asked for a wait, while the node kept the target 0.100 (0.108 - 0.100 = 0.0079999
        # < hysteresis 0.008): it never commanded the widening -> speed 0 for 60+ s on the 20 deg slope.
        wn, hn = st.get('w', 0.0), st.get('h', 0.0)
        wt, ht = st.get('w_target', wn), st.get('h_target', hn)
        hw, hh = P['hysteresis_w'], P['hysteresis_h']
        for r in active or []:
            if r.get('v_cap') is not None and r['u'] < 1.2:   # the feature's own speed cap, from 1 m before it
                v = min(v, r['v_cap'])
                if r['kind'] not in caps:
                    caps.append(r['kind'])
            needs_w = ('w_min' in r and r['w_min'] > wn + hw and (r['w_min'] - wt >= hw or wt - wn > hw)) or \
                      ('w_max' in r and r['w_max'] < wn - hw and (wt - r['w_max'] >= hw or wn - wt > hw))
            needs_h = ('h_min' in r and r['h_min'] > hn + hh and (r['h_min'] - ht >= hh or ht - hn > hh)) or \
                      ('h_max' in r and r['h_max'] < hn - hh and (ht - r['h_max'] >= hh or hn - ht > hh))
            if (needs_w or needs_h) and not r.get('no_wait'):
                d = r['u'] - footprint_extent(P, P.get('travel_body', 0.0), st.get('w', 0.0))[0] - P['stop_buffer']
                tr = (t_rem + P['settle_s'])
                va = d / tr if d > 0 else 0.0
                if va < P['v_creep']:
                    va = 0.0
                if r['kind'] in ('roll', 'side_slope') and needs_w and not needs_h and \
                        st.get('margin') is not None and st['margin'] >= P['tip_crawl_margin_deg']:
                    va = max(va, P['tip_crawl_v'])      # widen while crawling: a healthy margin never parks the robot
                v = min(v, va)
                if 'wait_' + r['kind'] not in caps:
                    caps.append('wait_' + r['kind'])
        if 'margin_critical' in flags:
            v = 0.0
        # zero-cap watchdog: a 0 cap that lasts with no BT stop reaches the BT as 'config_stalled' (impassable set)
        t, pose = st.get('t'), st.get('pose_odom', st.get('pose'))
        z = self.__dict__.setdefault('zero_cap', {})
        if v > 0.0 or t is None or P['zero_cap_s'] <= 0 or flags & {'margin_critical', 'path_blocked'}:
            z.clear()
        else:
            if not z or (pose is not None and z.get('pose') is not None and
                         math.hypot(pose[0] - z['pose'][0], pose[1] - z['pose'][1]) > 0.05):
                z.update(t=t, pose=None if pose is None else (float(pose[0]), float(pose[1])))
            if t - z['t'] > P['zero_cap_s']:
                flags.add('config_stalled')
        return dict(width=round(w, 4), height=round(h, 4), speed_limit=round(v, 3), ready=bool(ready),
                    t_remaining=round(t_rem, 2), flags=sorted(flags), reasons=reasons, caps=caps,
                    active=[{k: (round(x, 3) if isinstance(x, float) else x) for k, x in r.items()} for r in (active or [])][:12])


# ------------------------------------------------------------------ vegetation (grass fix, 24 Dec)
# With veg_enabled the elevation map carries the SUPPORT surface under tall grass (z / step / slope: what the wheels
# roll on) plus per-cell veg (0 none, 1 vegetation, 2 confirmed by the wheels, 3 impassable for this motor), veg_h
# (vegetation height) and crr (rolling-resistance estimate: prior, learned from the wheel torques). Here:
#   vegetation_ahead()  summary of the swept corridor ahead (travel direction)
#   veg_requirements()  speed cap in vegetation (v_veg / v_veg_tall, and the highest speed at which the motors still
#                       give crr m g: a DC motor gives more torque at lower speed, thrust(v) from motor_model.yaml),
#                       flags veg_drag_marginal (advisory: predicted drag above the thrust at the slowest speed, the
#                       wheels decide) and veg_motor_limited (impassable: the wheels stalled at the torque limit in
#                       this vegetation, veg 3 ahead of the footprint)
VEG_DEFAULTS = dict(
    veg_check_m=1.0,          # m ahead of the footprint edge
    veg_min_cells=15,         # vegetation cells in the corridor before it counts (a few stray cells never do)
    v_veg=0.15,               # m/s in vegetation: support / hidden obstacles are seen late, at short range
    v_veg_tall=0.10,          # m/s in vegetation at least veg_tall_h high
    veg_tall_h=0.30,          # m
    veg_thrust_margin=1.0,    # motor thrust x this must cover crr m g
    veg_block_min_cells=3,
    veg_shadow_m=0.30,        # an unseen band with >= veg_shadow_cells vegetation cells this close before it: shadow
    veg_shadow_cells=3,
    veg_dip_share=0.3,        # a 'dip' bin with at least this share of vegetation cells is no ditch (1.0: off)
    veg_confirm_s=1.5,        # s a terrain requirement must persist before it acts while vegetation is ahead (0: off)
    veg_hold_s=0.0,           # s a confirmed damped requirement is kept after its last sighting in vegetation
                              # (0: mem_hold_s; v4 ran 3.0 and the lift latched at 62-80 mm)
    veg_damp_kinds=['gap', 'step_up', 'step_down', 'ditch', 'rough', 'protrude'],
)
DEFAULTS.update(VEG_DEFAULTS)


def thrust_table(cfg, variant='', mass=None, consts=None, v_batt=0.0,
                 speeds=(0.03, 0.05, 0.08, 0.10, 0.12, 0.15, 0.20, 0.30, 0.40)):
    """-> ([(v m/s, total drive force N of the 4 motors)], mass kg) on the steady line of the A5 motor model."""
    out, m = [], None
    for v in speeds:
        _, info = climb_limit_from_motor(cfg, variant, mass, v, 1.0, v_batt, consts=consts)
        r = float(dict(cfg['motor_model']).get('wheel_radius', 0.040))
        out.append((v, round(4 * info['tau_wheel_nm'] / r, 3)))
        m = info['mass_kg']
    return out, m


def vegetation_ahead(cells, pose, heading, P, width=0.0):
    """vegetation in the swept corridor (under the footprint + veg_check_m ahead along heading) or None."""
    if cells is None or 'veg' not in cells or not len(cells['x']):
        return None
    tb = math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))
    along, across = footprint_extent(P, tb, width)
    dx, dy = cells['x'] - pose[0], cells['y'] - pose[1]
    c, s = math.cos(heading), math.sin(heading)
    u, v = dx * c + dy * s, -dx * s + dy * c
    win = (u > -along) & (u < along + P['veg_check_m']) & (np.abs(v) < across + 0.05)
    veg = np.nan_to_num(cells['veg'])
    sel = win & (veg >= 1)
    under = win & (u < along)
    out = dict(n=int(sel.sum()), share=round(float(sel.sum()) / max(1, int(win.sum())), 3),
               under=round(float((veg[under] >= 1).mean()), 2) if under.any() else 0.0)
    if sel.any():
        out['u'] = round(float(max(0.0, u[sel].min() - along)), 3)
        out['veg_h'] = round(float(np.median(cells['veg_h'][sel])), 3)
        cr = cells['crr'][sel]
        cr = cr[np.isfinite(cr)]
        out['crr'] = round(float(np.median(cr)), 4) if len(cr) else None
        out['n_ok'] = int((sel & (veg == 2)).sum())
        blk = win & (veg >= 3) & (u > along - 0.05)      # ahead of the front edge (backing out stays allowed)
        out['n_block'] = int(blk.sum())
        if blk.sum() >= P['veg_block_min_cells']:
            ub = np.sort(u[blk])
            out['block_m'] = round(float(max(0.0, ub[P['veg_block_min_cells'] - 1] - along)), 3)
    return out


def veg_requirements(P, vg):
    """vegetation_ahead() summary -> requirement dicts (speed caps, flags)."""
    if not vg or vg.get('n', 0) < P['veg_min_cells']:
        return []
    tall = (vg.get('veg_h') or 0.0) >= P['veg_tall_h']
    r = dict(u=vg.get('u', 0.0), kind='vegetation', val=vg.get('veg_h'), v_cap=P['v_veg_tall'] if tall else P['v_veg'],
             no_wait=True)
    tab, m, crr = P.get('veg_thrust'), P.get('veg_mass'), vg.get('crr')
    if tab and m and crr:
        need = crr * m * G
        ok = [vv for vv, F in tab if F * P['veg_thrust_margin'] >= need]
        r['drag_n'] = round(need, 2)
        if ok:
            r['v_cap'] = min(r['v_cap'], max(ok))
        else:
            r['v_cap'] = min(r['v_cap'], tab[0][0])
            r['flag'] = 'veg_drag_marginal'
    R = [r]
    if vg.get('block_m') is not None:
        R.append(dict(u=vg['block_m'], kind='veg_block', val=vg.get('n_block'), no_wait=True, flag='veg_motor_limited'))
    return R
