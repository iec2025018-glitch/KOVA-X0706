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
     ditch        raise (belly clearance at the rim while one wheel is down), slow down; flag ditches >= wheelbase
     grade        lower (fore/aft tip and leveler pitch travel); flag grades above the drive motors' climb limit
     default      lower and home width (lowest CoG, fastest)
     live margin  below margin_low: lower and widen toward the worst edge; below margin_crit: flag for the BT
     slip         slow; with a side slope flag grip-limited
   Anticipation (E3): requirements ahead are applied when the robot is within lookahead of them (anticipatory:
   2.5 m, reactive: footprint + 0.2 m, i.e. what the ToFs / wheels feel), and a speed governor slows (or stops)
   the robot so the configuration is reached before the feature arrives.
"""
import math

import numpy as np

W_MIN, W_MAX = -0.120, 0.108          # width offset (arm travel per side), m

KGCM = 0.0980665
CLIMB_FALLBACK_DEG = 4.0              # only if motor_model.yaml cannot be read (catalogue 330 rpm, A5)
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
    obstacle_min_cells=2,
    obstacle_gain=0.8,                # 1/s: speed cap = gain x (clear - stop) (stops smoothly)
    blind_check_m=0.6,                # m beyond the footprint edge where the map must have cells
    blind_min_seen=0.3,               # share of the swept corridor cells that must be known
    v_blind=0.08,                     # m/s cap while driving into unmapped ground (<= 0: no cap)
    hole_outside_footprint=True,      # ditch rims only from seen ground outside the footprint (False: old rule)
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
            st = step[m & wheels]
            st = st[np.isfinite(st)]
            smax = float(st.max()) if len(st) else 0.0
            ref = prev_ground if prev_ground is not None else ground
            d['step_m'] = (1.0 if ground >= ref - 0.005 else -1.0) * smax
            rr = rough[m]
            rr = rr[np.isfinite(rr)]
            d['rough_m'] = float(np.percentile(rr, 90)) if len(rr) else 0.0
            mb = m & belly
            d['protrude_m'] = float(np.max(z[mb] - v[mb] * tilt) - ground) if mb.sum() else 0.0
            d['ground'] = ground
            prev_ground = ground
        # passage walls: cells well above the (detrended) ground, inside or outside the corridor
        gref = d.get('ground', g0 if g0 is not None else prev_ground)
        if gref is not None:
            obst = mg & (z - (gref + v * tilt) > P['obstacle_h'])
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
            if j < len(out) and 'ground' in out[j] and (j - i) * b <= 0.5:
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
                for d in out:
                    if d['u'] - b / 2 < sl[j] and d['u'] + b / 2 > sl[i]:
                        d['hole_m'] = max(d.get('hole_m', 0.0), L)
            i = j
        else:
            i += 1
    return out, z_ref


def footprint_extent(P, travel_body, width=0.0):
    """(along, across) half extent of the body rectangle for a body-frame travel direction (rad)."""
    a, b = P['half_length'], P['half_body_home'] + width
    c, s = abs(math.cos(travel_body)), abs(math.sin(travel_body))
    return a * c + b * s, a * s + b * c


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
    near = (dx * dx + dy * dy < 1.0) & np.isfinite(gx) & np.isfinite(gy) & (np.nan_to_num(cells['step_m']) < P['step_on']) \
        & (np.hypot(np.nan_to_num(gx), np.nan_to_num(gy)) < P['edge_grad'])
    st = np.nan_to_num(cells['step_m'][win])
    obst = st >= P['obstacle_stop_h']
    if near.sum() >= 10:
        g0, g1 = float(np.median(gx[near])), float(np.median(gy[near]))
        z0 = float(np.median(z[near] - g0 * dx[near] - g1 * dy[near]))
        above = z[win] - (z0 + g0 * dx[win] + g1 * dy[win])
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
        obst |= hi & steep
        out['ground_z'] = round(z0, 3)
    if obst.sum() >= P['obstacle_min_cells']:
        uo = np.sort(u[win][obst])
        out['clear_m'] = round(float(max(0.0, uo[P['obstacle_min_cells'] - 1] - along)), 3)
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
                    r = dict(u=u, kind='side_slope', val=round(side, 1), v_cap=P['v_side_lean'] if P['lean'] else None)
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
                if math.isfinite(grade) and abs(grade) >= P['grade_on_deg']:
                    r = dict(u=u, kind='grade', val=round(grade, 1),
                             h_max=max(H_MIN, H_MAX - 2 * hx * math.tan(math.radians(abs(grade)))) if P['lean'] else H_MIN)
                    if grade > 0:
                        r['v_cap'] = P['v_climb']
                    if grade > (P['climb_max_deg'] if P['climb_max_deg'] > 0 else CLIMB_FALLBACK_DEG):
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

    def decide(self, bins, st):
        """bins: features() output (may be empty / None). st: live state dict with keys
           w, h (measured width offset and mean lift), v (speed, m/s), margin (deg or None), worst_edge ('+y'..),
           roll_deg, pitch_deg, mu (or None), slip_count, stuck (bool), cmd (dict from the BT or None).
        -> dict(width, height, speed_limit, ready, flags, reasons, active)"""
        P = self.P
        flags, reasons = set(), []
        cmd = st.get('cmd') or {}
        mu = st.get('mu') if st.get('mu') is not None else P['mu_default']
        if P['mode'] == 'fixed' or cmd.get('mode') == 'set':
            w = cmd.get('width', P['fixed_width']) if cmd.get('mode') == 'set' else P['fixed_width']
            h = cmd.get('height', P['fixed_height']) if cmd.get('mode') == 'set' else P['fixed_height']
            return self._out(w, h, None, st, flags, ['fixed' if P['mode'] == 'fixed' else 'bt_set'], [])
        reach = P['lookahead'] if P['mode'] == 'anticipatory' else P['reactive_reach']
        bins = [b for b in (bins or []) if b['u'] <= reach]
        # pass 1: lift interval (needs only terrain); pass 2: widths with the planned lift
        R1 = self.requirements(bins, mu, P['default_height'])
        Hlo, Hhi = H_MIN, H_MAX
        for r in sorted(R1, key=lambda r: r['u']):
            lo, hi = max(Hlo, r.get('h_min', H_MIN)), min(Hhi, r.get('h_max', H_MAX))
            if lo <= hi + 1e-9:
                Hlo, Hhi = lo, hi
            else:   # conflicting: the nearer feature wins, the farther one waits until it is passed
                flags.add('height_conflict')
        h = min(max(P['default_height'], Hlo), Hhi)
        R = self.requirements(bins, mu, h)
        # proprioceptive (both modes): the measured roll is a side slope under the robot
        roll = st.get('roll_deg')
        if roll is not None and abs(roll) >= P['side_on_deg'] + 2.0:
            w_need = self.tip.width_for_side(abs(roll), h, P['tip_reserve_deg'])
            R.append(dict(u=0.0, kind='roll', val=round(roll, 1), w_min=W_MAX if w_need is None else w_need,
                          v_cap=P['v_side_lean'] if P['lean'] else None))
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
            vo = max(0.0, cl['clear_m'] - P['obstacle_stop_m']) * P['obstacle_gain']
            vo = 0.0 if vo < P['v_creep'] else vo
            r = dict(u=0.0, kind='obstacle', val=cl['clear_m'], v_cap=vo, no_wait=True)
            if vo == 0.0:
                r['flag'] = 'path_blocked'
            R.append(r)
        if P['v_blind'] > 0 and cl.get('seen') is not None and cl['seen'] < P['blind_min_seen']:
            R.append(dict(u=0.0, kind='blind', val=cl['seen'], v_cap=P['v_blind'], no_wait=True, flag='blind_ahead'))
        R += veg_requirements(P, st.get('veg'))   # vegetation speed governor / motor limit (grass fix, see below)
        # intersect, nearest first; a farther requirement that conflicts waits until the nearer one is passed
        Wlo, Whi, Hlo, Hhi = W_MIN, W_MAX, H_MIN, H_MAX
        active = []
        for r in sorted(R, key=lambda r: r['u']):
            wlo, whi = max(Wlo, r.get('w_min', W_MIN)), min(Whi, r.get('w_max', W_MAX))
            hlo, hhi = max(Hlo, r.get('h_min', H_MIN)), min(Hhi, r.get('h_max', H_MAX))
            if wlo > whi + 1e-9:
                flags.add('width_conflict'); r['pending'] = True
                continue
            if hlo > hhi + 1e-9:
                flags.add('height_conflict'); r['pending'] = True
                continue
            Wlo, Whi, Hlo, Hhi = wlo, whi, hlo, hhi
            active.append(r)
            if r.get('flag'):
                flags.add(r['flag'])
        w = min(max(P['default_width'], Wlo), Whi)
        h = min(max(P['default_height'], Hlo), Hhi)
        if st.get('stuck') or cmd.get('mode') == 'hold':
            w, h = st.get('w_target', st.get('w', 0.0)), st.get('h_target', st.get('h', 0.0))
            reasons.append('hold')
        reasons += sorted({r['kind'] for r in active})
        return self._out(w, h, active, st, flags, reasons, R)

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
        for r in active or []:
            if r.get('v_cap') is not None and r['u'] < 1.2:   # the feature's own speed cap, from 1 m before it
                v = min(v, r['v_cap'])
                if r['kind'] not in caps:
                    caps.append(r['kind'])
            needs_w = ('w_min' in r and r['w_min'] > st.get('w', 0.0) + P['hysteresis_w']) or \
                      ('w_max' in r and r['w_max'] < st.get('w', 0.0) - P['hysteresis_w'])
            needs_h = ('h_min' in r and r['h_min'] > st.get('h', 0.0) + P['hysteresis_h']) or \
                      ('h_max' in r and r['h_max'] < st.get('h', 0.0) - P['hysteresis_h'])
            if (needs_w or needs_h) and not r.get('no_wait'):
                d = r['u'] - footprint_extent(P, P.get('travel_body', 0.0), st.get('w', 0.0))[0] - P['stop_buffer']
                tr = (t_rem + P['settle_s'])
                va = d / tr if d > 0 else 0.0
                if va < P['v_creep']:
                    va = 0.0
                v = min(v, va)
                if 'wait_' + r['kind'] not in caps:
                    caps.append('wait_' + r['kind'])
        if 'margin_critical' in flags:
            v = 0.0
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
    veg_min_cells=6,          # vegetation cells in the corridor before it counts
    v_veg=0.15,               # m/s in vegetation: support / hidden obstacles are seen late, at short range
    v_veg_tall=0.10,          # m/s in vegetation at least veg_tall_h high
    veg_tall_h=0.30,          # m
    veg_thrust_margin=1.0,    # motor thrust x this must cover crr m g
    veg_block_min_cells=3,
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
