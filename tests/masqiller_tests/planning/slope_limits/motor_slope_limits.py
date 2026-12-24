#!/usr/bin/env python3
"""Motor-limited climbable / holdable grade for masqiller -> terrain_layer overlay (README.md in this folder).

  python3 motor_slope_limits.py                 # table for the 330 rpm variants (eta 0.297 vendor, eta 0.6 band)
  python3 motor_slope_limits.py --write         # also (re)write the nav2 overlays terrain_motor_<variant>.yaml
  python3 motor_slope_limits.py --variants a,b --v-batt 11.1 --crr 0.015
  python3 motor_slope_limits.py --write-v2      # direction-aware + fail-fast overlays (README "v2"):
        terrain_motor_<variant>_dir.yaml     param-only (no build): 75 deg crossing cap, downhill-capped
        terrain_motor_<variant>_critic.yaml  MPPI MasqillerSlopeCritic (package masqiller_slope_critic must be built)
        terrain_motor_<variant>_planner.yaml _critic + the direction-aware global planner SlopeLatticePlanner
                                             (package masqiller_slope_planner must be built) as GridBased
  python3 motor_slope_limits.py --write-v2 --v2-suffixes planner   # only the _planner overlays (12 Dec)
  python3 motor_slope_limits.py --write-ideal-planner              # terrain_motor_ideal_planner.yaml: base
        nav2_params (no motor model) + SlopeLatticePlanner with the base terrain_layer uphill/stability limits

Motor constants mirror motor_model.py motor_constants() (datasheet form): R = V_nom / I_stall,
Ko = Kt N = (V_nom - I0 R) / w0, eta = tau_stall / (Ko (I_stall - I0)) unless efficiency_override.
Per wheel (4 wheels share the load equally, load_sharing common), gearbox-output quantities:
  available drive torque at wheel speed w:  tau(w) = Ko eta ((V - Ko w) / (R + R_drv) - I0)
  load on an along-track grade theta:       (m g r / 4) (sin theta + Crr cos theta)
"""
import argparse
import math
import os

import yaml

# 11 Dec 19:3x (gate_rubicon1_slope2critic_b3 0/10 analysis): score creep segments (min_speed 0.005; 0.03 let a
# 0.03 m/s creep up forbidden grades unscored), 0.5 s segments (step 5) against cross-slope heading jitter, and
# downhill free only up to the re-climbable grade (climb at 0.1 m/s) so MPPI's survivors don't sink the robot into
# bowls it can't leave. Applied to the 330rpm (eta0.297) critic overlay; eta06 kept as-is for the b4 comparison.
CRIT_STEP, CRIT_MIN_SPEED, DOWN_FREE_RECLIMB = 5, 0.005, True
# 24 Dec 2026 (555 motor default, gm37_555pm_12v_250rpm_enc): a strong motor gives motor-limited grades far above what
# the wheels / body allow (555 1:19: hold 71 deg, climb@0.1 58 deg). Overlays must never RAISE a limit above wheel grip
# or the base stability table, so every motor grade that goes into an overlay is capped at GRIP_MAX_DEG (= lat_max, the
# loose-ground grip figure of nav2_params / limits_v2) and foreaft_limit_deg at the base nav2_params table per lift.
# The JGB37-520 variants (all grades < 20 deg) produce byte-identical overlays.
GRIP_MAX_DEG = 20.0
CAP_NOTE = ''         # header line written when grip_cap changed a value (main())
BASE_FOREAFT = None    # base nav2_params local terrain_layer foreaft_limit_deg (main() loads it from --base-dir)


def grip_cap(L):
    """copy of limits() with the grade entries capped at GRIP_MAX_DEG (raw values stay in L for the printout)."""
    c = dict(L)
    for k in ('hold', 'climb', 'cruise', 'cont', 'iso', 'down_drive', 'down_brake', 'down_cont', 'down_stop'):
        c[k] = min(c[k], GRIP_MAX_DEG)
    return c


def foreaft(deg):
    """overlay foreaft_limit_deg for the three lifts: the motor value, never above the base stability table."""
    base = BASE_FOREAFT or [deg] * 3
    return [round(min(deg, b), 1) for b in base]

MM = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml')
OUT = os.path.expanduser('~/ros2_ws/src/masqiller_navigation/config')
KGCM, RPM, G = 0.0980665, 2 * math.pi / 60, 9.81


def constants(v):
    N = float(v['ratio']); vn = float(v.get('v_nom', 12.0)); i0 = float(v.get('no_load_current_a', 0.08))
    R = vn / float(v['stall_current_a'])
    ko = (vn - i0 * R) / (float(v['no_load_rpm']) * RPM)              # = Kt N, output side
    eta = float(v['efficiency_override']) if 'efficiency_override' in v else \
        float(v['stall_torque_kgcm']) * KGCM / (ko * (float(v['stall_current_a']) - i0))
    return dict(N=N, R=R, Ko=ko, I0=i0, eta=min(max(eta, 0.05), 1.0))


def grade(tau, w_load, crr):
    """steepest along-track grade (deg) with tau >= w_load (sin th + crr cos th)."""
    a = tau / w_load
    if a <= crr:
        return 0.0
    return math.degrees(math.asin(min(1.0, a / math.hypot(1.0, crr))) - math.atan(crr))


def limits(c, m, r, v_batt, r_drv, crr, v_cruise, v_crawl, cross_deg, t_max=120.0, t_amb=25.0, r_th=15.0,
           a_stop=0.6):
    R = c['R'] + r_drv; ko, eta, i0 = c['Ko'], c['eta'], c['I0']
    # back-drive gain (motor_model roll-back, 11 Dec): mesh eta_g 0.6, 3 stages -> eta_bg = (2 - 1/eta_g^(1/3))^3;
    # k_m = eta/eta_g (motor torque-per-amp shortfall). G_b = k_m/eta_bg scales every back-driven (downhill) torque;
    # capped at 1 so the optimistic variants keep their (conservative) old downhill limits.
    _eg = 0.6; _ebg = (2.0 - 1.0 / _eg ** (1.0 / 3.0)) ** 3; gb = min(1.0, min(1.0, eta / _eg) / _ebg)
    wl = m * G * r / 4.0
    tau = lambda v: ko * eta * ((v_batt - ko * v / r) / R - i0)          # noqa: E731
    dT = t_max - t_amb                                                   # winding at t_max: R up, Kt down
    i_cont = math.sqrt(dT / r_th / (c['R'] * (1 + 0.00393 * dT) + r_drv))
    tau_cont = ko * (1 - 0.002 * dT) * eta * (i_cont - i0)
    out = dict(eta=eta, Ko=ko, R=R, tau_stall=tau(0.0), tau_crawl=tau(v_crawl), tau_cruise=tau(v_cruise),
               hold=grade(tau(0.0), wl, crr), climb=grade(tau(v_crawl), wl, crr), cruise=grade(tau(v_cruise), wl, crr),
               i_cont=i_cont, cont=grade(tau_cont, wl, crr),
               # downhill: reverse-drive braking at standstill (motor_model step(): no eta on the brake path), and
               # BRAKE/DISABLE (terminals shorted/open, standstill): only Coulomb friction Ko I0 holds
               down_drive=grade(gb * ko * (v_batt / R + i0), wl, -crr), down_brake=grade(gb * ko * i0, wl, -crr),
               # v2 (slope2, 11 Dec): thermal-continuous braking (I_cont, no eta) and the steepest descent on which
               # drive-brake still stops at a_stop (the swerve_driver / MPPI 0.6 m/s^2 ramp): static + m a r / 4
               down_cont=grade(gb * ko * (1 - 0.002 * dT) * i_cont, wl, -crr),
               down_stop=grade(gb * ko * (v_batt / R + i0) - m * a_stop * r / 4.0, wl, -crr), gb=gb)
    # isotropic (any heading) lethal: steepest slope that still has an along-track grade <= climb when crossed at
    # >= cross_deg off the fall line (tan(along) = tan(slope) cos(angle off the fall line))
    out['iso'] = math.degrees(math.atan(math.tan(math.radians(out['climb'])) / math.cos(math.radians(cross_deg))))
    return out


def overlay(variant, L, margin=2.0):
    tl = lambda: {'slope_free_deg': round(L['cruise'], 1),
          # slope term lethal = slopeLimit - slope_margin, slopeLimit = min(fore/aft table, side table): one flat
          # fore/aft value caps every heading at `iso`; the side-slope stability table still applies if lower
          'slope_margin_deg': margin,
          'foreaft_lift_m': [0.0, 0.04, 0.08],
          'foreaft_limit_deg': foreaft(L['iso'] + margin),
          'uphill_free_deg': round(L['cruise'], 1),
          'uphill_full_deg': round(L['climb'], 1),
          'uphill_cost': 180.0,
          'uphill_lethal': True}   # noqa: E731
    return {cm: {cm: {'ros__parameters': {'terrain_layer': tl()}}} for cm in ('local_costmap', 'global_costmap')}


def limits_v2(L, cross_dir=75.0, lat_free=15.0, lat_max=20.0):
    """Direction-aware limits (slope2). Along the travel direction: uphill = motor (speed dependent: hold at 0,
    climb@crawl, cruise@cruise), downhill = braking (free to the thermal-continuous brake grade, forbidden above
    the grade where drive-brake can still stop at 0.6 m/s^2), lateral = wheel side grip (no motor torque; 20 deg =
    the loose-ground figure in nav2_params, soft from 15). Body stability stays in the costmap (side/fore-aft
    tables). iso_dir: param-only isotropic cap = climb when crossed >= cross_dir off the fall line, but never above
    the downhill limit (without the critic nothing else stops a too-steep descent)."""
    iso = math.degrees(math.atan(math.tan(math.radians(L['climb'])) / math.cos(math.radians(cross_dir))))
    down_max = round(L['down_stop'], 1)
    return dict(up_speed=[0.0, 0.1, 0.3], up_deg=[round(L['hold'], 1), round(L['climb'], 1), round(L['cruise'], 1)],
                down_free=round(min(L['down_cont'], down_max), 1), down_max=down_max,
                lat_free=lat_free, lat_max=lat_max, iso_dir=round(min(iso, down_max), 1), iso75=iso)


# 24 Dec 2026 (portability, WSL2 / other users): BT paths are emitted as a launch-time token, not an absolute path.
# nav.launch.py motor_overlay() replaces PKG_SHARE_TOKEN with the masqiller_navigation share dir (the BT xmls are
# installed with config/), so the overlays work on any username / clone. Was os.path.join(OUT, ...) (/home/<user>/...).
PKG_SHARE_TOKEN = '$(find-pkg-share masqiller_navigation)'
BT_FAILFAST = PKG_SHARE_TOKEN + '/config/bt_nav_to_pose_failfast.xml'
# bundle (h): global terrain_layer cost for cells the D435i has not seen (0 = off = free). 60 -> Smac 2D travel x1.48 at
# cost_travel_multiplier 2: plans prefer seen terrain but can still explore. Emitted into the GLOBAL costmap of the
# _dir and _critic overlays only (README.md "unseen_cost").
UNSEEN_COST_GLOBAL = 60.0
# robot mass for the limits: URDF 14.957 kg + electronics:=true with the bundle's default battery (large, 3S 5000 mAh,
# 0.40 kg side pocket) = 15.587 kg (bundle/checks/check_battery.py). Was 15.38 (small 2200 mAh pack) until 11 Dec.
ROBOT_MASS_KG = 15.587


def failfast():
    """Fail fast (slope2): no-progress abort in ~50 sim-s instead of 107-160 (6 recoveries x 2 x 15 s)."""
    return {
        'controller_server': {'ros__parameters': {'progress_checker': {
            'plugin': 'nav2_controller::SimpleProgressChecker',
            'required_movement_radius': 0.25, 'movement_time_allowance': 8.0}}},
        # PKG_SHARE_TOKEN path, resolved by nav.launch.py (was an absolute source path)
        'bt_navigator': {'ros__parameters': {'default_nav_to_pose_bt_xml': BT_FAILFAST}},
    }


def overlay_dir(L, V, margin=2.0):
    tl = lambda: {'slope_free_deg': round(L['cruise'], 1), 'slope_margin_deg': margin,  # noqa: E731
                  'foreaft_lift_m': [0.0, 0.04, 0.08], 'foreaft_limit_deg': foreaft(V['iso_dir'] + margin),
                  'uphill_free_deg': round(L['cruise'], 1), 'uphill_full_deg': round(L['climb'], 1),
                  'uphill_cost': 180.0, 'uphill_lethal': True}
    o = {cm: {cm: {'ros__parameters': {'terrain_layer': tl()}}} for cm in ('local_costmap', 'global_costmap')}
    o['global_costmap']['global_costmap']['ros__parameters']['terrain_layer']['unseen_cost'] = UNSEEN_COST_GLOBAL
    return _deep(o, failfast())


def overlay_critic(L, V, critics):
    # costmap: steps / roughness / body stability (base nav2_params tables) only. Local: no uphill term and slope
    # cost only near the grip limit (the critic owns along-track grades). Global (Smac 2D is isotropic): non-lethal
    # slope + robot->cell uphill cost so the planner prefers flat / level routes; the critic is the hard limit.
    o = {'local_costmap': {'local_costmap': {'ros__parameters': {'terrain_layer': {
            'slope_free_deg': V['lat_free'], 'uphill_cost': 0.0, 'uphill_lethal': False}}}},
         'global_costmap': {'global_costmap': {'ros__parameters': {'terrain_layer': {
             'slope_free_deg': round(L['cruise'], 1), 'uphill_free_deg': round(L['cruise'], 1),
             'uphill_full_deg': round(L['climb'], 1), 'uphill_cost': 180.0, 'uphill_lethal': False,
             'unseen_cost': UNSEEN_COST_GLOBAL}}}},
         'controller_server': {'ros__parameters': {'FollowPath': {
             'critics': critics + ['MasqillerSlopeCritic'],
             'MasqillerSlopeCritic': {
                 'enabled': True, 'cost_weight': 20.0, 'forbidden_cost': 10000.0, 'trajectory_point_step': CRIT_STEP,
                 'cells_topic': '/elevation_map/cells', 'resolution': 0.05, 'max_age': 2.0, 'min_speed': CRIT_MIN_SPEED,
                 'uphill_speed_mps': V['up_speed'], 'uphill_max_deg': V['up_deg'], 'uphill_soft_fraction': 0.5,
                 'downhill_free_deg': min(V['down_free'], V['up_deg'][1]) if DOWN_FREE_RECLIMB else V['down_free'], 'downhill_max_deg': V['down_max'],
                 'lateral_free_deg': V['lat_free'], 'lateral_max_deg': V['lat_max']}}}}}
    return _deep(o, failfast())


def _deep(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict):
            _deep(a[k], v)
        else:
            a[k] = v
    return a


# 12 Dec: direction-aware (switchback) global planner, package masqiller_slope_planner (README "planner").
# Search settings shared by every _planner overlay; the limits come from the motor model (limits_v2) or the base
# terrain_layer (ideal). uphill_weight 2: soft climb cost from 50 % of the limit, i.e. per metre of height a 1 deg
# grade costs 57, 1.5 deg 76, 2 deg 86 (x length / tan): mild preference for gentle legs without the 2-5x detours
# of weight 4 (rubicon_planner_offline.py). lattice_reach 4 = 48 travel directions (steepest non-contour move 76 deg
# off the fall line: a 2 deg limit can switchback planes up to 8.2 deg). sample_step 0.025 = half a map cell, so every
# 5 cm cell a segment crosses is checked (0.05 missed rock spikes: gate_rubicon1_slope2planner_p1).
# BT: IsGoalNearby 4.0 -> 0.5 m so legs < 4 m are replanned at 1 Hz on the growing terrain memory (p1 goal 1 kept its
# first plan, made with 26 % of the leg unseen).
# unknown_fill_radius 1.0: unseen cells with >= 5 % seen cells in their 2 x 2 m box take the mean seen gradient
# (hard limits + grade costs, still the unseen cost). p2 goals 4+: the route left the goal-3 spot straight up an unseen
# 9-12 deg slope (seen ground around: 6-8 deg), 82 % of the plan unknown; every wheel stalled (motors at 92-100 C).
# attitude_fill_radius 0.8: unseen cells within 0.8 m of the robot take the plane of its own attitude (p3: with the
# box fill only, the route from the goal-3 spot still left up the unseen fall line; the camera faced away and a spin
# on 10-11 deg is beyond the motor).
BT_FAILFAST_REPLAN = PKG_SHARE_TOKEN + '/config/bt_nav_to_pose_failfast_replan.xml'
BT_REPLAN = PKG_SHARE_TOKEN + '/config/bt_nav_to_pose_replan.xml'
PLANNER_SEARCH = {
    'plugin': 'masqiller_slope_planner::SlopeLatticePlanner',
    'cells_topic': '/elevation_map/cells', 'grade_resolution': 0.05, 'memory_size_m': 40.0, 'max_age': 5.0,
    'lattice_resolution': 0.1, 'lattice_reach': 4, 'sample_step': 0.025, 'grade_window': 0.45, 'search_margin': 6.0,
    'threads': 4, 'uphill_weight': 2.0, 'downhill_weight': 1.0, 'lateral_weight': 1.0, 'unseen_cost': 0.5,
    'min_known_fraction': 0.5, 'costmap_weight': 1.0, 'lethal_cost': 253, 'allow_unknown': True, 'turn_cost': 0.02,
    'hairpin_cost': 0.5, 'start_clear_radius': 0.35, 'start_violation_cost': 20.0, 'tolerance': 0.25,
    'max_planning_time': 1.5, 'max_expansions': 4000000, 'shortcut': True, 'shortcut_slack': 0.02,
    'shortcut_window': 60, 'path_resolution': 0.05, 'hysteresis': 0.1, 'hysteresis_radius': 0.15,
    'unknown_fill_radius': 1.0, 'unknown_fill_min_share': 0.05, 'attitude_fill_radius': 0.8, 'attitude_max_deg': 30.0}


# MPPI PathAngleCritic (forward preference): the elevation map comes from the FRONT D435i only, but the omni MPPI crabs
# and reverses without turning, so it drove legs it had never seen (gate_rubicon1_slope2planner_p1 goals 3-5: the
# cloud had no cells at or behind the robot; planner and critic were optimistic on unknown terrain and the robot
# stalled on an unseen climb). Turn the body towards the path 4 poses (0.2 m) ahead when it is > 0.6 rad off
# (inside the +-43 deg HFOV); off within 0.5 m of the goal (GoalAngleCritic there).
PATH_ANGLE = {'enabled': True, 'cost_power': 1, 'cost_weight': 4.0, 'offset_from_furthest': 4,
              'threshold_to_consider': 0.5, 'max_angle_to_furthest': 0.6, 'mode': 0}

# 12 Dec motor-aware nav (planning/MOTOR_AWARE_NAV_12DEC.md): MOTOR_HEADING_LOCK True = the motor _planner overlays
# drop PathAngleCritic and hold the goal heading for the whole leg (holonomic translation, no turning).
# Evidence (real drvA2 trace, goal 4 from the goal-3 spot): PathAngleCritic turned the body towards a south-going
# switchback plan (yaw 101 -> 0 deg in 10 s, vx < 0 and vy while turning) and the robot slid 0.9 m into the hollow at
# (-6.0, -0.8) (pitch 9-14 deg); there MPPI then commanded vy +0.12 with wz +0.3-0.4 rad/s for 40 s (path heading
# north, body facing east): wheel requests of opposite sign (spin part) at 0.3-0.55 N m load vs 0.09 N m available,
# motor output 0 on every sample. On 5+ deg ground the JGB37-520 cannot spin (mechanism B: 0.11-0.18 N m per wheel vs
# ~0.10), so every PathAngleCritic turn at a switchback hairpin, and every turn back to the goal yaw, is beyond the
# motor; MPPI's Omni model assumes the turn happens and keeps asking for it. A swerve base can follow the switchback
# with a fixed heading: a hairpin is only a change of the translation direction.
#  - PathAngleCritic off;
#  - wz_std 0.3 -> 0.05, wz_max 1.2 -> 0.3 rad/s: MPPI samples almost no rotation (0.3 rad/s = 0.08 m/s at the wheels,
#    enough to trim slip-induced heading drift while translating);
#  - GoalAngleCritic threshold_to_consider 0.5 -> 50 m: the goal yaw is held over the whole leg (gate goals: yaw =
#    the start heading, so the body never has to turn at a goal on a slope). TwirlingCritic (10) stays.
# Cost: the front D435i sees only the goal-heading side; the planner's unknown fill (unknown_fill_radius, attitude
# fill) and unseen cost handle the rest (the reason PathAngleCritic was added, p1, predates both fills).
MOTOR_HEADING_LOCK = True
HEADING_LOCK = {'wz_std': 0.05, 'wz_max': 0.3, 'GoalAngleCritic': {'threshold_to_consider': 50.0}}
# MOTOR_STALL_MEMORY True = the motor _planner overlays turn on the MasqillerSlopeCritic stall memory (C++,
# masqiller_slope_critic stall_memory.hpp). Heading-lock gate gate_rubicon1_slope2planner_maw1: with the body fixed
# north the camera never sees the cells beside / behind the robot, and MPPI held one translation for 15-25 s into a
# 4-7 deg local climb (heightmap) on unknown cells: wheels stalled (load 0.19-0.97 N m vs 0.08-0.09), 117 s of such
# steady stalls in the run, goals 4-7 aborted 105. A command that keeps its direction for stall_time while the robot
# stays within 5 cm is recorded; trajectories heading within 35 deg of it from within 0.35 m get stall_cost, so
# MPPI tries the next best direction after 2 s instead of waiting for the 8 s progress abort.
# RESULT (gate_rubicon1_slope2planner_maw2, stall memory on): S9.7 A105 68.0 (0.18 m short) A105 57.1 (0.20 m short)
# A105 86.6 A105 60.0, stopped after goal 5. Near goals 2 and 3 the last 0.15-0.2 m stalled for real (load 0.3-0.5 N m)
# and the record then blocked the goal direction; at goal 4 the robot slid backwards (blind, pitch up to 18 deg) down the
# planner's south-east route and the records then only left downhill directions open (robot ended at (-4.3, -0.1),
# 0.2 m below goal 3). It does not help this course: OFF. The C++ stays (opt-in, default off).
MOTOR_STALL_MEMORY = False
STALL_MEMORY = {'stall_memory': True, 'stall_cmd_topic': '/cmd_vel_nav', 'stall_time': 2.0, 'stall_max_move': 0.05,
                'stall_cone_deg': 35.0, 'stall_radius': 0.35, 'stall_forget_dist': 1.0, 'stall_ttl': 90.0,
                'stall_cost': 2000.0}


def planner_block(up_max, up_fallback, soft_frac, down_free, down_max, lat_free, lat_max, bt):
    gb = dict(PLANNER_SEARCH)
    gb.update({'uphill_max_deg': float(up_max), 'fallback_uphill_max_deg': float(up_fallback),
               'uphill_soft_fraction': float(soft_frac), 'downhill_free_deg': float(down_free),
               'downhill_max_deg': float(down_max), 'lateral_free_deg': float(lat_free),
               'lateral_max_deg': float(lat_max)})
    # global costmap: the planner owns the grades (direction-aware) and the unseen cost (its own terrain memory), so
    # the terrain layer keeps steps / roughness / stability / obstacles: no robot->cell uphill term, slope cost only
    # near the grip limit (as the local costmap of the _critic overlay), no unseen cost (no double counting).
    gc = {'global_costmap': {'global_costmap': {'ros__parameters': {'terrain_layer': {
        'slope_free_deg': float(lat_free), 'uphill_cost': 0.0, 'uphill_lethal': False, 'unseen_cost': 0.0}}}}}
    return _deep(gc, {'planner_server': {'ros__parameters': {'GridBased': gb}},
                      'bt_navigator': {'ros__parameters': {'default_nav_to_pose_bt_xml': bt}}})


def overlay_planner(L, V, critics, base_fp=None):
    """_critic overlay + SlopeLatticePlanner as GridBased. Hard uphill = cruise limit (0.3 m/s: margin for MPPI
    heading jitter against the critic's speed-dependent limit), fallback = climb at 0.1 m/s when no route exists;
    downhill / lateral = the critic's values. With base_fp (the base nav2_params FollowPath block) and ROTATION_SHIM
    on: MPPI wrapped in the RotationShimController (see ROTATION_SHIM)."""
    o = overlay_critic(L, V, critics)
    fp = o['controller_server']['ros__parameters']['FollowPath']
    if MOTOR_HEADING_LOCK:
        import copy
        _deep(fp, copy.deepcopy(HEADING_LOCK))
    else:
        fp['critics'] = fp['critics'] + ['PathAngleCritic']
        fp['PathAngleCritic'] = dict(PATH_ANGLE)
    crit = fp['MasqillerSlopeCritic']
    if MOTOR_STALL_MEMORY:
        crit.update(STALL_MEMORY)
    o = _deep(o, planner_block(V['up_deg'][2], V['up_deg'][1], 0.5, crit['downhill_free_deg'],
                               crit['downhill_max_deg'], V['lat_free'], V['lat_max'], BT_FAILFAST_REPLAN))
    if base_fp is not None and ROTATION_SHIM_ON:
        o = wrap_rotation_shim(o, base_fp)
    return o


# 12 Dec follow-up (FOLLOWUP_12DEC.md): rotate in place at the start of a goal, then drive. Real-motor gate traces: on
# 87 % of the control cycles where MPPI combined rotation with translation and some module's direction came within
# 20 deg of sideways, the swerve_driver wheel request was 0: the steering joints are limited to +-90 deg (URDF), so a
# module whose travel direction crosses sideways must swing ~140 deg to the other end, the common steer gate holds
# every wheel meanwhile, and MPPI's vx sign jitter at standstill restarts the swing every cycle (live probe: modules
# slewing end to end, wheel request 0 on 34 of 45 1-s samples, robot not moving; p4 / p4trace goals 3-10). A pure
# spin keeps every module at its fixed tangent angle (+-30 deg), so it never swings. Nav2's RotationShimController:
# when the first path of a goal is > 0.6 rad off the heading 0.5 m ahead (the PathAngleCritic threshold) it spins in
# place to within 0.3 rad, then hands over to MPPI.
#  - rotate_to_heading_once: only for the first path of a goal. p6 (every new path, goal heading by the shim):
#    within 0.1 m of goal 1 a replan put the 'heading 0.5 m ahead' on the goal point itself, the shim spun the robot
#    40 deg away from the goal yaw and stalled there (spin on 5 deg: 0.17 N m per wheel > 0.10 available).
#  - rotate_to_goal_heading false: the goal yaw stays with MPPI's GoalAngleCritic (p4: goals 1-3 reached).
#  - closed_loop false: the spin ramps on the commanded rate; closed loop restarted from the measured 0 rad/s every
#    cycle (0.1 rad/s requests that the motor model's stall rule held forever, p6 t 34-62 s); 0.4 rad/s spins moved.
# Spin rate 0.4 rad/s = 0.11 m/s at the wheels (the climb speed of the limits), accel 1.0 rad/s^2 (driver ramps at 2).
# Progress: PoseProgressChecker (a spin of 0.5 rad counts as progress; 180 deg at 0.4 rad/s takes ~8.5 s > 8 s).
# Since Kilted the primary controller's parameters live under FollowPath.primary_controller: the whole MPPI block
# (base nav2_params FollowPath merged with this overlay) is copied there; the base keys left at FollowPath level are
# not declared by the shim and are ignored. Regenerate after any change of the base FollowPath block.
# RESULT (12 Dec): OFF. Tested in gate_rubicon1_slope2planner_p6 (every path + goal heading: goal 1 lost, spin 40 deg
# the wrong way next to the goal, then stalled) and gate_rubicon1_planner_ideal_p6 (once per goal, no goal heading:
# goal 3 spun to face south, drove the 2 m leg in 6 s, then MPPI's 180 deg turn to the north goal yaw dithered 0.3 m
# from the goal for 90 s; p5 without the shim: 11 s). Facing the path makes every southward leg end with a 180 deg
# goal-yaw turn, and on 5+ deg the real motor cannot spin (0.11-0.18 N m per wheel vs 0.10 available). Kept as an
# opt-in (set ROTATION_SHIM_ON = True and regenerate) for a flatter course / a stronger motor.
ROTATION_SHIM_ON = False
ROTATION_SHIM = {
    'plugin': 'nav2_rotation_shim_controller::RotationShimController',
    'angular_dist_threshold': 0.6, 'angular_disengage_threshold': 0.3, 'forward_sampling_distance': 0.5,
    'rotate_to_heading_angular_vel': 0.4, 'max_angular_accel': 1.0, 'simulate_ahead_time': 1.0,
    'rotate_to_goal_heading': False, 'rotate_to_heading_once': True, 'closed_loop': False,
    'use_path_orientations': False}
POSE_PROGRESS = {'plugin': 'nav2_controller::PoseProgressChecker', 'required_movement_radius': 0.25,
                 'required_movement_angle': 0.5, 'movement_time_allowance': 8.0}


def wrap_rotation_shim(o, base_fp, progress=None):
    import copy
    cs = o['controller_server']['ros__parameters']
    primary = _deep(copy.deepcopy(base_fp), cs['FollowPath'])
    if ROTATION_SHIM.get('rotate_to_goal_heading'):
        primary.setdefault('GoalAngleCritic', {})['enabled'] = False   # the shim turns to the goal yaw (spin in place)
    cs['FollowPath'] = dict(ROTATION_SHIM, primary_controller=primary)
    cs['progress_checker'] = dict(progress or POSE_PROGRESS)
    return o


# 12 Dec follow-up (FOLLOWUP_12DEC.md): ideal gate p5 5/10 vs 8/10 for the Smac 2D baseline b4. The base terrain_layer
# uphill lethal 7.5 deg is a motor proxy (nav2_params: "drive motor ... climbs only ~5-8 deg") applied to the grade
# along the ROBOT->CELL sightline (averaged over metres), but the planner applied it to every 2.5 cm sample of the 5 cm
# gradient map: on the Rubicon heightmap the b4 legs it drove straight (goal 4: 9.3 deg, goal 6: 13.2 deg samples; 21 s
# and 6 s) became 3.5-4.7 m zigzags with 6-9 corners and hairpins (p5: 112 s and 200 s timeouts, robot stuck at the
# corners). With no motor model the uphill limit is wheel grip like the lateral one: hard 20, cost from 7.5 (the old
# lethal) so gentle legs are still preferred.
IDEAL_UPHILL_GRIP = True
# IDEAL_PATH_ANGLE False = the base controller (b4). gate_rubicon1_planner_ideal_p7 (grip limit, PathAngleCritic on):
# goal 6 got the straight 1.5-1.7 m plan (9 deg up) yet the robot wandered 17 m in 200 s; goal 4 89 s (b4: 21 s).
# Live probe: wheel request 0 for ~7 of 12 s while MPPI turned and translated (FOLLOWUP_12DEC.md mechanism A).
# Without a heading preference the omni MPPI crabs with the modules parallel (b4: goal 6 in 6 s). The forward
# camera argument (p1) concerns the motor overlays (unseen climbs beyond the motor); with grip-level limits the
# ideal robot does not need it. The motor _planner overlays keep PathAngleCritic.
IDEAL_PATH_ANGLE = False
# IDEAL_COSTMAP_UPHILL True: the ideal overlay keeps the base GLOBAL terrain_layer uphill term (robot->cell sightline,
# cost from 4, lethal 7.5: the same rule the LOCAL costmap applies to MPPI). ideal p8 (grip 20 alone): goal 6 got the
# straight 1.75 m plan with 11.6 deg samples, but the local costmap marks that climb lethal (sightline > 7.5), so
# MPPI commanded ~0.03 m/s for minutes. With the base global term the planner, like Smac 2D in b4, only plans what
# the controller will drive; its own per-sample limit (grip 20) no longer forces zigzags the sightline rule allows.
IDEAL_COSTMAP_UPHILL = True


def write_ideal_planner(a):
    """terrain_motor_ideal_planner.yaml: no motor model (the ideal gate, base BT / progress checker kept); limits from
    the base terrain_layer: uphill lethal at uphill_full_deg (soft from uphill_free_deg), downhill up to the fore/aft
    stability lethal (foreaft_limit_deg[0] - slope_margin_deg), soft from the uphill lethal; lateral = grip 15/20.
    IDEAL_UPHILL_GRIP: uphill hard = grip 20, soft from uphill_full_deg. ROTATION_SHIM: MPPI in the shim."""
    base = yaml.safe_load(open(os.path.join(a.base_dir, 'nav2_params.yaml')))
    tl = base['global_costmap']['global_costmap']['ros__parameters']['terrain_layer']
    up_free, up_full = float(tl['uphill_free_deg']), float(tl['uphill_full_deg'])
    down_max = float(tl['foreaft_limit_deg'][0]) - float(tl['slope_margin_deg'])
    if IDEAL_UPHILL_GRIP:
        up_max, up_soft = 20.0, up_full
    else:
        up_max, up_soft = up_full, up_free
    ov = planner_block(up_max, 0.0, round(up_soft / up_max, 3), up_full, down_max, 15.0, 20.0, BT_REPLAN)
    if IDEAL_COSTMAP_UPHILL:
        gtl = ov['global_costmap']['global_costmap']['ros__parameters']['terrain_layer']
        for k in ('uphill_cost', 'uphill_lethal'):
            gtl.pop(k, None)              # base values (uphill_free/full 4 / 7.5, cost 180, lethal) stay in force
    if IDEAL_PATH_ANGLE:
        ov['controller_server'] = {'ros__parameters': {'FollowPath': {
            'critics': base['controller_server']['ros__parameters']['FollowPath']['critics'] + ['PathAngleCritic'],
            'PathAngleCritic': dict(PATH_ANGLE)}}}
    if ROTATION_SHIM_ON:
        bpc = base['controller_server']['ros__parameters']['progress_checker']
        ov = wrap_rotation_shim(ov, base['controller_server']['ros__parameters']['FollowPath'], progress=dict(
            POSE_PROGRESS, required_movement_radius=bpc['required_movement_radius'],
            movement_time_allowance=bpc['movement_time_allowance']))
    p = os.path.join(a.out_dir, 'terrain_motor_ideal_planner.yaml')
    hdr = ("# overlay motor_variant ideal_planner (nav.launch.py motor_variant:=ideal_planner; NO motor model at spawn).\n"
           "# GENERATED by ~/swerve_metrics/masqiller_tests/planning/slope_limits/motor_slope_limits.py "
           "--write-ideal-planner (README.md there).\n# Base nav2_params + the direction-aware global planner "
           "SlopeLatticePlanner (package masqiller_slope_planner MUST be built and sourced, else\n# planner_server "
           f"fails to configure) as GridBased. Uphill {up_max} (soft from {up_soft}"
           + ("; 12 Dec follow-up: grip, was the base terrain_layer 7.5 motor proxy" if IDEAL_UPHILL_GRIP else "")
           + ("; global costmap keeps the base robot->cell uphill term, lethal 7.5" if IDEAL_COSTMAP_UPHILL else "")
           + f"), downhill max {down_max}\n# (fore/aft stability lethal), lateral 15/20 (grip). "
           f"BT = the base BT with IsGoalNearby 0.5 m\n# ({BT_REPLAN}: replans legs < 4 m at 1 Hz). "
           + ("MPPI + PathAngleCritic (face the travel direction: the front D435i must see the leg)" if IDEAL_PATH_ANGLE
              else "Base controller (MPPI without PathAngleCritic, as b4; FOLLOWUP_12DEC.md)")
           + (";\n# MPPI wrapped in the RotationShimController + PoseProgressChecker (base 0.3 m / 15 s, spin 0.5 rad) "
              "(FOLLOWUP_12DEC.md).\n" if ROTATION_SHIM_ON else ".\n"))
    tmp = p + '.tmp'
    with open(tmp, 'w') as f:
        f.write(hdr)
        yaml.safe_dump(ov, f, sort_keys=False, default_flow_style=None)
    os.replace(tmp, p)
    print('  wrote', p)


def write_v2(name, L, V, a):
    base = yaml.safe_load(open(os.path.join(a.base_dir, 'nav2_params.yaml')))
    critics = base['controller_server']['ros__parameters']['FollowPath']['critics']
    common = (f"# Inputs: m {a.mass} kg, r {a.r} m, V {a.v_batt} V, R_drv {a.r_drv}, Crr {a.crr}, eta {L['eta']:.3f}. "
              f"Along-track uphill (deg) hold/climb@{a.v_crawl}/cruise@{a.v_cruise} = {V['up_deg']};\n# downhill "
              f"free {V['down_free']} (thermal-continuous braking) / max {V['down_max']} (drive-brake still stops at "
              f"0.6 m/s^2; drive-brake hold {L['down_drive']:.1f}, BRAKE-mode {L['down_brake']:.1f}); lateral "
              f"{V['lat_free']}/{V['lat_max']} (grip).\n# Fail fast: progress 0.25 m / 8 s + {BT_FAILFAST} "
              f"(2 recoveries, no spin/wait).\n"
              f"# bundle (h): global terrain_layer unseen_cost {UNSEEN_COST_GLOBAL:g} = cells the D435i has not seen cost "
              f"{UNSEEN_COST_GLOBAL:g} instead of free (Smac 2D\n# travel x{1 + 2 * UNSEEN_COST_GLOBAL / 252:.2f} at "
              f"cost_travel_multiplier 2), so plans prefer seen terrain but can still explore; default 0 = off.\n"
              + CAP_NOTE)
    sufs = [x for x in a.v2_suffixes.split(',') if x]
    for suf, ov, what in (
            ('dir', overlay_dir(L, V), f"param-only (no build). Isotropic slope lethal {V['iso_dir']} deg = climb "
             f"crossed >= 75 deg off the fall line ({V['iso75']:.1f}), capped by the downhill max; uphill (robot->cell "
             f"sightline) lethal at the climb limit."),
            ('critic', overlay_critic(L, V, critics), "MPPI MasqillerSlopeCritic (package masqiller_slope_critic "
             "MUST be built and sourced, else controller_server fails to configure). Costmap lethal only at the "
             "stability limit (base tables); along-track grades are judged per trajectory by the critic."),
            ('planner', overlay_planner(L, V, critics, base['controller_server']['ros__parameters']['FollowPath']), "_critic + direction-aware (switchback) global planner "
             "SlopeLatticePlanner as GridBased (package masqiller_slope_planner MUST\n# be built and sourced, else "
             f"planner_server fails to configure). Planner uphill {V['up_deg'][2]} (cruise) / fallback "
             f"{V['up_deg'][1]} (climb@{a.v_crawl}); global costmap without the uphill /\n# unseen terms (the "
             f"planner grades direction-aware on its own terrain memory). BT: {BT_FAILFAST_REPLAN}\n# (fail fast "
             "+ IsGoalNearby 0.5 m: 1 Hz replans on legs < 4 m). " + (
                 "MPPI heading lock (12 Dec motor-aware nav, MOTOR_AWARE_NAV_12DEC.md): no PathAngleCritic,\n# wz_std "
                 f"{HEADING_LOCK['wz_std']}, wz_max {HEADING_LOCK['wz_max']}, GoalAngleCritic over the whole leg "
                 "(holonomic translation at the goal heading: the motor cannot turn on 5+ deg)."
                 + (" MasqillerSlopeCritic stall memory on\n# (stall_time 2 s, cone 35 deg, cost 2000): a "
                    "direction that stalled the wheels is avoided from there." if MOTOR_STALL_MEMORY else "")
                 if MOTOR_HEADING_LOCK else
                 "MPPI + PathAngleCritic (face the travel direction: the front D435i must see the leg).") + (
                 "\n# 12 Dec follow-up: MPPI wrapped in the RotationShimController (spin in place to the path "
                 "heading once per goal, then MPPI;\n# FollowPath.primary_controller = the full MPPI block) + "
                 "PoseProgressChecker (FOLLOWUP_12DEC.md)." if ROTATION_SHIM_ON else ""))):
        if suf not in sufs:
            continue
        p = os.path.join(a.out_dir, f'terrain_motor_{name}_{suf}.yaml')
        hdr = (f"# slope2 overlay motor_variant {name}_{suf} (nav.launch.py motor_variant:={name}_{suf}; spawn keeps "
               f"motor_variant:={name}).\n# GENERATED by ~/swerve_metrics/masqiller_tests/planning/slope_limits/"
               f"motor_slope_limits.py --write-v2 (README.md there).\n# {what}\n" + common)
        tmp = p + '.tmp'
        with open(tmp, 'w') as f:
            f.write(hdr)
            yaml.safe_dump(ov, f, sort_keys=False, default_flow_style=None)
        os.replace(tmp, p)
        print('  wrote', p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--variants', default='jgb37_520_12v_330rpm,jgb37_520_12v_330rpm_eta06')
    ap.add_argument('--mass', type=float, default=ROBOT_MASS_KG)  # kg, URDF + electronics (large battery)
    ap.add_argument('--r', type=float, default=0.040)
    ap.add_argument('--v-batt', type=float, default=11.1)       # 3S nominal under load (fresh 12.3 V OCV - sag ~11.8)
    ap.add_argument('--r-drv', type=float, default=0.05)        # VNH5019
    ap.add_argument('--crr', type=float, default=0.015)         # sim ~0, asphalt 0.015, packed dirt 0.03, grass 0.08
    ap.add_argument('--v-cruise', type=float, default=0.3)      # m/s (MPPI vx_max / slope ladder speed)
    ap.add_argument('--v-crawl', type=float, default=0.1)
    ap.add_argument('--cross', type=float, default=60.0)        # deg off the fall line for the isotropic cap
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--write-v2', action='store_true', help='also write the _dir / _critic / _planner overlays (slope2)')
    ap.add_argument('--v2-suffixes', default='dir,critic,planner', help='which --write-v2 overlays (comma list)')
    ap.add_argument('--write-ideal-planner', action='store_true',
                    help='write terrain_motor_ideal_planner.yaml (no motor model; base limits + SlopeLatticePlanner)')
    ap.add_argument('--out-dir', default=OUT, help='where --write / --write-v2 put the overlays (default: live config)')
    ap.add_argument('--base-dir', default=OUT, help='config dir holding the nav2_params.yaml the _critic critics come from')
    a = ap.parse_args()
    var = yaml.safe_load(open(MM))['variants']
    global BASE_FOREAFT
    _b = yaml.safe_load(open(os.path.join(a.base_dir, 'nav2_params.yaml')))
    BASE_FOREAFT = [float(x) for x in
                    _b['local_costmap']['local_costmap']['ros__parameters']['terrain_layer']['foreaft_limit_deg']]
    if a.write_ideal_planner:
        write_ideal_planner(a)
    for name in a.variants.split(','):
        c = constants(var[name])
        L = limits(c, a.mass, a.r, a.v_batt, a.r_drv, a.crr, a.v_cruise, a.v_crawl, a.cross)
        print(f"{name}: eta {L['eta']:.3f} Ko {L['Ko']:.4f} R {L['R']:.2f} | tau stall {L['tau_stall']:.3f} "
              f"crawl {L['tau_crawl']:.3f} cruise {L['tau_cruise']:.3f} N m | grade (V {a.v_batt}, Crr {a.crr}): "
              f"hold {L['hold']:.1f}, climb@{a.v_crawl} {L['climb']:.1f}, cruise@{a.v_cruise} {L['cruise']:.1f}, "
              f"thermal-continuous {L['cont']:.1f} (I {L['i_cont']:.2f} A), iso cap {L['iso']:.1f}; downhill hold: "
              f"drive-brake {L['down_drive']:.1f}, BRAKE/DISABLE {L['down_brake']:.1f} deg")
        Lraw, L = L, grip_cap(L)
        global CAP_NOTE
        CAP_NOTE = ''
        if L != Lraw:
            print(f"  grip cap {GRIP_MAX_DEG} deg applied to the overlays (raw motor grades above)")
            CAP_NOTE = (f"# GRIP CAP (24 Dec 2026): raw motor grades hold {Lraw['hold']:.1f} / climb@{a.v_crawl} {Lraw['climb']:.1f} / "
                        f"cruise@{a.v_cruise} {Lraw['cruise']:.1f} deg exceed wheel grip: every grade here is capped at "
                        f"{GRIP_MAX_DEG} deg\n# and foreaft_limit_deg at the base table, so this overlay RAISES the base "
                        f"uphill / slope_free values (520-motor proxies) up to grip.\n")
        V = limits_v2(L)
        print(f"  v2: uphill {V['up_deg']} @ {V['up_speed']} m/s; downhill free {V['down_free']} (thermal brake "
              f"{L['down_cont']:.1f}) max {V['down_max']} (stop at 0.6 m/s^2); lateral {V['lat_free']}/{V['lat_max']}; "
              f"param-only iso cap {V['iso_dir']} (75 deg crossing {V['iso75']:.1f})")
        if a.write_v2:
            write_v2(name, L, V, a)
        if a.write:
            p = os.path.join(a.out_dir, f'terrain_motor_{name}.yaml')
            hdr = (f"# terrain_layer overlay for motor_variant {name} (nav.launch.py motor_variant:={name}).\n"
                   f"# GENERATED by ~/swerve_metrics/masqiller_tests/planning/slope_limits/motor_slope_limits.py "
                   f"--write (derivation: README.md there).\n# Inputs: m {a.mass} kg, r {a.r} m, V {a.v_batt} V, "
                   f"R_drv {a.r_drv}, Crr {a.crr}, eta {L['eta']:.3f}. Along-track climb {L['climb']:.1f} deg at "
                   f"{a.v_crawl} m/s, {L['cruise']:.1f} at {a.v_cruise} m/s, hold {L['hold']:.1f};\n# any-heading cap "
                   f"{L['iso']:.1f} deg (= climb when crossed >= {a.cross:.0f} deg off the fall line). Only lowers "
                   f"limits vs nav2_params.yaml.\n" + CAP_NOTE)
            with open(p, 'w') as f:
                f.write(hdr)
                yaml.safe_dump(overlay(name, L), f, sort_keys=False, default_flow_style=None)
            print('  wrote', p)


if __name__ == '__main__':
    main()
