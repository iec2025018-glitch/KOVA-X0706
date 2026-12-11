#!/usr/bin/env python3
"""Motor-limited climbable / holdable grade for masqiller -> terrain_layer overlay (README.md in this folder).

  python3 motor_slope_limits.py                 # table for the 330 rpm variants (eta 0.297 vendor, eta 0.6 band)
  python3 motor_slope_limits.py --write         # also (re)write the nav2 overlays terrain_motor_<variant>.yaml
  python3 motor_slope_limits.py --variants a,b --v-batt 11.1 --crr 0.015
  python3 motor_slope_limits.py --write-v2      # direction-aware + fail-fast overlays (README "v2"):
        terrain_motor_<variant>_dir.yaml     param-only (no build): 75 deg crossing cap, downhill-capped
        terrain_motor_<variant>_critic.yaml  MPPI MasqillerSlopeCritic (package masqiller_slope_critic must be built)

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
          'foreaft_limit_deg': [round(L['iso'] + margin, 1)] * 3,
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


BT_FAILFAST = os.path.join(OUT, 'bt_nav_to_pose_failfast.xml')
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
        # absolute source path: a new config file reaches install/share only after the next colcon build
        'bt_navigator': {'ros__parameters': {'default_nav_to_pose_bt_xml': BT_FAILFAST}},
    }


def overlay_dir(L, V, margin=2.0):
    tl = lambda: {'slope_free_deg': round(L['cruise'], 1), 'slope_margin_deg': margin,  # noqa: E731
                  'foreaft_lift_m': [0.0, 0.04, 0.08], 'foreaft_limit_deg': [round(V['iso_dir'] + margin, 1)] * 3,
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
              f"cost_travel_multiplier 2), so plans prefer seen terrain but can still explore; default 0 = off.\n")
    for suf, ov, what in (
            ('dir', overlay_dir(L, V), f"param-only (no build). Isotropic slope lethal {V['iso_dir']} deg = climb "
             f"crossed >= 75 deg off the fall line ({V['iso75']:.1f}), capped by the downhill max; uphill (robot->cell "
             f"sightline) lethal at the climb limit."),
            ('critic', overlay_critic(L, V, critics), "MPPI MasqillerSlopeCritic (package masqiller_slope_critic "
             "MUST be built and sourced, else controller_server fails to configure). Costmap lethal only at the "
             "stability limit (base tables); along-track grades are judged per trajectory by the critic.")):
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
    ap.add_argument('--write-v2', action='store_true', help='also write the _dir / _critic overlays (slope2)')
    ap.add_argument('--out-dir', default=OUT, help='where --write / --write-v2 put the overlays (default: live config)')
    ap.add_argument('--base-dir', default=OUT, help='config dir holding the nav2_params.yaml the _critic critics come from')
    a = ap.parse_args()
    var = yaml.safe_load(open(MM))['variants']
    for name in a.variants.split(','):
        c = constants(var[name])
        L = limits(c, a.mass, a.r, a.v_batt, a.r_drv, a.crr, a.v_cruise, a.v_crawl, a.cross)
        print(f"{name}: eta {L['eta']:.3f} Ko {L['Ko']:.4f} R {L['R']:.2f} | tau stall {L['tau_stall']:.3f} "
              f"crawl {L['tau_crawl']:.3f} cruise {L['tau_cruise']:.3f} N m | grade (V {a.v_batt}, Crr {a.crr}): "
              f"hold {L['hold']:.1f}, climb@{a.v_crawl} {L['climb']:.1f}, cruise@{a.v_cruise} {L['cruise']:.1f}, "
              f"thermal-continuous {L['cont']:.1f} (I {L['i_cont']:.2f} A), iso cap {L['iso']:.1f}; downhill hold: "
              f"drive-brake {L['down_drive']:.1f}, BRAKE/DISABLE {L['down_brake']:.1f} deg")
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
                   f"limits vs nav2_params.yaml.\n")
            with open(p, 'w') as f:
                f.write(hdr)
                yaml.safe_dump(overlay(name, L), f, sort_keys=False, default_flow_style=None)
            print('  wrote', p)


if __name__ == '__main__':
    main()
