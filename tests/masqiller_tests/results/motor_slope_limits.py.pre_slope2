#!/usr/bin/env python3
"""Motor-limited climbable / holdable grade for masqiller -> terrain_layer overlay (README.md in this folder).

  python3 motor_slope_limits.py                 # table for the 330 rpm variants (eta 0.297 vendor, eta 0.6 band)
  python3 motor_slope_limits.py --write         # also (re)write the nav2 overlays terrain_motor_<variant>.yaml
  python3 motor_slope_limits.py --variants a,b --v-batt 11.1 --crr 0.015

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


def limits(c, m, r, v_batt, r_drv, crr, v_cruise, v_crawl, cross_deg, t_max=120.0, t_amb=25.0, r_th=15.0):
    R = c['R'] + r_drv; ko, eta, i0 = c['Ko'], c['eta'], c['I0']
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
               down_drive=grade(ko * (v_batt / R + i0), wl, -crr), down_brake=grade(ko * i0, wl, -crr))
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--variants', default='jgb37_520_12v_330rpm,jgb37_520_12v_330rpm_eta06')
    ap.add_argument('--mass', type=float, default=15.38)        # kg, 14.96 URDF + electronics
    ap.add_argument('--r', type=float, default=0.040)
    ap.add_argument('--v-batt', type=float, default=11.1)       # 3S nominal under load (fresh 12.3 V OCV - sag ~11.8)
    ap.add_argument('--r-drv', type=float, default=0.05)        # VNH5019
    ap.add_argument('--crr', type=float, default=0.015)         # sim ~0, asphalt 0.015, packed dirt 0.03, grass 0.08
    ap.add_argument('--v-cruise', type=float, default=0.3)      # m/s (MPPI vx_max / slope ladder speed)
    ap.add_argument('--v-crawl', type=float, default=0.1)
    ap.add_argument('--cross', type=float, default=60.0)        # deg off the fall line for the isotropic cap
    ap.add_argument('--write', action='store_true')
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
        if a.write:
            p = os.path.join(OUT, f'terrain_motor_{name}.yaml')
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
