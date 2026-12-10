#!/usr/bin/env python3
"""Motor-limited soil traversability of masqiller (fixed wheel r 40 mm / b 30 mm, fixed JGB37-520 330 rpm + VNH5019).

For every soil (library + the Yosemite TerrainZones soil rows) and every pressure-sinkage variant of the uncertainty
band, at the nominal wheel load W = 37.7 N:
  T(s)         driving torque the soil demands at slip s (Wong-Reece)
  T_avail      0.108 N m per wheel (stall torque at the gearbox output, motor_model.yaml jgb37_520_12v_330rpm with the
               VNH5019 drop; = 2.7 N rim force = 0.072 W)
  motor point  slip s* where T(s*) = T_avail (bisection over s in [-0.9, 0.95]); DP* = DP(s*): the most pull the
               wheel can give with this motor. T(-0.9) > T_avail: the motor cannot even turn the wheel while the
               vehicle rolls (it is dragged, braked).
  all-in       all four wheels in the soil: flat go iff DP* > 0; max slope = asin(DP* / W)
  one / two    one wheel (two wheels, one side) in the soil, the others on firm ground giving up to 2.7 N each:
               net = (4 - k) 2.7 + k DP* > 0  ->  go (load transfer and yaw ignored)
Writes soil_traversability.yaml (+ prints a markdown table). Terrain-cost proposal: lethal if not all-in go; else
cost = 252 * required / available torque at the self-propelled point.
"""
import math
import os
import sys
from dataclasses import replace

import numpy as np
import yaml

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
T_AVAIL = float(os.environ.get('T_AVAIL', 0.108))   # N m; 0.216 = gearbox eta 0.6 instead of the label's 0.297
WH = tm.Wheel()
W = tm.masqiller_load()
F_RIGID = T_AVAIL / WH.r          # 2.7 N per wheel on firm ground (mu 0.8-1 never limits at 37.7 N)

# Yosemite TerrainZones soil rows (worlds/yosemite_real/yosemite_core.sdf, <soil class=...>), units kN, kPa, deg
TZ_ROWS = {
    'yos0_dry_meadow': dict(n=0.7, kc=5.27, kphi=1515.04, c=1.72, phi=29.0, K=0.01),
    'yos1_wet_marsh': dict(n=0.5, kc=12.7, kphi=1555.0, c=4.1, phi=13.0, K=0.006),
    'yos3_sand_bank': dict(n=1.1, kc=0.99, kphi=1528.43, c=1.04, phi=28.0, K=0.01),
    'yos4_forest_duff': dict(n=0.4, kc=11.42, kphi=808.96, c=0.69, phi=20.0, K=0.01),
    'yos5_dirt_trail': dict(n=0.2, kc=16.43, kphi=1724.69, c=68.95, phi=20.0, K=0.005),
    'yos7_riverbed': dict(n=0.6, kc=5.0, kphi=2500.0, c=0.8, phi=30.0, K=0.01),
}


def tz_soil(name, d):
    return tm.Soil(name, n=d['n'], kc=d['kc'] * 1e3, kphi=d['kphi'] * 1e3, c=d['c'] * 1e3, phi_deg=d['phi'], K=d['K'],
                   source='TerrainZones row (yosemite_core.sdf), at its reference moisture')


def terrainzones_closed_form(soil, s=0.2):
    """What TerrainZones (terrain_zones.cc) computes for the same wheel: closed-form Bekker sinkage (capped 0.8 R),
    Rc = b k z^(n+1)/(n+1), thrust limit H(s) = Hmax (1 - (1 - e^-x)/x), x = s L / K, Hmax = b L c + W tan phi."""
    b, R = WH.b, WH.r
    k = soil.kc / b + soil.kphi
    zc = b * math.sqrt(2 * R) * (3 - soil.n) / 3 * k
    z = min((W / zc) ** (2 / (2 * soil.n + 1)), 0.8 * R)
    Rc = b * k * z ** (soil.n + 1) / (soil.n + 1)
    L = math.sqrt(2 * R * z)
    Hmax = b * L * soil.c + W * soil.tan_phi
    x = s * L / soil.K
    H = Hmax * (1 - (1 - math.exp(-x)) / x)
    return dict(z_mm=1e3 * z, Rc_over_W=Rc / W, H_over_W=H / W, DP_over_W=(H - Rc) / W)


def motor_point(soil):
    f = lambda s: tm.solve(W, s, soil, WH).T - T_AVAIL  # noqa: E731
    lo, hi = -0.9, 0.95
    flo, fhi = f(lo), f(hi)
    if flo > 0:
        return lo, tm.solve(W, lo, soil, WH).DP, 'dragged'      # motor cannot turn it even when braking
    if fhi < 0:
        return hi, tm.solve(W, hi, soil, WH).DP, 'spins'        # torque never reaches the limit: full slip
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if f(mid) > 0:
            hi = mid
        else:
            lo = mid
    s = 0.5 * (lo + hi)
    return s, tm.solve(W, s, soil, WH).DP, 'torque-limited'


def assess(soil):
    s_m, dp_m, mode = motor_point(soil)
    q0 = tm.solve(W, 0.0, soil, WH)
    q2 = tm.solve(W, 0.2, soil, WH)
    sp = tm.free_rolling_slip(W, soil, WH)
    T_sp = tm.solve(W, sp, soil, WH).T if sp == sp else float('nan')
    go_all = dp_m > 0
    out = dict(z_rest_mm=round(1e3 * tm.static_sinkage(W, soil, WH), 2), z_s02_mm=round(1e3 * q2.z, 2),
               buried=not q2.ok, T_s0_Nm=round(q0.T, 4), T_s02_Nm=round(q2.T, 4),
               R_s0_over_W=round((q0.T / WH.r - q0.DP) / W, 3), DP_s02_over_W=round(q2.DP / W, 3),
               self_propelled_slip=None if sp != sp else round(sp, 3),
               T_self_propelled_Nm=None if T_sp != T_sp else round(T_sp, 4),
               torque_ratio=None if T_sp != T_sp else round(T_sp / T_AVAIL, 2),
               motor_slip=round(s_m, 3), motor_mode=mode, DP_motor_over_W=round(dp_m / W, 3),
               go_all_wheels=bool(go_all),
               max_slope_deg=round(math.degrees(math.asin(min(1.0, dp_m / W))), 1) if go_all else 0.0,
               go_one_wheel=bool(3 * F_RIGID + dp_m > 0), go_two_wheels_one_side=bool(2 * F_RIGID + 2 * dp_m > 0))
    out['cost'] = 254 if not go_all else int(min(252, round(252 * (out['torque_ratio'] or 1.0))))
    return out


def band_variants(name, soil):
    """pressure-sinkage uncertainty band. 'bekker' = as published; for the calibrated loose sand also the
    small-wheel (Meirion-Griffith & Spenko) forms fitted to the same data (validation.json); for the other soils
    the MG&S diameter exponent m of that fit is applied as a size correction k * (D / D_ref)^m, D_ref = 0.2 m."""
    v = {'bekker': soil} if soil.form == 'bekker' else {soil.form + ' (used)': soil}
    path = os.path.join(HERE, 'validation.json')
    if not os.path.exists(path):
        return v
    val = yaml.safe_load(open(path))
    sys.path.insert(0, HERE)
    import validate_model as vm
    fits = val.get('fits', {})
    if name == 'loose_sand':
        for form in ('bekker', 'reece', 'mgs2011', 'mgs2013'):
            if form in fits and form != soil.form:
                v[form] = replace(vm.make_soil(form, *fits[form]['joint']['params']), n1=soil.n1, mp_alpha=soil.mp_alpha)
    elif 'mgs2011' in fits:
        m = fits['mgs2011']['joint']['params'][4]
        f = (2 * WH.r / vm.D_REF) ** m
        v['mgs_size_corr'] = replace(soil, kc=soil.kc * f, kphi=soil.kphi * f)
    return v


def main():
    soils = dict(tm.SOILS)
    soils['compact_sand(verif.)'] = replace(tm.SOILS['firm_sand'], name='compact_sand', phi_deg=38.0, K=0.004, n1=0.0)
    for k, d in TZ_ROWS.items():
        soils[k] = tz_soil(k, d)
    res = dict(wheel=dict(r=WH.r, b=WH.b), W=round(W, 2), T_avail_Nm=T_AVAIL, F_rigid_N=round(F_RIGID, 2), soils={})
    print('| soil | variant | z rest mm | z(s=.2) mm | T(s=0) N m | R/W | DP/W s=.2 | motor point s*, DP*/W | all-in | slope max | 1 wheel | 2 wheels | TZ closed form z mm, DP/W(.2) |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    for name, soil in soils.items():
        vs = band_variants(name, soil)
        res['soils'][name] = {}
        tz = terrainzones_closed_form(replace(soil, n1=0.0, form='bekker'))
        for vname, so in vs.items():
            a = assess(so)
            if vname == 'bekker' and tz is not None:
                a['terrainzones_closed_form'] = {k: round(x, 3) for k, x in tz.items()}
            res['soils'][name][vname] = a
            print(f"| {name} | {vname} | {a['z_rest_mm']} | {a['z_s02_mm']}{' (buried)' if a['buried'] else ''} | "
                  f"{a['T_s0_Nm']} | {a['R_s0_over_W']} | {a['DP_s02_over_W']} | {a['motor_slip']}, {a['DP_motor_over_W']} "
                  f"({a['motor_mode']}) | {'GO' if a['go_all_wheels'] else 'no-go'} | {a['max_slope_deg']} | "
                  f"{'go' if a['go_one_wheel'] else 'STUCK'} | {'go' if a['go_two_wheels_one_side'] else 'STUCK'} | "
                  + (f"{tz['z_mm']:.1f}, {tz['DP_over_W']:+.3f}" if (vname == 'bekker' and tz) else '') + ' |', flush=True)
        al = list(res['soils'][name].values())
        res['soils'][name]['summary'] = dict(
            used_variant=next(iter(vs)), cost=al[0]['cost'], go_all_wheels_any_variant=any(x['go_all_wheels'] for x in al),
            go_all_wheels_every_variant=all(x['go_all_wheels'] for x in al),
            R_s0_over_W_band=[min(x['R_s0_over_W'] for x in al), max(x['R_s0_over_W'] for x in al)],
            z_rest_mm_band=[min(x['z_rest_mm'] for x in al), max(x['z_rest_mm'] for x in al)],
            T_s0_Nm_band=[min(x['T_s0_Nm'] for x in al), max(x['T_s0_Nm'] for x in al)])
    with open(os.path.join(HERE, 'soil_traversability.yaml' if T_AVAIL == 0.108 else f'soil_traversability_T{T_AVAIL:g}.yaml'), 'w') as f:
        f.write(f'# masqiller soil traversability (traversability.py): motor-limited, W 37.7 N/wheel, T_avail {T_AVAIL:g} N m.\n'
                '# cost: 254 = lethal (no-go with all wheels in the soil), else 252 x (torque needed / available).\n')
        yaml.safe_dump(res, f, sort_keys=False)


if __name__ == '__main__':
    main()
