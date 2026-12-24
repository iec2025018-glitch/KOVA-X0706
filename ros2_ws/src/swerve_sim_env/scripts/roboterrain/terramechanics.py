#!/usr/bin/env python3
"""Rigid-wheel terramechanics for masqiller (Bekker-Wong / Wong-Reece), numpy only.

Standalone module: no ROS, no Gazebo. Used by soil_contact.py (the Gazebo coupling node) through lookup tables, and
unit-tested by ~/swerve_metrics/research/terramechanics/test_terramechanics.py.

Model (one rigid wheel, radius r, width b, vertical load W, slip s; SI units throughout)
  pressure-sinkage   Bekker  p(z) = (kc / b + kphi) z^n
                     Reece   p(z) = (c k'c + gamma b k'phi) (z / b)^n            (form='reece', optional)
  shear              Janosi-Hanamoto  tau = (c + sigma tan phi) (1 - exp(-|j| / K)) sign(j)
  shear displacement j(theta) = r [(theta1 - theta) - rho (sin theta1 - sin theta)],  rho = v / (r omega)
                     slip s = 1 - v / (r omega) >= 0 (driving),  s = r omega / v - 1 < 0 (braking / skid)
  stress profile     Wong & Reece (1967): sigma rises from the entry angle theta1 to the peak at
                     theta_m = (c1 + c2 s) theta1 and falls to the exit angle theta2 (front-side mapping
                     theta_e = theta1 - (theta - theta2) / (theta_m - theta2) (theta1 - theta_m))
  integration        W  = r b Int_{theta2}^{theta1} (sigma cos + tau sin) dtheta
                     DP = r b Int (tau cos - sigma sin) dtheta        (drawbar pull, net horizontal force)
                     T  = r^2 b Int tau dtheta                         (driving torque)
                     theta1 is solved so that W(theta1) = load; z = r (1 - cos theta1)
  exit angle         theta2 = -acos(1 - rebound z / r)   (rebound = 0: theta2 = 0)
  slip sinkage       n_eff = n + n1 |s|   (dynamic sinkage exponent, Ding et al. 2011)  -- optional (n1 = 0 off)
  multi-pass dig-in  a slipping wheel re-shears the soil under it: after a slipped distance d the soil has seen
                     N = 1 + d / L passes (L = contact length); kc, kphi and c are scaled by N^-alpha.
                     Engineering approximation (cf. repetitive loading, Wong 2008 ch. 2); alpha uncalibrated.
  static sinkage     wheel at rest (no shear), symmetric contact -theta1 .. theta1:
                     W = 2 r b Int_0^theta1 p(r (cos theta - cos theta1)) cos theta dtheta
                     plus the closed-form Bekker rolling-wheel sinkage (small-angle) for comparison.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, replace

import numpy as np

G = 9.80665
N_INT = 241          # integration points over the contact arc


@dataclass(frozen=True)
class Soil:
    name: str
    n: float                   # sinkage exponent (-)
    kc: float                  # Bekker cohesive modulus, N/m^(n+1)
    kphi: float                # Bekker frictional modulus, N/m^(n+2)
    c: float                   # cohesion, Pa
    phi_deg: float             # internal friction angle, deg
    K: float                   # shear deformation modulus, m
    gamma: float = 15.0e3      # unit weight, N/m^3 (Reece form)
    form: str = 'bekker'       # 'bekker' | 'reece' | 'mgs2011' | 'mgs2013'
    kc_r: float = 0.0          # Reece k'c (-)
    kphi_r: float = 0.0        # Reece k'phi (-)
    k_hat: float = 0.0         # Meirion-Griffith & Spenko small-wheel modulus (Pa m^-n m^-m (2011) / m^-2m (2013))
    m_hat: float = 0.0         # MG&S diameter (2011) / contact-area (2013) exponent
    c1: float = 0.43           # theta_m = (c1 + c2 s) theta1 (Wong & Reece 1967; Wong 2008 recommends ~0.43/0.32)
    c2: float = 0.32
    rebound: float = 0.0       # rear (exit) rebound share of z
    n1: float = 0.0            # slip-sinkage: n_eff = n + n1 |s|
    mp_alpha: float = 0.0      # multi-pass weakening exponent (0 = off)
    source: str = ''

    @property
    def tan_phi(self) -> float:
        return math.tan(math.radians(self.phi_deg))


@dataclass(frozen=True)
class Wheel:
    r: float = 0.040           # m   (masqiller URDF: cylinder radius 0.04)
    b: float = 0.030           # m   (masqiller URDF: cylinder length 0.03)


@dataclass
class Result:
    s: float          # slip
    W: float          # vertical load carried (N)
    DP: float         # drawbar pull (N), + = forward
    T: float          # driving torque (N m)
    z: float          # sinkage (m)
    theta1: float     # entry angle (rad)
    theta2: float     # exit angle (rad)
    ok: bool = True   # False: load not carried within theta1 <= theta_max (z clipped)

    @property
    def R(self) -> float:
        """Soil motion resistance referred to the rim: T/r - DP (N). Gross traction T/r minus net pull."""
        return self.T / self._r - self.DP

    _r: float = 0.04


# ------------------------------------------------------------------------------------------- soil primitives

def scaled(soil: Soil, passes: float) -> Soil:
    """Soil after `passes` shearing passes (multi-pass weakening, kc/kphi/c (or k'c/k'phi) * passes^-alpha)."""
    if soil.mp_alpha <= 0 or passes <= 1.0:
        return soil
    f = passes ** (-soil.mp_alpha)
    return replace(soil, kc=soil.kc * f, kphi=soil.kphi * f, c=soil.c * f, kc_r=soil.kc_r * f, kphi_r=soil.kphi_r * f,
                   k_hat=soil.k_hat * f)


def pressure(z, soil: Soil, wheel: Wheel, n=None, z0=None):
    """Normal pressure (Pa) at sinkage z (m), array-safe. z0 = maximum sinkage of the contact (mgs2013 only).
    Forms: bekker  (kc / b + kphi) z^n                        (Bekker 1969)
           reece   (c k'c + gamma b k'phi) (z / b)^n             (Reece 1965)
           mgs2011 k^ z^n D^m                                  (Meirion-Griffith & Spenko 2011, small rigid wheels)
           mgs2013 k^ z^n (b l)^m,  l = sqrt(D z0 - z0^2)      (Meirion-Griffith & Spenko 2013, width-dependent)"""
    n = soil.n if n is None else n
    z = np.maximum(np.asarray(z, dtype=float), 0.0)
    if soil.form == 'reece':
        return (soil.c * soil.kc_r + soil.gamma * wheel.b * soil.kphi_r) * (z / wheel.b) ** n
    if soil.form == 'mgs2011':
        return soil.k_hat * z ** n * (2 * wheel.r) ** soil.m_hat
    if soil.form == 'mgs2013':
        zz = float(np.max(z)) if z0 is None else z0
        D = 2 * wheel.r
        l = math.sqrt(max(D * zz - zz * zz, 1e-12))
        return soil.k_hat * z ** n * (wheel.b * l) ** soil.m_hat
    return (soil.kc / wheel.b + soil.kphi) * z ** n


def shear(sigma, j, soil: Soil):
    """Janosi-Hanamoto shear stress (Pa)."""
    return (soil.c + sigma * soil.tan_phi) * (1.0 - np.exp(-np.abs(j) / soil.K)) * np.sign(j)


def velocity_ratio(s: float) -> float:
    """rho = v / (r omega) from the slip (drive s >= 0: 1 - s; skid s < 0: 1 / (1 + s))."""
    if s >= 0:
        return 1.0 - min(s, 1.0)
    return 1.0 / (1.0 + max(s, -0.95))


# ------------------------------------------------------------------------------------------- Wong-Reece

def integrate(theta1: float, s: float, soil: Soil, wheel: Wheel, npts: int = N_INT):
    """Forces for a given entry angle. Returns (W, DP, T, theta2)."""
    r, b = wheel.r, wheel.b
    n = soil.n + soil.n1 * abs(s)
    z = r * (1.0 - math.cos(theta1))
    theta2 = -math.acos(max(-1.0, 1.0 - soil.rebound * z / r)) if soil.rebound > 0 else 0.0
    thm = (soil.c1 + soil.c2 * max(s, 0.0)) * theta1
    thm = min(max(thm, theta2 + 1e-9), theta1 - 1e-9)
    th = np.linspace(theta2, theta1, npts)
    front = th >= thm
    the = np.where(front, th, theta1 - (th - theta2) / (thm - theta2) * (theta1 - thm))
    zt = r * (np.cos(the) - math.cos(theta1))
    sigma = pressure(zt, soil, wheel, n, z0=z)
    rho = velocity_ratio(s)
    j = r * ((theta1 - th) - rho * (math.sin(theta1) - np.sin(th)))
    tau = shear(sigma, j, soil)
    W = r * b * np.trapezoid(sigma * np.cos(th) + tau * np.sin(th), th)
    DP = r * b * np.trapezoid(tau * np.cos(th) - sigma * np.sin(th), th)
    T = r * r * b * np.trapezoid(tau, th)
    return float(W), float(DP), float(T), theta2


def solve(W: float, s: float, soil: Soil, wheel: Wheel = Wheel(), theta_max: float = math.radians(89.0),
          tol: float = 1e-4) -> Result:
    """Steady state of a wheel carrying load W at slip s: bisection on the entry angle theta1."""
    lo, hi = 1e-5, theta_max
    W_hi = integrate(hi, s, soil, wheel)[0]
    ok = True
    if W_hi < W:              # the soil cannot carry the load before theta_max: report the limit
        ok = False
        th = hi
    else:
        for _ in range(60):
            th = 0.5 * (lo + hi)
            if integrate(th, s, soil, wheel)[0] < W:
                lo = th
            else:
                hi = th
            if hi - lo < tol * 1e-2:
                break
        th = 0.5 * (lo + hi)
    Wc, DP, T, th2 = integrate(th, s, soil, wheel)
    res = Result(s=s, W=Wc, DP=DP, T=T, z=wheel.r * (1 - math.cos(th)), theta1=th, theta2=th2, ok=ok)
    res._r = wheel.r
    return res


def static_sinkage(W: float, soil: Soil, wheel: Wheel = Wheel()) -> float:
    """Sinkage of a wheel standing still (no shear), symmetric contact, by bisection on theta1."""
    r = wheel.r

    def load(th1):
        th = np.linspace(0.0, th1, N_INT)
        p = pressure(r * (np.cos(th) - math.cos(th1)), soil, wheel, z0=r * (1 - math.cos(th1)))
        return 2 * r * wheel.b * np.trapezoid(p * np.cos(th), th)

    lo, hi = 1e-6, math.radians(85.0)
    if load(hi) < W:
        return r * (1 - math.cos(hi))
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if load(mid) < W:
            lo = mid
        else:
            hi = mid
    return r * (1 - math.cos(0.5 * (lo + hi)))


def bekker_rolling_sinkage(W: float, soil: Soil, wheel: Wheel = Wheel()) -> float:
    """Closed-form Bekker sinkage of a towed rigid wheel (small-angle approximation, Bekker 1969; Wong 2008 eq. 4.x):
    z0 = [3 W / ((3 - n) b k sqrt(D))]^(2 / (2n + 1)),  k = kc / b + kphi."""
    n = soil.n
    if soil.form == 'reece':
        k = (soil.c * soil.kc_r + soil.gamma * wheel.b * soil.kphi_r) / wheel.b ** n
    elif soil.form == 'mgs2011':
        k = soil.k_hat * (2 * wheel.r) ** soil.m_hat
    elif soil.form == 'mgs2013':
        return float('nan')
    else:
        k = soil.kc / wheel.b + soil.kphi
    return (3 * W / ((3 - n) * wheel.b * k * math.sqrt(2 * wheel.r))) ** (2 / (2 * n + 1))


def bekker_compaction_resistance(z: float, soil: Soil, wheel: Wheel = Wheel()) -> float:
    """Bekker compaction resistance Rc = b k z^(n+1) / (n+1) (N)."""
    k = soil.kc / wheel.b + soil.kphi
    return wheel.b * k * z ** (soil.n + 1) / (soil.n + 1)


def curve(W: float, slips, soil: Soil, wheel: Wheel = Wheel()):
    """DP, T, z over slips (arrays)."""
    rs = [solve(W, float(s), soil, wheel) for s in slips]
    return (np.array([q.DP for q in rs]), np.array([q.T for q in rs]), np.array([q.z for q in rs]),
            np.array([q.ok for q in rs]))


def free_rolling_slip(W: float, soil: Soil, wheel: Wheel = Wheel(), DP_target: float = 0.0) -> float:
    """Slip at which DP = DP_target (self-propelled point for 0). Returns nan if never reached in [-0.9, 0.99]."""
    lo, hi = -0.9, 0.99
    f = lambda s: solve(W, s, soil, wheel).DP - DP_target  # noqa: E731
    flo, fhi = f(lo), f(hi)
    if flo * fhi > 0:
        return float('nan')
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if fm * flo > 0:
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


# ------------------------------------------------------------------------------------------- lookup tables

def build_table(soil: Soil, wheel: Wheel = Wheel(), loads=None, slips=None, passes=None) -> dict:
    """Tables over (passes, W, s): DP, T, z, R = T/r - DP. Used by soil_contact.py (bilinear interpolation)."""
    loads = np.array([2, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 85, 100.0]) if loads is None else np.asarray(loads)
    slips = np.array([-0.6, -0.4, -0.25, -0.15, -0.08, -0.03, 0.0, 0.03, 0.06, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5,
                      0.6, 0.7, 0.8, 0.9, 0.97]) if slips is None else np.asarray(slips)
    passes = np.array([1.0, 2.0, 4.0, 8.0, 16.0]) if passes is None else np.asarray(passes)
    shp = (len(passes), len(loads), len(slips))
    DP, T, Z, OK = np.zeros(shp), np.zeros(shp), np.zeros(shp), np.zeros(shp, dtype=bool)
    for a, npass in enumerate(passes):
        sl = scaled(soil, npass)
        for i, W in enumerate(loads):
            for k, s in enumerate(slips):
                q = solve(float(W), float(s), sl, wheel)
                DP[a, i, k], T[a, i, k], Z[a, i, k], OK[a, i, k] = q.DP, q.T, q.z, q.ok
    zs = np.array([[static_sinkage(float(W), scaled(soil, p), wheel) for W in loads] for p in passes])
    return dict(soil=soil.name, r=wheel.r, b=wheel.b, passes=passes, loads=loads, slips=slips,
                DP=DP, T=T, z=Z, ok=OK, R=T / wheel.r - DP, z_static=zs)


def interp_table(tab: dict, key: str, W: float, s: float, passes: float = 1.0) -> float:
    """Trilinear interpolation (clamped) in a build_table() table."""
    def idx(grid, x):
        x = min(max(x, grid[0]), grid[-1])
        i = int(np.clip(np.searchsorted(grid, x) - 1, 0, len(grid) - 2))
        t = (x - grid[i]) / (grid[i + 1] - grid[i])
        return i, t
    a, ta = idx(tab['passes'], passes)
    i, ti = idx(tab['loads'], W)
    k, tk = idx(tab['slips'], s)
    A = tab[key]
    out = 0.0
    for da, wa in ((0, 1 - ta), (1, ta)):
        for di, wi in ((0, 1 - ti), (1, ti)):
            for dk, wk in ((0, 1 - tk), (1, tk)):
                out += wa * wi * wk * A[a + da, i + di, k + dk]
    return float(out)


def grip_fit(tab: dict, W: float, s_fit=(0.0, 0.8), passes: float = 1.0):
    """Fit of the gross traction ratio tau(s) = T / (r W) by the WheelSlip contact model
    (linear compliance up to saturation: F/W = min(s / c, mu)). Returns (mu, c, rms error of F/W)."""
    ss = np.linspace(s_fit[0], s_fit[1], 33)
    tau = np.array([interp_table(tab, 'T', W, s, passes) for s in ss]) / (tab['r'] * W)
    best = (None, None, 1e9)
    for mu in np.linspace(max(0.02, 0.6 * tau.max()), 1.1 * tau.max() + 1e-6, 41):
        for c in np.geomspace(0.02, 20, 121):
            e = math.sqrt(np.mean((np.minimum(ss / c, mu) - tau) ** 2))
            if e < best[2]:
                best = (float(mu), float(c), e)
    return best


# ------------------------------------------------------------------------------------------- soil library
# Bekker parameters: Wong, Theory of Ground Vehicles, 4th ed. (2008), Table 2.3 (after Bekker / WES / LLL data);
# kc in N/m^(n+1), kphi in N/m^(n+2) (the table's kN values x 1e3). K (shear deformation modulus): Wong 2008 sec. 2.4
# typical values (firm sandy terrain ~1 cm, loose sand ~2.5 cm, clay at max compaction ~0.6 cm).
# c1/c2: Wong & Reece (1967) theta_m coefficients as used by Wong 2008 / Ishigami 2007 / Sutoh 2010.
# n1 (slip-sinkage, n_eff = n + n1 |s|, Ding et al. 2011 form): 0.15 fitted to the sinkage-slip shape of Abubakar et al.
# 2023 (validate_model.py) and used for all sands / loam; 0 for clays (Reece 1965: slip sinkage matters in sand,
# not in clay). mp_alpha (multi-pass dig-in exponent): UNCALIBRATED engineering values 0.2-0.35.
SOILS = {
    'dry_sand': Soil('dry_sand', n=1.1, kc=0.99e3, kphi=1528.43e3, c=1.04e3, phi_deg=28.0, K=0.010,
                     gamma=15.7e3, n1=0.15, mp_alpha=0.25,
                     source='Wong 2008 Tab. 2.3: dry sand (Land Locomotion Lab), 0 % moisture; K firm sand 1 cm'),
    # diameter-dependent pressure-sinkage p = k^ z^n D^m (Meirion-Griffith & Spenko 2011), m = -0.5: the form with
    # the lowest leave-one-wheel-out error (0.120 vs 0.139 for Bekker). kphi is the Bekker-form value of the same fit
    # (kept for the band / closed-form comparisons; at D 0.2 m both forms give the same pressure).
    'loose_sand': Soil('loose_sand', n=0.7, kc=0.0, kphi=241.67e3, c=0.0, phi_deg=39.0, K=0.007,
                       gamma=14.6e3, n1=0.15, mp_alpha=0.25, form='mgs2011', k_hat=108076.32, m_hat=-0.5,
                       source='CALIBRATED: Toyoura sand (rho 1.49 g/cm3), joint fit of this model (MG&S 2011 '
                              'diameter-dependent sinkage, m -0.5) to the 5 lugged small wheels of Sutoh et al. 2010 '
                              '(D 116-327 mm, 29.4 N; leave-one-wheel-out slip RMSE 0.12); n1 from the sinkage-slip '
                              'shape of Abubakar et al. 2023. '
                              '~/swerve_metrics/research/terramechanics/validation.json'),
    'firm_sand': Soil('firm_sand', n=0.793, kc=102e3, kphi=5301e3, c=1.3e3, phi_deg=31.1, K=0.012,
                      gamma=16.5e3, n1=0.15, mp_alpha=0.25,
                      source='LETE sand (dense, Wong 2008; Wong & Preston-Thomas): n 0.793, kc 102, kphi 5301, '
                             'c 1.3 kPa, phi 31.1 deg, K 1.2 cm (values as in Project Chrono SCM demo)'),
    'sandy_loam': Soil('sandy_loam', n=0.7, kc=5.27e3, kphi=1515.04e3, c=1.72e3, phi_deg=29.0, K=0.010,
                       gamma=16.0e3, n1=0.15, mp_alpha=0.2,
                       source='Wong 2008 Tab. 2.3: sandy loam (LLL), 15 % moisture; K 1 cm (Wong: firm terrain ~1 cm; small-wheel contact)'),
    'clay': Soil('clay', n=0.5, kc=13.19e3, kphi=692.15e3, c=4.14e3, phi_deg=13.0, K=0.006,
                 gamma=17.0e3, n1=0.0, mp_alpha=0.3,
                 source='Wong 2008 Tab. 2.3: clayey soil (Thailand), 38 % moisture ("mud"); K clay 0.6 cm'),
    'wet_clay': Soil('wet_clay', n=0.7, kc=16.03e3, kphi=1262.53e3, c=2.07e3, phi_deg=10.0, K=0.010,
                     gamma=17.5e3, n1=0.0, mp_alpha=0.35,
                     source='Wong 2008 Tab. 2.3: clayey soil (Thailand), 55 % moisture; K assumed 1 cm'),
}


ELECTRONICS_KG = {'small': 0.42, 'large': 0.63}   # electronics:=true incl. the 3S pack: 2200 mAh / 5000 mAh (URDF 15.587 kg)
# 24 Dec 2026: xacro drive_motor:=555 (default, env MASQILLER_DRIVE_MOTOR) adds 4 x 0.18 kg (GM37-555 vs JGB37-520
# gearmotor, masqiller_description tools/gen.py DRIVE_MOTOR_DELTA): URDF 16.307 kg with electronics + large pack.
DRIVE_MOTOR_KG = {'555': 0.72, '520': 0.0}


def masqiller_load(extra_kg: float | None = None) -> float:
    """Static load per wheel (N): URDF mass 14.96 kg + electronics + drive-motor delta, shared by 4 wheels. Default
    electronics mass follows MASQILLER_BATTERY like the xacro (unset = large, 0.63 kg; small = 0.42 kg, the pre-bundle
    value); the drive-motor delta follows MASQILLER_DRIVE_MOTOR like the xacro (unset = 555, +0.72 kg; 520 = 0)."""
    if extra_kg is None:
        extra_kg = ELECTRONICS_KG['small' if os.environ.get('MASQILLER_BATTERY', 'large') == 'small' else 'large']
        extra_kg += DRIVE_MOTOR_KG.get(os.environ.get('MASQILLER_DRIVE_MOTOR', '555'), 0.0)
    return (14.96 + extra_kg) * G / 4.0


if __name__ == '__main__':
    wh = Wheel()
    W = masqiller_load()
    print(f'masqiller wheel r {wh.r} m, b {wh.b} m, load {W:.1f} N per wheel')
    print(f'{"soil":12s} {"z_rest":>7s} {"z_bek":>7s} {"z(s=.2)":>8s} {"DP/W .2":>8s} {"DP/W .5":>8s} '
          f'{"T(.2)":>7s} {"s(DP=0)":>8s}')
    for name, so in SOILS.items():
        q2, q5 = solve(W, 0.2, so, wh), solve(W, 0.5, so, wh)
        print(f'{name:12s} {1e3 * static_sinkage(W, so, wh):6.1f}mm {1e3 * bekker_rolling_sinkage(W, so, wh):6.1f}mm '
              f'{1e3 * q2.z:7.1f}mm {q2.DP / W:8.3f} {q5.DP / W:8.3f} {q2.T:7.3f} {free_rolling_slip(W, so, wh):8.3f}')
