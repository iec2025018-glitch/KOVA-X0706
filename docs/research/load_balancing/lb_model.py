"""Quasi-static load / tip model of masqiller with per-corner lift offsets (load-balancing study, 11 Dec 2026).

Extends the RQ1 / A7 static model (masqiller_description/scripts/tip_model.py) from one common ride height to four
independent corner lifts, a ground that may be twisted (per-wheel bump heights) and any slope direction.

Model
  * Mass and FK from the URDF the sim spawns (electronics:=true battery:=small, 15.38 kg). Lifts and springs are
    prismatic joints along base z (steer 0), so the CoG is affine in lift_i and s_i (checked: exact to 1e-9 m):
        c = c0(w) + sum_i  dC_LIFT * lift_i e_z  +  sum_i dC_S * s_i e_z    (+ small x terms)
    wheel centre i:  W_i = W_i0(w) + (s_i - lift_i) e_z            (lift + = leg longer, s + = spring compressed)
  * Ground: plane {p : n.p = d} in the base frame, plus a per-wheel bump height h_i along n (uneven ground).
    Contact = lowest point of the wheel disc (wheel mid-plane, rounded tyre; same convention as the guard).
  * Spring: N_i = k (s_i - s_ref) for s_ref <= s_i <= s_max, k_stop beyond the +9.5 mm bump stop,
    N_i = 0 when the wheel would have to droop below s_ref (wheel off the ground). This is the A7 sim calibration
    (the spring alone carries the corner load; the robot sits at s = 0 on flat ground).
  * Equilibrium (3 equations, unknowns plane tilt a, b and offset d): normal force balance and moments about two
    in-plane axes. In-plane friction forces have no moment about in-plane axes, so they drop out (Papadopoulos &
    Rey force-angle reasoning). The twist mode is fixed by the springs (the plane fit) -> statically determinate.
  * Tip margin: force-angle (static) about each edge of the polygon of loaded contacts, minus nothing (the spring
    compliance is in the solve itself, so the A7 "spring loss" must NOT be subtracted again).
Slope: alpha (deg) and the downhill direction psi in the ground plane, relative to the robot's x axis
(psi = 180 deg: nose uphill, robot climbing forward; psi = -90 deg: right side downhill).
numpy only.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts'))
from tip_model import TipModel, CORNERS  # noqa: E402

G = 9.81
H = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(H, 'masqiller_elec_small.urdf')
LIFT_MAX = 0.080
SIGNS = np.array([(1, 1), (1, -1), (-1, 1), (-1, -1)], float)     # FL FR RL RR: (x sign, y sign)
DIAG = np.array([1, -1, -1, 1], float)


class LBModel:
    def __init__(self, urdf_xml=None, k_stop_factor=50.0):
        self.tm = TipModel(urdf_xml or open(URDF).read())
        self.m = self.tm.mass
        self.r = self.tm.r_w
        j = self.tm.joints['front_left_suspension_joint']
        self.s_lo, self.s_hi = j['lim']
        self.k = self.tm.k['front_left_suspension_joint']
        self.s_ref = self.tm.s_ref['front_left_suspension_joint']
        self.k_stop = k_stop_factor * self.k
        self._cache = {}
        self.c_off = np.zeros(3)          # what-if CoG shift of the whole robot (e.g. an off-centre payload), base frame

    # ------------------------------------------------------------------ linear kinematics per width
    def _fk(self, w, lifts, s):
        q = self.tm._q(w, 0.0, dict(zip(CORNERS, s)))
        for c, v in zip(CORNERS, lifts):
            q[f'{c}_lift_joint'] = v
        return self.tm._cog(q)

    def lin(self, w):
        w = round(float(w), 5)
        if w not in self._cache:
            z4 = [0.0] * 4
            c0, T0 = self._fk(w, z4, z4)
            dl, ds = [], []
            for i in range(4):
                e = [0.0] * 4; e[i] = 0.01
                dl.append((self._fk(w, e, z4)[0] - c0) / 0.01)
                ds.append((self._fk(w, z4, e)[0] - c0) / 0.01)
            W0 = np.array([T0[f'{c}_wheel'][1] for c in CORNERS])
            A = np.array([T0[f'{c}_wheel'][0][:, 1] for c in CORNERS])      # wheel axle directions
            self._cache[w] = (c0, np.array(dl), np.array(ds), W0, A)
        return self._cache[w]

    def half_track(self, w):
        return float(self.lin(w)[3][0, 1])

    # ------------------------------------------------------------------ spring law
    def spring_force(self, s):
        s = np.asarray(s, float)
        return np.where(s < self.s_ref, 0.0, self.k * (s - self.s_ref) + self.k_stop * np.maximum(0.0, s - self.s_hi))

    # ------------------------------------------------------------------ static equilibrium
    @staticmethod
    def _plane(a, b):
        n = np.array([-a, -b, 1.0])
        return n / np.linalg.norm(n)

    def _state(self, x, w, lifts, h, alpha, psi, acc=(0.0, 0.0)):
        a, b, d = x
        c0, dl, ds, W0, A = self.lin(w)
        n = self._plane(a, b)
        ez = np.array([0, 0, 1.0])
        # contact offset from the wheel centre (lowest point of the disc for ground normal n)
        dd = -(n[None, :] - (A @ n)[:, None] * A)
        dd /= np.linalg.norm(dd, axis=1)[:, None]
        Wl = W0 - np.outer(lifts, ez)                     # wheel centres at s = 0
        # n.(Wl + s ez + r dd) = d + h  ->  s
        s_c = (d + h - (Wl @ n) - self.r * (dd @ n)) / n[2]
        N = self.spring_force(s_c)
        s = np.where(N > 0, s_c, np.minimum(s_c, self.s_ref))   # hanging wheel: carrier at free droop (s_ref)
        s = np.where(N > 0, s, self.s_ref)
        P = Wl + np.outer(s, ez) + self.r * dd               # contact points (hanging: lowest point of the wheel)
        cg = c0 + (lifts @ dl) + (s @ ds) + self.c_off
        # in-plane basis and gravity
        xp = np.array([1.0, 0, 0]) - n[0] * n; xp /= np.linalg.norm(xp)
        yp = np.cross(n, xp)
        ca, sa = math.cos(alpha), math.sin(alpha)
        gdir = -ca * n + sa * (math.cos(psi) * xp + math.sin(psi) * yp)
        # quasi-static inertial load (d'Alembert): effective gravity = g - a, a = the vehicle's acceleration in the
        # ground plane (robot-aligned in-plane axes xp, yp), m/s^2
        gv = G * gdir - acc[0] * xp - acc[1] * yp
        gm = float(np.linalg.norm(gv))
        return dict(n=n, xp=xp, yp=yp, s=s, N=N, P=P, cg=cg, g=gv / gm, gmag=gm, d=d)

    def _res(self, x, *args):
        st = self._state(x, *args)
        n, P, N, cg, g = st['n'], st['P'], st['N'], st['cg'], st['g']
        W = self.m * st['gmag']
        o = st['d'] * n
        M = (np.cross(P - o, np.outer(N, n))).sum(0) + W * np.cross(cg - o, g)
        return np.array([N.sum() + W * (g @ n), M @ st['xp'] / 0.2, M @ st['yp'] / 0.2]), st

    def solve(self, w=0.0, lifts=(0, 0, 0, 0), alpha_deg=0.0, psi_deg=-90.0, h=(0, 0, 0, 0), x0=None, tol=1e-7, cont=True, acc=(0.0, 0.0)):
        lifts = np.asarray(lifts, float); h = np.asarray(h, float)
        al, ps = math.radians(alpha_deg), math.radians(psi_deg)
        args = (w, lifts, h, al, ps, tuple(acc))
        if x0 is None:
            # plane through the four wheel bottoms at s = 0 (least squares): z = a x + b y + c
            c0, dl, ds, W0, A = self.lin(w)
            pts = W0.copy(); pts[:, 2] -= lifts + self.r
            coef = np.linalg.lstsq(np.c_[pts[:, 0], pts[:, 1], np.ones(4)], pts[:, 2] - h, rcond=None)[0]
            x0 = np.array([coef[0], coef[1], coef[2] / math.sqrt(1 + coef[0] ** 2 + coef[1] ** 2)])
        st = self._solve(np.array(x0, float), args, tol)
        if cont and not st['ok'] and alpha_deg > 0:
            # continuation in the slope angle from the flat solution
            x = np.array(x0, float)
            for f in np.linspace(0.0, 1.0, 9):
                st = self._solve(x, (w, lifts, h, al * f, ps, tuple(acc)), tol)
                x = st['x']
        st['margins'] = self.margins(st) if st['ok'] else {}
        st['margin'] = min(st['margins'].values()) if st['margins'] else -90.0
        # body attitude relative to the ground plane, REP-103 (roll + = left side up, pitch + = nose down)
        st['body_tilt_deg'] = (math.degrees(math.atan2(st['n'][1], st['n'][2])),
                               math.degrees(math.atan2(-st['n'][0], st['n'][2])))
        return st

    def _solve(self, x, args, tol):
        W = self.m * G
        r, st = self._res(x, *args)
        ok = False
        for it in range(80):
            if np.max(np.abs(r)) < tol * W:
                ok = True
                break
            J = np.zeros((3, 3)); eps = np.array([1e-6, 1e-6, 1e-7])
            for k in range(3):
                xe = x.copy(); xe[k] += eps[k]
                J[:, k] = (self._res(xe, *args)[0] - r) / eps[k]
            try:
                dx = np.linalg.lstsq(J, -r, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
            lam = 1.0
            nr = np.max(np.abs(r))
            while lam > 1e-4:
                xn = x + lam * dx
                rn, stn = self._res(xn, *args)
                if np.max(np.abs(rn)) < nr * (1 - 0.2 * lam) or np.max(np.abs(rn)) < tol * W:
                    break
                lam *= 0.5
            x, r, st = xn, rn, stn
        loaded = st['N'] > 1e-3 * W
        st.update(ok=bool(ok and loaded.sum() >= 3), x=x, iters=it)
        return st

    # ------------------------------------------------------------------ tip margin (force-angle, static)
    def margins(self, st):
        n, P, N, cg, g = st['n'], st['P'], st['N'], st['cg'], st['g']
        names = {(0, 1): 'front', (2, 3): 'rear', (0, 2): 'left', (1, 3): 'right', (0, 3): 'diag_FL_RR', (1, 2): 'diag_FR_RL'}
        idx = [i for i in range(4) if N[i] > 1e-3 * self.m * G]
        pts = {i: P[i] - (P[i] @ n - st['d']) * n for i in idx}
        # support polygon edges: rectangle FL-FR-RR-RL, or the triangle of the 3 loaded wheels
        ring = [i for i in (0, 1, 3, 2) if i in idx]
        out = {}
        for k in range(len(ring)):
            i, j = ring[k], ring[(k + 1) % len(ring)]
            e = pts[j] - pts[i]; e /= np.linalg.norm(e)
            l = (cg - pts[i]) - ((cg - pts[i]) @ e) * e        # edge -> CoG, normal to the edge
            f = g - (g @ e) * e                                # gravity normal to the edge
            # rotation of gravity about the edge before it points at the edge
            inward = np.cross(n, e)                             # in-plane normal: inside if ring is CCW seen from n
            ctr = np.mean([pts[q] for q in ring], axis=0)
            if (ctr - pts[i]) @ inward < 0:
                inward = -inward
            ang = math.degrees(math.atan2(np.linalg.norm(np.cross(f, -l)) * np.sign(np.cross(-l, f) @ e), f @ -l))
            # sign: positive when gravity's line passes inside the edge
            q = cg + ((st['d'] - cg @ n) / (g @ n)) * g         # gravity line pierces the ground plane
            sgn = 1.0 if (q - pts[i]) @ inward >= 0 else -1.0
            out[names[tuple(sorted((i, j)))]] = sgn * abs(ang)
        return out

    # ------------------------------------------------------------------ lift parametrisation
    def lifts_from(self, w, roll_lean_deg=0.0, pitch_lean_deg=0.0, twist=0.0, base=0.0):
        """lift plane: roll_lean > 0 = body tilts toward +y (left side up relative to ground), pitch_lean > 0 = nose up.
        The lowest corner is put at `base` (lowest-CoG policy, as corner_leveler)."""
        hx = abs(self.lin(w)[3][0, 0]); hy = self.half_track(w)
        raw = (DIAG * twist + SIGNS[:, 1] * hy * math.tan(math.radians(roll_lean_deg))
               + SIGNS[:, 0] * hx * math.tan(math.radians(pitch_lean_deg)))
        return raw - raw.min() + base

    def feasible(self, l):
        return bool(np.all(l >= -1e-9) and np.all(l <= LIFT_MAX + 1e-9))


def tip_slope(model, w, psi, lift_policy, hi=75.0, margin_req=0.0, tol=0.05):
    """largest slope (deg) at which the robot stands with min margin >= margin_req, with lifts = lift_policy(alpha)."""
    def okay(a):
        st = model.solve(w, lift_policy(a), a, psi)
        return st['ok'] and st['margin'] >= margin_req
    lo = 0.0
    if not okay(lo):
        return 0.0
    # coarse scan first (the policy can make the margin non-monotonic), then bisection
    a = 0.0
    while a + 2.5 <= hi and okay(a + 2.5):
        a += 2.5
    lo, up = a, min(a + 2.5, hi)
    while up - lo > tol:
        mid = 0.5 * (lo + up)
        if okay(mid):
            lo = mid
        else:
            up = mid
    return lo


if __name__ == '__main__':
    M = LBModel()
    print('mass', M.m, 'k', M.k, 's_ref', M.s_ref, 's range', M.s_lo, M.s_hi)
    st = M.solve(0.0, [0] * 4, 0.0)
    print('flat: N', st['N'].round(2), 's mm', (st['s'] * 1e3).round(2), 'margins', {k: round(v, 1) for k, v in st['margins'].items()})
    for w in (-0.12, 0.0, 0.108):
        for lf in (0.0, 0.04, 0.08):
            t = tip_slope(M, w, -90.0, lambda a, lf=lf: np.full(4, lf))
            tp = tip_slope(M, w, 0.0, lambda a, lf=lf: np.full(4, lf))
            print(f'w {w:+.3f} lift {lf:.2f}: side tip (right) {t:.1f} deg, pitch tip (nose down) {tp:.1f} deg')
