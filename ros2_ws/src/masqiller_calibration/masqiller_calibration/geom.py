"""Small geometry / estimation toolbox (numpy only: scipy is not available on the robot image).

Conventions: URDF rpy, R = Rz(yaw) Ry(pitch) Rx(roll); a joint origin (xyz, rpy) maps child -> parent:
p_parent = R(rpy) p_child + xyz.
"""
import math

import numpy as np


def rpy_to_R(r, p=None, y=None):
    if p is None:
        r, p, y = r
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    R = np.asarray(R, float)
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2]); y = math.atan2(R[1, 0], R[0, 0])
    else:                       # gimbal lock: put everything in yaw
        r = 0.0; y = math.atan2(-R[0, 1], R[1, 1])
    return np.array([r, p, y])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_so3(w):
    w = np.asarray(w, float); th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = w / th; K = skew(k)
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def log_so3(R):
    R = np.asarray(R, float)
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2)); th = math.acos(c)
    if th < 1e-9:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    if math.pi - th < 1e-6:
        # 180 deg: axis from the largest diagonal element
        i = int(np.argmax(np.diag(R))); v = R[:, i] + np.eye(3)[i]
        return th * v / np.linalg.norm(v)
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def rot_angle_deg(R):
    return math.degrees(np.linalg.norm(log_so3(R)))


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w); x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def T_from(xyz, R):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = xyz
    return T


def T_inv(T):
    Ti = np.eye(4); Ti[:3, :3] = T[:3, :3].T; Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def wahba(body_vecs, unit_vecs, weights=None):
    """Rotation R (unit -> body) minimising sum w_k |b_k - R u_k|^2 (SVD / Kabsch). Returns R and the
    information matrix condition (smallest singular value of B, a measure of how well all 3 axes are seen)."""
    b = np.asarray(body_vecs, float); u = np.asarray(unit_vecs, float)
    w = np.ones(len(b)) if weights is None else np.asarray(weights, float)
    B = (w[:, None] * b).T @ u
    U, S, Vt = np.linalg.svd(B)
    D = np.diag([1, 1, np.sign(np.linalg.det(U) * np.linalg.det(Vt))])
    return U @ D @ Vt, S


def gauss_newton(fun, x0, iters=50, tol=1e-12, lm=1e-6, jac_eps=1e-7):
    """Levenberg-Marquardt on residual function fun(x) -> r (numeric Jacobian). Returns x, cov (unscaled by sigma^2
    estimate), final residual."""
    x = np.asarray(x0, float).copy()
    r = fun(x); cost = r @ r; lam = lm
    for _ in range(iters):
        J = np.empty((len(r), len(x)))
        for i in range(len(x)):
            dx = np.zeros_like(x); dx[i] = jac_eps * max(1.0, abs(x[i]))
            J[:, i] = (fun(x + dx) - r) / dx[i]
        H = J.T @ J; g = J.T @ r
        improved = False
        for _k in range(20):
            step = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-12), g)
            xn = x + step; rn = fun(xn); cn = rn @ rn
            if cn < cost:
                x, r, cost = xn, rn, cn; lam = max(lam / 10, 1e-12); improved = True
                break
            lam *= 10
        if not improved or np.linalg.norm(step) < tol * (1 + np.linalg.norm(x)):
            break
    J = np.empty((len(r), len(x)))
    for i in range(len(x)):
        dx = np.zeros_like(x); dx[i] = jac_eps * max(1.0, abs(x[i]))
        J[:, i] = (fun(x + dx) - r) / dx[i]
    dof = max(len(r) - len(x), 1)
    s2 = (r @ r) / dof
    try:
        cov = np.linalg.inv(J.T @ J) * s2
    except np.linalg.LinAlgError:
        cov = np.full((len(x), len(x)), np.nan)
    return x, cov, r


# ------------------------------------------------------------------------------------------------ SE(2)
def se2(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def se2_params(T):
    return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])


def se2_log(T):
    """twist (vx, vy, w) * 1 s that generates T in 1 s (constant body twist)."""
    x, y, th = se2_params(T)
    if abs(th) < 1e-9:
        return np.array([x, y, th])
    a = math.sin(th) / th; b = (1 - math.cos(th)) / th
    V = np.array([[a, -b], [b, a]])
    v = np.linalg.solve(V, [x, y])
    return np.array([v[0], v[1], th])


# ------------------------------------------------------------------------------------------------ lines / planes
def fit_line_tls(P, w=None):
    """total least squares line through 2D points: returns (n, d) with n unit normal, n.p = d, d >= 0, and rms."""
    P = np.asarray(P, float); w = np.ones(len(P)) if w is None else np.asarray(w, float)
    c = (w[:, None] * P).sum(0) / w.sum(); Q = P - c
    C = (w[:, None] * Q).T @ Q
    ev, V = np.linalg.eigh(C); n = V[:, 0]; d = n @ c
    if d < 0:
        n, d = -n, -d
    rms = math.sqrt(max(ev[0], 0) / w.sum())
    return n, d, rms


def ransac_line(P, thresh=0.03, iters=300, rng=None, min_inliers=20):
    rng = np.random.default_rng(0) if rng is None else rng
    P = np.asarray(P, float); best = None
    if len(P) < 2:
        return None
    for _ in range(iters):
        i, j = rng.choice(len(P), 2, replace=False)
        t = P[j] - P[i]; L = np.linalg.norm(t)
        if L < 1e-3:
            continue
        n = np.array([-t[1], t[0]]) / L; d = n @ P[i]
        inl = np.abs(P @ n - d) < thresh
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < min_inliers:
        return None
    for _ in range(3):                  # refine
        n, d, _r = fit_line_tls(P[best])
        best = np.abs(P @ n - d) < thresh
    n, d, rms = fit_line_tls(P[best])
    return n, d, rms, best


def fit_plane(P):
    """least squares plane: unit normal n, offset d (n.p = d), rms."""
    P = np.asarray(P, float); c = P.mean(0); Q = P - c
    ev, V = np.linalg.eigh(Q.T @ Q); n = V[:, 0]; d = n @ c
    return n, d, math.sqrt(max(ev[0], 0) / len(P))


def ransac_plane(P, thresh=0.01, iters=200, rng=None):
    rng = np.random.default_rng(0) if rng is None else rng
    P = np.asarray(P, float); best = None
    for _ in range(iters):
        idx = rng.choice(len(P), 3, replace=False)
        a, b, c = P[idx]; n = np.cross(b - a, c - a); L = np.linalg.norm(n)
        if L < 1e-9:
            continue
        n /= L; d = n @ a
        inl = np.abs(P @ n - d) < thresh
        if best is None or inl.sum() > best.sum():
            best = inl
    for _ in range(3):
        n, d, _r = fit_plane(P[best]); best = np.abs(P @ n - d) < thresh
    n, d, rms = fit_plane(P[best])
    return n, d, rms, best
