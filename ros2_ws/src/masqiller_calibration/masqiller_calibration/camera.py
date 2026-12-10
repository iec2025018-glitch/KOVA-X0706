"""Camera calibration maths on top of OpenCV (cv2 4.x with aruco + fisheye: checked available on this machine).

Targets: chessboard (inner corners nx x ny, square size) or ChArUco (squares sx x sy, square / marker size, dictionary).
Object frame = OpenCV's: origin at inner corner (0, 0), x along the nx corners, y along the ny corners, z into the board.
"""
import math

import cv2
import numpy as np

from .geom import R_to_rpy, T_from, T_inv, rpy_to_R, rot_angle_deg


class Target:
    def __init__(self, kind='chessboard', nx=8, ny=5, square=0.05, marker=0.0375, dictionary='DICT_5X5_100'):
        self.kind, self.nx, self.ny, self.square = kind, nx, ny, square
        if kind == 'charuco':
            d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
            # nx, ny = number of SQUARES for ChArUco
            self.board = cv2.aruco.CharucoBoard((nx, ny), square, marker, d)
            self.detector = cv2.aruco.CharucoDetector(self.board)

    def object_points(self):
        if self.kind == 'charuco':
            return self.board.getChessboardCorners().astype(np.float32)
        g = np.mgrid[0:self.nx, 0:self.ny].T.reshape(-1, 2) * self.square
        return np.hstack([g, np.zeros((len(g), 1))]).astype(np.float32)

    def detect(self, img):
        """returns (image points (N,1,2) float32, object points (N,3)) or None."""
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self.kind == 'charuco':
            cc, ids, _mc, _mi = self.detector.detectBoard(gray)
            if ids is None or len(ids) < 6:
                return None
            obj = self.board.getChessboardCorners()[ids.ravel()].astype(np.float32)
            return cc.astype(np.float32), obj
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, c = cv2.findChessboardCorners(gray, (self.nx, self.ny), flags)
        if not ok:
            ok, c = cv2.findChessboardCornersSB(gray, (self.nx, self.ny), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
            if not ok:
                return None
        else:
            c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
        return c.astype(np.float32), self.object_points()

    def reversed(self, img_pts):
        """the same detection with the corner order rotated by 180 deg (chessboard ordering ambiguity)."""
        return img_pts[::-1].copy()


def calibrate(views, size, model='pinhole', fix_k3=True):
    """views: list of (img_pts, obj_pts). model pinhole (k1 k2 p1 p2 [k3]) | fisheye (equidistant k1..k4).
    Returns dict(K, D, rms, per_view_rms, model, size)."""
    objs = [o.reshape(-1, 1, 3).astype(np.float64) if model == 'fisheye' else o.astype(np.float32) for _i, o in views]
    imgs = [i.reshape(-1, 1, 2).astype(np.float64) if model == 'fisheye' else i.astype(np.float32) for i, _o in views]
    if model == 'fisheye':
        K = np.eye(3); D = np.zeros((4, 1))
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW | cv2.fisheye.CALIB_CHECK_COND
        crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)
        try:
            rms, K, D, rv, tv = cv2.fisheye.calibrate(objs, imgs, size, K, D, flags=flags, criteria=crit)
        except cv2.error:            # a degenerate view: retry without the condition check
            flags &= ~cv2.fisheye.CALIB_CHECK_COND
            rms, K, D, rv, tv = cv2.fisheye.calibrate(objs, imgs, size, K, D, flags=flags, criteria=crit)
        per = []
        for o, i, r, t in zip(objs, imgs, rv, tv):
            p, _ = cv2.fisheye.projectPoints(o, r, t, K, D)
            per.append(float(np.sqrt(np.mean(np.sum((p - i) ** 2, -1)))))
    else:
        flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
        rms, K, D, rv, tv = cv2.calibrateCamera(objs, imgs, size, None, None, flags=flags)
        per = []
        for o, i, r, t in zip(objs, imgs, rv, tv):
            p, _ = cv2.projectPoints(o, r, t, K, D)
            per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, -1)))))
    return dict(K=K, D=np.asarray(D).ravel(), rms=float(rms), per_view_rms=per, model=model, size=size,
                rvecs=rv, tvecs=tv)


def solve_pnp(img_pts, obj_pts, K, D, model='pinhole'):
    """target -> camera optical transform (4x4) and the reprojection rms."""
    if model == 'fisheye':
        und = cv2.fisheye.undistortPoints(img_pts.reshape(-1, 1, 2).astype(np.float64), K, np.asarray(D, float).reshape(4, 1))
        Kp, Dp, pts = np.eye(3), np.zeros(5), und.reshape(-1, 1, 2)
    else:
        Kp, Dp, pts = K, np.asarray(D, float), img_pts.reshape(-1, 1, 2).astype(np.float64)
    ok, rv, tv = cv2.solvePnP(obj_pts.astype(np.float64), pts, Kp, Dp, flags=cv2.SOLVEPNP_ITERATIVE)
    rv, tv = cv2.solvePnPRefineLM(obj_pts.astype(np.float64), pts, Kp, Dp, rv, tv)
    R, _ = cv2.Rodrigues(rv)
    p, _ = cv2.projectPoints(obj_pts.astype(np.float64), rv, tv, Kp, Dp)
    res = p.reshape(-1, 2) - pts.reshape(-1, 2)
    if model == 'fisheye':
        res = res * K[0, 0]          # normalised -> pixels (approx.)
    return T_from(tv.ravel(), R), float(np.sqrt(np.mean(np.sum(res ** 2, 1))))


# optical frame (z forward, x right, y down) relative to the camera_link (x forward, y left, z up): URDF rpy (-pi/2, 0, -pi/2)
R_LINK_OPT = rpy_to_R(-math.pi / 2, 0, -math.pi / 2)
T_LINK_OPT = T_from(np.zeros(3), R_LINK_OPT)


def link_from_optical(T_body_opt):
    return T_body_opt @ T_inv(T_LINK_OPT)


def target_from_center(center, facing_yaw, tilt_back, nx, ny, square):
    """target object-frame pose in the body from an easy tape measurement: pattern centre (x, y, z) in base_link, the
    direction the printed face looks at (yaw in base_link, rad) and how far the board leans back from vertical (rad).
    x of the pattern is horizontal (to the right when you face the print), y points down the board."""
    f = np.array([math.cos(facing_yaw) * math.cos(tilt_back), math.sin(facing_yaw) * math.cos(tilt_back), math.sin(tilt_back)])
    z = -f
    x = np.cross([0, 0, 1.0], z); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z], 1)
    o = np.asarray(center, float) - R @ np.array([(nx - 1) * square / 2, (ny - 1) * square / 2, 0.0])
    return T_from(o, R)


def depth_points(depth, K, stride=4, zmin=0.25, zmax=4.0):
    h, w = depth.shape
    v, u = np.mgrid[0:h:stride, 0:w:stride]
    z = depth[::stride, ::stride]
    ok = np.isfinite(z) & (z > zmin) & (z < zmax)
    x = (u[ok] - K[0, 2]) * z[ok] / K[0, 0]; y = (v[ok] - K[1, 2]) * z[ok] / K[1, 1]
    return np.stack([x, y, z[ok]], 1)


def camera_info_yaml(name, res):
    K, D = res['K'], res['D']; w, h = res['size']
    if res['model'] == 'fisheye':
        dist_model = 'equidistant'
    else:
        dist_model = 'plumb_bob'
        D = np.concatenate([D, np.zeros(max(0, 5 - len(D)))])[:5]
    P = np.hstack([K, np.zeros((3, 1))])
    return dict(image_width=int(w), image_height=int(h), camera_name=name,
                camera_matrix=dict(rows=3, cols=3, data=[float(v) for v in K.ravel()]),
                distortion_model=dist_model, distortion_coefficients=dict(rows=1, cols=len(D), data=[float(v) for v in D]),
                rectification_matrix=dict(rows=3, cols=3, data=[float(v) for v in np.eye(3).ravel()]),
                projection_matrix=dict(rows=3, cols=4, data=[float(v) for v in P.ravel()]))


def pose_err(Ta, Tb):
    return float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3])), rot_angle_deg(Ta[:3, :3].T @ Tb[:3, :3])


def rpy_deg(T):
    return np.degrees(R_to_rpy(T[:3, :3]))
