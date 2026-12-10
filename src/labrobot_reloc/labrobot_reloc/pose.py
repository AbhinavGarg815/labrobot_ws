"""Metric pose from 2D-3D matches (PnP + RANSAC) and the physical plausibility gate."""

import math

import cv2
import numpy as np

REPROJ_PX = 4.0             # inlier threshold; ALIKED keypoints are sub-pixel, map depth is not
RANSAC_ITERS = 2000
RANSAC_CONFIDENCE = 0.999
MIN_POINTS = 12
MAX_BASE_HEIGHT_M = 0.10    # the base must sit on the floor
MAX_TILT_DEG = 5.0          # and level: the floor is flat
COVERAGE_GRID = 4           # inliers counted per cell of a 4x4 image grid


def se3(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).reshape(3)
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return se3(R.T, -R.T @ t)


def transform(T, X):
    return X @ T[:3, :3].T + T[:3, 3]


def project(K, X_cam):
    z = X_cam[:, 2]
    uv = X_cam[:, :2] / z[:, None]
    return np.stack([K[0, 0] * uv[:, 0] + K[0, 2], K[1, 1] * uv[:, 1] + K[1, 2]], 1), z


def estimate_pose(pts2d, pts3d, K, reproj_px=REPROJ_PX, iters=RANSAC_ITERS, seed=0):
    """T_cam_world (X_cam = T @ X_world) and the inlier mask, or None.

    RANSAC over minimal 4-point P3P samples, then Levenberg-Marquardt on the inliers.
    """
    pts2d = np.ascontiguousarray(pts2d, np.float64).reshape(-1, 2)
    pts3d = np.ascontiguousarray(pts3d, np.float64).reshape(-1, 3)
    if len(pts2d) < MIN_POINTS:
        return None
    cv2.setRNGSeed(seed)
    ok, rvec, tvec, idx = cv2.solvePnPRansac(
        pts3d, pts2d, K, None, iterationsCount=iters, reprojectionError=reproj_px,
        confidence=RANSAC_CONFIDENCE, flags=cv2.SOLVEPNP_AP3P)
    if not ok or idx is None or len(idx) < MIN_POINTS:
        return None
    idx = idx.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(pts3d[idx], pts2d[idx], K, None, rvec, tvec)
    T = se3(cv2.Rodrigues(rvec)[0], tvec)
    uv, z = project(K, transform(T, pts3d))
    err = np.linalg.norm(uv - pts2d, axis=1)
    inliers = (z > 0) & (err < reproj_px)
    if inliers.sum() < MIN_POINTS:
        return None
    return T, inliers


def coverage(pts2d, width=640, height=480, grid=COVERAGE_GRID):
    """Number of image grid cells holding at least one point (spread, not clumped)."""
    if len(pts2d) == 0:
        return 0
    c = np.clip((pts2d[:, 0] * grid / width).astype(int), 0, grid - 1)
    r = np.clip((pts2d[:, 1] * grid / height).astype(int), 0, grid - 1)
    return len(set(zip(r.tolist(), c.tolist())))


def base_pose_2d(T_map_base):
    """(x, y, yaw) of the base in the map, plus its height and tilt (deg)."""
    R = T_map_base[:3, :3]
    yaw = math.atan2(R[1, 0], R[0, 0])
    tilt = math.degrees(math.acos(np.clip(R[2, 2], -1.0, 1.0)))
    return (float(T_map_base[0, 3]), float(T_map_base[1, 3]), yaw), float(T_map_base[2, 3]), tilt


def plausible(height, tilt_deg):
    """A real robot pose: on the floor and level. Returns (ok, reason)."""
    if abs(height) > MAX_BASE_HEIGHT_M:
        return False, f'base {height:+.2f} m off the floor'
    if tilt_deg > MAX_TILT_DEG:
        return False, f'base tilted {tilt_deg:.1f} deg'
    return True, 'ok'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def same_pose(p, q, max_m=0.30, max_deg=10.0):
    return (math.hypot(p[0] - q[0], p[1] - q[1]) <= max_m and
            abs(math.degrees(wrap(p[2] - q[2]))) <= max_deg)
