"""Offline tests for PnP + RANSAC and the plausibility gate (no ROS, no GPU)."""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from labrobot_reloc.pose import (base_pose_2d, coverage, estimate_pose, inv,  # noqa: E402
                                 plausible, project, same_pose, se3, transform)

K = np.array([[604.2, 0, 318.4], [0, 604.3, 251.8], [0, 0, 1.0]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def base_to_optical(pitch_deg=10.78, height=0.844):
    """T_base_cam of the real mount: optical Z forward and pitched down."""
    p = math.radians(pitch_deg)
    to_optical = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])   # optical axes in base axes
    tilt = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    return se3(tilt @ to_optical, [0.017, 0.017, height])


def scene(T_map_base, n=400, outlier_frac=0.4, noise_px=0.5, seed=1):
    """Map points the camera sees, their pixels, and a fraction of wrong pairs."""
    rng = np.random.default_rng(seed)
    T_map_cam = T_map_base @ base_to_optical()
    Xc = np.stack([rng.uniform(-2, 2, n), rng.uniform(-1, 1, n), rng.uniform(1.0, 5.0, n)], 1)
    uv, _ = project(K, Xc)
    keep = (uv[:, 0] > 0) & (uv[:, 0] < 640) & (uv[:, 1] > 0) & (uv[:, 1] < 480)
    Xc, uv = Xc[keep], uv[keep] + rng.normal(0, noise_px, (keep.sum(), 2))
    Xm = transform(T_map_cam, Xc)
    bad = rng.random(len(uv)) < outlier_frac
    uv[bad] = rng.uniform([0, 0], [640, 480], (bad.sum(), 2))
    return uv, Xm, bad, T_map_cam


def test_recovers_the_pose_with_40_percent_outliers():
    T_map_base = se3(rot_z(math.radians(37)), [2.5, -1.2, 0.0])
    uv, Xm, bad, T_map_cam = scene(T_map_base)
    T_cam_map, inl = estimate_pose(uv, Xm, K)
    est = inv(T_cam_map)
    assert np.linalg.norm(est[:3, 3] - T_map_cam[:3, 3]) < 0.01
    assert (inl & bad).sum() <= 0.02 * bad.sum()       # wrong pairs rejected
    assert inl[~bad].mean() > 0.95                      # right pairs kept


def test_base_pose_and_plausibility_of_a_real_pose():
    T_map_base = se3(rot_z(math.radians(-120)), [-0.7, 1.2, 0.0])
    uv, Xm, _, _ = scene(T_map_base, outlier_frac=0.3)
    T_cam_map, _ = estimate_pose(uv, Xm, K)
    (x, y, yaw), h, tilt = base_pose_2d(inv(T_cam_map) @ inv(base_to_optical()))
    assert same_pose((x, y, yaw), (-0.7, 1.2, math.radians(-120)), 0.02, 0.5)
    assert abs(h) < 0.02 and tilt < 0.5
    assert plausible(h, tilt)[0]


def test_implausible_poses_are_rejected():
    assert not plausible(0.4, 0.0)[0]       # floating
    assert not plausible(-0.2, 0.0)[0]      # under the floor
    assert not plausible(0.0, 12.0)[0]      # tipped over
    assert plausible(0.05, 3.0)[0]


def test_pure_noise_gives_no_pose_or_few_inliers():
    rng = np.random.default_rng(3)
    uv = rng.uniform([0, 0], [640, 480], (300, 2))
    Xm = rng.uniform([-3, -3, 0], [3, 3, 2], (300, 3))
    r = estimate_pose(uv, Xm, K)
    assert r is None or r[1].sum() < 30


def test_too_few_points():
    assert estimate_pose(np.zeros((5, 2)), np.ones((5, 3)), K) is None


def test_coverage_counts_grid_cells():
    assert coverage(np.array([[10, 10], [12, 11], [15, 9]])) == 1
    pts = np.array([[80 + 160 * c, 60 + 120 * r] for r in range(4) for c in range(4)], float)
    assert coverage(pts) == 16
    assert coverage(np.zeros((0, 2))) == 0


def test_same_pose_wraps_yaw():
    assert same_pose((0, 0, math.radians(179)), (0.1, 0, math.radians(-179)))
    assert not same_pose((0, 0, 0), (0.5, 0, 0))
    assert not same_pose((0, 0, 0), (0, 0, math.radians(15)))


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
