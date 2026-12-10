"""The place database: one entry per map keyframe (global descriptor, keypoints, their 3D points)."""

import json
import os

import numpy as np

DEFAULT_DIR = os.path.expanduser('~/labrobot_models/placedb/current')
MIN_DEPTH_M, MAX_DEPTH_M = 0.3, 6.0
EDGE_REL = 0.03             # depth spread in the 3x3 patch: above 3% the pixel sits on an edge


def quat_to_R(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def read_poses(path):
    """rtabmap-export --poses_camera --poses_format 11: {id: (T_map_cam, stamp)}."""
    out = {}
    with open(path) as f:
        for line in f:
            if line.startswith('#') or not line.strip():
                continue
            stamp, x, y, z, qx, qy, qz, qw, i = line.split()
            T = np.eye(4)
            T[:3, :3] = quat_to_R(float(qx), float(qy), float(qz), float(qw))
            T[:3, 3] = [float(x), float(y), float(z)]
            out[int(i)] = (T, float(stamp))
    return out


def read_calibration(path):
    """K and T_base_cam from an rtabmap-export calibration YAML (ROS camera_info style)."""
    import yaml
    with open(path) as f:
        text = ''.join(line for line in f if not line.startswith('%'))
    c = yaml.safe_load(text)
    K = np.array(c['camera_matrix']['data'], np.float64).reshape(3, 3)
    T = np.eye(4)
    T[:3, :4] = np.array(c['local_transform']['data'], np.float64).reshape(3, 4)
    return K, T, (int(c['image_width']), int(c['image_height']))


def keypoint_xyz(depth_mm, kpts, K):
    """3D point (camera frame) under each keypoint, NaN where depth is missing or on an edge."""
    h, w = depth_mm.shape
    u = np.clip(np.round(kpts[:, 0]).astype(int), 1, w - 2)
    v = np.clip(np.round(kpts[:, 1]).astype(int), 1, h - 2)
    patch = np.stack([depth_mm[v + dv, u + du] for dv in (-1, 0, 1) for du in (-1, 0, 1)], 1)
    patch = patch.astype(np.float32) / 1000.0
    z = np.median(patch, axis=1)
    ok = (patch.min(1) > 0) & (z > MIN_DEPTH_M) & (z < MAX_DEPTH_M)
    ok &= (patch.max(1) - patch.min(1)) < EDGE_REL * z
    X = np.stack([(kpts[:, 0] - K[0, 2]) * z / K[0, 0], (kpts[:, 1] - K[1, 2]) * z / K[1, 1], z], 1)
    X[~ok] = np.nan
    return X.astype(np.float32)


class PlaceDB:
    """Loaded read-only; local features are memory-mapped and read per candidate."""

    def __init__(self, path=DEFAULT_DIR):
        self.path = path
        with open(os.path.join(path, 'meta.json')) as f:
            self.meta = json.load(f)
        ld = lambda n, mm=None: np.load(os.path.join(path, n + '.npy'), mmap_mode=mm)  # noqa: E731
        self.ids = ld('ids')
        self.T_map_cam = ld('T_map_cam')
        self.stamps = ld('stamps')
        self.K = ld('K')
        self.T_base_cam = ld('T_base_cam')
        self.global_desc = ld('global').astype(np.float32)
        self.kpts = ld('kpts', 'r')
        self.desc = ld('desc', 'r')
        self.xyz = ld('xyz', 'r')

    def __len__(self):
        return len(self.ids)

    def base_xy_yaw(self):
        """(N, 3) base poses in the map, for display and for checks against the live graph."""
        from .pose import base_pose_2d, inv
        Tb = inv(self.T_base_cam)
        return np.array([base_pose_2d(T @ Tb)[0] for T in self.T_map_cam])

    def top_k(self, q, k=5, exclude=None):
        """Indices and cosine similarities of the k most similar keyframes."""
        sim = self.global_desc @ q
        if exclude is not None:
            sim = np.where(exclude, -2.0, sim)
        idx = np.argsort(-sim)[:k]
        return idx, sim[idx]

    def map_points(self, i):
        """Keypoints, descriptors and map-frame 3D points of entry i (NaN rows: no depth)."""
        from .pose import transform
        return (np.asarray(self.kpts[i], np.float32), np.asarray(self.desc[i], np.float32),
                transform(self.T_map_cam[i], np.asarray(self.xyz[i], np.float32)))
