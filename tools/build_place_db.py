#!/usr/bin/env python3
"""Build the relocalisation place database from the saved RTAB-Map map.

    python3 tools/build_place_db.py                         # ~/.ros/rtabmap.db -> ~/labrobot_models/placedb/current
    python3 tools/build_place_db.py --map docs/maps/backup/X.db --out ~/labrobot_models/placedb/X

The map is copied first; the live file is never opened by rtabmap-export.
Needs the ROS environment (rtabmap-export) and the TensorRT engines (tools/build_reloc_models.sh).
"""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import argparse  # noqa: E402
import glob  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import shutil  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import tempfile  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_follow'))
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_reloc'))
from labrobot_reloc.models import Features, Retrieval  # noqa: E402
from labrobot_reloc.place_db import (DEFAULT_DIR, keypoint_xyz, read_calibration,  # noqa: E402
                                     read_poses)


def export_keyframes(map_db, work):
    db = os.path.join(work, 'map.db')
    shutil.copy2(map_db, db)
    out = os.path.join(work, 'out')
    r = subprocess.run(['rtabmap-export', '--images_id', '--poses_camera', '--poses_format', '11',
                        '--output_dir', out, db], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f'rtabmap-export failed: {r.stderr[-500:]}')
    return out


def file_sha256(path, limit=None):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        h.update(f.read(limit) if limit else f.read())
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.expanduser('~/.ros/rtabmap.db'))
    ap.add_argument('--out', default=DEFAULT_DIR)
    ap.add_argument('--keep-images', action='store_true', help='copy the keyframe JPEGs (for pictures)')
    a = ap.parse_args()

    t0 = time.time()
    work = tempfile.mkdtemp(prefix='placedb_')
    try:
        out = export_keyframes(a.map, work)
        poses = read_poses(os.path.join(out, 'map_camera_poses.txt'))
        ids = sorted(i for i in poses if os.path.exists(os.path.join(out, 'map_rgb', f'{i}.jpg')))
        K, T_base_cam, size = read_calibration(sorted(glob.glob(os.path.join(out, 'map_calib', '*')))[0])
        print(f'{len(ids)} keyframes, K fx={K[0, 0]:.1f}, image {size}, exported in {time.time() - t0:.0f} s',
              flush=True)

        feat, ret = Features(), Retrieval()
        n = len(ids)
        G = np.zeros((n, 8448), np.float16)
        KP = np.zeros((n, 1024, 2), np.float32)
        DE = np.zeros((n, 1024, 128), np.float16)
        XYZ = np.zeros((n, 1024, 3), np.float32)
        valid = np.zeros(n)
        for j, i in enumerate(ids):
            rgb = cv2.cvtColor(cv2.imread(os.path.join(out, 'map_rgb', f'{i}.jpg')), cv2.COLOR_BGR2RGB)
            depth = cv2.imread(os.path.join(out, 'map_depth', f'{i}.png'), cv2.IMREAD_UNCHANGED)
            if rgb.shape[:2] != (480, 640) or depth is None or depth.shape != (480, 640):
                raise RuntimeError(f'keyframe {i}: unexpected image size {rgb.shape} / '
                                   f'{None if depth is None else depth.shape}')
            G[j] = ret.embed([rgb])[0]
            KP[j], d = feat.extract(rgb)
            DE[j] = d
            XYZ[j] = keypoint_xyz(depth, KP[j], K)
            valid[j] = np.isfinite(XYZ[j][:, 0]).mean()
            if j % 100 == 0:
                print(f'  {j}/{n}  {time.time() - t0:.0f} s', flush=True)
        feat.close(); ret.close()

        os.makedirs(a.out, exist_ok=True)
        np.save(os.path.join(a.out, 'ids.npy'), np.array(ids, np.int64))
        np.save(os.path.join(a.out, 'T_map_cam.npy'), np.stack([poses[i][0] for i in ids]))
        np.save(os.path.join(a.out, 'stamps.npy'), np.array([poses[i][1] for i in ids]))
        np.save(os.path.join(a.out, 'K.npy'), K)
        np.save(os.path.join(a.out, 'T_base_cam.npy'), T_base_cam)
        np.save(os.path.join(a.out, 'global.npy'), G)
        np.save(os.path.join(a.out, 'kpts.npy'), KP)
        np.save(os.path.join(a.out, 'desc.npy'), DE)
        np.save(os.path.join(a.out, 'xyz.npy'), XYZ)
        if a.keep_images:
            os.makedirs(os.path.join(a.out, 'rgb'), exist_ok=True)
            for i in ids:
                shutil.copy2(os.path.join(out, 'map_rgb', f'{i}.jpg'), os.path.join(a.out, 'rgb'))
        st = os.stat(a.map)
        meta = {'map': os.path.abspath(a.map), 'map_size': st.st_size, 'map_mtime': st.st_mtime,
                'map_head_sha256': file_sha256(a.map, 1 << 20), 'built': time.strftime('%Y-%m-%d %H:%M'),
                'keyframes': len(ids), 'keypoints': 1024,
                'with_depth_median': float(np.median(valid)),
                'engines': ['megaloc_322_fp16', 'raco_aliked_480x640_k1024_fp16']}
        with open(os.path.join(a.out, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=1)
        print(f'place DB: {a.out}  {len(ids)} keyframes, median {np.median(valid):.0%} keypoints with '
              f'depth, {time.time() - t0:.0f} s')
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == '__main__':
    main()
