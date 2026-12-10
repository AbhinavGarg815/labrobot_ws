"""TensorRT wrappers for retrieval (MegaLoc), keypoints (RaCo-ALIKED) and matching (LightGlue)."""

import os

import cv2
import numpy as np

from labrobot_follow.trt_engine import TrtEngine

ENGINES = os.path.expanduser('~/labrobot_models/engines')
RETRIEVAL_ENGINE = 'megaloc_322_fp16.engine'
FEATURE_ENGINE = 'raco_aliked_480x640_k1024_fp16.engine'
MATCHER_ENGINE = 'lightglue_raco_aliked_k1024_fp16.engine'
RETRIEVAL_SIZE = 322
NUM_KEYPOINTS = 1024
MAX_PAIRS = 8


class Retrieval:
    """Whole-image place descriptor: RGB uint8 HxWx3 -> unit 8448-d vector."""

    def __init__(self, engines=ENGINES, max_batch=8):
        self.trt = TrtEngine(os.path.join(engines, RETRIEVAL_ENGINE),
                             {'image': (max_batch, RETRIEVAL_SIZE, RETRIEVAL_SIZE, 3)})
        self.max_batch = max_batch

    def embed(self, rgb_images):
        out = []
        for i in range(0, len(rgb_images), self.max_batch):
            chunk = rgb_images[i:i + self.max_batch]
            shape = (len(chunk), RETRIEVAL_SIZE, RETRIEVAL_SIZE, 3)
            view = self.trt.input_view('image', shape)
            for j, im in enumerate(chunk):
                view[j] = cv2.resize(im, (RETRIEVAL_SIZE, RETRIEVAL_SIZE), interpolation=cv2.INTER_AREA)
            d = self.trt.infer({'image': shape})['descriptor'].astype(np.float32)
            out.append(d / np.linalg.norm(d, axis=1, keepdims=True))
        return np.concatenate(out)

    def close(self):
        self.trt.close()


class Features:
    """RGB uint8 480x640x3 -> keypoints (K, 2) in pixels and descriptors (K, 128)."""

    def __init__(self, engines=ENGINES):
        self.trt = TrtEngine(os.path.join(engines, FEATURE_ENGINE))

    def extract(self, rgb):
        self.trt.inputs['image'][0] = rgb
        r = self.trt.infer()
        return r['keypoints'][0].astype(np.float32).copy(), r['descriptors'][0].astype(np.float32).copy()

    def close(self):
        self.trt.close()


class Matcher:
    """Match one query against up to 8 keyframes: for each query keypoint, its keyframe keypoint or -1."""

    def __init__(self, engines=ENGINES):
        self.trt = TrtEngine(os.path.join(engines, MATCHER_ENGINE),
                             {'keypoints': (2 * MAX_PAIRS, NUM_KEYPOINTS, 2),
                              'descriptors': (2 * MAX_PAIRS, NUM_KEYPOINTS, 128)})

    def match(self, kq, dq, kdb, ddb):
        n = len(kdb)
        assert 0 < n <= MAX_PAIRS
        ks = (2 * n, NUM_KEYPOINTS, 2)
        ds = (2 * n, NUM_KEYPOINTS, 128)
        kv = self.trt.input_view('keypoints', ks)
        dv = self.trt.input_view('descriptors', ds)
        kv[0::2], dv[0::2] = kq, dq
        kv[1::2], dv[1::2] = kdb, ddb
        r = self.trt.infer({'keypoints': ks, 'descriptors': ds})
        return r['match0'].copy(), r['score0'].astype(np.float32).copy()

    def close(self):
        self.trt.close()
