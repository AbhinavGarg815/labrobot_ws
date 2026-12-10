#!/usr/bin/env python3
"""Export the relocalisation models to ONNX, with preprocessing in the graph.

Run in ~/venvs/reloc_export (see tools/build_reloc_models.sh):
  MegaLoc (place retrieval), RaCo-ALIKED (keypoints) and LightGlue (matching).
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import torch

MODELS = Path.home() / 'labrobot_models'
WEIGHTS = MODELS / 'download' / 'reloc'
SRC = MODELS / 'download' / 'src'
ONNX_DIR = MODELS / 'onnx'

H, W = 480, 640
RETRIEVAL_SIZE = 322
NUM_KEYPOINTS = 1024
MAX_PAIRS = 8
MATCH_THRESHOLD = 0.1


def load_megaloc():
    sys.path.insert(0, str(SRC / 'MegaLoc'))
    import megaloc_model
    from megaloc_model import MegaLoc
    from safetensors.torch import load_file

    def log_otp_solver(log_a, log_b, M, num_iters=20, reg=1.0):
        # Same Sinkhorn as upstream minus a no-op squeeze() that TensorRT cannot parse.
        M = M / reg
        u, v = torch.zeros_like(log_a), torch.zeros_like(log_b)
        for _ in range(num_iters):
            u = log_a - torch.logsumexp(M + v.unsqueeze(1), dim=2)
            v = log_b - torch.logsumexp(M + u.unsqueeze(2), dim=1)
        return M + u.unsqueeze(2) + v.unsqueeze(1)
    megaloc_model.log_otp_solver = log_otp_solver

    def attention(self, x):
        # Explicit attention with a constant scale: TensorRT 10.3 computes the exported SDPA wrongly.
        B, N, C = x.shape
        qkv = self.qkv(x).reshape(B, N, 3, self.num_heads, self.head_dim).permute(2, 0, 3, 1, 4)
        q, k, v = qkv[0], qkv[1], qkv[2]
        a = torch.softmax((q * self.scale) @ k.transpose(-2, -1), dim=-1)
        return self.proj((a @ v).transpose(1, 2).reshape(B, N, C))
    megaloc_model.MultiHeadAttention.forward = attention
    net = MegaLoc()
    net.load_state_dict(load_file(str(WEIGHTS / 'megaloc.safetensors')), strict=True)
    return net.eval()


class MegaLocU8(torch.nn.Module):
    """uint8 NHWC RGB at 322x322 -> L2-normalised 8448-d descriptor."""

    def __init__(self, net):
        super().__init__()
        self.net = net
        self.register_buffer('mean', torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1) * 255)
        self.register_buffer('std', torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1) * 255)

    def forward(self, image):
        x = (image.float().permute(0, 3, 1, 2) - self.mean) / self.std
        return self.net(x)


def lightglue_dynamo():
    sys.path.insert(0, str(SRC / 'LightGlue-ONNX'))
    from lightglue_dynamo.config import RankerMode
    from lightglue_dynamo.models import LightGlue, RaCoALIKED
    return RankerMode, LightGlue, RaCoALIKED


class ExtractorU8(torch.nn.Module):
    """uint8 NHWC RGB 480x640 -> keypoints (pixels) and 128-d descriptors."""

    def __init__(self, ext):
        super().__init__()
        self.ext = ext

    def forward(self, image):
        x = image.float().permute(0, 3, 1, 2) / 255.0
        kpts, desc = self.ext.extract_for_matching(x)
        return kpts, desc


class MatcherFixed(torch.nn.Module):
    """LightGlue over P pairs with fixed-shape output: for each keypoint of image 0, its match in image 1 or -1."""

    def __init__(self, lg):
        super().__init__()
        self.lg = lg
        self.register_buffer('centre', torch.tensor([W / 2.0, H / 2.0]))
        self.scale = max(W, H) / 2.0

    def forward(self, keypoints, descriptors):
        k = (keypoints - self.centre) / self.scale
        d = self.lg.input_proj(descriptors)
        enc = self.lg.posenc(k)
        for i in range(self.lg.n_layers):
            d = self.lg.transformers[i](d, enc)
        scores = self.lg.log_assignment[self.lg.n_layers - 1](d)
        max0 = scores.max(2)
        m1 = scores.max(1).indices
        m0 = max0.indices
        idx = torch.arange(m0.shape[1], device=m0.device).expand_as(m0)
        mutual = idx == m1.gather(1, m0)
        score = max0.values.exp()
        ok = mutual & (score > MATCH_THRESHOLD)
        match0 = torch.where(ok, m0, torch.full_like(m0, -1)).to(torch.int32)
        return match0, torch.where(ok, score, torch.zeros_like(score))


REF_IMAGES = []


def slim(path):
    """Fold constants: TensorRT 10.3 needs Reduce axes as initializers."""
    import onnx
    import onnxslim
    onnx.save(onnxslim.slim(str(path)), str(path))


def sample_pair():
    """Two overlapping images (--ref-images), for reference outputs."""
    import cv2
    if len(REF_IMAGES) == 2:
        return [cv2.cvtColor(cv2.imread(p), cv2.COLOR_BGR2RGB) for p in REF_IMAGES]
    rng = np.random.default_rng(0)
    base = rng.integers(0, 255, (H, W, 3), np.uint8)
    return [base, np.roll(base, 12, axis=1)]


def export_megaloc(ref):
    import cv2
    w = MegaLocU8(load_megaloc()).eval()
    imgs = np.stack([cv2.resize(im, (RETRIEVAL_SIZE, RETRIEVAL_SIZE), interpolation=cv2.INTER_AREA)
                     for im in sample_pair()])
    x = torch.from_numpy(imgs)
    out = ONNX_DIR / f'megaloc_{RETRIEVAL_SIZE}_u8.onnx'
    with torch.no_grad():
        y = w(x)
        torch.onnx.export(w, (x,), str(out), input_names=['image'], output_names=['descriptor'],
                          opset_version=17, dynamo=False,
                          dynamic_axes={'image': {0: 'batch'}, 'descriptor': {0: 'batch'}})
    ref['megaloc_in'], ref['megaloc_out'] = imgs, y.numpy()
    print(f'megaloc: {out}  dim {y.shape[1]}  pair cosine {float(y[0] @ y[1]):.3f}')


def export_extractor_and_matcher(ref):
    RankerMode, LightGlue, RaCoALIKED = lightglue_dynamo()
    from onnxscript import opset20 as op

    def int_div(a, b, rounding_mode=None):
        return op.Div(a, b)
    table = {torch.ops.aten.div.Tensor_mode: int_div}

    ext = RaCoALIKED(num_keypoints=NUM_KEYPOINTS, raco_weights=str(WEIGHTS / 'raco.pth'),
                     aliked_weights=str(WEIGHTS / 'aliked-n16.pth'),
                     portable_deform_conv=True, ranker_mode=RankerMode.dense).eval()
    ext.fuse_batch_norm()
    we = ExtractorU8(ext).eval()
    imgs = np.stack(sample_pair())
    out_e = ONNX_DIR / f'raco_aliked_{H}x{W}_k{NUM_KEYPOINTS}_u8.onnx'
    with torch.no_grad():
        k0, d0 = we(torch.from_numpy(imgs[:1]))
        k1, d1 = we(torch.from_numpy(imgs[1:]))
        torch.onnx.export(we, (torch.from_numpy(imgs[:1]),), str(out_e), input_names=['image'],
                          output_names=['keypoints', 'descriptors'], opset_version=20, dynamo=True,
                          external_data=False, optimize=False, custom_translation_table=table)
    slim(out_e)
    ref['ext_in'] = imgs
    ref['ext_kpts'] = np.concatenate([k0.numpy(), k1.numpy()])
    ref['ext_desc'] = np.concatenate([d0.numpy(), d1.numpy()])
    print(f'extractor: {out_e}  keypoints {tuple(k0.shape)} descriptors {tuple(d0.shape)}')

    lg = LightGlue(url=str(WEIGHTS / 'raco_aliked_lightglue.pth'), input_dim=128).eval()
    sd = torch.load(str(WEIGHTS / 'raco_aliked_lightglue.pth'), map_location='cpu', weights_only=True)
    for i in range(lg.n_layers):
        for a, b in ((f'self_attn.{i}', f'transformers.{i}.self_attn'),
                     (f'cross_attn.{i}', f'transformers.{i}.cross_attn')):
            sd = {k.replace(a, b): v for k, v in sd.items()}
    res = lg.load_state_dict(sd, strict=False)
    missing = [k for k in res.missing_keys if k != 'confidence_thresholds']
    print(f'lightglue: missing {missing}, unexpected {res.unexpected_keys}')
    if missing:
        raise RuntimeError('LightGlue weights incomplete')
    wm = MatcherFixed(lg).eval()
    kp = torch.cat([k0, k1]); de = torch.cat([d0, d1])
    out_m = ONNX_DIR / f'lightglue_raco_aliked_k{NUM_KEYPOINTS}.onnx'
    pairs = torch.export.Dim('pairs', min=1, max=MAX_PAIRS)
    with torch.no_grad():
        m0, s0 = wm(kp, de)
        torch.onnx.export(wm, (kp.repeat(2, 1, 1), de.repeat(2, 1, 1)), str(out_m),
                          input_names=['keypoints', 'descriptors'], output_names=['match0', 'score0'],
                          opset_version=20, dynamo=True, external_data=False, optimize=False,
                          dynamic_shapes=({0: 2 * pairs}, {0: 2 * pairs}),
                          custom_translation_table=table)
    slim(out_m)
    ref['match0'], ref['score0'] = m0.numpy(), s0.numpy()
    print(f'matcher: {out_m}  {int((m0 >= 0).sum())} matches on the sample pair')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', choices=['megaloc', 'match'], default=None)
    ap.add_argument('--ref-images', nargs=2, default=[], help='two overlapping 640x480 images')
    a = ap.parse_args()
    REF_IMAGES[:] = a.ref_images
    ONNX_DIR.mkdir(parents=True, exist_ok=True)
    ref_path = MODELS / 'reloc_reference.npz'
    ref = dict(np.load(ref_path)) if ref_path.exists() else {}
    if a.only in (None, 'match'):
        export_extractor_and_matcher(ref)
    if a.only in (None, 'megaloc'):
        export_megaloc(ref)
    np.savez(ref_path, **ref)
    print(f'reference outputs: {ref_path}')


if __name__ == '__main__':
    main()
