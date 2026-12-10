#!/usr/bin/env python3
"""Parity + latency + memory check of the relocalisation TensorRT engines.

    python3 tools/check_reloc_models.py
    python3 tools/check_reloc_models.py --runs 100
"""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import argparse  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_follow'))
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_reloc'))
from labrobot_reloc.models import Features, Matcher, Retrieval  # noqa: E402

M = Path.home() / 'labrobot_models'


def avail_mb():
    """System MemAvailable: on the Jetson, GPU memory is system RAM and not all of it shows in RSS."""
    with open('/proc/meminfo') as f:
        for line in f:
            if line.startswith('MemAvailable'):
                return int(line.split()[1]) / 1024
    return 0.0


def rss_mb():
    with open('/proc/self/status') as f:
        for line in f:
            if line.startswith('VmRSS'):
                return int(line.split()[1]) / 1024
    return 0.0


def timeit(fn, runs):
    for _ in range(5):
        fn()
    t = []
    for _ in range(runs):
        t0 = time.perf_counter()
        fn()
        t.append((time.perf_counter() - t0) * 1000)
    return float(np.mean(t)), float(np.percentile(t, 95))


def verdict(ok):
    return 'PASS' if ok else 'FAIL'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=50)
    a = ap.parse_args()
    ref = np.load(M / 'reloc_reference.npz')
    ok_all = True
    base, base_avail = rss_mb(), avail_mb()
    print(f'process RSS before loading: {base:.0f} MB; system available {base_avail:.0f} MB')

    f = Features()
    print(f'+ features loaded: RSS {rss_mb():.0f} MB, system available {avail_mb():.0f} MB')
    kp, de = [], []
    for i in range(2):
        k, d = f.extract(ref['ext_in'][i])
        kr, dr = ref['ext_kpts'][i], ref['ext_desc'][i]
        dist = np.linalg.norm(kr[:, None] - k[None], axis=2)
        near = dist.min(1) < 1.0
        j = dist.argmin(1)
        cos = (dr[near] * d[j[near]]).sum(1) / (np.linalg.norm(dr[near], axis=1) * np.linalg.norm(d[j[near]], axis=1))
        ok = near.mean() > 0.95
        ok_all &= ok
        print(f'  aliked image {i}: {near.mean():.1%} keypoints within 1 px of torch {verdict(ok)}; '
              f'descriptor cosine median {np.median(cos):.4f} p5 {np.percentile(cos, 5):.4f} (info: '
              f'TensorRT differs from torch here in FP32 too; judged by the matches below)')
        kp.append(k); de.append(d)
    print('  aliked ms mean/p95: %.1f / %.1f' % timeit(lambda: f.extract(ref['ext_in'][0]), a.runs))

    m = Matcher()
    print(f'+ matcher loaded: RSS {rss_mb():.0f} MB, system available {avail_mb():.0f} MB')
    m0, s0 = m.match(ref['ext_kpts'][0], ref['ext_desc'][0], ref['ext_kpts'][1:2], ref['ext_desc'][1:2])
    r0 = ref['match0'][0]
    both = (m0[0] >= 0) | (r0 >= 0)
    agree = (m0[0][both] == r0[both]).mean()
    ok = agree > 0.95
    ok_all &= ok
    print(f'  lightglue: {int((m0[0] >= 0).sum())} matches vs torch {int((r0 >= 0).sum())}, '
          f'agreement {agree:.1%} {verdict(ok)}')
    m_trt, _ = m.match(kp[0], de[0], kp[1][None], de[1][None])
    near0 = np.linalg.norm(ref['ext_kpts'][0][:, None] - kp[0][None], axis=2).argmin(1)
    near1 = np.linalg.norm(ref['ext_kpts'][1][:, None] - kp[1][None], axis=2).argmin(1)
    tm = np.where(r0 >= 0)[0]
    same = np.mean([m_trt[0][near0[i]] == near1[r0[i]] for i in tm])
    ok = (m_trt[0] >= 0).sum() >= 0.9 * len(tm) and same > 0.9
    ok_all &= ok
    print(f'  end to end (TensorRT keypoints + matcher): {int((m_trt[0] >= 0).sum())} matches, '
          f'{same:.1%} of the torch matches reproduced {verdict(ok)}')
    for n in (1, 5, 8):
        kd = np.repeat(kp[1][None], n, 0); dd = np.repeat(de[1][None], n, 0)
        print(f'  lightglue {n} pair(s) ms mean/p95: %.1f / %.1f' %
              timeit(lambda: m.match(kp[0], de[0], kd, dd), a.runs))

    r = Retrieval()
    print(f'+ retrieval loaded: RSS {rss_mb():.0f} MB, system available {avail_mb():.0f} MB')
    y = r.embed(list(ref['megaloc_in']))
    cos = (y * ref['megaloc_out']).sum(1)
    pair, pair_ref = float(y[0] @ y[1]), float(ref['megaloc_out'][0] @ ref['megaloc_out'][1])
    ok = cos.min() > 0.98 and abs(pair - pair_ref) < 0.01
    ok_all &= ok
    print(f'  megaloc cosine to torch {np.round(cos, 4).tolist()}, pair similarity {pair:.4f} '
          f'(torch {pair_ref:.4f}) {verdict(ok)}')
    print('  megaloc ms mean/p95: %.1f / %.1f' % timeit(lambda: r.embed([ref['ext_in'][0]]), a.runs))

    peak, peak_avail = rss_mb(), avail_mb()
    for x in (f, m, r):
        x.close()
    print(f'all three loaded: RSS {peak:.0f} MB (+{peak - base:.0f}), system available '
          f'{peak_avail:.0f} MB (-{base_avail - peak_avail:.0f}); after close: RSS {rss_mb():.0f} MB, '
          f'available {avail_mb():.0f} MB')
    print('ALL PASS' if ok_all else 'SOME FAILED')
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
