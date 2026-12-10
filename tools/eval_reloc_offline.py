#!/usr/bin/env python3
"""Offline test of learned relocalisation on the map's own keyframes (robot not needed).

    python3 tools/eval_reloc_offline.py                 # every 3rd keyframe as a query
    python3 tools/eval_reloc_offline.py --step 1 --exclude-s 30

A: each query is localised against the database WITHOUT the keyframes taken within
   --exclude-s seconds of it, so only a later or earlier visit of the place can match.
   Truth is the query's own optimised map pose.
B: hard negatives - the query is forced against the 5 most similar keyframes taken more
   than 3 m away. Any 'match' there is a false accept.
Needs a place DB built with --keep-images.
"""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import argparse  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_follow'))
sys.path.insert(0, str(ROOT / 'src' / 'labrobot_reloc'))
from labrobot_reloc.place_db import DEFAULT_DIR, PlaceDB  # noqa: E402
from labrobot_reloc.pose import same_pose, wrap  # noqa: E402
from labrobot_reloc.relocaliser import Relocaliser, evaluate  # noqa: E402

OK_M, OK_DEG = 0.30, 10.0
FAR_M = 3.0


def err(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1]), abs(math.degrees(wrap(p[2] - q[2])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--db', default=DEFAULT_DIR)
    ap.add_argument('--step', type=int, default=3)
    ap.add_argument('--exclude-s', type=float, default=30.0)
    ap.add_argument('--no-negatives', action='store_true')
    ap.add_argument('--out', default=str(ROOT / 'docs' / 'logs' / 'reloc'))
    a = ap.parse_args()

    db = PlaceDB(a.db)
    gt = db.base_xy_yaw()
    rel = Relocaliser(db)
    queries = list(range(0, len(db), a.step))
    rows = []
    t0 = time.time()
    for n, qi in enumerate(queries):
        rgb = cv2.cvtColor(cv2.imread(os.path.join(a.db, 'rgb', f'{db.ids[qi]}.jpg')), cv2.COLOR_BGR2RGB)
        excl = np.abs(db.stamps - db.stamps[qi]) < a.exclude_s
        others = np.where(~excl)[0]
        revisit = any(same_pose(gt[e], gt[qi], 1.0, 30.0) for e in others)
        v = rel.query(rgb, exclude=excl)
        row = {'query': int(db.ids[qi]), 'gt': gt[qi].tolist(), 'revisit': revisit,
               'verdict': v['verdict'], 'inliers': v['inliers'], 'ms': v['ms'],
               'retrieved': [c['id'] for c in v['candidates']],
               'retrieved_ok': [bool(same_pose(gt[c['index']], gt[qi], 2.0, 45.0)) for c in v['candidates']],
               'cand': [(c['id'], c['inliers'], c['coverage'], c['plausible'],
                         None if c['pose'] is None else list(c['pose'])) for c in v['candidates']]}
        row['cand_err'] = [(c['inliers'], c['coverage'], c['plausible']) + err(c['pose'], gt[qi])
                           for c in v['candidates'] if c['pose'] is not None]
        if v['pose'] is not None:
            row['pose'] = list(v['pose'])
            row['err_m'], row['err_deg'] = err(v['pose'], gt[qi])
        if not a.no_negatives:
            far = others[np.hypot(gt[others, 0] - gt[qi, 0], gt[others, 1] - gt[qi, 1]) > FAR_M]
            if len(far):
                sim = db.global_desc[far] @ db.global_desc[qi]
                neg = far[np.argsort(-sim)[:5]]
                cands, _ = rel.candidates(rgb, indices=neg)
                nv = evaluate(cands)
                row['cand_err'] += [(c['inliers'], c['coverage'], c['plausible']) + err(c['pose'], gt[qi])
                                    for c in cands if c['pose'] is not None]
                row['neg_verdict'] = nv['verdict']
                if nv['pose'] is not None:
                    row['neg_pose'] = list(nv['pose'])
                    row['neg_err_m'], row['neg_err_deg'] = err(nv['pose'], gt[qi])
                    row['neg_inliers'] = nv['inliers']
                    row['neg_dist_m'] = float(min(np.hypot(gt[c['index'], 0] - gt[qi, 0],
                                                           gt[c['index'], 1] - gt[qi, 1])
                                                  for c in cands if c['good']))
                row['neg_max_inliers'] = max(c['inliers'] for c in cands)
                row['neg_max_inliers_plausible'] = max([c['inliers'] for c in cands if c['plausible']] or [0])
        rows.append(row)
        if n % 25 == 0:
            print(f'  {n}/{len(queries)} queries, {time.time() - t0:.0f} s', flush=True)
    rel.close()

    def pct(x, n):
        return f'{x}/{n} ({100.0 * x / max(n, 1):.0f}%)'
    R = [r for r in rows if r['revisit']]
    correct = [r for r in rows if r['verdict'] == 'match' and r['err_m'] <= OK_M and r['err_deg'] <= OK_DEG]
    wrong = [r for r in rows if r['verdict'] == 'match' and not (r['err_m'] <= OK_M and r['err_deg'] <= OK_DEG)]
    print(f'\nA. {len(rows)} queries, {len(R)} with a revisit in the database (within 1 m / 30 deg)')
    print(f'   retrieval recall@1 {pct(sum(r["retrieved_ok"][0] for r in R), len(R))}, '
          f'recall@5 {pct(sum(any(r["retrieved_ok"]) for r in R), len(R))}  (within 2 m / 45 deg)')
    for name in ('match', 'ambiguous', 'none'):
        sub = [r for r in rows if r['verdict'] == name]
        print(f'   {name:9s} {pct(len(sub), len(rows))}  (of revisit queries: '
              f'{pct(sum(r["verdict"] == name for r in R), len(R))})')
    print(f'   correct (<= {OK_M} m, {OK_DEG:.0f} deg): {pct(len(correct), len(rows))}; '
          f'on revisit queries {pct(sum(r in correct for r in R), len(R))}')
    print(f'   WRONG single-view matches (false accepts before the geometric gate): {len(wrong)}')
    for r in wrong:
        print(f'     query {r["query"]}: err {r["err_m"]:.2f} m / {r["err_deg"]:.0f} deg, {r["inliers"]} inliers')
    if correct:
        e = np.array([r['err_m'] for r in correct]); d = np.array([r['err_deg'] for r in correct])
        print(f'   error of correct: position median {100 * np.median(e):.1f} cm, p90 '
              f'{100 * np.percentile(e, 90):.1f} cm; heading median {np.median(d):.1f} deg, p90 '
              f'{np.percentile(d, 90):.1f} deg')
    ms = {k: np.median([r['ms'][k] for r in rows]) for k in rows[0]['ms']}
    print('   time per query (median ms): ' + ', '.join(f'{k} {v:.0f}' for k, v in ms.items())
          + f'; total {sum(ms.values()):.0f}')
    if not a.no_negatives:
        N = [r for r in rows if 'neg_verdict' in r]
        acc = [r for r in N if r['neg_verdict'] == 'match']
        fa = [r for r in acc if not (r['neg_err_m'] <= OK_M and r['neg_err_deg'] <= OK_DEG)]
        print(f'\nB. hard negatives (5 most similar keyframes > {FAR_M} m away), {len(N)} queries')
        print(f'   accepted {len(acc)}: {len(acc) - len(fa)} land on the TRUE pose (the far keyframe sees '
              f'the same structure, so PnP is still right); FALSE accepts (wrong pose): {len(fa)}')
        for r in fa:
            print(f'     query {r["query"]}: err {r["neg_err_m"]:.2f} m / {r["neg_err_deg"]:.0f} deg, '
                  f'{r["neg_inliers"]} inliers, keyframe {r["neg_dist_m"]:.1f} m away')
        print('   verdicts: ' +
              ', '.join(f'{k} {sum(r["neg_verdict"] == k for r in N)}' for k in ('match', 'ambiguous', 'none')))
    allc = [c for r in rows for c in r['cand_err']]
    wrong_c = [c for c in allc if c[3] > 0.5 or c[4] > 15]
    gated = [c for c in wrong_c if c[2] and c[1] >= 4]
    inl = np.array([c[0] for c in gated] or [0])
    right_c = [c[0] for c in allc if c[3] <= OK_M and c[4] <= OK_DEG]
    print(f'\nMargin: {len(allc)} PnP candidates; {len(wrong_c)} with a wrong pose (> 0.5 m or 15 deg), '
          f'{len(gated)} of them plausible and spread; their inliers: median {np.median(inl):.0f}, '
          f'p99 {np.percentile(inl, 99):.0f}, max {inl.max()}; '
          f'implausible (rejected by height/tilt): {sum(not c[2] for c in wrong_c)}')
    print(f'        correct candidates: {len(right_c)}, inliers median {np.median(right_c):.0f}, '
          f'p10 {np.percentile(right_c, 10):.0f}')
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, time.strftime('offline_%Y%m%d_%H%M.json'))
    with open(path, 'w') as f:
        json.dump(rows, f)
    print(f'\nper-query results: {path}')


if __name__ == '__main__':
    main()
