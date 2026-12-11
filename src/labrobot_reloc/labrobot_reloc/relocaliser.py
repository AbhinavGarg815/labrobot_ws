"""One camera image -> candidate robot poses in the map, each with its evidence and gate results."""

import time

import numpy as np

from .pose import base_pose_2d, coverage, estimate_pose, inv, plausible, same_pose

TOP_K = 5
MIN_INLIERS = 50          # wrong candidates reached 31 offline (2026-12-10); correct median 119
MIN_COVERAGE = 4            # of 16 image cells
AMBIGUOUS_RATIO = 0.5       # a disagreeing candidate with half the inliers makes the view ambiguous


def evaluate(cands, min_inliers=MIN_INLIERS, min_coverage=MIN_COVERAGE):
    """Single-view verdict from candidate dicts: 'match', 'ambiguous' or 'none', plus the pose."""
    for c in cands:
        c['good'] = (c.get('pose') is not None and c['plausible'] and
                     c['inliers'] >= min_inliers and c['coverage'] >= min_coverage)
    good = sorted((c for c in cands if c['good']), key=lambda c: -c['inliers'])
    if not good:
        return {'verdict': 'none', 'pose': None, 'inliers': 0, 'support': 0,
                'why': 'no candidate passed the gates'}
    best = good[0]
    agree = [c for c in good if same_pose(c['pose'], best['pose'])]
    rival = [c for c in good if not same_pose(c['pose'], best['pose'])]
    if rival and rival[0]['inliers'] >= AMBIGUOUS_RATIO * best['inliers']:
        return {'verdict': 'ambiguous', 'pose': best['pose'], 'inliers': best['inliers'],
                'support': len(agree), 'rival': rival[0]['pose'],
                'why': f'{rival[0]["inliers"]} inliers at a different place vs {best["inliers"]}'}
    return {'verdict': 'match', 'pose': best['pose'], 'inliers': best['inliers'],
            'support': len(agree), 'keyframe': best['id'], 'why': 'ok'}


class Relocaliser:
    """Holds the three engines; load only while relocalising and close() to free the GPU memory."""

    def __init__(self, db, top_k=TOP_K):
        from .models import Features, Matcher, Retrieval
        self.db = db
        self.top_k = top_k
        self.retrieval = Retrieval()
        self.features = Features()
        self.matcher = Matcher()
        self.T_cam_base = inv(db.T_base_cam)

    def close(self):
        for m in (self.retrieval, self.features, self.matcher):
            m.close()

    def candidates(self, rgb, exclude=None, indices=None):
        """Candidate poses for one RGB image; `indices` forces which keyframes are tried."""
        t = {'t0': time.perf_counter()}
        if indices is None:
            q = self.retrieval.embed([rgb])[0]
            idx, sims = self.db.top_k(q, self.top_k, exclude)
        else:
            idx, sims = np.asarray(indices), np.full(len(indices), np.nan)
        t['retrieval'] = time.perf_counter()
        kq, dq = self.features.extract(rgb)
        t['features'] = time.perf_counter()
        entries = [self.db.map_points(i) for i in idx]
        m0, _ = self.matcher.match(kq, dq, np.stack([e[0] for e in entries]),
                                   np.stack([e[1] for e in entries]))
        t['match'] = time.perf_counter()
        out = []
        for j, i in enumerate(idx):
            sel = m0[j] >= 0
            pts2d, pts3d = kq[sel], entries[j][2][m0[j][sel]]
            fin = np.isfinite(pts3d[:, 0])
            pts2d, pts3d = pts2d[fin], pts3d[fin]
            c = {'index': int(i), 'id': int(self.db.ids[i]), 'sim': float(sims[j]),
                 'matches': int(sel.sum()), 'with_depth': int(fin.sum()), 'inliers': 0,
                 'coverage': 0, 'pose': None, 'plausible': False, 'why': 'PnP failed'}
            r = estimate_pose(pts2d, pts3d, self.db.K)
            if r is not None:
                T_cam_map, inl = r
                pose, h, tilt = base_pose_2d(inv(T_cam_map) @ self.T_cam_base)
                ok, why = plausible(h, tilt)
                c.update(pose=pose, height=h, tilt=tilt, inliers=int(inl.sum()),
                         coverage=coverage(pts2d[inl]), plausible=ok, why=why)
            out.append(c)
        t['pnp'] = time.perf_counter()
        ms = {k: 1000 * (t[k] - t[p]) for p, k in
              (('t0', 'retrieval'), ('retrieval', 'features'), ('features', 'match'), ('match', 'pnp'))}
        return out, ms

    def query(self, rgb, exclude=None):
        cands, ms = self.candidates(rgb, exclude)
        v = evaluate(cands)
        v['candidates'], v['ms'] = cands, ms
        return v
