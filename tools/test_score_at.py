#!/usr/bin/env python3
"""score_at() must give match()'s own score at match()'s best pose (synthetic room, no ROS)."""

import math
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'labrobot_bringup', 'scripts'))
import global_localise as gl  # noqa: E402


def room_grid(res=0.05, w=120, h=90):
    G = np.zeros((h, w), np.int8)
    G[:3, :] = G[-3:, :] = 100
    G[:, :3] = G[:, -3:] = 100
    G[30:45, 70:78] = 100                  # a pillar breaks the symmetry
    info = SimpleNamespace(resolution=res, width=w, height=h,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-1.0, y=-0.5)))
    return SimpleNamespace(info=info, data=G.ravel().tolist()), G


def ring_from(G, grid, pose, beams=720):
    res, ox, oy = grid.info.resolution, grid.info.origin.position.x, grid.info.origin.position.y
    pts = []
    for b in np.radians(np.arange(0, 360, 360 / beams)):
        for r in np.arange(0.2, 4.0, 0.01):
            a = pose[2] + b
            x, y = pose[0] + r * math.cos(a), pose[1] + r * math.sin(a)
            i, j = int((x - ox) / res), int((y - oy) / res)
            if not (0 <= i < G.shape[1] and 0 <= j < G.shape[0]) or G[j, i] == 100:
                pts.append((r * math.cos(b), r * math.sin(b)))
                break
    return np.array(pts, np.float32)


def test_score_at_reproduces_match():
    grid, G = room_grid()
    true = (1.6, 1.2, math.radians(30))
    ring = ring_from(G, grid, true)
    out = gl.match(ring, grid)
    assert math.hypot(out['pose'][0] - true[0], out['pose'][1] - true[1]) < 0.1
    assert abs(gl.score_at(ring, grid, out['pose']) - out['score']) < 0.02
    s, p = gl.best_near(ring, grid, (true[0] + 0.15, true[1] - 0.1, true[2] + math.radians(4)))
    assert math.hypot(p[0] - true[0], p[1] - true[1]) < 0.08
    assert s >= gl.score_at(ring, grid, true) - 0.02


if __name__ == '__main__':
    test_score_at_reproduces_match()
    print('ok')
