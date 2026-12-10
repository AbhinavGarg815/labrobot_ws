"""Single-view verdict rules (no GPU)."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from labrobot_reloc.relocaliser import evaluate  # noqa: E402


def cand(pose, inliers, coverage=8, plausible=True, id_=1):
    return {'pose': pose, 'inliers': inliers, 'coverage': coverage, 'plausible': plausible,
            'id': id_, 'sim': 0.5}


def test_agreeing_candidates_match():
    v = evaluate([cand((1, 2, 0.1), 120), cand((1.05, 2.02, 0.12), 80), cand((1, 2, 0.1), 10)])
    assert v['verdict'] == 'match' and v['support'] == 2 and v['inliers'] == 120


def test_strong_rival_elsewhere_is_ambiguous():
    v = evaluate([cand((1, 2, 0.1), 120), cand((4, -1, 2.0), 70)])
    assert v['verdict'] == 'ambiguous'


def test_weak_rival_does_not_block():
    v = evaluate([cand((1, 2, 0.1), 120), cand((4, -1, 2.0), 35)])
    assert v['verdict'] == 'match'


def test_gates():
    assert evaluate([cand((1, 2, 0), 29)])['verdict'] == 'none'                  # too few inliers
    assert evaluate([cand((1, 2, 0), 200, coverage=2)])['verdict'] == 'none'     # clumped
    assert evaluate([cand((1, 2, 0), 200, plausible=False)])['verdict'] == 'none'
    assert evaluate([{'pose': None, 'inliers': 0, 'coverage': 0, 'plausible': False}])['verdict'] == 'none'


def test_same_place_opposite_heading_is_a_rival():
    v = evaluate([cand((1, 2, 0.0), 100), cand((1, 2, math.pi), 90)])
    assert v['verdict'] == 'ambiguous'
