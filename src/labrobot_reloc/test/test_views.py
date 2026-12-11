"""Multi-view agreement (no GPU)."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from labrobot_reloc.views import (ViewAccumulator, correction, se2_compose,  # noqa: E402
                                  se2_inv)

TRUE = (1.5, -0.4, math.radians(30))        # map->odom


def view_at(odom_pose, corr=TRUE):
    """The map pose a correct relocaliser reports when odom says odom_pose."""
    return se2_compose(corr, odom_pose)


def test_correction_inverts_composition():
    o = (0.3, 0.2, math.radians(70))
    c = correction(view_at(o), o)
    assert c == pytest.approx(TRUE, abs=1e-9)
    z = se2_compose(se2_inv(o), o)
    assert z == pytest.approx((0, 0, 0), abs=1e-9)


def test_two_views_from_different_headings_agree():
    acc = ViewAccumulator()
    for yaw in (0, 50):
        o = (0.0, 0.0, math.radians(yaw))
        acc.add(view_at(o), o, 100, 0)
    d = acc.decide()
    assert d['state'] == 'agreed' and d['views'] == 2
    assert d['correction'] == pytest.approx(TRUE, abs=1e-6)


def test_same_heading_twice_is_not_enough():
    acc = ViewAccumulator()
    for yaw in (0, 10):
        o = (0.0, 0.0, math.radians(yaw))
        acc.add(view_at(o), o, 100, 0)
    assert acc.decide()['state'] == 'waiting'


def test_two_consistent_places_conflict():
    acc = ViewAccumulator()
    wrong = (4.0, 2.0, math.radians(-60))
    for yaw, corr in ((0, TRUE), (60, TRUE), (120, wrong), (180, wrong)):
        o = (0.0, 0.0, math.radians(yaw))
        acc.add(view_at(o, corr), o, 100, 0)
    assert acc.decide()['state'] == 'conflict'


def test_a_lone_outlier_is_reported_not_blocking():
    acc = ViewAccumulator()
    for yaw in (0, 45, 90):
        o = (0.0, 0.0, math.radians(yaw))
        acc.add(view_at(o), o, 100, 0)
    o = (0.0, 0.0, math.radians(135))
    acc.add(view_at(o, (3.0, 3.0, 0.0)), o, 60, 0)
    d = acc.decide()
    assert d['state'] == 'agreed' and d['disagreeing'] == 1


def test_robot_moving_between_views_still_agrees():
    acc = ViewAccumulator()
    for o in ((0.0, 0.0, 0.0), (0.6, 0.1, math.radians(90))):
        acc.add(view_at(o), o, 100, 0)
    assert acc.decide()['state'] == 'agreed'


def test_appearance_vote():
    from labrobot_reloc.views import appearance_vote
    agreed = {'state': 'agreed', 'correction': TRUE, 'why': 'x'}
    near = (TRUE[0] + 0.1, TRUE[1], TRUE[2] + math.radians(3))
    far = (TRUE[0] + 0.5, TRUE[1], TRUE[2])
    assert appearance_vote(agreed, near, [])[0] == 'agree'
    assert appearance_vote(agreed, far, [])[0] == 'disagree'
    assert appearance_vote(agreed, far, [far])[0] == 'disagree'     # learned outranks closures
    assert appearance_vote({'state': 'conflict', 'why': 'x'}, near, [near])[0] == 'disagree'
    assert appearance_vote({'state': 'waiting'}, near, [near])[0] == 'agree'
    assert appearance_vote(None, near, [far])[0] == 'disagree'
    assert appearance_vote(None, near, [])[0] == 'none'
