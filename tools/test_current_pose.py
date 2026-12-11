#!/usr/bin/env python3
"""auto_localise must hand RTAB-Map the pose NOW, not the pose when the ring was taken."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'labrobot_bringup', 'scripts'))
from auto_localise import current_pose  # noqa: E402


def test_turned_in_place_after_the_ring():
    then = (1.0, 2.0, math.radians(30))
    odom_then = (0.3, -0.2, math.radians(-100))
    odom_now = (0.3, -0.2, math.radians(-10))           # 90 deg more turn, same spot
    x, y, th = current_pose(then, odom_then, odom_now)
    assert (x, y) == pytest.approx((1.0, 2.0), abs=1e-9)
    assert math.degrees(th) == pytest.approx(120.0)


def test_drove_after_the_ring():
    then = (1.0, 2.0, math.radians(90))                 # facing +y in the map
    odom_then = (0.0, 0.0, 0.0)                         # facing +x in odom
    odom_now = (0.5, 0.0, 0.0)                          # 0.5 m forward
    x, y, th = current_pose(then, odom_then, odom_now)
    assert (x, y) == pytest.approx((1.0, 2.5), abs=1e-9)
    assert math.degrees(th) == pytest.approx(90.0)


def test_no_motion_is_identity():
    p = (-0.7, 1.59, math.radians(-58))
    o = (0.12, 0.03, math.radians(140))
    assert current_pose(p, o, o) == pytest.approx(p, abs=1e-9)
