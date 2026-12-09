import importlib
import importlib.util
import math

import pytest


def api():
    assert importlib.util.find_spec('go2_tests.v2_geometry') is not None, 'V2 full-footprint evaluator missing'
    return importlib.import_module('go2_tests.v2_geometry')


def test_box_front_overlap_missed_by_small_radius():
    g = api()
    robot = g.Pose2D(0., 0.)
    # Former radius .23 says +.17, while the full .50 m half-length overlaps.
    assert g.clearance(robot, g.Box2D(.50, .30), g.Pose2D(.50, 0.), g.Box2D(.10, .30)) < 0.


def test_box_separation_and_rotated_corner_distance():
    g = api()
    box = g.Box2D(.5, .3)
    assert g.clearance(g.Pose2D(0., 0.), box, g.Pose2D(1.2, 0.), g.Box2D(.2, .4)) == pytest.approx(.5)
    assert g.clearance(g.Pose2D(0., 0., math.pi/2), box,
                       g.Pose2D(1.2, 0.), g.Box2D(.2, .4)) == pytest.approx(.7)
    assert g.clearance(g.Pose2D(0., 0.), box,
                       g.Pose2D(1., 1.), g.Box2D(.1, .1)) == pytest.approx(math.hypot(.4, .6))


def test_circle_rectangle_surface_distance_and_tangency():
    g = api()
    box = g.Box2D(.5, .3)
    assert g.clearance(g.Pose2D(0., 0.), box, g.Pose2D(.84, 0.), g.Circle2D(.24)) == pytest.approx(.10)
    assert g.clearance(g.Pose2D(0., 0.), box, g.Pose2D(.74, 0.), g.Circle2D(.24)) == pytest.approx(0., abs=1e-12)
    assert g.clearance(g.Pose2D(0., 0.), box, g.Pose2D(0., 0.), g.Circle2D(.24)) < 0.


def test_oriented_box_containment_and_crossed_overlap():
    g = api()
    assert g.clearance(g.Pose2D(0., 0.), g.Box2D(.5, .3),
                       g.Pose2D(0., 0., .7), g.Box2D(.1, .1)) < 0.
    assert g.clearance(g.Pose2D(0., 0.), g.Box2D(.6, .1),
                       g.Pose2D(0., 0., math.pi/2), g.Box2D(.6, .1)) < 0.


def test_clearance_is_symmetric_for_rotated_boxes():
    g = api()
    p, q = g.Pose2D(.3, -.2, .7), g.Pose2D(1.6, .9, -.4)
    a, b = g.Box2D(.5, .3), g.Box2D(.3, .2)
    assert g.clearance(p, a, q, b) == pytest.approx(g.clearance(q, b, p, a), abs=1e-12)


def test_interval_bound_covers_midstep_close_pass():
    g = api()
    box, circle = g.Box2D(.5, .3), g.Circle2D(.24)
    a = b = g.Pose2D(0., 0.)
    c, d = g.Pose2D(.85, -.2), g.Pose2D(.85, .2)
    endpoints = [g.clearance(a, box, c, circle), g.clearance(b, box, d, circle)]
    lower = g.swept_clearance_lower_bound(*endpoints, a, b, c, d, box, circle)
    middle = g.clearance(a, box, g.Pose2D(.85, 0.), circle)
    assert lower <= middle
    assert lower < min(endpoints)


def test_nonfinite_or_invalid_geometry_cannot_look_safe():
    g = api()
    with pytest.raises(ValueError):
        g.clearance(g.Pose2D(float('nan'), 0.), g.Box2D(.5, .3), g.Pose2D(1., 0.), g.Circle2D(.24))
    with pytest.raises(ValueError):
        g.Box2D(-.5, .3)
