import pytest

from hornbill.trajectory import Waypoint, Waypoints, min_jerk


def test_min_jerk_end_conditions():
    assert min_jerk(0.0, 5.0, 4.0, 0.0) == (0.0, 0.0, 0.0)
    assert min_jerk(0.0, 5.0, 4.0, 4.0) == (5.0, 0.0, 0.0)


def test_min_jerk_midpoint_symmetry_and_peak_speed():
    p, v, a = min_jerk(0.0, 5.0, 4.0, 2.0)
    assert p == pytest.approx(2.5)
    assert v == pytest.approx(1.875 * 5.0 / 4.0)
    assert a == pytest.approx(0.0, abs=1e-12)


def test_velocity_is_derivative_of_position():
    eps = 1e-6
    p1, _, _ = min_jerk(1.0, 3.0, 2.0, 0.7 - eps)
    p2, _, _ = min_jerk(1.0, 3.0, 2.0, 0.7 + eps)
    _, v, _ = min_jerk(1.0, 3.0, 2.0, 0.7)
    assert (p2 - p1) / (2 * eps) == pytest.approx(v, rel=1e-6)


def test_waypoints_chain():
    path = Waypoints((0, 0, 0), [Waypoint(1, 0, 0, 5, 5), Waypoint(10, 5, 0, 5, 5)])
    assert path(0.5)[0] == (0, 0, 0)
    assert path(8.0)[0] == (0, 0, 5)
    assert path(20.0)[0] == (5, 0, 5)
