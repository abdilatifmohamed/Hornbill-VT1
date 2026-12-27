import math

import pytest

from hornbill import aero
from hornbill.constants import RHO


def test_lift_slope_tends_to_2pi_for_long_wings():
    assert aero.lift_slope(1e4, eta=1.0) == pytest.approx(2 * math.pi, rel=1e-3)


def test_lift_slope_below_2pi_and_increasing_with_aspect_ratio():
    a6, a10 = aero.lift_slope(6), aero.lift_slope(10)
    assert a6 < a10 < 2 * math.pi


def test_hover_induced_velocity_is_momentum_theory():
    T, A = 20.0, aero.disk_area(381)
    assert aero.induced_velocity(T, 0.0, A) == pytest.approx(math.sqrt(T / (2 * RHO * A)))


def test_forward_flight_inflow_satisfies_glauert_and_falls():
    T, V, A = 20.0, 15.0, aero.disk_area(381)
    vi = aero.induced_velocity(T, V, A)
    assert vi == pytest.approx(T / (2 * RHO * A * math.hypot(V, vi)), rel=1e-9)
    assert vi < aero.induced_velocity(T, 0.0, A)


def test_hover_power_matches_ideal_power_over_efficiencies():
    T, A, fm, eta = 17.0, aero.disk_area(381), 0.65, 0.8
    ideal = T**1.5 / math.sqrt(2 * RHO * A)
    assert aero.rotor_power(T, 0.0, 0.0, A, fm, eta) == pytest.approx(ideal / (fm * eta))


def test_rpm_inverts_thrust_law():
    rpm = aero.rotor_rpm(17.0, 381, 0.10)
    n = rpm / 60
    assert 0.10 * RHO * n**2 * 0.381**4 == pytest.approx(17.0)


def test_cd0_reproduces_ld():
    k, cl, ld = 0.05, 0.46, 9.0
    cd0 = aero.cd0_from_ld(cl, ld, k)
    assert cl / (cd0 + k * cl**2) == pytest.approx(ld)
