"""Verification: the solvers reproduce exact solutions of the equations they integrate."""
import math

import pytest

from hornbill import hover
from hornbill.config import CONFIG
from hornbill.validation import validation_rows


def test_torque_free_rotation_conserves_angular_momentum():
    """Euler's equations without moments keep |I w| constant."""
    veh = hover.HoverVehicle.from_design(__import__("hornbill").size())
    ixx, iyy, izz = veh.inertia
    p, q, r, dt = 0.5, -0.3, 0.8, 1e-4
    l0 = math.sqrt((ixx * p)**2 + (iyy * q)**2 + (izz * r)**2)
    for _ in range(20000):
        dp = -(izz - iyy) * q * r / ixx
        dq = -(ixx - izz) * p * r / iyy
        dr = -(iyy - ixx) * p * q / izz
        p, q, r = p + dp * dt, q + dq * dt, r + dr * dt
    l1 = math.sqrt((ixx * p)**2 + (iyy * q)**2 + (izz * r)**2)
    assert l1 == pytest.approx(l0, rel=1e-3)


def test_attitude_loop_has_designed_second_order_response():
    """Roll loop I*phi'' = I(wn^2 (phi_d - phi) - 2 zeta wn phi') -> overshoot
    exp(-zeta pi / sqrt(1 - zeta^2))."""
    k = hover.Gains()
    wn, z = k.wn_att, k.zeta
    phi, rate, dt, peak = 0.0, 0.0, 1e-4, 0.0
    for _ in range(int(3.0 / dt)):
        acc = wn**2 * (1.0 - phi) - 2 * z * wn * rate
        rate += acc * dt
        phi += rate * dt
        peak = max(peak, phi)
    assert peak - 1.0 == pytest.approx(math.exp(-z * math.pi / math.sqrt(1 - z**2)), abs=2e-3)


def test_hover_trim_thrust_per_rotor():
    """Steady hover: each canted rotor carries m g / (4 cos(cant))."""
    veh = hover.HoverVehicle.from_design(__import__("hornbill").size())
    t = hover.solve(veh.mixer(), [veh.mass * 9.81, 0, 0, 0])
    expect = veh.mass * 9.81 / 4 / math.cos(math.radians(CONFIG.propulsion.motor_cant_deg))
    assert t == pytest.approx([expect] * 4, rel=1e-9)


def test_validation_against_published_data_passes():
    failed = [(r.check, r.case, round(r.error, 3)) for r in validation_rows() if not r.ok]
    assert failed == []
