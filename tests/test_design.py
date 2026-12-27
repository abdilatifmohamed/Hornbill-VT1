import dataclasses
import math

import pytest

from hornbill.config import CONFIG, Config, Wing
from hornbill.design import design_checks, performance, size


@pytest.fixture(scope="module")
def d():
    return size()


def test_rectangular_wing_mac_equals_chord():
    cfg = dataclasses.replace(CONFIG, wing=Wing(root_chord=300.0, tip_chord=300.0))
    assert size(cfg).mac == pytest.approx(300.0)


def test_planform(d):
    assert d.area == pytest.approx(0.616)
    assert d.aspect_ratio == pytest.approx(2.2**2 / 0.616)


def test_mass_budget_sums_to_mtow_and_balances_on_cg(d):
    items = d.all_masses
    total = sum(i.mass for i in items)
    assert total == pytest.approx(CONFIG.performance.mtow)
    assert sum(i.mass * i.x for i in items) / total == pytest.approx(d.x_cg)


def test_cg_has_target_static_margin(d):
    assert d.static_margin == pytest.approx(CONFIG.performance.static_margin)
    assert d.x_cg < d.x_np


def test_rotor_centroid_on_cg_and_rear_rotor_clears_wing(d):
    xs = [r.x for r in d.rotors]
    assert sum(xs) / 4 == pytest.approx(d.x_cg)
    y = CONFIG.booms.y
    te = d.wing_le(y) + d.wing_chord(y)
    assert d.x_motor_rear - CONFIG.propulsion.d_lift_prop / 2 >= te


def test_rotor_spin_directions_cancel(d):
    assert sum(1 if r.ccw else -1 for r in d.rotors) == 0
    # diagonal pairs spin the same way (X-quad)
    by_name = {r.name: r.ccw for r in d.rotors}
    assert by_name["FrontR"] == by_name["RearL"] != by_name["FrontL"] == by_name["RearR"]


def test_canted_axes_are_unit_and_tilted_by_cant(d):
    cant = math.radians(CONFIG.propulsion.motor_cant_deg)
    for r in d.rotors:
        ax = d.rotor_axis(r)
        assert math.hypot(*ax) == pytest.approx(1.0)
        assert ax[2] == pytest.approx(math.cos(cant))


def test_inertia_positive_and_plausible(d):
    ixx, iyy, izz = d.inertia()
    assert 0 < ixx < izz and 0 < iyy < izz
    assert izz <= ixx + iyy + 1e-9            # perpendicular-axis bound (flat body)


def test_performance_values(d):
    pe = performance(d)
    w = CONFIG.performance.mtow * 9.81
    assert pe.cl_cruise == pytest.approx(w / (0.5 * 1.225 * 20**2 * d.area))
    assert pe.v_stall < CONFIG.performance.v_cruise
    assert pe.rotor_thrust_max > 1.5 * pe.rotor_thrust_needed


def test_all_design_checks_pass(d):
    failed = [c.name for c in design_checks(d, performance(d)) if not c.ok]
    assert failed == []


def test_heavier_aircraft_moves_nothing_but_battery_margin():
    heavy = dataclasses.replace(CONFIG, performance=dataclasses.replace(
        CONFIG.performance, mtow=7.2))
    assert size(heavy).margin_mass == pytest.approx(size().margin_mass + 0.2)
    assert isinstance(heavy, Config)
