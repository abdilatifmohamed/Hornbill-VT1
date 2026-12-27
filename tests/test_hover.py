import math

import pytest

from hornbill.design import size
from hornbill.hover import HoverVehicle, Scenario, mix_with_priority, rotation, simulate, solve


@pytest.fixture(scope="module")
def veh():
    return HoverVehicle.from_design(size())


def test_solve_matches_known_system():
    x = solve([[2, 1], [1, 3]], [3, 5])
    assert x == pytest.approx([0.8, 1.4])


def test_rotation_is_orthonormal():
    R = rotation(0.3, -0.2, 1.1)
    for i in range(3):
        for j in range(3):
            dot = sum(R[i][k] * R[j][k] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)


def test_mixer_reproduces_commanded_forces(veh):
    mix = veh.mixer()
    want = [70.0, 0.5, -0.8, 0.3]
    thrusts = solve(mix, want)
    got = [sum(mix[r][i] * thrusts[i] for i in range(4)) for r in range(4)]
    assert got == pytest.approx(want)


def test_hover_needs_equal_thrust(veh):
    t = solve(veh.mixer(), [veh.mass * 9.81, 0, 0, 0])
    assert t == pytest.approx([t[0]] * 4)


def test_canted_thrusts_cancel_sideways_at_hover(veh):
    side = [sum(veh.thrust_vector(i)[k] for i in range(4)) for k in (0, 1)]
    assert side == pytest.approx([0.0, 0.0], abs=1e-12)


def test_cant_increases_yaw_authority(veh):
    import dataclasses
    flat = dataclasses.replace(veh, cant=0.0)
    assert veh.yaw_authority() > 2 * flat.yaw_authority()


def test_priority_mixer_keeps_limits(veh):
    cmd = mix_with_priority(veh.mixer(), veh.mass * 9.81, 0.0, 0.0, 50.0,
                            veh.t_min, veh.t_max)
    assert all(veh.t_min - 1e-9 <= c <= veh.t_max + 1e-9 for c in cmd)
    assert sum(cmd) * math.cos(veh.cant) == pytest.approx(veh.mass * 9.81, rel=1e-6)


def test_still_air_hover_is_steady():
    r = simulate(scenario=Scenario(t_end=12.0, gust=(100.0, 101.0, 0.0), t_move=100.0,
                                   t_land=100.0, turbulence_rms=0.0))
    x, y, h = r.pos[-1]
    assert h == pytest.approx(5.0, abs=0.05)
    assert abs(x) < 1e-6 and abs(y) < 1e-6
    assert all(abs(a) < 1e-6 for a in r.att[-1])


def test_default_scenario_passes():
    r = simulate()
    assert r.passed, r.checks()
    assert r.pos[-1][2] == pytest.approx(0.0, abs=1e-6)       # landed
    assert r.pos[-1][0] == pytest.approx(5.0, abs=0.1)        # after the 5 m move


def test_weathervaning_reduces_heading_error_in_strong_crosswind():
    from hornbill.hover import Gains
    sc = Scenario(gust=(9.0, 15.0, 11.0))
    on = simulate(scenario=sc).metrics
    off = simulate(scenario=sc, gains=Gains(weathervane=False)).metrics
    assert on["gust_yaw_deg"] < 0.5 * off["gust_yaw_deg"]
    assert on["gust_drift_m"] < off["gust_drift_m"]


def test_headwind_needs_less_thrust_than_crosswind():
    head = simulate(scenario=Scenario(gust=(9.0, 15.0, 11.0), gust_dir_deg=0.0)).metrics
    side = simulate(scenario=Scenario(gust=(9.0, 15.0, 11.0), gust_dir_deg=90.0)).metrics
    assert head["peak_thrust_frac"] < side["peak_thrust_frac"]


def test_reference_path_is_smooth_and_reaches_waypoints():
    sc = Scenario()
    (x, y, h), v, a = sc.reference(sc.t_takeoff + sc.climb_time + 0.1)
    assert h == pytest.approx(sc.h_hover) and v == (0.0, 0.0, 0.0)
    mid = sc.reference(sc.t_takeoff + sc.climb_time / 2)
    assert mid[1][2] == pytest.approx(1.875 * sc.h_hover / sc.climb_time)   # peak speed
