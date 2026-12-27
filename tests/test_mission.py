import pytest

from hornbill.config import CONFIG
from hornbill.mission import PHASES, SurveyPlan, simulate


@pytest.fixture(scope="module")
def result():
    return simulate(dt=0.05)


def test_survey_plan():
    p = SurveyPlan.from_config(CONFIG)
    assert p.swath_m == pytest.approx(141.0)
    assert p.line_spacing_m == pytest.approx(141.0 * 0.3)
    assert p.n_lines * p.line_spacing_m >= CONFIG.mission.survey_width_m


def test_all_phases_flown_in_order(result):
    seen = [k for k, _, _ in result.phase_table()]
    assert seen == list(PHASES)


def test_mission_passes_with_reserve(result):
    assert result.passed
    assert result.soc_end > CONFIG.mission.reserve


def test_lands_on_the_ground(result):
    assert result.samples[-1].h < 0.5
    assert result.samples[-1].phase == "landing"


def test_energy_never_decreases(result):
    e = [s.E for s in result.samples]
    assert all(b >= a for a, b in zip(e, e[1:]))


def test_survey_is_level_at_cruise_cl(result):
    s = [x for x in result.samples if x.phase == "survey"][100:]
    w = CONFIG.performance.mtow * 9.81
    from hornbill.design import size
    cl_cruise = w / (0.5 * 1.225 * CONFIG.performance.v_cruise**2 * size().area)
    assert all(abs(x.h - CONFIG.mission.altitude_m) < 1.0 for x in s)
    assert all(x.cl == pytest.approx(cl_cruise, rel=0.02) for x in s)
    assert all(x.T_lift == 0.0 for x in s)          # lift rotors stopped in cruise


def test_cruise_power_close_to_estimate(result):
    s = [x for x in result.samples if x.phase == "survey"][100:]
    p = sum(x.P for x in s) / len(s)
    assert p == pytest.approx(264, rel=0.05)
