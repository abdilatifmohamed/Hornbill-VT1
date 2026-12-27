import math

import matplotlib

matplotlib.use("Agg")

import pytest

from hornbill.design import size
from hornbill.hover import Scenario, simulate
from hornbill.viz import LiveView, outline, to_world


def test_outline_is_symmetric_and_rotors_match_design():
    d = size()
    lines, rotors = outline(d)
    ys = [p[1] for ln in lines for p in ln]
    assert max(ys) == pytest.approx(-min(ys))
    assert max(ys) == pytest.approx(d.cfg.wing.span / 2e3)
    assert len(rotors) == 4
    for (c, rad), r in zip(rotors, d.rotors):
        assert c[0] == pytest.approx((d.x_cg - r.x) / 1e3)
        assert rad == pytest.approx(d.cfg.propulsion.d_lift_prop / 2e3)


def test_to_world_level_and_yawed():
    p = [(1.0, 0.0, 0.0)]                      # 1 m ahead of the CG
    e, n, u = to_world(p, (0, 0, 0), (2.0, 3.0, 5.0))[0]
    assert (e, n, u) == pytest.approx((3.0, 3.0, 5.0))
    e, n, u = to_world(p, (0, 0, 90), (0.0, 0.0, 0.0))[0]   # nose east
    assert (e, n, u) == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
    e, n, u = to_world(p, (0, 10, 0), (0.0, 0.0, 0.0))[0]   # nose up
    assert u == pytest.approx(math.sin(math.radians(10)))


def test_live_view_draws_every_frame_kind():
    r = simulate(scenario=Scenario(t_end=4.0, turbulence_rms=0.0), dt=0.004)
    view = LiveView(r, fps=5, speed=2.0)
    assert view.frames[0] == 0 and view.frames[-1] <= len(r.t) - 1
    for n in (0, len(view.frames) // 2, len(view.frames) - 1):
        view.update(n)
    assert len(view.traces[3][0].get_xdata()) == view.frames[-1] + 1
