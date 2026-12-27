"""Command line:  python -m hornbill [design|mission|hover|validate|live|animate|all]

design   sizing, stability, mass budget and checks
mission  full survey mission; writes images/mission.png and build/trajectory.csv
hover    6-DOF hover with gust; writes images/hover.png
validate models against published measurements, comparison with real aircraft
live     plays the hover flight in a window (3D aircraft + live plots)
animate  writes the same view to images/hover_live.gif
all      everything (default); exit code 1 if any check fails
"""
import argparse
import sys

from . import hover, mission, paths, report, validation
from .design import design_checks, performance, size


def run_design() -> bool:
    d = size()
    pe = performance(d)
    print(report.design_report(d, pe))
    print(report.mass_report(d))
    return all(c.ok for c in design_checks(d, pe))


def run_mission() -> bool:
    r = mission.simulate()
    print(report.mission_report(r))
    report.write_trajectory(r, paths.TRAJECTORY_CSV)
    report.plot_mission(r, paths.IMAGES / "mission.png")
    return r.passed


def run_hover() -> bool:
    r = hover.simulate()
    print(report.hover_report(r))
    print(report.envelope_report(hover.wind_envelope()))
    report.plot_hover(r, paths.IMAGES / "hover.png")
    return r.passed


def run_validation() -> bool:
    rows = validation.validation_rows()
    print(report.validation_report(rows, validation.class_comparison()))
    return all(r.ok for r in rows)


def run_live() -> bool:
    from . import viz
    viz.live()
    return True


def run_animate() -> bool:
    from . import viz
    path = paths.IMAGES / "hover_live.gif"
    viz.save_animation(path)
    print("wrote", path)
    return True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="hornbill", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("task", nargs="?", default="all",
                    choices=("design", "mission", "hover", "validate", "live", "animate", "all"))
    task = ap.parse_args(argv).task
    jobs = {"design": [run_design], "mission": [run_mission], "hover": [run_hover],
            "validate": [run_validation], "live": [run_live], "animate": [run_animate],
            "all": [run_design, run_mission, run_hover, run_validation]}[task]
    ok = all([job() for job in jobs])
    print("\nOVERALL:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
