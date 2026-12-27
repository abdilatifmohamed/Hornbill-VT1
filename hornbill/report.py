"""Text reports and plots."""
import csv
from pathlib import Path

from .constants import G
from .design import Design, PerformanceEstimate, design_checks


def _status(ok: bool) -> str:
    return "ok" if ok else "FAIL"


# ------------------------------------------------------------------ design
def design_report(d: Design, pe: PerformanceEstimate) -> str:
    c = d.cfg
    lines = ["HORNBILL VT-1  -  DESIGN", "=" * 64]
    rows = [
        ("Wing area / aspect ratio", f"{d.area:.3f} m^2 / {d.aspect_ratio:.2f}"),
        ("MAC", f"{d.mac:.0f} mm, leading edge at x = {d.x_mac_le:.0f} mm"),
        ("Wing loading", f"{pe.wing_loading:.1f} kg/m^2"),
        ("Cruise C_L / wing angle of attack",
         f"{pe.cl_cruise:.2f} / {pe.alpha_cruise_deg:.1f} deg at {c.performance.v_cruise:.0f} m/s"),
        ("Stall speed", f"{pe.v_stall:.1f} m/s (C_Lmax {c.wing.cl_max})"),
        ("Reynolds number (MAC)", f"{pe.reynolds:.2e}"),
        ("Tail volume V_H / V_V", f"{d.v_h:.2f} / {d.v_v:.3f}"),
        ("Neutral point", f"x = {d.x_np:.0f} mm ({d.h_n:.2f} MAC)"),
        ("Centre of gravity", f"x = {d.x_cg:.0f} mm, static margin {d.static_margin:.1%}"),
        ("Lift motors", f"x = {d.x_motor_front:.0f} / {d.x_motor_rear:.0f} mm, "
                        f"cant {c.propulsion.motor_cant_deg:.0f} deg"),
        ("Battery", f"6S5P Li-ion, {c.battery.energy_wh:.0f} Wh, {c.battery.mass:.2f} kg, "
                    f"centre x = {d.x_battery:.0f} mm"),
        ("Inertia Ixx / Iyy / Izz", "{:.2f} / {:.2f} / {:.2f} kg m^2".format(*d.inertia())),
        ("Hover power", f"{pe.p_hover:.0f} W ({pe.i_hover:.0f} A)"),
        ("Rotor thrust needed / max", f"{pe.rotor_thrust_needed / G:.2f} / "
                                      f"{pe.rotor_thrust_max / G:.2f} kg"),
        ("Cruise power / pusher thrust", f"{pe.p_cruise:.0f} W / {pe.thrust_cruise:.1f} N"),
        ("Endurance (estimate)", f"{pe.endurance_min:.0f} min"),
        ("Camera GSD / swath", f"{pe.gsd_cm:.1f} cm/px / {pe.swath_m:.0f} m "
                               f"at {c.mission.altitude_m:.0f} m"),
    ]
    lines += [f"  {k:36s} {v}" for k, v in rows]
    lines += ["", "  Checks"]
    for ch in design_checks(d, pe):
        lines.append(f"  {ch.name:36s} {ch.value:9.3f} {ch.unit:6s} "
                     f"[{ch.low:g} .. {ch.high:g}]  {_status(ch.ok)}")
    return "\n".join(lines)


def mass_report(d: Design) -> str:
    lines = ["", "  Mass budget"]
    total = 0.0
    for item in d.all_masses:
        lines.append(f"  {item.name:36s} {item.mass:5.2f} kg   x = {item.x:6.0f} mm")
        total += item.mass
    lines.append(f"  {'total':36s} {total:5.2f} kg")
    return "\n".join(lines)


# ------------------------------------------------------------------ mission
def mission_report(r) -> str:
    p = r.plan
    lines = ["", "HORNBILL VT-1  -  MISSION", "=" * 64,
             f"  Survey: swath {p.swath_m:.0f} m, {p.n_lines} lines, {p.distance_m / 1e3:.1f} km",
             f"  {'phase':18s} {'time [s]':>9s} {'energy [Wh]':>12s}"]
    lines += [f"  {k:18s} {t:9.0f} {e:12.1f}" for k, t, e in r.phase_table()]
    lim = r.limits
    lines += [
        f"  Mission {r.duration_s / 60:.1f} min, {r.energy_wh:.0f} Wh, battery left "
        f"{r.soc_end:.0%} (reserve {lim['reserve']:.0%})",
        f"  Peak lift-rotor thrust {r.max_rotor_thrust / G:.2f} kg of "
        f"{lim['rotor_thrust_max'] / G:.2f} kg",
        f"  Highest wing C_L with rotors stopped {r.max_cl_wing_borne:.2f} "
        f"(C_Lmax {lim['cl_max']}), rotors stop above {lim['v_lift_off']:.1f} m/s",
        f"  MISSION CHECK: {'PASS' if r.passed else 'FAIL'}"]
    return "\n".join(lines)


def write_trajectory(r, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = r.rows()
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def plot_mission(r, path: Path) -> None:
    plt = _pyplot()
    s = r.samples
    tm = [x.t / 60 for x in s]
    fig, ax = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    ax[0, 0].plot(tm, [x.h for x in s])
    ax[0, 0].set_ylabel("altitude [m]")
    ax[0, 1].plot(tm, [x.u for x in s])
    ax[0, 1].axhline(r.limits["v_stall"], ls="--", c="grey", lw=0.8, label="stall")
    ax[0, 1].set_ylabel("airspeed [m/s]")
    ax[0, 1].legend(loc="lower right")
    ax[1, 0].plot(tm, [x.P for x in s])
    ax[1, 0].set_ylabel("electrical power [W]")
    ax[1, 1].plot(tm, [100 * x.soc for x in s])
    ax[1, 1].axhline(100 * r.limits["reserve"], ls="--", c="r", lw=0.8, label="reserve")
    ax[1, 1].set_ylabel("battery [%]")
    ax[1, 1].legend(loc="lower left")
    for a in ax[1]:
        a.set_xlabel("time [min]")
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.suptitle("Hornbill VT-1 survey mission (simulation)")
    _save(fig, path)


# ------------------------------------------------------------------ hover
def hover_report(r) -> str:
    m = r.metrics
    lines = ["", "HORNBILL VT-1  -  HOVER (6-DOF)", "=" * 64,
             f"  Hover thrust {m['hover_thrust_frac']:.0%} of rotor maximum",
             f"  Yaw authority {m['yaw_authority_nm']:.2f} N m, tail moment in the gust "
             f"{m['tail_yaw_moment_nm']:.2f} N m"]
    for name, v, lo, hi in r.checks():
        lines.append(f"  {name:36s} {v:8.3f}  [{lo:g} .. {hi:g}]  {_status(lo <= v <= hi)}")
    lines.append(f"  HOVER CHECK: {'PASS' if r.passed else 'FAIL'}")
    return "\n".join(lines)


def envelope_report(env: dict) -> str:
    return (f"  Strongest gust passing all hover checks: {env['crosswind']:.0f} m/s crosswind, "
            f"{env['headwind']:.0f} m/s headwind")


def plot_hover(r, path: Path) -> None:
    plt = _pyplot()
    t = r.t
    fig, ax = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    for k, lab in enumerate(("x", "y", "h")):
        ax[0, 0].plot(t, [p[k] for p in r.pos], label=lab)
    ax[0, 0].set_ylabel("position [m]")
    ax[0, 0].legend(loc="upper left")
    for k, lab in enumerate(("roll", "pitch", "yaw")):
        ax[0, 1].plot(t, [a[k] for a in r.att], label=lab)
    ax[0, 1].set_ylabel("attitude [deg]")
    ax[0, 1].legend(loc="upper right")
    for k, name in enumerate(r.vehicle.rotor_names):
        ax[1, 0].plot(t, [th[k] for th in r.thrust], label=name)
    ax[1, 0].axhline(r.vehicle.t_max, ls="--", c="r", lw=0.8, label="max")
    ax[1, 0].set_ylabel("rotor thrust [N]")
    ax[1, 0].legend(loc="upper right", ncol=3, fontsize=8)
    ax[1, 1].plot(t, [w[1] for w in r.wind], c="grey")
    ax[1, 1].set_ylabel("side gust [m/s]")
    for a in ax[1]:
        a.set_xlabel("time [s]")
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.suptitle("Hornbill VT-1 hover: take-off, 8 m/s crosswind gust (weathervaning), 5 m move, landing")
    _save(fig, path)


# ------------------------------------------------------------------ helpers
def _pyplot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def _save(fig, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    fig.clf()


# ------------------------------------------------------------------ validation
def validation_report(rows, comparison) -> str:
    lines = ["", "HORNBILL VT-1  -  VALIDATION AGAINST PUBLISHED DATA", "=" * 64,
             f"  {'check':28s} {'case':22s} {'model':>9s} {'measured':>9s} {'error':>7s}"]
    for r in rows:
        lines.append(f"  {r.check:28s} {r.case:22s} {r.model:9.4g} {r.reference:9.4g} "
                     f"{r.error:+7.1%}  {_status(r.ok)} (tol {r.tolerance:.0%})")
    lines += ["", "  Comparison with electric VTOL mapping drones (manufacturer data)",
              f"  {'aircraft':30s} {'span':>6s} {'MTOW':>6s} {'cruise':>7s} {'endur.':>7s}"]
    for name, span, mtow, v, t, _, _ in comparison:
        m = f"{mtow:6.2f}" if mtow else "     -"
        lines.append(f"  {name:30s} {span:5.2f}m {m}kg {v:5.1f}m/s {t:5.0f}min")
    lines.append(f"  VALIDATION: {'PASS' if all(r.ok for r in rows) else 'FAIL'}")
    return "\n".join(lines)
