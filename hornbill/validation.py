"""Validation against published measurements and comparison with real aircraft.

Each check compares a model in this package with independent published data and
reports the error. Sources are given with every data set.

V1  Rotor power (momentum theory x figure of merit x motor efficiency) against a
    measured static test of a 15.5 in propeller on a 6S motor (KDE Direct).
V2  Propeller figure of merit and thrust coefficient against wind-tunnel static data
    for 14-15 in propellers (UIUC Propeller Database, Brandt and Selig).
V3  Rotor torque coefficient derived from C_T and FM against the measured torque.
C1  Size, mass, wing loading, speed and endurance against electric VTOL mapping drones
    of the same class (manufacturer data; comparison, not pass/fail).
"""
import math
from dataclasses import dataclass

from . import aero
from .config import CONFIG, Config
from .design import performance, size

# ------------------------------------------------------------------ reference data
# KDE Direct KDE4215XF-465 test sheet, 25.2 V (6S), 15.5" x 5.3 dual-blade propeller.
# Columns: thrust measured [g], electrical power [W], rpm, torque [N m], thrust
# estimated at sea level [g]. Test at 3500 ft; the sheet's sea-level column gives the
# test air density as 1.225 / (sea-level / measured thrust).
# https://cdn.shopify.com/s/files/1/0496/8205/files/KDE4215-465kV.pdf
KDE_D_MM = 15.5 * 25.4
KDE_6S_15IN = [
    (1098, 142, 4340, 0.20, 1205),
    (1644, 239, 5280, 0.31, 1803),
    (2378, 399, 6300, 0.44, 2608),
    (3124, 597, 7210, 0.59, 3426),
]

# UIUC Propeller Database, static tests (C_T, C_P at about 5500 rpm, propeller convention).
# Brandt, J. B. and Selig, M. S., "Propeller Performance Data at Low Reynolds Numbers",
# AIAA 2011-1255; data: https://m-selig.ae.illinois.edu/props/propDB.html
UIUC_STATIC = [
    ("APC Thin Electric 14x7 (vol. 4)", 0.0952, 0.0294),
    ("Aeronaut CAM Carbon 14x6 (vol. 3)", 0.0768, 0.0226),
    ("Aeronaut CAM Carbon 15x6 (vol. 3)", 0.0675, 0.0184),
]

# Electric VTOL mapping drones (manufacturer data sheets).
CLASS_AIRCRAFT = [
    # name, span m, MTOW kg, cruise m/s, flight time min, hover wind m/s, source
    ("Quantum Systems Trinity Pro", 2.394, 5.75, 17.0, 90, 11.0,
     "https://quantum-systems.com/wp-content/uploads/2023/12/QS_TPro_TechSheet_A4_BS3mm_231211_Screen.pdf"),
    ("DeltaQuad Evo", 2.69, 10.0, 16.5, 272, None,
     "https://docs.deltaquad.com/evo/vehicle-specifications"),
    ("JOUAV CW-15", 3.54, None, 16.9, 180, None,
     "https://www.jouav.com/product/cw-15.html"),
]


def figure_of_merit(ct: float, cp: float) -> float:
    """FM = C_T^1.5 / (C_P sqrt(pi/2)) in propeller coefficients."""
    return ct**1.5 / (cp * math.sqrt(math.pi / 2))


@dataclass(frozen=True)
class Row:
    check: str
    case: str
    model: float
    reference: float
    tolerance: float      # allowed relative error

    @property
    def error(self) -> float:
        return (self.model - self.reference) / self.reference

    @property
    def ok(self) -> bool:
        return abs(self.error) <= self.tolerance


def rotor_power_rows(cfg: Config = CONFIG) -> list:
    """V1: electrical power for the measured thrust, at the test air density."""
    p = cfg.propulsion
    disk = aero.disk_area(KDE_D_MM)
    rows = []
    for thrust_g, power_w, _, _, thrust_sl in KDE_6S_15IN:
        rho = 1.225 * thrust_g / thrust_sl
        t = thrust_g / 1000 * 9.81
        ideal = t**1.5 / math.sqrt(2 * rho * disk)
        model = ideal / (p.figure_of_merit * p.eta_hover_motor)
        rows.append(Row("V1 rotor power [W]", f"{thrust_g} g", model, power_w, 0.10))
    return rows


def propeller_rows(cfg: Config = CONFIG) -> list:
    """V2: figure of merit and C_T of the model against measured propellers."""
    p = cfg.propulsion
    rows = []
    fm_ref = [figure_of_merit(ct, cp) for _, ct, cp in UIUC_STATIC]
    rows.append(Row("V2 propeller FM", "UIUC mean (3 props)", p.figure_of_merit,
                    sum(fm_ref) / len(fm_ref), 0.10))
    # C_T from the KDE test (rpm and thrust at test density)
    d = KDE_D_MM / 1000
    cts, cqs = [], []
    for thrust_g, _, rpm, torque, thrust_sl in KDE_6S_15IN:
        rho = 1.225 * thrust_g / thrust_sl
        n = rpm / 60
        cts.append(thrust_g / 1000 * 9.81 / (rho * n**2 * d**4))
        cqs.append(torque / (rho * n**2 * d**5))
    rows.append(Row("V2 thrust coefficient C_T", "KDE 15.5x5.3 mean", p.ct_lift,
                    sum(cts) / len(cts), 0.05))
    rows.append(Row("V3 torque coefficient C_Q", "KDE 15.5x5.3 mean", p.cq_lift,
                    sum(cqs) / len(cqs), 0.10))
    return rows


def validation_rows(cfg: Config = CONFIG) -> list:
    return rotor_power_rows(cfg) + propeller_rows(cfg)


def class_comparison(cfg: Config = CONFIG) -> list:
    """C1: (name, span, MTOW, cruise, endurance, hover wind) for us and the class."""
    d = size(cfg)
    pe = performance(d)
    ours = ("Hornbill VT-1 (this model)", cfg.wing.span / 1000, cfg.performance.mtow,
            cfg.performance.v_cruise, round(pe.endurance_min), None, "")
    return [ours] + CLASS_AIRCRAFT
