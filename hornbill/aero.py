"""Wing and rotor aerodynamics.

References
    Raymer, D. P., Aircraft Design: A Conceptual Approach, 6th ed., AIAA, 2018
        (lift-curve slope, eq. 12.6; drag polar).
    Leishman, J. G., Principles of Helicopter Aerodynamics, 2nd ed., CUP, 2006
        (momentum theory, figure of merit, Glauert forward-flight inflow).
"""
import math

from .constants import RHO


# ------------------------------------------------------------------ wing
def lift_slope(aspect_ratio: float, sweep_rad: float = 0.0, eta: float = 0.95) -> float:
    """Finite-wing lift-curve slope [1/rad] (Raymer eq. 12.6, subsonic, no body)."""
    ar = aspect_ratio
    return 2 * math.pi * ar / (
        2 + math.sqrt(4 + ar**2 * (1 + math.tan(sweep_rad) ** 2) / eta**2))


def induced_drag_factor(aspect_ratio: float, oswald: float) -> float:
    """k in C_D = C_D0 + k C_L^2."""
    return 1 / (math.pi * oswald * aspect_ratio)


def cd0_from_ld(cl: float, ld: float, k: float) -> float:
    """Zero-lift drag consistent with a given L/D at lift coefficient cl."""
    return cl / ld - k * cl**2


# ------------------------------------------------------------------ rotor
def disk_area(diameter_mm: float) -> float:
    return math.pi * (diameter_mm / 2e3) ** 2


def induced_velocity(thrust: float, speed: float, disk: float) -> float:
    """Glauert inflow v_i = T / (2 rho A sqrt(V^2 + v_i^2)), solved by fixed point."""
    if thrust <= 0:
        return 0.0
    vh = math.sqrt(thrust / (2 * RHO * disk))
    vi = vh
    for _ in range(40):
        vi = 0.5 * vi + 0.5 * vh**2 / math.sqrt(speed**2 + vi**2)
    return vi


def rotor_power(thrust: float, speed: float, climb: float, disk: float,
                figure_of_merit: float, eta_motor: float) -> float:
    """Electrical power of one rotor [W]: momentum theory / (FM x motor efficiency)."""
    if thrust <= 0:
        return 0.0
    ideal = thrust * (induced_velocity(thrust, speed, disk) + max(climb, 0.0))
    return ideal / (figure_of_merit * eta_motor)


def rotor_rpm(thrust: float, diameter_mm: float, ct: float) -> float:
    """Rotor speed [rpm] from T = C_T rho n^2 D^4."""
    d = diameter_mm / 1e3
    return 60 * math.sqrt(max(thrust, 0.0) / (ct * RHO * d**4))
