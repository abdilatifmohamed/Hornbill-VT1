"""Point-mass simulation of a full survey mission.

Phases: takeoff -> transition -> climb -> survey -> descent -> back_transition -> landing.

Model (longitudinal, x forward, h up)
    wing        C_L from incidence and flight-path angle while rotor-borne (fuselage
                level); trimmed C_L (autopilot pitch) when wing-borne; drag polar
                C_D = C_D0 + k C_L^2 with C_D0 consistent with the design L/D
    lift rotors momentum theory with Glauert forward-flight inflow, figure of merit
                and motor efficiency; braking in back-transition by pitching up to a
                limited tilt so the rotors give a rearward component
    pusher      thrust x speed / efficiency, static thrust limit; in wing-borne climb
                and descent it supplies (or gains) W sin(gamma)
    battery     energy integration and state of charge
Pitch dynamics are not simulated here (static stability is in design.py, hover
dynamics in hover.py). This is a feasibility check, not autopilot tuning.
"""
import math
from dataclasses import asdict, dataclass, field

from . import aero
from .config import CONFIG, Config
from .constants import G, RHO
from .design import Design, size

PHASES = ("takeoff", "transition", "climb", "survey", "descent", "back_transition", "landing")
ROTOR_PHASES = ("takeoff", "landing", "back_transition")
S_FRONTAL_HOVER = 0.08      # m^2, body + booms in vertical flow
CD_VERTICAL = 1.0
LOG_EVERY = 0.5             # s


@dataclass(frozen=True)
class SurveyPlan:
    swath_m: float
    line_spacing_m: float
    n_lines: int
    distance_m: float

    @classmethod
    def from_config(cls, cfg: Config) -> "SurveyPlan":
        m = cfg.mission
        swath = cfg.camera.swath_m(m.altitude_m)
        spacing = swath * (1 - m.side_overlap)
        n = math.ceil(m.survey_width_m / spacing) + 1
        return cls(swath, spacing, n, n * m.survey_length_m * (1 + m.turn_allowance))


@dataclass(frozen=True)
class Sample:
    t: float
    x: float
    h: float
    u: float
    w: float
    phase: str
    T_lift: float       # N, all lift rotors
    T_push: float       # N
    P: float            # W, electrical
    E: float            # Wh used
    cl: float
    rpm: float          # lift rotor
    soc: float          # state of charge


@dataclass
class MissionResult:
    samples: list
    energy_wh: float
    duration_s: float
    max_rotor_thrust: float     # N per rotor
    max_cl_wing_borne: float
    soc_end: float
    plan: SurveyPlan
    limits: dict = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        return (self.soc_end >= self.limits["reserve"]
                and self.max_rotor_thrust <= self.limits["rotor_thrust_max"]
                and self.max_cl_wing_borne < self.limits["cl_max"])

    def phase_table(self) -> list:
        """(phase, duration s, energy Wh) in flight order."""
        spans = {}
        for s in self.samples:
            p = spans.setdefault(s.phase, [s.t, s.t, s.E, s.E])
            p[1], p[3] = s.t, s.E
        return [(k, v[1] - v[0], v[3] - v[2]) for k, v in spans.items()]

    def rows(self) -> list:
        return [asdict(s) for s in self.samples]


class MissionModel:
    """Aircraft model and guidance for the mission; `run()` integrates it in time."""

    def __init__(self, design: Design):
        c = design.cfg
        self.d, self.c = design, c
        self.mass = c.performance.mtow
        self.weight = self.mass * G
        self.area = design.area
        self.k = aero.induced_drag_factor(design.aspect_ratio, c.wing.oswald)
        cl_cruise = self.weight / (0.5 * RHO * c.performance.v_cruise**2 * self.area)
        self.cd0 = aero.cd0_from_ld(cl_cruise, c.performance.ld_cruise, self.k)
        self.cl_alpha = design.a_wing
        self.alpha0 = math.radians(c.wing.alpha0_deg)
        p = c.propulsion
        self.n_rotor = p.n_lift
        self.disk = aero.disk_area(p.d_lift_prop)
        self.t_rotor_max = p.rotor_thrust_to_weight * self.weight / p.n_lift
        self.v_stall = math.sqrt(2 * self.weight / (RHO * self.area * c.wing.cl_max))
        self.v_lift_off = 1.3 * self.v_stall           # lift rotors may stop above this
        self.max_tilt = math.radians(c.mission.max_brake_tilt_deg)
        self.plan = SurveyPlan.from_config(c)

    # ------------------------------------------------------------------ guidance
    def targets(self, phase, h, u, dist_survey):
        """Altitude, climb-rate and speed targets; returns (h_ref, w_ref, u_ref, next)."""
        m, v = self.c.mission, self.c.performance.v_cruise
        if phase == "takeoff":
            return m.h_transition, m.climb_rate, 0.0, h >= m.h_transition - 0.2
        if phase == "transition":
            return m.h_transition, 0.0, v, u >= v - 0.3
        if phase == "climb":
            return m.altitude_m, m.cruise_climb_rate, v, h >= m.altitude_m - 0.5
        if phase == "survey":
            return m.altitude_m, 0.0, v, dist_survey >= self.plan.distance_m
        if phase == "descent":
            return m.h_transition, -m.cruise_climb_rate, v, h <= m.h_transition + 0.5
        if phase == "back_transition":
            return m.h_transition, 0.0, 0.0, u <= 0.5
        return 0.0, -m.descent_rate, 0.0, h <= 0.0                       # landing

    def climb_command(self, phase, h, h_ref, w_ref):
        m = self.c.mission
        if phase == "takeoff":
            return min(w_ref, 0.8 * (h_ref - h) + 0.3)
        if phase == "landing":
            return -m.descent_rate if h > 2.0 else -0.4
        return max(-abs(w_ref) - 0.01, min(abs(w_ref) + 0.01, 0.8 * (h_ref - h)))

    # ------------------------------------------------------------------ run
    def run(self, dt: float = 0.02, t_max: float = 4 * 3600) -> MissionResult:
        c, mass = self.c, self.mass
        prop = c.propulsion
        t = x = h = u = w = 0.0
        energy, dist_survey = 0.0, 0.0
        phase = PHASES[0]
        samples = []
        max_thrust = max_cl = 0.0
        log_every = round(LOG_EVERY / dt)
        step = 0

        while True:
            h_ref, w_ref, u_ref, done = self.targets(phase, h, u, dist_survey)
            if done:
                if phase == "landing":
                    break
                phase = PHASES[PHASES.index(phase) + 1]
                h_ref, w_ref, u_ref, _ = self.targets(phase, h, u, dist_survey)

            V = math.hypot(u, w)
            q = 0.5 * RHO * u**2
            drag_z = 0.5 * RHO * w * abs(w) * S_FRONTAL_HOVER * CD_VERTICAL
            az_cmd = 1.5 * (self.climb_command(phase, h, h_ref, w_ref) - w)
            rotors_on = u < self.v_lift_off or phase in ROTOR_PHASES

            if rotors_on:          # fuselage level: wing angle = incidence - path angle
                gamma = math.atan2(w, u) if u > 1.0 else 0.0
                alpha = math.radians(c.wing.incidence_deg) - gamma
                cl = min(self.cl_alpha * (alpha - self.alpha0), c.wing.cl_max) if u > 1.0 else 0.0
            else:                  # wing-borne: trimmed to the lift it needs
                cl = min((mass * (az_cmd + G) + drag_z) / (q * self.area), c.wing.cl_max)
            lift = q * self.area * cl
            drag_x = q * self.area * (self.cd0 + self.k * cl**2) * (1 if u >= 0 else -1)

            need_z = mass * (az_cmd + G) - lift + drag_z
            T_lift = min(max(need_z, 0.0), self.n_rotor * self.t_rotor_max) if rotors_on else 0.0

            ax_cmd = max(-1.5, min(1.5, 0.6 * (u_ref - u)))
            grav_x = 0.0 if rotors_on else self.weight * w / max(V, 1.0)
            need_x = mass * ax_cmd + drag_x + grav_x
            T_push = min(max(need_x, 0.0), prop.push_thrust_max)
            brake = 0.0
            if rotors_on and need_x < 0:
                brake = max(need_x, -T_lift * math.tan(self.max_tilt))
                T_lift /= math.cos(math.atan2(-brake, max(T_lift, 1e-9)))

            if rotors_on:
                tilt = math.atan2(-brake, max(T_lift, 1e-9))
                az = (T_lift * math.cos(tilt) + lift - drag_z) / mass - G
            else:
                az = az_cmd
            ax = (T_push + brake - drag_x - grav_x) / mass

            p_rot = self.n_rotor * aero.rotor_power(T_lift / self.n_rotor, abs(u), w, self.disk,
                                                    prop.figure_of_merit, prop.eta_hover_motor)
            p_push = T_push * max(u, 3.0) / prop.eta_cruise if T_push > 0 else 0.0
            p_tot = p_rot + p_push + c.performance.p_avionics
            energy += p_tot * dt / 3600

            max_thrust = max(max_thrust, T_lift / self.n_rotor)
            if not rotors_on:
                max_cl = max(max_cl, cl)
            if step % log_every == 0:
                samples.append(Sample(
                    t, x, h, u, w, phase, T_lift, T_push, p_tot, energy, cl,
                    aero.rotor_rpm(T_lift / self.n_rotor, prop.d_lift_prop, prop.ct_lift),
                    1 - energy / c.battery.energy_wh))

            if phase == "survey":
                dist_survey += u * dt
            u += ax * dt
            w += az * dt
            x += u * dt
            if phase != "takeoff" or w > 0:
                h = max(h + w * dt, 0.0)
            t += dt
            step += 1
            if t > t_max:
                raise RuntimeError("mission did not finish")

        return MissionResult(
            samples=samples, energy_wh=energy, duration_s=t, max_rotor_thrust=max_thrust,
            max_cl_wing_borne=max_cl, soc_end=1 - energy / c.battery.energy_wh, plan=self.plan,
            limits=dict(reserve=c.mission.reserve, rotor_thrust_max=self.t_rotor_max,
                        cl_max=c.wing.cl_max, v_stall=self.v_stall, v_lift_off=self.v_lift_off))


def simulate(cfg: Config = CONFIG, dt: float = 0.02) -> MissionResult:
    return MissionModel(size(cfg)).run(dt)
