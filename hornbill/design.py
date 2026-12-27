"""Conceptual design: planform, tail, neutral point, CG, lift-motor placement,
mass budget, inertia and performance.

Methods (Raymer, Aircraft Design: A Conceptual Approach, 6th ed., 2018)
    mean aerodynamic chord of a tapered wing            (ch. 7)
    tail volume coefficients                            (ch. 6.4)
    neutral point with downwash and the Gilruth fuselage term (ch. 16.3)
Hover: momentum theory with a figure of merit (Leishman 2006).

Placement rules
    - CG is set a chosen static margin ahead of the neutral point.
    - Rear lift motor sits just behind the wing trailing edge (prop radius + clearance);
      the front motor mirrors it about the CG, so the rotor centroid is on the CG and
      all four rotors share the hover load equally.
    - The battery position is solved so the mass budget balances on that CG.
"""
import math
from dataclasses import dataclass

from . import aero
from .config import CONFIG, Config
from .constants import G, NU_AIR, RHO


@dataclass(frozen=True)
class MassItem:
    """A mass split equally over one or more positions (mm), with an optional
    uniform-bar extent for the inertia estimate."""
    name: str
    mass: float
    positions: tuple
    length_x: float = 0.0
    span_y: float = 0.0

    @property
    def x(self) -> float:
        return sum(p[0] for p in self.positions) / len(self.positions)

    @property
    def z(self) -> float:
        return sum(p[2] for p in self.positions) / len(self.positions)


@dataclass(frozen=True)
class Rotor:
    name: str
    x: float          # mm
    y: float          # mm
    ccw: bool         # spin direction seen from above


@dataclass(frozen=True)
class Design:
    cfg: Config
    area: float                 # m^2
    aspect_ratio: float
    taper: float
    mac: float                  # mm
    y_mac: float
    x_mac_le: float
    a_wing: float               # 1/rad
    s_tail: float               # m^2, both panels
    s_h: float
    s_v: float
    x_ac_tail: float            # mm
    tail_arm: float             # m
    v_h: float
    v_v: float
    a_tail: float
    downwash_gradient: float
    h_n: float                  # neutral point in MAC
    x_np: float                 # mm
    x_cg: float                 # mm
    z_cg: float                 # mm
    x_motor_front: float
    x_motor_rear: float
    x_battery: float
    margin_mass: float
    mass_items: tuple

    # ---------------------------------------------------------- planform helpers
    def wing_chord(self, y: float) -> float:
        w = self.cfg.wing
        return w.root_chord + (w.tip_chord - w.root_chord) * abs(y) / (w.span / 2)

    def wing_le(self, y: float) -> float:
        """Leading edge x at span station y (quarter-chord line unswept)."""
        w = self.cfg.wing
        return w.x_le + (w.root_chord - w.tip_chord) / 4 * abs(y) / (w.span / 2)

    @property
    def x_boom_end(self) -> float:
        return self.cfg.tail.x_le + self.cfg.tail.root_chord

    @property
    def static_margin(self) -> float:
        return (self.x_np - self.x_cg) / self.mac

    @property
    def rotors(self) -> tuple:
        """Lift rotors in X-quad order; front-right and rear-left spin CCW from above."""
        y = self.cfg.booms.y
        return (Rotor("FrontR", self.x_motor_front, y, True),
                Rotor("FrontL", self.x_motor_front, -y, False),
                Rotor("RearR", self.x_motor_rear, y, False),
                Rotor("RearL", self.x_motor_rear, -y, True))

    def rotor_axis(self, rotor: Rotor) -> tuple:
        """Thrust axis of a canted lift rotor in model axes (x aft, y stbd, z up).

        The cant tilts the thrust tangentially so its horizontal part adds to the yaw
        moment of the rotor's reaction torque (CCW rotors push the nose to starboard)."""
        cant = math.radians(self.cfg.propulsion.motor_cant_deg)
        bx, by = (self.x_cg - rotor.x) / 1e3, rotor.y / 1e3       # body x fwd, y right
        r = math.hypot(bx, by)
        s = 1.0 if rotor.ccw else -1.0
        tx, ty = s * -by / r, s * bx / r                            # body tangential
        return (-tx * math.sin(cant), ty * math.sin(cant), math.cos(cant))

    @property
    def all_masses(self) -> tuple:
        b = self.cfg.battery
        return self.mass_items + (
            MassItem("battery", b.mass, ((self.x_battery, 0.0, 4.0),)),
            MassItem("margin (at CG)", self.margin_mass, ((self.x_cg, 0.0, self.z_cg),)))

    def inertia(self) -> tuple:
        """Ixx, Iyy, Izz about the CG [kg m^2] in body axes (x fwd, y right, z down)."""
        ixx = iyy = izz = 0.0
        for item in self.all_masses:
            m = item.mass / len(item.positions)
            for x, y, z in item.positions:
                dx, dy, dz = (x - self.x_cg) / 1e3, y / 1e3, (z - self.z_cg) / 1e3
                ixx += m * (dy**2 + dz**2)
                iyy += m * (dx**2 + dz**2)
                izz += m * (dx**2 + dy**2)
            lx, ly = item.length_x / 1e3, item.span_y / 1e3
            ixx += item.mass * ly**2 / 12
            iyy += item.mass * lx**2 / 12
            izz += item.mass * (lx**2 + ly**2) / 12
        return ixx, iyy, izz


def size(cfg: Config = CONFIG) -> Design:
    w, t, bm, f, p = cfg.wing, cfg.tail, cfg.booms, cfg.fuselage, cfg.propulsion
    half = w.span / 2

    def chord(y):
        return w.root_chord + (w.tip_chord - w.root_chord) * abs(y) / half

    def le(y):
        return w.x_le + (w.root_chord - w.tip_chord) / 4 * abs(y) / half

    # wing planform
    area = (w.root_chord + w.tip_chord) / 2 * w.span * 1e-6
    ar = (w.span * 1e-3) ** 2 / area
    taper = w.tip_chord / w.root_chord
    mac = 2 / 3 * w.root_chord * (1 + taper + taper**2) / (1 + taper)
    y_mac = w.span / 6 * (1 + 2 * taper) / (1 + taper)
    x_mac_le = le(y_mac)
    x_ac_wing = x_mac_le + 0.25 * mac
    a_w = aero.lift_slope(ar)

    # inverted-V tail: projected horizontal and vertical areas
    panel = bm.y / math.cos(math.radians(t.angle_deg))
    s_tail = 2 * panel * (t.root_chord + t.tip_chord) / 2 * 1e-6
    s_h = s_tail * math.cos(math.radians(t.angle_deg)) ** 2
    s_v = s_tail * math.sin(math.radians(t.angle_deg)) ** 2
    x_ac_tail = t.x_le + 10.0 + 0.25 * (t.root_chord + t.tip_chord) / 2
    l_tail = (x_ac_tail - x_ac_wing) * 1e-3
    v_h = s_h * l_tail / (area * mac * 1e-3)
    v_v = s_v * l_tail / (area * w.span * 1e-3)

    # neutral point
    a_t = aero.lift_slope((2 * panel * 1e-3) ** 2 / s_tail)
    deps = 2 * a_w / (math.pi * ar)
    k_f = 0.015                                   # Gilruth, wing near 40 % of length
    dh_fuse = k_f * (f.width * 1e-3) ** 2 * f.length * 1e-3 / (area * mac * 1e-3 * a_w / 57.3)
    dh_booms = 0.02
    h_n = 0.25 - dh_fuse - dh_booms + t.efficiency * v_h * (a_t / a_w) * (1 - deps)
    x_np = x_mac_le + h_n * mac
    x_cg = x_np - cfg.performance.static_margin * mac

    # lift motors: rotor centroid on the CG
    x_rear = le(bm.y) + chord(bm.y) + p.d_lift_prop / 2 + p.prop_clearance
    x_front = 2 * x_cg - x_rear
    x_lift = (x_front + x_rear) / 2
    x_boom_end = t.x_le + t.root_chord
    quad = ((x_front, bm.y, 80.0), (x_front, -bm.y, 80.0),
            (x_rear, bm.y, 80.0), (x_rear, -bm.y, 80.0))
    quad_top = tuple((x, y, 125.0) for x, y, _ in quad)
    legs = tuple((x, y, -60.0) for x, y, _ in quad)
    x_push = f.length

    items = (
        MassItem("fuselage shell", 0.55, ((520.0, 0.0, 5.0),), length_x=f.length),
        MassItem("wing incl. servos", 0.95, ((x_mac_le + 0.40 * mac, 0.0, 75.0),),
                 span_y=w.span),
        MassItem("booms", 0.38, (((bm.x_start + x_boom_end) / 2, bm.y, bm.z),
                                 ((bm.x_start + x_boom_end) / 2, -bm.y, bm.z)),
                 length_x=x_boom_end - bm.x_start),
        MassItem("inverted-V tail incl. servos", 0.20, ((x_ac_tail, 0.0, 110.0),),
                 span_y=2 * bm.y),
        MassItem("landing legs", 0.20, legs),
        MassItem("lift motors (4)", 0.64, quad),
        MassItem("lift propellers (4)", 0.12, quad_top),
        MassItem("lift ESCs (4)", 0.20, tuple((x, y, 55.0) for x, y, _ in quad)),
        MassItem("pusher motor", 0.15, ((x_push + 15, 0.0, 42.0),)),
        MassItem("pusher propeller", 0.03, ((x_push + 55, 0.0, 42.0),)),
        MassItem("pusher ESC", 0.05, ((x_push - 60, 0.0, 30.0),)),
        MassItem("flight controller, GNSS, radios", 0.25, ((640.0, 0.0, 5.0),)),
        MassItem("wiring", 0.20, ((500.0, 0.0, 10.0),)),
        MassItem("mapping camera + lens", cfg.camera.mass, ((cfg.camera.x, 0.0, -20.0),)),
    )
    mtow, batt = cfg.performance.mtow, cfg.battery
    fixed = sum(i.mass for i in items)
    margin = mtow - fixed - batt.mass
    x_batt = (mtow * x_cg - sum(i.mass * i.x for i in items) - margin * x_cg) / batt.mass
    # z of the CG (margin placed at the CG, so solve the linear relation directly)
    z_cg = (sum(i.mass * i.z for i in items) + batt.mass * 4.0) / (mtow - margin)

    return Design(cfg=cfg, area=area, aspect_ratio=ar, taper=taper, mac=mac, y_mac=y_mac,
                  x_mac_le=x_mac_le, a_wing=a_w, s_tail=s_tail, s_h=s_h, s_v=s_v,
                  x_ac_tail=x_ac_tail, tail_arm=l_tail, v_h=v_h, v_v=v_v, a_tail=a_t,
                  downwash_gradient=deps, h_n=h_n, x_np=x_np, x_cg=x_cg, z_cg=z_cg,
                  x_motor_front=x_front, x_motor_rear=x_rear, x_battery=x_batt,
                  margin_mass=margin, mass_items=items)


# ------------------------------------------------------------------ performance
@dataclass(frozen=True)
class PerformanceEstimate:
    wing_loading: float         # kg/m^2
    cl_cruise: float
    alpha_cruise_deg: float     # wing angle of attack
    v_stall: float
    reynolds: float
    cd0: float
    k_induced: float
    rotor_thrust_needed: float  # N per rotor in hover
    rotor_thrust_max: float     # N per rotor
    p_hover: float              # W, all rotors
    i_hover: float              # A
    p_cruise: float             # W incl. avionics
    thrust_cruise: float        # N
    endurance_min: float
    gsd_cm: float               # at mission altitude
    swath_m: float


def performance(d: Design) -> PerformanceEstimate:
    c = d.cfg
    perf, prop, batt, w = c.performance, c.propulsion, c.battery, c.wing
    weight = perf.mtow * G
    q = 0.5 * RHO * perf.v_cruise**2
    cl = weight / (q * d.area)
    k = aero.induced_drag_factor(d.aspect_ratio, w.oswald)

    t_rotor = weight / prop.n_lift
    disk = aero.disk_area(prop.d_lift_prop)
    p_hover = prop.n_lift * aero.rotor_power(t_rotor, 0.0, 0.0, disk,
                                             prop.figure_of_merit, prop.eta_hover_motor)
    drag = weight / perf.ld_cruise
    p_cruise = drag * perf.v_cruise / prop.eta_cruise + perf.p_avionics
    e_use = batt.energy_wh * batt.usable
    endurance = (e_use - p_hover * perf.hover_minutes / 60) / p_cruise * 60

    return PerformanceEstimate(
        wing_loading=perf.mtow / d.area, cl_cruise=cl,
        alpha_cruise_deg=math.degrees(cl / d.a_wing) + w.alpha0_deg,
        v_stall=math.sqrt(2 * weight / (RHO * d.area * w.cl_max)),
        reynolds=perf.v_cruise * d.mac * 1e-3 / NU_AIR,
        cd0=aero.cd0_from_ld(cl, perf.ld_cruise, k), k_induced=k,
        rotor_thrust_needed=t_rotor, rotor_thrust_max=prop.rotor_thrust_to_weight * t_rotor,
        p_hover=p_hover, i_hover=p_hover / batt.v_nominal, p_cruise=p_cruise,
        thrust_cruise=drag, endurance_min=endurance,
        gsd_cm=c.camera.gsd_cm(c.mission.altitude_m),
        swath_m=c.camera.swath_m(c.mission.altitude_m))


# ------------------------------------------------------------------ checks
@dataclass(frozen=True)
class Check:
    name: str
    value: float
    low: float
    high: float
    unit: str = ""

    @property
    def ok(self) -> bool:
        return self.low <= self.value <= self.high


def design_checks(d: Design, pe: PerformanceEstimate) -> list:
    """Flight-worthiness checks with typical ranges (Raymer ch. 6 and 16)."""
    lift_x = sum(r.x for r in d.rotors) / len(d.rotors)
    return [
        Check("static margin", d.static_margin * 100, 5, 20, "% MAC"),
        Check("horizontal tail volume V_H", d.v_h, 0.35, 0.70),
        Check("vertical tail volume V_V", d.v_v, 0.02, 0.06),
        Check("rotor centroid - CG", lift_x - d.x_cg, -5, 5, "mm"),
        Check("rotor thrust / hover need", pe.rotor_thrust_max / pe.rotor_thrust_needed,
              1.5, 3.0),
        Check("cruise C_L / C_Lmax", pe.cl_cruise / d.cfg.wing.cl_max, 0.2, 0.6),
        Check("mass margin", d.margin_mass, 0.0, 2.0, "kg"),
        Check("battery inside fuselage", d.x_battery, 200, 800, "mm"),
    ]
