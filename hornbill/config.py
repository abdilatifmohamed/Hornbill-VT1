"""Design inputs of the Hornbill VT-1.

Every number that defines the aircraft or its mission is here; everything else is
derived in design.py. Units: geometry in mm, everything else SI unless the name says
otherwise. Axes: x aft from the nose tip, y to starboard, z up.
"""
import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Wing:
    span: float = 2200.0
    root_chord: float = 360.0
    tip_chord: float = 200.0
    x_le: float = 380.0                 # root leading edge
    z: float = 68.0                     # root chord line height
    incidence_deg: float = 3.0
    dihedral_deg: float = 2.0
    washout_deg: float = -2.0
    airfoil: str = "2412"               # NACA 4-digit
    alpha0_deg: float = -2.1            # zero-lift angle of the airfoil
    cl_max: float = 1.2
    oswald: float = 0.80


@dataclass(frozen=True)
class Fuselage:
    length: float = 1150.0
    width: float = 150.0


@dataclass(frozen=True)
class Booms:
    y: float = 330.0
    z: float = 55.0
    radius: float = 14.0
    x_start: float = -20.0


@dataclass(frozen=True)
class Tail:
    """Inverted-V tail between the boom ends."""
    angle_deg: float = 32.0             # panel angle from horizontal
    root_chord: float = 210.0
    tip_chord: float = 170.0
    x_le: float = 1280.0
    airfoil: str = "0010"
    efficiency: float = 0.90            # dynamic-pressure ratio at the tail


@dataclass(frozen=True)
class Propulsion:
    n_lift: int = 4
    d_lift_prop: float = 381.0          # mm, 15 in
    d_push_prop: float = 330.0          # mm, 13 in
    prop_clearance: float = 40.0        # mm, lift-prop tip to wing trailing edge
    rotor_thrust_to_weight: float = 1.8  # max thrust of one rotor / (MTOW / n_lift)
    # lift propeller and motor, from a measured static test of a 2-blade 15.5x5.3 prop on
    # a 6S motor (see validation.py): C_T 0.078, propeller FM 0.73, motor x ESC 0.72
    ct_lift: float = 0.078              # T = C_T rho n^2 D^4  (n in rev/s)
    figure_of_merit: float = 0.73       # propeller alone (shaft power)
    eta_hover_motor: float = 0.72       # motor x ESC
    motor_time_constant: float = 0.04   # s, thrust response of a lift motor
    motor_cant_deg: float = 7.0         # lift motors tilted tangentially for yaw control
    push_thrust_max: float = 30.0       # N, static

    @property
    def cp_lift(self) -> float:
        """Power coefficient implied by C_T and the figure of merit:
        FM = C_T^1.5 / (C_P sqrt(pi/2))  (propeller convention, P = C_P rho n^3 D^5)."""
        return self.ct_lift**1.5 / (self.figure_of_merit * math.sqrt(math.pi / 2))

    @property
    def cq_lift(self) -> float:
        """Torque coefficient, Q = C_Q rho n^2 D^5 = P / (2 pi n)."""
        return self.cp_lift / (2 * math.pi)
    eta_cruise: float = 0.60            # motor x propeller x ESC


@dataclass(frozen=True)
class Battery:
    """6S5P Li-ion pack of 21700 cells (3.6 V, 5.0 Ah each)."""
    cells: int = 30
    cell_mass: float = 0.069
    pack_overhead: float = 0.13
    v_nominal: float = 21.6
    capacity_ah: float = 25.0
    usable: float = 0.80

    @property
    def mass(self) -> float:
        return self.cells * self.cell_mass + self.pack_overhead

    @property
    def energy_wh(self) -> float:
        return self.v_nominal * self.capacity_ah


@dataclass(frozen=True)
class Camera:
    """Generic 24 MP APS-C mapping camera with a 20 mm lens, looking straight down."""
    sensor_w_mm: float = 23.5
    pixels_w: int = 6000
    focal_mm: float = 20.0
    mass: float = 0.45
    x: float = 170.0

    def gsd_cm(self, altitude_m: float) -> float:
        return self.sensor_w_mm / self.pixels_w * altitude_m / self.focal_mm * 100

    def swath_m(self, altitude_m: float) -> float:
        return self.sensor_w_mm * altitude_m / self.focal_mm


@dataclass(frozen=True)
class Performance:
    mtow: float = 7.0                   # kg
    v_cruise: float = 20.0              # m/s
    ld_cruise: float = 9.0              # quad-plane with stopped lift rotors
    p_avionics: float = 10.0            # W
    static_margin: float = 0.125        # of MAC
    hover_minutes: float = 2.0          # hover time assumed in the endurance estimate


@dataclass(frozen=True)
class Mission:
    survey_width_m: float = 1000.0
    survey_length_m: float = 1500.0
    altitude_m: float = 120.0
    side_overlap: float = 0.70
    turn_allowance: float = 0.10        # extra distance for the turns
    h_transition: float = 40.0
    climb_rate: float = 2.0             # vertical take-off
    cruise_climb_rate: float = 2.5
    descent_rate: float = 1.0           # vertical landing
    reserve: float = 0.20               # battery left at touchdown
    max_brake_tilt_deg: float = 10.0    # pitch-up used to brake in back-transition


@dataclass(frozen=True)
class Config:
    wing: Wing = field(default_factory=Wing)
    fuselage: Fuselage = field(default_factory=Fuselage)
    booms: Booms = field(default_factory=Booms)
    tail: Tail = field(default_factory=Tail)
    propulsion: Propulsion = field(default_factory=Propulsion)
    battery: Battery = field(default_factory=Battery)
    camera: Camera = field(default_factory=Camera)
    performance: Performance = field(default_factory=Performance)
    mission: Mission = field(default_factory=Mission)


CONFIG = Config()
