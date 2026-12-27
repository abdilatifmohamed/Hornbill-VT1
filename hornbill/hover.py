"""6-DOF hover dynamics of the Hornbill VT-1 with cascaded control and motor mixing.

Rigid body (Newton-Euler), ZYX Euler angles, world frame NED, body frame FRD:
    m dv/dt   = m g e_z + R(phi, theta, psi) [0, 0, -T] + F_aero
    I dw/dt   = M - w x (I w)
    d(angles) = E(phi, theta) w
Rotors: T_i = C_T rho n^2 D^4, Q_i = C_Q rho n^2 D^5, first-order motor lag.
Mixer: [T, L, M, N] = B [T_1..T_4] with L = -sum(y_i T_i), M = sum(x_i T_i),
N = sum(+-Q_i) (counter-rotating pairs); B is inverted once.
Aerodynamics in hover: quadratic drag per body axis, plus the side force on the
inverted-V tail acting behind the CG, which yaws the aircraft into a crosswind
(weathervaning) and must be held by the rotor reaction torque.

Control (cascaded, gains from chosen natural frequencies):
    position (PD) -> desired roll/pitch,  altitude (P) -> climb rate (PI) -> thrust,
    attitude (PD on angle, damping on body rate) -> moments -> mixer -> rotors.
When the rotors saturate, yaw is given up first (it is the weakest axis).

The default scenario takes off to 5 m, holds against an 8 m/s crosswind gust, moves
5 m forward and lands; wind_envelope() finds the strongest gusts that still pass. The
autopilot weathervanes: it yaws the nose into the wind in proportion to the roll it
needs, which removes the tail's side force. The checks show thrust margin, attitude, drift and yaw authority.
"""
import math
import random
from dataclasses import dataclass, field

from .config import CONFIG, Config
from .constants import G, RHO
from .design import Design, size
from .trajectory import Waypoint, Waypoints


# ------------------------------------------------------------------ small linear algebra
def solve(a, b):
    """Gaussian elimination with partial pivoting (no numpy needed)."""
    n = len(b)
    m = [list(row) + [b[i]] for i, row in enumerate(a)]
    for k in range(n):
        piv = max(range(k, n), key=lambda i: abs(m[i][k]))
        m[k], m[piv] = m[piv], m[k]
        for i in range(k + 1, n):
            f = m[i][k] / m[k][k]
            for j in range(k, n + 1):
                m[i][j] -= f * m[k][j]
    x = [0.0] * n
    for i in reversed(range(n)):
        x[i] = (m[i][n] - sum(m[i][j] * x[j] for j in range(i + 1, n))) / m[i][i]
    return x


def rotation(phi, theta, psi):
    """Body (FRD) -> world (NED) rotation matrix, ZYX Euler angles."""
    cf, sf = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cp, sp = math.cos(psi), math.sin(psi)
    return ((ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp),
            (ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp),
            (-st, sf * ct, cf * ct))


def mix_with_priority(mix, T, L, M, N, t_min, t_max):
    """Rotor thrusts for [T, L, M, N]; if out of limits, keep T, L, M and use the
    largest yaw fraction that fits (bisection), then clip."""
    def fits(c):
        return min(c) >= t_min and max(c) <= t_max

    cmd = solve(mix, [T, L, M, N])
    if not fits(cmd):
        lo, hi = 0.0, 1.0
        best = solve(mix, [T, L, M, 0.0])
        if fits(best):
            for _ in range(12):
                mid = 0.5 * (lo + hi)
                c = solve(mix, [T, L, M, mid * N])
                if fits(c):
                    lo, best = mid, c
                else:
                    hi = mid
        cmd = best
    return [max(t_min, min(t_max, c)) for c in cmd]


# ------------------------------------------------------------------ vehicle
@dataclass(frozen=True)
class HoverVehicle:
    mass: float
    inertia: tuple                 # Ixx, Iyy, Izz
    rotor_xy: tuple                # ((x_fwd, y_right) m from the CG, ...)
    spin: tuple                    # +1 CCW seen from above, -1 CW
    q_over_t: float                # m, rotor torque per unit thrust
    t_max: float                   # N per rotor
    t_min: float                   # N per rotor (motors never stop in flight)
    tau_motor: float               # s
    cda: tuple                     # m^2 drag area along body x, y, z
    tail_side_cda: float           # m^2
    tail_arm: float                # m, tail behind the CG
    cant: float = 0.0              # rad, tangential motor tilt
    rotor_names: tuple = ()

    @classmethod
    def from_design(cls, d: Design) -> "HoverVehicle":
        c, p = d.cfg, d.cfg.propulsion
        weight = c.performance.mtow * G
        side_tail = d.s_tail * math.sin(math.radians(c.tail.angle_deg))
        s_fuse_side = c.fuselage.length * 120 * 1e-6
        s_boom_side = 2 * (d.x_boom_end - c.booms.x_start) * 2 * c.booms.radius * 1e-6
        return cls(
            mass=c.performance.mtow,
            inertia=d.inertia(),
            rotor_xy=tuple(((d.x_cg - r.x) / 1e3, r.y / 1e3) for r in d.rotors),
            spin=tuple(1.0 if r.ccw else -1.0 for r in d.rotors),
            q_over_t=p.cq_lift / p.ct_lift * p.d_lift_prop / 1e3,
            t_max=p.rotor_thrust_to_weight * weight / p.n_lift,
            t_min=0.05 * weight / p.n_lift,
            tau_motor=p.motor_time_constant,
            cda=(0.06, 1.0 * (s_fuse_side + s_boom_side), 1.1 * d.area),
            tail_side_cda=1.2 * side_tail,
            tail_arm=(d.x_ac_tail - d.x_cg) / 1e3,
            cant=math.radians(p.motor_cant_deg),
            rotor_names=tuple(r.name for r in d.rotors))

    def yaw_arm(self, i) -> float:
        """Yaw moment per newton of rotor i: reaction torque + canted thrust."""
        x, y = self.rotor_xy[i]
        return self.spin[i] * (self.q_over_t * math.cos(self.cant)
                               + math.sin(self.cant) * math.hypot(x, y))

    def thrust_vector(self, i) -> tuple:
        """Unit thrust direction of rotor i in body axes (FRD)."""
        x, y = self.rotor_xy[i]
        r = math.hypot(x, y)
        s = self.spin[i] * math.sin(self.cant) / r
        return (-s * y, s * x, -math.cos(self.cant))

    def mixer(self):
        """Rows T, L, M, N; columns rotors."""
        c = math.cos(self.cant)
        return ([c] * 4,
                [-y * c for _, y in self.rotor_xy],
                [x * c for x, _ in self.rotor_xy],
                [self.yaw_arm(i) for i in range(4)])

    def yaw_authority(self) -> float:
        """Largest yaw moment [N m] at hover thrust: pairs at t_max and t_min."""
        hover = self.mass * G / 4
        dt = min(self.t_max - hover, hover - self.t_min)
        return dt * sum(abs(self.yaw_arm(i)) for i in range(4))


# ------------------------------------------------------------------ controller
@dataclass
class Gains:
    wn_att: float = 8.0          # rad/s, roll/pitch
    wn_yaw: float = 3.0
    zeta: float = 0.8
    kp_pos: float = 1.2
    kd_pos: float = 1.8
    ki_pos: float = 0.3          # integral on position: holds position in steady wind
    max_pos_int: float = 1.5     # m/s^2, anti-windup limit
    k_alt: float = 1.2
    kp_climb: float = 3.0
    ki_climb: float = 1.0
    max_tilt_deg: float = 15.0
    max_climb: float = 1.5
    max_sink: float = 0.8
    weathervane: bool = True     # turn the nose into the wind, as quad-plane autopilots do
    k_weathervane: float = 3.0   # yaw rate per radian of roll needed to hold position
    max_weathervane_rate_deg: float = 45.0


@dataclass
class Scenario:
    """Waypoint mission flown on minimum-jerk segments, with a gust and turbulence."""
    t_end: float = 40.0
    t_takeoff: float = 1.0
    h_hover: float = 5.0
    climb_time: float = 5.0
    gust: tuple = (9.0, 15.0, 8.0)          # start, end, speed m/s; direction below
    gust_dir_deg: float = 90.0              # 90 = from the left (crosswind), 0 = headwind
    t_move: float = 18.0
    x_move: float = 5.0
    move_time: float = 5.0
    t_land: float = 27.0
    descent_time: float = 8.0
    turbulence_rms: float = 0.5             # m/s per axis (Gauss-Markov, seeded)
    turbulence_time: float = 2.0            # s, correlation time
    seed: int = 1

    def __post_init__(self):
        h = self.h_hover
        self.path = Waypoints((0.0, 0.0, 0.0), [
            Waypoint(self.t_takeoff, 0.0, 0.0, h, self.climb_time),
            Waypoint(self.t_move, self.x_move, 0.0, h, self.move_time),
            Waypoint(self.t_land, self.x_move, 0.0, 0.0, self.descent_time)])

    def landing(self, t):
        return t >= self.t_land

    def reference(self, t):
        """((x, y, h), (vx, vy, vh), (ax, ay, ah)) of the reference path."""
        if t < self.t_takeoff:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        return self.path(t)

    def wind(self, t):
        t0, t1, v = self.gust
        ramp = min(max((t - t0) / 1.0, 0.0), 1.0) * min(max((t1 - t) / 1.0, 0.0), 1.0)
        a = math.radians(self.gust_dir_deg)
        return -v * ramp * math.cos(a), v * ramp * math.sin(a), 0.0


@dataclass
class HoverResult:
    t: list = field(default_factory=list)
    pos: list = field(default_factory=list)          # x, y, h  (h up)
    vel: list = field(default_factory=list)          # world NED
    att: list = field(default_factory=list)          # roll, pitch, yaw deg
    thrust: list = field(default_factory=list)       # per rotor, N
    ref: list = field(default_factory=list)
    wind: list = field(default_factory=list)
    vehicle: HoverVehicle = None
    metrics: dict = field(default_factory=dict)

    def checks(self):
        m = self.metrics
        v = m["gust_speed"]
        checks = [("peak rotor thrust / max", m["peak_thrust_frac"], 0.0, 0.90),
                  ("max tilt [deg]", m["max_tilt_deg"], 0.0, 20.0),
                  (f"drift in {v:g} m/s side gust [m]", m["gust_drift_m"], 0.0, 1.5),
                  ("heading tracking error [deg]", m["gust_yaw_deg"], 0.0, 15.0),
                  ("touchdown speed [m/s]", m["touchdown_speed"], 0.0, 0.8)]
        if not m["weathervane"]:    # holding heading: the tail moment must be held
            checks.append(("tail yaw moment / yaw authority", m["weathervane_ratio"], 0.0, 0.8))
        return checks

    @property
    def passed(self):
        return all(lo <= v <= hi for _, v, lo, hi in self.checks())


def simulate(cfg: Config = CONFIG, scenario: Scenario = None, gains: Gains = None,
             dt: float = 0.002) -> HoverResult:
    veh = HoverVehicle.from_design(size(cfg))
    sc, k = scenario or Scenario(), gains or Gains()
    ixx, iyy, izz = veh.inertia
    mix = veh.mixer()
    tvec = [veh.thrust_vector(i) for i in range(4)]
    m, g = veh.mass, G

    pos = [0.0, 0.0, 0.0]            # NED, z = -h
    vel = [0.0, 0.0, 0.0]
    ang = [0.0, 0.0, 0.0]            # phi, theta, psi
    rate = [0.0, 0.0, 0.0]           # p, q, r
    thr = [0.0] * 4
    climb_int = 0.0
    pos_int = [0.0, 0.0]
    turb = [0.0, 0.0, 0.0]
    rng = random.Random(sc.seed)
    psi_ref = 0.0
    max_tilt = gust_drift = gust_yaw = 0.0
    peak = 0.0
    touchdown = 0.0
    airborne = False
    res = HoverResult(vehicle=veh)
    tan_max = math.tan(math.radians(k.max_tilt_deg))
    n_steps = int(sc.t_end / dt)

    for step in range(n_steps + 1):
        t = step * dt
        (xr, yr, hr), (vxr, vyr, vhr), (axr, ayr, ahr) = sc.reference(t)
        landing = sc.landing(t)
        # wind = gust + first-order Gauss-Markov turbulence
        tau = sc.turbulence_time
        for j in range(3):
            turb[j] += (-turb[j] / tau * dt
                        + sc.turbulence_rms * math.sqrt(2 * dt / tau) * rng.gauss(0.0, 1.0))
        gust = sc.wind(t)
        wind = (gust[0] + turb[0], gust[1] + turb[1], gust[2] + 0.3 * turb[2])
        phi, theta, psi = ang
        h, hdot = -pos[2], -vel[2]

        # ---- position loop (PID + feedforward) -> desired tilt
        on_ground = h < 0.3 and (not airborne or landing)
        if airborne and not on_ground:
            for j, err in enumerate((xr - pos[0], yr - pos[1])):
                pos_int[j] = max(-k.max_pos_int, min(k.max_pos_int, pos_int[j] + k.ki_pos * err * dt))
        ax = k.kp_pos * (xr - pos[0]) + k.kd_pos * (vxr - vel[0]) + pos_int[0] + axr
        ay = k.kp_pos * (yr - pos[1]) + k.kd_pos * (vyr - vel[1]) + pos_int[1] + ayr
        a = math.hypot(ax, ay)
        if a > g * tan_max:
            ax, ay = ax * g * tan_max / a, ay * g * tan_max / a
        if on_ground:                                  # on or near the ground: no tilt
            ax = ay = 0.0
        a_fwd = math.cos(psi) * ax + math.sin(psi) * ay
        a_rgt = -math.sin(psi) * ax + math.cos(psi) * ay
        theta_d = -math.atan(a_fwd / g)
        phi_d = math.atan(a_rgt * math.cos(theta_d) / g)

        # ---- altitude loop -> collective thrust
        w_cmd = max(-k.max_sink, min(k.max_climb, vhr + k.k_alt * (hr - h)))
        if landing and h < 0.6:
            w_cmd = -0.4                               # gentle final touchdown
        e_climb = w_cmd - hdot
        if t >= sc.t_takeoff:
            climb_int += e_climb * dt
        a_up = k.kp_climb * e_climb + k.ki_climb * climb_int + ahr
        T = m * (g + a_up) / max(math.cos(phi) * math.cos(theta), 0.5)
        if t < sc.t_takeoff or (landing and h <= 0.0 and airborne):
            T = 0.0                                    # idle on the ground / after landing
            climb_int = 0.0

        # ---- attitude loop -> moments
        wn, z = k.wn_att, k.zeta
        L = ixx * (wn**2 * (phi_d - phi) - 2 * z * wn * rate[0])
        M = iyy * (wn**2 * (theta_d - theta) - 2 * z * wn * rate[1])
        if k.weathervane and airborne and not on_ground:
            lim = math.radians(k.max_weathervane_rate_deg)
            psi_ref += max(-lim, min(lim, k.k_weathervane * phi)) * dt
        yaw_err = math.atan2(math.sin(psi_ref - psi), math.cos(psi_ref - psi))
        N = izz * (k.wn_yaw**2 * yaw_err - 2 * z * k.wn_yaw * rate[2])

        # ---- mixer: yaw is scaled down first if the rotors would saturate
        if T > 0:
            cmd = mix_with_priority(mix, T, L, M, N, veh.t_min, veh.t_max)
        else:
            cmd = [0.0] * 4
        thr = [ti + (ci - ti) * dt / veh.tau_motor for ti, ci in zip(thr, cmd)]

        # ---- forces and moments
        R = rotation(phi, theta, psi)
        v_rel_w = [vel[j] - wind[j] for j in range(3)]
        v_rel_b = [sum(R[j][i] * v_rel_w[j] for j in range(3)) for i in range(3)]
        f_body = [-0.5 * RHO * veh.cda[i] * v_rel_b[i] * abs(v_rel_b[i]) for i in range(3)]
        for r in range(4):
            for axis, comp in enumerate(tvec[r]):
                f_body[axis] += thr[r] * comp
        f_world = [0.0, 0.0, 0.0]
        for j in range(3):
            f_world[j] += sum(R[j][i] * f_body[i] for i in range(3))
        f_tail = -0.5 * RHO * veh.tail_side_cda * v_rel_b[1] * abs(v_rel_b[1])
        n_tail = -veh.tail_arm * f_tail                 # side force behind the CG
        moments = [sum(mix[1][r] * thr[r] for r in range(4)),
                   sum(mix[2][r] * thr[r] for r in range(4)),
                   sum(mix[3][r] * thr[r] for r in range(4)) + n_tail]

        # ---- integrate (semi-implicit Euler)
        acc = [f_world[0] / m, f_world[1] / m, f_world[2] / m + g]
        for j in range(3):
            vel[j] += acc[j] * dt
        contact = pos[2] >= 0.0 and vel[2] >= 0.0
        if contact:
            if airborne and touchdown == 0.0:
                touchdown = vel[2]
            vel = [0.0, 0.0, 0.0]
            pos[2] = 0.0
            rate = [0.0, 0.0, 0.0]
            ang = [0.0, 0.0, ang[2]]
        else:
            airborne = airborne or h > 0.5
            p_, q_, r_ = rate
            dp = (moments[0] - (izz - iyy) * q_ * r_) / ixx
            dq = (moments[1] - (ixx - izz) * p_ * r_) / iyy
            dr = (moments[2] - (iyy - ixx) * p_ * q_) / izz
            rate = [p_ + dp * dt, q_ + dq * dt, r_ + dr * dt]
            p_, q_, r_ = rate
            cf, sf, tt = math.cos(phi), math.sin(phi), math.tan(theta)
            ang = [phi + (p_ + (q_ * sf + r_ * cf) * tt) * dt,
                   theta + (q_ * cf - r_ * sf) * dt,
                   psi + (q_ * sf + r_ * cf) / math.cos(theta) * dt]
        for j in range(3):
            pos[j] += vel[j] * dt

        # ---- metrics and log
        if airborne:
            max_tilt = max(max_tilt, math.degrees(math.acos(
                max(-1.0, min(1.0, math.cos(ang[0]) * math.cos(ang[1]))))))
            peak = max(peak, max(thr) / veh.t_max)
        if sc.gust[0] <= t <= sc.gust[1] + 2.0:
            gust_drift = max(gust_drift, abs(pos[1] - yr))
            gust_yaw = max(gust_yaw, abs(math.degrees(math.atan2(
                math.sin(psi_ref - ang[2]), math.cos(psi_ref - ang[2])))))
        if step % 10 == 0:
            res.t.append(t)
            res.pos.append((pos[0], pos[1], -pos[2]))
            res.vel.append(tuple(vel))
            res.att.append(tuple(math.degrees(a_) for a_ in ang))
            res.thrust.append(tuple(thr))
            res.ref.append((xr, yr, hr))
            res.wind.append(wind)

    gust_v = sc.gust[2]
    n_gust = veh.tail_arm * 0.5 * RHO * veh.tail_side_cda * gust_v**2
    res.metrics = dict(
        peak_thrust_frac=peak, max_tilt_deg=max_tilt, gust_drift_m=gust_drift,
        gust_yaw_deg=gust_yaw, weathervane_ratio=n_gust / veh.yaw_authority(),
        touchdown_speed=abs(touchdown), hover_thrust_frac=m * g / 4 / veh.t_max,
        yaw_authority_nm=veh.yaw_authority(), tail_yaw_moment_nm=n_gust,
        gust_speed=gust_v, heading_change_deg=abs(res.att[-1][2]),
        weathervane=k.weathervane)
    return res


def wind_envelope(cfg: Config = CONFIG, speeds=range(4, 16)) -> dict:
    """Strongest gust (m/s) that passes every hover check, from the side and from ahead."""
    out = {}
    for name, direction in (("crosswind", 90.0), ("headwind", 0.0)):
        best = 0.0
        for v in speeds:
            r = simulate(cfg, Scenario(gust=(9.0, 15.0, float(v)), gust_dir_deg=direction))
            if not r.passed:
                break
            best = float(v)
        out[name] = best
    return out
