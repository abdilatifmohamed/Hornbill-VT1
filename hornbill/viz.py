"""Real-time view of the 6-DOF hover simulation.

Left: the aircraft in 3D (fuselage, wing, booms, inverted-V tail, lift rotors coloured
by thrust), its ground shadow, the flown trail, the reference point and the wind.
Right: live time histories of attitude, position against reference, rotor thrust and wind.

    python -m hornbill live              opens a window and plays the flight
    python -m hornbill animate           writes images/hover_live.gif

The idea of a live 3D vehicle next to a grid of live state plots follows common
quadrotor teaching codes (AE450 lecture 10, PythonRobotics drone_3d); this module
is written from scratch for the Hornbill geometry and hover model.
"""
import math

from .design import Design, size
from .hover import HoverResult, rotation, simulate

AIR = "#1f4e79"
REF = "#d62728"


# ------------------------------------------------------------------ geometry
def outline(d: Design):
    """Wireframe of the aircraft in body axes FRD [m] about the CG.

    Returns (lines, rotors): lines is a list of point lists, rotors a list of
    (centre, radius) for the lift rotors in Design.rotors order."""
    c = d.cfg

    def body(x, y, z):            # model mm (x aft, y stbd, z up) -> body FRD m
        return ((d.x_cg - x) / 1e3, y / 1e3, -(z - d.z_cg) / 1e3)

    lines = []
    half = c.wing.span / 2
    zw = c.wing.z
    wing = [body(d.wing_le(y), y, zw) for y in (-half, 0.0, half)]
    wing += [body(d.wing_le(y) + d.wing_chord(y), y, zw) for y in (half, 0.0, -half)]
    lines.append(wing + [wing[0]])

    w2 = c.fuselage.width / 2
    for y in (-w2, w2):
        lines.append([body(0.0, y, d.z_cg), body(c.fuselage.length, y, d.z_cg)])
    lines.append([body(0.0, -w2, d.z_cg), body(0.0, w2, d.z_cg)])

    yb, zb = c.booms.y, c.booms.z
    for y in (-yb, yb):
        lines.append([body(c.booms.x_start, y, zb), body(d.x_boom_end, y, zb)])

    t = c.tail
    apex = zb + yb * math.tan(math.radians(t.angle_deg))
    lines.append([body(t.x_le, -yb, zb), body(t.x_le, 0.0, apex), body(t.x_le, yb, zb)])
    xt = t.x_le + t.root_chord
    lines.append([body(xt, -yb, zb), body(xt, 0.0, apex), body(xt, yb, zb)])

    rad = c.propulsion.d_lift_prop / 2
    rotors = [(body(r.x, r.y, zb + 60.0), rad / 1e3) for r in d.rotors]
    return lines, rotors


def circle(centre, radius, n=24):
    cx, cy, cz = centre
    return [(cx + radius * math.cos(a), cy + radius * math.sin(a), cz)
            for a in (2 * math.pi * k / n for k in range(n + 1))]


def to_world(points, att_deg, pos):
    """Body FRD points -> plot axes (east, north, up) for attitude [deg] and pos (x, y, h)."""
    R = rotation(*(math.radians(a) for a in att_deg))
    out = []
    for p in points:
        n = sum(R[0][k] * p[k] for k in range(3)) + pos[0]
        e = sum(R[1][k] * p[k] for k in range(3)) + pos[1]
        dwn = sum(R[2][k] * p[k] for k in range(3)) - pos[2]
        out.append((e, n, -dwn))
    return out


def _xyz(points):
    return [p[0] for p in points], [p[1] for p in points], [p[2] for p in points]


# ------------------------------------------------------------------ live figure
class LiveView:
    """Figure and per-frame update for one HoverResult."""

    def __init__(self, r: HoverResult, d: Design = None, fps: float = 20.0,
                 speed: float = 1.0):
        import matplotlib.pyplot as plt
        from matplotlib import cm

        self.r, self.d = r, d or size()
        self.lines_b, self.rotors_b = outline(self.d)
        self.cmap = cm.get_cmap("plasma") if hasattr(cm, "get_cmap") else plt.colormaps["plasma"]
        step = speed / fps
        self.frames, k = [], 0
        tt = 0.0
        while tt <= r.t[-1]:
            while k < len(r.t) - 1 and r.t[k] < tt:
                k += 1
            self.frames.append(k)
            tt += step

        self.fig = plt.figure(figsize=(15, 8))
        gs = self.fig.add_gridspec(3, 4, width_ratios=(1.3, 1.3, 1, 1), hspace=0.45,
                                   wspace=0.35, left=0.02, right=0.98, top=0.93, bottom=0.07)
        self.ax3 = self.fig.add_subplot(gs[:, :2], projection="3d")
        self._setup_3d()
        self.ax = [self.fig.add_subplot(gs[i, 2 + j]) for i in range(3) for j in range(2)]
        self._setup_plots()
        self.fig.suptitle("Hornbill VT-1 hover simulation (6-DOF, cascaded PID, gust + turbulence)")

    # .............................................................. 3D panel
    def _setup_3d(self):
        a, r = self.ax3, self.r
        xs = [p[1] for p in r.pos] + [p[1] for p in r.ref]
        ns = [p[0] for p in r.pos] + [p[0] for p in r.ref]
        hmax = max(p[2] for p in r.pos)
        cx, cy = (min(xs) + max(xs)) / 2, (min(ns) + max(ns)) / 2
        half = max(max(xs) - min(xs), max(ns) - min(ns), hmax, 3.0) / 2 + 1.5
        a.set_xlim(cx - half, cx + half)
        a.set_ylim(cy - half, cy + half)
        a.set_zlim(0, 2 * half)
        a.set_xlabel("east [m]")
        a.set_ylabel("north [m]")
        a.set_zlabel("height [m]")
        a.view_init(elev=22, azim=-58)
        self.body = [a.plot([], [], [], c=AIR, lw=2)[0] for _ in self.lines_b]
        self.discs = [a.plot([], [], [], lw=2.5)[0] for _ in self.rotors_b]
        self.shadow = [a.plot([], [], [], c="0.55", lw=1)[0] for _ in self.lines_b]
        self.trail = a.plot([], [], [], c="tab:blue", lw=1, alpha=0.7)[0]
        self.refpt = a.plot([], [], [], "x", c=REF, ms=8)[0]
        self.wind = None
        self.clock = a.text2D(0.02, 0.95, "", transform=a.transAxes)
        a.plot([cx - half, cx + half], [0, 0], [0, 0], c="0.85", lw=0.5)
        pad = circle((0.0, 0.0, 0.0), 1.0, 40)
        a.plot(*_xyz(pad), c="0.6", lw=1)

    def _draw_3d(self, k):
        r, a = self.r, self.ax3
        att, pos = r.att[k], r.pos[k]
        for ln, sh, pts in zip(self.body, self.shadow, self.lines_b):
            w = to_world(pts, att, pos)
            ln.set_data_3d(*_xyz(w))
            sh.set_data_3d([p[0] for p in w], [p[1] for p in w], [0.0] * len(w))
        tmax = r.vehicle.t_max
        for i, (disc, (c, rad)) in enumerate(zip(self.discs, self.rotors_b)):
            disc.set_data_3d(*_xyz(to_world(circle(c, rad), att, pos)))
            disc.set_color(self.cmap(min(r.thrust[k][i] / tmax, 1.0)))
        k0 = max(0, k - 4000)
        self.trail.set_data_3d([p[1] for p in r.pos[k0:k + 1]], [p[0] for p in r.pos[k0:k + 1]],
                               [p[2] for p in r.pos[k0:k + 1]])
        rx, ry, rh = r.ref[k]
        self.refpt.set_data_3d([ry], [rx], [rh])
        if self.wind is not None:
            self.wind.remove()
        wn, we = r.wind[k][0], r.wind[k][1]
        x0, y0 = a.get_xlim()[0] + 0.8, a.get_ylim()[1] - 0.8
        z0 = a.get_zlim()[1] * 0.85
        self.wind = a.quiver(x0, y0, z0, we * 0.25, wn * 0.25, 0.0, color="tab:green")
        spd = math.hypot(wn, we)
        self.clock.set_text(f"t = {r.t[k]:5.1f} s   wind {spd:4.1f} m/s")

    # .............................................................. 2D panels
    def _setup_plots(self):
        r, ax = self.r, self.ax
        t = r.t
        spec = [("roll / pitch [deg]", ("roll", "pitch")), ("yaw [deg]", ("yaw",)),
                ("x north [m]", ("x", "x ref")), ("height [m]", ("h", "h ref")),
                ("rotor thrust [N]", r.vehicle.rotor_names), ("wind [m/s]", ("speed",))]
        data = [[[a[0] for a in r.att], [a[1] for a in r.att]],
                [[a[2] for a in r.att]],
                [[p[0] for p in r.pos], [p[0] for p in r.ref]],
                [[p[2] for p in r.pos], [p[2] for p in r.ref]],
                [[th[i] for th in r.thrust] for i in range(4)],
                [[math.hypot(w[0], w[1]) for w in r.wind]]]
        self.series, self.traces = data, []
        for a, (lab, names), ys in zip(ax, spec, data):
            lo = min(min(y) for y in ys)
            hi = max(max(y) for y in ys)
            m = 0.08 * (hi - lo or 1.0)
            a.set_xlim(0, t[-1])
            a.set_ylim(lo - m, hi + m)
            a.set_title(lab, fontsize=9)
            a.grid(alpha=0.3)
            a.tick_params(labelsize=8)
            tr = []
            for name in names:
                style = dict(ls="--", c=REF, lw=1) if "ref" in name else dict(lw=1.2)
                tr.append(a.plot([], [], label=name, **style)[0])
            if len(names) > 1:
                a.legend(fontsize=7, loc="upper right", ncol=2)
            self.traces.append(tr)
        ax[4].axhline(r.vehicle.t_max, c="r", lw=0.8, ls=":")
        for a in ax[4:]:
            a.set_xlabel("time [s]", fontsize=8)

    def _draw_plots(self, k):
        t = self.r.t[:k + 1]
        for tr, ys in zip(self.traces, self.series):
            for line, y in zip(tr, ys):
                line.set_data(t, y[:k + 1])

    def update(self, n):
        k = self.frames[n]
        self._draw_3d(k)
        self._draw_plots(k)
        return []

    def animation(self, fps=20.0):
        from matplotlib.animation import FuncAnimation
        return FuncAnimation(self.fig, self.update, frames=len(self.frames),
                             interval=1000.0 / fps, blit=False, repeat=False)


# ------------------------------------------------------------------ entry points
def live(r: HoverResult = None, speed: float = 1.0, fps: float = 20.0) -> None:
    """Open a window and play the flight in (scaled) real time."""
    import matplotlib.pyplot as plt
    view = LiveView(r or simulate(), fps=fps, speed=speed)
    anim = view.animation(fps)          # keep a reference while the window is open
    plt.show()
    return anim


def save_animation(path, r: HoverResult = None, speed: float = 2.0, fps: float = 15.0,
                   dpi: int = 80) -> None:
    """Write the live view to a GIF (Pillow) or MP4 (needs ffmpeg) file."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.animation import PillowWriter
    view = LiveView(r or simulate(), fps=fps, speed=speed)
    path.parent.mkdir(parents=True, exist_ok=True)
    view.animation(fps).save(str(path), writer=PillowWriter(fps=fps), dpi=dpi)
