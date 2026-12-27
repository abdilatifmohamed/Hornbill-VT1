"""Hornbill VT-1 CAD model (FreeCAD).

Run in the FreeCAD GUI (colours + images):   freecad.exe cad/build_freecad.py
or headless (geometry only):                 freecadcmd.exe cad/build_freecad.py

All main dimensions and positions come from the hornbill package (design.py), so
the model always matches the analysis. Outputs:
    cad/Hornbill_VT1.FCStd, cad/Hornbill_VT1.step
    build/meshes/*.stl, build/parts.json      (for the Blender scene)
    images/{hero,iso,side,top,front,bottom}.png  (GUI only)
Axes: x aft from the nose tip, y to starboard, z up. Units mm.
"""
import json
import math
import os
import sys

import FreeCAD as App
import Part

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from hornbill import paths  # noqa: E402
from hornbill.design import size  # noqa: E402

AUTHOR = "Abdilatif Mohamednor Mohamed"


def set_step_author(path):
    """FreeCAD writes a placeholder author into the STEP header; put the real one in."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    head, sep, body = text.partition("ENDSEC;")
    head = head.replace("('Author')", "('%s')" % AUTHOR, 1)
    with open(path, "w", encoding="utf-8") as f:
        f.write(head + sep + body)

D = size()
C = D.cfg
V = App.Vector

# fuselage stations: x, width, height, z of centre (tail swept up for prop ground clearance)
FUSE = [(0, 8, 7, -2), (12, 46, 40, -3), (35, 82, 72, -4), (80, 116, 104, -3),
        (170, 140, 126, 0), (330, 150, 140, 4), (560, 150, 138, 6), (760, 128, 112, 12),
        (950, 86, 74, 26), (1100, 50, 44, 40), (1150, 42, 38, 42)]
X_NOSE_SPLIT = 35.0
Y_TIP_ACCENT = 1000.0
AILERON = (560.0, 990.0, 0.75)          # y from, y to, hinge at chord fraction
RUDDERVATOR_HINGE = 0.68
Z_FOOT = -165.0
X_GNSS = 820.0
X_FC = 640.0

# colours
WHITE, LIGHT = (0.94, 0.94, 0.96), (0.80, 0.81, 0.84)
ORANGE = (1.0, 0.42, 0.05)
CARBON, METAL = (0.12, 0.12, 0.13), (0.62, 0.64, 0.67)
BLACK, GLASS = (0.04, 0.04, 0.04), (0.20, 0.32, 0.45)
RED, GREEN = (0.85, 0.05, 0.05), (0.05, 0.75, 0.15)


# ---------------------------------------------------------------- geometry helpers
def naca4(code, n=45):
    m, p, t = int(code[0]) / 100, int(code[1]) / 10, int(code[2:]) / 100
    up, lo = [], []
    for i in range(n + 1):
        x = (1 - math.cos(math.pi * i / n)) / 2
        yt = 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2
                      + 0.2843 * x**3 - 0.1015 * x**4)
        if m == 0:
            yc, dy = 0.0, 0.0
        elif x < p:
            yc, dy = m / p**2 * (2 * p * x - x**2), 2 * m / p**2 * (p - x)
        else:
            yc = m / (1 - p)**2 * ((1 - 2 * p) + 2 * p * x - x**2)
            dy = 2 * m / (1 - p)**2 * (p - x)
        th = math.atan(dy)
        up.append((x - yt * math.sin(th), yc + yt * math.cos(th)))
        lo.append((x + yt * math.sin(th), yc - yt * math.cos(th)))
    return up[::-1] + lo[1:]


def section(code, chord, x_le, y, z, twist_deg=0.0):
    """Airfoil wire in the x-z plane at span station y, twisted about the quarter chord."""
    tw = math.radians(twist_deg)
    pts = []
    for xa, za in naca4(code):
        dx, dz = (xa - 0.25) * chord, za * chord
        pts.append(V(x_le + 0.25 * chord + dx * math.cos(tw) + dz * math.sin(tw),
                     y, z + dz * math.cos(tw) - dx * math.sin(tw)))
    bs = Part.BSplineCurve()
    bs.interpolate(pts)
    edges = [bs.toShape()]
    if (pts[0] - pts[-1]).Length > 1e-6:
        edges.append(Part.LineSegment(pts[-1], pts[0]).toShape())
    return Part.Wire(edges)


def ellipse_wire(c, a_vec, b_vec):
    if a_vec.Length < b_vec.Length:
        a_vec, b_vec = b_vec, a_vec
    return Part.Wire([Part.Ellipse(c + a_vec, c + b_vec, c).toShape()])


def loft(wires, ruled=False):
    return Part.makeLoft(wires, True, ruled)


def mirror_y(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


def cyl(r, h, base, axis):
    return Part.makeCylinder(r, h, base, axis)


def ellipsoid(c, a, b, h):
    m = App.Matrix()
    m.scale(a, b, h)
    s = Part.makeSphere(1.0).transformGeometry(m)
    s.translate(c)
    return s


def plan_prism(pts_xy, z0=-400.0, h=800.0):
    """Vertical prism over a polygon in the x-y plane (used to split surfaces)."""
    poly = Part.makePolygon([V(x, y, z0) for x, y in pts_xy] + [V(pts_xy[0][0], pts_xy[0][1], z0)])
    return Part.Face(poly).extrude(V(0, 0, h))


def split(shape, tool):
    return shape.cut(tool), shape.common(tool)


def fuselage_top(x):
    """z of the fuselage top at station x (linear between stations)."""
    for (x0, _, h0, z0), (x1, _, h1, z1) in zip(FUSE, FUSE[1:]):
        if x0 <= x <= x1:
            f = (x - x0) / (x1 - x0)
            return (z0 + h0 / 2) * (1 - f) + (z1 + h1 / 2) * f
    raise ValueError(x)


def propeller(diameter, ccw=True, spinner_up=True, n_blades=2):
    """Propeller about +z. A CCW prop (seen from +z) lifts along +z; the CW prop is
    its mirror image, as real counter-rotating pairs are."""
    R = diameter / 2
    stations = [(18, 26, 4.5, 28), (0.35 * R, 34, 4.0, 22), (0.7 * R, 28, 3.0, 15),
                (0.97 * R, 12, 1.6, 11)]
    wires = []
    for r, chord, thick, pitch in stations:
        ph = math.radians(pitch)
        c = V(r, 0, 0)
        wires.append(ellipse_wire(c, V(0, chord / 2 * math.cos(ph), chord / 2 * math.sin(ph)),
                                  V(0, -thick / 2 * math.sin(ph), thick / 2 * math.cos(ph))))
    blade = loft(wires)
    shape = cyl(16, 14, V(0, 0, -7), V(0, 0, 1))
    for k in range(n_blades):
        b = blade.copy()
        b.rotate(V(0, 0, 0), V(0, 0, 1), 360.0 * k / n_blades)
        shape = shape.fuse(b)
    if not ccw:
        shape = mirror_y(shape)
    sz = 1 if spinner_up else -1
    cone = Part.makeCone(16, 3, 14, V(0, 0, 7 * sz), V(0, 0, sz))
    return shape.fuse(cone).removeSplitter()


# ---------------------------------------------------------------- airframe
def fuselage_solid():
    return loft([ellipse_wire(V(x, 0, zc), V(0, w / 2, 0), V(0, 0, h / 2))
                 for x, w, h, zc in FUSE])


def fuselage():
    wires = [ellipse_wire(V(x, 0, zc), V(0, w / 2, 0), V(0, 0, h / 2)) for x, w, h, zc in FUSE]
    k = next(i for i, s in enumerate(FUSE) if s[0] == X_NOSE_SPLIT)
    nose, body = loft(wires[:k + 1]), loft(wires[k:])
    body = body.cut(Part.makeBox(110, 76, 60, V(C.camera.x - 55, -38, -110)))  # camera bay
    body, hatch = split(body, Part.makeBox(250, 104, 80, V(D.x_battery - 125, -52, 40)))
    return nose, body, hatch


def wing():
    w = C.wing
    half = w.span / 2

    def at(y):
        return section(w.airfoil, D.wing_chord(y), D.wing_le(y), y,
                       w.z + abs(y) * math.tan(math.radians(w.dihedral_deg)),
                       w.incidence_deg + w.washout_deg * abs(y) / half)

    main = loft([at(0.0), at(Y_TIP_ACCENT)])
    tip = loft([at(Y_TIP_ACCENT), at(half - 15), at(half)])
    y0, y1, h = AILERON
    tool = plan_prism([(D.wing_le(y0) + h * D.wing_chord(y0), y0),
                       (D.wing_le(y1) + h * D.wing_chord(y1), y1),
                       (D.wing_le(y1) + D.wing_chord(y1) + 30, y1),
                       (D.wing_le(y0) + D.wing_chord(y0) + 30, y0)])
    main, ail = split(main, tool)
    return (main.fuse(mirror_y(main)).removeSplitter(), tip.fuse(mirror_y(tip)),
            ail.fuse(mirror_y(ail)))


def booms():
    b, w = C.booms, C.wing
    parts = []
    z_wing = w.z + b.y * math.tan(math.radians(w.dihedral_deg))
    for s in (1, -1):
        y = s * b.y
        parts.append(cyl(b.radius, D.x_boom_end - b.x_start, V(b.x_start, y, b.z), V(1, 0, 0)))
        parts.append(Part.makeSphere(b.radius, V(b.x_start, y, b.z)))
        x_le, c = D.wing_le(y), D.wing_chord(y)                   # streamlined pylon
        parts.append(ellipsoid(V(x_le + 0.42 * c, y, (b.z + z_wing) / 2),
                               0.48 * c, b.radius * 1.05, (z_wing - b.z) / 2 + 10))
    return parts[0].fuse(parts[1:]).removeSplitter()


def tail():
    t, b = C.tail, C.booms
    z_apex = b.z + b.y * math.tan(math.radians(t.angle_deg))
    dle = (t.root_chord - t.tip_chord) / 2
    root = section(t.airfoil, t.root_chord, t.x_le, b.y, b.z)
    apex = section(t.airfoil, t.tip_chord, t.x_le + dle, 0.0, z_apex)
    panel = loft([apex, root], ruled=True)
    h = RUDDERVATOR_HINGE
    y0, y1 = 20.0, b.y - 25.0

    def le(y):
        return t.x_le + dle * (1 - y / b.y)

    def ch(y):
        return t.tip_chord + (t.root_chord - t.tip_chord) * y / b.y

    tool = plan_prism([(le(y0) + h * ch(y0), y0), (le(y1) + h * ch(y1), y1),
                       (le(y1) + ch(y1) + 30, y1), (le(y0) + ch(y0) + 30, y0)])
    panel, surf = split(panel, tool)
    return panel.fuse(mirror_y(panel)).removeSplitter(), surf.fuse(mirror_y(surf))


# ---------------------------------------------------------------- propulsion
def lift_unit(rotor):
    """Canted lift motor + rotor. Returns motor, rotor, pivot, thrust axis."""
    b = C.booms
    x, y = rotor.x, rotor.y
    z0 = b.z + b.radius - 2
    base = V(x, y, z0)
    mount = Part.makeBox(46, 46, 6, V(x - 23, y - 23, z0))
    motor = mount.fuse(cyl(24, 18, V(x, y, z0 + 6), V(0, 0, 1))).removeSplitter()
    bell = cyl(25, 14, V(x, y, z0 + 24), V(0, 0, 1)).fuse(cyl(9, 6, V(x, y, z0 + 38), V(0, 0, 1)))
    prop = propeller(C.propulsion.d_lift_prop, ccw=rotor.ccw)
    prop.translate(V(x, y, z0 + 52))
    spinning = prop.fuse(bell).removeSplitter()
    axis = V(*D.rotor_axis(rotor))
    rot = App.Rotation(V(0, 0, 1), axis)
    placement = App.Placement(V(0, 0, 0), rot, base)
    motor = _rotated(motor, placement)
    spinning = _rotated(spinning, placement)
    pivot = base + rot.multVec(V(0, 0, 52))
    return motor, spinning, pivot, axis


def _rotated(shape, placement):
    s = shape.copy()
    s.Placement = placement.multiply(s.Placement)
    return s


def pusher_unit():
    x0, zc = FUSE[-1][0], FUSE[-1][3]
    motor = cyl(20, 22, V(x0 - 4, 0, zc), V(1, 0, 0))
    bell = cyl(21, 14, V(x0 + 18, 0, zc), V(1, 0, 0)).fuse(cyl(8, 8, V(x0 + 32, 0, zc), V(1, 0, 0)))
    # pusher: thrust forward (-x), spinner pointing aft
    prop = propeller(C.propulsion.d_push_prop, ccw=True, spinner_up=False)
    prop.rotate(V(0, 0, 0), V(0, 1, 0), -90)
    prop.translate(V(x0 + 50, 0, zc))
    return motor, prop.fuse(bell).removeSplitter(), V(x0 + 50, 0, zc), V(-1, 0, 0)


# ---------------------------------------------------------------- payload and systems
def camera():
    """Generic 24 MP APS-C mapping camera, nadir, 20 mm lens (no brand)."""
    x = C.camera.x
    body = Part.makeBox(120, 68, 44, V(x - 60, -34, -12))
    grip = Part.makeBox(30, 68, 14, V(x + 30, -34, 32))
    lens = cyl(29, 34, V(x, 0, -12), V(0, 0, -1))
    ring = cyl(31, 5, V(x, 0, -41), V(0, 0, -1))
    glass = cyl(24, 1.0, V(x, 0, -47), V(0, 0, 1))
    window = fuselage_solid().common(Part.makeBox(106, 72, 3, V(x - 53, -36, -62)))
    return body.fuse([grip, ring]).removeSplitter(), lens, glass, window


def internals():
    batt = Part.makeBox(215, 105, 72, V(D.x_battery - 107.5, -52.5, -32))
    fc = Part.makeBox(100, 70, 30, V(X_FC - 50, -35, -10))
    return batt, fc


def gnss_antenna():
    """Low-profile RTK/PPK survey GNSS antenna on the spine (centimetre geotagging)."""
    z = fuselage_top(X_GNSS) - 3
    base = cyl(36, 6, V(X_GNSS, 0, z), V(0, 0, 1))
    dome = ellipsoid(V(X_GNSS, 0, z + 6), 34, 34, 20).common(
        Part.makeBox(80, 80, 30, V(X_GNSS - 40, -40, z + 6)))
    return base.fuse(dome).removeSplitter()


def antennas_and_pitot():
    """Swept telemetry blade under the belly and a pitot-static probe on the left wing."""
    x0, z_b = 930.0, 26 - 37 + 2
    pts = [V(x0, 0, z_b), V(x0 + 70, 0, z_b), V(x0 + 70, 0, z_b - 12), V(x0 + 40, 0, z_b - 48),
           V(x0 + 22, 0, z_b - 48)]
    blade = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 3, 0))
    blade.translate(V(0, -1.5, 0))
    try:
        blade = blade.makeFillet(1.2, blade.Edges)
    except Part.OCCError:
        pass                                    # sharp edges if the fillet fails
    w = C.wing
    zp = w.z + 700 * math.tan(math.radians(w.dihedral_deg)) - 6
    pitot = cyl(3, 140, V(D.wing_le(700) - 120, -700, zp), V(1, 0, 0))
    tip = Part.makeCone(1.5, 3, 12, V(D.wing_le(700) - 132, -700, zp), V(1, 0, 0))
    return blade.fuse([pitot, tip]).removeSplitter()


def nav_light(side):
    """Wing-tip navigation light: red to port (y < 0), green to starboard."""
    w = C.wing
    y = side * (w.span / 2 - 4)
    z = w.z + abs(y) * math.tan(math.radians(w.dihedral_deg)) + 2
    return ellipsoid(V(D.wing_le(y) + 0.3 * D.wing_chord(y), y, z), 14, 6, 6)


def landing_legs():
    parts = []
    b = C.booms
    for s in (1, -1):
        y = s * b.y
        for x in (D.x_motor_front + 70, D.x_motor_rear - 70):
            parts.append(cyl(7, b.z - Z_FOOT, V(x, y, Z_FOOT), V(0, 0, 1)))
            parts.append(cyl(9, 140, V(x - 70, y, Z_FOOT), V(1, 0, 0)))
            parts += [Part.makeSphere(9, V(x - 70, y, Z_FOOT)),
                      Part.makeSphere(9, V(x + 70, y, Z_FOOT))]
    return parts[0].fuse(parts[1:]).removeSplitter()


# ---------------------------------------------------------------- document
def build():
    doc = App.newDocument("Hornbill_VT1")
    doc.CreatedBy = doc.LastModifiedBy = AUTHOR
    doc.License = "MIT"
    doc.LicenseURL = "https://opensource.org/licenses/MIT"
    doc.Comment = "Hornbill VT-1 quad-plane VTOL survey UAV (concept), built by cad/build_freecad.py"
    groups, parts = {}, []

    def add(name, shape, colour, group, shininess=0.4, transparency=0, visible=True,
            pivot=None, axis=None, spin=0, emissive=False):
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        if group not in groups:
            groups[group] = doc.addObject("App::DocumentObjectGroup", group)
        groups[group].addObject(obj)
        if App.GuiUp:
            vo = obj.ViewObject
            vo.ShapeColor = colour
            vo.Transparency = transparency
            vo.Deviation = 0.05
            vo.AngularDeflection = 8.0
            vo.Visibility = visible
            try:
                mat = vo.ShapeAppearance[0]
                mat.Shininess = shininess
                vo.ShapeAppearance = (mat,)
            except Exception:
                pass
        parts.append(dict(name=name, group=group, colour=colour, shininess=shininess,
                          transparency=transparency, visible=visible, emissive=emissive,
                          pivot=None if pivot is None else [pivot.x, pivot.y, pivot.z],
                          axis=None if axis is None else [axis.x, axis.y, axis.z], spin=spin))
        return obj

    nose, body, hatch = fuselage()
    add("Fuselage", body, WHITE, "Airframe")
    add("NoseCone", nose, ORANGE, "Airframe")
    add("BatteryHatch", hatch, LIGHT, "Airframe")
    main, tips, ail = wing()
    add("Wing", main, WHITE, "Airframe")
    add("WingTips", tips, ORANGE, "Airframe")
    add("Ailerons", ail, LIGHT, "Airframe")
    add("BoomsAndPylons", booms(), CARBON, "Airframe", 0.7)
    fixed, surf = tail()
    add("InvertedVTail", fixed, WHITE, "Airframe")
    add("Ruddervators", surf, LIGHT, "Airframe")

    for rotor in D.rotors:
        motor, spinning, piv, ax = lift_unit(rotor)
        add(f"LiftMotor{rotor.name}", motor, METAL, "Propulsion", 0.8)
        add(f"LiftRotor{rotor.name}", spinning, BLACK, "Propulsion", pivot=piv, axis=ax,
            spin=1 if rotor.ccw else -1)
    motor, spinning, piv, ax = pusher_unit()
    add("PusherMotor", motor, METAL, "Propulsion", 0.8)
    add("PusherRotor", spinning, BLACK, "Propulsion", pivot=piv, axis=ax, spin=1)

    body_c, lens, glass, window = camera()
    add("MappingCamera", body_c, CARBON, "Payload", 0.5)
    add("CameraLens", lens, BLACK, "Payload", 0.6)
    add("LensGlass", glass, GLASS, "Payload", 0.95)
    add("CameraWindow", window, GLASS, "Payload", 0.95, transparency=70)
    batt, fc = internals()
    add("Battery6S5P", batt, (0.15, 0.35, 0.75), "Internals", visible=False)
    add("FlightController", fc, (0.10, 0.45, 0.20), "Internals", visible=False)
    add("GNSSAntenna", gnss_antenna(), LIGHT, "Systems", 0.5)
    add("AntennaAndPitot", antennas_and_pitot(), CARBON, "Systems", 0.6)
    add("NavLightPort", nav_light(-1), RED, "Systems", 0.9, emissive=True)
    add("NavLightStarboard", nav_light(1), GREEN, "Systems", 0.9, emissive=True)
    add("LandingLegs", landing_legs(), CARBON, "Systems", 0.7)

    doc.recompute()
    return doc, parts


def save_outputs(doc, parts):
    os.makedirs(paths.CAD, exist_ok=True)
    doc.saveAs(str(paths.CAD / "Hornbill_VT1.FCStd"))
    objs = [o for o in doc.Objects if o.TypeId == "Part::Feature"]
    step = str(paths.CAD / "Hornbill_VT1.step")
    try:
        import ImportGui
        ImportGui.export(objs, step)
        set_step_author(step)
    except Exception:
        import Import
        Import.export(objs, step)
    import MeshPart
    os.makedirs(paths.MESHES, exist_ok=True)
    for o in objs:
        mesh = MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=0.15,
                                      AngularDeflection=math.radians(8), Relative=False)
        mesh.write(str(paths.MESHES / (o.Name + ".stl")))
    with open(paths.PARTS_JSON, "w") as f:
        json.dump(dict(units="mm", axes="x aft, y starboard, z up",
                       note="axis = thrust direction; spin +1 = right-handed about axis",
                       parts=parts, cg=[D.x_cg, 0.0, D.z_cg], z_ground=Z_FOOT - 9), f, indent=1)


def save_views():
    import FreeCADGui as Gui
    view = Gui.ActiveDocument.ActiveView
    os.makedirs(paths.IMAGES, exist_ok=True)
    # FreeCAD "Front" looks along +y (our side view); "Left" looks along +x (nose on)
    shots = [("iso", view.viewIsometric), ("side", view.viewFront),
             ("top", view.viewTop), ("front", view.viewLeft), ("bottom", view.viewBottom)]
    for name, setter in shots:
        setter()
        view.fitAll()
        Gui.updateGui()
        view.saveImage(str(paths.IMAGES / f"{name}.png"), 2400, 1500, "Current")
    rot = App.Rotation(V(0, 0, 1), -125).multiply(App.Rotation(V(1, 0, 0), 62))
    view.setCameraOrientation(rot.Q)
    view.fitAll()
    Gui.updateGui()
    view.saveImage(str(paths.IMAGES / "hero.png"), 2400, 1500, "Current")


doc, parts = build()
save_outputs(doc, parts)
if App.GuiUp:
    save_views()
print("HORNBILL_DONE")
