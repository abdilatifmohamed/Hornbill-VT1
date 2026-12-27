"""Hornbill VT-1 flight animation and stills in Blender (Eevee).

Builds the scene from the FreeCAD export (build/meshes/*.stl + build/parts.json) and
flies it along the simulated mission (build/trajectory.csv from `python -m hornbill`):
  segment A: vertical take-off, transition and the start of the climb,
  segment B: descent, back-transition and vertical landing on the same pad.
Rotor speeds follow the simulated thrust; the lift rotors park fore-aft in cruise.

Run (from the project folder):
  blender -b -P blender/animate.py -- --test     3 test frames + timing
  blender -b -P blender/animate.py -- --frame 316   one frame -> render/test_0316.png
  blender -b -P blender/animate.py -- --stills   still images -> render/
  blender -b -P blender/animate.py -- --frames   animation frames -> render/frames/
  blender -b -P blender/animate.py -- --encode   frames -> render/hornbill_flight.mp4
Options: --res 1920x1080   --speed 2.2 (sim seconds per film second)
The scene is also saved as build/Hornbill_VT1_scene.blend for the Blender GUI.
"""
import bisect
import csv
import json
import math
import os
import random
import sys
import time

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from hornbill import paths                      # noqa: E402
from hornbill.design import size                # noqa: E402
from hornbill.mission import MissionModel       # noqa: E402

DESIGN = size()
MODEL = MissionModel(DESIGN)                    # constants for the pitch attitude
CFG = DESIGN.cfg
RENDER = str(paths.RENDER)

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def arg(name, default):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


FPS = 24
SPEED = float(arg("--speed", "2.2"))
RES = tuple(int(v) for v in arg("--res", "1920x1080").split("x"))
SPIN_DEG_PER_FRAME = 57.0       # displayed blade step at full speed (strobe-free)
LIFT_RPM_REF = 5600.0
PUSH_RPM_MAX = 7000.0
FRAME_WIDTH_M = 7.5            # visible width at the aircraft (span 2.2 m)


# ------------------------------------------------------------------ helpers
def lin(c):
    """sRGB colour -> linear for the shader."""
    return tuple(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in c)


def principled(name, colour, rough=0.4, metal=0.0, alpha=1.0, coat=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*lin(colour), 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Alpha"].default_value = alpha
    if coat and "Coat Weight" in b.inputs:
        b.inputs["Coat Weight"].default_value = coat
    if alpha < 1:
        m.surface_render_method = "BLENDED"
    return m


def clean_mesh(obj, scale, offset):
    me = obj.data
    me.transform(Matrix.Translation(-offset))
    me.transform(Matrix.Scale(scale, 4))
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(35))


def import_stl(path):
    bpy.ops.wm.stl_import(filepath=path, forward_axis="Y", up_axis="Z")
    return bpy.context.selected_objects[0]


def link(obj, coll):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    coll.objects.link(obj)


# ------------------------------------------------------------------ scene
def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    prefs = bpy.context.preferences.edit
    prefs.keyframe_new_interpolation_type = "LINEAR"


def aircraft(coll):
    data = json.load(open(paths.PARTS_JSON))
    cg = Vector(data["cg"])
    root = bpy.data.objects.new("Hornbill", None)
    coll.objects.link(root)
    root.rotation_mode = "XYZ"
    rotors = {}
    for p in data["parts"]:
        if not p["visible"]:
            continue
        obj = import_stl(str(paths.MESHES / (p["name"] + ".stl")))
        obj.name = p["name"]
        link(obj, coll)
        pivot = Vector(p["pivot"]) if p["pivot"] else cg
        clean_mesh(obj, 1e-3, pivot)
        obj.parent = root
        obj.location = (pivot - cg) * 1e-3
        col = p["colour"]
        if p.get("emissive"):
            mat = principled(p["name"], col, rough=0.2)
            b = mat.node_tree.nodes["Principled BSDF"]
            b.inputs["Emission Color"].default_value = (*lin(col), 1)
            b.inputs["Emission Strength"].default_value = 6.0
        elif p["transparency"]:
            mat = principled(p["name"], col, rough=0.05, alpha=1 - p["transparency"] / 100)
        elif col[0] < 0.2 and p["group"] in ("Airframe", "Systems"):
            mat = principled(p["name"], col, rough=0.3, coat=0.6)        # carbon
        elif p["name"] == "LensGlass":
            mat = principled(p["name"], (0.02, 0.03, 0.05), rough=0.02, coat=1.0)
        elif "Motor" in p["name"]:
            mat = principled(p["name"], col, rough=0.25, metal=0.9)
        else:
            mat = principled(p["name"], col, rough=0.35, coat=0.3)
        obj.data.materials.append(mat)
        if p["axis"]:
            obj.rotation_mode = "AXIS_ANGLE"
            rotors[p["name"]] = dict(obj=obj, axis=p["axis"], pivot=pivot,
                                     spin=p.get("spin", 1), lift="Lift" in p["name"])
            disc = blur_disc(p, coll)
            disc.parent = obj
            rotors[p["name"]]["disc"] = disc
    z_up = (cg.z - data["z_ground"]) * 1e-3          # CG height above the feet
    return root, rotors, z_up


def blur_disc(p, coll):
    """Thin transparent disc that shows the blur of a fast propeller."""
    lift = "Lift" in p["name"]
    prop = CFG.propulsion
    r = (prop.d_lift_prop if lift else prop.d_push_prop) / 2e3
    bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=r, depth=0.0015)
    d = bpy.context.active_object
    d.name = p["name"] + "_blur"
    link(d, coll)
    # align the disc normal (+z) with the rotor axis, in the rotor's parent frame
    d.rotation_mode = "QUATERNION"
    d.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(Vector(p["axis"]))
    m = principled(d.name, (0.05, 0.05, 0.05), rough=1.0, alpha=0.0)
    b = m.node_tree.nodes["Principled BSDF"]
    if "Specular IOR Level" in b.inputs:
        b.inputs["Specular IOR Level"].default_value = 0.0
    d.data.materials.append(m)
    d.visible_shadow = False
    return d


# ------------------------------------------------------------------ assets (CC0)
ASSETS = os.path.join(ROOT, "blender", "assets")
PH = "https://dl.polyhaven.org/file/ph-assets/"
ASSET_URLS = {     # Poly Haven, CC0 (public domain): https://polyhaven.com/license
    "sky.hdr": PH + "HDRIs/hdr/2k/kloofendal_48d_partly_cloudy_puresky_2k.hdr",
    "ground_diff.jpg": PH + "Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_diff_2k.jpg",
    "ground_nor.jpg": PH + "Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_nor_gl_2k.jpg",
    "ground_rough.jpg": PH + "Textures/jpg/2k/aerial_grass_rock/aerial_grass_rock_rough_2k.jpg",
}
GROUND_TILE_M = 15.0          # the aerial texture covers 15 m x 15 m


def asset(name):
    """Local path of a CC0 asset, downloaded on first use."""
    path = os.path.join(ASSETS, name)
    if not os.path.exists(path):
        import urllib.request
        os.makedirs(ASSETS, exist_ok=True)
        print("downloading", ASSET_URLS[name])
        urllib.request.urlretrieve(ASSET_URLS[name], path)
    return path


def image_node(nodes, name, colour=True):
    n = nodes.new("ShaderNodeTexImage")
    n.image = bpy.data.images.load(asset(name), check_existing=True)
    if not colour:
        n.image.colorspace_settings.name = "Non-Color"
    return n


def ground(coll):
    bpy.ops.mesh.primitive_plane_add(size=30000)
    g = bpy.context.active_object
    g.name = "Ground"
    link(g, coll)
    m = bpy.data.materials.new("Terrain")
    m.use_nodes = True
    n, L = m.node_tree.nodes, m.node_tree.links
    bsdf = n["Principled BSDF"]
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.2
    tc = n.new("ShaderNodeTexCoord")
    # the texture sampled twice (15 m tiles, and 41 m tiles rotated) and blended by a
    # large noise mask, so no repeating pattern is visible from the air
    layers = []
    for scale_m, rot in ((GROUND_TILE_M, 0.0), (41.0, 37.0)):
        mp = n.new("ShaderNodeMapping")
        mp.inputs["Scale"].default_value = (1 / scale_m, 1 / scale_m, 1)
        mp.inputs["Rotation"].default_value = (0, 0, math.radians(rot))
        L.new(tc.outputs["Object"], mp.inputs["Vector"])
        imgs = (image_node(n, "ground_diff.jpg"), image_node(n, "ground_rough.jpg", False),
                image_node(n, "ground_nor.jpg", False))
        for img in imgs:
            L.new(mp.outputs["Vector"], img.inputs["Vector"])
        layers.append(imgs)
    mask = n.new("ShaderNodeTexNoise")
    mask.inputs["Scale"].default_value = 0.02
    mask.inputs["Detail"].default_value = 3.0
    L.new(tc.outputs["Object"], mask.inputs["Vector"])

    def blend(k, dtype="RGBA"):
        mx = n.new("ShaderNodeMix")
        mx.data_type = dtype
        L.new(mask.outputs["Fac"], mx.inputs["Factor"])
        L.new(layers[0][k].outputs["Color"], mx.inputs["A"])
        L.new(layers[1][k].outputs["Color"], mx.inputs["B"])
        return mx.outputs["Result"]

    diff, rough, nor = blend(0), blend(1), blend(2)
    nmap = n.new("ShaderNodeNormalMap")
    nmap.inputs["Strength"].default_value = 0.8
    L.new(nor, nmap.inputs["Color"])
    L.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
    L.new(rough, bsdf.inputs["Roughness"])
    # greener grass, plus large meadow / dry-patch variation
    hsv = n.new("ShaderNodeHueSaturation")
    hsv.inputs["Hue"].default_value = 0.56
    hsv.inputs["Saturation"].default_value = 1.15
    hsv.inputs["Value"].default_value = 0.95
    L.new(diff, hsv.inputs["Color"])
    noise = n.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 0.004
    noise.inputs["Detail"].default_value = 4.0
    L.new(tc.outputs["Object"], noise.inputs["Vector"])
    ramp = n.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (*lin((0.62, 0.78, 0.45)), 1)
    ramp.color_ramp.elements[1].color = (*lin((1.0, 0.95, 0.80)), 1)
    L.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    mix = n.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    mix.blend_type = "MULTIPLY"
    mix.inputs["Factor"].default_value = 0.7
    L.new(hsv.outputs["Color"], mix.inputs["A"])
    L.new(ramp.outputs["Color"], mix.inputs["B"])
    L.new(mix.outputs["Result"], bsdf.inputs["Base Color"])
    g.data.materials.append(m)

    # landing pad (concrete, painted ring and H)
    bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=3.0, depth=0.06, location=(0, 0, 0.03))
    pad = bpy.context.active_object
    pad.name = "Pad"
    link(pad, coll)
    pad.data.materials.append(principled("Concrete", (0.58, 0.57, 0.54), rough=0.85))
    bpy.ops.mesh.primitive_torus_add(major_radius=2.6, minor_radius=0.06, location=(0, 0, 0.06))
    ring = bpy.context.active_object
    ring.scale.z = 0.05
    link(ring, coll)
    white = principled("PadPaint", (0.92, 0.92, 0.90), rough=0.6)
    ring.data.materials.append(white)
    cu = bpy.data.curves.new("H", "FONT")
    cu.body = "H"
    cu.size = 2.6
    cu.align_x, cu.align_y = "CENTER", "CENTER"
    cu.extrude = 0.003
    h = bpy.data.objects.new("PadH", cu)
    h.location = (0, 0, 0.063)
    h.rotation_euler.z = math.radians(90)
    coll.objects.link(h)
    h.data.materials.append(white)
    trees(coll)


def tree_variant(name, rnd, leaf_colour):
    """Deciduous tree: a lumpy crown (noise-displaced sphere) on a trunk."""
    from mathutils import noise
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=3, radius=2.6)
    seed = Vector((rnd.uniform(0, 100), rnd.uniform(0, 100), rnd.uniform(0, 100)))
    for v in bm.verts:
        d = noise.noise(v.co * 0.6 + seed)
        v.co *= 1.0 + 0.28 * d
        v.co.z *= 0.85
        v.co.z += 5.2
    for k in range(rnd.randint(1, 3)):                 # side lobes
        c = Vector((rnd.uniform(-1.6, 1.6), rnd.uniform(-1.6, 1.6), rnd.uniform(4.0, 5.5)))
        lobe = bmesh.ops.create_icosphere(bm, subdivisions=2, radius=rnd.uniform(1.3, 1.9))
        for v in lobe["verts"]:
            v.co += c
    trunk = bmesh.ops.create_cone(bm, cap_ends=True, segments=8, radius1=0.28, radius2=0.18,
                                  depth=3.2)
    for v in trunk["verts"]:
        v.co.z += 1.6
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(principled(name + "Leaves", leaf_colour, rough=0.9))
    me.materials.append(BARK)
    for poly in me.polygons:                           # trunk faces -> bark
        if poly.center.z < 3.0 and abs(poly.center.x) < 0.35 and abs(poly.center.y) < 0.35:
            poly.material_index = 1
    me.shade_smooth()
    obj = bpy.data.objects.new(name, me)
    return obj


def trees(coll):
    global BARK
    BARK = principled("Bark", (0.22, 0.16, 0.11), rough=0.95)
    rnd = random.Random(7)
    greens = [(0.13, 0.25, 0.08), (0.18, 0.30, 0.10), (0.10, 0.20, 0.07), (0.22, 0.32, 0.12)]
    variants = [tree_variant(f"Tree{k}", rnd, greens[k]) for k in range(4)]
    for v in variants:
        coll.objects.link(v)
        v.location = (-60.0 - 10 * variants.index(v), 40.0, 0.0)
    placed = 0
    while placed < 900:
        # clusters (hedgerows and copses) plus scattered single trees
        if rnd.random() < 0.6:
            cx, cy = rnd.uniform(-900, 1500), rnd.choice([-1, 1]) * rnd.uniform(40, 900)
            x, y = cx + rnd.gauss(0, 12), cy + rnd.gauss(0, 12)
        else:
            x, y = rnd.uniform(-1500, 2000), rnd.uniform(-1500, 1500)
        if abs(y) < 30 and -250 < x < 800 or math.hypot(x, y) < 35:
            continue                                   # keep the pad and flight line open
        t = rnd.choice(variants).copy()
        t.location = (x, y, 0)
        t.rotation_euler.z = rnd.uniform(0, 2 * math.pi)
        s = rnd.uniform(0.75, 1.35)
        t.scale = (s, s, s * rnd.uniform(0.85, 1.25))
        coll.objects.link(t)
        placed += 1


def world_and_light():
    scn = bpy.context.scene
    w = bpy.data.worlds.new("Sky")
    scn.world = w
    w.use_nodes = True
    n, L = w.node_tree.nodes, w.node_tree.links
    env = n.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(asset("sky.hdr"), check_existing=True)
    tc = n.new("ShaderNodeTexCoord")
    mp = n.new("ShaderNodeMapping")
    mp.inputs["Rotation"].default_value = (0, 0, math.radians(SKY_ROTATION_DEG))
    L.new(tc.outputs["Generated"], mp.inputs["Vector"])
    L.new(mp.outputs["Vector"], env.inputs["Vector"])
    bg = n["Background"]
    bg.inputs["Strength"].default_value = 1.0
    L.new(env.outputs["Color"], bg.inputs["Color"])

    sun = bpy.data.lights.new("Sun", "SUN")
    sun.energy = 3.5
    sun.angle = math.radians(1.5)
    sun.color = (1.0, 0.96, 0.9)
    s = bpy.data.objects.new("Sun", sun)
    s.rotation_euler = (math.radians(55), 0, math.radians(35))
    scn.collection.objects.link(s)


SKY_ROTATION_DEG = 120.0
BARK = None


def render_settings():
    scn = bpy.context.scene
    scn.render.engine = "BLENDER_EEVEE"
    scn.render.resolution_x, scn.render.resolution_y = RES
    scn.render.resolution_percentage = 100
    scn.render.fps = FPS
    scn.view_settings.view_transform = "AgX"
    scn.view_settings.look = "AgX - Medium High Contrast" \
        if "AgX - Medium High Contrast" in [i.identifier for i in
                                             scn.view_settings.bl_rna.properties["look"].enum_items] \
        else "None"
    e = scn.eevee
    if hasattr(e, "taa_render_samples"):
        e.taa_render_samples = 24
    if hasattr(e, "shadow_resolution_scale"):
        e.shadow_resolution_scale = 1.0
    if hasattr(e, "use_shadows"):
        e.use_shadows = True


# ------------------------------------------------------------------ motion
def load_trajectory():
    rows = list(csv.DictReader(open(paths.TRAJECTORY_CSV)))
    tr = {k: [float(r[k]) for r in rows] for k in ("t", "x", "h", "u", "w", "T_push", "cl", "rpm")}
    tr["phase"] = [r["phase"] for r in rows]
    # pitch attitude: rotor-borne braking tilt, or wing-borne trim (gamma + body alpha)
    n = len(rows)
    theta = []
    for i in range(n):
        u, w, ph = tr["u"][i], tr["w"][i], tr["phase"][i]
        wing_borne = u >= MODEL.v_lift_off and ph not in ("takeoff", "landing", "back_transition")
        if wing_borne:
            gamma = math.atan2(w, u)
            alpha_w = tr["cl"][i] / MODEL.cl_alpha + MODEL.alpha0
            theta.append(gamma + alpha_w - math.radians(CFG.wing.incidence_deg))
        else:
            j0, j1 = max(i - 1, 0), min(i + 1, n - 1)
            ax = (tr["u"][j1] - tr["u"][j0]) / max(tr["t"][j1] - tr["t"][j0], 1e-6)
            theta.append(max(-math.radians(4), min(MODEL.max_tilt, math.atan2(-ax, 9.81))))
    k = 3
    tr["theta"] = [sum(theta[max(0, i - k):i + k + 1]) / len(theta[max(0, i - k):i + k + 1])
                   for i in range(n)]
    return tr


def sample(tr, key, t):
    ts = tr["t"]
    i = min(max(bisect.bisect_right(ts, t) - 1, 0), len(ts) - 2)
    f = min(max((t - ts[i]) / (ts[i + 1] - ts[i]), 0.0), 1.0)
    return tr[key][i] * (1 - f) + tr[key][i + 1] * f


def smoothstep(a, b, t):
    s = min(max((t - a) / (b - a), 0.0), 1.0)
    return s * s * (3 - 2 * s)


def build_timeline(tr):
    t_end = tr["t"][-1]
    x_end = tr["x"][-1]
    segA = dict(t0=0.0, t1=44.0, xoff=0.0)
    segB = dict(t0=t_end - 66.0, t1=t_end + 2.0, xoff=x_end)
    frames = []
    for seg, name in ((segA, "A"), (segB, "B")):
        nf = int((seg["t1"] - seg["t0"]) / SPEED * FPS)
        for k in range(nf):
            frames.append((name, seg["t0"] + k * SPEED / FPS, seg["xoff"]))
    return frames


def camera_path(name, t, pos, t_end):
    """Camera position for segment name at sim time t, aircraft at pos (world)."""
    if name == "A":
        ground_cam = Vector((-7.0, -9.0, 1.6))
        chase = pos + Vector((-7.0, -8.5, 2.0))
        s = smoothstep(5.0, 16.0, t)
        return ground_cam.lerp(chase, s)
    chase = pos + Vector((8.0, -9.0, 2.5))
    ground_cam = Vector((7.5, -9.5, 1.7))
    s = smoothstep(t_end - 40.0, t_end - 28.0, t)
    return chase.lerp(ground_cam, s)


def animate(root, rotors, z_up, tr, cam, frames):
    scn = bpy.context.scene
    scn.frame_start, scn.frame_end = 1, len(frames)
    t_end = tr["t"][-1]
    spin = {name: 0.0 for name in rotors}
    rate = {name: 0.0 for name in rotors}
    parked = {name: False for name in rotors}
    target = bpy.data.objects.new("CamTarget", None)
    scn.collection.objects.link(target)
    prev_seg = None
    for f, (seg, t, xoff) in enumerate(frames, start=1):
        x = sample(tr, "x", t) - xoff
        h = sample(tr, "h", t)
        th = sample(tr, "theta", t)
        pos = Vector((x, 0.0, h + z_up))
        root.location = pos
        root.rotation_euler = (0.0, th, math.pi)
        root.keyframe_insert("location", frame=f)
        root.keyframe_insert("rotation_euler", frame=f)

        cam.location = camera_path(seg, t, pos, t_end)
        # zoom so the aircraft fills about a third of the frame width (like a spotter lens)
        dist = (pos - cam.location).length
        cam.data.lens = max(28.0, min(400.0, 36.0 * dist / FRAME_WIDTH_M))
        cam.data.keyframe_insert("lens", frame=f)
        target.location = pos + Vector((0, 0, -0.05))
        if seg != prev_seg:                        # hard cut between segments
            cam.keyframe_insert("location", frame=f)
            target.keyframe_insert("location", frame=f)
        cam.keyframe_insert("location", frame=f)
        target.keyframe_insert("location", frame=f)
        prev_seg = seg

        rpm_lift = sample(tr, "rpm", t)
        frac_push = math.sqrt(max(sample(tr, "T_push", t), 0.0) / CFG.propulsion.push_thrust_max)
        for name, r in rotors.items():
            lift = r["lift"]
            frac = min(rpm_lift / LIFT_RPM_REF, 1.2) if lift else frac_push
            goal = SPIN_DEG_PER_FRAME * frac
            rate[name] += (goal - rate[name]) * 0.25          # spin-up / spin-down lag
            direction = float(r["spin"])                      # CCW / CW from parts.json
            if lift and goal == 0 and rate[name] < 3.0:
                nxt = math.ceil(spin[name] / 180.0) * 180.0   # park fore-aft
                spin[name] = min(spin[name] + 3.0, nxt)
                parked[name] = spin[name] == nxt
            else:
                spin[name] += rate[name]
                parked[name] = False
            ang = math.radians(spin[name]) * direction
            r["obj"].rotation_axis_angle = (ang, *r["axis"])
            r["obj"].keyframe_insert("rotation_axis_angle", frame=f)
            a = 0.0 if lift and parked[name] else min(rate[name] / SPIN_DEG_PER_FRAME, 1.0) * 0.30
            node = r["disc"].active_material.node_tree.nodes["Principled BSDF"]
            node.inputs["Alpha"].default_value = a
            node.inputs["Alpha"].keyframe_insert("default_value", frame=f)
    return target


def make_camera(target=None):
    cd = bpy.data.cameras.new("Camera")
    cd.lens = 40
    cd.clip_start, cd.clip_end = 0.05, 20000
    cam = bpy.data.objects.new("Camera", cd)
    bpy.context.scene.collection.objects.link(cam)
    bpy.context.scene.camera = cam
    return cam


def track(cam, target):
    c = cam.constraints.new("TRACK_TO")
    c.target = target
    c.track_axis = "TRACK_NEGATIVE_Z"
    c.up_axis = "UP_Y"


# ------------------------------------------------------------------ outputs
def render_frame(path, frame=None):
    scn = bpy.context.scene
    if frame is not None:
        scn.frame_set(frame)
    scn.render.image_settings.file_format = "PNG"
    scn.render.filepath = path
    t0 = time.time()
    bpy.ops.render.render(write_still=True)
    return time.time() - t0


def set_video(path):
    scn = bpy.context.scene
    im = scn.render.image_settings
    if hasattr(im, "media_type"):
        im.media_type = "VIDEO"
    im.file_format = "FFMPEG"
    ff = scn.render.ffmpeg
    ff.format = "MPEG4"
    ff.codec = "H264"
    ff.constant_rate_factor = "HIGH"
    ff.ffmpeg_preset = "GOOD"
    scn.render.filepath = path


def main():
    os.makedirs(RENDER, exist_ok=True)
    reset()
    coll = bpy.context.scene.collection
    render_settings()
    world_and_light()
    ground(coll)
    root, rotors, z_up = aircraft(coll)
    tr = load_trajectory()
    frames = build_timeline(tr)
    cam = make_camera()
    target = animate(root, rotors, z_up, tr, cam, frames)
    track(cam, target)
    bpy.ops.wm.save_as_mainfile(filepath=str(paths.BUILD / "Hornbill_VT1_scene.blend"))
    n = len(frames)
    print(f"scene ready: {n} frames = {n / FPS:.1f} s at {FPS} fps, {RES[0]}x{RES[1]}")

    if "--frame" in ARGS:
        k = int(arg("--frame", "1"))
        print(f"frame {k}: {render_frame(os.path.join(RENDER, f'test_{k:04d}.png'), k):.1f} s")
    if "--test" in ARGS:
        segA = sum(1 for s in frames if s[0] == "A")
        picks = [1, int(segA * 0.6), segA + int((n - segA) * 0.55)]
        times = []
        for k in picks:
            times.append(render_frame(os.path.join(RENDER, f"test_{k:04d}.png"), k))
            print(f"frame {k}: {times[-1]:.1f} s")
        per = sum(times[1:]) / len(times[1:])
        print(f"estimate full movie: {per * n / 60:.0f} min ({per:.1f} s/frame)")
    if "--stills" in ARGS:
        render_stills(root, frames, tr, target)
    if "--frames" in ARGS:
        render_frames()


# ------------------------------------------------------------------ stills
STILLS = [   # name, segment, sim time (s; B counts back from touchdown), camera, lens or None
    ("hero_pad", "A", 0.0, ("rel", (-2.6, -3.4, 0.9)), 30.0),
    ("takeoff", "A", 9.0, ("abs", (-5.0, -7.5, 1.5)), None),
    ("transition", "A", 28.0, ("rel", (-5.5, -7.0, 1.2)), None),
    ("cruise", "A", 43.0, ("rel", (5.0, -6.5, 0.6)), None),
    ("back_transition", "B", -50.0, ("rel", (7.0, -8.0, 2.0)), None),
    ("landing", "B", -12.0, ("rel", (4.0, -6.0, -2.5)), None),
]
STILL_SAMPLES = 64


def frame_at(frames, seg, t):
    best, err = 1, 1e9
    for k, (s_, t_, _) in enumerate(frames, start=1):
        if s_ == seg and abs(t_ - t) < err:
            best, err = k, abs(t_ - t)
    return best


def render_stills(root, frames, tr, target):
    """High-quality stills from fixed camera positions (a second camera)."""
    scn = bpy.context.scene
    cd = bpy.data.cameras.new("StillCam")
    cd.clip_start, cd.clip_end = 0.05, 20000
    cam = bpy.data.objects.new("StillCam", cd)
    scn.collection.objects.link(cam)
    aim = bpy.data.objects.new("StillAim", None)
    scn.collection.objects.link(aim)
    track(cam, aim)
    scn.camera = cam
    if hasattr(scn.eevee, "taa_render_samples"):
        scn.eevee.taa_render_samples = STILL_SAMPLES
    t_end = tr["t"][-1]
    for name, seg, t, (mode, off), lens in STILLS:
        if seg == "B":
            t = t_end + t
        k = frame_at(frames, seg, t)
        scn.frame_set(k)
        pos = root.matrix_world.translation.copy()
        cam.location = pos + Vector(off) if mode == "rel" else Vector(off)
        aim.location = pos
        dist = (pos - cam.location).length
        cd.lens = lens or max(28.0, min(400.0, 36.0 * dist / 5.0))
        dt = render_frame(os.path.join(RENDER, f"{name}.png"))
        print(f"still {name} (frame {k}): {dt:.0f} s")


# ------------------------------------------------------------------ movie
FRAMES_DIR = os.path.join(RENDER, "frames")


def render_frames():
    """Numbered PNG frames; an interrupted run continues where it stopped."""
    scn = bpy.context.scene
    os.makedirs(FRAMES_DIR, exist_ok=True)
    scn.render.image_settings.file_format = "PNG"
    scn.render.filepath = os.path.join(FRAMES_DIR, "f_")
    scn.render.use_overwrite = False
    scn.render.use_placeholder = True
    t0 = time.time()
    bpy.ops.render.render(animation=True)
    print(f"frames done in {(time.time() - t0) / 60:.1f} min")


def encode_movie():
    """Join render/frames/*.png into render/hornbill_flight.mp4 (Blender's own ffmpeg)."""
    reset()
    scn = bpy.context.scene
    names = sorted(f for f in os.listdir(FRAMES_DIR) if f.endswith(".png"))
    scn.sequence_editor_create()
    seq = scn.sequence_editor
    strips = seq.strips if hasattr(seq, "strips") else seq.sequences
    strip = strips.new_image("frames", os.path.join(FRAMES_DIR, names[0]), 1, 1)
    for f in names[1:]:
        strip.elements.append(f)
    scn.frame_start, scn.frame_end = 1, len(names)
    scn.render.fps = FPS
    scn.render.resolution_x, scn.render.resolution_y = RES
    scn.render.resolution_percentage = 100
    set_video(os.path.join(RENDER, "hornbill_flight.mp4"))
    bpy.ops.render.render(animation=True)
    print(f"movie: {len(names)} frames = {len(names) / FPS:.1f} s")


if "--encode" in ARGS:
    encode_movie()
    raise SystemExit

main()
