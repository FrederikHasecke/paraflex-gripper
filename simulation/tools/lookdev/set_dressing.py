"""Room, desk, plates, props, lamp and world for the raspberry render.

The MuJoCo desk is an infinite plane at z = 0. It is replaced (for rendering only) by a
real desk whose top surface is that plane: 1.40 x 0.75 m, 25 mm oak-veneer top, steel
legs, standing on a laminate floor in the corner of a plastered room. The robot base sits
near the front edge; the workspace runs toward the wall.

Assets are Poly Haven CC0 downloads (see ASSETS); pass their folder with --assets.
"""
import math
import os

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

COLLECTION = "Set Dressing"
DESK = dict(x0=-0.18, x1=0.57, y0=-0.70, y1=0.70, top=0.025, height=0.75)
WALL_X = 0.60  # back wall plane
SIDE_WALL_Y = 1.95

# id: (resolution, kind). Fetched from https://polyhaven.com (CC0).
ASSETS = {
    "poly_haven_studio": ("4k", "hdri"),
    "oak_veneer_01": ("2k", "texture"),
    "laminate_floor_02": ("2k", "texture"),
    "plastered_wall_04": ("2k", "texture"),
    "desk_lamp_arm_01": ("2k", "model"),
    "potted_plant_04": ("2k", "model"),
    "retro_multimeter": ("2k", "model"),
    "screwdriver": ("2k", "model"),
    "pliers": ("2k", "model"),
    "measuring_tape_01": ("2k", "model"),
    "office_notepads": ("2k", "model"),
    "stationery_supplies": ("2k", "model"),
    "steel_frame_shelves_01": ("2k", "model"),
    "decorative_book_set_01": ("1k", "model"),
}


def _coll(scene):
    c = bpy.data.collections.get(COLLECTION)
    if c is None:
        c = bpy.data.collections.new(COLLECTION)
        scene.collection.children.link(c)
    return c


def _clear(coll):
    for ob in list(coll.all_objects):
        bpy.data.objects.remove(ob)
    for ch in list(coll.children):
        bpy.data.collections.remove(ch)


def _node(nt, kind, loc, **props):
    n = nt.nodes.new(kind)
    n.location = loc
    for k, v in props.items():
        setattr(n, k, v)
    return n


# ---------------------------------------------------------------------------- materials


def pbr_material(name, assets, tex_id, size_m, rough_scale=1.0, bump=0.3, tint=None,
                 sub="textures"):
    """Poly Haven texture set, box-projected from object space at its real size."""
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    L = nt.links
    d = os.path.join(assets, tex_id, sub)
    out = _node(nt, "ShaderNodeOutputMaterial", (900, 0))
    b = _node(nt, "ShaderNodeBsdfPrincipled", (600, 0))
    L.new(b.outputs[0], out.inputs["Surface"])
    tc = _node(nt, "ShaderNodeTexCoord", (-900, 0))
    mp = _node(nt, "ShaderNodeMapping", (-700, 0))
    mp.inputs["Scale"].default_value = (1 / size_m,) * 3
    L.new(tc.outputs["Object"], mp.inputs["Vector"])

    def tex(kind, y, color):
        path = next((os.path.join(d, f) for f in sorted(os.listdir(d)) if f"_{kind}_" in f), None)
        if path is None:
            return None
        n = _node(nt, "ShaderNodeTexImage", (-400, y), projection="BOX", projection_blend=0.15)
        n.image = bpy.data.images.load(path, check_existing=True)
        n.image.colorspace_settings.name = "sRGB" if color else "Non-Color"
        L.new(mp.outputs[0], n.inputs["Vector"])
        return n

    diff = tex("diff", 300, True)
    if tint:
        mix = _node(nt, "ShaderNodeMix", (200, 300), data_type="RGBA", blend_type="MULTIPLY")
        mix.inputs["Factor"].default_value = 1.0
        mix.inputs["B"].default_value = (*tint, 1)
        L.new(diff.outputs["Color"], mix.inputs["A"])
        L.new(mix.outputs["Result"], b.inputs["Base Color"])
    else:
        L.new(diff.outputs["Color"], b.inputs["Base Color"])
    rough = tex("rough", 0, False)
    if rough:
        rm = _node(nt, "ShaderNodeMath", (200, 0), operation="MULTIPLY")
        rm.inputs[1].default_value = rough_scale
        L.new(rough.outputs["Color"], rm.inputs[0])
        L.new(rm.outputs[0], b.inputs["Roughness"])
    nor = tex("nor_gl", -300, False)
    normal = None
    if nor:
        nm = _node(nt, "ShaderNodeNormalMap", (200, -300))
        L.new(nor.outputs["Color"], nm.inputs["Color"])
        normal = nm.outputs["Normal"]
    disp = tex("disp", -600, False)
    if disp and bump:
        bp = _node(nt, "ShaderNodeBump", (400, -500))
        bp.inputs["Strength"].default_value = bump
        bp.inputs["Distance"].default_value = 0.0005
        L.new(disp.outputs["Color"], bp.inputs["Height"])
        if normal:
            L.new(normal, bp.inputs["Normal"])
        normal = bp.outputs["Normal"]
    if normal:
        L.new(normal, b.inputs["Normal"])
    return m, b


def desk_material(assets):
    """Oak veneer under a satin lacquer. 4k maps at 1.0 m per tile: ~0.25 mm per texel,
    about the wrist camera's footprint per pixel on the desk."""
    m, b = pbr_material("desk_oak_veneer", assets, "oak_veneer_01", 1.0, rough_scale=0.75,
                        bump=0.0, sub="textures_4k")
    b.inputs["Coat Weight"].default_value = 0.35
    b.inputs["Coat Roughness"].default_value = 0.22
    return m


def steel_material():
    m = bpy.data.materials.get("desk_steel_powdercoat") or bpy.data.materials.new(
        "desk_steel_powdercoat")
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.025, 0.025, 0.027, 1)
    b.inputs["Metallic"].default_value = 0.2
    b.inputs["Roughness"].default_value = 0.42
    nz = _node(nt, "ShaderNodeTexNoise", (-400, -300))
    nz.inputs["Scale"].default_value = 2500
    bp = _node(nt, "ShaderNodeBump", (-150, -300))
    bp.inputs["Strength"].default_value = 0.08
    nt.links.new(nz.outputs["Fac"], bp.inputs["Height"])
    nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    return m


def ceramic_material(name, base, speckle=False):
    """Glazed ceramic: clear glossy glaze over a slightly translucent body."""
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = _node(nt, "ShaderNodeOutputMaterial", (700, 0))
    b = _node(nt, "ShaderNodeBsdfPrincipled", (400, 0))
    nt.links.new(b.outputs[0], out.inputs["Surface"])
    b.inputs["Base Color"].default_value = (*base, 1)
    b.inputs["Roughness"].default_value = 0.35
    b.inputs["Subsurface Weight"].default_value = 0.15
    b.inputs["Subsurface Scale"].default_value = 0.001
    b.inputs["Coat Weight"].default_value = 1.0
    b.inputs["Coat Roughness"].default_value = 0.03
    b.inputs["Coat IOR"].default_value = 1.52
    tc = _node(nt, "ShaderNodeTexCoord", (-700, 0))
    wav = _node(nt, "ShaderNodeTexNoise", (-450, -250))  # faint glaze waviness
    wav.inputs["Scale"].default_value = 60
    nt.links.new(tc.outputs["Object"], wav.inputs["Vector"])
    bp = _node(nt, "ShaderNodeBump", (100, -250))
    bp.inputs["Strength"].default_value = 0.04
    nt.links.new(wav.outputs["Fac"], bp.inputs["Height"])
    nt.links.new(bp.outputs["Normal"], b.inputs["Coat Normal"])
    if speckle:
        sp = _node(nt, "ShaderNodeTexVoronoi", (-450, 250))
        sp.inputs["Scale"].default_value = 900
        nt.links.new(tc.outputs["Object"], sp.inputs["Vector"])
        mr = _node(nt, "ShaderNodeMapRange", (-200, 250))
        mr.inputs["From Min"].default_value, mr.inputs["From Max"].default_value = 0.0, 0.08
        mr.inputs["To Min"].default_value, mr.inputs["To Max"].default_value = 1.0, 0.0
        nt.links.new(sp.outputs["Distance"], mr.inputs["Value"])
        mx = _node(nt, "ShaderNodeMix", (100, 250), data_type="RGBA")
        mx.inputs["A"].default_value = (*base, 1)
        mx.inputs["B"].default_value = (0.08, 0.06, 0.045, 1)
        nt.links.new(mr.outputs["Result"], mx.inputs["Factor"])
        nt.links.new(mx.outputs["Result"], b.inputs["Base Color"])
    return m


# ---------------------------------------------------------------------------- geometry


def box(coll, name, lo, hi, mat, bevel=0.0):
    lo, hi = np.array(lo, float), np.array(hi, float)
    c, h = (lo + hi) / 2, (hi - lo) / 2
    me = bpy.data.meshes.new(name)
    v = [(sx * h[0], sy * h[1], sz * h[2]) for sz in (-1, 1) for sx, sy in
         ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me.from_pydata(v, [], f)
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    ob.location = Vector(c)
    coll.objects.link(ob)
    if bevel:
        bv = ob.modifiers.new("Bevel", "BEVEL")
        bv.width, bv.segments, bv.limit_method = bevel, 3, "ANGLE"
        bv.harden_normals = True
        me.shade_smooth()
    return ob


def plate_mesh(name, radius, height, foot=0.003, bevel=0.0018):
    """Flat dessert plate: top face at +height/2 (the MuJoCo contact surface), rounded
    rim, recessed foot ring underneath. Built in metres around the origin."""
    import bmesh
    bm = bmesh.new()
    h2 = height / 2
    prof = [(0.0, -h2 + 0.0012), (radius - 0.014, -h2 + 0.0012), (radius - 0.013, -h2),
            (radius - 0.009, -h2), (radius - 0.006, -h2 + foot * 0.5), (radius, -h2 + foot),
            (radius, h2), (0.0, h2)]
    n = 96
    rings = []
    for (r, z) in prof:
        ring = [bm.verts.new((r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n),
                              z)) for i in range(n)]
        rings.append(ring)
    for a, b_ in zip(rings, rings[1:]):
        for i in range(n):
            bm.faces.new((a[i], a[(i + 1) % n], b_[(i + 1) % n], b_[i]))
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-7)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    return me


def build_room(scene, coll, assets):
    dm, sm = desk_material(assets), steel_material()
    d = DESK
    top = box(coll, "desk_top", (d["x0"], d["y0"], -d["top"]), (d["x1"], d["y1"], 0.0), dm,
              bevel=0.002)
    floor_z = -d["height"]
    leg = 0.04
    for i, (x, y) in enumerate(((d["x0"] + 0.04, d["y0"] + 0.06), (d["x1"] - 0.08, d["y0"] + 0.06),
                                (d["x0"] + 0.04, d["y1"] - 0.10), (d["x1"] - 0.08, d["y1"] - 0.10))):
        box(coll, f"desk_leg_{i}", (x, y, floor_z), (x + leg, y + leg, -d["top"]), sm, bevel=0.003)
    for i, x in enumerate((d["x0"] + 0.04, d["x1"] - 0.08)):  # side rails under the top
        box(coll, f"desk_rail_{i}", (x, d["y0"] + 0.06, -d["top"] - 0.06),
            (x + leg, d["y1"] - 0.06, -d["top"]), sm, bevel=0.003)
    fm, _ = pbr_material("floor_laminate", assets, "laminate_floor_02", 1.7, bump=0.2)
    box(coll, "floor", (-2.5, -2.5, floor_z - 0.02), (WALL_X, 2.5, floor_z), fm)
    wm, wb = pbr_material("wall_plaster", assets, "plastered_wall_04", 3.2, bump=0.4,
                          tint=(0.93, 0.92, 0.88))
    box(coll, "wall_back", (WALL_X, -2.5, floor_z), (WALL_X + 0.1, 2.5, floor_z + 2.7), wm)
    box(coll, "wall_side", (-2.5, SIDE_WALL_Y, floor_z), (WALL_X, SIDE_WALL_Y + 0.1,
                                                          floor_z + 2.7), wm)
    return top


def dress_plates(scene, coll):
    mats = {"mj_plate_pick": ceramic_material("plate_porcelain", (0.86, 0.85, 0.82)),
            "mj_plate_place": ceramic_material("plate_stoneware", (0.72, 0.68, 0.60), True)}
    for name, mat in mats.items():
        emp, old = scene.objects.get(name), scene.objects.get(name + "_mesh")
        if emp is None or old is None:
            continue
        s = old.matrix_world.to_scale()
        me = plate_mesh(name + "_render", s[0], 2 * s[2])
        me.materials.append(mat)
        ob = bpy.data.objects.new(name + "_render", me)
        coll.objects.link(ob)
        ob.parent = emp
        ob.matrix_parent_inverse.identity()
        ob.matrix_basis = Matrix.LocRotScale(old.matrix_basis.to_translation(),
                                             old.matrix_basis.to_quaternion(), (1, 1, 1))
        old.hide_render = True
        old.hide_set(True)


def world(scene, assets, strength=0.9, rotation_deg=200.0):
    w = bpy.data.worlds.get("Interior") or bpy.data.worlds.new("Interior")
    w.use_nodes = True
    nt = w.node_tree
    nt.nodes.clear()
    out = _node(nt, "ShaderNodeOutputWorld", (600, 0))
    bg = _node(nt, "ShaderNodeBackground", (400, 0))
    bg.inputs["Strength"].default_value = strength
    env = _node(nt, "ShaderNodeTexEnvironment", (100, 0))
    env.image = bpy.data.images.load(
        os.path.join(assets, "poly_haven_studio", "poly_haven_studio_4k.exr"), check_existing=True)
    tc = _node(nt, "ShaderNodeTexCoord", (-400, 0))
    mp = _node(nt, "ShaderNodeMapping", (-200, 0))
    mp.inputs["Rotation"].default_value = (0, 0, math.radians(rotation_deg))
    nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"])
    nt.links.new(mp.outputs[0], env.inputs["Vector"])
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])
    nt.links.new(bg.outputs[0], out.inputs["Surface"])
    scene.world = w
    return w


# ---------------------------------------------------------------------------- props


def append_collection(assets, aid, coll, keep=lambda o: True):
    """Append a Poly Haven model; returns an Empty that parents its top-level objects."""
    res = ASSETS[aid][0]
    path = os.path.join(assets, aid, f"{aid}_{res}.blend")
    with bpy.data.libraries.load(path, link=False) as (src, dst):
        dst.objects = list(src.objects)
    sub = bpy.data.collections.new(aid)
    coll.children.link(sub)
    root = bpy.data.objects.new(aid, None)
    root.empty_display_size = 0.05
    sub.objects.link(root)
    objs = [o for o in dst.objects if o is not None]
    drop = {o for o in objs if not keep(o)}
    for o in objs:
        if o in drop:
            bpy.data.objects.remove(o)
            continue
        sub.objects.link(o)
    for o in sub.objects:
        if o is not root and o.parent is None:
            o.parent = root
    return root


def lowest_z(root):
    zs = []
    for o in root.children_recursive:
        if o.type == "MESH" and not o.hide_render:
            zs.extend((o.matrix_world @ Vector(c)).z for c in o.bound_box)
    return min(zs)


def put(scene, root, x, y, rz_deg, z=0.0, ground=True, rot=(0, 0, 0)):
    root.rotation_euler = Euler((math.radians(rot[0]), math.radians(rot[1]),
                                 math.radians(rz_deg)))
    root.location = (x, y, z)
    bpy.context.view_layer.update()
    if ground:
        root.location.z += z - lowest_z(root)
    return root


def place_obj(o, x, y, rz_deg, z=0.0):
    """Move one object (not its asset root) so its footprint centre is at x, y and its
    bottom on z, turned rz about Z."""
    o.parent = None
    o.rotation_euler = Euler((0, 0, math.radians(rz_deg)))
    o.location = (0, 0, 0)
    bpy.context.view_layer.update()
    pts = np.array([o.matrix_world @ Vector(c) for c in o.bound_box])
    c = (pts.min(0) + pts.max(0)) / 2
    o.location = (x - c[0], y - c[1], z - pts[:, 2].min())


def no_lods(o):
    return "_LOD1" not in o.name and "_LOD2" not in o.name


def build_props(scene, coll, assets):
    """Clutter: the wrist camera sees about 0.3 m of desk, so the closest props sit just
    outside the arm's path (|y| > 0.22 m or x > 0.36 m); the rest dress the room."""
    vl = bpy.context.view_layer
    lamp = append_collection(assets, "desk_lamp_arm_01", coll)
    # Clamp-on arm lamp, clamped to the back edge, head reaching over the workspace.
    put(scene, lamp, DESK["x1"] - 0.03, 0.36, 10, ground=False)
    put(scene, append_collection(assets, "potted_plant_04", coll), 0.46, -0.52, 30)
    put(scene, append_collection(assets, "retro_multimeter", coll, no_lods), 0.40, -0.34, -120)
    put(scene, append_collection(assets, "stationery_supplies", coll), 0.47, 0.20, 75)
    put(scene, append_collection(assets, "screwdriver", coll), 0.30, 0.27, 0, rot=(90, 0, 62))
    put(scene, append_collection(assets, "pliers", coll), 0.33, -0.25, 0, rot=(90, 0, -20))
    put(scene, append_collection(assets, "measuring_tape_01", coll), 0.43, 0.04, 0,
        rot=(90, 0, 15))
    pads = append_collection(assets, "office_notepads", coll,
                             lambda o: o.name in ("office_notepads_a4_a", "office_notepads_a4_b",
                                                  "office_notepads_sticky_stack",
                                                  "office_notepads_yellow_pad"))
    for name, (x, y, rz, z) in {"office_notepads_a4_a": (0.07, 0.46, 100, 0.0),
                                "office_notepads_a4_b": (0.09, 0.44, 93, 0.0004),
                                "office_notepads_yellow_pad": (0.45, -0.13, -12, 0.0),
                                "office_notepads_sticky_stack": (0.39, 0.19, 20, 0.0)}.items():
        place_obj(bpy.data.objects[name], x, y, rz, z)
    books = append_collection(assets, "decorative_book_set_01", coll,
                              lambda o: o.name.startswith("book_hardcover"))
    # Keep a short stand of hardcovers against the wall at the left end of the desk.
    hard = sorted((o for o in books.children if o.type == "MESH"), key=lambda o: o.location.x)
    for o in hard[9:]:
        bpy.data.objects.remove(o)
    put(scene, books, 0.50, 0.58, 90)
    shelf = append_collection(assets, "steel_frame_shelves_01", coll)
    put(scene, shelf, WALL_X - 0.27, 1.32, 90, z=-DESK["height"])
    vl.update()
    return lamp


def lamp_light(scene, coll, lamp, target=(0.20, 0.0, 0.0)):
    """Warm LED spot at the lamp head, aimed at the workspace."""
    head = next(o for o in lamp.children_recursive if o.name.startswith("geo_lamp-head")
                and "button" not in o.name)
    bpy.context.view_layer.update()
    pts = np.array([head.matrix_world @ Vector(c) for c in head.bound_box])
    pos = Vector(pts.mean(0)) + Vector((0, 0, -0.03))
    ld = bpy.data.lights.new("desk_lamp_led", "SPOT")
    ld.energy = 6.0
    ld.color = (1.0, 0.86, 0.70)  # ~3200 K
    ld.spot_size = math.radians(95)
    ld.spot_blend = 0.6
    ld.shadow_soft_size = 0.03
    ob = bpy.data.objects.new("desk_lamp_led", ld)
    coll.objects.link(ob)
    ob.location = pos
    ob.rotation_euler = (Vector(target) - pos).to_track_quat("-Z", "Y").to_euler()
    return ob


def overview_camera(scene, coll):
    cd = bpy.data.cameras.new("overview")
    cd.lens = 24
    cam = bpy.data.objects.new("overview_cam", cd)
    coll.objects.link(cam)
    cam.location = (-0.50, -0.42, 0.36)
    cam.rotation_euler = (Vector((0.22, 0.04, 0.06)) - cam.location).to_track_quat(
        "-Z", "Y").to_euler()
    return cam


def build(scene, assets):
    coll = _coll(scene)
    _clear(coll)
    world(scene, assets)
    desk = scene.objects.get("mj_desk_mesh")
    if desk:
        desk.hide_render = True
        desk.hide_set(True)
    build_room(scene, coll, assets)
    dress_plates(scene, coll)
    lamp = build_props(scene, coll, assets)
    lamp_light(scene, coll, lamp)
    overview_camera(scene, coll)
    print("SET DRESSING: done")
