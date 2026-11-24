"""Print-bed scene: every 3D-printed part lies on a bed with a flat face down and gets
the FDM SliceField material there. The bed copies share their mesh datablock with the
parts in the render scene, so the material (frozen to object space) shows up on the
animated parts unchanged.

Orientation:
- SO-101 parts take the orientation they have on the upstream print plate
  `references/SO-ARM100/STL/SO101/Follower/Ender_Follower_SO101.stl`: each part is
  matched to a plate component and registered to it (PCA starts + ICP).
- Other parts lie on the flat face with the largest contact area, footprint long side
  along X.
"""
import math
import os
import struct
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

SCENE = "Print Bed"
COLLECTION = "Print Bed Parts"
BED_SIZE_MM = (250.0, 210.0)  # Prusa MK4 sheet
BED_GAP_MM = 40.0

# Filament looks. Colours are sRGB as the MJCF rgba had them; converted to linear below.
FILAMENTS = {
    "PLA White": dict(color=(0.93, 0.93, 0.91), roughness=0.38, subsurface=0.08),
    "TPU 95A Orange (fins)": dict(color=(1.0, 0.42, 0.05), roughness=0.48, subsurface=0.22),
}

PLATE_STL = os.path.join("references", "SO-ARM100", "STL", "SO101", "Follower",
                         "Ender_Follower_SO101.stl")

# Render-scene mesh objects that are printed -> filament. Meshes shared by several
# objects (both finger carriers) are printed once and the material reaches every user.
PARTS = {
    "mj_base_base_motor_holder_so101_v1_mesh": "PLA White",
    "mj_base_base_so101_v2_mesh": "PLA White",
    "mj_base_waveshare_mounting_plate_so101_v2_mesh": "PLA White",
    "mj_shoulder_motor_holder_so101_base_v1_mesh": "PLA White",
    "mj_shoulder_rotation_pitch_so101_v1_mesh": "PLA White",
    "mj_upper_arm_upper_arm_so101_v1_mesh": "PLA White",
    "mj_lower_arm_under_arm_so101_v1_mesh": "PLA White",
    "mj_lower_arm_motor_holder_so101_wrist_v1_mesh": "PLA White",
    "mj_wrist_wrist_roll_pitch_so101_v2_mesh": "PLA White",
    "mj_gripper_paraflex_body_mesh": "PLA White",
    "mj_gripper_paraflex_pinion_mesh": "PLA White",
    "mj_gripper_paraflex_camera_mount_mesh": "PLA White",
    "mj_paraflex_left_jaw_paraflex_finger_carrier_mesh": "PLA White",
    "paraflex_left_fin_skin": "TPU 95A Orange (fins)",
    "paraflex_right_fin_skin": "TPU 95A Orange (fins)",
}
# Armature-deformed parts: the shader reads the rest pose so layer lines stay on the skin.
DEFORMED = ("paraflex_left_fin_skin", "paraflex_right_fin_skin")


def srgb_to_linear(c):
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)


# ---------------------------------------------------------------------------- geometry


def mesh_tris_mm(obj):
    """Triangles of obj's mesh data in millimetres, in mesh-local axes."""
    me = obj.data
    me.calc_loop_triangles()
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    tri = np.empty(len(me.loop_triangles) * 3, np.int64)
    me.loop_triangles.foreach_get("vertices", tri)
    return co.reshape(-1, 3)[tri.reshape(-1, 3)] * 1000.0 * obj.matrix_world.to_scale()[0]


def load_stl(path):
    """(n,3,3) triangles of an ASCII or binary STL."""
    b = open(path, "rb").read()
    if b[:5] == b"solid" and b"facet" in b[:512]:
        v = [list(map(float, ln.split()[1:4])) for ln in b.decode(errors="ignore").splitlines()
             if ln.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"),
                                                         ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def components(T):
    """Split a triangle soup into connected parts (shared vertex positions)."""
    _, vid = np.unique(np.round(T.reshape(-1, 3), 3), axis=0, return_inverse=True)
    vid = vid.reshape(-1, 3)
    lab = np.arange(vid.max() + 1)
    while True:  # min-label propagation over triangles
        new = lab.copy()
        np.minimum.at(new, vid.ravel(), np.repeat(lab[vid].min(1), 3))
        new = new[new]
        if np.array_equal(new, lab):
            break
        lab = new
    tl = lab[vid[:, 0]]
    return [T[tl == u] for u in np.unique(tl)]


def area(T):
    return 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1).sum()


def sample(T, n, seed=0):
    """Area-weighted surface samples."""
    rng = np.random.default_rng(seed)
    a = 0.5 * np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
    i = rng.choice(len(T), n, p=a / a.sum())
    u, v = rng.random(n), rng.random(n)
    f = u + v > 1
    u[f], v[f] = 1 - u[f], 1 - v[f]
    t = T[i]
    return t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])


def nearest(A, B):
    """Squared distance and index of the nearest B for every A (chunked brute force)."""
    d, j = np.empty(len(A)), np.empty(len(A), int)
    bb = (B * B).sum(1)
    for s in range(0, len(A), 512):
        a = A[s:s + 512]
        D = (a * a).sum(1)[:, None] - 2 * a @ B.T + bb[None]
        j[s:s + 512] = D.argmin(1)
        d[s:s + 512] = D[np.arange(len(a)), j[s:s + 512]]
    return np.maximum(d, 0), j


def kabsch(P, Q):
    pc, qc = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, qc - R @ pc


def icp(P, Q, R, t, iters):
    for _ in range(iters):
        d, j = nearest(P @ R.T + t, Q)
        keep = d <= np.quantile(d, 0.9)
        R, t = kabsch(P[keep], Q[j][keep])
    d, _ = nearest(P @ R.T + t, Q)
    return R, t, float(np.sqrt(d.mean()))


def register(P, Q):
    """Rigid R, t with R P + t ~ Q: 24 PCA-axis starts, coarse ICP on ~400 points, the
    best five refined on all points. Returns (R, t, rms mm)."""
    pc, qc = P.mean(0), Q.mean(0)
    _, Ep = np.linalg.eigh((P - pc).T @ (P - pc))
    _, Eq = np.linalg.eigh((Q - qc).T @ (Q - qc))
    starts = []
    for perm in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
        for sx in (1, -1):
            for sy in (1, -1):
                S = np.zeros((3, 3))
                S[0, perm[0]], S[1, perm[1]], S[2, perm[2]] = sx, sy, 1
                if np.linalg.det(Eq @ S @ Ep.T) < 0:  # proper rotations only
                    S[2, perm[2]] = -1
                R = Eq @ S @ Ep.T
                starts.append(icp(P[::max(1, len(P) // 400)], Q[::max(1, len(Q) // 1500)],
                                  R, qc - R @ pc, 15))
    starts.sort(key=lambda r: r[2])
    return min((icp(P, Q, R, t, 30) for R, t, _ in starts[:5]), key=lambda r: r[2])


def plate_orientations(scene, plate_stl):
    """name -> rotation (mesh mm -> print) for every PARTS object on the upstream plate."""
    plate = [c for c in components(load_stl(plate_stl)) if area(c) > 100.0]  # no brims
    qs = [(sample(c, 8000, 1), area(c)) for c in plate]
    out, used = {}, set()
    for name in PARTS:
        src = scene.objects.get(name)
        if src is None or "so101" not in name:
            continue
        T = mesh_tris_mm(src)
        ap = area(T)
        # Same CAD part, different tessellation: surface areas agree to ~0.1 %.
        i = min((k for k in range(len(qs)) if k not in used), key=lambda k: abs(qs[k][1] - ap))
        if abs(qs[i][1] - ap) > 0.02 * ap:
            print(f"PRINTBED {name}: no plate part with its area, laying it flat instead")
            continue
        R, _, rms = register(sample(T, 1500, 0), qs[i][0])
        used.add(i)
        print(f"PRINTBED {name}: plate part {i}, ICP rms {rms:.3f} mm")
        out[name] = R
    return out


def rot_to(a, b):
    """Rotation matrix taking unit vector a to unit vector b."""
    v, c = np.cross(a, b), float(a @ b)
    if c < -0.999999:
        axis = np.cross(a, [1, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1, 0])
        axis /= np.linalg.norm(axis)
        return 2 * np.outer(axis, axis) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def lay_flat(T, tol=0.05):
    """Rotation (mesh mm -> print) putting the flat face with the most contact area on
    the bed, footprint long side along X. Returns (R, contact mm^2)."""
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    a = 0.5 * np.linalg.norm(n, axis=1)
    ok = a > 1e-9
    T, n, a = T[ok], n[ok] / (2 * a[ok, None]), a[ok]
    # Candidate down directions: face normals, merged to ~1 degree, largest area first.
    keys, inv = np.unique(np.round(n * 60), axis=0, return_inverse=True)
    tot = np.bincount(inv.ravel(), a)
    best = (-1.0, None)
    for k in np.argsort(-tot)[:60]:
        d = n[inv.ravel() == k].mean(0)
        d /= np.linalg.norm(d)
        h = T @ d
        on = (h.min(1) >= h.max() - tol) & (n @ d > math.cos(math.radians(2)))
        ca = float(a[on].sum())
        if ca > best[0]:
            best = (ca, d)
    ca, d = best
    R = rot_to(d, np.array([0.0, 0.0, -1.0]))
    xy = (T.reshape(-1, 3) @ R.T)[:, :2]
    _, V = np.linalg.eigh(np.cov(xy.T))
    ang = math.atan2(V[1, 1], V[0, 1])
    c, s = math.cos(-ang), math.sin(-ang)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R, ca


def shelf_pack(items, bed_w, bed_d, gap=8.0):
    """items: (key, w, d) mm. Rows from the front-left corner; a new bed when full.
    Returns key -> (bed index, x, y)."""
    out, bed, x, y, row = {}, 0, gap, gap, 0.0
    for key, w, d in sorted(items, key=lambda it: -it[2]):
        if x + w + gap > bed_w:
            x, y, row = gap, y + row + gap, 0.0
        if y + d + gap > bed_d:
            bed, x, y, row = bed + 1, gap, gap, 0.0
        out[key] = (bed, x, y)
        x += w + gap
        row = max(row, d)
    return out


# ---------------------------------------------------------------------------- scene


def bed_material():
    m = bpy.data.materials.get("print_bed_textured_pei")
    if m:
        return m
    m = bpy.data.materials.new("print_bed_textured_pei")
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 4000.0  # powder-coat grain, ~0.25 mm
    noise.inputs["Detail"].default_value = 4.0
    nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.6
    bump.inputs["Distance"].default_value = 0.0001
    nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], b.inputs["Normal"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (0.020, 0.018, 0.015, 1)
    ramp.color_ramp.elements[1].color = (0.075, 0.060, 0.035, 1)
    nt.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], b.inputs["Base Color"])
    b.inputs["Metallic"].default_value = 0.35
    b.inputs["Roughness"].default_value = 0.55
    return m


def add_bed(coll, index):
    w, d = BED_SIZE_MM[0] / 1000, BED_SIZE_MM[1] / 1000
    x0 = index * (BED_SIZE_MM[0] + BED_GAP_MM) / 1000
    me = bpy.data.meshes.new(f"print_bed_{index}")
    t = 0.0006
    v = [(x0 + x, y, z) for z in (-t, 0) for (x, y) in ((0, 0), (w, 0), (w, d), (0, d))]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me.from_pydata(v, [], f)
    me.materials.append(bed_material())
    ob = bpy.data.objects.new(me.name, me)
    coll.objects.link(ob)


def print_scene(world):
    sc = bpy.data.scenes.get(SCENE) or bpy.data.scenes.new(SCENE)
    sc.render.engine = "CYCLES"
    sc.world = world
    sc.unit_settings.system, sc.unit_settings.scale_length = "METRIC", 1.0
    coll = bpy.data.collections.get(COLLECTION)
    if coll is None:
        coll = bpy.data.collections.new(COLLECTION)
        sc.collection.children.link(coll)
    for ob in list(coll.objects):
        bpy.data.objects.remove(ob)
    return sc, coll


def build(scene, slicefield_dir, plate_stl, layer_h=0.2):
    """Make the print-bed scene and give every printed part its FDM material."""
    sys.path.insert(0, slicefield_dir)
    from fdm_slicefield import core as sf  # noqa: E402

    sc, coll = print_scene(scene.world)
    on_plate = plate_orientations(scene, plate_stl)
    placed, sizes = {}, []
    for name in PARTS:
        src = scene.objects.get(name)
        if src is None:
            print(f"PRINTBED skip {name}: not in scene")
            continue
        T = mesh_tris_mm(src)
        if name in on_plate:
            R = on_plate[name]
        else:
            R, ca = lay_flat(T)
            print(f"PRINTBED {name}: flat face down, contact {ca:.0f} mm^2")
        P = T.reshape(-1, 3) @ R.T
        placed[name] = (R, P.min(0))
        sizes.append((name, *np.ptp(P, 0)[:2]))
    spots = shelf_pack(sizes, *BED_SIZE_MM)
    for i in range(max(b for b, _, _ in spots.values()) + 1):
        add_bed(coll, i)

    copies = {}
    for name, (R, pmin) in placed.items():
        src = scene.objects[name]
        bed, x, y = spots[name]
        t = np.array([bed * (BED_SIZE_MM[0] + BED_GAP_MM) + x, y, 0.0]) - pmin
        cp = bpy.data.objects.new("bed_" + name.removesuffix("_mesh").removeprefix("mj_"),
                                  src.data)
        coll.objects.link(cp)
        M = np.eye(4)
        M[:3, :3] = R * src.matrix_world.to_scale()[0]
        M[:3, 3] = t / 1000.0
        cp.matrix_world = Matrix(M.tolist())
        copies[name] = cp

    # Slice on the bed, then share the result with the render scene.
    groups = {}
    for fil, look in FILAMENTS.items():
        ng = sf.settings_group(f"FDM {fil}")
        sf.setting_socket(ng, "color").default_value = (*srgb_to_linear(look["color"]), 1.0)
        sf.setting_socket(ng, "roughness").default_value = look["roughness"]
        sf.setting_socket(ng, "subsurface").default_value = look["subsurface"]
        groups[fil] = ng
    with bpy.context.temp_override(scene=sc, view_layer=sc.view_layers[0]):
        for name, cp in copies.items():
            sf.apply_to(cp, h=layer_h, settings=groups[PARTS[name]], mm_per_unit=1000.0,
                        pack=True)
    for name, cp in copies.items():
        share_material(cp, scene, sf)
    return sc


def share_material(cp, scene, sf):
    """Give the bed copy's FDM material to every render-scene user of its mesh (e.g. both
    finger carriers), on the mesh and on each object's slot, whichever the add-on used."""
    mat = next(s.material for s in cp.material_slots if s.material and s.material.get("fdm_sf"))
    users = [o for o in scene.objects if o.type == "MESH" and o.data == cp.data]
    cp.data.materials.clear()
    cp.data.materials.append(mat)
    for o in (cp, *users):
        o.material_slots[0].link = "OBJECT"
        o.material_slots[0].material = mat
    for o in users:
        sf.ensure_phong_modifier(o)
        if o.name in DEFORMED:
            rest_pose_shading(o)
            cp.add_rest_position_attribute = True  # same material


def rest_pose_shading(obj):
    """Armature-deformed part: shade from the rest pose so the print pattern sticks to the
    skin. Phong data is stored before the Armature modifier and the material reads the
    rest position instead of the deformed object coordinates."""
    mod = next(m for m in obj.modifiers if m.type == "NODES" and m.node_group
               and m.node_group.name.startswith("FDM Phong"))
    mod.use_pin_to_last = False
    obj.modifiers.move(list(obj.modifiers).index(mod), 0)
    obj.add_rest_position_attribute = True
    for slot in obj.material_slots:
        nt = slot.material.node_tree
        if any(n.bl_idname == "ShaderNodeAttribute" and n.attribute_name == "rest_position"
               for n in nt.nodes):
            continue  # already patched
        for tc in [n for n in nt.nodes if n.bl_idname == "ShaderNodeTexCoord"]:
            links = list(tc.outputs["Object"].links)
            if not links:
                continue
            att = nt.nodes.new("ShaderNodeAttribute")
            att.attribute_type, att.attribute_name = "GEOMETRY", "rest_position"
            att.location = tc.location + Vector((0, -120))
            for lk in links:
                nt.links.new(att.outputs["Vector"], lk.to_socket)
