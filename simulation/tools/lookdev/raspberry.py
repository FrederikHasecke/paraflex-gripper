"""Raspberry look: wet, translucent drupelets and their hairs.

A ripe raspberry is an aggregate of drupelets. Each has a thin glossy cuticle over
red, strongly scattering flesh, and carries the dried style of its flower: a pale,
straw-coloured thread a few millimetres long. Fine short trichomes between the
drupelets give the fruit its slight bloom.

The MuJoCo berry is 46 rigid drupelet spheres around a core. The hairs are Curves
objects parented to each drupelet, built in its local frame, so they follow the
squish exactly.
"""
import math

import bpy
import numpy as np
from mathutils import Vector

DRUPELET_MAT = "raspberry_drupelet"
CORE_MAT = "raspberry_core"
STYLE_MAT = "raspberry_style"
TRICHOME_MAT = "raspberry_trichome"
HAIR_COLLECTION = "Raspberry Hair"


def _node(nt, kind, loc, **props):
    n = nt.nodes.new(kind)
    n.location = loc
    for k, v in props.items():
        setattr(n, k, v)
    return n


def drupelet_material():
    m = bpy.data.materials.get(DRUPELET_MAT) or bpy.data.materials.new(DRUPELET_MAT)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    L = nt.links
    out = _node(nt, "ShaderNodeOutputMaterial", (1400, 0))
    b = _node(nt, "ShaderNodeBsdfPrincipled", (1100, 0))
    L.new(b.outputs[0], out.inputs["Surface"])
    tc = _node(nt, "ShaderNodeTexCoord", (-900, 0))
    info = _node(nt, "ShaderNodeObjectInfo", (-900, -300))

    # Per-drupelet colour: deep crimson to bright raspberry red, a few slightly underripe.
    ramp = _node(nt, "ShaderNodeValToRGB", (-500, 200))
    e = ramp.color_ramp.elements
    e[0].position, e[0].color = 0.0, (0.15, 0.002, 0.020, 1)
    e[1].position, e[1].color = 0.85, (0.44, 0.008, 0.075, 1)
    e3 = e.new(1.0)
    e3.color = (0.52, 0.03, 0.09, 1)
    L.new(info.outputs["Random"], ramp.inputs["Fac"])

    # Darker towards the style scar (the drupelet's outer pole, stored per object).
    pole = _node(nt, "ShaderNodeAttribute", (-900, -520), attribute_type="OBJECT",
                 attribute_name="rb_outward")
    nrm = _node(nt, "ShaderNodeVectorMath", (-700, -420), operation="NORMALIZE")
    L.new(tc.outputs["Normal"], nrm.inputs[0])
    dot = _node(nt, "ShaderNodeVectorMath", (-500, -420), operation="DOT_PRODUCT")
    L.new(nrm.outputs[0], dot.inputs[0])
    L.new(pole.outputs["Vector"], dot.inputs[1])
    scar = _node(nt, "ShaderNodeMapRange", (-300, -420))
    scar.inputs["From Min"].default_value, scar.inputs["From Max"].default_value = 0.990, 0.998
    L.new(dot.outputs["Value"], scar.inputs["Value"])
    mix_scar = _node(nt, "ShaderNodeMix", (-100, 200), data_type="RGBA", blend_type="MIX")
    L.new(scar.outputs["Result"], mix_scar.inputs["Factor"])
    L.new(ramp.outputs["Color"], mix_scar.inputs["A"])
    mix_scar.inputs["B"].default_value = (0.12, 0.02, 0.012, 1)

    # Crevices between drupelets: local AO darkens and deepens the red.
    ao = _node(nt, "ShaderNodeAmbientOcclusion", (-100, -100), only_local=True, samples=8)
    ao.inputs["Distance"].default_value = 0.0015
    crev = _node(nt, "ShaderNodeMix", (150, 200), data_type="RGBA", blend_type="MULTIPLY")
    L.new(mix_scar.outputs["Result"], crev.inputs["A"])
    aoc = _node(nt, "ShaderNodeMapRange", (100, -100))
    aoc.inputs["To Min"].default_value = 0.35
    L.new(ao.outputs["AO"], aoc.inputs["Value"])
    L.new(aoc.outputs["Result"], crev.inputs["B"])
    crev.inputs["Factor"].default_value = 1.0
    L.new(crev.outputs["Result"], b.inputs["Base Color"])

    # Flesh: long red, short green/blue scattering, millimetre scale.
    b.subsurface_method = "RANDOM_WALK_SKIN"
    b.inputs["Subsurface Weight"].default_value = 1.0
    b.inputs["Subsurface Radius"].default_value = (1.0, 0.06, 0.14)
    b.inputs["Subsurface Scale"].default_value = 0.0022
    b.inputs["IOR"].default_value = 1.36
    b.inputs["Roughness"].default_value = 0.42
    # Waxy, wet cuticle.
    b.inputs["Coat Weight"].default_value = 0.45
    b.inputs["Coat Roughness"].default_value = 0.16
    b.inputs["Coat IOR"].default_value = 1.45
    # Bloom of fine trichomes.
    b.inputs["Sheen Weight"].default_value = 0.18
    b.inputs["Sheen Roughness"].default_value = 0.4
    b.inputs["Sheen Tint"].default_value = (1.0, 0.75, 0.80, 1)

    # Surface: cellular epidermis plus slight irregular lumpiness.
    vor = _node(nt, "ShaderNodeTexVoronoi", (-500, -700), feature="SMOOTH_F1")
    vor.inputs["Scale"].default_value = 28.0
    L.new(tc.outputs["Object"], vor.inputs["Vector"])
    noise = _node(nt, "ShaderNodeTexNoise", (-500, -950))
    noise.inputs["Scale"].default_value = 3.0
    noise.inputs["Detail"].default_value = 3.0
    L.new(tc.outputs["Object"], noise.inputs["Vector"])
    b1 = _node(nt, "ShaderNodeBump", (-100, -950))
    b1.inputs["Strength"].default_value = 0.12
    b1.inputs["Distance"].default_value = 0.0004
    L.new(noise.outputs["Fac"], b1.inputs["Height"])
    b2 = _node(nt, "ShaderNodeBump", (150, -750))
    b2.inputs["Strength"].default_value = 0.12
    b2.inputs["Distance"].default_value = 0.00002
    L.new(vor.outputs["Distance"], b2.inputs["Height"])
    L.new(b1.outputs["Normal"], b2.inputs["Normal"])
    L.new(b2.outputs["Normal"], b.inputs["Normal"])
    L.new(b1.outputs["Normal"], b.inputs["Coat Normal"])
    return m


def core_material():
    m = bpy.data.materials.get(CORE_MAT) or bpy.data.materials.new(CORE_MAT)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.10, 0.004, 0.012, 1)
    b.subsurface_method = "RANDOM_WALK_SKIN"
    b.inputs["Subsurface Weight"].default_value = 0.6
    b.inputs["Subsurface Radius"].default_value = (1.0, 0.15, 0.1)
    b.inputs["Subsurface Scale"].default_value = 0.002
    b.inputs["Roughness"].default_value = 0.5
    return m


def hair_material(name, root, tip, melanin_rough):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = _node(nt, "ShaderNodeOutputMaterial", (600, 0))
    hair = _node(nt, "ShaderNodeBsdfHairPrincipled", (300, 0), parametrization="COLOR")
    hair.inputs["Roughness"].default_value = melanin_rough
    hair.inputs["Radial Roughness"].default_value = 0.5
    hair.inputs["Coat"].default_value = 0.1
    hair.inputs["IOR"].default_value = 1.5
    info = _node(nt, "ShaderNodeHairInfo", (-400, 0))
    ramp = _node(nt, "ShaderNodeValToRGB", (-100, 0))
    ramp.color_ramp.elements[0].color = (*root, 1)
    ramp.color_ramp.elements[1].color = (*tip, 1)
    nt.links.new(info.outputs["Intercept"], ramp.inputs["Fac"])
    jitter = _node(nt, "ShaderNodeHueSaturation", (100, 0))
    nt.links.new(ramp.outputs["Color"], jitter.inputs["Color"])
    vr = _node(nt, "ShaderNodeMapRange", (-100, -250))
    vr.inputs["To Min"].default_value, vr.inputs["To Max"].default_value = 0.8, 1.15
    nt.links.new(info.outputs["Random"], vr.inputs["Value"])
    nt.links.new(vr.outputs["Result"], jitter.inputs["Value"])
    nt.links.new(jitter.outputs["Color"], hair.inputs["Color"])
    nt.links.new(hair.outputs[0], out.inputs["Surface"])
    return m


def _frame(d):
    d = d / np.linalg.norm(d)
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(d, a)
    u /= np.linalg.norm(u)
    return u, np.cross(d, u)


def _strand(rng, root, d, length, n, curl, wander):
    """Points of a hair from root along d, bending with a steady curl and random wander."""
    u, v = _frame(d)
    phi = rng.uniform(0, 2 * math.pi)
    bend = math.cos(phi) * u + math.sin(phi) * v
    pts, p, t = [root], root.copy(), d.copy()
    seg = length / (n - 1)
    for _ in range(n - 1):
        t = t + curl * seg * bend + wander * rng.normal(size=3) * math.sqrt(seg)
        t /= np.linalg.norm(t)
        p = p + seg * t
        pts.append(p.copy())
    return np.array(pts)


def hair_for(drupelet, outward, rng, n_trichomes=32):
    """Curves object in drupelet-local units (unit sphere; the object scale makes mm)."""
    r_mm = drupelet.matrix_world.to_scale()[0] * 1000.0
    mm = 1.0 / r_mm  # local units per mm
    curves, mats = [], []
    # The style: one per drupelet, from the outer pole, tilted and curled.
    u, v = _frame(outward)
    tilt = math.radians(rng.uniform(5, 40))
    phi = rng.uniform(0, 2 * math.pi)
    d0 = math.cos(tilt) * outward + math.sin(tilt) * (math.cos(phi) * u + math.sin(phi) * v)
    root = outward * 0.97
    style = _strand(rng, root, d0, rng.uniform(2.0, 4.5) * mm, 10,
                    curl=rng.uniform(0.1, 0.5) / mm, wander=0.15)  # curl: rad/mm
    curves.append((style, rng.uniform(0.050, 0.070) * mm, 0.55))
    mats.append(0)
    # Trichomes: short, very fine, over the exposed hemisphere.
    for _ in range(n_trichomes):
        while True:
            p = rng.normal(size=3)
            p /= np.linalg.norm(p)
            if p @ outward > -0.1:
                break
        d = p + rng.normal(size=3) * 0.35
        d /= np.linalg.norm(d)
        if d @ p < 0.2:
            d = p
        pts = _strand(rng, p * 0.985, d, rng.uniform(0.35, 1.0) * mm, 4,
                      curl=0.6 / mm, wander=0.1)
        curves.append((pts, 0.008 * mm, 0.5))
        mats.append(1)

    hc = bpy.data.hair_curves.new(f"{drupelet.name}_hair")
    hc.add_curves([len(c[0]) for c in curves])
    pos, rad = [], []
    for pts, r0, taper in curves:
        k = len(pts)
        pos.extend(pts.tolist())
        rad.extend((r0 * (1 - taper * i / (k - 1))) for i in range(k))
    hc.attributes["position"].data.foreach_set("vector", np.ravel(pos))
    ra = hc.attributes.get("radius") or hc.attributes.new("radius", "FLOAT", "POINT")
    ra.data.foreach_set("value", rad)
    mi = hc.attributes.get("material_index") or hc.attributes.new("material_index", "INT",
                                                                    "CURVE")
    mi.data.foreach_set("value", mats)
    hc.materials.append(bpy.data.materials[STYLE_MAT])
    hc.materials.append(bpy.data.materials[TRICHOME_MAT])
    ob = bpy.data.objects.new(hc.name, hc)
    ob.parent = drupelet
    ob.matrix_parent_inverse.identity()
    ob.matrix_basis.identity()
    return ob


def build(scene, seed=7):
    drupelets = sorted((o for o in scene.objects if o.type == "MESH"
                        and o.name.startswith("mj_raspberry_drupelet")), key=lambda o: o.name)
    core = scene.objects.get("mj_raspberry_core_mesh")
    if not drupelets or core is None:
        print("RASPBERRY: no berry in scene")
        return
    dm = drupelet_material()
    core.data.materials.clear()
    core.data.materials.append(core_material())
    hair_material(STYLE_MAT, (0.70, 0.58, 0.42), (0.36, 0.22, 0.11), 0.35)
    hair_material(TRICHOME_MAT, (0.85, 0.80, 0.74), (0.75, 0.70, 0.64), 0.45)

    coll = bpy.data.collections.get(HAIR_COLLECTION)
    if coll is None:
        coll = bpy.data.collections.new(HAIR_COLLECTION)
        scene.collection.children.link(coll)
    for ob in list(coll.objects):
        data = ob.data
        bpy.data.objects.remove(ob)
        if data.users == 0:
            bpy.data.hair_curves.remove(data)

    frame = scene.frame_current
    scene.frame_set(scene.frame_start)  # berry at rest on the plate
    c = core.matrix_world.translation
    rng = np.random.default_rng(seed)
    meshes = set()
    for o in drupelets:
        if o.data.name not in meshes:  # the unit sphere is shared by all drupelets
            o.data.materials.clear()
            o.data.materials.append(dm)
            meshes.add(o.data.name)
        for slot in o.material_slots:
            slot.link = "DATA"
        local_core = o.matrix_world.inverted() @ c
        out = -np.array(local_core.normalized())
        o["rb_outward"] = out.tolist()
        coll.objects.link(hair_for(o, out, rng))
    scene.frame_set(frame)
    print(f"RASPBERRY: {len(drupelets)} drupelets with hair")
