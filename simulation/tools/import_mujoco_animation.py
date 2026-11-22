"""Import the animation written by export_animation.py into Blender.

    blender -b --python simulation/tools/import_mujoco_animation.py -- \
        simulation/export/raspberry [--save out.blend] [--sim-dir simulation]

or in the Scripting workspace: set EXPORT_DIR below and run the script.

For every exported geom it creates an Empty named ``mj_<geom>`` that carries
MuJoCo's motion (one keyframe per exported frame), with the mesh as its child:

* mesh geoms get the original STL, scaled as in MuJoCo. To use your own
  high-fidelity mesh of a part, delete the child and parent your object to
  the Empty (clear its parent inverse; Empties are in metres, so a mesh
  modelled in mm needs scale 0.001);
* primitives (plates, desk, raspberry core and drupelets) get a primitive mesh.
  Swap the raspberry for your own berry the same way, or keep the drupelets
  and add your berry to the ``mj_raspberry_core`` Empty;
* the two soft fins are meshes at the origin with a Mesh Cache modifier that
  replays MuJoCo's deformed vertices from the .pc2 files, so they bend like
  the simulation. Give them any shader; do not move or parent them.
* the wrist camera is ``mj_wrist_cam``, with MuJoCo's field of view.

Materials are plain placeholders named after the MuJoCo materials: replace
them. Everything lands in the collection ``MuJoCo``; re-running the import
removes and rebuilds that collection, so keep your own objects outside it.
"""
import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np

EXPORT_DIR = None   # set when running from the Scripting workspace
SIM_DIR = None      # where the STL paths in the manifest are relative to
SAVE = None


def parse_argv():
    global EXPORT_DIR, SIM_DIR, SAVE
    if "--" in sys.argv:
        a = sys.argv[sys.argv.index("--") + 1:]
        EXPORT_DIR = Path(a[0])
        if "--save" in a:
            SAVE = a[a.index("--save") + 1]
        if "--sim-dir" in a:
            SIM_DIR = Path(a[a.index("--sim-dir") + 1])


def get_material(cache, name, rgba):
    key = name or tuple(round(c, 3) for c in rgba)
    if key not in cache:
        mat = bpy.data.materials.new(name or "mj_%.2f_%.2f_%.2f" % tuple(rgba[:3]))
        mat.diffuse_color = rgba
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = rgba
        cache[key] = mat
    return cache[key]


def primitive_mesh(kind):
    """Unit-size mesh; the object's scale applies MuJoCo's size."""
    import bmesh
    bm = bmesh.new()
    if kind in ("sphere", "ellipsoid"):
        bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=12, radius=1.0)
    elif kind == "box":
        bmesh.ops.create_cube(bm, size=2.0)
    elif kind in ("cylinder", "capsule"):
        bmesh.ops.create_cone(bm, cap_ends=True, segments=48, radius1=1.0, radius2=1.0, depth=2.0)
    elif kind == "plane":
        bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=1.0)
    me = bpy.data.meshes.new(f"mj_unit_{kind}")
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = kind in ("sphere", "ellipsoid")
    return me


def primitive_scale(kind, size):
    if kind == "sphere":
        return (size[0],) * 3
    if kind == "plane":
        return (5.0, 5.0, 1.0) if size[0] == 0 else (size[0], size[1], 1.0)
    if kind in ("cylinder", "capsule"):
        return (size[0], size[0], size[1])
    return tuple(size[:3])   # ellipsoid, box


def animate(obj, frames, channels):
    """Keyframes for all frames at once (much faster than keyframe_insert).

    channels maps an rna path ("location") to an array (frames, components).
    """
    ad = obj.animation_data_create()
    act = bpy.data.actions.new(f"{obj.name}Action")
    ad.action = act
    if hasattr(act, "slots"):   # layered actions, Blender 4.4+
        slot = act.slots.new("OBJECT", obj.name)
        ad.action_slot = slot
        bag = act.layers.new("Layer").strips.new(type="KEYFRAME").channelbag(slot, ensure=True)
        new_fc = lambda path, i: bag.fcurves.new(path, index=i)
    else:
        new_fc = lambda path, i: act.fcurves.new(path, index=i)
    for path, values in channels.items():
        for i in range(values.shape[1]):
            fc = new_fc(path, i)
            fc.keyframe_points.add(len(frames))
            co = np.empty(2 * len(frames))
            co[0::2], co[1::2] = frames, values[:, i]
            fc.keyframe_points.foreach_set("co", co)
            fc.keyframe_points.foreach_set("interpolation", [1] * len(frames))   # linear
            fc.update()


def main():
    parse_argv()
    if EXPORT_DIR is None:
        raise SystemExit("Set EXPORT_DIR or pass the export directory after --")
    man = json.loads((EXPORT_DIR / "manifest.json").read_text())
    anim = np.load(EXPORT_DIR / "animation.npz")
    sim_dir = SIM_DIR or Path(man["sim_dir"])
    nf, fps = man["frames"], man["fps"]
    frames = np.arange(1, nf + 1, dtype=float)

    old = bpy.data.collections.get("MuJoCo")
    if old:
        for o in list(old.all_objects):
            bpy.data.objects.remove(o, do_unlink=True)
        bpy.data.collections.remove(old)
    col = bpy.data.collections.new("MuJoCo")
    bpy.context.scene.collection.children.link(col)
    scene = bpy.context.scene
    scene.render.fps = fps
    scene.frame_start, scene.frame_end = 1, nf
    scene.unit_settings.system = "METRIC"

    mats, stls, prims = {}, {}, {}
    pos, quat = anim["pos"], anim["quat"]
    for i, g in enumerate(man["geoms"]):
        empty = bpy.data.objects.new("mj_" + g["name"], None)
        empty.empty_display_type, empty.empty_display_size = "ARROWS", 0.005
        empty.rotation_mode = "QUATERNION"
        col.objects.link(empty)
        if np.ptp(pos[:, i], axis=0).max() < 1e-9 and np.ptp(quat[:, i], axis=0).max() < 1e-9:
            empty.location, empty.rotation_quaternion = pos[0, i], quat[0, i]
        else:
            animate(empty, frames, {"location": pos[:, i], "rotation_quaternion": quat[:, i]})

        mat = get_material(mats, g["material"], g["rgba"])
        if g["type"] == "mesh":
            path = sim_dir / g["mesh_file"]
            if g["mesh"] not in stls:
                before = set(bpy.data.objects)
                bpy.ops.wm.stl_import(filepath=str(path))
                tmp = next(o for o in bpy.data.objects if o not in before)
                stls[g["mesh"]] = tmp.data
                bpy.data.objects.remove(tmp, do_unlink=True)
            me = stls[g["mesh"]]
            scale = g["mesh_scale"]
        else:
            kind = g["type"]
            if kind not in prims:
                prims[kind] = primitive_mesh(kind)
            me = prims[kind]
            scale = primitive_scale(kind, g["size"])
        child = bpy.data.objects.new(empty.name + "_mesh", me)
        child.parent, child.scale = empty, scale
        if not me.materials:   # one slot; each object picks its own material
            me.materials.append(None)
        child.material_slots[0].link = "OBJECT"
        child.material_slots[0].material = mat
        col.objects.link(child)

    for s in man["skins"]:
        faces = anim[s["faces"]]
        pc2 = EXPORT_DIR / s["pc2"]
        raw = np.fromfile(pc2, dtype="<f4", offset=12 + 4 * 5).reshape(nf, s["points"], 3)
        me = bpy.data.meshes.new(s["name"])
        me.from_pydata(raw[0].tolist(), [], faces.tolist())
        me.update()
        for p in me.polygons:
            p.use_smooth = True
        ob = bpy.data.objects.new(s["name"], me)
        ob.data.materials.append(get_material(mats, s["material"], s["rgba"]))
        col.objects.link(ob)
        mod = ob.modifiers.new("MuJoCo deformation", "MESH_CACHE")
        mod.cache_format = "PC2"
        mod.filepath = str(pc2)
        mod.time_mode = "FRAME"
        mod.play_mode = "SCENE"
        mod.frame_start = 1.0
        mod.deform_mode = "OVERWRITE"
        mod.interpolation = "LINEAR"

    cam_d = bpy.data.cameras.new("mj_wrist_cam")
    cam_d.sensor_fit = "VERTICAL"
    cam_d.sensor_height = 24.0
    cam_d.lens = 12.0 / math.tan(math.radians(man["camera"]["fovy_deg"]) / 2)
    cam = bpy.data.objects.new("mj_wrist_cam", cam_d)
    cam.rotation_mode = "QUATERNION"
    col.objects.link(cam)
    animate(cam, frames, {"location": anim["cam_pos"], "rotation_quaternion": anim["cam_quat"]})
    res = man["camera"]["resolution"]
    scene.render.resolution_x, scene.render.resolution_y = res

    scene.frame_set(1)
    print(f"imported {len(man['geoms'])} geoms, {len(man['skins'])} soft skins, {nf} frames at {fps} fps")
    if SAVE:
        bpy.ops.wm.save_as_mainfile(filepath=str(SAVE))
        print("saved", SAVE)


main()
