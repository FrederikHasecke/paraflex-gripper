"""Export the ParaFlex simulation meshes from the Blender scene.

Run from the repository root:

    blender -b BLEND/paraflex-gripper.blend --python simulation/tools/export_meshes.py

Every mesh is written in the *ParaFlex assembly frame* (the frame of
STL/body-paraflex.stl, millimetres, jaws at the fully open pose):

    +X  finger direction (away from the wrist)
    +Y  jaw travel; the exported jaw is the +Y jaw
    +Z  camera-mount side
    pinion / wrist-roll axis: parallel to X through (y, z) = (0, 35.19)

Normals are recalculated so every mesh is closed and outward-facing; MuJoCo
derives volumes and inertias from them.
"""
import os
import bmesh
import bpy

# Blender object name -> exported file (simulation/assets/paraflex/<file>)
PARTS = {
    "paraflex_body": "body.stl",
    "paraflex_finger": "finger_carrier.stl",
    "soft_fin": "soft_fin.stl",
    "Gripper_Gear": "pinion.stl",
}

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "simulation", "assets", "paraflex")


def export(obj_name, filename):
    src = bpy.data.objects[obj_name]
    deps = bpy.context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(src.evaluated_get(deps))
    mesh.transform(src.matrix_world)  # bake into the assembly frame
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    tmp = bpy.data.objects.new("_export_" + obj_name, mesh)
    bpy.context.scene.collection.objects.link(tmp)
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    tmp.select_set(True)
    bpy.context.view_layer.objects.active = tmp
    path = os.path.join(OUT, filename)
    bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True,
                          apply_modifiers=False, global_scale=1.0, ascii_format=False)
    bpy.data.objects.remove(tmp)
    print(f"EXPORTED {obj_name} -> {os.path.relpath(path, ROOT)}")


os.makedirs(OUT, exist_ok=True)
for name, fn in PARTS.items():
    export(name, fn)
