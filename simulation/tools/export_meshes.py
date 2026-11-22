"""Export the ParaFlex simulation meshes from the Blender scene.

Run from the repository root:

    blender -b BLEND/paraflex-gripper.blend --python simulation/tools/export_meshes.py

Every mesh is written in the *ParaFlex assembly frame* (the frame of
STL/paraflex-body.stl, millimetres, jaws at the fully open pose):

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
    "SO-ARM101_camera_wrist_mount": "camera_mount.stl",
}
# Optional Blender camera placed at the wrist-camera lens (see
# simulation/tools/add_blender_camera.py). Exported to camera.json.
CAMERA_OBJECT = "paraflex_wrist_camera"
# Rigid copies of upstream STLs placed in the scene. Their pose in the assembly
# frame is fitted against the raw file and written to <json>, where
# build_models.py picks it up:
#   Blender object -> (raw STL, raw STL unit in mm, output json)
POSES = {
    # Where the camera mount sits; places the upstream wrist camera on it.
    "SO-ARM101_camera_wrist_mount": (
        "STL/SO-ARM101_camera_wrist_mount.stl", 1.0, "camera_mount_pose.json"),
    # The gripper servo: upstream STS3215 mesh (in metres), imported at x1000
    # and moved into place. Only move and rotate it; do not edit the mesh.
    "sts3215_03a_v1": (
        "simulation/assets/so101/sts3215_03a_v1.stl", 1000.0, "servo_pose.json"),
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


def read_stl_vertices(path, scale=1.0):
    """Unique vertices of a binary STL in mm, in first-seen order (like Blender's import)."""
    import struct
    import numpy as np
    with open(path, "rb") as f:
        b = f.read()
    n = struct.unpack("<I", b[80:84])[0]
    tri = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype(
        [("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3).astype(float) * scale
    _, idx = np.unique(tri.round(5), axis=0, return_index=True)
    return tri[np.sort(idx)]


def export_pose(obj_name, raw_stl, scale, json_name):
    """Rigid transform raw STL -> assembly frame (mm), by Kabsch fit."""
    import json
    import numpy as np
    o = bpy.data.objects.get(obj_name)
    if o is None:
        print(f"WARNING no object '{obj_name}': {json_name} not updated")
        return
    B = np.array([tuple(o.matrix_world @ v.co) for v in o.data.vertices])
    A = read_stl_vertices(os.path.join(ROOT, raw_stl), scale)
    if len(A) != len(B):
        print(f"WARNING {obj_name}: vertex count differs from {raw_stl}; "
              f"{json_name} not updated")
        return
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    t = cb - R @ ca
    err = np.abs(A @ R.T + t - B).max()
    if err > 0.01:
        print(f"WARNING {obj_name}: fit error {err:.3f} mm; not a rigid copy of "
              f"{raw_stl}? {json_name} not updated")
        return
    p_raw = "p_raw" if scale == 1.0 else f"(p_raw x {scale:g})"
    path = os.path.join(OUT, json_name)
    with open(path, "w") as f:
        json.dump({"_comment": f"p_assembly = R @ {p_raw} + t (mm); raw = {raw_stl}",
                   "R": (R.round(6) + 0.0).tolist(), "t_mm": (t.round(4) + 0.0).tolist()}, f, indent=2)
    print(f"EXPORTED {obj_name} pose (fit error {err:.5f} mm) -> {os.path.relpath(path, ROOT)}")


def export_camera():
    """Pose and field of view of the Blender camera CAMERA_OBJECT, if present.

    Blender and MuJoCo cameras share the convention: look along local -Z,
    image up is local +Y.
    """
    import json
    import math
    path = os.path.join(OUT, "camera.json")
    cam = bpy.data.objects.get(CAMERA_OBJECT)
    if cam is None or cam.type != "CAMERA":
        print(f"no camera object '{CAMERA_OBJECT}': build_models.py uses the upstream "
              "camera position on the mount")
        return
    M = cam.matrix_world
    r = bpy.context.scene.render
    w, h = r.resolution_x, r.resolution_y
    c = cam.data
    fit = c.sensor_fit if c.sensor_fit != "AUTO" else ("HORIZONTAL" if w >= h else "VERTICAL")
    sensor_h = c.sensor_width * h / w if fit == "HORIZONTAL" else c.sensor_height
    fovy = math.degrees(2 * math.atan(sensor_h / 2 / c.lens))
    data = {
        "_comment": f"From Blender camera '{CAMERA_OBJECT}', assembly frame (mm). "
                    "forward = viewing direction, up = image up.",
        "pos_mm": [round(x, 4) for x in M.translation],
        "forward": [round(-M[i][2], 6) for i in range(3)],
        "up": [round(M[i][1], 6) for i in range(3)],
        "fovy_deg": round(fovy, 3),
        "resolution": [w, h],
    }
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    print(f"EXPORTED camera '{CAMERA_OBJECT}' -> {os.path.relpath(path, ROOT)}")


os.makedirs(OUT, exist_ok=True)
for name, fn in PARTS.items():
    export(name, fn)
for name, args in POSES.items():
    export_pose(name, *args)
export_camera()
