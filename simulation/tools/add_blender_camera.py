"""Add (or reset) the wrist camera as a Blender camera at the lens.

Run inside Blender with BLEND/paraflex-gripper.blend open:
Scripting workspace -> Open -> this file -> Run Script. Then save the .blend.

It creates the camera object 'paraflex_wrist_camera' from
simulation/assets/paraflex/camera.json, or from camera_default.json (written by
build_models.py) if there is no camera.json yet. Move and rotate it onto the
real lens, then run export_meshes.py: it writes the pose and field of view to
camera.json, and build_models.py uses that for the MuJoCo camera.

Blender cameras look along their local -Z with +Y as image up, the same
convention as MuJoCo cameras, so what you see through it (Numpad 0) is what
the simulated wrist camera renders.
"""
import json
import math
import os

import bpy
from mathutils import Matrix, Vector

NAME = "paraflex_wrist_camera"
here = os.path.dirname(bpy.data.filepath) or os.getcwd()
ROOT = os.path.dirname(here) if os.path.basename(here) == "BLEND" else here
ASSETS = os.path.join(ROOT, "simulation", "assets", "paraflex")

src = next(p for p in (os.path.join(ASSETS, "camera.json"),
                       os.path.join(ASSETS, "camera_default.json")) if os.path.exists(p))
with open(src) as f:
    c = json.load(f)

fwd = Vector(c["forward"]).normalized()
up = Vector(c["up"])
up = (up - up.dot(fwd) * fwd).normalized()
right = fwd.cross(up)
M = Matrix((
    (right.x, up.x, -fwd.x, c["pos_mm"][0]),
    (right.y, up.y, -fwd.y, c["pos_mm"][1]),
    (right.z, up.z, -fwd.z, c["pos_mm"][2]),
    (0, 0, 0, 1),
))

obj = bpy.data.objects.get(NAME)
if obj is None:
    obj = bpy.data.objects.new(NAME, bpy.data.cameras.new(NAME))
    bpy.context.scene.collection.objects.link(obj)
obj.matrix_world = M
cam = obj.data
cam.sensor_fit = "VERTICAL"
cam.lens = cam.sensor_height / 2 / math.tan(math.radians(c["fovy_deg"]) / 2)
cam.clip_start, cam.clip_end = 1.0, 5000.0    # scene units are mm
cam.display_size = 15.0
r = bpy.context.scene.render
r.resolution_x, r.resolution_y = c["resolution"]
r.resolution_percentage = 100
print(f"placed '{NAME}' from {os.path.relpath(src, ROOT)}: lens at {c['pos_mm']} mm, "
      f"fovy {c['fovy_deg']} deg")
