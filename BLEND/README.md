# Blender source scene

`paraflex-gripper.blend` is the source of every ParaFlex mesh: the print
files in `STL/` and, through `simulation/tools/export_meshes.py`, the
simulation meshes. Record each remixed part's source and modifications in the
`.changes.md` beside its STL; see [CONTRIBUTING.md](../CONTRIBUTING.md).

`paraflex-touch-sensor.blend` holds the optional touch-sensor parts (the
Hall-sensor ear and its screw variant, the two magnet fins and the camera
mount with the XIAO pocket) in the same assembly frame, with the gripper linked from
`paraflex-gripper.blend` for context. Their build scripts are text blocks in
the file. Export the parts to `STL/` in their print frames with:

    blender -b BLEND/paraflex-touch-sensor.blend --python-text export_touch_sensor.py
