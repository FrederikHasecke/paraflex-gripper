"""Look-dev pass for the imported raspberry animation (run after import_mujoco_animation.py).

    blender -b render.blend --python simulation/tools/lookdev_blender.py -- \
        --assets ~/Downloads/polyhaven --slicefield /path/to/slicefield --save out.blend

- Raspberry: wet, translucent drupelet shader; dried styles and fine trichomes as hair
  curves parented to each drupelet (lookdev/raspberry.py).
- Printed parts (all white PLA, fins orange TPU): a "Print Bed" scene holds a copy of
  every printed part in print orientation (SO-101 parts as on the upstream Ender plate,
  the rest on a flat face); the FDM SliceField add-on slices them there. The copies
  share mesh data with the animated parts, so those get the same layer lines
  (lookdev/printbed.py).
- Room: interior HDRI, oak desk at real size (its top is MuJoCo's z = 0 plane), glazed
  plates, plastered walls, laminate floor, desk clutter and a clamp-on desk lamp with a
  warm spot light; plus an `overview_cam` (lookdev/set_dressing.py).

The scene camera, render and camera-twin settings are left alone. Assets are Poly Haven
CC0 files; set_dressing.ASSETS lists the ids and resolutions. Slicing takes ~8 min;
--skip-slicing keeps the print bed and materials already in the file.
"""
import argparse
import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lookdev import printbed, raspberry, set_dressing  # noqa: E402


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--assets", default=os.path.expanduser("~/Downloads/polyhaven"))
    ap.add_argument("--slicefield", required=True, help="checkout of the slicefield add-on")
    ap.add_argument("--scene", default="Scene")
    ap.add_argument("--layer", type=float, default=0.2, help="layer height, mm")
    ap.add_argument("--skip-slicing", action="store_true")
    ap.add_argument("--save", required=True)
    a = ap.parse_args(argv)
    scene = bpy.data.scenes[a.scene]
    raspberry.build(scene)
    set_dressing.build(scene, os.path.expanduser(a.assets))
    if a.skip_slicing and bpy.data.scenes.get(printbed.SCENE):
        bpy.data.scenes[printbed.SCENE].world = scene.world
    else:
        repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        printbed.build(scene, a.slicefield, os.path.join(repo, printbed.PLATE_STL), a.layer)
    if bpy.context.window:
        bpy.context.window.scene = scene
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.save))
    print(f"LOOKDEV saved {a.save}")


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
