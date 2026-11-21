# Simulation models

**Status: first draft.** The models load in MuJoCo and grasp, but the
values marked *ESTIMATE* in [`tools/build_models.py`](tools/build_models.py)
still need to be measured on a real gripper.

| File | What it is |
|---|---|
| `so101_paraflex.xml` | MJCF: SO-101 follower arm with ParaFlex in place of the stock gripper |
| `scene_so101_paraflex.xml` | The arm above with floor and lights. Open this one in the viewer |
| `paraflex_gripper_test.xml` | ParaFlex on its own, on a vertical lift, with a 50 g box to pick up |
| `so101_paraflex.urdf` | URDF of the same robot, for Isaac, PyBullet, ROS or ManiSkill |
| `assets/paraflex/` | ParaFlex meshes in the assembly frame (mm), exported from the `.blend` |
| `assets/so101/` | SO-101 meshes, copied unchanged from upstream (Apache-2.0, `LICENSE`) |

Everything except `assets/paraflex/` is generated. Change the tools, not the
output.

```bash
blender -b BLEND/paraflex-gripper.blend --python simulation/tools/export_meshes.py
python simulation/tools/build_models.py      # needs: pip install mujoco numpy
python simulation/tools/check_models.py      # travel, symmetry, grasp test
python -m mujoco.viewer --mjcf=simulation/scene_so101_paraflex.xml
```

`build_models.py` reads the SO-101 description from
`references/SO-ARM100/Simulation/SO101` at the pinned upstream revision
(`a758567`). Pass `--so101 PATH` to read it from somewhere else.

## How the model works

- **Mount.** The ParaFlex base is fixed to the SO-101 `gripper_link`, the body
  driven by `wrist_roll`. The centre of the rear mounting boss sits on the roll
  axis, on the face where the stock `wrist_roll_follower` mounts.
- **Orientation.** ParaFlex sits 90° about the roll axis from the stock
  gripper. With every arm joint at 0 rad, which is LeRobot's calibrated middle
  pose, it is upright like in the STLs: fingers forward, jaws left and right,
  camera mount on top. The build script derives the rotation from the
  upstream model; `check_models.py` prints the resulting directions.
- **Jaws.** There are two slide joints, `paraflex_left_jaw` and
  `paraflex_right_jaw`. Each joint value is that jaw's opening in metres:
  0 means the fin tips touch and 0.025 means fully open (100 %, a 50 mm
  fin-tip gap, measured). At 0 % the jaws reach −0.0017: when the fin tips
  touch, the fin holders are still 3.4 mm apart, and closing them fully
  squeezes the compliant fins into each other, which preloads the grip. An
  equality constraint couples the right jaw to the left one; this is the rack
  and pinion.
- **Actuator.** `gripper` is a position actuator on the left jaw. Its control
  input is the servo angle in radians, measured from the closed end of the
  calibrated range, and its gains are in N·m, so it uses the same STS3215 gains
  as the other arm joints. The range comes from the LeRobot follower
  calibration (`gripper` 1279–2780 ticks = 0 to 2.303 rad). To convert a
  LeRobot gripper value (0–100 %) use `ctrl = value / 100 × 2.303`, assuming
  100 % is open. The effective pinion radius is the measured jaw travel
  divided by the servo travel: 26.7 mm / 2.303 rad = 11.60 mm. The servo's
  armature, damping and friction are reflected onto the jaw through it.
- **Contact.** The fins use their convex hulls with high friction and soft
  `solref` and `solimp` settings. That stands in for the Fin Ray compliance,
  which the model does not simulate. With nothing between the fins, the
  overtravel at 0 % shows up as the fins overlapping by 3.4 mm, because the
  two jaws do not collide with each other.
- **URDF.** The right jaw `<mimic>`s the left one. URDF has no equivalent of
  `gear`, so a controller has to convert: jaw opening = servo angle × effective
  radius (printed by `build_models.py`; the URDF header states it too).
  MuJoCo ignores `<mimic>` when it loads the URDF; use the MJCF in MuJoCo.

## What you need to do

In order of importance:

1. **Confirm which end is open.** The model assumes LeRobot's 100 % is open.
   If it is closed, set `open_at_range_max = False`.
2. **After recalibrating, update the range:**
   `python simulation/tools/build_models.py --calibration ~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json`.
   Then copy the new ticks into `gripper_range_ticks` so the build stays
   reproducible without your local cache.
3. **Weigh the parts** (`mass_*`): body, one finger carrier, one fin, and the
   pinion. Put the measured values in the README spec table as well.
4. **Check the TCP** (`tcp_mm`). It is currently 90 mm along the finger axis
   from the body origin, near the fin tips. Move it to where you want policies
   and IK to aim.
5. **Optional: tune the grip.** Compare the sim and the real gripper on a few
   objects, using the same command, and adjust `fin_friction`, `fin_solref` and
   `forcerange`. For true Fin Ray deformation, see the follow-ups below.

After each change, rerun `build_models.py` and `check_models.py`, then look at
the result in the viewer.

## Known gaps

- `STL/finger-paraflex.stl` has inconsistent face winding and a small hole
  (3 open edges). The exporter fixes the winding for simulation. The source
  mesh should be repaired in Blender with *Mesh → Clean Up → Fill Holes* and
  *Normals → Recalculate Outside*. `STL/body-paraflex.stl` is closed but
  inside-out, which slicers tolerate and physics engines do not.
- The soft fin is still the upstream XLeRobot fin as positioned in the
  `.blend`; `STL/` has no ParaFlex fin file yet.
- The servo is only a 55 g box for mass. There is no servo visual mesh.
- Collision uses convex hulls of the full parts. That is fine for the fins.
  The concave body and carrier are approximated more coarsely.
- Follow-ups: a LeRobot gym or MuJoCo environment using this model, and a
  deformable fin (MuJoCo `flexcomp`, or a chain of hinged rib segments).
