# Simulation models

**Status: first draft.** The models load in MuJoCo and grasp, but the
values marked *ESTIMATE* in [`tools/build_models.py`](tools/build_models.py)
still need to be measured on a real gripper.

| File | What it is |
|---|---|
| `so101_paraflex.xml` | MJCF: SO-101 follower arm with ParaFlex in place of the stock gripper |
| `scene_so101_paraflex.xml` | The arm with floor and lights. Open this one in the viewer |
| `paraflex_gripper_test.xml` | ParaFlex alone on a vertical lift, with a 50 g box to pick up |
| `scene_raspberry.xml` | The arm with two plates and a soft raspberry |
| `so101_paraflex.urdf` | URDF of the same robot, for Isaac, PyBullet, ROS or ManiSkill |
| `assets/paraflex/` | ParaFlex meshes in the assembly frame (mm), each with a `<file>.changes.md` notice, plus the fitted `servo_pose.json` and `camera_mount_pose.json` |
| `assets/paraflex/camera.json` | Optional: your wrist-camera pose and field of view (see [Wrist camera](#wrist-camera)) |
| `assets/so101/` | SO-101 meshes and the camera module, unchanged from upstream ([`SOURCE.md`](assets/so101/SOURCE.md)) |

`export_meshes.py` writes `assets/paraflex/` from the `.blend`.
`build_models.py` writes the MJCF and URDF files, `assets/so101/` and
`camera_default.json`; `make_video.py` writes `scene_raspberry.xml`. Change
the tools or the `.blend`, not the output. `assets/paraflex/soft_fin_root.stl`
(the rigid fin root) is also written by `build_models.py`: it is the part of
`soft_fin.stl` the fin skin leaves out, open where the skin continues it.

```bash
blender -b BLEND/paraflex-gripper.blend --python simulation/tools/export_meshes.py
uv run --with mujoco --with numpy python simulation/tools/build_models.py
uv run --with mujoco --with numpy python simulation/tools/check_models.py      # travel, symmetry, grasp, servo
MUJOCO_GL=egl uv run --with mujoco --with numpy python simulation/tools/check_models.py --render /tmp/paraflex   # + images, incl. wrist camera
MUJOCO_GL=egl uv run --with mujoco --with numpy python simulation/tools/make_video.py   # raspberry clip (needs ffmpeg)
uv run --with mujoco --with numpy python -m mujoco.viewer --mjcf=simulation/scene_so101_paraflex.xml
```

`build_models.py` reads the SO-101 description from
`references/SO-ARM100/Simulation/SO101` at the pinned upstream revision
(`a758567`). Pass `--so101 PATH` to read it from somewhere else.

## How the model works

- **Mount.** The ParaFlex base is fixed to the SO-101 `gripper_link`, with
  the rear mounting boss on the roll axis, 90° about that axis from the stock
  gripper. With every arm joint at 0 rad (LeRobot's calibrated middle pose)
  it is upright like in the STLs: fingers forward, jaws left and right,
  camera mount on top. `check_models.py` prints the resulting directions.
- **Servo.** The upstream STS3215 mesh, 55 g, visible and colliding. Its pose
  comes from the Blender object `sts3215_03a_v1` (import the STL at scale
  1000, then only move and rotate it); `export_meshes.py` fits it and writes
  `servo_pose.json`. The build and `check_models.py` check that its shaft
  lies on the pinion axis and that it touches neither jaw in the travel.
- **Jaws.** Two slide joints, `paraflex_left_jaw` and `paraflex_right_jaw`,
  coupled by an equality constraint (the rack and pinion). Each value is
  that jaw's opening in metres: 0 when the relaxed fin tips touch, 0.025 when
  fully open (a 50 mm fin-tip gap, measured). At 0 % the holders reach
  −0.0017, squeezing the fins into each other, which preloads the grip.
- **Fins.** Each fin is a Fin Ray linkage built by
  [`tools/fin_ray.py`](tools/fin_ray.py) from the geometry of `soft_fin.stl`,
  bending in the jaw's plane:
  - the **root** (in the holder, up to the first rib outside it) is rigid
    with the carrier;
  - the **front wall** (the gripping face) and the **back wall** are chains
    of 7 hinged segments with beam springs (E·I / l) and one axial spring
    each (E·A / L), both welded into the rigid **tip block**;
  - the **ribs** are clamped to both walls, each as two rigid halves pinned
    at mid-length, where a clamped rib bends in an S. Every second rib is
    modelled (`fin_rib_stride` = 2) and carries the stiffness of the ones it
    stands for.

  Pressing the face bends the tip toward the object, as on the real fin. The
  only stiffness parameter, `fin_E_mpa`, is 7 MPa (an estimate). It is fitted
  to a video of the real gripper closing at 0 % on a fixed 38 mm cylinder:
  at the stall the holders were 3.0 ± 0.1 mm per jaw from "fin tips
  touching", read from the fin screws, and the sim reaches 3.0 mm at 7 MPa.
  The fit spans about 4.5–10 MPa over the uncertain cylinder position and the
  rough grip force (5.9–8.8 N). That is below the datasheet value for
  TPU 95A (about 25–60 MPa); the pin mount and print anisotropy end up in
  this number. The fins collide with each other and
  with objects using `contype`/`conaffinity` bit 1 or 2, not with their own
  parts or the carriers (`FIN_BITS`, `CARRIER_BITS` in `fin_ray.py`).

  The visible fin is a MuJoCo skin on the segments, and contact uses convex
  hulls of the same segments, so what you see is what collides (within
  0.11 mm at 95 % of the points in a 0 % grasp of the 30 mm box).
- **Actuator.** `gripper` is a position actuator on the left jaw, with the
  same STS3215 gains as the other arm joints. Its input is the servo angle in
  radians from the closed end of the LeRobot calibration (`gripper`
  1279–2780 ticks = 0 to 2.303 rad), so a LeRobot gripper value (0–100 %,
  100 % = open) is `ctrl = value / 100 × 2.303`. The effective pinion radius
  is jaw travel / servo travel = 26.7 mm / 2.303 rad = 11.60 mm; the servo's
  armature, damping and friction are reflected onto the jaw through it.
- **Grip force.** Closing the real gripper on a kitchen scale reads
  600–900 g (5.9–8.8 N). The actuator torque is capped at 0.172 N·m, which
  gives `grip_force_n` = 7.4 N between the fins. On the 30 mm test box the
  squeeze settles at 6.3–6.6 N, and at friction 1.0 the sim lifts 1 kg and
  drops 1.5 kg (`check_models.py`).
- **Contact.** The fin friction of 1.0 is an estimate: XLeRobot uses 1.0 on
  its rigid jaws in MuJoCo and 2.0 in ManiSkill. A `solimp` close to 1, won
  over the other geom by `solmix`, keeps the 1 g fin segments from sinking
  into objects. Move gently: the grasp test lifts at 0.1 m/s. With a 7 N grip
  a jerk drops the object, in the sim and on the real gripper, and a step
  change to the lift target can fold a fin into a jammed shape.
- **Wrist camera.** The camera mount from the `.blend` holds the upstream
  32 × 32 mm UVC module. The MuJoCo camera `wrist_cam` sits at the front of
  the lens, looking 25° below the finger axis, centred between the jaws, with
  a placeholder 70° vertical field of view (see [Wrist camera](#wrist-camera)).
- **URDF.** The right jaw `<mimic>`s the left one; URDF has no `gear`, so a
  controller converts: jaw opening = servo angle × effective radius (in the
  URDF header). MuJoCo ignores `<mimic>`, so use the MJCF there. The fins are
  rigid (the unbent `soft_fin.stl`): give the jaw links a compliant contact
  in your simulator. The wrist camera is the fixed link
  `paraflex_wrist_camera_optical_frame` (ROS optical convention: z forward,
  x right, y down).

## Demo clip

[`media/videos/sim-raspberry.webm`](../media/videos/sim-raspberry.webm) (12 s,
960 × 720, shown in the root README as a GIF) picks a raspberry from one plate
and places it on the other, with the wrist-camera view inset.

- **Raspberry.** A rigid core with 46 drupelet spheres (about 26 × 26 × 28 mm,
  5 g), each on three sprung slide joints, so the berry squishes where it is
  touched and springs back.
- **Gentle grasp.** The gripper closes to 30 %, not 0 %: each fin squeezes
  with about 1.2 N (3.4 N at 0 %) and bends about 3.5 mm at the tip.
- **Motion.** A small IK on the `gripperframe` site, with smooth position
  targets like a teleoperated or scripted LeRobot run. The fingers point
  straight down at the plates and tilt 40° while lifted, because with them
  vertical the SO-101 wrist reaches only about 6 cm above the table.

Rerun it after any model change, then regenerate the GIF (`--size 480 360`
for a quick test):

```bash
MUJOCO_GL=egl uv run --with mujoco --with numpy python simulation/tools/make_video.py
tools/make-gif.sh media/videos/sim-raspberry.webm media/images/sim-raspberry.gif 480 12
```

## Wrist camera

The camera pose comes from `assets/paraflex/camera.json` if it exists: the
lens position in the assembly frame (mm, the frame of
`STL/paraflex-body.stl`), the viewing direction `forward`, the image `up`,
`fovy_deg` and `resolution`. Otherwise it is the upstream camera on the mount
as in `so101_new_calib_camera.xml`, with the lens front 26.3 mm along the
module's optical axis. `build_models.py` prints the pose it used and writes
it to `camera_default.json`.

To set your own pose, copy `camera_default.json` to `camera.json`, edit it,
rerun `build_models.py`, and check `wrist_cam_*.png` from
`check_models.py --render`. From a calibration's `fy` in pixels,
`fovy = 2 × atan(height / 2 / fy)`.

## What you need to do

In order of importance:

1. **Measure the fin friction** with a slip test: grip an object at 0 % and
   add weight until it slips. Then
   `fin_friction[0] = m_slip × 9.81 / (2 × 7.4)`; slipping at 600 g means
   μ = 0.4. Use the materials you plan to pick up.
2. **After recalibrating, update the range:**
   `uv run --with mujoco --with numpy python simulation/tools/build_models.py --calibration ~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json`,
   then copy the new ticks into `gripper_range_ticks` so the build stays
   reproducible without your local cache.
3. **Weigh the parts** (`mass_*`): body, one finger carrier, one fin and the
   pinion. Put the values in the README spec table too.
4. **Check the TCP** (`tcp_mm`, now 90 mm along the finger axis from the body
   origin, near the fin tips). Move it to where policies and IK should aim.
5. **Match the wrist camera** (field of view, then pose); see
   [Wrist camera](#wrist-camera).
6. **Optional: refine the fin stiffness.** Note the LeRobot gripper reading
   holding a known object at 0 %, then change `fin_E_mpa` until
   `check_models.py` prints the same reading for a box of that size. A higher
   E means a stiffer fin and a higher reading.

After each change, rerun `build_models.py` and `check_models.py`, then look at
the result in the viewer.

## Known gaps

- The fins bend only in their own plane: no twist or bending across the
  width, and every second rib is lumped into its neighbour. The rib and wall
  hinges stop at ±1.0 and ±0.6 rad.
- MuJoCo `flexcomp` was tried for both soft parts. A fin with 2 mm elements
  (too coarse for the 1 mm walls) had 4,100 degrees of freedom, ran at 0.2×
  real time and went unstable at 2 and 0.2 ms timesteps. A flex raspberry
  went unstable with elasticity and slumped about 22 % with edge constraints.
- The servo's gear train is not modelled; its armature, damping and friction
  are reflected onto the jaw.
- The body and carriers collide as convex hulls of the full concave parts,
  so coarsely; the fins use one hull per segment.
- Follow-up: a LeRobot gym or MuJoCo environment using this model.
