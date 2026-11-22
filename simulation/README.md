# Simulation models

**Status: first draft.** The models load in MuJoCo and grasp, but the
values marked *ESTIMATE* in [`tools/build_models.py`](tools/build_models.py)
still need to be measured on a real gripper.

| File | What it is |
|---|---|
| `so101_paraflex.xml` | MJCF: SO-101 follower arm with ParaFlex in place of the stock gripper |
| `scene_so101_paraflex.xml` | The arm above with floor and lights. Open this one in the viewer |
| `paraflex_gripper_test.xml` | ParaFlex on its own, on a vertical lift, with a 50 g box to pick up |
| `scene_raspberry.xml` | The arm with two plates and a soft raspberry; written by `make_video.py` |
| `tools/export_animation.py` | Exports the raspberry run as per-frame poses and a fin rig (bone poses and skin weights) for Blender, see [Rendering in Blender](#rendering-in-blender) |
| `so101_paraflex.urdf` | URDF of the same robot, for Isaac, PyBullet, ROS or ManiSkill |
| `assets/paraflex/` | ParaFlex meshes in the assembly frame (mm), exported from the `.blend`; each has a `<file>.changes.md` notice |
| `assets/paraflex/soft_fin_root.stl` | The rigid root of the fin (the part in the holder), cut by hand from `soft_fin.stl`; visual only, committed, not generated |
| `assets/paraflex/camera_mount_pose.json` | Where the camera mount sits on the body, fitted by the exporter |
| `assets/paraflex/servo_pose.json` | Where the gripper servo sits in the body, fitted by the exporter (see [Servo](#how-the-model-works)) |
| `assets/paraflex/camera.json` | Optional: your wrist-camera lens pose and field of view (see [Wrist camera](#wrist-camera)) |
| `assets/paraflex/camera_default.json` | The camera pose currently in use, written by the build; a template for `camera.json` |
| `assets/so101/` | SO-101 meshes and the camera module, copied unchanged from upstream (Apache-2.0, `LICENSE`; sources in [`SOURCE.md`](assets/so101/SOURCE.md)) |

Everything except `assets/paraflex/` is generated. Change the tools, not the
output. `assets/paraflex/soft_fin_root.stl` is the exception inside
`assets/paraflex/`: it is made by hand and the build only reads it. If you
change `fin_holder_x_mm`, cut it again so it still meets the fin skin.

```bash
blender -b BLEND/paraflex-gripper.blend --python simulation/tools/export_meshes.py
python simulation/tools/build_models.py      # needs: pip install mujoco numpy
python simulation/tools/check_models.py      # travel, symmetry, grasp test
MUJOCO_GL=egl python simulation/tools/check_models.py --render /tmp/paraflex   # + images, incl. wrist camera
MUJOCO_GL=egl python simulation/tools/make_video.py   # raspberry pick-and-place clip (needs ffmpeg)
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
- **Servo.** The gripper servo is the upstream STS3215 mesh
  (`assets/so101/sts3215_03a_v1.stl`), visible and colliding, with its 55 g
  spread over its convex hull. Its pose comes from the Blender object
  `sts3215_03a_v1`: import that STL at scale 1000, then only move and rotate
  it. `export_meshes.py` fits it against the raw STL and writes
  `servo_pose.json`. `build_models.py` and `check_models.py` check that the
  output shaft lies on the pinion axis (now 0.10 mm off, horn face at
  x = 17.06 mm) and that the servo touches neither jaw anywhere in the travel.
- **Jaws.** There are two slide joints, `paraflex_left_jaw` and
  `paraflex_right_jaw`. Each joint value is that jaw's opening in metres:
  0 means the fin tips touch (with the fins relaxed) and 0.025 means fully
  open (100 %, a 50 mm fin-tip gap, measured). At 0 % the holders reach
  −0.0017: when the fin tips touch, the fin holders are still 3.4 mm apart,
  and closing them fully squeezes the compliant fins into each other, which
  preloads the grip. An equality constraint couples the right jaw to the left
  one; this is the rack and pinion.
- **Fins.** Each fin is a Fin Ray linkage that bends and wraps around the
  object, built by [`tools/fin_ray.py`](tools/fin_ray.py) from
  `soft_fin.stl`. All its geometry is measured from the mesh: the front wall
  (the gripping face, 1.0 mm), the back wall (3.0 mm), the 1.05 mm ribs and
  the width taper (23 mm at the holder, 11 mm at the tip). In the jaw's
  plane, about the fin's width axis:
  - The **root**, the part in the holder up to the first rib outside it, is
    rigid with the carrier, so the fin never leaves its holder.
  - The **front wall** is a chain of 7 hinged segments from the holder exit
    to the step of the tip pad, then the rigid **tip block** (the pad).
  - The **back wall** is a chain of 7 hinged segments, welded into the tip
    block.
  - Each wall hinge has a beam spring, k = E·I / l. Each wall also has one
    axial spring for its stretch, E·A / L, which is where most of the
    tip's give comes from.
  - The **ribs** are clamped to both walls. Each modelled rib is two rigid
    halves with a 6·E·I / L spring at its wall, pinned together at
    mid-length, which is where a clamped rib bends in an S. Every second one
    of the 12 ribs is modelled (`fin_rib_stride` = 2) and carries the
    stiffness of the ribs it stands for.

  Pressing the face bends the tip toward the object, as on the real fin.
  The only stiffness parameter is `fin_E_mpa`, the effective modulus of the
  printed TPU. It is set to 10 MPa so the holders reach the same reading as
  the real gripper: 1.7 % around a 30 mm box. That is below the datasheet
  value for TPU 95A (about 25–60 MPa); the fin's pin mount and print
  anisotropy are not modelled and end up in this number. Empty, the fins meet
  at the tips and each deflects 1.7 mm at 0 %, and the holders still reach
  −1.7 mm. The fins collide with each other but not with their own parts,
  the carriers or the opposite carrier. This is set by `contype` and
  `conaffinity` bits (`FIN_BITS`, `CARRIER_BITS` in `fin_ray.py`), and objects
  using bit 1 or 2 touch the fins.

  What you see is what collides. The fin mesh is a MuJoCo skin on the wall
  and tip bodies, and the root is a plain mesh on the carrier. Front- and
  back-face vertices ride rigidly on their segment. Contact uses convex hulls
  of the same segments. In a 0 % grasp of the 30 mm box, the visible face is
  within 0.11 mm of the collision surface at 95 % of the points, and within
  1.2 mm at the worst seam between segments. Each fin has 27 bodies and 29
  joints, so the arm model has 65 joints. The 6 actuators and the jaw joints
  are unchanged. The arm runs about 20× faster than real time.
- **Actuator.** `gripper` is a position actuator on the left jaw. Its control
  input is the servo angle in radians, measured from the closed end of the
  calibrated range, and its gains are in N·m, so it uses the same STS3215 gains
  as the other arm joints. The range comes from the LeRobot follower
  calibration (`gripper` 1279–2780 ticks = 0 to 2.303 rad). To convert a
  LeRobot gripper value (0–100 %, 100 % = open) use
  `ctrl = value / 100 × 2.303`. The effective pinion radius is the measured
  jaw travel divided by the servo travel: 26.7 mm / 2.303 rad = 11.60 mm. The
  servo's armature, damping and friction are reflected onto the jaw through
  it.
- **Grip force.** The gripper squeezes far less than a rigid gripper: closing
  it on a kitchen scale reads 600–900 g, so 5.9–8.8 N. The actuator torque is
  capped at 0.172 N·m, which gives `grip_force_n` = 7.4 N between the fins
  (torque = 2 × radius × force, because the pinion drives both racks). The
  damping is scaled down with the cap, so the jaws still move at the servo's
  normal speed. The servo's friction (4.5 N at the jaw) holds whatever the
  fins push back with after the jaws stop, so the squeeze can settle anywhere
  between 5.2 and 9.6 N per fin, much like the spread of the scale readings.
  `check_models.py` measures 8.8 N along the jaw axis while holding a 30 mm
  box. The heaviest box the sim can hold is about 2 × μ × F / g: 1.5 kg is
  lifted (it slips about 2 cm on the way up) and 2 kg drops, at the current
  friction of 1.0.
- **Contact.** The fin segments use their convex hulls with friction 1.0.
  Their `solimp` is close to 1, because MuJoCo's soft contacts give way in
  proportion to 1 / effective mass, and a fin segment weighs about 1 g. With
  the old, softer settings a fin tip sank 9 mm into the box. `solmix`
  makes the fin's settings win over the other geom's, and the pins, welds
  and hinge limits inside the fin are just as stiff. The friction is an estimate: no
  upstream model has values for the soft fin. XLeRobot uses 1.0 on its rigid
  jaws in MuJoCo and 2.0 in ManiSkill, where it is tuned for grasp success.
  The grasp test lowers and lifts at 0.1 m/s. With a 7 N grip, a sudden jerk
  of the arm drops the object, both in the sim and on the real gripper. The
  soft fins also whip under a jerk: a step change to the lift target
  (hundreds of g) can fold a fin into a jammed shape.
- **Wrist camera.** The camera mount from the `.blend` is fixed to the body,
  and the upstream 32 × 32 mm UVC camera module sits in it. The MuJoCo camera
  `wrist_cam` is at the front of the lens, looking along the optical axis:
  25° below the finger axis, centred between the jaws. Its vertical field of
  view is a placeholder 70°. See [Wrist camera](#wrist-camera) for how to
  match the real one.
- **URDF.** The right jaw `<mimic>`s the left one. URDF has no equivalent of
  `gear`, so a controller has to convert: jaw opening = servo angle × effective
  radius (printed by `build_models.py`; the URDF header states it too).
  MuJoCo ignores `<mimic>` when it loads the URDF; use the MJCF in MuJoCo.
  The fins are rigid in the URDF (the full `soft_fin.stl`, unbent), because
  URDF has no springs or closed loops. Give the jaw links a compliant
  contact in your simulator instead. The wrist camera is
  the fixed link `paraflex_wrist_camera_optical_frame` at the lens (ROS
  optical convention: z forward, x right, y down).

## Demo clip

[`media/videos/sim-raspberry.webm`](../media/videos/sim-raspberry.webm) shows
the arm picking up a raspberry from one plate and placing it on the other,
with the wrist-camera view inset. It is 12 s at 960 × 720. The root README
shows it as [`media/images/sim-raspberry.gif`](../media/images/sim-raspberry.gif).

- **Raspberry.** A rigid core plus 46 overlapping drupelet spheres, about
  26 × 26 × 28 mm and 5 g. Each drupelet sits on three sprung slide joints
  (150 N/m, ±4 mm), so the berry squishes where it is touched and springs
  back. The drupelets ride on the core's free joint, so they turn with the
  berry. They don't collide with each other, and they have rolling
  resistance, so the berry doesn't roll like a ball. A MuJoCo soft-body flex
  was tried first: with elasticity the round shape went unstable, and with
  edge constraints it slumped by about 22 %.
- **Gentle grasp.** The gripper closes to 30 %, not 0 %. Each fin then
  squeezes the berry with about 1.5 N and bends about 3 mm at the tip, and
  the drupelets give about 2 mm. Closing to 0 % would squeeze it with about
  4.3 N.
- **Motion.** `make_video.py` solves the poses with a small IK on the
  `gripperframe` site. The fingers point straight down at the plates. While
  lifted, they tilt 40°, because with the fingers vertical the SO-101 wrist
  only reaches about 6 cm above the table. The arm moves between poses with
  smooth position targets, like a teleoperated or scripted LeRobot run.
- **Colours.** The printed parts are white PLA and the fins orange TPU, as
  printed (`PLA_RGBA`, `TPU_RGBA` in `build_models.py`).

Rerun it after any model change, then regenerate the GIF. Use
`--size 480 360` for a quick test.

```bash
MUJOCO_GL=egl python simulation/tools/make_video.py
tools/make-gif.sh media/videos/sim-raspberry.webm media/images/sim-raspberry.gif 480 12
```

## Rendering in Blender

`export_animation.py` replays the same pick and place as the clip and writes
MuJoCo's motion and deformation, so Blender can render it with your own
shaders, lights and meshes. No GPU or renderer is needed.

```bash
python simulation/tools/export_animation.py --out simulation/export/raspberry --fps 60
blender -b BLEND/paraflex-gripper.blend --python simulation/tools/import_mujoco_animation.py -- \
    simulation/export/raspberry --save /path/to/render.blend
```

The export takes about 2 s and 18 MB for 12 s at 60 fps. It is ignored by git.
The saved `.blend` holds everything and does not read the export folder
again. The importer builds a `MuJoCo` collection (re-running it rebuilds only
that collection) with:

- **Rigid parts** (arm, ParaFlex body, pinion, carriers, camera, plates, raspberry
  core and drupelets): one Empty `mj_<geom>` per geom with a keyframe per frame,
  and the mesh as its child. The Empty holds the pose of the *original STL
  frame* (MuJoCo recentres meshes internally; the export undoes that), so the
  STLs, or your own mesh of the same part, attach without an offset. Empties are
  in metres. A mesh modelled in mm needs scale 0.001.
- **Soft fins:** each fin is the whole, watertight `soft_fin.stl`, root
  included, on an armature `mj_<fin>_rig`. Its bones are the 16 bodies the
  MuJoCo skin is bound to (the jaw and the Fin Ray wall and tip segments),
  keyed every frame. Its vertex groups hold the skin's weights, and the
  vertices that MuJoCo draws with the separate root mesh are bound to the jaw.
  An Armature modifier (linear blend, like MuJoCo's skin) bends the fin
  exactly as in the simulation. Smooth shading is on, with edges sharper than
  35° marked sharp. Add UVs, shaders, or modifiers after the Armature one
  (for example a Subdivision Surface), but keep the vertices where they are.
  To use your own fin mesh, place it where `soft_fin` is, parent it to the
  rig, and copy the weights with a Data Transfer modifier (*Vertex Data →
  Vertex Groups*), or bind it to the fin with Surface Deform. The `.pc2` files
  in the export hold MuJoCo's own skin vertices, as a reference.
- **Raspberry:** the drupelet spheres move with the squish. To use a detailed
  berry, parent it to `mj_raspberry_core` and hide the spheres, or sculpt it to
  follow the drupelets with a Surface Deform or armature.
- **Wrist camera:** `mj_wrist_cam`, with MuJoCo's field of view.

Materials are placeholders; replace them. A re-import reuses existing
materials of the same name (`paraflex_tpu`, …), so your shaders survive it.
Checked against MuJoCo at five frames: mesh vertices agree to under 0.001 mm
and the camera matrix to 1e-7. The fins agree with MuJoCo's skin to under
0.001 mm at six frames. In this clip the fins bend at most 4.6 mm at the
grasp (frame 226), because the grasp is gentle.
The simulation steps at 1 kHz, so use 60 fps or more for motion blur.

## Wrist camera

The camera pose is resolved in this order:

1. `assets/paraflex/camera.json`, if it exists. It holds the lens position in
   the assembly frame (mm, the frame of `STL/paraflex-body.stl`), the viewing
   direction `forward`, the image `up` direction, `fovy_deg` and `resolution`.
2. Otherwise, the upstream camera placed on the mount as in
   `so101_new_calib_camera.xml`, with the lens front 26.3 mm along the
   module's optical axis. This is the default: lens at (3.2, 0.0, 97.0) mm.

`build_models.py` prints the pose it used and writes it to
`camera_default.json`.

**To set it by hand in Blender** (recommended, because you can see the result):

1. Open `BLEND/paraflex-gripper.blend`. In the *Scripting* workspace, open
   and run [`tools/add_blender_camera.py`](tools/add_blender_camera.py). It
   adds the camera `paraflex_wrist_camera` at the current pose. Blender and
   MuJoCo cameras share a convention (they look along local −Z, with +Y as
   image up), so the Blender camera view (Numpad 0) shows what `wrist_cam`
   renders.
2. Put the camera's origin on the lens. One way is to select the lens's front
   face in Edit Mode, then use *Shift+S → Cursor to Selected*; select the
   camera and use *Shift+S → Selection to Cursor*. For the optical centre,
   move it back by the distance from the front glass to the entrance pupil;
   for a small M12 lens that is a few mm, so the front glass is close enough.
3. Match the image to a real wrist-camera frame. Take a frame with the
   gripper at a known opening (for example 100 %), and pose the jaws in
   Blender the same way. In the camera's *Background Images*, add the frame
   at 50 % opacity. Then rotate the camera, roll included, and set *Focal
   Length* until the fins and carriers line up. If your camera calibration
   gives `fy` in pixels, then `fovy = 2 × atan(height / 2 / fy)`.
4. Save the `.blend`. Run `export_meshes.py`, which writes `camera.json`,
   then run `build_models.py`.

**Without Blender:** copy `camera_default.json` to `camera.json`, edit the
numbers, and rerun `build_models.py`. Check the result with
`check_models.py --render`, which writes `wrist_cam_*.png`.

## What you need to do

In order of importance:

1. **Measure the fin friction** with a slip test. Grip an object at 0 %,
   then add weight to it until it slips out. The total mass at the slip
   point gives `fin_friction[0] = m_slip × 9.81 / (2 × 7.4)`. For example,
   slipping at 600 g means μ = 0.4. Do it with the materials you plan to pick
   up (cardboard, plastic, wood). Together with the grip force, this sets
   the heaviest object the sim can hold.
2. **After recalibrating, update the range:**
   `python simulation/tools/build_models.py --calibration ~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_follower_arm.json`.
   Then copy the new ticks into `gripper_range_ticks` so the build stays
   reproducible without your local cache.
3. **Weigh the parts** (`mass_*`): body, one finger carrier, one fin, and the
   pinion. Put the measured values in the README spec table as well.
4. **Check the TCP** (`tcp_mm`). It is currently 90 mm along the finger axis
   from the body origin, near the fin tips. Move it to where you want policies
   and IK to aim.
5. **Match the wrist camera** to the real one (field of view, then pose). See
   [Wrist camera](#wrist-camera).
6. **Optional: refine the fin stiffness.** Hold a known object in LeRobot at
   0 % and note the gripper reading. Then change `fin_E_mpa` until
   `check_models.py` prints the same reading for the 30 mm box (or a box of
   your object's size). A higher E means a stiffer fin and a higher reading.

After each change, rerun `build_models.py` and `check_models.py`, then look at
the result in the viewer.

## Known gaps

- `STL/paraflex-fin_holder.stl` (formerly `finger-paraflex.stl`) may still have inconsistent face winding and a small hole
  (3 open edges). The exporter fixes the winding for simulation. The source
  mesh should be repaired in Blender with *Mesh → Clean Up → Fill Holes* and
  *Normals → Recalculate Outside*. `STL/paraflex-body.stl` (formerly `body-paraflex.stl`) was closed but
  inside-out, which slicers tolerate and physics engines do not.
- The fins bend only in their own plane. Twisting and bending across the
  fin's width are not modelled, and every second rib is lumped into its
  neighbour. The rib and wall hinges stop at ±1.0 and ±0.6 rad.
- A MuJoCo `flexcomp` fin (dim 3, linear elasticity) was tried first. Even
  with 2 mm elements, which is too coarse for the 1 mm walls, one fin had
  4,100 degrees of freedom. It ran at 0.2× real time and went unstable at a
  2 ms and a 0.2 ms timestep.
- The servo's gear train is not modelled; its armature, damping and friction
  are reflected onto the jaw (see *Actuator*).
- Collision uses convex hulls of the full parts for the body and carrier,
  which are concave, so they are approximated coarsely. The fins use one
  hull per segment.
- Follow-up: a LeRobot gym or MuJoCo environment using this model.
