<!-- Values still to supply are marked FILL. -->

<div align="center">

# ParaFlex Gripper

**A parallel-jaw gripper with compliant Fin Ray fingers for the SO-101 arm.**
3D-printed, driven by the stock STS3215 gripper servo, works with LeRobot.

<img src="media/images/hero-demo.gif" alt="ParaFlex on an SO-101: leader and follower arms, the parallel jaws closing, and a raspberry, a grain of rice, a sponge and an espresso cup being picked up" width="600">

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
[![Status: alpha](https://img.shields.io/badge/Status-alpha%20%2F%20WIP-orange.svg)](#roadmap)
[![Arm: SO-101](https://img.shields.io/badge/Arm-SO--101-6f42c1.svg)](https://github.com/TheRobotStudio/SO-ARM100)
[![LeRobot](https://img.shields.io/badge/Software-LeRobot-yellow.svg)](https://github.com/huggingface/lerobot)
[![Print: PLA + TPU](https://img.shields.io/badge/Print-PLA%20%2B%20TPU%2095A-green.svg)](#printing)

**[Video (YouTube)](https://youtu.be/VGolBKJqhTc)** · **[Use cases](#use-cases)** · **[Specs](#specifications)** · **[Build it](#build-it)** · **[LeRobot setup](#software-setup-lerobot)** · **[Cite](#citation)**

</div>

---

## Why ParaFlex?

Grippers for the SO-101 are usually either **parallel and rigid** or
**compliant and angular**. ParaFlex is both: two jaws that stay parallel,
fitted with soft Fin Ray fingers that conform to the object.

| Gripper for SO-101 | Jaw motion | Contact | Stroke | Force |
|---|---|---|---|---|
| [Stock SO-101 gripper](https://github.com/TheRobotStudio/SO-ARM100) | Angular (one moving jaw) | Rigid | — | — |
| [XLeRobot soft fins](https://github.com/Vector-Wangel/XLeRobot/tree/main/hardware) | Angular (one moving jaw) | **Compliant** (TPU Fin Ray) | — | — |
| [Norma Core pgripper](https://github.com/norma-core/norma-core/tree/main/hardware/pgripper) | **Parallel** | Rigid | 54 mm | ≥ 4 kg |
| [Robonine parallel gripper](https://github.com/roboninecom/SO-ARM100-101-102-Parallel-Gripper) | **Parallel** | Rigid | 84 mm | 120 N |
| **ParaFlex (this repo)** | **Parallel** | **Compliant** (TPU Fin Ray) | 50 mm | [5.9–8.8 N](https://github.com/FrederikHasecke/paraflex-gripper/issues/2) (kitchen scale) <!-- FILL: measured grip force --> |

<sub>The upstream values come from each project's README. A dash means the project does not publish the value.</sub>

**Parallel jaws:**

- The grasp center does not move as the gripper closes, so the Tool Center Point (TCP) is predictable for IK, scripted grasps and learned policies.
- Both fingers reach the object at once, so it is not shoved sideways.
- Flat, thin and box-shaped objects are easier to pick off a table.

**Compliant fingers:**

- The fins wrap around round, irregular and fragile objects, which gives a larger contact patch at lower pressure.
- They forgive a few millimetres of position error. That matters for imitation-learning policies, which are rarely precise.
- They spread the load on soft items such as a raspberry, a sponge, cloth or a dice bag.

**Trade-offs:**

- Holding force on heavy, rigid objects is lower than with rigid parallel jaws, because the fins deflect.
- TPU fins wear and are a consumable. Expect to reprint them after extensive use.

---

## Use cases

Every clip is teleoperated (leader → follower) unless it says *policy*.
Clips are cut to the successful attempt and sped up as marked in each clip.

<table>
  <tr>
    <td align="center" width="33%">
      <img src="media/images/usecase-precision.gif" alt="Picking a small M2 servo screw, a single grain of rice and a match" width="260"><br>
      <b>Precision</b><br><sub>M2 servo screw, grain of rice, match · <a href="media/videos/usecase-precision.webm">WebM</a></sub>
    </td>
    <td align="center" width="33%">
      <img src="media/images/usecase-fragile.gif" alt="Picking a raspberry, a dry pasta nest and a painted figure" width="260"><br>
      <b>Fragile</b><br><sub>Raspberry, dry pasta nest, painted figure · <a href="media/videos/usecase-fragile.webm">WebM</a></sub>
    </td>
    <td align="center" width="33%">
      <img src="media/images/usecase-irregular.gif" alt="Picking pliers and a D20 die" width="260"><br>
      <b>Irregular shapes and tools</b><br><sub>Pliers, D20 die · <a href="media/videos/usecase-irregular.webm">WebM</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="media/images/usecase-cylindrical.gif" alt="Picking an AAA battery and lifting a standing lipstick" width="260"><br>
      <b>Cylindrical</b><br><sub>AAA battery, lipstick · <a href="media/videos/usecase-cylindrical.webm">WebM</a></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-slippery.gif" alt="Lifting an espresso cup and a glass by the rim, one fin inside and one outside" width="260"><br>
      <b>Slippery glass and ceramic</b><br><sub>Espresso cup and glass, gripped at the rim · <a href="media/videos/usecase-slippery.webm">WebM</a></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-flat.gif" alt="Picking an SD card, a trading card and a printed manual off the table" width="260"><br>
      <b>Flat and thin</b><br><sub>SD card, trading card, printed manual · <a href="media/videos/usecase-flat.webm">WebM</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="media/images/usecase-deformable.gif" alt="Folding cloth, emptying a dice bag and lifting a bag by its drawstring" width="260"><br>
      <b>Deformable</b><br><sub>Cloth, emptying a dice bag, bag by its drawstring · <a href="media/videos/usecase-deformable.webm">WebM</a></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-stacking.gif" alt="Stacking dice and standing a lipstick upright" width="260"><br>
      <b>Stacking and placing</b><br><sub>Dice tower, lipstick stood upright · <a href="media/videos/usecase-stacking.webm">WebM</a></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-policy.gif" alt="Three consecutive autonomous ACT policy rollouts: the arm picks a potato chip off the table and drops it into a cup, and the operator puts the chip back between rollouts" width="260"><br>
      <b>Learned policy</b><br><sub>ACT, three consecutive rollouts: potato chip into a cup, reset by hand · <a href="media/videos/usecase-policy.webm">WebM</a></sub>
    </td>
  </tr>
</table>

### How the fingers conform

| Closing on a box | Fin deflection close-up |
|:-:|:-:|
| <img src="media/images/mechanism.gif" alt="The jaws closing in parallel on a servo box while the fins bend around it" width="360"> | <img src="media/images/fin-ray.gif" alt="Close-up of both Fin Ray fins closing on a round black object, wrapping around it and opening again" width="360"> |
| Both jaws travel in parallel, driven by one servo; the fins bend around the servo box as it is squeezed (2×). <a href="media/videos/mechanism.webm">WebM</a> | When pushed at a point, the fin bends *toward* the load instead of away from it (the Fin Ray effect). <a href="media/videos/fin-ray.webm">WebM</a> |

<div align="center">
<img src="media/images/render-section.png" alt="Section through the pinion meshing with the racks of both fin holders, and a section through a Fin Ray fin" width="640">
</div>

The servo turns one pinion that meshes with a rack on each fin holder, one above and one below it, so both jaws move the same distance in opposite directions.

---

## Specifications

<div align="center">
<img src="media/images/render-dimensions.png" alt="ParaFlex dimension drawing" width="600">
</div>

TBD values are not measured yet.
<!-- FILL: replace a TBD only with a measurement, and give the method under "Test method" -->

| Parameter | Value |
|---|---|
| Jaw motion | Parallel, symmetric; the fin tips meet when closed |
| Full stroke, fin tips (fully open, tip to tip) | 50 mm |
| Full stroke, base (same as [Norma Core pgripper](https://github.com/norma-core/norma-core/tree/main/hardware/pgripper)) | 54 mm |
| Finger length (free, beyond the holder) / width | 55 / 23.5 mm |
| Grip force | 5.9–8.8 N (600–900 g on a kitchen scale, rough; voltage and torque limit not recorded; see [#2](https://github.com/FrederikHasecke/paraflex-gripper/issues/2)) |
| Maximum payload (rigid cylinder, ⌀ TBD mm) | TBD g |
| Open → close time, full stroke | 1.29 s |
| Mass, without servo | TBD g |
| Mass, with servo | TBD g |
| Envelope (W × D × H), fully open, without camera mount | 111 × 129 × 70 mm |
| Fin material | TPU 95A |
| Body material | PLA / PETG |
| Actuator | Feetech STS3215 |
| Wrist camera mount | [compatible with the SO-101 wrist camera mount](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module) |

<details>
<summary><b>Test method</b> (for comparable numbers)</summary>

<!-- FILL: describe how you measured each value so other people can reproduce it -->
- **Grip force:** STS3215 at TBD V, torque limit TBD, measured with TBD (force gauge or load cell) between the fin centres. The first measurement used a kitchen scale and is not good enough; better numbers are welcome in [#2](https://github.com/FrederikHasecke/paraflex-gripper/issues/2).
- **Payload:** object lifted and held for 10 s at TBD; the largest mass not to slip.
- **Stroke:** calipers, fin tips, gripper fully open versus fully closed.
- **Dimensions:** calipers on the printed gripper, fully open, without the camera mount. The length varies by about 0.6 mm (128.3–128.9 mm) with how hard the caliper squeezes the fin.
- **Speed:** time from fully open to fully closed at the servo's default speed, averaged over 10 cycles.

</details>

---

## Build it

<div align="center">
<img src="media/images/render-exploded.png" alt="Exploded view of the ParaFlex parts" width="640">
</div>

### Bill of materials

| Qty | Part | Notes |
|:-:|---|---|
| 1 | Feetech STS3215 servo | Stock SO-101 gripper servo; reuse yours |
| 1 | Printed gripper body | [`STL/paraflex-body.stl`](STL/paraflex-body.stl), PLA/PETG |
| 1 | Printed drive gear | [`STL/Gripper_Gear.stl`](STL/Gripper_Gear.stl) (unmodified pgripper part), PLA/PETG |
| 2 | Printed fin holder | [`STL/paraflex-fin_holder.stl`](STL/paraflex-fin_holder.stl), PLA/PETG |
| 2 | Printed soft fin | [`STL/soft_fin.stl`](STL/soft_fin.stl), TPU 95A |
| 4 | Screws M3 × 30 mm | For mounting the fins |
| 4 | Nuts M3 | For mounting the fins |
| 13 | Servo screws | Come with the STS3215 servos: 4 body to wrist horn, 4 servo to body, 4 gear to horn, 1 horn centre screw |
| 1 | Camera mount | Optional, [`STL/SO-ARM101_camera_wrist_mount.stl`](STL/SO-ARM101_camera_wrist_mount.stl) (unmodified SO-101 part, 32 × 32 mm UVC module), PLA/PETG |
| 2 | Screws M3 × 8 mm | Optional, For Camera Mount |
| 2 | Nuts M3 | Optional, For Camera Mount |

The printed parts and M3 hardware cost a few dollars, under $20 in total
(rough estimate; it depends on the filament price and how the parts are sliced).


<img src="media/images/bom-flatlay.jpg" alt="All ParaFlex parts and hardware laid out" width="640">

### Printing

| Part | Material | Qty | Layer | Walls | Infill | Supports |
|---|---|:-:|---|:-:|:-:|:-:|
| Body | PLA / PETG | 1 | 0.2 mm | 2 | 20 % gyroid | >=55° |
| Fin holder | PLA / PETG | 2 | 0.2 mm | 2 | 20 % gyroid | No |
| Drive gear | PLA / PETG | 1 | 0.2 mm | 2 | 20 % gyroid | No |
| Camera mount (optional) | PLA / PETG | 1 | 0.2 mm | 2 | 20 % gyroid | >=55° |
| Soft fin | **TPU 95A** | 2 | 0.2 mm | 2 | 20 % gyroid | No |

The drive gear was printed on the fin-holder plate and the camera mount on the
body plate (see the print orientation below), so each uses that plate's settings.

**Fit of the fin holders**

The fin holders slide onto the rail of the body with little clearance, and a
little play is better than a holder that will not slide on. Shrink them slightly
in XY to widen the slot: the prototype was printed on an Ender 3 Pro with Cura's
*Horizontal Expansion* at −0.1 mm. Other slicers have the same setting, for
example PrusaSlicer's *XY Size Compensation*. Cura's *Hole Horizontal Expansion*
does not help here, because the slot is open and not a hole. Not sure? Print one
fin holder first and slide it onto the body; if it does not fit, reprint with
the offset.

**Tips for the TPU fins**

- Print slowly and turn retraction down or off. Direct-drive extruders work best.
- Ribs need to bend without delaminating. If they crack, raise the nozzle temperature.

<img src="media/images/print-orientation.png" alt="Rendered print orientation on three plates: body and camera mount with supports, fin holders and gear without, the two TPU fins" width="640">

### Assembly

| Step | | |
|:-:|---|---|
| 1 | <img src="media/images/assembly-01.jpg" width="320" alt="Assembly step 1"> | Mount the body on the SO-101 wrist. |
| 2 | <img src="media/images/assembly-02.jpg" width="320" alt="Assembly step 2"> | Screw the body to the wrist servo horn with 4 screws. Optional but recommended: add the two M3 nuts for the camera mount. |
| 3 | <img src="media/images/assembly-03.jpg" width="320" alt="Assembly step 3"> | Push the servo into the body without its horns, then fit the front horn with its centre screw. The rear horn is not used. |
| 4 | <img src="media/images/assembly-04.jpg" width="320" alt="Assembly step 4"> | Fix the servo in the body with 4 small screws at its bottom. |
| 5 | <img src="media/images/assembly-05.jpg" width="320" alt="Assembly step 5"> | Mesh the gear between both fin holders, slide the three parts onto the body from the side and centre them. |
| 6 | <img src="media/images/assembly-06.jpg" width="320" alt="Assembly step 6"> | Screw the gear onto the servo horn with 4 screws. |
| 7 | <img src="media/images/assembly-07.jpg" width="320" alt="Assembly step 7"> | Attach the fins with the M3 × 30 screws and nuts. |
| 8 | <img src="media/images/assembly-08.jpg" width="320" alt="Assembly step 8"> | Plug the cable into the rear servo socket farther from the small protrusion at the back of the body. Lead it past the other socket in a gentle curve, push it on its edge into the gap in the protrusion and run it up to the wrist. |

---

## Software setup (LeRobot)

ParaFlex reuses the SO-101 gripper servo, so the standard `so101_follower`
robot type drives it without code changes.
**Recalibrate**, because the gripper's range differs from the stock gripper in range and [orientation](#wrist-orientation)!

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/ttyACM0 \
  --robot.id=paraflex_follower
```

Then teleoperate with the stock SO-101 leader:

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/ttyACM0 \
  --robot.id=paraflex_follower \
  --teleop.type=so101_leader \
  --teleop.port=/dev/ttyACM1 \
  --teleop.id=my_leader
```

### Wrist orientation

The stop in the ParaFlex body limits the wrist roll so that the upright
pose has the **camera on top** and the jaws closing **left and right**. The
stock SO-101 has the camera on the side and the jaws closing top and bottom.
On the leader this means a more natural hand position, and two arms are
easy to hold side by side for bimanual work. If you are used to the stock
SO-101, expect the handling to feel different at first.

<div align="center">
<img src="media/images/wrist-orientation.gif" alt="SO-101 leader and ParaFlex follower side by side in the upright wrist pose, camera on top" width="720">
<br><sub>Leader and follower side by side, 2× speed. <a href="media/videos/wrist-orientation.webm">WebM</a></sub>
</div>

> [!NOTE]
> **Datasets and policies:** the gripper's geometry, its upright wrist pose
> and the meaning of its action differ from the stock gripper, so policies
> trained on stock-gripper datasets will not transfer directly. Record new
> demonstrations, or fine-tune.

### Datasets and models

| Hugging Face Hub | Task | Episodes |
|---|---|:-:|
| [aslowoldman/so101_paraflex_chip_in_cup_clean](https://huggingface.co/datasets/aslowoldman/so101_paraflex_chip_in_cup_clean) (dataset) | Pick up a potato chip and drop it into a cup | 57 |
| [aslowoldman/act_so101_paraflex_chip_in_cup](https://huggingface.co/aslowoldman/act_so101_paraflex_chip_in_cup) (ACT policy) | Same, trained on the dataset above | — |

The ACT policy runs the [learned-policy clip](#use-cases). It is a baseline
for one arm in one room and will not transfer to another setup as is; use it
to reproduce the clip or as a starting point for your own training.

Recorded a dataset with ParaFlex? Tag it `paraflex` on the Hub and open a PR to list it here.

### Simulation

<div align="center">
<img src="media/images/sim-raspberry.gif" alt="MuJoCo simulation: SO-101 with ParaFlex picking up a soft raspberry and placing it on another plate, wrist-camera view inset" width="480">
<br><sub>MuJoCo: the Fin Ray fins bend around a soft raspberry in a gentle 30 % grasp (about 1.2 N per fin), with the wrist-camera view inset. <a href="media/videos/sim-raspberry.webm">WebM</a></sub>
</div>

[`simulation/`](simulation/) has first-draft MJCF and URDF models of the
SO-101 with ParaFlex: rack-and-pinion jaws calibrated to the LeRobot
follower, the measured grip force, Fin Ray fins that bend and wrap, and
the wrist camera at the lens. Its [README](simulation/README.md) covers
how to build, check and tune them, and how to make this clip.

---

## Roadmap

- [x] Combine the pgripper parallel mechanism with the XLeRobot soft fins (first CAD)
- [x] Add the soft-fin STL and a matching fin holder
- [x] First print and fit check on an SO-101
- [x] Measure stroke, envelope and open → close time
- [ ] Measure grip force properly ([#2](https://github.com/FrederikHasecke/paraflex-gripper/issues/2)), payload and mass
- [x] Assembly guide with renders
- [ ] Rebuilt files as STEP files for remixing in other CAD tools
- [x] Wrist camera mount (SO-101 32 × 32 mm UVC mount)
- [x] URDF / MJCF model for simulation ([first draft](simulation/))
- [x] Publish a LeRobot dataset recorded with ParaFlex and an ACT policy trained on it

---

## Citation

If you use ParaFlex in research, please cite it (GitHub also offers
"Cite this repository" from [`CITATION.cff`](CITATION.cff)):

```bibtex
@misc{paraflex_gripper,
  title        = {ParaFlex Gripper: A Parallel, Compliant Gripper for the SO-101 Arm},
  author       = {Hasecke, Frederik},
  year         = {2026},
  howpublished = {\url{https://github.com/FrederikHasecke/paraflex-gripper}},
  note         = {Open-source hardware}
}
```

Please also credit the upstream projects listed below.

## Credits

ParaFlex stands on the shoulders of:

- **[SO-100 / SO-101](https://github.com/TheRobotStudio/SO-ARM100)**, by The Robot Studio and Hugging Face: the target arm.
- **[Norma Core Parallel Jaw Gripper](https://github.com/norma-core/norma-core/tree/0d17bb300d712eeb5437d41ddb95ce380b5384e6/hardware/pgripper)**: the parallel-jaw mechanism.
- **[XLeRobot](https://github.com/Vector-Wangel/XLeRobot/tree/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware)**, by Vector-Wangel and contributors: the soft Fin Ray fingers.
- **[LeRobot](https://github.com/huggingface/lerobot)**: the software stack.

[docs/ATTRIBUTION.md](docs/ATTRIBUTION.md) lists the source files, exact
revisions and licenses, and [NOTICE](NOTICE) holds the distributed credits.
These credits do not imply that the upstream projects endorse ParaFlex.

## Contributing

Issues and PRs are welcome, especially build reports, measurements, new arm
adapters and datasets. See [CONTRIBUTING.md](CONTRIBUTING.md) for where files
go and how to document remixed parts.

## License

[Apache License 2.0](LICENSE). Upstream works keep their original authorship
and notices; see [NOTICE](NOTICE).
