<!--
  Maintainer note: every value or asset still to be supplied is marked with
  a FILL comment. List them with:   grep -rn "FILL" README.md
  The media files are listed with sizes and shot notes in media/README.md.
-->

<div align="center">

# ParaFlex Gripper

**A parallel-jaw gripper with compliant Fin Ray fingers for the SO-101 arm.**
3D-printed, driven by the stock STS3215 gripper servo, works with LeRobot.

<!-- FILL: media/images/hero-demo.gif: 6–8 s loop of the gripper on an SO-101 picking a soft or fragile object -->
<img src="media/images/hero-demo.gif" alt="ParaFlex Gripper on an SO-101 arm picking up a soft object" width="720">

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
[![Status: alpha](https://img.shields.io/badge/Status-alpha%20%2F%20WIP-orange.svg)](#roadmap)
[![Arm: SO-101](https://img.shields.io/badge/Arm-SO--101-6f42c1.svg)](https://github.com/TheRobotStudio/SO-ARM100)
[![LeRobot](https://img.shields.io/badge/Software-LeRobot-yellow.svg)](https://github.com/huggingface/lerobot)
[![Print: PLA + TPU](https://img.shields.io/badge/Print-PLA%20%2B%20TPU%2095A-green.svg)](#printing)
<!-- FILL: update the cost and assembly-time badges once measured -->
[![Cost](https://img.shields.io/badge/Cost-~%24TBD-lightgrey.svg)](#bill-of-materials)
[![Assembly](https://img.shields.io/badge/Assembly-TBD%20min-lightgrey.svg)](#assembly)

**[Demo](#demo)** · **[Use cases](#use-cases)** · **[Specs](#specifications)** · **[Build it](#build-it)** · **[LeRobot setup](#software-setup-lerobot)** · **[Cite](#citation)**

</div>

---

## Why ParaFlex?

Grippers for the SO-101 are usually either **parallel and rigid** or
**compliant and angular**. ParaFlex is both: two jaws that stay parallel,
fitted with soft Fin Ray fingers that conform to the object.

| Gripper for SO-101 | Jaw motion | Contact | Stroke | Force | Servo |
|---|---|---|---|---|---|
| [Stock SO-101 gripper](https://github.com/TheRobotStudio/SO-ARM100) | Angular (one moving jaw) | Rigid | — | — | STS3215 |
| [XLeRobot soft fins](https://github.com/Vector-Wangel/XLeRobot/tree/main/hardware) | Angular (one moving jaw) | **Compliant** (TPU Fin Ray) | — | — | STS3215 |
| [Norma Core pgripper](https://github.com/norma-core/norma-core/tree/main/hardware/pgripper) | **Parallel** | Rigid | 54 mm | ≥ 4 kg | STS3215 |
| [Robonine parallel gripper](https://github.com/roboninecom/SO-ARM100-101-102-Parallel-Gripper) | **Parallel** | Rigid | 84 mm | 120 N | STS3215 |
| **ParaFlex (this repo)** | **Parallel** | **Compliant** (TPU Fin Ray) | TBD <!-- FILL: measured stroke --> | TBD <!-- FILL: measured grip force --> | STS3215 |

<sub>The upstream values come from each project's README. Blank cells mean the project does not publish the value.</sub>

**Parallel jaws:**

- The grasp center does not move as the gripper closes, so the TCP is predictable for IK, scripted grasps and learned policies.
- Both fingers reach the object at once, so it is not shoved sideways.
- Flat, thin and box-shaped objects are easier to pick off a table.

**Compliant fingers:**

- The fins wrap around round, irregular and fragile objects, which gives a larger contact patch at lower pressure.
- They forgive a few millimetres of position error. That matters for imitation-learning policies, which are rarely precise.
- They spread the load on soft items such as fruit, eggs, bags and cloth.

**Trade-offs** (be honest with yourself before printing):

- Small or very thin items (< TBD mm <!-- FILL -->) are less precise than with rigid fingertips.
- Holding force on heavy, rigid objects is lower than with rigid parallel jaws, because the fins deflect.
- TPU fins wear and are a consumable. Expect to reprint them.

---

## Demo

<!-- FILL: media/images/demo-reel.gif: 10–15 s montage of the use cases below.
     The full video is linked underneath. -->
<div align="center">
<a href="https://www.youtube.com/watch?v=FILL_VIDEO_ID"><img src="media/images/demo-reel.gif" alt="ParaFlex demo reel: several objects picked by an SO-101" width="720"></a>

**[Watch the full demo (YouTube)](https://www.youtube.com/watch?v=FILL_VIDEO_ID)** <!-- FILL: YouTube ID -->
</div>

<!--
  OPTIONAL inline player: GitHub plays a video inline in a README only when it
  was uploaded through the GitHub web editor (drag the .mp4 into the editor;
  the limit is 10 MB on free accounts). That produces a bare URL like the
  following line. Paste it on its own line, with a blank line above and below:

  https://github.com/user-attachments/assets/FILL-ASSET-ID

  A relative link to media/videos/*.mp4 shows only a download link, not a player.
-->

---

## Use cases

Every clip is teleoperated (leader → follower) unless it says *policy*.
<!-- FILL: change a caption to "policy" when the clip shows an autonomous rollout -->

<table>
  <tr>
    <td align="center" width="33%">
      <img src="media/images/usecase-fragile.gif" alt="Picking a fragile object" width="260"><br>
      <b>Fragile</b><br><sub>Egg, strawberry, tomato <!-- FILL --></sub>
    </td>
    <td align="center" width="33%">
      <img src="media/images/usecase-irregular.gif" alt="Picking an irregular object" width="260"><br>
      <b>Irregular shapes</b><br><sub>Fruit, toys, tools <!-- FILL --></sub>
    </td>
    <td align="center" width="33%">
      <img src="media/images/usecase-cylindrical.gif" alt="Picking a cylindrical object" width="260"><br>
      <b>Cylindrical</b><br><sub>Cup, can, bottle <!-- FILL --></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="media/images/usecase-flat.gif" alt="Picking a flat object from a table" width="260"><br>
      <b>Flat and thin</b><br><sub>Card, phone, book <!-- FILL --></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-deformable.gif" alt="Handling a deformable object" width="260"><br>
      <b>Deformable</b><br><sub>Cloth, bag, sponge <!-- FILL --></sub>
    </td>
    <td align="center">
      <img src="media/images/usecase-policy.gif" alt="Autonomous policy rollout" width="260"><br>
      <b>Learned policy</b><br><sub>ACT / SmolVLA rollout <!-- FILL --></sub>
    </td>
  </tr>
</table>

### How the fingers conform

| Open → closing on an object | Fin deflection close-up |
|:-:|:-:|
| <img src="media/images/mechanism.gif" alt="Jaws closing in parallel" width="360"> | <img src="media/images/fin-closeup.jpg" alt="Fin Ray finger wrapping around an object" width="360"> |
| Both jaws travel in parallel, driven by one servo. | When pushed at a point, the fin bends *toward* the load instead of away from it (the Fin Ray effect). |

---

## Specifications

<div align="center">
<img src="media/images/render-dimensions.png" alt="ParaFlex dimension drawing" width="600">
</div>

Status is *confirmed* (measured or fixed by design) or *target* (not yet measured).
<!-- FILL: one row at a time; change "target" to "confirmed" once measured, and give the method under "Test method" -->

| Parameter | Value | Status |
|---|---|:-:|
| Jaw motion | Parallel, symmetric | confirmed |
| Full stroke (fins open, tip to tip) | TBD mm | target |
| Minimum graspable width | TBD mm | target |
| Maximum graspable width | TBD mm | target |
| Finger length / width | TBD / TBD mm | target |
| Grip force at stall, 12 V | TBD N | target |
| Maximum payload (rigid cylinder, ⌀ TBD mm) | TBD g | target |
| Open → close time, full stroke | TBD s | target |
| Mass, without servo | TBD g | target |
| Mass, with servo | TBD g | target |
| Envelope (W × D × H) | TBD × TBD × TBD mm | target |
| Fin material | TPU 95A | confirmed |
| Body material | PLA / PETG <!-- FILL: confirm --> | target |
| Actuator | Feetech STS3215, 7.4 V or 12 V | confirmed |
| Wrist camera mount | TBD <!-- FILL: compatible with the SO-101 wrist camera mount? --> | target |

<details>
<summary><b>Test method</b> (for comparable numbers)</summary>

<!-- FILL: describe how you measured each value so other people can reproduce it -->
- **Grip force:** STS3215 at TBD V, torque limit TBD, measured with TBD (force gauge or load cell) between the fin centres.
- **Payload:** object lifted and held for 10 s at TBD; the largest mass not to slip.
- **Stroke:** calipers, fin tips, gripper fully open versus fully closed.
- **Speed:** time from fully open to fully closed at the servo's default speed, averaged over 10 cycles.

</details>

### Grasp benchmark

Success rate over *N* teleoperated (or policy) grasps per object.
<!-- FILL: run it and fill in the table. YCB-style objects make it comparable to published results. -->

| Object | Stock SO-101 | XLeRobot fins | Rigid parallel | **ParaFlex** |
|---|:-:|:-:|:-:|:-:|
| Egg | TBD | TBD | TBD | TBD |
| Strawberry | TBD | TBD | TBD | TBD |
| Tennis ball | TBD | TBD | TBD | TBD |
| Coffee mug (body) | TBD | TBD | TBD | TBD |
| Credit card, flat on the table | TBD | TBD | TBD | TBD |
| Folded T-shirt | TBD | TBD | TBD | TBD |
| Marker pen | TBD | TBD | TBD | TBD |

---

## Compatibility

| Platform | Status | Notes |
|---|---|---|
| SO-101 follower | In testing <!-- FILL: "Tested" once tested --> | Replaces the stock gripper. Uses the gripper servo (ID 6). |
| SO-100 follower | Untested | <!-- FILL --> |
| [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) | Untested | Uses SO-101 arms, so it should fit. <!-- FILL --> |
| [LeKiwi](https://github.com/SIGRobotics-UIUC/LeKiwi) | Untested | Uses an SO-101 arm, so it should fit. <!-- FILL --> |
| [ElRobot](https://github.com/norma-core/norma-core) | Untested | The pgripper fits ElRobot; the ParaFlex body has not been checked. <!-- FILL --> |
| SO-ARM102 | Untested | <!-- FILL --> |

Built ParaFlex for another arm? [Open a build report](https://github.com/FrederikHasecke/paraflex-gripper/issues/new?template=build-report.yml) with a photo and we'll add it.

---

## Build it

<div align="center">
<img src="media/images/render-exploded.png" alt="Exploded view of the ParaFlex parts" width="640">
</div>

### Bill of materials

| Qty | Part | Notes | Est. cost |
|:-:|---|---|--:|
| 1 | Feetech STS3215 servo | Stock SO-101 gripper servo; reuse yours | (reused) |
| 1 | Printed gripper body | [`STL/body-paraflex.stl`](STL/body-paraflex.stl), PLA/PETG | TBD |
| TBD <!-- FILL --> | Printed finger carrier | [`STL/finger-paraflex.stl`](STL/finger-paraflex.stl), PLA/PETG | TBD |
| 2 | Printed soft fin | `STL/TBD.stl` <!-- FILL: add the fin STL -->, TPU 95A | TBD |
| TBD | Screws M? × ? | <!-- FILL: list fasteners --> | TBD |
| TBD | Other hardware | <!-- FILL: bearings, rods, inserts? --> | TBD |
| | **Total (excluding servo)** | | **TBD** |

**Tools:** TBD <!-- FILL: e.g. PH1 screwdriver, 2 mm hex key -->

<img src="media/images/bom-flatlay.jpg" alt="All ParaFlex parts and hardware laid out" width="640">

### Printing

| Part | Material | Qty | Orientation | Layer | Walls | Infill | Supports | Time |
|---|---|:-:|---|:-:|:-:|:-:|:-:|:-:|
| Body | PLA / PETG | 1 | TBD | 0.2 mm | 4 | TBD % | TBD | TBD h |
| Finger carrier | PLA / PETG | TBD | TBD | 0.2 mm | 4 | TBD % | TBD | TBD h |
| Soft fin | **TPU 95A** | 2 | TBD (flat) | TBD mm | TBD | TBD % | No | TBD h |
<!-- FILL: confirm every setting from a successful print -->

**Tips for the TPU fins**

- Print slowly (TBD mm/s) and turn retraction down or off. Direct-drive extruders work best.
- Ribs need to bend without delaminating. If they crack, raise the nozzle temperature.
- The wall count and rib thickness set the stiffness. <!-- FILL: describe the effect of 95A versus 85A, if you tested it -->

<img src="media/images/print-orientation.png" alt="Slicer screenshot showing the print orientation of every part" width="640">

### Assembly

> [!IMPORTANT]
> Before mounting the fingers, move the gripper servo to a known position (for
> example with the Feetech software or `lerobot-setup-motors`), so the jaws
> mesh symmetrically. <!-- FILL: confirm the procedure and the open/closed position -->

| Step | | |
|:-:|---|---|
| 1 | <img src="media/images/assembly-01.jpg" width="320" alt="Assembly step 1"> | TBD <!-- FILL: e.g. attach the servo horn and gear --> |
| 2 | <img src="media/images/assembly-02.jpg" width="320" alt="Assembly step 2"> | TBD <!-- FILL --> |
| 3 | <img src="media/images/assembly-03.jpg" width="320" alt="Assembly step 3"> | TBD <!-- FILL --> |
| 4 | <img src="media/images/assembly-04.jpg" width="320" alt="Assembly step 4"> | TBD <!-- FILL: slide on the fins --> |
| 5 | <img src="media/images/assembly-05.jpg" width="320" alt="Assembly step 5"> | TBD <!-- FILL: test the full stroke by hand --> |
| 6 | <img src="media/images/mount-so101.jpg" width="320" alt="Gripper mounted on an SO-101 wrist"> | Mount on the SO-101 wrist. <!-- FILL: screws and orientation --> |

Assembly video: TBD <!-- FILL: YouTube link, or delete this line -->

---

## Software setup (LeRobot)

ParaFlex reuses the SO-101 gripper servo, so the standard `so101_follower`
robot type should drive it without code changes. <!-- FILL: confirm once tested on hardware -->
**Recalibrate**, because the gripper's range differs from the stock gripper:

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

During calibration, move the gripper from **fully open to fully closed with
the fins just touching**. Closing past contact squeezes the fins at every grasp
and heats the servo. <!-- FILL: recommended torque limit, if any -->

> [!NOTE]
> **Datasets and policies:** the gripper's geometry and the meaning of its
> action differ from the stock gripper, so policies trained on stock-gripper
> datasets will not transfer directly. Record new demonstrations, or fine-tune.

### Datasets and models

| Hugging Face Hub | Task | Episodes |
|---|---|:-:|
| TBD <!-- FILL: e.g. hf.co/datasets/<user>/paraflex_pick_fruit --> | TBD | TBD |
| TBD <!-- FILL: trained policy checkpoint --> | TBD | — |

Recorded a dataset with ParaFlex? Tag it `paraflex` on the Hub and open a PR to list it here.

### Simulation

URDF/MJCF models are not available yet; see the [roadmap](#roadmap).
<!-- FILL: link simulation/ once the models exist -->

---

## How it works

<div align="center">
<img src="media/images/render-section.png" alt="Section view of the ParaFlex drive train and fins" width="600">
</div>

- **Drive:** a single STS3215 drives both jaws symmetrically through the
  gear train of the Norma Core pgripper, so they stay parallel and centred.
  <!-- FILL: describe your changes to the pgripper mechanism (travel, guides, body) -->
- **Fingers:** each jaw carries a Fin Ray finger, adapted from the XLeRobot
  SO-101 soft fin. The fin is a triangle of two flexible outer beams joined by
  cross-ribs. A point load bends the structure toward the object, so the
  finger closes around it.
  <!-- FILL: describe your changes to the fins (length, rib count/angle, mounting) -->
- **Interface:** the fins mount on the jaws with TBD, so they can be swapped
  without disassembling the gripper. <!-- FILL: e.g. dovetail, screws, snap-fit -->

---

## Repository structure

```
├── STL/          Print-ready meshes
├── BLEND/        Blender source scene
├── docs/         Design notes and upstream attribution
├── media/
│   ├── images/   Photos, renders and GIFs used in this README
│   └── videos/   Source video clips (see media/README.md)
├── tools/        Helper scripts (video → GIF)
├── CITATION.cff  Citation metadata
├── LICENSE       Apache-2.0
└── NOTICE        Upstream credits
```

<!-- FILL: add STEP/ once neutral CAD exports exist -->

---

## Roadmap

- [x] Combine the pgripper parallel mechanism with the XLeRobot soft fins (first CAD)
- [ ] Add the soft-fin STL and a matching finger carrier
- [ ] First print and fit check on an SO-101
- [ ] Measure the specifications (stroke, force, payload, mass)
- [ ] Assembly guide with photos
- [ ] Run the grasp benchmark against the stock and rigid parallel grippers
- [ ] STEP exports for remixing in other CAD tools
- [ ] Wrist camera mount
- [ ] URDF / MJCF model for simulation
- [ ] Publish a LeRobot dataset and policy recorded with ParaFlex
- [ ] Slicer projects (.3mf) with saved settings

## Known issues

<!-- FILL: add problems found during building and testing, e.g. tolerances or screw access -->
- No physical build has been verified yet; treat the files as experimental.

---

## Citation

If you use ParaFlex in research, please cite it (GitHub also offers
"Cite this repository" from [`CITATION.cff`](CITATION.cff)):

```bibtex
@misc{paraflex_gripper,
  title        = {ParaFlex Gripper: A Parallel, Compliant Gripper for the SO-101 Arm},
  author       = {Hasecke, Frederik and contributors},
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
- **[Robonine SO-ARM100/101/102 Parallel Gripper](https://github.com/roboninecom/SO-ARM100-101-102-Parallel-Gripper)** and **[SO-ARM102](https://github.com/roboninecom/SO-ARM102)**: reference parallel grippers for this platform.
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
