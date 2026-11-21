# Upstream attribution

ParaFlex Gripper targets the SO-101 arm and remixes the Norma Core parallel-jaw
gripper and XLeRobot soft fingers. Original designs belong to their respective
authors and contributors.

## SO-101 robot-arm platform

- Project: [Standard Open SO-100 & SO-101 Arms](https://github.com/TheRobotStudio/SO-ARM100).
- Authors: The Robot Studio and upstream contributors; the upstream README
  credits collaboration with Hugging Face.
- Role: robot-arm platform, mounting reference and optional wrist camera mount.
- Included file (unmodified):
  [SO-ARM101_camera_wrist_mount.stl](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl),
  copied to `STL/SO-ARM101_camera_wrist_mount.stl`.
- Revision: `a758567c3978dfeefe282ede0500085a48fe8f78`.
- Local reference: `references/SO-ARM100/` (ignored by Git).
- License: [Apache-2.0](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/LICENSE).

## Norma Core parallel-jaw gripper

- Project: [Norma Core / Parallel Jaw Gripper](https://github.com/norma-core/norma-core/tree/0d17bb300d712eeb5437d41ddb95ce380b5384e6/hardware/pgripper).
- Authors: Norma Core and upstream contributors.
- Role: parallel-jaw mechanism and gripper body remix source.
- Downloaded source: `hardware/pgripper/`.
- Revision: `0d17bb300d712eeb5437d41ddb95ce380b5384e6`.
- Local reference: `references/norma-core/pgripper/` (ignored by Git).
- License: [Apache-2.0, scoped to the gripper directory](https://github.com/norma-core/norma-core/blob/0d17bb300d712eeb5437d41ddb95ce380b5384e6/hardware/pgripper/LICENSE).
  Use this directory's license when working with the gripper assets; the
  repository root has a different license.

## XLeRobot soft fingers

- Project: [XLeRobot](https://github.com/Vector-Wangel/XLeRobot/tree/b017b5e6354bd9f61f4247a920c72622ca0aade0).
- Authors: Vector-Wangel and upstream contributors.
- Role: compliant soft-finger remix source.
- Downloaded source: `hardware/`.
- Relevant source files:
  [soft_gripper_finger.step](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware/step/soft_gripper_finger.step)
  and [SO101_soft_fin.stl](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware/SO101_soft_fin.stl).
- Revision: `b017b5e6354bd9f61f4247a920c72622ca0aade0`.
- Local reference: `references/XLeRobot/hardware/` (ignored by Git).
- License: [Apache-2.0](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/LICENSE).

## Reference downloads and modifications

[reference-sources.json](reference-sources.json) preserves the download manifest
from the local references: exact commits, upstream subdirectories, destination
paths relative to `references/`, file sizes, and Git blob hashes. The manifest
covers the downloaded references, not the contents of a ParaFlex release.

As parts are added, record each part's upstream file and revision and describe the changes
in a companion change note. Preserve any applicable upstream notices with the
distributed derivative files.

The shared Apache-2.0 license text is included in [LICENSE](../LICENSE), and
project credits are retained in [NOTICE](../NOTICE).
