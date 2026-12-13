# paraflex-camera_mount_xiao_bottom.stl: change notice

This file is a modified version of upstream work, distributed under the
Apache License 2.0 (section 4(b)). The changes were made by the ParaFlex
Gripper contributors.

## Sources

| Project | Upstream file | Revision | License |
|---|---|---|---|
| SO-100 / SO-101 (The Robot Studio) | [`Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl`](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl) | `a758567c3978dfeefe282ede0500085a48fe8f78` | [Apache-2.0](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/LICENSE) |

## Modifications

- The pocket of `paraflex-camera_mount_xiao.stl` (board 21.2 × 17.6 mm,
  PCB 1.3 mm, measured with a caliper), mirrored through the middle arm
  onto its back face, so the pins and cables point away from the camera.
  The mirror lies in the print layers: the part prints on its side as
  stored, like the top-face version, and the 45° undersides stay 45°.
- The board hangs under the arm, so it is held by two fixed ledges at the
  USB end and a snap hook at each far corner. Each hook's post runs through
  a slot in the arm to a boss on the arm's front face. Both far stops are
  chamfered towards the middle of the board, clear of the hooks.
- Fit in the model: 0.05 mm between the board and the ledges and lips,
  0.05 mm to the USB-end stops, 0.1 mm to the far stops and to the posts
  beside the USB end, 0.3 mm to each hook post; each lip reaches 0.7 mm
  over the board. The ledges and lips end clear of a pin header on the
  edge pads (header position ESTIMATE: 7-pin rows at 2.54 mm, centred on
  the board).
- The rest of the mesh and its coordinate frame are unchanged.

## Tools

Edited in Blender 5.3. Units: millimetres. Built by the `build_cam_xiao.py`
text block in `BLEND/paraflex-gripper.blend` with `--bottom`.
