# paraflex-camera_mount_xiao.stl: change notice

This file is a modified version of upstream work, distributed under the
Apache License 2.0 (section 4(b)). The changes were made by the ParaFlex
Gripper contributors.

## Sources

| Project | Upstream file | Revision | License |
|---|---|---|---|
| SO-100 / SO-101 (The Robot Studio) | [`Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl`](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl) | `a758567c3978dfeefe282ede0500085a48fe8f78` | [Apache-2.0](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/LICENSE) |

## Modifications

- Added a snap-in pocket for a Seeed XIAO RP2040 (board 21.2 × 17.6 mm,
  PCB 1.3 mm, measured with a caliper) on the
  front face of the middle arm, below the camera: a raised platform under
  the middle of the board, fixed stops and two corner ledges at the USB end,
  fixed stops at the far end (their board-facing side slopes 45° below
  the board), and a snap hook over the board's long edge at one far corner. The hook's post runs through a slot in the arm to a
  boss behind it and bends sideways, along the print layers when the part
  is printed on its side; its undersides slope 45° so it needs no support.
  The 14 edge pads stay uncovered for soldering, and the ledges and the
  hook's lip end clear of a pin header on them (header position ESTIMATE:
  7-pin rows at 2.54 mm, centred on the board). The USB-C socket faces the
  side of the mount. Fit in the model: 0.05 mm between the board and the
  ledges and lip, 0.05 mm to the USB-end stops, 0.1 mm to the far stops
  and to the posts beside the USB end, 0.3 mm to the hook post; the lip
  reaches 0.7 mm over the board.
- The rest of the mesh and its coordinate frame are unchanged.

## Tools

Edited in Blender 5.3. Units: millimetres.
