# paraflex-camera_mount_xiao.stl: change notice

This file is a modified version of upstream work, distributed under the
Apache License 2.0 (section 4(b)). The changes were made by the ParaFlex
Gripper contributors.

## Sources

| Project | Upstream file | Revision | License |
|---|---|---|---|
| SO-100 / SO-101 (The Robot Studio) | [`Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl`](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl) | `a758567c3978dfeefe282ede0500085a48fe8f78` | [Apache-2.0](https://github.com/TheRobotStudio/SO-ARM100/blob/a758567c3978dfeefe282ede0500085a48fe8f78/LICENSE) |

## Modifications

- Added a snap-in pocket for a Seeed XIAO RP2040 (21 × 17.8 mm) on the
  front face of the middle arm, below the camera: a raised platform under
  the middle of the board, fixed stops and two corner ledges at the USB end,
  fixed stops and a snap hook at the far end. The hook is a tapered post
  through a slot in the arm, rooted on a boss behind the arm, so it bends
  along the print layers. The 14 edge pads stay uncovered for soldering. The USB-C socket faces the side of the mount.
- The rest of the mesh and its coordinate frame are unchanged.

## Tools

Edited in Blender 5.3. Units: millimetres.
