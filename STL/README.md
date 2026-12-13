# Print files

| File | Part | Source |
|---|---|---|
| [`paraflex-body.stl`](paraflex-body.stl) | Gripper body | Remix of Norma Core `Gripper_Base.stl` |
| [`Gripper_Gear.stl`](Gripper_Gear.stl) | Drive gear | Unmodified Norma Core part |
| [`paraflex-fin_holder.stl`](paraflex-fin_holder.stl) | Fin holder (×2) | Remix of Norma Core `Gripper_Jaw.stl` with the XLeRobot fin mount |
| [`soft_fin.stl`](soft_fin.stl) | Soft fin (×2, TPU) | Remix of XLeRobot `SO101_soft_fin.stl` |
| [`SO-ARM101_camera_wrist_mount.stl`](SO-ARM101_camera_wrist_mount.stl) | Optional camera mount | Unmodified SO-101 part |
| [`paraflex-camera_mount_xiao.stl`](paraflex-camera_mount_xiao.stl) | Optional camera mount with a snap-in pocket for a Seeed XIAO RP2040 (Hall-sensor option), in place of `SO-ARM101_camera_wrist_mount.stl`. Solder the wires to the XIAO's edge pads first; the pads stay uncovered. Slide the USB end under the two corner ledges, then press the far end down until the hook clicks. Print it on its side as stored (USB side down, supports from 55°): the snap hook bends along the layers and prints without support; the two far stops (only under their 1.2 mm board-contact strip) and parts of the upstream mount still need some. Not yet printed or tested. | Remix of SO-101 `SO-ARM101_camera_wrist_mount.stl` |
| [`paraflex-camera_mount_xiao_bottom.stl`](paraflex-camera_mount_xiao_bottom.stl) | Optional camera mount with the same XIAO pocket on the back of the middle arm, so the pins and cables point away from the camera. Solder the wires or pin header to the XIAO's edge pads first. Slide the USB end under the two corner ledges, then press the far end in until both hooks click. Print it on its side as stored (USB side down, supports from 55°): the two snap hooks bend along the layers and print without support; the two far stops (only under their 1.2 mm board-contact strip) and parts of the upstream mount still need some. Not yet printed or tested. | Remix of SO-101 `SO-ARM101_camera_wrist_mount.stl` |
| [`soft_fin-rnew.stl`](soft_fin-rnew.stl) | Optional soft fin (TPU) for the Hall-sensor ear, with a pocket for a stack of four 3 × 2 mm N52 discs along the fin near the root. Stack the discs, push them in through the channel at the root corner until they stop, and glue them so the stack acts as one piece. Print it lying on its −z side face (the lowest z in the file), so the pocket's teardrop roof points up. Not yet printed or tested. | Remix of XLeRobot `SO101_soft_fin.stl` |
| [`paraflex-sensor_ear.stl`](paraflex-sensor_ear.stl) | Optional Hall-sensor ear (PLA), holds an Adafruit TMAG5273 breakout (#6490) tilted 30° over the root of `soft_fin-rnew.stl`. Mounting and print orientation: FILL. Not yet printed or tested. | New ParaFlex part |

Each upstream-derived file has a companion `<file>.changes.md` with its
source, pinned revision, license and modifications. Keep these notices when
redistributing the files, and add one for every new remixed or copied file;
see [CONTRIBUTING.md](../CONTRIBUTING.md).

Print settings are in the main [README](../README.md#printing). Slicer
projects (`.3mf`) may be added here; note the slicer version.
