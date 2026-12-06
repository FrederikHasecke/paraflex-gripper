# Print files

| File | Part | Source |
|---|---|---|
| [`paraflex-body.stl`](paraflex-body.stl) | Gripper body | Remix of Norma Core `Gripper_Base.stl` |
| [`Gripper_Gear.stl`](Gripper_Gear.stl) | Drive gear | Unmodified Norma Core part |
| [`paraflex-fin_holder.stl`](paraflex-fin_holder.stl) | Fin holder (×2) | Remix of Norma Core `Gripper_Jaw.stl` with the XLeRobot fin mount |
| [`soft_fin.stl`](soft_fin.stl) | Soft fin (×2, TPU) | Remix of XLeRobot `SO101_soft_fin.stl` |
| [`SO-ARM101_camera_wrist_mount.stl`](SO-ARM101_camera_wrist_mount.stl) | Optional camera mount | Unmodified SO-101 part |
| [`paraflex-camera_mount_xiao.stl`](paraflex-camera_mount_xiao.stl) | Optional camera mount with a snap-in pocket for a Seeed XIAO RP2040 (Hall-sensor option), in place of `SO-ARM101_camera_wrist_mount.stl`. Solder the wires to the XIAO's edge pads first; the pads stay uncovered. Slide the USB end under the two corner ledges, then press the far end down until the hook clicks. Print it on its side as stored (USB side down, supports from 55°): the snap hook bends along the layers and prints without support; the two far stops (only under their 0.9 mm board-contact strip) and parts of the upstream mount still need some. Not yet printed or tested. | Remix of SO-101 `SO-ARM101_camera_wrist_mount.stl` |
| [`soft_fin-magnet_3x2.stl`](soft_fin-magnet_3x2.stl) | Optional soft fin with a magnet slot (TPU), for the Hall-sensor ear. Takes a 3 × 2 mm N52 disc standing on edge, faces across the back wall. Pause the print above 12.40 mm, insert the disc with the marked face toward the fin's back, resume. Not yet printed or tested. | Remix of XLeRobot `SO101_soft_fin.stl` |
| [`soft_fin-magnet_3x2_open.stl`](soft_fin-magnet_3x2_open.stl) | Optional soft fin with an open magnet pocket (TPU), for printers that cannot pause. Same 3 × 2 mm N52 disc and position as `soft_fin-magnet_3x2.stl`. Push the disc, marked face out, through the 3.1 × 2.35 mm slot on the fin's back until it snaps behind the lips above and below it; a drop of CA gel is optional. The lips are steps in print height, sized for 0.2 mm layers. Not yet printed or tested. | Remix of XLeRobot `SO101_soft_fin.stl` |
| [`paraflex-sensor_ear.stl`](paraflex-sensor_ear.stl) | Optional Hall-sensor ear (×1 per sensing fin, PLA). Holds an Adafruit TMAG5273 breakout (#6490) over the fin's back wall without screws: tuck the board's root-side edge onto the two ramps, then press the tip side until both hooks click. Release by pushing the hooks outward. Clamps to the fin holder's nut-trap side with the two fin screws (M3 × 40 instead of M3 × 30). Print with the nut recesses on the bed, no supports. Not yet printed or tested. | New ParaFlex part |
| [`paraflex-sensor_ear_screw.stl`](paraflex-sensor_ear_screw.stl) | Optional screw variant of `paraflex-sensor_ear.stl` (×1 per sensing fin, PLA), for a board that should not come loose. The tip-side snap hooks are replaced by two M2.5 × 10 pan-head screws through the board's tip-side holes into two M2.5 nuts held in pockets on the roof. Use brass or A2/A4 stainless screws and nuts, not plain or hardened carbon steel, which can stay magnetised and shift the sensor's offset. Slide the nuts into their pockets from the slots on the board-centre side, tuck the board's root-side edge onto the two ramps, lay the tip side on the standoffs and screw it from the PCB back; tighten only until snug, the standoffs are thin. Then clamp the ear to the fin holder (M3 × 40, as for the snap-fit ear). The root-side holes stay empty: the fin passes about 1 mm under them. Print with the nut recesses on the bed, no supports. Not yet printed or tested. | New ParaFlex part |

Each upstream-derived file has a companion `<file>.changes.md` with its
source, pinned revision, license and modifications. Keep these notices when
redistributing the files, and add one for every new remixed or copied file;
see [CONTRIBUTING.md](../CONTRIBUTING.md).

Print settings are in the main [README](../README.md#printing). Slicer
projects (`.3mf`) may be added here; note the slicer version.
