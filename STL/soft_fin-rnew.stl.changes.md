# soft_fin-rnew.stl: change notice

This file is a modified version of upstream work, distributed under the
Apache License 2.0 (section 4(b)). The changes were made by the ParaFlex
Gripper contributors.

## Sources

| Project | Upstream file | Revision | License |
|---|---|---|---|
| XLeRobot | [`hardware/SO101_soft_fin.stl`](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware/SO101_soft_fin.stl) | `b017b5e6354bd9f61f4247a920c72622ca0aade0` | [Apache-2.0](https://github.com/Vector-Wangel/XLeRobot/blob/b017b5e6354bd9f61f4247a920c72622ca0aade0/LICENSE) |

## Modifications

- Removed the original body and finger holder, leaving only the soft fin.
- Added a pocket for a stack of four Ø3 × 2 mm magnets along the fin near
  the root, for the TMAG5273 Hall sensor on the sensor ear. The pocket has a
  teardrop section, so print the fin with its −z side face on the bed.
- Added a sleeve around the pocket: a boss on the back of the fin and a fill
  into the first rib cells below the back wall.
- Added a loading channel from the pocket to the root corner; the stack is
  pushed in from the root and glued.

## Tools

Edited in Blender 5.2. Units: millimetres.
