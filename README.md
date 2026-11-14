# ParaFlex Gripper

A gripper remix for the **SO-101** robot arm, combining the parallel-jaw
gripper from **Norma Core** with the compliant fingers from **XLeRobot**.

**Status:** initial project setup. CAD exports, print settings, assembly
instructions, and performance measurements will be added as the design develops.

## Photos and videos

TODO: add a hero photo, CAD overview, assembly photos, and a gripping demo.
Store project media in [media/](media/README.md).

<!-- Uncomment once these files exist:
![ParaFlex Gripper](media/images/paraflex-gripper.jpg)
![Gripping demo](media/images/gripping-demo.gif)
[Watch the demo](media/videos/gripping-demo.mp4)
-->

## Design

TODO: describe the remix, SO-101 mounting interface, jaw travel, finger geometry,
and supported servo. Record measured specifications after testing.

## Files

| Path | Contents |
| --- | --- |
| [BLEND/](BLEND/README.md) | Blender source scenes |
| [STL/](STL/README.md) | Mesh exports for printing |
| [docs/](docs/README.md) | Design notes, printing, assembly, and bill of materials |
| [media/](media/README.md) | Photos, renders, animations, and videos |
| `references/` | Local upstream downloads; excluded from Git |

## Printing

TODO: add part names, materials, print orientation, layer height, wall count,
infill, and support settings. Document rigid parts and flexible fingers separately.

## Bill of materials and assembly

TODO: list the servo, fasteners, printed parts, and tools, then add numbered
assembly steps with photos. Include mounting and calibration on the SO-101.

## Upstream projects and credits

- [SO-101 / SO-ARM100 — The Robot Studio](https://github.com/TheRobotStudio/SO-ARM100):
  the robot-arm platform this gripper targets.
- [Parallel Jaw Gripper — Norma Core](https://github.com/norma-core/norma-core/tree/0d17bb300d712eeb5437d41ddb95ce380b5384e6/hardware/pgripper):
  the parallel-jaw design used as a remix source.
- [XLeRobot — Vector-Wangel and contributors](https://github.com/Vector-Wangel/XLeRobot/tree/b017b5e6354bd9f61f4247a920c72622ca0aade0/hardware):
  the soft-finger design used as a remix source.

See [upstream attribution](docs/ATTRIBUTION.md) for source files, exact revisions,
and license references, and [NOTICE](NOTICE) for distributed credits.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for file placement and how to document changes.

## License

Licensed under the **Apache License 2.0**; see [LICENSE](LICENSE).
Upstream works retain their original authorship and notices; see [NOTICE](NOTICE).
