# Contributing

ParaFlex is at an early design stage. Build reports, measurements, fixes and
adapters for other arms are all welcome.

## Ways to help

- **Build report:** you printed and assembled it. Open a
  [build report](https://github.com/FrederikHasecke/paraflex-gripper/issues/new?template=build-report.yml) with photos,
  your print settings and what did or did not fit.
- **Problem:** something does not print, fit or move as described. Open a
  [problem report](https://github.com/FrederikHasecke/paraflex-gripper/issues/new?template=problem.yml).
- **Measurements:** stroke, grip force, payload or benchmark results. Say how
  you measured them (see "Test method" in the README) so the numbers can be compared.
- **Datasets and policies:** recorded a LeRobot dataset with ParaFlex? Tag it
  `paraflex` on the Hugging Face Hub and open a PR to list it in the README.
- **Design changes:** describe the problem, the change, and the fit or print
  results in the pull request.

## Where files go

| Folder | Contents |
|---|---|
| `BLEND/` | Blender source scene |
| `STL/` | Printable meshes; use names that match the source parts |
| `simulation/` | MuJoCo and URDF models and the tools that build them; see [simulation/README.md](simulation/README.md) |
| `docs/` | Attribution and the upstream download manifest |
| `media/` | Photos, renders, GIFs and short clips; see the shot list in [media/README.md](media/README.md) |
| `references/` | Downloaded upstream files; ignored by Git |

## Upstream files and attribution

- Record new sources and their exact revisions in `docs/ATTRIBUTION.md`, and
  update `docs/reference-sources.json` when you refresh the reference downloads.
- Keep upstream copyright and attribution notices. Beside each copied or
  remixed mesh, add a `<filename>.changes.md` with its source, revision and
  modifications.

## Before submitting

Open CAD and mesh exports in a viewer, check units and dimensions, and report
what you actually printed or tested. Keep measured results separate from
design targets.

Contributions are provided under the project's [Apache-2.0 license](LICENSE).
