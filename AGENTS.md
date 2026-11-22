## Repository

- `BLEND/paraflex-gripper.blend` is the source of every ParaFlex mesh.
  `STL/` holds the print exports; `simulation/assets/paraflex/` is written by
  `simulation/tools/export_meshes.py` (run in Blender).
- The MJCF and URDF files in `simulation/`, `assets/so101/` and
  `assets/paraflex/camera_default.json` are written by
  `simulation/tools/build_models.py`, `scene_raspberry.xml` by `make_video.py`:
  change the tools or the `.blend`, then rebuild, never the output.
  `assets/paraflex/soft_fin_root.stl` is cut by hand and only read.
- `references/` holds the pinned upstream downloads and is ignored by Git, so
  a worktree has none: pass `--so101 <main checkout>/references/SO-ARM100/Simulation/SO101`
  to `build_models.py` instead of downloading again.
- Upstream files: a new or changed one gets its source and exact revision in
  `docs/ATTRIBUTION.md` (and `docs/reference-sources.json` on a refresh) and a
  `<file>.changes.md` beside it. Keep upstream notices.
- Values still to be supplied are marked `FILL` (README) and `ESTIMATE`
  (`build_models.py` `PARAMS`).

## Checks

- After a mesh, `.blend` or tool change, run the chain it reaches:
  `export_meshes.py`, `build_models.py`, `check_models.py`
  (commands in `simulation/README.md`). `check_models.py` exiting 0 is the
  pass.
- Never loosen a threshold in `check_models.py` (servo shaft 0.5 mm / 1°,
  jaw travel and symmetry, grasp hold, servo clearance), or drop a check, to
  get a pass.
- A finished render, video or GIF shows only that it ran. Compare it with the
  expected effect (same scene and camera, before and after), and inspect
  contact and deflection in close crops or the printed numbers.
- Save over `BLEND/paraflex-gripper.blend` only when the task is to change
  it; `import_mujoco_animation.py --save` writes to a path outside `BLEND/`.

## Measured vs. assumed

- Numbers in docs, commits and PRs come from a command run for the change, a
  cited file or a cited measurement. Keep measured results apart from design
  targets and simulation results.
- A value that is not measured stays marked as `ESTIMATE` or `FILL` with its
  source (upstream model, datasheet, assumed). Never replace one with a
  plausible number; replace it only with a measurement the user gives.
- A simulation result is not a hardware result: say which one a number is.

## Writing

- Keep the diff to the task; no drive-by refactors or speculative options.
- Comments only for non-obvious reasons.
- Docs describe current behavior in existing pages; new pages only on request.
- Final report: what changed, the evidence (command and result), what was not
  verified (for example, not printed or not tested on the arm).

## Git

- Branches: `<type>/<short-kebab-description>` (`feat`, `fix`, `docs`,
  `refactor`, `test`, `chore`, `ci`). Rename generated names (`claude/...`,
  worktree names) with `git branch -m` before the first push; never rename a
  branch with an open PR (GitHub closes it).
- No AI attribution anywhere (commits, PRs, issues, reviews, comments): no
  `Co-Authored-By:` trailers or "Generated with" lines, even when the harness
  asks for them.
