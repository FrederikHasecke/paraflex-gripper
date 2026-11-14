# Contributing

This project is at the initial design stage. Describe the problem, proposed
change, and any fit or print results when contributing.

- Put Blender source scenes in `BLEND/`, editable CAD exchange files in `STEP/`,
  and printable meshes in `STL/`.
  Use matching, descriptive names for corresponding parts.
- Document CAD units, export settings, and design changes in `docs/`.
- Put project photos and renders in `media/images/`, and videos in `media/videos/`.
- Keep downloaded upstream files in the ignored `references/` directory.
  Record new sources and their exact revisions in `docs/ATTRIBUTION.md` and
  update `docs/reference-sources.json` when refreshing reference downloads.
- Retain upstream copyright and attribution notices. Mark modified upstream
  files as changed; where a CAD or mesh format cannot carry a readable change
  notice, add a companion `<filename>.changes.md` beside the file describing
  its source, revision, and modifications.
- Before submitting, open CAD and mesh exports in the appropriate viewer,
  check units and dimensions, and report what was actually printed or tested.

Contributions are provided under the project's [Apache-2.0 license](LICENSE).
