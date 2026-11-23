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
