# State

Short status. `docs/PROGRESS.md` holds the detailed history but can lag behind. If records
disagree, trust the merged code and the latest test evidence. The coordinator has this file updated
as part of the repo's next PR, not in a PR of its own.

**Last updated:** 2026-12-28.

## Where things stand

- Plan Tasks 1-20 are done (checkpoints `cp-1` to `cp-5`). A coupled sweep also checks each
  actuator's stroke, and its speed when the path is timed.
- `griplab validate <case.json>` checks a case file's format with no OpenSim or model and writes
  nothing. It does not check model names or physics limits.
- `griplab doctor` checks the environment and model file before a run, and starts even without
  NumPy or SciPy.
- Core parsing, feasibility and the backend contract are under strict pyright. A new module must
  join the `strict` list in `pyproject.toml`.
- Property tests cover candidate ranking, stroke and speed checks, and load scaling in sweeps.

## Protection on `main`

Since 2026-12-28, changes land only through a PR with five required checks: `anti-slop`,
`ci-quality`, `gitleaks`, `test (ubuntu-latest, py3.12)` and `test (windows-latest, py3.12)`.
If a workflow change stops reporting a check under its exact name, no PR can merge until the name
is restored or the required list in the repository settings is updated.

## Latest full local verification

2026-12-28, commit `e66a47d`, with `--require-opensim`: 1,658 passed, **2 failed**, 0 skipped.
Both failures were in `tests/test_sandbox_run.py`, from the Windows path length limit (WinError
206): the temp folder was inside a worktree with a long name. With the normal temp folder all 42
tests in that file passed. This is a dated record, not a live count.

## Left for a person

| Item | Where |
|---|---|
| Real attachment mapping (G0.2) | mounts in `cases/` are placeholders until this exists |
| Second-computer run | `docs/reproduce.md` |
| Physical review | `docs/physical-review-checklist.md` (every item: not reviewed) |
| Bench check | `docs/bench-protocol.md` |

## Known limits worth remembering

- Every sizing result so far is `synthetic_fixture`: placeholder mounts and placeholder hardware.
- Near the leverage sign change (PIP about 68-70 degrees) a sweep's peak force depends on the pose
  step, because force is torque divided by leverage. A sampled peak there is a lower bound.
- CI has no OpenSim. Green CI does not mean verified on the real model; the local
  `--require-opensim` run does that.
- On Windows, a deep temp folder can fail `tests/test_sandbox_run.py` with WinError 206: point
  `TMP` and `TEMP` at a short folder.
