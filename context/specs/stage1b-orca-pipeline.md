# Spec: stage1b-orca-pipeline

Prepare this repository for coding agents: short context files, a safe way to run the calculator in
a throwaway folder, and automatic checks on every pull request. The physics is not meant to change:
no computed number, tolerance, label or exit code of `griplab` should differ after this PR.

## Acceptance Criteria

**Repo hygiene and context (A1, A2)**

- **AC-1**: `.sandbox/`, `.hypothesis/`, `.hypothesis_db/`, `.coverage` and `coverage.xml` are ignored
  by Git. `CLAUDE.md` and `reference/first-case/` are unchanged, and `AGENTS.md` only gains a pointer
  section at its end.
- **AC-2**: `context/GOAL.md` is at most 80 lines, `context/STATE.md` at most 100 and
  `context/ARCHITECTURE.md` at most 120. No tracked file added here holds a secret or machine path.

**Sandbox scripts (A3)**

- **AC-3**: machine paths come from `GRIPLAB_PYTHON` / `GRIPLAB_MODEL`, else from `paths.json` in the
  state folder. In CI `paths.json` is never read. A path that is set but wrong is an error, not a skip.
- **AC-4**: `worktree_setup.py` writes `.env.sandbox` with `PYTHONPATH` at this worktree's own `src/`
  and output folders inside `.sandbox/`. It never copies a `.env` file.
- **AC-5**: two worktrees never get the same port from the block 10100-10199. A `ports.json` with an
  unknown shape is refused and left as it was.
- **AC-6**: `sandbox_run.py` always writes `.sandbox/artifacts/metrics.json`, whether the run passed
  or failed; a failure also leaves a `traceback.txt` of at most 100 KB.
- **AC-7**: `sandbox_run.py` exits 0 passed, 1 failed, 75 deferred (another heavy run, or less than
  2048 MB free), 124 after 5 minutes, 125 when `.sandbox/` passes 500 MB. No child process survives.
- **AC-8**: with OpenSim, `reference_regression_max_nm` must be `<= 1e-10 N·m`. When no reference
  comparison ran, the value is `null`, never `0`.

**Pull-request policy (A3)**

- **AC-9**: a branch whose PR does not add or update `context/specs/<slug>.md` fails, except a `dev` to `main`
  release, a real revert, or a `fix/` or `chore/` PR of at most 50 changed lines in at most 2 files
  that touches no protected or physics path, nor a file that defines the checks
  (`scripts/ci_anti_slop.py`, `.github/scripts/**`, `pyproject.toml`, `tests/conftest.py`).
- **AC-10**: on `feat/<slug>`, every `AC-#` in the spec appears in a test this PR adds or changes. An added bare `# noqa`,
  bare `# type: ignore`, unexplained skip or xfail, or test without an assertion fails the check,
  and so does an existing test that loses its last assertion.

**Quality tools and CI (A4, A5)**

- **AC-11**: `ruff`, `pyright` and `lint-imports` pass. Existing findings are listed as named
  exceptions for the files that have them, so new files get the full rules.
- **AC-12**: an import of `opensim` or `griplab.osim` from `griplab.core` fails `lint-imports`.
- **AC-13**: Hypothesis profiles `local`, `ci` and `ci-heavy` exist, and `--require-opensim` works as
  before.
- **AC-14**: CI keeps the Ubuntu and Windows test matrix and its floor (at least 1150 passed, at most
  150 skipped), and adds `gitleaks`, `ci-quality` and `anti-slop`. Actions are pinned to full commit
  SHAs and the token is read-only. At least 85% of changed `src/` lines are covered, except in
  `osim/`, which CI cannot run. `sandbox-check.yml` runs on `sandbox/**` branches or by hand.

## Files to Read

- `AGENTS.md`: the hard rules every change must keep
- `src/griplab/cli.py` (module docstring): exit codes and head lines
- `src/griplab/reference.py` (`compare_to_reference`): what the reference check compares
- `tests/conftest.py`: how `--require-opensim` turns skips into failures
- `scripts/sandbox_env.py`: machine paths, state folder and the PC-wide lock
- `.github/workflows/ci.yml`: the existing test matrix and floor

## What Done Looks Like

- `pytest --require-opensim`: 0 failed, 0 skipped, and at least the 1408 tests of the 2026-12-25
  baseline (`main` at `a72fe1a`).
- `python scripts/sandbox_run.py --reset` on the real model: exit 0, `metrics.json` status passed.
- `ruff check`, `pyright`, `lint-imports`, `ci_anti_slop.py` and `gitleaks` are clean.
- All CI jobs are green on the PR. Michael reviews and merges it; agents do not.

## Property Invariants (Hypothesis)

In `tests/protected/test_physics_invariants.py`, on the analytic `PlanarFinger` (no OpenSim):

- Holding torque scales linearly with the size of the load.
- Zero load gives zero holding torque.
- Reversing the load reverses the sign of the holding torque.
- Importing `griplab.core` never imports `opensim`.

## Reuse & Boundary Plan

- Reuses the `griplab` command line and its result bundle; the scripts add no second solver path.
- Scripts use only the standard library and import nothing from outside this repository.
  `worktree_setup.py` and `sandbox_run.py` share `scripts/sandbox_env.py`.
- Existing exception: `core/compare.py` and `core/sweep.py` import run records from
  `griplab.results`. Changing that is a refactor of its own and is not part of this PR.
- `tests/protected/` and `.github/workflows/` are protected paths; this PR creates the first and
  updates the second because Michael's Stage 1B plan asks for it.
- Setting up machine-local state or Orca Desktop is not part of the Git change.

## Target Size

This PR is well over the 400-line split rule, and that is a deliberate one-time exception. The
scripts, their tests, the lint settings and the CI jobs only work as a set: CI needs the scripts, and
the policy check needs this spec. Stage 1B asks for them as one onboarding PR. It is easier to review
one task (A1 to A5) at a time. Later PRs follow the normal limits.
