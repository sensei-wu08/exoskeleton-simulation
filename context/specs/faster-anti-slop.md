# Spec: faster-anti-slop

Cut redundant `git` subprocess spawns in `scripts/ci_anti_slop.py` without changing any check,
rule, error message, or exit code.

## Motivation

`tests/test_ci_anti_slop.py` takes ~120 s on Windows (~43% of the entire local `--require-opensim`
suite after PR #23) because each `ci_anti_slop.main()` call spawns 10-12 `git.exe` processes
(~120 ms each):

- `Commit.read()` spawns `git cat-file --batch` even when no requested paths exist in the commit,
  and re-reads the same blobs across `check_spec`, `check_context`, `check_added_lines`, and
  `Assertions._module`.
- `main()` always constructs `Commit(args.repo, fork_point)` (running both `git rev-parse` on an
  already-resolved SHA and `git ls-tree`) even when no `tests/` file changed.

## Acceptance Criteria

- **AC-1**: `Commit.read()` caches blobs by object ID per `Commit` instance and skips spawning
  `git cat-file --batch` when all requested paths are absent or already cached.
- **AC-2**: `main()` prefetches `LINE_CAPS`, the candidate spec path, and changed `.py` files from
  `head` in a single `git cat-file --batch` call.
- **AC-3**: `main()` constructs the `base` `Commit` lazily only when at least one `tests/` file is
  in `added`, and passes `sha=fork_point` to skip a redundant `git rev-parse`.
- **AC-4**: All existing anti-slop rules, error messages, annotations, and exit codes (`0`, `1`, `2`)
  remain identical; every existing test in `tests/test_ci_anti_slop.py` passes unchanged alongside
  the new git-budget tests.

## Files to Change

- `scripts/ci_anti_slop.py` (protected check file — requires this spec and 2-pass review)
- `tests/test_ci_anti_slop.py`
- `context/specs/faster-anti-slop.md`

## What Done Looks Like

- `pytest -q -p no:cacheprovider tests/test_ci_anti_slop.py`: all 64 tests pass with measurable
  wall-clock reduction vs the ~120.8 s baseline.
- `python scripts/ci_anti_slop.py --base origin/main --head HEAD`: pass.
- `ruff==0.17.8`, `pyright==1.1.414` (strict on `scripts`), `lint-imports`, `gitleaks`: all clean.
- Full `--require-opensim` suite + `scripts/sandbox_run.py --reset`: 0 failed, 0 skipped, `0.0 N·m`.

## Property Invariants (Hypothesis)

None — no numerical or biomechanics code is touched.

## Reuse & Boundary Plan

- Standard library only (`scripts/ci_anti_slop.py`).
- No rule thresholds, protected-path lists, or assertion heuristics are relaxed.
- Protected path touched: `scripts/ci_anti_slop.py` (explicitly scoped by this spec).
