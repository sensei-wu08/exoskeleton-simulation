# Spec: strict-core-typing-20261226T123918-b5c7bd

`core/parsing.py`, `core/feasibility.py` and `core/backend.py` are now checked with Pyright strict and
the full Ruff rules. Nothing changes for the person using griplab: same numbers, same verdicts, same
error messages.

## Acceptance Criteria

- **AC-1**: `pyproject.toml` lists the three modules in `[tool.pyright] strict`, and Pyright reports 0 errors
  without any ignore comment.
- **AC-2**: none of the three modules has a `[tool.ruff.lint.per-file-ignores]` entry, and Ruff passes.
- **AC-3**: the parsers, `unknown_name_error`, `vec3_arg` and the feasibility checks keep their behaviour at the
  edges: `-0.0` becomes `0.0`, a limit is inclusive, non-finite values are rejected, `num` rejects booleans.
- **AC-4**: no physics change: the existing tests pass with `--require-opensim` (0 failed, 0 skipped) and
  `scripts/sandbox_run.py --reset` shows a 0.0 N·m reference difference.

## Files to Read

- `src/griplab/core/parsing.py` (`obj`, `num`, `convert`): shared field parsers
- `src/griplab/core/feasibility.py` (`check_length_range`, `check_stroke`): limit checks
- `src/griplab/core/backend.py` (`vec3_arg`, `KinematicsBackend`): backend contract
- `tests/test_quality_config.py` (`LEGACY`): modules not yet strict

## What Done Looks Like

- `pytest -q tests/core/test_parsing_strict.py tests/test_quality_config.py`, `ruff check` and `pyright` pass.
- `pytest --require-opensim`: 0 failed, 0 skipped.
- Shipped-case numbers: unchanged.

## Property Invariants (Hypothesis)

- None, because no behaviour changes; the edge cases are pinned by examples.

## Reuse & Boundary Plan

- Reuses: the existing parsers and `Check` records.
- Layer: core only; no new import between layers.
- Protected or high-risk paths touched: `pyproject.toml` (check definitions), only to tighten them.
- Labels: no new output.

## Target Size

Expected: about 250 lines, mostly tests. Not included: the other legacy modules. Feasibility checks still
accept a boolean as a number, as before; rejecting it would change behaviour.
