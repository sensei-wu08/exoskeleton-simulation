# Spec: interrupted-runs

Broken software or an interrupted run never looks like a finished one.

## Acceptance Criteria

- **AC-1**: When SciPy loads but breaks when it is called, a coupled run fails (exit code 1) and names
  the error. It does not report the pose as unsolved.
- **AC-2**: A numerical solver failure still gives an `unassessed` pose with `solver_failed`.
- **AC-3**: Ctrl-C during a sensitivity report stops it with an error and writes no report, in the
  report's own process and in the refined sweeps' processes.
- **AC-4**: `griplab run` still keeps and reports the finished poses of an interrupted run.

## Files to Read

- `src/griplab/core/multijoint.py` (`solve_coupled`)
- `src/griplab/sensitivity.py` (`_run`, `run_report`), `src/griplab/pipeline.py` (`run_pipeline`)

## What Done Looks Like

- `pytest --require-opensim -n 8 --dist loadgroup`: 0 failed, 0 skipped
- anti-slop, ruff, pyright and lint-imports: clean
- Shipped-case CSV files and the sensitivity report: unchanged

## Property Invariants (Hypothesis)

None, because no calculation changes.

## Reuse & Boundary Plan

- Reuses: `run_pipeline`'s `cancelled` log entry and its handling of unexpected errors
- Layer: core error handling (`core/multijoint.py`), orchestration (`sensitivity.py`), tests
- Protected or high-risk paths touched: `core/multijoint.py` (which errors it catches, no maths)
- Labels: no new computed values

## Target Size

About 150 changed lines, mostly tests and this spec.
