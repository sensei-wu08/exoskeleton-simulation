# Spec: interrupted-runs

Broken software or an interrupted run never looks like a finished one.

## Acceptance Criteria

- **AC-1**: When SciPy loads but breaks when it is called, a coupled run fails (exit code 1) and names
  the error. It does not report the pose as unsolved.
- **AC-2**: An error that a numerical failure raises (`RuntimeError`, `ValueError`, `ArithmeticError`,
  `LinAlgError`) still gives an `unassessed` pose with `solver_failed`. Every other error is AC-1.
- **AC-3**: Ctrl-C before a sensitivity report is complete stops it with an error and leaves the output
  file as it was, whether it reaches the report's own process or a refined sweep. The report is
  complete once its finished text replaces the output file. A sweep's process that is interrupted
  after it has returned its result does not count, because the result is whole.
- **AC-4**: `griplab run` interrupted during a pose still keeps and reports the finished poses.
- **AC-5**: After Ctrl-C, the report's processes end at once, even if they had only partly started.

## Out of Scope

- `lsq_linear` reaching its iteration limit still gives an `approximate` (so `infeasible`) result.

## Files to Read

- `src/griplab/core/multijoint.py` (`solve_coupled`)
- `src/griplab/sensitivity.py` (`_run`, `_refinement_pool`, `run_report`), `src/griplab/pipeline.py` (`run_pipeline`)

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

About 300 changed lines, mostly tests and this spec.
