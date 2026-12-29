# Spec: interrupted-runs

Broken software or an interrupted calculation never looks like a finished one.

## Acceptance Criteria

- **AC-1**: When SciPy loads but breaks when it is called, a coupled run fails (exit code 1) and names
  the error. It does not report the pose as unsolved.
- **AC-2**: An error that a numerical failure raises (`RuntimeError`, `ValueError`, `ArithmeticError`,
  `LinAlgError`, and their subclasses) still gives an `unassessed` pose with `solver_failed`. Every
  other error is AC-1.
- **AC-3**: Ctrl-C while one of a sensitivity report's runs is being calculated, in the report's own
  process or in a refined sweep's, stops the report with an error, and no report is written.
- **AC-4**: `griplab run` interrupted during a pose still keeps and reports the finished poses.

## Out of Scope

Known limits, all unchanged from `main`. The report is a developer tool that can be run again.

- Ctrl-C while the finished report is being saved can leave the output file empty or cut short.
- Ctrl-C while the refined sweeps' processes are starting can hang the report.
- If only one refined sweep is interrupted, the report stops only after its other work has finished.
- An interrupt that reaches a refined sweep's process after it has returned its result can go unnoticed
  once every result is in. While another sweep is still working, it can stop the report instead.
- `lsq_linear` reaching its iteration limit still gives an `approximate` (so `infeasible`) result.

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

About 200 changed lines, mostly tests and this spec.
