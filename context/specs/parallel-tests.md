# Spec: parallel-tests

The full local suite can run on several processes, and repeats less work, with every existing test
and assertion kept. No force result changes.

## Acceptance Criteria

- **AC-1**: `pytest --require-opensim -n 8 --dist loadgroup` passes with the same tests as a serial
  run. Tests that share an expensive fixture, or start many child processes, carry an `xdist_group`.
- **AC-2**: The sensitivity report's text is the same as before, apart from the date and git lines,
  on both backends. The real model's refined sweeps always run in their own processes, so the tests
  check the path the script uses.
- **AC-3**: A report run is answered from memory only while its whole sequence of backend calls
  repeats an earlier run's. The derivative-step rows are always fresh runs, so they stay a check.
- **AC-4**: SciPy is loaded by the first coupled solve. If it is missing or damaged, the run fails
  (exit code 1); it never finishes with its poses reported as unsolved.
- **AC-5**: The anti-slop tests still run against real git repositories, with the same commit IDs.

## Files to Read

- `src/griplab/sensitivity.py` (`_ReplayBackend`, `run_report`)
- `src/griplab/core/multijoint.py` (`_scipy_solvers`, `solve_coupled`)
- `tests/test_ci_anti_slop.py` (`Repo`), `tests/test_opensim_gate.py` (`child_runs`)

## What Done Looks Like

- `pytest --require-opensim`, serial and parallel: 0 failed, 0 skipped, no test removed
- anti-slop, ruff, pyright and lint-imports: clean
- Shipped-case CSV files: byte-identical

## Property Invariants (Hypothesis)

None, because no calculation changes.

## Reuse & Boundary Plan

- Reuses: `run_pipeline`, `refine_pose_range`, the existing child-run helpers
- Layer: orchestration (`sensitivity.py`), the SciPy import in `core/multijoint.py`, tests
- Protected or high-risk paths touched: `core/multijoint.py` (import only), `pyproject.toml`
- Labels: no new computed values

## Target Size

About 600 changed lines, mostly tests. Not included: running CI in parallel, and reaching 10x (the
measured gain is about 5x to 6x on a 4-core laptop).
