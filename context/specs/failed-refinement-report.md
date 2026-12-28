# Spec: failed-refinement-report

The sensitivity report's pose-sampling section never says "none" about events in a sweep that was
not fully solved, and says why it was not.

## Acceptance Criteria

- **AC-1**: When a coarse or fine run has a pose with no solved force, finding no direction change or
  zero-leverage pose in it reads "unknown". Events that were found are listed as "(incomplete run)".
- **AC-2**: The line names the run that was not fully solved and the first recorded cause.
- **AC-3**: The report for sweeps that solve in full is unchanged.

## Files to Read

- `src/griplab/sensitivity.py` (`_refinement_section`, `_where`, `_why_unsolved`)

## What Done Looks Like

- `pytest --require-opensim`: 0 failed, 0 skipped
- anti-slop, ruff, pyright and lint-imports: clean

## Property Invariants (Hypothesis)

None, because no calculation changes.

## Reuse & Boundary Plan

- Reuses: `_failed`, `_cell`, `CandidateSummary.n_solved` and `n_failed`
- Layer: orchestration (`sensitivity.py`), tests
- Protected or high-risk paths touched: none
- Labels: no new computed values

## Target Size

About 120 changed lines. Not included: `compare_runs`, whose event lists stay as they are.
