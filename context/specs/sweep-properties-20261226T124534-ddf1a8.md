# Spec: sweep-properties-20261226T124534-ddf1a8

Adds Hypothesis property tests for multi-pose sweeps, stroke and speed checks, and candidate
ranking, so a change that lets an unknown result win or pass is caught on many random cases.
No product code changes.

## Acceptance Criteria

- **AC-1**: For any set of `CandidateSummary` records, `compare_candidates()` ranks only
  `feasible` candidates with a known peak force. They are ordered by `peak_force_N` ascending,
  then stroke ascending (unknown stroke last). Infeasible ones are ineligible with their reasons;
  unassessed and not-applicable ones are unassessed.
- **AC-2**: For 2 or more actuator lengths (m), `check_stroke()` gives a value `>= 0` and the same
  outcome and value in any order. Any unknown length makes it `unassessed` with no value.
- **AC-3**: An untimed coordinated sweep has speed `not_applicable`. A timed one with a rating is
  `pass` or `fail` against the largest `|dL|/dt` (m/s) along the path. A timed one with no rating
  is `unassessed` (`limit_unknown`).
- **AC-4**: With unlimited hardware, scaling the load (N) by `k > 0` scales every solved force and
  the summary's `max_push_N` and `max_pull_N` by `k`, keeps push or pull, and keeps the stroke (m).

## Files to Read

- `src/griplab/core/compare.py` (`compare_candidates`, `peak_force_N`): ranking rules
- `src/griplab/core/feasibility.py` (`check_stroke`, `check_speed`): motion checks
- `src/griplab/core/sweep.py` (`summarise_candidate`, `_speed`): aggregates and the path rate
- `src/griplab/core/solver1d.py` (`solve_single_joint`): the near-zero demand threshold

## What Done Looks Like

- `pytest -q tests/core/test_sweep_properties.py`: 0 failed, 0 skipped
- `ruff check tests/core/test_sweep_properties.py`: clean
- Shipped-case numbers: unchanged (no product code is touched)

## Property Invariants (Hypothesis)

- AC-1 to AC-4 above, under the `local` and `ci` profiles.

## Reuse & Boundary Plan

- Reuses: `PlanarFinger`, `parse_case`, `run_pipeline`, `tests/fixtures/analytic_case.json`
- Layer: tests only; no new import between layers
- Protected or high-risk paths touched: none
- Labels: no new output; every analytic result stays `synthetic_fixture`

## Target Size

Expected: about 240 net lines, tests and this spec. Not included: coupled sweeps, grid-mode
sweeps and OpenSim.
