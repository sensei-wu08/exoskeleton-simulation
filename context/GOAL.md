# Goal

## Outcome

griplab answers one question for the Grip Lab: **how hard must a small linear actuator push or
pull to assist a finger, and could the actuator we are considering do it?** You give it a hand
pose, an external load and the two points where the actuator attaches. It computes the force on
the OpenSim `Wrist_Model`, checks each limit it knows about and compares the tested candidates.

The answer is for sizing an actuator before buying or bench-testing one. It is a static
calculation. It is not a validated simulation, a motor selection, a safety result or approval to
power anything on a person.

## Current milestone

The calculator is built (plan Tasks 1-20, tags `cp-1` to `cp-5`). What is left needs a person:

1. **Real attachment mapping (G0.2).** Every mount in the shipped cases is a placeholder, so every
   sizing result is still `synthetic_fixture`. A 1 mm move of an attachment point changed the
   force by up to about 17 % in the sensitivity report, so mount positions matter most.
2. **Second computer.** Someone else reproduces the first case: `docs/reproduce.md`.
3. **Physical review.** Contact point, axes and assumptions: `docs/physical-review-checklist.md`.
4. **Bench check.** Follow `docs/bench-protocol.md`.

New actuator or pose-sweep features come after real mounts exist, unless Michael asks sooner.
Out of scope unless Michael asks: a UI, an HTTP server, dynamics, automatic candidate search.

## Measurable Targets

| Metric | Target | Measured By |
|---|---|---|
| `reference_regression_max_nm` | `<= 1e-10 N·m` | `scripts/sandbox_run.py` on the real model; `tests/osim/test_first_case_reproduction.py` |
| `opensim_local_suite` | `0 failed, 0 skipped` | `python -m pytest --require-opensim` with `GRIPLAB_MODEL` set |
| `ci_analytic_suite` | `>= 1150 passed, <= 150 skipped` | `.github/scripts/check_test_floor.py` |
| `diff_cover_src` | `>= 85%` of changed `src/` lines, `osim/` excluded | `diff-cover` in `.github/workflows/ci.yml` |

The existing first-case test allows `1e-9 N·m`; the sandbox target is the tighter of the two.

## Visual / Output References

- The first line of a run says how it went. `OK:` means at least one candidate is feasible, or the
  case has no candidates. Any other head names what is wrong.
- Exit-code precedence is `1 > 6 > 5 > 7 > 0`; the table is in `context/ARCHITECTURE.md`.
- An infeasible answer is a valid answer: exit 0, head `COMPLETED, NO FEASIBLE CANDIDATE:`.
- Reference pictures or outputs go in `context/references/` (`<= 500 KB` a file, `<= 5 MB` total).

## Looks Wrong If

- A force over its limit, or in a direction the actuator cannot supply, is clamped or `feasible`.
- An unknown limit reads `pass` instead of `unassessed`.
- An omitted pose coordinate is silently set to `0`, or an unknown value is shown as `0`.
- `NaN` or `Infinity` appears in the JSON or CSV output.
- A placeholder mount, synthetic hardware or analytic-backend result is labelled `computed`.
- `physical_validation` is anything but `unassessed`.
- A run with failed poses, a reference mismatch or missing post-processing exits `0`.
- `src/griplab/core/` imports `opensim` or `griplab.osim`.
- Anything under `reference/first-case/` changes.
- A skipped OpenSim test is described as verified on the real model.
