# griplab progress

## 2026-11-25 - S1 (Tasks 1-5) done; CP1 not yet run
- Tasks done:
  - 1: repo scaffold, `griplab` env, imported reference, opensim gate in `tests/conftest.py`.
  - 2: `core/states.py` (result states, Reason codes, `Check`, `GripLabError`); `core/units.py` (`to_rad`/`to_m`, reject NaN/inf).
  - 3: `core/case.py` (case dataclasses, `Vec3`, `strict_json_loads`, `parse_case`/`load_case` with dotted-field errors); `cases/first_case_load_only.json`; `tests/fixtures/analytic_case.json`.
  - 4: `core/backend.py` (`KinematicsBackend` protocol, shared name-error helper); `core/kinematics.py` (`verify_readback`, `jacobian_columns`, `holding_torques`, `step_check`); `core/analytic.py` (`PlanarFinger`).
  - 5: `core/demand.py` (`Demand`, `compute_demand`: holding torques, assistance target, derivative step check).
- Tests: 220 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: Task 5 `26d7d70` (test: pin fine-step result and step-check failure details)
- Next: CP1 whole-branch review, then `git tag cp-1`; then S2 (Task 6).
- Decisions made (change if you disagree):
  - Case files: unknown keys rejected at every level; `schema` must be `griplab-case/0.1`; `tolerances` keys are the `Tolerances` field names; hardware `speed` in m/s; force units must be `N`; missing case file gives `INVALID_INPUT`.
  - `step_check` reports the element with the worst diff/allowance ratio: `value` is that element's diff and `threshold` its allowance, so PASS exactly when value <= threshold. (The plan said "value = max abs diff"; that could show a PASS with value > threshold.)
  - `"ground"` is accepted as a frame by `point_in_ground`/`vector_to_ground`; it is not listed in `body_names()`.
  - Dependent and locked coordinate rules are documented on the protocol and get exercised by the OpenSim backend (Task 8).
- Notes for later tasks:
  - The case parser accepts zero tolerances, empty `poses`, empty demand/target coordinate lists, and `human_contribution_Nm` keys outside the demand coordinates; run-time stages must handle them.
  - `step_check`/`holding_torques` raise raw numpy errors on mismatched array shapes (internal callers only).
  - A non-finite torque raises `STEP_CHECK_FAILED` (its check carries reason `NON_FINITE`).
