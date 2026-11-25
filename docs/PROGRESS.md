# griplab progress

## 2026-11-25 - S1 (Tasks 1-5) in progress
- Tasks done:
  - 1: repo scaffold, `griplab` env, imported reference, opensim gate in `tests/conftest.py`.
  - 2: `core/states.py` (result states, Reason codes, `Check`, `GripLabError`); `core/units.py` (`to_rad`/`to_m`, reject NaN/inf).
  - 3: `core/case.py` (case dataclasses, `Vec3`, `strict_json_loads`, `parse_case`/`load_case` with dotted-field errors); `cases/first_case_load_only.json`; `tests/fixtures/analytic_case.json`.
- Tests: 171 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: Task 3 fix `9ea552d` (fix: strict_json_loads wraps all decode failures in GripLabError)
- Next: Task 4 (kinematics helpers, backend protocol, analytic PlanarFinger)
- Decisions made in Task 3 (change if you disagree):
  - Unknown keys are rejected at every level of a case file, not only the top level; `schema` must be `griplab-case/0.1`.
  - `tolerances` keys are the `Tolerances` field names; `{}` means defaults.
  - Hardware `speed` is in m/s (the format has no speed unit). Force units must be `N`.
  - A missing or unreadable case file gives `INVALID_INPUT`.
- Notes for later tasks (the case parser accepts these; run-time stages must handle them):
  - Zero tolerances (e.g. `residual_Nm: 0`) are accepted.
  - Empty `poses`, empty `demand_coordinates`/`target_coordinates`, and `human_contribution_Nm` keys outside the demand coordinates are accepted.
