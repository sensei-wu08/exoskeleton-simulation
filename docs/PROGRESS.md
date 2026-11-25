# griplab progress

## 2026-11-25 - S1 (Tasks 1-5) in progress
- Tasks done: 1 (repo scaffold, `griplab` env, imported reference, opensim gate in `tests/conftest.py`); 2 (`core/states.py` result states, Reason codes, `Check`, `GripLabError`; `core/units.py` `to_rad`/`to_m`)
- Follow-up fixes (all parked Minor review notes from Tasks 1-2): `GripLabError` is picklable; `to_rad`/`to_m` raise `NON_FINITE` for NaN/inf; frozen-dataclass test checks `FrozenInstanceError`; the opensim gate also covers unmarked tests that use `model_path` (FAILED, not ERROR, under `--require-opensim`); the two gate tests that need opensim skip when it is missing.
- Tests: 28 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: `0fb16eb` (test: simplify gate error assertion; rewrap conftest docstring)
- Next: Task 3 (case model, strict JSON, validation)
- Open items: none. Note for Task 3: `to_rad`/`to_m` take no field name, so the case loader should attach the field when it re-raises `NON_FINITE`.
