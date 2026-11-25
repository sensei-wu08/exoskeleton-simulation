# griplab progress

## 2026-11-25 - S1 (Tasks 1-5) in progress
- Tasks done: 1 (repo scaffold, `griplab` env, imported reference, opensim gate in `tests/conftest.py`); 2 (`core/states.py` result states, Reason codes, `Check`, `GripLabError`; `core/units.py` `to_rad`/`to_m`)
- Tests: 13 passed, 0 skipped, 0 failed (`--require-opensim`, model set). No OpenSim-marked tests exist yet.
- Last commit: Task 2 `91b3f69` (feat: result states, reason codes and unit conversion)
- Next: Task 3 (case model, strict JSON, validation)
- Open items:
  - Task 3 must reject non-finite numbers at parse (NON_FINITE); `to_rad`/`to_m` do not check finiteness.
  - Minor, parked: Task 2 frozen-dataclass test uses `pytest.raises(Exception)`; `GripLabError` is not picklable (only matters if errors cross processes later).
  - Minor, parked from Task 1: gate tests assume opensim importable; `model_path` fixture errors (not fails) for unmarked tests under `--require-opensim`.
