# griplab progress

## 2026-11-25 - S3 (Tasks 10-11) done; CP2 passed; M0 done
- Tasks done in S3:
  - 10: `results.py` (`CandidateResult`, `PoseResult`, `RunResult`; `partial`/`n_failed_poses` derived from failed poses) and `report.py` (`build_report`, `to_jsonable` with no NaN/inf and -0.0 written as 0, `input_sha256`, `write_bundle`). A bundle is built in `.tmp-<run_id>` and renamed into place. `COMPLETE.json` is written last and only for completed runs. An existing run folder or temp folder is never touched. An unknown CSV value must carry a status and a reason.
  - 11: `pipeline.py` (preflight of every name before any pose; per-pose errors kept; every pose failing = failed run) and `cli.py` (`griplab smoke | audit | run`; exit codes 0/1/2/3/4/5; `PARTIAL: n of m poses failed`). Also `docs/deployment-scope.md`.
- **M0 done:** `griplab run cases/first_case_load_only.json` on the local model gives holding torques 0.0739 / 0.0542 / 0.0230 N·m (MCP / PIP / DIP). These are bit-identical to the preserved reference (difference 0.0), labelled `computed`, model hash `match`.
- CP2 (fresh reviewer, most capable model, spec + plan + `cp-1..HEAD` only): passed. All four CP2 criteria were checked by running, not just reading. One Important finding is fixed: a reference mismatch was visible only inside `report.json`. Now it gets a CSV row, a summary line, and a first line `REFERENCE MISMATCH: ...`. Minors fixed: the declared `model.reference_sha256` must equal the original model hash in `reference/first-case/wrist-model-manifest.json` (otherwise exit 2), and a run with no load no longer says "computed".
- Tests: 696 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1`; tag `cp-2`.
- Next: S4 = Tasks 12-14 (geometry/leverage, force solver, limit checks; pure maths).
- Decisions for Michael (change if you disagree):
  - **A reference mismatch still exits 0.** The plan defines no exit code for it. It is now impossible to miss in the output. Should it exit non-zero (for example 1)?
  - Cancelling a run (Ctrl-C) is recorded as `execution: failed` with the log line `cancelled`. There is no separate state.
  - Candidates in a case are not evaluated yet (Tasks 15/17/19 add that). The report logs `<n> candidate(s) not evaluated`.
  - `griplab` console script now points at `cli.entry`, which sets UTF-8 output (so `N·m` prints correctly) and then calls `main`. `python -m griplab.cli` works the same way.
  - `input_sha256` turns -0.0 into 0.0 before hashing, so the hash can be recomputed from the report's `input_snapshot`.

## 2026-11-25 - S2 (Tasks 6-9) done; M0 reference reproduced
- S1 (Tasks 1-5) closed with checkpoint CP1: tag `cp-1` at `e36495c`.
- Tasks done in S2:
  - 6: `osim/environment.py` (version/hash helpers, environment identity) and `osim/model.py` (`LoadedModel`, classified `load_model`; no `opensim.log` written; unreadable file classified).
  - 7: `osim/audit.py` (machine-readable model audit: bodies, joints, coordinates, frames, constraints, forces, markers, computed suitability).
  - 8: `osim/backend.py` (`OpenSimBackend`: verified pose, range/missing/dependent/locked rules, exact pose restore, Jacobians, no raw OpenSim exceptions); shared test fixtures (`lm`, `backend`, `first_case`, `fresh_backend`) and `tests/fixtures/seeds.py`.
  - 9: `reference.py` (`ReferenceRecord`, `load_reference`, `reference_applies`, `compare_to_reference`). **The first-case reference holding torques are reproduced bit-identically (max diff 0.0 N·m) on the local model.**
- After S2: an independent clean-context review of all code confirmed the maths (reference torques reproduced from raw OpenSim, moment balance about the joint axes, analytic values by hand). Its findings are fixed:
  - hardware `speed` now needs `speed_unit` (`m/s` or `mm/s`) and is converted once; before, 10 mm/s would have been read as 10 m/s;
  - a candidate `source` of `reference` is rejected; stroke is checked against `max_length` even when `min_length` is null; `model.sha256`/`reference_sha256` must be 64 hex characters; huge tolerances give a clean error;
  - the audit reports `dynamics` as `unassessed` when a mass or inertia is unknown (never `supported`);
  - errors from `compute_demand` name the input path (`load.body`, `load.force_frame`, `scope.demand_coordinates`); `load.body: "ground"` is rejected (a load on ground does nothing).
- Gate tests: the one-off failure seen during Task 8 did not reproduce in 40+ runs; the best explanation is the expected TDD red run. A real weakness was fixed: the throwaway pytest runs inherited the outer run's `PYTEST_ADDOPTS`/`PYTEST_PLUGINS`, which would break every gate test.
- A second review of those fixes found only minors, now fixed: speed converts via `units.to_m_per_s` (9 mm/s is exactly 0.009 m/s); a misspelled demand coordinate is reported even with no load; one SHA-256 rule (strip, lower-case, 64 hex) in `core/hashing.py`; a load on `ground` is `INVALID_INPUT`; gate child runs drop every `PYTEST_*` variable.
- Tests: 539 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1`.
- Next: S3 = Tasks 10-11 (report bundle, CLI), then CP2 and tag `cp-2`.
- Decisions made in S2 (change if you disagree):
  - Hardware `speed` takes an optional `speed_unit` key (`m/s` or `mm/s`), required when speed is given. This extends the plan's case format.
  - The plan's path to the old smoke tests was stale; Task 6 ported them from `Simulation - prosthetics y1/wt-g1-model-loading/`.
  - OpenSim not importable inside `load_model` is reported as `OPENSIM_VERSION_MISMATCH` (exit code 4); there is no separate reason.
  - Unreadable model file is reported as `MODEL_NOT_FOUND` ("cannot read").
  - Real-model seeds `pip-dorsal`/`dip-dorsal`/`mcp-dorsal` are not in `tests/fixtures/seeds.py` yet; Tasks 15/19 add them with their case files.
  - Failures inside OpenSim calls (restore, readback, point/vector queries) become `ASSEMBLY_MISMATCH` with the original message.
  - Non-finite vector components now give `NON_FINITE` (wrong shape/type still `INVALID_INPUT`) in both backends.
  - A NaN torque on a pose the reference covers FAILs the reference check (`NON_FINITE`), not "not applicable".
- Notes for later tasks:
  - Real-model results can differ by up to ~3e-11 N·m depending on earlier calls on the same model state (OpenSim assembler internals); the same call sequence on a fresh model is bit-exact. The reference check uses a fresh backend. See `docs/reproducibility-notes.md`.
  - Building an `OpenSimBackend` changes the shared loaded model (assembly accuracy, state); don't mix two backends on one `LoadedModel`.
  - `ReferenceRecord.pose_deg` is a plain dict (per the plan's signature); a pose given in rad is never matched against the reference (no conversion).
