# griplab progress

## 2026-11-25 - S2 (Tasks 6-9) done; M0 reference reproduced
- S1 (Tasks 1-5) closed with checkpoint CP1: tag `cp-1` at `e36495c`.
- Tasks done in S2:
  - 6: `osim/environment.py` (version/hash helpers, environment identity) and `osim/model.py` (`LoadedModel`, classified `load_model`; no `opensim.log` written; unreadable file classified).
  - 7: `osim/audit.py` (machine-readable model audit: bodies, joints, coordinates, frames, constraints, forces, markers, computed suitability).
  - 8: `osim/backend.py` (`OpenSimBackend`: verified pose, range/missing/dependent/locked rules, exact pose restore, Jacobians, no raw OpenSim exceptions); shared test fixtures (`lm`, `backend`, `first_case`, `fresh_backend`) and `tests/fixtures/seeds.py`.
  - 9: `reference.py` (`ReferenceRecord`, `load_reference`, `reference_applies`, `compare_to_reference`). **The first-case reference holding torques are reproduced bit-identically (max diff 0.0 N·m) on the local model.**
- Tests: 474 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1` (S2 close).
- Next: S3 = Tasks 10-11 (report bundle, CLI), then CP2 and tag `cp-2`.
- Decisions made in S2 (change if you disagree):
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
