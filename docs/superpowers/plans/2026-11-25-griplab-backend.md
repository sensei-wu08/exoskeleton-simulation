# Grip Lab Backend Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a standalone Python/OpenSim backend, `griplab`, that covers every Grip Lab task group G0–G11. It turns a JSON case (pose, load, actuator candidates) into a provenance-complete result bundle: holding torques, actuator force, residuals, feasibility, sweeps and candidate comparison, plus a coupled solver.

**Architecture:** There are two layers. `griplab.core` is pure NumPy/SciPy maths behind a `KinematicsBackend` protocol, tested against an analytic planar finger (`PlanarFinger`) whose answers are known by hand. `griplab.osim` implements the same protocol on the real OpenSim `Wrist_Model` and adds the force-component cross-check. `griplab.pipeline` + `griplab.report` + `griplab.cli` provide one entry point, `griplab run case.json --out results/`.

**Tech Stack:** Python 3.12, OpenSim 4.6 (conda, `opensim-org`), NumPy 2.4, SciPy, pytest. Windows 11 x64.

**Spec:** `docs/superpowers/specs/2026-11-25-griplab-design.md`

## Global Constraints

- Repo root: `C:\Users\michael\Michael Doc\All Coding\Claude code\Prosthetics_research\griplab`. All paths below are relative to it. It is local git only; never push.
- Old repo (read-only source): `C:\Users\michael\Michael Doc\All Coding\Claude code\Prosthetics_research\Simulation - prosthetics y1\Exoskeleton-OpenSim-Project` (written `$OLD` below). Never modify it.
- Python interpreter: `C:/Users/michael/miniforge3/envs/griplab/python.exe` (written `$PY` below). Test command: `$PY -m pytest`.
- Model file stays outside the repo. Path resolution order: `--model` flag, then case `model.path`, then env `GRIPLAB_MODEL`. Local model: `C:\Users\michael\Michael Doc\All Coding\Claude code\Prosthetics_research\Simulation - prosthetics y1\wrist.osim`, SHA-256 `b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa`. Original reference model SHA-256: `66488a7819cecac562bda9c59b935c1e4c7b78c7bdb21d2ef44e23f6198c1996`.
- Units: input deg / N / N·m / m (hardware lengths may be mm). Internal rad / m / N / N·m. Convert once at parse. Keep the source values in the snapshot.
- Signs: positive force = push. `e` = unit(B − A). `F_A = -f e`, `F_B = +f e`. `R = (J_B − J_A)·e`. `tau_act = R f`. `tau_hold = -J^T F`. `residual = tau_assist − tau_act`. Torque sign = the named coordinate's positive direction.
- Default tolerances: steps `(1e-5, 5e-6)` rad; step check `abs(Δτ) <= 1e-6 + 1e-4*abs(τ)`; residual `1e-6` N·m; min separation `1e-6` m; near-zero R `1e-6` m/rad.
- Unknown = `None`/`null` with a `Reason`. Never `0`, never NaN in output. A real zero stays `0.0`.
- `source` is one of `computed`, `reference`, `synthetic_fixture`. The analytic backend always yields `synthetic_fixture`. The preserved reference is never relabelled.
- `physical_validation` is always `"unassessed"` in reports. Feasibility covers modelled checks only.
- Synthetic hardware `synthetic-actuator-v0`: push 20 N, pull 20 N, min length 20 mm, max length 70 mm, stroke 50 mm, speed null, source `synthetic_test_only`.
- Load frame is chosen per case (Michael's decision). `load.force_frame` is `"ground"` (fixed in the world) or a body name (fixed to that body, rotates with it). The first case uses `ground`.
- Placeholder real-model seeds (dorsal = local −x on this model; probed 25 Nov), all `synthetic_fixture`:
  - `pip-dorsal`: A `Iphalanx1` `[-0.0095,-0.030,0.008]`, B `Iphalanx2` `[-0.010,-0.012,0.0]`. At the first-case pose L = 35.7 mm and R_PIP = +0.003635 m/rad. R_PIP flips sign between PIP 60° and 90°.
  - `dip-dorsal`: A `Iphalanx2` `[-0.008,-0.018,0.004]`, B `Iphalanx3` `[-0.006,-0.008,0.0]`. R_DIP = +0.005441.
  - `mcp-dorsal`: A `metacarpal2` `[-0.014,-0.050,0.045]`, B `Iphalanx1` `[-0.010,-0.015,0.008]`. R_MCP = +0.005933.
  - Each seed has R = 0 at the other two finger joints.
- Exit codes: `0` ok, `1` execution failed, `2` invalid input or output exists, `3` model hash mismatch, `4` OpenSim version mismatch, `5` completed but partial (≥1 pose failed).
- File imports from the old repo and any `>` redirection must run in Git Bash. PowerShell 5.1 `>` writes UTF-16 and corrupts bytes.
- Every task's tests must pass before its commit. Commit messages use the `feat:` / `test:` / `docs:` / `chore:` prefixes.

## What comes from the old repo (Task 1 imports it; nothing else is taken)

| Item | Source (`git -C $OLD show <ref>:<path>`) | Destination |
|---|---|---|
| Reference results JSON (byte-for-byte) | `origin/feat/wrist-first-case:results/reference/wrist-first-case/first_case_results.json` | `reference/first-case/first_case_results.json` |
| Reference torques CSV | `…/first_case_torques.csv` (same branch) | `reference/first-case/first_case_torques.csv` |
| Reference verification note | `…/verification.md` (same branch) | `reference/first-case/verification.md` |
| Model manifest | `origin/feat/wrist-first-case:models/wrist-model-manifest.json` | `reference/first-case/wrist-model-manifest.json` |
| Original GUI script (archive, not executed) | `origin/feat/wrist-first-case:scripts/wrist_first_case_gui_v2.py` | `reference/first-case/wrist_first_case_gui_v2.py` |
| Pinned env lockfile (G1.2) | `origin/feat/g1-model-loading:setup/exo-opensim-win-64.lock.txt` | `env/exo-opensim-win-64.lock.txt` |
| Smoke-test helpers (G1.2), ported not copied | `origin/feat/g1-model-loading:scripts/g1_model_smoke_test.py` + `tests/test_g1_model_smoke_test.py` | `src/griplab/osim/environment.py`, `tests/osim/test_environment.py` |
| Math ported | `jacobian_columns`, `holding_torques` from the GUI script | `src/griplab/core/kinematics.py` |
| Conventions (spec only) | `docs/g0-data-contract.md`, decisions D-008–D-010 on `origin/main` | encoded in the design doc; not copied |

Not taken: the Hermes/lab-log process, decision IDs, the UI prototypes, the team-only docs, and teammate branches.

## What Michael must do

1. **Before Task 1:** approve this plan and allow Claude to create the conda env `griplab` (downloads about 300 MB; `exo-opensim` is untouched).
2. **Any time:** set `GRIPLAB_MODEL` to the local `wrist.osim` path. Claude sets it per command, so this is only needed for running things yourself.
3. **When available:** supply the real actuator attachment bodies and points (G0.2). Until then every candidate is `synthetic_fixture`.
4. **After Task 20:** run `docs/reproduce.md` on a second computer (G11.6). Do the physical review in `docs/physical-review-checklist.md` (G11.7). Run the bench protocol `docs/bench-protocol.md` (G11.8) when hardware exists.
5. **Optional:** get the lead's original `wrist.osim` (hash `66488a…`) so the report can show both models agree.

## Review Focus

1. A pose value outside the coordinate range (e.g. `PIP_flex` 120°) must raise `INVALID_INPUT` naming the coordinate and range, never a silently clamped pose. Tests in Task 4 (analytic) and Task 8 (OpenSim).
2. A pose that omits an independent coordinate must fail that pose with `MISSING_FIELD` naming it, never default to 0. Tests in Task 8 and Task 11.
3. A mistyped or wrong-case body name (`iphalanx1`) must give `BODY_NOT_FOUND` listing close matches. Test in Task 12.
4. Re-running into an existing run directory must raise `OUTPUT_EXISTS` and leave the earlier bundle byte-identical. Test in Task 10.
5. Force direction flipping between sampled poses (R crosses zero) must be reported as a `FORCE_DIRECTION_CHANGE` warning with the pose IDs, and the summary must make no continuous-motion claim. Tests in Task 17: the analytic fixture, plus the real model, where `pip-dorsal` flips between PIP 60° and 90°.

## Review checkpoints

Besides the per-task review, a **fresh reviewer on the most capable model** checks the whole branch at five points. The reviewer gets the spec, this plan and `git diff <previous checkpoint tag>..HEAD`, not the implementer's reports. Work does not continue past a checkpoint until every finding is fixed or Michael has waived it. After each pass, tag the commit `cp-<n>`.

| # | After | What the reviewer must confirm |
|---|---|---|
| CP1 | Task 5 | Units/frames are converted exactly once. Signs match the Global Constraints. Null ≠ 0 holds throughout the core. The analytic finger's hand values are independently correct (the reviewer recomputes at least one). |
| CP2 | Task 11 (M0) | The real-model reference reproduction actually ran under OpenSim (no skips). The source model is unchanged. Reports never label reference/synthetic data `computed`. A failed bundle has no `COMPLETE.json`. |
| CP3 | Task 16 (M1) | `R` sign, `dL/dq` and the OpenSim component all agree for +1/−1/0 N. No force is clamped. Unknown hardware limits are never `pass`. `P2P_PUSH_SIGN` is backed by a test. |
| CP4 | Task 18 (M2) | Summaries reconcile with per-pose records. Failed poses are kept. No speed without time. Unassessed candidates are never ranked as winners. |
| CP5 | Task 20 (end) | The full suite passes with `--require-opensim` and 0 skipped. Traceability covers every sheet item. Every number in the sensitivity report comes from a real run. Docs make no validation claims. |

Each checkpoint is a step: dispatch the reviewer, fix the findings, rerun `$PY -m pytest -v --require-opensim`, then `git tag cp-<n>`.

---

## File structure

```
griplab/
  pyproject.toml            # package, pytest config, entry point griplab=griplab.cli:main
  AGENTS.md                 # agent rules (already written; do not overwrite)
  CLAUDE.md                 # imports AGENTS.md (already written; do not overwrite)
  README.md                 # quick start, commands, scope
  env/                      # exo-opensim-win-64.lock.txt (imported), griplab-win-64.lock.txt (new)
  reference/first-case/     # imported, immutable
  cases/                    # first_case_load_only.json, first_case_pip_synthetic.json, first_case_pip_sweep.json,
                            # first_case_pip_sweep_bodyload.json, first_case_coupled_synthetic.json
  src/griplab/
    core/states.py          # enums, Reason, Check, GripLabError
    core/units.py           # unit conversion
    core/case.py            # case dataclasses, strict JSON, validation
    core/backend.py         # KinematicsBackend protocol
    core/kinematics.py      # jacobian_columns, holding_torques, step_check
    core/analytic.py        # PlanarFinger analytic backend
    core/demand.py          # G3
    core/actuator.py        # G4
    core/solver1d.py        # G5
    core/feasibility.py     # G7
    core/sweep.py           # G8 pose expansion, aggregation, series
    core/compare.py         # G8 ranking
    core/multijoint.py      # G9
    osim/environment.py     # G1.1–1.2 identity, hashing, version
    osim/model.py           # G1.3, 1.5, 1.6 loading
    osim/audit.py           # G1.4
    osim/backend.py         # G2 OpenSimBackend
    osim/component.py       # G6
    results.py              # CandidateResult, PoseResult, RunResult (Task 10)
    reference.py            # reference record and comparison
    pipeline.py             # G10 orchestration
    report.py               # G0.7 / G10 bundle
    sensitivity.py          # G8.5 / G11.5
    cli.py                  # smoke | audit | run
  scripts/sensitivity_report.py
  tests/  conftest.py  core/  osim/  test_pipeline.py  test_report.py  test_cli.py  fixtures/ (analytic_case.json, seeds.py)
  docs/  PROGRESS.md  deployment-scope.md  reproduce.md  physical-review-checklist.md  bench-protocol.md  traceability.md  opensim-actuator-notes.md  reports/
```

---

## Stage M0 — Foundations: reproduce the reference (Tasks 1–11)

- **Goal:** load the real model from standalone Python, verify a pose, and reproduce the first-case holding torques (MCP 0.07387905298639197, PIP 0.05419663648975614, DIP 0.023025192585901518 N·m). Everything runs through one CLI that writes an evidence bundle.
- **Sheet groups:** G0, G1, G2, G3 and G10, plus the G11 tests for each.
- **Done when:**
  - `griplab run cases/first_case_load_only.json` exits 0;
  - the report's `reference_comparison` check is `pass`;
  - the full suite passes with `--require-opensim` and 0 skipped.
- **Checkpoints:** CP1 after Task 5 (core maths); CP2 after Task 11.

### Task 1: Repository, environment and imported evidence (G1.1, G1.2 groundwork)

**Files:**
- Already exist (do not overwrite): `CLAUDE.md`, `AGENTS.md`
- Create: `docs/PROGRESS.md` (session log; format in `2026-11-25-execution-schedule.md`), `pyproject.toml`, `README.md`, `.gitignore`, `src/griplab/__init__.py` (`__version__ = "0.1.0"`), `src/griplab/core/__init__.py`, `src/griplab/osim/__init__.py`, `tests/conftest.py`, every imported file from the table above
- Test: `tests/test_reference_archive.py`

**Interfaces:**
- Produces:
  - pytest marker `opensim`;
  - CLI option `--require-opensim`;
  - a `pytest_collection_modifyitems` hook in `tests/conftest.py`. It skips every `opensim`-marked test when `import opensim` fails or `GRIPLAB_MODEL` is unset. Under `--require-opensim` it fails those tests instead.
  - fixture `model_path() -> pathlib.Path`, which reads `GRIPLAB_MODEL` and follows the same skip/fail rule;
  - constant `griplab.REPO_ROOT: Path`;
  - a `.gitignore` covering `results/`, `*.osim`, `*.vtp`, `__pycache__/`, `.pytest_cache/` and `*.egg-info/`.

- [ ] **Step 1: Create the env** (Git Bash only, after Michael's go-ahead).
  1. Import the lockfile first, then run `C:/Users/michael/miniforge3/Scripts/conda.exe create -y -n griplab --file env/exo-opensim-win-64.lock.txt`.
  2. Add the extras without re-solving the pinned packages: `conda install -y -n griplab --freeze-installed -c opensim-org -c conda-forge pytest scipy`.
  3. Verify before going further: `$PY -c "import numpy, opensim, scipy, pytest; assert numpy.__version__ == '2.4.6', numpy.__version__; m = opensim.Model(); m.initSystem(); print(opensim.__version__)"` must print `4.6`.
     - If numpy changed or opensim fails: delete the env, recreate it, and install `pytest scipy` with `$PY -m pip install` instead. Re-run the check.
  4. Then `$PY -m pip install --no-deps -e .` and `conda list -n griplab --explicit > env/griplab-win-64.lock.txt`.
- [ ] **Step 2: `git init`.** Import the files from the table byte-for-byte in **Git Bash**, using `git -C $OLD show <ref>:<path> > <dest>`, with binary-safe redirection and no newline conversion. Add `.gitattributes` with `reference/** -text` so git never alters line endings.
- [ ] **Step 3: Check the agent rules.** `CLAUDE.md` (which imports `@AGENTS.md`) and `AGENTS.md` were written and reviewed before execution. Do not recreate them. Only `git add` them, and fix any path in them that Task 1 changed.
- [ ] **Step 4: Write the failing test**

```python
def test_reference_files_match_manifest_hashes():
    manifest = json.loads((REF / "wrist-model-manifest.json").read_text())
    expected = {a["filename"]: a["sha256"] for a in manifest["artifacts"]}
    for name in ["first_case_results.json", "first_case_torques.csv", "wrist_first_case_gui_v2.py"]:
        assert sha256((REF / name).read_bytes()).hexdigest() == expected[name]

def test_opensim_marker_registered(pytestconfig):
    assert any(m.startswith("opensim") for m in pytestconfig.getini("markers"))
```

- [ ] **Step 5: Run** `$PY -m pytest tests/test_reference_archive.py -v`. Expected: PASS. If a hash fails, the import altered bytes: fix the import, not the test.
- [ ] **Step 6: Commit** `chore: scaffold griplab repo, env lockfiles and preserved first-case reference`

---

### Task 2: States, reasons and units (G0.4, G0.6)

**Files:**
- Create: `src/griplab/core/states.py`, `src/griplab/core/units.py`
- Test: `tests/core/test_states_units.py`

**Interfaces:**
- Produces:
  - `StrEnum`s `Execution{NOT_RUN,RUNNING,COMPLETED,FAILED}`, `Outcome{PASS,FAIL,UNASSESSED,NOT_APPLICABLE}`, `Feasibility{UNASSESSED,FEASIBLE,INFEASIBLE,NOT_APPLICABLE}`, `Source{COMPUTED,REFERENCE,SYNTHETIC_FIXTURE}`. Values are the lower-case snake strings from the spec.
  - `Reason(StrEnum)` with exactly: `INVALID_INPUT, MISSING_FIELD, NON_FINITE, UNIT_UNKNOWN, FRAME_UNSUPPORTED, MODEL_NOT_FOUND, MODEL_PARSE_ERROR, MODEL_HASH_MISMATCH, OPENSIM_VERSION_MISMATCH, BODY_NOT_FOUND, COORDINATE_NOT_FOUND, DEPENDENT_COORDINATE, ASSEMBLY_MISMATCH, STEP_CHECK_FAILED, LOAD_UNKNOWN, ASSISTANCE_UNRESOLVED, SAME_BODY, COINCIDENT_ENDPOINTS, NO_TRANSMISSION, ZERO_LEVERAGE, NON_TARGET_TORQUE, FORCE_DIRECTION_CHANGE, DIRECTION_NOT_ALLOWED, FORCE_LIMIT_EXCEEDED, LENGTH_OUT_OF_RANGE, STROKE_EXCEEDED, RESIDUAL_EXCEEDS_TOLERANCE, LIMIT_UNKNOWN, SINGLE_POSE, NOT_TIMED, NOT_MODELLED, RANK_DEFICIENT, UNDER_ACTUATED, OVER_ACTUATED, NON_UNIQUE, APPROXIMATE_ONLY, UNSUPPORTED_SCOPE, OUTPUT_EXISTS, REFERENCE_MISMATCH, CANCELLED`. Values are lower-case names.
  - `@dataclass(frozen=True) Check(name: str, outcome: Outcome, value: float | None = None, threshold: float | None = None, unit: str | None = None, reason: Reason | None = None, message: str | None = None)`
  - `class GripLabError(Exception)` with `__init__(self, reason: Reason, message: str, field: str | None = None)`, holding attributes `.reason`, `.field`
  - `units.to_rad(value: float, unit: str) -> float` (`"deg"|"rad"`) and `units.to_m(value: float, unit: str) -> float` (`"mm"|"m"`). Any other unit raises `GripLabError(UNIT_UNKNOWN)`.

- [ ] **Step 1: Write the failing tests**

```python
def test_deg_to_rad_and_mm_to_m():
    assert to_rad(45.0, "deg") == pytest.approx(math.pi / 4, abs=1e-15)
    assert to_rad(0.5, "rad") == 0.5
    assert to_m(20.0, "mm") == pytest.approx(0.020)
    assert to_m(0.02, "m") == 0.02

def test_unknown_unit_raises_reason():
    with pytest.raises(GripLabError) as e: to_rad(1.0, "grad")
    assert e.value.reason is Reason.UNIT_UNKNOWN

def test_enum_values_are_contract_strings():
    assert Execution.NOT_RUN == "not_run" and Outcome.NOT_APPLICABLE == "not_applicable"
    assert Source.SYNTHETIC_FIXTURE == "synthetic_fixture" and Reason.ZERO_LEVERAGE == "zero_leverage"
```

- [ ] **Step 2: Run.** Expected: FAIL (ImportError).
- [ ] **Step 3: Implement** `states.py` and `units.py` as specified.
- [ ] **Step 4: Run** `$PY -m pytest tests/core/test_states_units.py -v`. Expected: PASS.
- [ ] **Step 5: Commit** `feat: result states, reason codes and unit conversion`

---

### Task 3: Case model, strict JSON and validation (G0.1, G0.3, G0.6, G10.7 input side)

**Files:**
- Create: `src/griplab/core/case.py`, `cases/first_case_load_only.json`, `tests/fixtures/analytic_case.json`
- Test: `tests/core/test_case.py`

**Interfaces:**
- Consumes: Task 2.
- Produces (all frozen dataclasses, vectors as `tuple[float, float, float]`):
  - `Tolerances(steps_rad=(1e-5, 5e-6), step_abs_Nm=1e-6, step_rel=1e-4, residual_Nm=1e-6, min_separation_m=1e-6, near_zero_R_m_per_rad=1e-6)`
  - `NamedPose(id: str, values_rad: dict[str, float], source_values: dict[str, float], source_unit: str, time_s: float | None)`
  - `PointLoad(body: str, point_local_m: Vec3, force_N: Vec3, force_frame: str, source: str)`
  - `Scope(demand_coordinates: tuple[str, ...], target_coordinates: tuple[str, ...], human_contribution_Nm: dict[str, float | None], assist_fraction: float, supports: str, exclusions: tuple[str, ...], solver: str)`. `solver` is `"single"` or `"coupled"`; default `"single"`.
  - `Attachment(body: str, point_local_m: Vec3)` and `Candidate(id: str, a: Attachment, b: Attachment, allowed_direction: str, source: Source)`. `allowed_direction` is `"push"`, `"pull"` or `"both"`.
  - `Hardware(id: str, max_push_N: float | None, max_pull_N: float | None, min_length_m: float | None, max_length_m: float | None, stroke_m: float | None, speed_m_per_s: float | None, source: str)`
  - `ModelRef(path: str | None, sha256: str | None, allow_hash_mismatch: bool, reference_sha256: str | None)`
  - `Case(schema: str, case_id: str, model: ModelRef, poses: tuple[NamedPose, ...], pose_range: dict | None, load: PointLoad | None, scope: Scope, candidates: tuple[Candidate, ...], hardware: Hardware | None, tolerances: Tolerances, raw: dict)`
  - `strict_json_loads(text: str) -> Any`: rejects NaN/Infinity/-Infinity and duplicate keys with `GripLabError(INVALID_INPUT)`.
  - `parse_case(data: dict, base_dir: Path | None = None) -> Case` and `load_case(path: Path) -> Case`. Every failure raises `GripLabError` with `.field` set to the dotted path, e.g. `"hardware.min_length"`.
  - `load_case` passes the case file's directory as `base_dir`. A relative `model.path` resolves against that directory, never against the working directory. `case.raw` keeps the string as written.
- `pose_range` is kept raw here; Task 17 expands it.

Case file format (write `cases/first_case_load_only.json` exactly like this):

```json
{
  "schema": "griplab-case/0.1",
  "case_id": "wrist-pip-static-001",
  "model": {"path": null, "sha256": "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa",
            "allow_hash_mismatch": false,
            "reference_sha256": "66488a7819cecac562bda9c59b935c1e4c7b78c7bdb21d2ef44e23f6198c1996"},
  "poses": [{"id": "ref", "unit": "deg", "time_s": null, "values": {
      "elbow_flexion": 0, "pro_sup": 0, "MCP2_lateral": 0, "MCP2_flex": 30, "PIP_flex": 45, "DIP_flex": 20,
      "thumb_abd": 0, "thumb_flex": 0, "deviation": 0, "flexion": 0}}],
  "load": {"body": "Iphalanx3", "point_local": [0.001614, -0.023009, 0.004969], "point_unit": "m",
           "force": [0.0, -1.0, 0.0], "force_unit": "N", "force_frame": "ground", "source": "first-case provisional contact"},
  "scope": {"demand_coordinates": ["MCP2_flex", "PIP_flex", "DIP_flex"], "target_coordinates": ["PIP_flex"],
            "human_contribution_Nm": {"PIP_flex": 0.0}, "assist_fraction": 1.0,
            "supports": "ideal fixed supports on all non-target coordinates", "solver": "single",
            "exclusions": ["hand weight", "inertia", "muscle force", "passive force", "cup contact solver"]},
  "candidates": [],
  "hardware": null,
  "tolerances": {}
}
```

Candidate JSON: `{"id","a":{"body","point_local","unit"},"b":{…},"allowed_direction","source"}`. Hardware JSON: `{"id","max_push","max_pull","force_unit","min_length","max_length","stroke","length_unit","speed","source"}`.

`tests/fixtures/analytic_case.json` is a PlanarFinger case:
- model block: `{"path": null, "sha256": null, "allow_hash_mismatch": false, "reference_sha256": null}`;
- poses: `{"MCP2_flex":0,"PIP_flex":0,"DIP_flex":0}` deg;
- load on `Iphalanx3` at local `[0.01,0,0]` m, force `[0,-1,0]` ground;
- same scope as above;
- candidate `planar-1`: A `Iphalanx1` `[0.025,0.01,0]` m, B `Iphalanx2` `[0.02,0.01,0]` m, `both`, `synthetic_fixture`;
- hardware `synthetic-actuator-v0` (values from Global Constraints).

Validation rules (each needs a test):
- Unknown top-level keys → `INVALID_INPUT`. This covers `output_directory`: the output path comes only from the CLI.
- A missing required key → `MISSING_FIELD`.
- Booleans or `null` inside numeric vectors → `NON_FINITE`.
- `force_frame` must be `"ground"` or a non-empty body name. Empty or non-string → `FRAME_UNSUPPORTED`. Whether the body exists is checked against the backend at run time (`BODY_NOT_FOUND`).
- `target_coordinates` not a subset of `demand_coordinates` → `INVALID_INPUT`.
- `assist_fraction` outside [0,1] → `INVALID_INPUT`.
- Duplicate pose or candidate IDs → `INVALID_INPUT`.
- Hardware: a negative or non-finite rating, `min_length > max_length`, or `stroke > max_length − min_length` → `INVALID_INPUT`. A `null` rating is allowed and stays `None`.
- `human_contribution_Nm` value `null` is allowed and stays `None`.
- `0` stays `0.0`.

- [ ] **Step 1: Write failing tests:**
  - `test_first_case_parses_with_exact_values`: `PIP_flex` rad == `math.radians(45)`; `source_values["PIP_flex"] == 45`; `load.force_N == (0.0,-1.0,0.0)`; `scope.human_contribution_Nm["PIP_flex"] == 0.0`.
  - `test_rejects_nan_and_duplicate_keys`: `'{"a": NaN}'` and `'{"a":1,"a":2}'`.
  - `test_rejects_output_directory_key`.
  - `test_hardware_mm_converted_and_consistency`: synthetic profile gives `min_length_m == 0.020`, `stroke_m == 0.050`; `stroke` 60 mm → INVALID_INPUT with field `"hardware.stroke"`.
  - `test_null_rating_stays_none` and `test_zero_force_component_stays_zero`.
  - `test_target_not_in_demand_rejected`.
  - `test_raw_snapshot_is_original_dict`: `case.raw == data`.
  - `test_body_force_frame_accepted`: `force_frame: "Iphalanx3"` parses. `""` → `FRAME_UNSUPPORTED`.
  - `test_relative_model_path_resolves_against_case_file`: a case in `tmp_path/sub/` with `model.path: "../m.osim"` resolves to `tmp_path/m.osim`, whatever the working directory.
- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_case.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** `case.py`. Use `json.loads(..., parse_constant=reject, object_pairs_hook=no_duplicates)`.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: case model with strict JSON and input validation`

---

### Task 4: Kinematics helpers, backend protocol and analytic finger (G2.3, G2.4, G3.1)

**Files:**
- Create: `src/griplab/core/backend.py`, `src/griplab/core/kinematics.py`, `src/griplab/core/analytic.py`
- Test: `tests/core/test_kinematics.py`, `tests/core/test_analytic.py`

**Interfaces:**
- Produces:
  - `KinematicsBackend(Protocol)`. Its methods:
    - `source: Source`
    - `independent_coordinates() -> tuple[str, ...]`
    - `coordinate_range(name: str) -> tuple[float, float]` (rad)
    - `has_body(name: str) -> bool`
    - `body_names() -> tuple[str, ...]`
    - `set_pose(values_rad: Mapping[str, float], *, check_range: bool = True) -> dict[str, float]` returns the read-back actual values. `check_range=False` is used **only** internally for finite-difference perturbations. The range check applies to the requested pose; readback verification still runs. Without this, a ±1e-5 rad perturbation at a range limit (e.g. PIP 90°) would be rejected.
    - `current_pose() -> dict[str, float]`
    - `point_in_ground(body: str, local: Vec3) -> np.ndarray`
    - `vector_to_ground(frame: str, vec: Vec3) -> np.ndarray`
    - Every method that takes a body or frame name raises `GripLabError(BODY_NOT_FOUND)` for an unknown name, with close matches from `difflib.get_close_matches` (case-insensitive) in the message. Never let a raw backend exception escape.
    - `point_jacobian(body: str, local: Vec3, coordinates: Sequence[str], step: float) -> np.ndarray`, shape `(len(coordinates), 3)`; restores the pose before returning.
  - `set_pose` contract, all backends:
    - must receive every independent coordinate, else `GripLabError(MISSING_FIELD, field=<name>)`;
    - an unknown name → `COORDINATE_NOT_FOUND`;
    - a value outside the range → `INVALID_INPUT` with message `"<name>=<deg>° outside [<lo>°, <hi>°]"`. The comparison allows **1e-6 rad** of slack, because the model stores limits rounded:
      - PIP min is −0.08726646 rad, which is 2.6e-9 rad above `radians(-5)`;
      - deviation max is 0.610865 rad, about 2.4e-7 rad below 35°.

      So exactly −5° and 35° are accepted;
    - a dependent name → `DEPENDENT_COORDINATE`;
    - a locked coordinate whose requested value differs from its locked value by more than 1e-6 rad → `UNSUPPORTED_SCOPE` (G2.5).
  - `kinematics.verify_readback(requested: Mapping[str, float], actual: Mapping[str, float], tol: float = 1e-8) -> None` raises `ASSEMBLY_MISMATCH`, listing each coordinate with its requested and actual value. It lives in `core` so it is testable without OpenSim, and both backends call it.
  - `kinematics.jacobian_columns(point_fn: Callable[[Sequence[float]], Sequence[float]], q: Sequence[float], step: float) -> np.ndarray` uses central differences, gives shape `(n,3)`, and raises `ValueError` if `step <= 0`.
  - `kinematics.holding_torques(J: np.ndarray, force: Sequence[float]) -> np.ndarray` returns `-J @ F`.
  - `kinematics.step_check(tau_fine, tau_coarse, abs_tol, rel_tol) -> Check` is named `"derivative_step"`. Its value is the max abs diff.
  - `analytic.PlanarFinger(lengths_m=(0.045, 0.025, 0.020))`. Its `source` is `SYNTHETIC_FIXTURE`.
    - Bodies: `metacarpal2` (fixed to ground, origin), `Iphalanx1`, `Iphalanx2`, `Iphalanx3`.
    - Coordinates: `MCP2_flex`, `PIP_flex`, `DIP_flex`, positive counter-clockwise about +z.
    - Ranges in deg: MCP2 −10..90, PIP −5..90, DIP −5..90.
    - Body i's frame origin is at its proximal joint, with x along the link and rotation equal to the cumulative angle. Joints sit at the ends of the previous links.
    - Also `analytic_point_jacobian(body, local, coordinates) -> np.ndarray`, computed exactly as `ez × (p − joint_i)` for coordinates proximal to the body and 0 otherwise.

- [ ] **Step 1: Write failing tests**

```python
def test_jacobian_columns_rotating_point():   # ported from the old repo's test
    r, q = 0.04, 0.3
    J = jacobian_columns(lambda v: (r*math.cos(v[0]), r*math.sin(v[0]), 0.0), [q], 1e-5)
    assert holding_torques(J, (0, -1, 0))[0] == pytest.approx(r*math.cos(q), abs=1e-9)
    assert holding_torques(J, (0, 0, 0)).tolist() == [0.0]
    with pytest.raises(ValueError): jacobian_columns(lambda v: (0, 0, 0), [q], 0)

def test_planar_point_and_vector_transform():  # point translates, vector only rotates
    f = PlanarFinger(); f.set_pose({"MCP2_flex": math.pi/2, "PIP_flex": 0.0, "DIP_flex": 0.0})
    assert f.point_in_ground("Iphalanx1", (0.01, 0, 0)) == pytest.approx([0, 0.01, 0], abs=1e-15)
    assert f.vector_to_ground("Iphalanx1", (1, 0, 0)) == pytest.approx([0, 1, 0], abs=1e-15)
    assert f.point_in_ground("Iphalanx2", (0, 0, 0)) == pytest.approx([0, 0.045, 0], abs=1e-15)

def test_numeric_jacobian_matches_analytic():
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2})
    num = f.point_jacobian("Iphalanx3", (0.01, 0.002, 0), ["MCP2_flex", "PIP_flex", "DIP_flex"], 5e-6)
    assert num == pytest.approx(f.analytic_point_jacobian("Iphalanx3", (0.01, 0.002, 0), ["MCP2_flex", "PIP_flex", "DIP_flex"]), abs=1e-9)

def test_pose_restored_and_order_independent():
    f = PlanarFinger(); pose = {"MCP2_flex": 0.3, "PIP_flex": 0.6, "DIP_flex": 0.2}; f.set_pose(pose)
    a = f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5)
    f.point_jacobian("Iphalanx2", (0.0, 0, 0), ["MCP2_flex"], 1e-5)
    assert f.current_pose() == pose
    assert f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5) == pytest.approx(a, abs=0)

def test_jacobian_at_range_limit():   # PIP exactly 90° (the range max): perturbation must not be rejected
    f = PlanarFinger(); f.set_pose({"MCP2_flex": 0.0, "PIP_flex": math.radians(90), "DIP_flex": 0.0})
    J = f.point_jacobian("Iphalanx3", (0.01, 0, 0), ["PIP_flex"], 1e-5)
    assert np.all(np.isfinite(J))

def test_verify_readback_raises_on_mismatch():   # G11.4, pure
    with pytest.raises(GripLabError) as e: verify_readback({"PIP_flex": 0.5}, {"PIP_flex": 0.4})
    assert e.value.reason is Reason.ASSEMBLY_MISMATCH and "PIP_flex" in str(e.value)

def test_unknown_body_is_body_not_found():
    with pytest.raises(GripLabError) as e: PlanarFinger().point_in_ground("iphalanx1", (0, 0, 0))
    assert e.value.reason is Reason.BODY_NOT_FOUND and "Iphalanx1" in str(e.value)

def test_out_of_range_and_missing_coordinate():   # Review Focus 1 & 2 (analytic)
    f = PlanarFinger()
    with pytest.raises(GripLabError) as e: f.set_pose({"MCP2_flex": 0, "PIP_flex": math.radians(120), "DIP_flex": 0})
    assert e.value.reason is Reason.INVALID_INPUT and "PIP_flex" in str(e.value)
    with pytest.raises(GripLabError) as e: f.set_pose({"MCP2_flex": 0, "PIP_flex": 0})
    assert e.value.reason is Reason.MISSING_FIELD and e.value.field == "DIP_flex"
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_kinematics.py tests/core/test_analytic.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** the three modules. `PlanarFinger.point_jacobian` must call `jacobian_columns` over a closure that calls `set_pose`, so it exercises the same path as OpenSim.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: kinematics helpers, backend protocol and analytic planar finger`

---

### Task 5: Holding demand and assistance (G3.2, G3.4, G3.5, G3.6)

**Files:**
- Create: `src/griplab/core/demand.py`
- Test: `tests/core/test_demand.py`

**Interfaces:**
- Consumes: `KinematicsBackend`, `PointLoad`, `Scope`, `Tolerances`, `jacobian_columns`/`holding_torques`/`step_check`.
- Produces:
  - `@dataclass(frozen=True) Demand(force_frame: str | None, coordinate_order: tuple[str, ...], holding_Nm: tuple[float, ...] | None, target_coordinates: tuple[str, ...], assistance_Nm: tuple[float | None, ...], contact_point_ground_m: tuple[float, float, float] | None, force_ground_N: tuple[float, float, float] | None, jacobian_m_per_rad: tuple[tuple[float, float, float], ...] | None, step_check: Check, reason: Reason | None, assumptions: dict)`
  - `compute_demand(backend: KinematicsBackend, load: PointLoad | None, scope: Scope, tol: Tolerances) -> Demand`. It works on the backend's current pose.
- Rules:
  - `load is None` → `holding_Nm=None`, every assistance value `None`, `reason=LOAD_UNKNOWN`, and the step check `UNASSESSED`.
  - Otherwise use the J at `steps_rad[1]` for the result and the J at `steps_rad[0]` for the step check. A failing step check raises `GripLabError(STEP_CHECK_FAILED)`.
  - Assistance for a target `c`: `None` if `human_contribution_Nm.get(c)` is `None`, else `assist_fraction * (hold[c] - human[c])`.
  - `assumptions` = `{supports, human_contribution_Nm, assist_fraction, exclusions}`, copied verbatim.

- [ ] **Step 1: Write failing tests.** For PlanarFinger at q=0, load `Iphalanx3` local `(0.01,0,0)` with F `(0,-1,0)`, the hand calculation `tau_i = horizontal lever arm` gives:

```python
def test_planar_holding_equals_lever_arms():
    d = compute_demand(finger_at_zero, load, scope, Tolerances())
    assert d.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)
    assert d.assistance_Nm == pytest.approx((0.035,), abs=1e-9)
    assert d.step_check.outcome is Outcome.PASS

def test_zero_double_reverse_load_scaling(): ...  # F=0 → (0.0,0.0,0.0) exactly; 2F → 2×; −F → −1×

def test_unknown_human_contribution_stays_unresolved():
    d = compute_demand(finger_at_zero, load, replace(scope, human_contribution_Nm={"PIP_flex": None}), Tolerances())
    assert d.assistance_Nm == (None,) and d.holding_Nm is not None

def test_unknown_load():
    d = compute_demand(finger_at_zero, None, scope, Tolerances())
    assert d.holding_Nm is None and d.reason is Reason.LOAD_UNKNOWN and d.step_check.outcome is Outcome.UNASSESSED

def test_body_frame_load_rotates_with_finger():
    # Force [0,-1,0] expressed in Iphalanx3 at MCP=90°, PIP=DIP=0: in ground it becomes (1,0,0).
    # The point is at (0, 0.080) and the joints at (0,0), (0,0.045), (0,0.070), so tau = (p - j)_y = (0.080, 0.035, 0.010).
    d = compute_demand(finger_mcp90, replace(load, force_frame="Iphalanx3"), scope, Tolerances())
    assert d.force_ground_N == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)
    assert d.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)

def test_human_contribution_subtracted():  # human 0.010 N·m, fraction 0.5 → 0.5*(0.035-0.010)
    ...  assert d.assistance_Nm[0] == pytest.approx(0.0125, abs=1e-9)

def test_independent_moment_balance_at_general_pose():  # G3.6: r×F about each joint from analytic joint positions
    ...  assert d.holding_Nm == pytest.approx(expected_from_cross_products, abs=1e-9)
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_demand.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** `compute_demand`.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: external-load holding demand and assistance target`
- [ ] **CHECKPOINT CP1:** whole-branch review (see Review checkpoints), fix findings, `git tag cp-1`

---

### Task 6: OpenSim environment identity and model loading (G1.2, G1.3, G1.5, G1.6)

**Files:**
- Create: `src/griplab/osim/environment.py`, `src/griplab/osim/model.py`
- Test: `tests/osim/test_environment.py`, `tests/osim/test_model.py`

**Interfaces:**
- Produces:
  - `environment.py` (ported from the old smoke test; keep these names and behaviour):
    - `EXPECTED_OPENSIM_VERSION = "4.6"`
    - `sha256_of_file(path: Path) -> str`
    - `normalise_sha256(value: str | None) -> str | None` (lower-case, 64 hex, else `ValueError`)
    - `hash_status(actual: str, expected: str | None) -> str` (`"match"|"mismatch"|"unchecked"`)
    - `version_matches(actual: str, required: str) -> bool` (prefix match on dotted components: `"4.6"` matches `"4.6-2026-03-31-d6972f9e6"`, not `"4.60"`)
    - `is_zero_inertia(values, tol=0.0) -> bool`
    - `environment_identity() -> dict` with keys `python`, `platform`, `opensim`, `numpy`, `scipy`, `griplab`, `git_commit`, `git_dirty`. A value is `None` if unavailable.
  - `model.py`:
    - `@dataclass LoadedModel(model: Any, state: Any, path: Path, sha256: str, expected_sha256: str | None, hash_status: str, opensim_version: str, warnings: tuple[str, ...])`
    - `missing_geometry(osim_path: Path, geometry_dirs: Sequence[Path]) -> list[str]`: parses `<mesh_file>` elements with `xml.etree` and checks `<model dir>`, `<model dir>/Geometry` and the extra dirs. Needs no OpenSim.
    - `load_model(path: Path, expected_sha256: str | None, allow_hash_mismatch: bool = False, geometry_dirs: Sequence[Path] = ()) -> LoadedModel`. Order:
      1. file missing → `MODEL_NOT_FOUND`;
      2. hash mismatch and not allowed → `MODEL_HASH_MISMATCH`, with both hashes in the message;
      3. import opensim and check the version → `OPENSIM_VERSION_MISMATCH`;
      4. `osim.Model(str(path))` then `initSystem()`; any exception → `MODEL_PARSE_ERROR` with the original message.
    - Missing geometry becomes warnings `"missing_geometry:<file>"`, never an error. The source file is opened read-only and never written.

- [ ] **Step 1: Port tests.** Turn the old repo's 18 tests from `tests/test_g1_model_smoke_test.py` into pytest equivalents for the functions above, dropping any that test removed CLI parsing. Add:

```python
def test_missing_model_is_classified(tmp_path):
    with pytest.raises(GripLabError) as e: load_model(tmp_path / "nope.osim", None)
    assert e.value.reason is Reason.MODEL_NOT_FOUND

def test_hash_mismatch_blocks_unless_allowed(tmp_path):  # tiny dummy file, expected hash of other bytes
    ...  assert e.value.reason is Reason.MODEL_HASH_MISMATCH

def test_missing_geometry_listed_from_xml(tmp_path):   # write minimal XML with two <mesh_file>, create one
    assert missing_geometry(p, []) == ["b.vtp"]

@pytest.mark.opensim
def test_real_model_loads_and_source_unchanged(model_path):
    before = (model_path.read_bytes(), model_path.stat().st_mtime_ns)
    lm = load_model(model_path, "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa")
    assert lm.hash_status == "match" and lm.model.getName() == "Wrist_Model"
    assert lm.model.getBodySet().getSize() == 28 and lm.model.getCoordinateSet().getSize() == 14
    assert (model_path.read_bytes(), model_path.stat().st_mtime_ns) == before

@pytest.mark.opensim
def test_garbage_file_is_parse_error(tmp_path): ...  # "not xml" → MODEL_PARSE_ERROR, hash check skipped (expected None)
```

- [ ] **Step 2: Run** `GRIPLAB_MODEL="<local wrist.osim>" $PY -m pytest tests/osim -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** both modules.
- [ ] **Step 4: Run** the same command. Expected: all PASS with 0 skipped.
- [ ] **Step 5: Commit** `feat: OpenSim environment identity and classified model loading`

---

### Task 7: Machine-readable model audit (G1.4)

**Files:**
- Create: `src/griplab/osim/audit.py`
- Test: `tests/osim/test_audit.py`

**Interfaces:**
- Consumes: `LoadedModel`.
- Produces: `audit_model(lm: LoadedModel) -> dict` with keys:
  - `model_name`, `sha256`, `opensim_version`;
  - `bodies` — list of `{name, mass_kg, inertia_zero}`;
  - `joints` — `{name, type, parent_body, child_body, coordinates}`, base frames resolved with `findBaseFrame()`;
  - `coordinates` — `{name, range_deg:[lo,hi], default_deg, locked, dependent, motion_type}`;
  - `frames` — every frame in the model (`model.getFrameList()`) as `{name, type, base_body}` (G1.4);
  - `constraints` — `{name, type}`;
  - `forces` — `{name, type}`;
  - `markers`;
  - `warnings`;
  - `suitability` — `{static_external_load: "supported", dynamics: "unsupported: all masses/inertias zero"}`, computed from the data rather than hard-coded.

- [ ] **Step 1: Write the failing test**

```python
@pytest.mark.opensim
def test_audit_wrist_model(model_path):
    a = audit_model(load_model(model_path, None))
    pip = next(j for j in a["joints"] if j["name"] == "PIP")
    assert (pip["parent_body"], pip["child_body"], pip["coordinates"]) == ("Iphalanx1", "Iphalanx2", ["PIP_flex"])
    dep = {c["name"] for c in a["coordinates"] if c["dependent"]}
    assert dep == {"rotaxis_auxprfem_r3", "auxprfem-auxprrud_coord", "auxprrud_auxdrfem_r3", "auxdrfem_auxdrrud_r1"}
    assert len(a["constraints"]) == 4 and len(a["forces"]) == 25
    assert all(b["mass_kg"] == 0 and b["inertia_zero"] for b in a["bodies"])
    assert a["suitability"]["dynamics"].startswith("unsupported")
    json.dumps(a, allow_nan=False)  # serialisable, no NaN
```

- [ ] **Step 2: Run** `$PY -m pytest tests/osim/test_audit.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** `audit_model`.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: machine-readable OpenSim model audit`

---

### Task 8: OpenSim backend — pose, transforms, Jacobians (G2.1, G2.2, G2.5, G2.6)

**Files:**
- Create: `src/griplab/osim/backend.py`
- Test: `tests/osim/test_backend.py`

**Interfaces:**
- Consumes: `LoadedModel`, the `KinematicsBackend` protocol (Task 4), `jacobian_columns`.
- Produces: `OpenSimBackend(lm: LoadedModel)`, implementing the full protocol with `source = Source.COMPUTED`.
  - On construction it sets `model.set_assembly_accuracy(1e-12)` and re-initialises. This stops assembly-tolerance noise leaking into the finite differences on the coupled wrist coordinates.
  - `independent_coordinates()` = the coordinates with `isDependent(state) == False`.
  - It uses `core.kinematics.verify_readback` (Task 4) for readback.
  - **Every module in `src/griplab/osim/` imports `opensim` lazily**, inside functions or constructors, never at module top. Importing `griplab.osim.*` must succeed without OpenSim, so that marked tests skip cleanly.

**Shared test fixtures** (this task adds them to `tests/conftest.py`, visible to every test folder):
- `lm` (session-scoped `LoadedModel` from `model_path`);
- `backend` (`OpenSimBackend(lm)`, pose reset per test);
- `first_case` (`load_case("cases/first_case_load_only.json")`);
- `finger0` / `finger_at_zero` (`PlanarFinger` at all-zero pose).

All OpenSim fixtures follow the opensim skip/`--require-opensim` rule.

`tests/fixtures/seeds.py` defines `COORDS3 = ("MCP2_flex","PIP_flex","DIP_flex")`, `SYN` (the synthetic `Hardware`), `PLANAR_1`, and `PIP_DORSAL` / `DIP_DORSAL` / `MCP_DORSAL`. The real-model seeds are built by reading `cases/first_case_pip_synthetic.json` (PIP) and `cases/first_case_coupled_synthetic.json` (all three), so seed numbers live in one place. `seed_candidate` is an alias for `PIP_DORSAL`.
  - `set_pose` follows the Task 4 contract:
    1. range pre-check against `getRangeMin/Max`;
    2. `setValue(state, v, False)` for each value, then `model.assemble(state)`;
    3. read back and compare with tolerance `1e-8` rad (mismatch → `ASSEMBLY_MISMATCH`, listing each coordinate with its requested and actual value);
    4. `realizePosition`.
  - `point_in_ground` uses `body.findStationLocationInGround`.
  - `vector_to_ground("ground", v)` is the identity; for a body it uses `body.expressVectorInGround`.
  - `point_jacobian` uses `jacobian_columns` over `set_pose` perturbations and restores the original pose. A dependent coordinate in `coordinates` → `DEPENDENT_COORDINATE`.

- [ ] **Step 1: Write failing tests** (all `@pytest.mark.opensim`)

```python
def test_reference_contact_point(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    p = backend.point_in_ground("Iphalanx3", (0.001614, -0.023009, 0.004969))
    assert p == pytest.approx([0.08301593223211562, 0.6217045645128026, 0.1398503476908885], abs=1e-12)

def test_ten_independent_coordinates(backend):
    assert set(backend.independent_coordinates()) == set(first_case_pose_names)  # the 10 pose names

def test_out_of_range_rejected_not_clamped(backend, first_case):  # Review Focus 1
    pose = dict(first_case.poses[0].values_rad, PIP_flex=math.radians(120))
    with pytest.raises(GripLabError) as e: backend.set_pose(pose)
    assert e.value.reason is Reason.INVALID_INPUT and "PIP_flex" in str(e.value)

def test_missing_coordinate_rejected(backend, first_case):  # Review Focus 2
    pose = dict(first_case.poses[0].values_rad); del pose["thumb_flex"]
    with pytest.raises(GripLabError) as e: backend.set_pose(pose)
    assert e.value.reason is Reason.MISSING_FIELD and e.value.field == "thumb_flex"

def test_dependent_coordinate_rejected(backend):
    with pytest.raises(GripLabError) as e: backend.point_jacobian("Iphalanx3", (0, 0, 0), ["rotaxis_auxprfem_r3"], 1e-5)
    assert e.value.reason is Reason.DEPENDENT_COORDINATE

def test_state_restored_and_order_independent(backend, first_case): ...  # same shape as the Task 4 analytic test

def test_vector_rotates_point_translates(backend, first_case):  # G2.3 on the real model
    ...  # vector_to_ground(body, v) == point_in_ground(body, v) - point_in_ground(body, 0)

def test_jacobian_at_pip_90_real_model(backend, first_case):   # range-limit perturbation (review B1)
    backend.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=math.radians(90)))
    assert np.all(np.isfinite(backend.point_jacobian("Iphalanx3", (0.001614, -0.023009, 0.004969), ["PIP_flex"], 1e-5)))

def test_unknown_body_real_model(backend): ...   # point_in_ground("iphalanx3", …) → BODY_NOT_FOUND with "Iphalanx3" suggested

def test_assembly_mismatch_on_constrained_copy(lm, first_case):   # G11.4 on the real model
    # On a copy of the model, add a ConstantDistanceConstraint between a point on Iphalanx1 and a point on Iphalanx3,
    # with the distance taken at the first-case pose. A pose with very different PIP/DIP values cannot keep that
    # distance, so assembly must move a coordinate, and set_pose must raise ASSEMBLY_MISMATCH.
    # If OpenSim instead reports a coordinate as dependent, assert DEPENDENT_COORDINATE and record that in
    # docs/opensim-actuator-notes.md. Never let the call succeed silently.
    ...

def test_wrist_coordinates_in_demand(backend, first_case):   # G9.6 / G2.5 on constrained wrist coordinates
    scope = replace(first_case.scope, demand_coordinates=("deviation", "flexion", "PIP_flex"))
    d = compute_demand(backend, first_case.load, scope, first_case.tolerances)
    assert d.step_check.outcome is Outcome.PASS and all(math.isfinite(t) for t in d.holding_Nm)

def test_dependent_coordinate_as_target_rejected(backend, first_case):
    scope = replace(first_case.scope, demand_coordinates=("auxprfem-auxprrud_coord",), target_coordinates=("auxprfem-auxprrud_coord",))
    with pytest.raises(GripLabError) as e: compute_demand(backend, first_case.load, scope, first_case.tolerances)
    assert e.value.reason is Reason.DEPENDENT_COORDINATE

def test_range_boundaries_accepted(backend, first_case):   # stored limits are rounded; 1e-6 rad slack
    backend.set_pose(dict(first_case.poses[0].values_rad, PIP_flex=math.radians(-5)))
    backend.set_pose(dict(first_case.poses[0].values_rad, deviation=math.radians(35)))
```

- [ ] **Step 2: Run** `$PY -m pytest tests/osim/test_backend.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** `OpenSimBackend`.
- [ ] **Step 4: Run.** Expected: PASS, 0 skipped.
- [ ] **Step 5: Commit** `feat: OpenSim kinematics backend with verified pose and restored state`

---

### Task 9: Reference record and first-case reproduction (G3.3, G11.3)

**Files:**
- Create: `src/griplab/reference.py`
- Test: `tests/test_reference.py`, `tests/osim/test_first_case_reproduction.py`

**Interfaces:**
- Consumes: `Demand`, `Case`, `compute_demand`, `OpenSimBackend`.
- Produces:
  - `@dataclass(frozen=True) ReferenceRecord(case_id: str, source: Source, coordinate_order: tuple[str, ...], holding_Nm: tuple[float, ...], contact_point_ground_m: Vec3, pose_deg: dict[str, float], load_body: str, load_point_local_m: Vec3, force_ground_N: Vec3, file_sha256: str, status: str)`. `case_id` is the constant `"wrist-pip-static-001"`; `source` is always `REFERENCE`.
  - `load_reference(path: Path = REPO_ROOT/"reference/first-case/first_case_results.json") -> ReferenceRecord`
  - `reference_applies(case: Case, pose: NamedPose, ref: ReferenceRecord, backend_source: Source) -> bool`: true only if all of these hold:
    - `backend_source is Source.COMPUTED`, so an analytic run is never compared with the reference;
    - the pose source values in deg equal the reference exactly;
    - the load body, point, force and `force_frame == "ground"` equal the reference exactly;
    - the demand coordinate order equals the reference exactly.
  - `compare_to_reference(demand: Demand, ref: ReferenceRecord, abs_tol: float = 1e-9) -> Check` is named `"reference_regression"`. Its value is the max abs diff; failure gives reason `REFERENCE_MISMATCH`.
- A non-matching pose gets `Outcome.NOT_APPLICABLE` and is never rejected (G3.3).

- [ ] **Step 1: Write failing tests**

```python
def test_reference_loads_as_reference_source():
    r = load_reference(); assert r.source is Source.REFERENCE
    assert r.holding_Nm == (0.07387905298639197, 0.05419663648975614, 0.023025192585901518)

def test_other_pose_not_applicable(): ...  # PIP 50° → reference_applies False
def test_analytic_backend_never_compared(): ...  # same inputs, backend_source SYNTHETIC_FIXTURE → False

@pytest.mark.opensim
def test_first_case_reproduced_on_local_model(backend, first_case):
    backend.set_pose(first_case.poses[0].values_rad)
    d = compute_demand(backend, first_case.load, first_case.scope, first_case.tolerances)
    chk = compare_to_reference(d, load_reference())
    assert chk.outcome is Outcome.PASS and chk.value <= 1e-9
    assert d.assistance_Nm == pytest.approx((0.05419663648975614,), abs=1e-9)
```

- [ ] **Step 2: Run** `$PY -m pytest tests/test_reference.py tests/osim/test_first_case_reproduction.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** `reference.py`.
- [ ] **Step 4: Run.** Expected: PASS. *This is the M0 milestone result.*
- [ ] **Step 5: Commit** `feat: reproduce first-case reference torques from standalone OpenSim`

---

### Task 10: Report building and atomic result bundles (G0.7, G10.3, G10.5, G10.6)

**Files:**
- Create: `src/griplab/results.py`, `src/griplab/report.py`
- Test: `tests/test_report.py`

**Interfaces:**
- Consumes: `environment_identity`, `ReferenceRecord`.
- Produces:
  - `results.py` holds the run-result dataclasses: `CandidateResult`, `PoseResult` and `RunResult`, with the exact fields listed in Task 11's Interfaces. They live here so `build_report` can be tested in this task. Task 11 imports them. Forward-referenced types (`ActuatorGeometry`, `ForceSolution`, `CoupledSolution`, `CandidateSummary`, `Comparison`) are string annotations under `from __future__ import annotations`.
  - `RunResult` also has `partial: bool` and `n_failed_poses: int`, both derived from `poses`.
  - `REPORT_SCHEMA = "griplab-report/0.1"`
  - `input_sha256(raw: dict) -> str` = SHA-256 of `json.dumps(raw, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")`
  - `to_jsonable(obj) -> Any`: converts dataclasses, enums, numpy scalars/arrays and tuples. NaN or inf anywhere → `ValueError`. `-0.0` is normalised to `0.0`; the same applies to CSV cells.
  - `build_report(run: "RunResult", *, run_id: str, started_utc: str, finished_utc: str, model_identity: dict, environment: dict) -> dict` with top-level keys:
    - `schema`, `run_id`, `started_utc`, `finished_utc`, `execution`
    - `source` — the backend source
    - `hardware_source` — `case.hardware.source` or `None`
    - `input_snapshot` (= `case.raw`), `input_sha256`
    - `load` — `{body, point_local_m, force_frame, force_input_N}` or `None`, so every report states its load frame explicitly
    - `units` — a fixed dict naming the unit for angle/length/force/torque/transmission
    - `coordinate_order`, `model`, `code_environment`, `poses`
    - `summaries`, `comparison` (coupled solutions live per pose under `poses[i].coupled`; there is no top-level `coupled` key)
    - `reference_comparison` — `{source:"reference", record, check}` or `None`
    - `physical_validation: "unassessed"`
    - `unmodelled_checks`, `logs`
  - `write_bundle(report: dict, out_root: Path, csv_rows: list[dict], series_rows: list[dict]) -> Path`:
    1. target `out_root/run_id` exists → `GripLabError(OUTPUT_EXISTS)`;
    2. write into `out_root/.tmp-<run_id>`: `report.json`, `per_pose.csv`, `series.csv`;
    3. only if `report["execution"] == "completed"`, write `COMPLETE.json` = `{run_id, partial, n_failed_poses, files:{name: sha256}}` last. The report also carries top-level `partial` and `n_failed_poses`;
    4. `os.replace` the temp dir to the target.
  - CSV columns for `per_pose.csv`: `case_id, candidate_id, pose_id, output, value, unit, status, reason, source, input_sha256`. A `None` value gives an empty cell with `status`/`reason` filled; `0.0` gives `0`.

- [ ] **Step 1: Write failing tests**

```python
def test_input_hash_stable_and_key_order_independent():
    assert input_sha256({"b": 1, "a": [1.0, None]}) == input_sha256({"a": [1.0, None], "b": 1})

def test_nan_never_serialised():
    with pytest.raises(ValueError): to_jsonable({"x": float("nan")})

def test_null_and_zero_distinct_in_csv(tmp_path): ...  # row value None → "" + status unassessed; 0.0 → "0"; -0.0 → "0"
def test_build_report_from_runresult(): ...  # small RunResult from results.py → every required top-level key present; partial/n_failed_poses copied

def test_complete_manifest_only_for_completed(tmp_path):
    p = write_bundle(dict(rep, execution="failed"), tmp_path, [], []); assert not (p / "COMPLETE.json").exists()
    p2 = write_bundle(dict(rep, run_id="r2", execution="completed"), tmp_path, [], [])
    m = json.loads((p2 / "COMPLETE.json").read_text())
    assert m["files"]["report.json"] == sha256((p2 / "report.json").read_bytes()).hexdigest()

def test_existing_run_dir_untouched(tmp_path):  # Review Focus 4
    p = write_bundle(rep, tmp_path, [], []); before = (p / "report.json").read_bytes()
    with pytest.raises(GripLabError) as e: write_bundle(rep, tmp_path, [], [])
    assert e.value.reason is Reason.OUTPUT_EXISTS and (p / "report.json").read_bytes() == before
```

- [ ] **Step 2: Run** `$PY -m pytest tests/test_report.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** `report.py`.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: provenance-complete reports and atomic result bundles`

---

### Task 11: Pipeline (load-only) and CLI (G10.1, G10.2, G10.4, G10.7)

**Files:**
- Create: `src/griplab/pipeline.py`, `src/griplab/cli.py`, `docs/deployment-scope.md`. The deployment-scope doc covers G10.7: local single user only; no HTTP/upload paths; the output dir comes only from the CLI; deferred risks are path traversal, shared state and concurrent runs.
- Test: `tests/test_pipeline.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: Tasks 3–10. The dataclasses below are **defined in `src/griplab/results.py` (Task 10)**; they are repeated here for reference.
- Produces:
  - `@dataclass CandidateResult(candidate_id: str, pose_id: str, geometry: "ActuatorGeometry | None" = None, solution: "ForceSolution | None" = None, checks: list[Check] = [], feasibility: Feasibility = Feasibility.UNASSESSED, error: Reason | None = None, message: str | None = None)`. Use `field(default_factory=list)` for the list default.
  - `@dataclass PoseResult(pose_id: str, requested_rad: dict[str, float], actual_rad: dict[str, float] | None, demand: Demand | None, candidates: list[CandidateResult], coupled: "CoupledSolution | None", reference_check: Check | None, error: Reason | None, message: str | None)`
  - `@dataclass RunResult(case: Case, source: Source, execution: Execution, poses: list[PoseResult], summaries: list, comparison: "Comparison | None", logs: list[str])`
  - `preflight(case: Case, backend: KinematicsBackend) -> None`, run before any pose. It checks:
    - load body and `force_frame` (`"ground"` or a body) → `BODY_NOT_FOUND`;
    - candidate bodies → `BODY_NOT_FOUND`;
    - demand and target coordinates exist (`COORDINATE_NOT_FOUND`) and are independent (`DEPENDENT_COORDINATE`).

    It raises `GripLabError`, and the CLI exits **2** without writing a bundle. A name typo therefore never fails every pose one by one.
  - `run_pipeline(case: Case, backend: KinematicsBackend) -> RunResult`:
    - calls `preflight`, then loops over the poses;
    - a per-pose `GripLabError` is recorded on that `PoseResult` and the loop continues, so the run is still `COMPLETED` (partial results kept);
    - sets `PoseResult.reference_check` via `reference_applies`/`compare_to_reference`, and `None` when not applicable;
    - **every** pose failing → `FAILED` (exit 1), not partial;
    - any exception that is not a `GripLabError` → `FAILED` (exit 1), with the exception text in `logs`;
    - `KeyboardInterrupt` → `FAILED` with log `"cancelled"`, and the report records `CANCELLED`.
    - For this task the candidate list is left empty; Tasks 15, 17 and 19 extend it.
  - `per_pose_rows(run: RunResult, input_hash: str) -> list[dict]`
  - `cli.py` ends with `if __name__ == "__main__": sys.exit(main())` so that `python -m griplab.cli` works, alongside the `griplab` console script.
  - `cli.main(argv: list[str] | None = None) -> int`. Exit codes:
    - `0`: ok, including infeasible candidates;
    - `1`: execution failed;
    - `2`: invalid input, including `OUTPUT_EXISTS`;
    - `3`: model hash mismatch;
    - `4`: OpenSim version mismatch;
    - `5`: completed but partial, i.e. at least one pose failed. The summary's first line says `PARTIAL: <n> of <m> poses failed`.

    Subcommands:
    - `griplab smoke MODEL [--expected-sha256 HEX] [--allow-hash-mismatch] [--json-out PATH]`: loads, initialises, prints the identity and counts.
    - `griplab audit MODEL --out PATH`: writes the `audit_model` JSON.
    - `griplab run CASE --out DIR [--model PATH] [--backend opensim|analytic]`:
      - resolves the model (flag > case > `GRIPLAB_MODEL`; the model must exist and end in `.osim`, else exit 2);
      - `run_id = cli.make_run_id()` → `<UTC yyyymmddTHHMMSSZ>-<8 hex of uuid4>`. It is a module-level function, so tests can monkeypatch it;
      - writes the bundle and prints an answer-first summary: one line per pose/output with value, unit and status, then the bundle path.
  - The analytic backend is `PlanarFinger()`. With `--backend analytic`, `model_identity = {"backend": "analytic", "sha256": None}`.

- [ ] **Step 1: Write failing tests**

```python
def test_pipeline_partial_failure_keeps_other_poses():
    case = analytic_case_with_poses([{"MCP2_flex": 0, "PIP_flex": 0, "DIP_flex": 0}, {"MCP2_flex": 0, "PIP_flex": 0}])  # 2nd missing DIP
    run = run_pipeline(case, PlanarFinger())
    assert run.execution is Execution.COMPLETED
    assert run.poses[0].demand.holding_Nm == pytest.approx((0.080, 0.035, 0.010), abs=1e-9)
    assert run.poses[1].error is Reason.MISSING_FIELD and run.poses[1].demand is None
    assert run.partial is True and run.n_failed_poses == 1

def test_cli_partial_run_exit_5(tmp_path): ...   # same two-pose case through the CLI → 5; COMPLETE.json has partial true
def test_cli_all_poses_failed_exit_1(tmp_path): ...   # every pose missing DIP → execution failed, exit 1, no COMPLETE.json
def test_cli_output_exists_exit_2(tmp_path, monkeypatch): ...  # monkeypatch cli.make_run_id to a fixed id, pre-create that dir → 2, existing dir untouched
def test_cli_preflight_typo_exit_2(tmp_path): ...  # force_frame "iphalanx3" → BODY_NOT_FOUND, exit 2, no bundle
def test_cli_hash_mismatch_exit_3(tmp_path): ...   # dummy .osim + wrong declared sha256 → 3 (hash checked before opensim import; no OpenSim needed)
def test_cli_version_mismatch_exit_4(tmp_path, monkeypatch): ...  # monkeypatch the detected OpenSim version → 4

@pytest.mark.opensim
def test_allow_hash_mismatch_records_status(tmp_path, model_path): ...  # wrong sha256 + allow_hash_mismatch true → exit 0, report model.hash_status == "mismatch"

def test_cli_run_analytic_writes_complete_bundle(tmp_path):
    assert cli.main(["run", "tests/fixtures/analytic_case.json", "--out", str(tmp_path), "--backend", "analytic"]) == 0
    (d,) = [p for p in tmp_path.iterdir() if not p.name.startswith(".")]
    rep = json.loads((d / "report.json").read_text())
    assert rep["source"] == "synthetic_fixture" and (d / "COMPLETE.json").exists()
    assert rep["physical_validation"] == "unassessed" and rep["input_snapshot"]["case_id"]

def test_cli_invalid_case_exit_2(tmp_path): ...       # case with NaN → 2, no bundle dir created
def test_cli_missing_model_exit_2(tmp_path): ...      # --backend opensim --model missing.osim → 2

@pytest.mark.opensim
def test_cli_first_case_load_only(tmp_path, model_path):
    assert cli.main(["run", "cases/first_case_load_only.json", "--out", str(tmp_path), "--model", str(model_path)]) == 0
    rep = json.loads(next(tmp_path.glob("*/report.json")).read_text())
    assert rep["source"] == "computed" and rep["reference_comparison"]["check"]["outcome"] == "pass"
    assert rep["model"]["hash_status"] == "match"
```

- [ ] **Step 2: Run** `$PY -m pytest tests/test_pipeline.py tests/test_cli.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** `pipeline.py` and `cli.py`. Use `argparse`, never invoke a shell, and resolve paths with `Path.resolve()`.
- [ ] **Step 4: Run.** Expected: PASS. Then run the full suite: `$PY -m pytest -v --require-opensim`, all PASS.
- [ ] **Step 5: Commit** `feat: load-only pipeline and griplab CLI (smoke, audit, run)`
- [ ] **CHECKPOINT CP2 (M0):** whole-branch review, fix findings, `git tag cp-2`

---

## Stage M1 — Single-joint actuator force (Tasks 12–16)

- **Goal:** for one candidate at one pose, compute the attachment geometry, signed leverage R, the required PIP force, and the residual and limit checks. Cross-check R against a real OpenSim actuator.
- **Sheet groups:** G4, G5, G6 and G7 (one-pose checks), plus the G11 tests for each.
- **Done when:**
  - `griplab run cases/first_case_pip_synthetic.json` reports about +14.9 N push for `pip-dorsal`, labelled synthetic;
  - the OpenSim component agrees with R for +1, −1 and 0 N;
  - the full suite passes with `--require-opensim`.
- **Checkpoint:** CP3 after Task 16.

### Task 12: Actuator geometry and transmission (G4.1–G4.7)

**Files:**
- Create: `src/griplab/core/actuator.py`
- Test: `tests/core/test_actuator.py`

**Interfaces:**
- Consumes: `KinematicsBackend`, `Candidate`, `Tolerances`.
- Produces:
  - `endpoint_geometry(p_a: np.ndarray, p_b: np.ndarray, min_separation_m: float) -> tuple[float, np.ndarray]` returns `(L, e)`. If `L < min_separation_m` it raises `GripLabError(COINCIDENT_ENDPOINTS)`.
  - `endpoint_forces(force_N: float, unit_e: np.ndarray) -> tuple[np.ndarray, np.ndarray]` returns `(F_A, F_B) = (-f e, +f e)`.
  - `transmission(j_a: np.ndarray, j_b: np.ndarray, unit_e: np.ndarray) -> np.ndarray` returns `(j_b - j_a) @ e`.
  - `generalized_effect(j_a, j_b, f_a, f_b) -> np.ndarray` returns `j_a @ f_a + j_b @ f_b`.
  - `@dataclass(frozen=True) ActuatorGeometry(candidate_id: str, coordinate_order: tuple[str, ...], p_a_ground_m: Vec3, p_b_ground_m: Vec3, length_m: float, unit_e: Vec3, transmission_m_per_rad: tuple[float, ...], dl_dq_m_per_rad: tuple[float, ...], cross_check: Check, warnings: tuple[tuple[Reason, str], ...], source: Source)`
  - `actuator_geometry(backend, candidate: Candidate, coordinates: Sequence[str], target_coordinates: Sequence[str], tol: Tolerances, pose_id: str) -> ActuatorGeometry` (`pose_id` is used in warning messages):
    - Unknown body → `BODY_NOT_FOUND`. The message lists `difflib.get_close_matches` against `backend.body_names()`, compared case-insensitively.
    - `a.body == b.body` → `SAME_BODY`.
    - `dl_dq` comes from perturbing the pose and recomputing L, independent of `point_jacobian`. Restore the pose afterwards.
    - `cross_check` is named `"transmission_vs_dLdq"` and uses the step-check tolerance.
    - `coordinates` is **every independent coordinate of the backend** (10 on the real model, 3 on PlanarFinger), not only `demand_coordinates`. This catches actuator torque on coordinates outside the scope, e.g. `mcp-dorsal` loads `MCP2_lateral` (R ≈ +0.0038 m/rad).
    - Warnings:
      - every `|R| < near_zero` → `NO_TRANSMISSION`;
      - a target with `|R| < near_zero` → `ZERO_LEVERAGE` with message `"<coord> at <pose>"`;
      - **any** non-target independent coordinate with `|R| >= near_zero` → `NON_TARGET_TORQUE` with message `"<coord> loaded; assumed held by ideal support"`.
    - `source` = `candidate.source` when that is `SYNTHETIC_FIXTURE`, else `backend.source`.

- [ ] **Step 1: Write failing tests.** Planar hand values: at q=0 the candidate is A=(0.025,0.01), B=(0.065,0.01), so L=0.04, e=(1,0,0), R=(MCP 0, PIP −0.010, DIP 0).

```python
def test_planar_geometry_and_signed_transmission():
    g = actuator_geometry(finger0, planar_candidate, COORDS3, ["PIP_flex"], Tolerances(), "p0")
    assert g.length_m == pytest.approx(0.04, abs=1e-12) and g.unit_e == pytest.approx((1, 0, 0))
    assert g.transmission_m_per_rad == pytest.approx((0.0, -0.010, 0.0), abs=1e-9)
    assert g.cross_check.outcome is Outcome.PASS

def test_endpoint_forces_equal_opposite_and_effect_equals_R_f():   # G4.4 for +1, −1, 0 N
    for f in (1.0, -1.0, 0.0):
        fa, fb = endpoint_forces(f, e); assert fa + fb == pytest.approx([0, 0, 0], abs=0)
        assert generalized_effect(ja, jb, fa, fb) == pytest.approx(transmission(ja, jb, e) * f, abs=1e-15)

def test_planar_moment_about_pip_matches():   # G4.6: (B − joint2) × F_B, z-component, = R_PIP·f
    ...

def test_coincident_endpoints_error_not_nan(): ...   # A and B at the same ground point → COINCIDENT_ENDPOINTS
def test_same_body_rejected(): ...
def test_body_name_typo_suggests(): ...               # Review Focus 3: "iphalanx1" → BODY_NOT_FOUND, "Iphalanx1" in message
def test_zero_leverage_warning(): ...                  # B placed on the PIP axis line so R_PIP ≈ 0 → ZERO_LEVERAGE
def test_non_target_torque_warning(): ...              # A on metacarpal2 → MCP R ≠ 0 → NON_TARGET_TORQUE

@pytest.mark.opensim
def test_dorsal_seeds_on_real_model(backend, first_case):   # seed values: Global Constraints
    backend.set_pose(first_case.poses[0].values_rad)
    g = actuator_geometry(backend, PIP_DORSAL, COORDS3, ["PIP_flex"], Tolerances(), "ref")
    assert g.cross_check.outcome is Outcome.PASS and g.source is Source.SYNTHETIC_FIXTURE
    assert g.transmission_m_per_rad == pytest.approx((0.0, 0.003635, 0.0), abs=2e-6)   # PIP only; dorsal → flexion lengthens
    full = actuator_geometry(backend, MCP_DORSAL, backend.independent_coordinates(), ["MCP2_flex"], Tolerances(), "ref")
    i = full.coordinate_order.index("MCP2_lateral")
    assert full.transmission_m_per_rad[i] == pytest.approx(0.0038, abs=3e-4)
    assert any(r is Reason.NON_TARGET_TORQUE and "MCP2_lateral" in m for r, m in full.warnings)
    assert g.length_m == pytest.approx(0.03569, abs=1e-4)
    for seed, idx, r in [(DIP_DORSAL, 2, 0.005441), (MCP_DORSAL, 0, 0.005933)]:
        R = actuator_geometry(backend, seed, COORDS3, [COORDS3[idx]], Tolerances(), "ref").transmission_m_per_rad
        assert R[idx] == pytest.approx(r, abs=2e-6) and all(abs(R[k]) < 1e-9 for k in range(3) if k != idx)
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_actuator.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** `actuator.py`.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: direct-actuator geometry, signed transmission and leverage diagnostics`

---

### Task 13: Single-joint force solver (G5.1–G5.5)

**Files:**
- Create: `src/griplab/core/solver1d.py`
- Test: `tests/core/test_solver1d.py`

**Interfaces:**
- Produces:
  - `@dataclass(frozen=True) ForceSolution(coordinate: str, required_assist_Nm: float | None, transmission_m_per_rad: float, force_N: float | None, direction: str | None, produced_Nm: float | None, residual_Nm: float | None, feasibility: Feasibility, reason: Reason | None, support_assumption: str)`. `direction` is `"push"`, `"pull"`, `"none"` or `None`.
  - `solve_single_joint(tau_assist: float | None, R: float, allowed_direction: str, tol: Tolerances, coordinate: str, support_assumption: str) -> ForceSolution`
- Rules, in order:
  1. `tau None` → force/produced/residual `None`, `UNASSESSED`, `ASSISTANCE_UNRESOLVED`.
  2. `|tau| <= residual_Nm` → force `0.0`, direction `"none"`, produced `0.0`, residual `tau`, `FEASIBLE`.
  3. `|R| < near_zero` → force `None`, produced `0.0`, residual `tau`, `INFEASIBLE`, `ZERO_LEVERAGE`.
  4. Otherwise `f = tau / R`, produced `R*f`, residual `tau − R*f`, and direction from the sign. If the direction is not allowed → `INFEASIBLE`, `DIRECTION_NOT_ALLOWED`, with the force still reported as the required value (never clamped). Else `FEASIBLE` for direction only; magnitude limits are Task 14's job.

- [ ] **Step 1: Write failing tests**

```python
def test_planar_pull_required():
    s = solve_single_joint(0.035, -0.010, "both", T, "PIP_flex", "ideal")
    assert s.force_N == pytest.approx(-3.5) and s.direction == "pull"
    assert s.produced_Nm == pytest.approx(0.035) and abs(s.residual_Nm) <= 1e-12

def test_push_only_cannot_pull_and_is_not_clamped():
    s = solve_single_joint(0.035, -0.010, "push", T, "PIP_flex", "ideal")
    assert s.feasibility is Feasibility.INFEASIBLE and s.reason is Reason.DIRECTION_NOT_ALLOWED and s.force_N == pytest.approx(-3.5)

def test_zero_demand_vs_zero_leverage():
    assert solve_single_joint(0.0, 0.0, "both", T, "c", "s").force_N == 0.0
    z = solve_single_joint(0.035, 1e-9, "both", T, "c", "s")
    assert z.force_N is None and z.reason is Reason.ZERO_LEVERAGE and z.residual_Nm == 0.035

def test_unresolved_assistance(): ...   # tau None → UNASSESSED, ASSISTANCE_UNRESOLVED, force None
def test_support_assumption_recorded(): ...
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_solver1d.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: single-joint actuator force solver`

---

### Task 14: Constraint and feasibility checks (G7.1–G7.5)

**Files:**
- Create: `src/griplab/core/feasibility.py`
- Test: `tests/core/test_feasibility.py`

**Interfaces:**
- Produces:
  - `check_force_limit(force_N: float | None, hw: Hardware | None) -> Check` is named `"force_limit"`:
    - force `None` → `UNASSESSED`;
    - `hw` `None`, or the relevant rating `None` → `UNASSESSED` with `LIMIT_UNKNOWN`;
    - push compares `f` with `max_push_N`; pull compares `|f|` with `max_pull_N`;
    - a value over the limit → `FAIL` with `FORCE_LIMIT_EXCEEDED`;
    - `f == 0` → `PASS`.
  - `check_length_range(length_m: float | None, hw) -> Check` is named `"length_range"`. Out of range → `FAIL`, `LENGTH_OUT_OF_RANGE`.
  - `check_stroke(lengths_m: Sequence[float], hw) -> Check` is named `"stroke"`, with value `max − min`. Fewer than 2 lengths → `NOT_APPLICABLE`, `SINGLE_POSE`. Over the limit → `FAIL`, `STROKE_EXCEEDED`.
  - `check_residual(coordinate: str, residual_Nm: float | None, tol_Nm: float) -> Check` is named `f"residual:{coordinate}"`.
  - `check_direction(sol: ForceSolution) -> Check` is named `"direction"`.
  - `UNMODELLED = ("collision", "clearance", "buckling", "bracket_strap_loads", "skin_pressure", "comfort")`
  - `unmodelled_checks() -> list[Check]`: all `UNASSESSED`, `NOT_MODELLED`.
  - `overall_feasibility(checks: Sequence[Check]) -> tuple[Feasibility, tuple[Reason, ...]]`:
    - checks whose names are in `UNMODELLED` are ignored;
    - any `FAIL` → `INFEASIBLE` with the fail reasons;
    - else any `UNASSESSED` → `UNASSESSED` with those reasons;
    - else `FEASIBLE`.

- [ ] **Step 1: Write failing tests.** `SYN` is the synthetic profile: push/pull 20 N, length 0.020–0.070 m, stroke 0.050 m.

```python
def test_synthetic_limits():
    assert check_force_limit(-3.5, SYN).outcome is Outcome.PASS
    assert check_force_limit(25.0, SYN).reason is Reason.FORCE_LIMIT_EXCEEDED
    assert check_length_range(0.04, SYN).outcome is Outcome.PASS and check_length_range(0.08, SYN).outcome is Outcome.FAIL
    assert check_stroke([0.04], SYN).outcome is Outcome.NOT_APPLICABLE
    assert check_stroke([0.03, 0.09], SYN).reason is Reason.STROKE_EXCEEDED

def test_unknown_limit_is_unassessed_never_pass():
    c = check_force_limit(1.0, replace(SYN, max_push_N=None)); assert c.outcome is Outcome.UNASSESSED

def test_one_failing_residual_blocks_feasibility():   # G7.2
    f, r = overall_feasibility([Check("force_limit", Outcome.PASS), check_residual("PIP_flex", 1e-3, 1e-6)])
    assert f is Feasibility.INFEASIBLE and Reason.RESIDUAL_EXCEEDS_TOLERANCE in r

def test_unmodelled_listed_but_do_not_block_modelled_feasibility():
    f, _ = overall_feasibility([Check("force_limit", Outcome.PASS), *unmodelled_checks()]); assert f is Feasibility.FEASIBLE
    assert {c.name for c in unmodelled_checks()} == set(UNMODELLED)
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_feasibility.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: per-criterion hardware, residual and physical-review checks`

---

### Task 15: Mounting path through the pipeline (M1 end-to-end)

**Files:**
- Modify: `src/griplab/pipeline.py`, `src/griplab/report.py` (candidate serialisation), `src/griplab/cli.py` (summary lines)
- Create: `cases/first_case_pip_synthetic.json`. It is `first_case_load_only.json` plus candidate `pip-dorsal` (values in Global Constraints, `both`, `synthetic_fixture`) plus hardware `synthetic-actuator-v0`.
- Test: extend `tests/test_pipeline.py`, `tests/test_cli.py`

**Interfaces:**
- Consumes: Tasks 12–14.
- Produces: for each pose with a demand and each candidate, a `CandidateResult` holding:
  - geometry over `backend.independent_coordinates()` (see Task 12);
  - `solution` for the single target coordinate (more than one target with `solver == "single"` → `CandidateResult.error = UNSUPPORTED_SCOPE`, message `"use solver: coupled"`);
  - `checks = [check_direction, check_force_limit, check_length_range, check_residual(target), cross_check] + unmodelled_checks()`;
  - `feasibility` from `overall_feasibility`.
  - A candidate `GripLabError` is caught per candidate.
  - A demand that is `None`/unknown gives candidates `UNASSESSED` with `LOAD_UNKNOWN` or `ASSISTANCE_UNRESOLVED`. This lets load-only results proceed while mounting is blocked, and vice versa.

- [ ] **Step 1: Write failing tests**

```python
def test_analytic_end_to_end_values():
    run = run_pipeline(load_case(Path("tests/fixtures/analytic_case.json")), PlanarFinger())
    cr = run.poses[0].candidates[0]
    assert cr.solution.force_N == pytest.approx(-3.5) and cr.geometry.length_m == pytest.approx(0.04)
    assert cr.feasibility is Feasibility.FEASIBLE
    assert {c.name: c.outcome for c in cr.checks}["collision"] is Outcome.UNASSESSED

def test_unknown_load_blocks_only_mounting():
    run = run_pipeline(analytic_case_without_load(), PlanarFinger())
    assert run.poses[0].candidates[0].feasibility is Feasibility.UNASSESSED and run.execution is Execution.COMPLETED

@pytest.mark.opensim
def test_first_case_synthetic_mount_runs_with_honest_labels(tmp_path, model_path):
    assert cli.main(["run", "cases/first_case_pip_synthetic.json", "--out", str(tmp_path), "--model", str(model_path)]) == 0
    rep = json.loads(next(tmp_path.glob("*/report.json")).read_text())
    cand = rep["poses"][0]["candidates"][0]
    assert cand["geometry"]["source"] == "synthetic_fixture" and rep["hardware_source"] == "synthetic_test_only"
    order = cand["geometry"]["coordinate_order"]; R = cand["geometry"]["transmission_m_per_rad"][order.index("PIP_flex")]
    tau = rep["poses"][0]["demand"]["assistance_Nm"][0]
    assert cand["solution"]["force_N"] == pytest.approx(tau / R, rel=1e-12)   # ≈ +14.91 N push
    assert cand["solution"]["direction"] == "push" and cand["feasibility"] == "feasible"
    # Verdict text must carry the sources: "feasible — synthetic mount, synthetic hardware"
```

- [ ] **Step 2: Run** `$PY -m pytest tests/test_pipeline.py tests/test_cli.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement** the pipeline extension and the report/CLI serialisation of candidates. The CLI summary line format is `"<pose> <candidate> <target coordinate>: <force> N (<push|pull>) — <feasibility> [<reasons>]"`.
- [ ] **Step 4: Run** the full suite `$PY -m pytest -v --require-opensim`. Expected: PASS. Record the real-model synthetic-mount force in the commit message body as an observation, not a claim.
- [ ] **Step 5: Commit** `feat: single-joint mounting analysis end-to-end`

---

### Task 16: OpenSim force-component cross-check (G6.1–G6.6)

**Files:**
- Create: `src/griplab/osim/component.py`, `docs/opensim-actuator-notes.md`
- Test: `tests/osim/test_component.py`

**Interfaces:**
- Consumes: `LoadedModel`, `Candidate`, `ActuatorGeometry`, `OpenSimBackend`.
- Produces:
  - `ACTUATOR_NAME = "griplab_actuator"`.
  - `P2P_PUSH_SIGN: int`, either `+1` or `-1`: the sign that maps a positive OpenSim control to griplab push. The Step 1 inspection test determines it, and the constant is written into the module.
  - `build_actuated_model(lm: LoadedModel, candidate: Candidate) -> tuple[Any, Any]` returns `(model, state)`:
    - copies with `osim.Model(lm.model)`;
    - sets `set_appliesForce(False)` on every existing force;
    - adds `osim.PointToPointActuator` with bodies A/B, `set_points_are_global(False)`, local points and `set_optimal_force(1.0)`;
    - raises `GripLabError(INVALID_INPUT, "duplicate actuator")` if `ACTUATOR_NAME` already exists;
    - calls `initSystem()`.
  - `component_generalized_forces(model, state, pose_rad: Mapping[str, float], control: float, coordinates: Sequence[str]) -> np.ndarray`.
    - The audit verified this approach on OpenSim 4.6. `getMultibodySystem()` returns an opaque object in Python, so `getRigidBodyForces`/`getMobilityForces` cannot be used.
    1. Set the pose and zero all speeds; `realizeVelocity`.
    2. Controls: build `Vector(model.getNumControls(), 0)`. The actuator's control index is the sum of `numControls()` over the actuators before `griplab_actuator`; it is 25 of 26 on this model. Set it, then `model.setControls(state, ctrl)` and `realizeDynamics`.
    3. `tau_u = -InverseDynamicsSolver(model).solve(state, Vector(state.getNU(), 0))`. Compute this at the requested control and at control 0, and return the difference. Any non-actuator term then cancels; gravity is zero today only because the masses are zero.
    4. Coordinate → u-index map, built once by probing: zero U, call `coord.setSpeedValue(state, 1)`, and record the index that becomes non-zero. On this model `MCP2_flex`→11, `PIP_flex`→12, `DIP_flex`→13.
  - Audit evidence on the old sheet seed (whose R_PIP = −0.018069):
    - control +1 gave τ_PIP = −0.018069 = R·(+1), so `P2P_PUSH_SIGN = +1`;
    - −1 reversed it; 0 gave exactly 0; 2.5 scaled it by 2.5;
    - the difference from finite-difference R was 1.1e-12.

    Re-establish all of this in the test on `pip-dorsal`; don't assume it.
  - G0.5 "both endpoint forces": also check that `getRecordValues(state)` of the actuator (or its `getRecordLabels`) exposes the applied force. If it does, assert the magnitude equals `|control × optimal_force|`. If not, record in the notes that only the generalized effect is cross-checked on the OpenSim side.
  - `raw_inverse_dynamics_at_control(model, state, pose_rad, control, coordinates) -> np.ndarray` returns step 3's `-InverseDynamicsSolver…` value at a single control, mapped to coordinates and not differenced. `component_generalized_forces` is this function at `control` minus this function at 0.
  - `export_preview(model, out_dir: Path, provenance: dict) -> Path` writes `preview.osim` and `PREVIEW_README.txt`. The README states: an ideal force element only; no CAD, hard stops, contact or friction; the source model hash; the candidate source.

- [ ] **Step 1: Write failing tests** (all `@pytest.mark.opensim`)

```python
def test_installed_actuator_sign_and_scaling(lm, seed_candidate, first_case):   # G6.1 / G6.3
    m, s = build_actuated_model(lm, seed_candidate)
    tau_pos = component_generalized_forces(m, s, pose, +1.0, COORDS3)
    raw_zero = raw_inverse_dynamics_at_control(m, s, pose, 0.0, COORDS3)   # raw value, not a difference → real zero check
    b = OpenSimBackend(lm); b.set_pose(pose)
    g = actuator_geometry(b, seed_candidate, COORDS3, ["PIP_flex"], Tolerances(), "ref")
    assert raw_zero == pytest.approx([0, 0, 0], abs=1e-12)
    assert tau_pos == pytest.approx(P2P_PUSH_SIGN * np.array(g.transmission_m_per_rad), abs=1e-7)
    assert component_generalized_forces(m, s, pose, 2.5, COORDS3) == pytest.approx(2.5 * tau_pos, abs=1e-9)  # control × optimal_force

def test_negative_control_reverses(...): ...           # −1 → −tau_pos (G6.4)
def test_source_model_unchanged_and_no_duplicate(...): ...   # hash unchanged; adding to an already-actuated model raises
def test_save_reload_reproduces_mapping(tmp_path, ...): ...  # printToXML → osim.Model(path) → same tau within 1e-9 (G6.5)
def test_preview_export_documents_omissions(tmp_path, ...): ...  # README contains "no CAD", "hard stops", "contact", "friction"
```

- [ ] **Step 2: Run** `$PY -m pytest tests/osim/test_component.py -v --require-opensim`. Expected: FAIL.
- [ ] **Step 3: Implement.** Start by printing `tau_pos` against `R` for the seed to fix `P2P_PUSH_SIGN`. Record the finding, the OpenSim version and the API calls used in `docs/opensim-actuator-notes.md`, including the line: "optimal_force is a scale factor, not a hardware rating or limiter; limits are enforced only by griplab.core.feasibility".
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: OpenSim PointToPointActuator cross-check and preview export`
- [ ] **CHECKPOINT CP3 (M1):** whole-branch review, fix findings, `git tag cp-3`

---

## Stage M2 — Pose sweeps and candidate comparison (Tasks 17–18)

- **Goal:** run candidates across explicit pose sets, with the load frame chosen per case (ground or body). Then:
  - aggregate peak force, length, stroke and residual;
  - flag direction flips;
  - rank only the feasible candidates;
  - check the sensitivity of the results to the pose sampling.
- **Sheet groups:** G8, and G7 for motion-wide stroke, plus the G11 tests for each.
- **Done when:**
  - both sweep cases produce complete bundles with `series.csv`;
  - the real-model `pip-dorsal` flip between 60° and 90° is reported;
  - the full suite passes.
- **Checkpoint:** CP4 after Task 18.

### Task 17: Pose sets, sweep aggregation and series (G8.1–G8.4, G8.8)

**Files:**
- Create: `src/griplab/core/sweep.py` and two sweep cases. Both are the synthetic case plus `"pose_range": {"base": "ref", "mode": "independent_grid", "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}`.
  - `cases/first_case_pip_sweep.json`: load `force_frame: "ground"`, force `[0,-1,0]`. The load is fixed in the world.
  - `cases/first_case_pip_sweep_bodyload.json`: load `force_frame: "Iphalanx3"`, force `[-1,0,0]`. This is 1 N on the finger pad pushing toward the back of the finger, and it rotates with the fingertip.
  - Michael decided on 25 Nov that the load frame is chosen per case.
- Modify: `src/griplab/core/case.py` (expand `pose_range` at parse), `src/griplab/pipeline.py` (summaries), `src/griplab/report.py` (series.csv, evaluated pose set)
- Test: `tests/core/test_sweep.py`

**Interfaces:**
- Produces:
  - `expand_pose_range(base: NamedPose, pose_range: dict) -> tuple[NamedPose, ...]`:
    - `mode` `"independent_grid"` gives the Cartesian product over the varied coordinates, inclusive of `stop` when on-step. IDs are `"grid-0001"`… in product order.
    - `mode` `"coordinated"` requires `"samples": int` and every varied coordinate to step together with `numpy.linspace`. IDs are `"path-0001"`…. With an optional `"duration_s"`, `time_s = linspace(0, duration_s, samples)`.
    - Other unvaried coordinates are copied from `base`.
    - The expanded poses are appended after the explicit ones. The report saves `{"evaluated_poses": [...], "interpretation": mode}`.
  - `@dataclass(frozen=True) CandidateSummary(candidate_id: str, n_poses: int, n_failed: int, max_push_N: float | None, max_pull_N: float | None, min_length_m: float | None, max_length_m: float | None, stroke_m: float | None, worst_residual_Nm: float | None, worst_residual_pose: str | None, direction_changes: tuple[str, ...], max_length_rate_m_per_s: float | None, speed_reason: Reason | None, checks: tuple[Check, ...], warnings: tuple[tuple[Reason, str], ...], feasibility: Feasibility, sampling_note: str)`
  - `summarise_candidate(candidate_id: str, results: Sequence[CandidateResult], pose_times: Mapping[str, float | None], mode: str, hw: Hardware | None, tol: Tolerances) -> CandidateSummary`:
    - `max_pull_N` is reported as a positive magnitude; `None` if there was no pull.
    - `stroke = max(L) − min(L)` over successful poses.
    - `direction_changes` lists the IDs of the poses where the force sign differs from the previous solved pose.
      - A "solved" pose has a non-`None` force, including infeasible-but-solved poses.
      - Poses whose direction is `"none"` (zero demand) are skipped, so they never create a spurious change.
    - Any change adds a **warning** `(FORCE_DIRECTION_CHANGE, "<pose ids>")`, not a failing check.
    - For a `"both"` candidate, a flip is allowed and only warned. A single-direction candidate already fails per pose through `check_direction`.
    - Speed:
      - a single pose → `None` with `SINGLE_POSE` (static case: not applicable, G0.6);
      - `mode == "coordinated"` and every `time_s` set → max `|ΔL/Δt|`;
      - otherwise `None` with `NOT_TIMED`.
    - Summary feasibility, in order:
      - any per-pose `INFEASIBLE` or any summary check `FAIL` → `INFEASIBLE`;
      - else any pose errored or `UNASSESSED`, or any summary check `UNASSESSED` → `UNASSESSED`;
      - else `FEASIBLE`.

      A candidate is never ranked on its successful poses alone.
    - `checks` hold the motion-wide `check_stroke` and the per-pose worst force limit.
    - `sampling_note = "discrete samples only; no continuous-motion guarantee"`.
  - `series_rows(run: RunResult) -> list[dict]` has columns `candidate_id, pose_id, pose_index, time_s, force_N, length_m, residual_Nm, status`. Failed poses get empty numeric cells and a status reason.

- [ ] **Step 1: Write failing tests**

```python
def test_grid_expansion_ids_and_inclusive_stop(): ...   # 0..90 step 5 → 19 poses, grid-0001..grid-0019, PIP 90° present
def test_coordinated_times(): ...                        # samples 5, duration 2 → time_s [0, .5, 1, 1.5, 2]

def test_aggregates_reconcile_with_records():           # G8.3
    s = summarise_candidate("c", results, times, "independent_grid", SYN, T)
    assert s.stroke_m == pytest.approx(max(Ls) - min(Ls)) and s.max_pull_N == pytest.approx(max(-f for f in fs if f < 0))

def test_failed_pose_retained_not_zero():               # G8.2
    assert s.n_failed == 1 and any(r["force_N"] == "" for r in series_rows(run))

def test_untimed_has_no_speed():                        # G8.8
    assert s.max_length_rate_m_per_s is None and s.speed_reason is Reason.NOT_TIMED

def test_direction_flip_reported():                     # Review Focus 5
    # planar finger: A on Iphalanx1 at (0.025, -0.010), B on Iphalanx2 at (0.02, -0.002).
    # Hand-checked 25 Nov: R_PIP = +0.00588 at 0°, +0.00042 at 30°, -0.00050 at 35°, -0.01021 at 90°.
    # It crosses zero near 32°, which is not a grid point. Assert the crossing inside the test
    # (R at 30° and 35° have opposite signs) before asserting the summary.
    # Use hw=None so no force limit can fail; the flip alone must then give a warning, never a failure.
    s = summarise_candidate("flip", results, times, "independent_grid", None, T)
    assert s.direction_changes and any(r is Reason.FORCE_DIRECTION_CHANGE for r, _ in s.warnings)
    assert "no continuous-motion guarantee" in s.sampling_note
    assert not any(c.outcome is Outcome.FAIL for c in s.checks) and s.feasibility is not Feasibility.INFEASIBLE

def test_summary_unassessed_if_any_pose_failed(): ...   # one errored pose + rest feasible → UNASSESSED, not FEASIBLE
def test_single_pose_speed_not_applicable(): ...         # 1 pose → speed None, SINGLE_POSE

@pytest.mark.opensim
def test_real_model_pip_dorsal_flips_between_60_and_90(tmp_path, model_path):
    # cases/first_case_pip_sweep.json on the real model: the direction_changes pose lies in PIP 65..90°
    ...

@pytest.mark.opensim
def test_body_frame_sweep_differs_from_ground_sweep(tmp_path, model_path):
    # Measured 25 Nov:
    # - body-frame sweep (force [-1,0,0] in Iphalanx3, DIP fixed): tau_PIP constant ≈ 0.054463 at every PIP grid pose
    # - ground sweep: tau_PIP varies ≈ 0.0318 … 0.0550
    # Assert body-frame tau_PIP is constant across the grid (spread ≤ 1e-9), the ground one is not (spread > 0.01),
    # and each report["load"]["force_frame"] states its frame.
    ...
```
- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_sweep.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** `sweep.py`, the case expansion, the pipeline summaries (`RunResult.summaries`) and the `series.csv` writing.
- [ ] **Step 4: Run** the full suite plus `$PY -m griplab.cli run cases/first_case_pip_sweep.json --out results/ --model "$GRIPLAB_MODEL"`. Expected: tests PASS, and the bundle has 20 poses (1 explicit + 19 grid) with `COMPLETE.json`.
- [ ] **Step 5: Commit** `feat: pose sweeps with force/length aggregation and plot-ready series`

---

### Task 18: Candidate comparison and sampling sensitivity (G8.5–G8.7)

**Files:**
- Create: `src/griplab/core/compare.py`, `src/griplab/sensitivity.py`
- Modify: `src/griplab/pipeline.py` (`RunResult.comparison`), `src/griplab/report.py`
- Test: `tests/core/test_compare.py`, `tests/test_sensitivity.py`

**Interfaces:**
- Produces:
  - `@dataclass(frozen=True) Comparison(objective: str, ranked: tuple[str, ...], ineligible: dict[str, tuple[Reason, ...]], unassessed: tuple[str, ...], label: str, rationale: str)`. `label` is always `"best among tested candidates"`.
  - `compare_candidates(summaries: Sequence[CandidateSummary], objective: str = "min_peak_force") -> Comparison`:
    - Only `FEASIBLE` candidates are ranked: by peak `max(max_push_N or 0, max_pull_N or 0)` ascending, then stroke ascending.
    - `INFEASIBLE` candidates go to `ineligible` with their reasons; `UNASSESSED` ones to `unassessed`. Neither group is ranked.
    - Objectives other than `min_peak_force` → `GripLabError(INVALID_INPUT)`.
  - `refine_pose_range(pose_range: dict, factor: int) -> dict` divides every `step` by `factor`, or multiplies `samples` by `factor` for coordinated ranges.
  - `compare_runs(coarse: RunResult, fine: RunResult) -> dict[str, dict]` gives, per candidate, `{peak_force_change_N, stroke_change_m, new_direction_change_poses, new_zero_leverage_poses}`.

- [ ] **Step 1: Write failing tests**

```python
def test_unassessed_never_ranked_as_winner():
    c = compare_candidates([feasible(peak=5), unassessed(peak=1), infeasible(peak=0.5)])
    assert c.ranked == ("feasible",) and c.unassessed == ("unassessed",) and "infeasible" in c.ineligible
    assert c.label == "best among tested candidates"

def test_tiebreak_on_stroke(): ...
def test_refine_halves_step(): ...    # step 5 → 2.5
def test_sensitivity_detects_missed_peak(): ...   # analytic, Task 17 flip fixture: |f| = tau/|R| peaks sharply near the ~32° zero crossing, so step 5 → 2.5 must change peak_force_change_N (> 0)
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_compare.py tests/test_sensitivity.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement.** In the report, `comparison.rationale` names the objective, the eligibility rule and the unresolved physical checks.
- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: Commit** `feat: feasibility-filtered candidate comparison and sampling sensitivity`
- [ ] **CHECKPOINT CP4 (M2):** whole-branch review, fix findings, `git tag cp-4`

---

## Stage M3 — Coupled multi-joint solver (Task 19)

- **Goal:** solve several target joints with several actuators at once.
  - Use bounded forces.
  - Use exact L1 where possible; otherwise label the result `approximate` and show every residual.
  - Report the support torque and the unassigned demand.
- **Sheet groups:** G9, plus the G11 tests.
- **Done when:**
  - the three dorsal seeds on the real model solve `exact`, with each force ≈ tau_assist/R on its own joint;
  - the under-, over- and rank-deficient cases are diagnosed;
  - the full suite passes.
- **Checkpoint:** none of its own. CP5 at the end covers it.

### Task 19: Multi-joint / multi-actuator solver (G9.1–G9.6)

**Files:**
- Create: `src/griplab/core/multijoint.py`, `cases/first_case_coupled_synthetic.json` (see the real-model test below)
- Modify: `src/griplab/pipeline.py` (`scope.solver == "coupled"` → `PoseResult.coupled`), `src/griplab/report.py`
- Test: `tests/core/test_multijoint.py`

**Interfaces:**
- Consumes: `ActuatorGeometry`, `Hardware`, `Candidate`, `Tolerances`.
- Produces:
  - `transmission_matrix(geometries: Sequence[ActuatorGeometry], coordinates: Sequence[str]) -> np.ndarray` has shape `(len(coordinates), len(geometries))`; rows are coordinates and columns are actuators.
  - `force_bounds(candidate: Candidate, hw: Hardware | None) -> tuple[float, float]`. Use `inf if rating is None else rating`, never `rating or inf`: a real 0 N rating is a limit, not "unlimited".
    - push → `(0, max_push)`;
    - pull → `(-max_pull, 0)`;
    - both → `(-max_pull, max_push)`.
  - `@dataclass(frozen=True) CoupledSolution(pose_id: str, coordinate_order: tuple[str, ...], actuator_ids: tuple[str, ...], matrix_m_per_rad: tuple[tuple[float, ...], ...], rank: int, status: str, forces_N: tuple[float | None, ...], produced_Nm: tuple[float | None, ...], residual_Nm: tuple[float | None, ...], support_torque_Nm: dict[str, float | None], unassigned_demand_Nm: dict[str, float | None], objective: str, diagnostics: tuple[Reason, ...], checks: tuple[Check, ...], feasibility: Feasibility)`.
    - `status` is `"exact"`, `"approximate"` or `"unassessed"`.
    - `support_torque_Nm` = actuator torque `R_nontarget · f` on **every** non-target independent coordinate of the backend, including those outside `demand_coordinates` (e.g. `MCP2_lateral`). The ideal supports absorb it (G9.5).
    - `unassigned_demand_Nm` = `(1 − assist_fraction)·(hold − human)` per row.
  - `solve_coupled(pose_id: str, R: np.ndarray, tau_assist: Sequence[float | None], bounds: Sequence[tuple[float, float]], coordinate_order, actuator_ids, tol: Tolerances) -> CoupledSolution`: the core solve. `checks` is empty here, and `feasibility` comes from the status only.
  - `evaluate_coupled(sol: CoupledSolution, geometries: Sequence[ActuatorGeometry], candidates, hw, tol, R_nontarget: np.ndarray, nontarget_coords, unassigned: dict) -> CoupledSolution`. It fills the checks for every actuator: direction, `check_force_limit`, `check_length_range` and `cross_check`, plus `check_residual` for every row. It fills `support_torque_Nm` and `unassigned_demand_Nm`. Then `feasibility = overall_feasibility(checks)`, except that `approximate` is always `INFEASIBLE`. This applies the same anti-goal as the single-joint path.

Algorithm (not determined by the signatures):

```
if any tau is None → status "unassessed", forces None, diagnostics (ASSISTANCE_UNRESOLVED,)
rank = matrix_rank(R, tol=near_zero_R); n_rows, n_act = R.shape
diagnostics: UNDER_ACTUATED if n_act < n_rows; OVER_ACTUATED if n_act > n_rows;
             RANK_DEFICIENT if rank < min(n_rows, n_act); NON_UNIQUE if rank < n_act
fixed actuators (lb == ub): fix f at that value, subtract R[:, j]·f from tau, drop the column; re-insert afterwards
L1 exact attempt: variables [f (n), t (n)]; minimise sum(t); s.t. R f = tau, f − t ≤ 0, −f − t ≤ 0, f within bounds, t ≥ 0
    (scipy.optimize.linprog, method="highs")
if success and max|R f − tau| ≤ residual_Nm → status "exact", objective "min_total_force_L1"
else lsq_linear(R, tau, bounds=(lo, hi), method="bvls") → status "approximate", diagnostics += (APPROXIMATE_ONLY,),
    objective "bounded_least_squares"; residuals reported per row (never hidden)
```

- [ ] **Step 1: Write failing tests**

```python
def test_diagonal_exact_unique(): ...   # R=diag(-0.01,-0.008), tau=(0.035,0.01) → f=(-3.5,-1.25), status exact, residual ≤1e-9

def test_one_actuator_two_joints_is_approximate_with_residuals():
    s = solve_coupled("p", np.array([[-0.01], [-0.005]]), [0.035, 0.0], [(-20, 20)], C2, ("a",), T)
    assert s.status == "approximate" and Reason.APPROXIMATE_ONLY in s.diagnostics and max(map(abs, s.residual_Nm)) > 1e-6
    assert Reason.UNDER_ACTUATED in s.diagnostics and s.feasibility is Feasibility.INFEASIBLE

def test_bounds_respected_push_only_needing_pull(): ...  # bounds (0,20) with R<0, tau>0 → approximate, abs(f) <= 1e-12, residual = tau
def test_over_actuated_non_unique_uses_l1(): ...         # 3 actuators, 2 coords, full row rank 2 → OVER_ACTUATED + NON_UNIQUE (not RANK_DEFICIENT); objective min_total_force_L1; sum|f| <= a known alternative exact solution
def test_rank_deficient_parallel_columns(): ...          # 2 actuators, 2 coords, parallel columns → RANK_DEFICIENT + NON_UNIQUE
def test_unresolved_demand_not_solved(): ...            # tau (0.035, None) → status unassessed
def test_zero_rating_is_a_limit_not_unlimited(): ...    # max_push 0.0 → bounds (… , 0.0), not inf
def test_fixed_actuator_lb_equals_ub(): ...             # bounds (0,0) → solved without lsq_linear error, f == 0 exactly
def test_unknown_limits_exact_is_unassessed_not_feasible(): ...   # evaluate_coupled with hw None → UNASSESSED
def test_coupled_length_out_of_range_is_infeasible(): ...         # exact solve, but one actuator L > max_length → INFEASIBLE
def test_support_torque_and_unassigned_demand_reported(): ...     # assist_fraction 0.5 → unassigned = 0.5·hold; nonzero R_nontarget·f appears in support_torque_Nm
def test_never_max_of_per_joint(): ...                  # coupled case where per-joint max force ≠ coupled solution; assert coupled residual ≤ tol and forces differ from the per-joint max

def test_pipeline_coupled_planar():   # G9.6: coordinates PIP, DIP from the analytic backend, two candidates spanning PIP and DIP
    run = run_pipeline(coupled_analytic_case(), PlanarFinger()); assert run.poses[0].coupled.status == "exact"

@pytest.mark.opensim
def test_pipeline_coupled_real_model_three_dorsal_seeds(model_path):
    # cases/first_case_coupled_synthetic.json: first-case pose and load; demand = targets = MCP2_flex/PIP_flex/DIP_flex;
    # human_contribution_Nm = {MCP2_flex: 0, PIP_flex: 0, DIP_flex: 0} (all three, else status is "unassessed");
    # solver "coupled"; candidates mcp-dorsal/pip-dorsal/dip-dorsal; hardware synthetic-actuator-v0.
    # Expect status exact; forces ≈ (12.45, 14.91, 4.23) N (each = tau_assist/R on its own joint, rel 1e-6);
    # support_torque_Nm["MCP2_lateral"] ≠ 0 (mcp-dorsal loads it) and is reported.
    ...
```

- [ ] **Step 2: Run** `$PY -m pytest tests/core/test_multijoint.py -v`. Expected: FAIL.
- [ ] **Step 3: Implement** `multijoint.py` and the coupled pipeline branch:
  1. compute geometry per candidate over **all** of the backend's independent coordinates;
  2. rows = `target_coordinates`; the remaining columns give `R_nontarget`;
  3. `transmission_matrix` → `solve_coupled` → `evaluate_coupled`.
- [ ] **Step 4: Run** the full suite `$PY -m pytest -v --require-opensim`. Expected: PASS.
- [ ] **Step 5: Commit** `feat: bounded coupled multi-joint multi-actuator solver with explicit residuals`

---

## Stage V — Verification and handover (Task 20)

- **Goal:** produce the evidence pack:
  - a sensitivity report from real runs;
  - reproduction steps for a second machine;
  - the physical-review checklist and the bench protocol;
  - traceability for every sheet item.
- **Sheet groups:** G11.
- **Done when:**
  - every doc exists;
  - the full suite passes with `--require-opensim` and 0 skipped;
  - the counts are recorded in `README.md`.
- **Checkpoint:** CP5, the final whole-repo review.
- **After this, Michael does:** G11.6 (second machine), G11.7 (physical review) and G11.8 (bench).

### Task 20: Verification and reproducibility pack (G11.1–G11.8)

**Files:**
- Create:
  - `scripts/sensitivity_report.py`, a thin wrapper. The logic is `griplab.sensitivity.run_report(backend: str, out: Path, model: Path | None = None) -> None`, which the test imports.
  - `docs/reports/sensitivity-2026-11-25.md` (generated)
  - `docs/reproduce.md`, `docs/physical-review-checklist.md`, `docs/bench-protocol.md`, `docs/traceability.md`
- Modify: `README.md`
- Test: `tests/test_sensitivity_report.py`

**Interfaces:**
- Consumes: the CLI, `run_pipeline`, `compare_runs`, `OpenSimBackend`, `PlanarFinger`.
- Produces: `scripts/sensitivity_report.py --model PATH --out docs/reports/sensitivity-<date>.md`. It writes two clearly separated sections:
  - **Numerical:**
    - derivative step ∈ {1e-4, 1e-5, 5e-6, 1e-6, 1e-7} rad, applied to the first-case PIP holding torque and to R;
    - pose-sampling refinement ×2 and ×4 on the sweep case;
    - residual tolerance ∈ {1e-8, 1e-6, 1e-4} N·m and near-zero-R threshold ∈ {1e-8, 1e-6, 1e-4} m/rad, showing which verdicts change (G0.3 threshold sensitivity).
  - **Physical-assumption:** attachment points ±1 mm along each local axis; load magnitude ×0.5 and ×2; load direction rotated ±10° about ground z; contact point ±1 mm.

  Each row gives the input, the output, the change and the relative change. Every number comes from a real run.

- [ ] **Step 1: Write the failing test**

```python
def test_sensitivity_report_analytic_sections(tmp_path):
    out = tmp_path / "s.md"; run_report(backend="analytic", out=out)
    text = out.read_text()
    assert "## Numerical sensitivity" in text and "## Physical-assumption sensitivity" in text
    assert "nan" not in text.lower()
```

- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement** the script. Then run it for real with `--model`, and commit the generated report.
- [ ] **Step 4: Write the docs:**
  - `reproduce.md` (G11.6): a step-by-step for a second Windows machine. It covers building the env from `env/griplab-win-64.lock.txt`, `pip install -e .`, `griplab smoke`, `pytest --require-opensim`, and `griplab run cases/first_case_load_only.json`. It names what to compare (test counts, reference check pass, `input_sha256`, the torques) and where to record a discrepancy.
  - `physical-review-checklist.md` (G11.7): contact location on `Iphalanx3`, independent moment balance by hand, attachment plausibility on real anatomy, the support assumptions, and the six unmodelled checks. Each item has a blank result field.
  - `bench-protocol.md` (G11.8): fixture, known loads/geometry, measured force/torque vs predicted, discrepancy investigation. It is explicitly *not approval for powered wearer testing*.
  - `traceability.md`: one row per sheet item G0.1–G11.8, giving the task, the files and the test names. Items needing a human are marked `human`.
- [ ] **Step 5: Run** the full suite `$PY -m pytest -v --require-opensim`. Expected: all PASS, 0 skipped. Paste the counts into `README.md` under "Last verified" with the date and the OpenSim version.
- [ ] **Step 6: Commit** `docs: sensitivity report, reproduction, physical-review and bench protocols, traceability`
- [ ] **CHECKPOINT CP5 (final):** whole-branch review of `cp-4..HEAD` plus a skim of the whole repo, fix findings, `git tag cp-5`

---

## Sheet coverage

| Sheet group | Task(s) |
|---|---|
| G0.1 scope | 3 (case file), 5 (assumptions in output) |
| G0.2 actuator assumptions | 3, 12, 15 (synthetic seeds labelled); real mapping = Michael |
| G0.3 required fields and defaults | 3 |
| G0.4 units and frames | 2, 4, 8 |
| G0.5 signs | 12, 13, 16 |
| G0.6 states | 2, 10, 11, 14 |
| G0.7 result fields | 10 |
| G1.1–G1.6 | 1, 6, 7 |
| G2.1–G2.6 | 4, 8 (G2.5 locked/dependent rules in the Task 4 contract) |
| G3.1–G3.6 | 4, 5, 9 |
| G4.1–G4.7 | 12 |
| G5.1–G5.5 | 13 |
| G6.1–G6.6 | 16 |
| G7.1–G7.5 | 14, 17 |
| G8.1–G8.8 | 17, 18 (G8.7 is manual candidates only, labelled) |
| G9.1–G9.6 | 19 |
| G10.1–G10.7 | 10, 11 |
| G11.1–G11.5 | every task's tests, 9, 20 (G11.4 assembly mismatch: Task 8) |
| G11.6–G11.8 | 20 (documents); execution = Michael |
