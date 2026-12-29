# Architecture

Rules live in `AGENTS.md`. This is the map: what runs in which order, and where code belongs.

## Pipeline

```
validate -> load model -> verify pose -> demand -> A/B geometry -> solve -> limits -> compare & bundle
```

| Stage | What it answers | Where |
|---|---|---|
| 1. validate | Is the case file well formed? | `core/case.py`, `core/sweep.py` (`expand_pose_range`), `pipeline.preflight` |
| 2. load model | Is this the expected model and OpenSim? | `osim/model.py`, or `core/analytic.py` with `--backend analytic` |
| 3. verify pose | Did the model really take this pose? | `set_pose` in `osim/backend.py`; `core/kinematics.verify_readback` |
| 4. demand | What torque holds the load, and how much should we assist? | `core/demand.py` |
| 5. A/B geometry | How long is the actuator, and how much leverage has it? | `core/actuator.py` |
| 6. solve | What force gives that torque? | `core/solver1d.py`; `core/multijoint.py` when coupled |
| 7. limits | Is each known limit met? | `core/feasibility.py`; stroke and speed over a sweep in `core/sweep.py` |
| 8. compare & bundle | Which tested candidate is best, and what is the evidence? | `core/compare.py`, `report.py` |

`cli.py` loads the case and the model, then `pipeline.run_pipeline` runs stages 3-7 for each pose
and the comparison after the last pose. `report.build_report` and `write_bundle` save the result.
After stage 4, a pose that matches the first case is also checked against the preserved reference
(`reference.py`). A coupled run solves its candidates as one set, so it is never ranked.

## Layers

| Layer | Holds | Must not import |
|---|---|---|
| `src/griplab/core/` | Pure NumPy/SciPy maths, no file output | `opensim`, `griplab.osim`, `griplab.cli`, `griplab.pipeline`, `griplab.report`, `griplab.reference`, `griplab.sensitivity`, `griplab.doctor` |
| `src/griplab/osim/` | Everything that touches OpenSim; `opensim` is imported lazily | - |
| `src/griplab/results.py` | Plain run-record dataclasses | `opensim`, `griplab.osim`, `griplab.cli`, `griplab.pipeline`, `griplab.report`, `griplab.reference`, `griplab.sensitivity`, `griplab.doctor` |
| `src/griplab/pipeline.py` | Runs the stages through the backend protocol in `core/backend.py` | `opensim`, `griplab.osim` |
| `src/griplab/{reference,report}.py` | Reference check, result bundle | `opensim`, `griplab.osim` |
| `src/griplab/sensitivity.py` | Sensitivity report | `opensim` directly; `griplab.osim` at module level |
| `src/griplab/cli.py` | Arguments, head line, exit codes | `opensim` directly; `griplab.osim` at module level |

`lint-imports` (contracts in `pyproject.toml`) enforces this table, also through other modules except
where it says directly. It cannot tell module level from a function body:
`tests/test_import_contracts.py` imports `cli.py` and `sensitivity.py` in fresh processes to check that.

`core/compare.py` and `core/sweep.py` do import the run records from `griplab.results`. That is
existing code, kept as it is; do not add more imports from `core` to the modules above it.

## Reuse these helpers

- `core/parsing.py`: `obj`, `num`, `convert`, `check_unit`, `as_float`, `as_vec3`. One strictness
  and one error style for every input field. `as_float` also turns `-0.0` into `0.0`.
- `core/units.py`: `to_rad`, `to_m`, `to_m_per_s`. Convert once, when the case is parsed.
- `core/hashing.py`: `normalise_sha256`.
- `core/states.py`: `Execution`, `Outcome`, `Feasibility`, `Source`, `Reason`, `Check`, `GripLabError`.
- `core/backend.py`: `unknown_name_error`, `vec3_arg`, `RANGE_SLACK_RAD`.
- `results.POST_PROCESSING_STEPS`: the steps whose failure means exit 7.
- `reference.refuse_protected_output`: call it before writing to a path the user chose.
- `scripts/sandbox_env.py`: machine paths, state folder, PC-wide lock, atomic file write.

## Exit codes of `griplab run`

| Code | Meaning |
|---|---|
| 0 | Completed. Infeasible candidates and single failed candidates still exit 0. |
| 1 | Execution failed (including every pose failing) |
| 2 | Invalid input, or the output already exists |
| 3 / 4 | Model hash mismatch / OpenSim version mismatch |
| 5 | Partial: at least one pose failed |
| 6 | The preserved-reference check failed |
| 7 | Summaries, comparison or coupled motion checks were not made |

When several apply to a completed or failed run: `1 > 6 > 5 > 7 > 0`.

## Protected and high-risk paths

Do not edit without Michael's explicit say-so:

- `reference/first-case/**`: original evidence, immutable
- `tests/protected/**`, `tests/golden/**` (`tests/golden/` does not exist yet)
- `.github/workflows/**`

Physics that decides the answer. Changes always need a spec and a full `--require-opensim` run:

- `src/griplab/core/{solver1d,multijoint,demand,kinematics}.py`
- `src/griplab/osim/**`

Files that define the checks. Even a small change needs a spec:

- `scripts/ci_anti_slop.py`, `.github/scripts/**`, `pyproject.toml`, `tests/conftest.py`
- `scripts/worktree_setup.{py,ps1,sh}`, `scripts/sandbox_{env,run}.py`

## Checks around the code

- **Local scripts (`scripts/`, standard library only).** `worktree_setup.py` (with `.ps1` and `.sh`
  wrappers) prepares a worktree. `sandbox_run.py` runs shipped cases and writes
  `.sandbox/artifacts/metrics.json`; it exits 0 passed, 1 failed, 75 deferred (busy or low memory),
  124 timed out, 125 over the size limit. `ci_anti_slop.py` checks a PR's spec and diff.
- **Machine paths** come from `GRIPLAB_PYTHON` and `GRIPLAB_MODEL`, else from `paths.json` in the
  state folder (`repo_envs.exoskeleton-simulation` with `python` and `model`).
  `ORCA_AI_OS_STATE_DIR` moves that folder. Never write such a path in Git.
- **CI (`ci.yml`)**: the test matrix (Ubuntu and Windows), `gitleaks`, `ci-quality`, `anti-slop`.
  `sandbox-check.yml` is the longer cloud run for `sandbox/**` branches.
- **Coverage gate.** `src/griplab/osim/` is left out, because CI cannot run it. Its gate is the local
  `--require-opensim` run.
- **Types.** pyright is strict. Older `src/griplab` files have a named relaxation; files on the
  `strict` list do not, and every new module must join that list. `typings/opensim` is a stub so CI, which has no OpenSim, checks the same way.
