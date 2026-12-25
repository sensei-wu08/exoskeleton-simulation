# griplab: instructions for AI agents

## What this repo is

`griplab` is a calculator for a linear actuator that assists a finger. It handles static, external loads only. It takes a hand pose, an external load and the actuator's two attachment points. It returns:

- the axial force the actuator must supply;
- the residual torque the actuator cannot supply;
- a pass, fail or unassessed result for each limit;
- a comparison of the tested candidates across poses.

It uses the OpenSim `Wrist_Model`.

It is **not** a validated simulation, a motor selection or a safety result. Nothing here approves powered testing on a person.

Read before working:

1. `docs/superpowers/specs/2026-11-25-griplab-design.md`: intent, conventions and decisions.
2. `docs/superpowers/plans/2026-11-25-griplab-backend.md`: tasks, interfaces and review checkpoints.
3. `docs/superpowers/plans/2026-11-25-execution-schedule.md`: how the work splits into sessions (S0–S8), and the start and stop rules for each session.
4. `docs/PROGRESS.md` (created in Task 1): where the last session stopped and what comes next. Read it first when resuming.

Items 1–3 are local-only: `docs/superpowers/` is git-ignored and absent from a fresh clone. The tracked rules in this file are complete without them.

**Status (2026-11-26):** Plan Tasks 1–20 are done (checkpoints `cp-1` to `cp-5`; M0–M3 plus the verification pack). What remains needs a person: the real attachment mapping (G0.2), the second-machine run (`docs/reproduce.md`), the physical review (`docs/physical-review-checklist.md`) and the bench check (`docs/bench-protocol.md`). `docs/PROGRESS.md` is the live record.

`CLAUDE.md` and `AGENTS.md` already exist and satisfy plan Task 1 Step 3. Do not recreate or overwrite `CLAUDE.md`. Add new rules to `AGENTS.md`.

## Pipeline

```
validate inputs → load model → verify pose → holding/assistance torque
→ A/B geometry and transmission → required force/residual → limits
→ pose/candidate comparison → save evidence
```

`griplab.cli run` runs the stages in this order:

1. `load_case`
2. `load_model` + `OpenSimBackend` (or `PlanarFinger` with `--backend analytic`)
3. `run_pipeline(case, backend)`: pose → demand → geometry → solve → checks → summaries/comparison
4. `build_report` + `write_bundle`

Keep each stage in its own module. Do not merge stages.

## Layout

- `src/griplab/core/`: pure NumPy/SciPy maths. It must never import `opensim`. `core/parsing.py` holds the field parsers shared by `case.py` and `sweep.py`.
- `src/griplab/osim/`: everything that touches OpenSim.
- `src/griplab/pipeline.py`, `results.py`, `reference.py`, `report.py`, `cli.py`, `sensitivity.py`: orchestration, the run-record dataclasses (`results.py`), the check against the preserved first-case reference (`reference.py`), result bundles, the command line, the coarse-versus-fine sampling check and the sensitivity report (`run_report`).
- `scripts/sensitivity_report.py`: thin command-line wrapper around `sensitivity.run_report`; it writes `docs/reports/sensitivity-<date>.md`.
- `reference/first-case/`: preserved original evidence. **Immutable.**
- `cases/`: input case files (`griplab-case/0.1`).
- `env/`: pinned conda lockfiles.
- `tests/core/`, `tests/osim/`, `tests/test_*.py` (pipeline, report, CLI, reference), `tests/fixtures/`. Any test that needs OpenSim or the model carries `@pytest.mark.opensim`, whatever folder it is in. `tests/conftest.py` applies the skip/`--require-opensim` rule to every marked test, so a marked test skips cleanly even when it does not use the `model_path` fixture.

## Commands

Tests use paths relative to the repo root, and sessions may start in the parent folder. Shell state does not persist between tool calls, so start every command with all four of these lines:

```
cd "C:/Users/michael/Michael Doc/All Coding/Claude code/Prosthetics_research/griplab"
PY=C:/Users/michael/miniforge3/envs/griplab/python.exe
export PYTHONPATH=src
export GRIPLAB_MODEL="C:/Users/michael/Michael Doc/All Coding/Claude code/Prosthetics_research/Simulation - prosthetics y1/wrist.osim"

$PY -m pytest -v                       # all tests; OpenSim tests skip if model/opensim missing
$PY -m pytest -v --require-opensim     # skips become failures: use this before claiming done
$PY -m griplab.cli smoke "$GRIPLAB_MODEL"
$PY -m griplab.cli run cases/first_case_load_only.json --out results/ --model "$GRIPLAB_MODEL"
$PY -m griplab.cli run tests/fixtures/analytic_case.json --out results/ --backend analytic   # no model needed
```

- Run every command from the branch's own checkout or worktree. The `cd` line above is the main checkout; in a git worktree, `cd` to that worktree's root instead. `export PYTHONPATH=src` is what makes Python import that checkout's code: the `griplab` env's editable install points at the main checkout's `src/`, so without it a worktree's tests silently run the main checkout's code. Check with `$PY -c "import griplab; print(griplab.__file__)"`; the path must be inside the checkout you are working in.
- The model path is chosen in this order: the `--model` flag, then the case's `model.path`, then `GRIPLAB_MODEL`.
- `cli.py` must keep its `if __name__ == "__main__": sys.exit(entry())` guard so that `-m griplab.cli` works. `entry()` sets UTF-8 output streams, then calls `main()`; the `griplab` console script also points at `entry`.

## Conventions (do not change without Michael's approval)

- **Units.** Input is in deg (or rad), N, N·m and m. Hardware lengths may be in mm. Each case field carries its own unit. Internally use rad, m, N and N·m. Convert once, at parse time, and keep the source values in the snapshot.
- **Frames.** The external force is expressed in `ground` or in a named body frame, chosen per case. Contact points and attachment points are local to their bodies. On this model each phalanx runs along local −y, and dorsal is local −x. Points are transformed with translation; vectors are only rotated.
- **Signs.** Positive force is push. `e` is the unit vector from A to B.
  - `F_A = -f e`, `F_B = +f e`
  - `R = (J_B − J_A)·e`, `tau_act = R f`
  - `tau_hold = -Jᵀ F`, `residual = tau_assist − tau_act`
  - In code, `J` has shape `(n_coords, 3)`. So `tau_hold` is `-J @ F` and `R` is `(j_b - j_a) @ e`.

  The torque sign follows the named model coordinate.
- **States.**
  - execution: `not_run | running | completed | failed`
  - check: `pass | fail | unassessed | not_applicable`
  - feasibility: `unassessed | feasible | infeasible | not_applicable`
  - source: `computed | reference | synthetic_fixture`
- **Default tolerances.** Approved as final by Michael on 2026-11-26. Each can be overridden per case under `tolerances`. Never hard-code them at the call site.
  - derivative steps: 1e-5 and 5e-6 rad
  - step check: `|Δτ| ≤ 1e-6 + 1e-4·|τ|`
  - residual: 1e-6 N·m
  - minimum separation: 1e-6 m
  - near-zero R: 1e-6 m/rad

## Hard rules

1. **Unknown is `null` with a reason, never `0`.** A real zero stays `0`. NaN and Infinity never reach the output.
2. **Labels are honest.**
   - Reference numbers stay `reference`.
   - Results from the analytic backend and from placeholder mounts stay `synthetic_fixture`.
   - The placeholder hardware profile `synthetic-actuator-v0` has `hardware_source: synthetic_test_only`.
   - Never present any of these as `computed`.
   - Placeholder attachment points (`mcp-dorsal`, `pip-dorsal` and `dip-dorsal`) stay labelled as placeholders until real mounting data (G0.2) exists.
3. **Never clamp and succeed.**
   - Single joint: a force over a limit, or in the wrong direction, is reported at its required value as `infeasible`.
   - Coupled (G9): a result is `exact` only when every row is met within `residual_Nm` on the true matrix with every actuator inside its bounds, by the equality program, the banded program or fixed forces; the bounded least-squares fallback is always `approximate` and `infeasible`.
4. **Unknown limits are `unassessed`, never `pass`.** Feasibility covers modelled checks only. `physical_validation` is always `unassessed`.
5. **Never treat a dependent coordinate as independent.** Never default an omitted pose coordinate to 0.
6. **Never modify `reference/` or the source model file.** Never commit `.osim` or `.vtp` files. `results/` is scratch output from runs: keep it in `.gitignore` (Task 1) and never commit it.
7. **Do not invent results.** That includes attachment points, hardware ratings, run IDs, timestamps and test output. If something is unknown, say so.

## Working rules

- Write the test first, and make sure it fails for the right reason. Every change ships with tests that pass.
- Before claiming done, run with `--require-opensim` and report the real pass, skip and fail counts. Any skipped OpenSim test means "not verified on the real model".
- Report any check that was not run as not run.
- Compare finite-difference/solver values in tests with ≥1e-9 tolerance; exact checks only for exact arithmetic (see `docs/reproducibility-notes.md`, "CI versus local versions").
- Stop at each review checkpoint (tags `cp-1`…`cp-5`).
  - Dispatch a fresh reviewer on the most capable model. Give it only the spec, the plan and `git diff <previous cp tag>..HEAD`. Never give it your own reports.
  - Continue once every finding is fixed or Michael waives it.
  - Rerun the tests with `--require-opensim`, then run `git tag cp-<n>`.
- Commit with a `feat:`, `fix:`, `test:`, `docs:`, `chore:` or `refactor:` prefix.
- **What may be pushed** (Michael, 2026-11-26). Under the pull-request rule below, pushing a work branch, opening a PR against `main` and merging it once CI is green are standing permission. These still need Michael's explicit say-so:
  - pushing to `main` directly;
  - force-pushing or rewriting published history;
  - adding a remote;
  - deleting or retagging published tags;
  - changing repository settings.

  This supersedes the plan's "local git only; never push" global constraint.
- **Every change lands through a pull request** (Michael, 2026-11-26). Work on a branch, push the branch, open a PR against `main`, and merge only when every CI check is green. Never push to `main` directly, and never merge a red or pending PR. CI (`.github/workflows/ci.yml`) runs the suite without OpenSim, so the OpenSim tests skip there; the local `--require-opensim` run stays the real-model gate. Report both results.
- Creating the `griplab` conda env (about 300 MB) needs Michael's go-ahead first.
- Do not install packages into any environment other than `griplab`. Leave `exo-opensim` untouched.
- The old repo (`../Simulation - prosthetics y1/Exoskeleton-OpenSim-Project`) is read-only. Only use `git -C <old> show` on it.
- The load frame is chosen per case, which Michael decided on 25 Nov. `load.force_frame` is either `"ground"` (fixed in the world) or a body name (rotates with that body). Never assume one when a case doesn't say. Every report states which frame it used.
- A run where any pose failed exits with code 5 (`partial`). Never report it as a clean success.
- A completed run whose preserved-reference check fails exits with code 6 (reference mismatch). Never report it as a clean success.
- A completed run whose summaries or candidate comparison were not made exits with code 7 (post-processing errors; Michael, 2026-11-26). Precedence 1 > 6 > 5 > 7 > 0. Never report it as a clean success.
  - Added 2026-11-28: a coupled sweep whose motion checks (`stroke:<id>` and `speed:<id>`) were not made also exits with code 7, by the same rule.
- Keep it small. Do not add a UI, an HTTP server, dynamics, speed calculations without time data, or automatic candidate search unless Michael asks.

## Agent context (Orca)

- `context/GOAL.md`: the outcome, measurable targets and what looks wrong. `context/STATE.md`: short live status.
- `context/ARCHITECTURE.md`: stages, layers, helpers to reuse and protected paths. Specs go in `context/specs/<slug>.md`.
- `scripts/worktree_setup.py` prepares a new worktree; `scripts/sandbox_run.py` runs the shipped cases into `.sandbox/`.
