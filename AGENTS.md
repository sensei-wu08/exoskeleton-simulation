# griplab: instructions for AI agents

`griplab` calculates the force a linear actuator must supply to assist a finger under a static, external load, using the OpenSim `Wrist_Model`. It is **not** a validated simulation, a motor selection or a safety result. Nothing here approves powered testing on a person.

## Read first

- `docs/PROGRESS.md`: the live record. Read it first when resuming.
- `context/GOAL.md` (targets, what looks wrong), `context/STATE.md` (short status, what needs a person).
- `context/ARCHITECTURE.md`: stages, layers, helpers to reuse, exit codes, protected paths. Specs go in `context/specs/<slug>.md`.
- The design spec and plan are local-only (see `.gitignore`); the tracked rules here are complete without them.
- Add new project rules here. Do not overwrite `CLAUDE.md`.
- `scripts/worktree_setup.py` prepares a new worktree; `scripts/sandbox_run.py` runs the shipped cases into `.sandbox/`.

## Commands

Sessions may start in the parent folder and shell state does not persist between tool calls, so start every command with all four of these lines:

```
cd "<path-to-repo-or-worktree>"
PY="<path-to-griplab-python>"
export PYTHONPATH=src
export GRIPLAB_MODEL="<path-to-wrist.osim>"

$PY -m pytest -v                       # all tests; OpenSim tests skip if model/opensim missing
$PY -m pytest -v --require-opensim     # skips become failures: use this before claiming done
$PY -m pytest -q --require-opensim -n 8 --dist loadgroup   # the same check in parallel (needs pytest-xdist); never plain -n
$PY -m griplab.cli smoke "$GRIPLAB_MODEL"
$PY -m griplab.cli run cases/first_case_load_only.json --out results/ --model "$GRIPLAB_MODEL"
$PY -m griplab.cli run tests/fixtures/analytic_case.json --out results/ --backend analytic   # no model needed
```

- Use your own checkout, with the Python and model paths from `.env.sandbox` or your machine environment. An editable install may point at another checkout's `src/`: check that `$PY -c "import griplab; print(griplab.__file__)"` is inside yours.
- Model path precedence: `--model`, then the case's `model.path`, then `GRIPLAB_MODEL`.

## Conventions (do not change without Michael's approval)

- **Units.** Internally rad, m, N and N·m. Convert once, at parse time, and keep the source values in the snapshot.
- **Frames.** `load.force_frame` is `"ground"` (fixed in the world) or a body name (rotates with that body). Never assume one; every report states which it used. Contact and attachment points are local to their bodies. Each phalanx runs along local −y; dorsal is local −x. Points are transformed with translation; vectors are only rotated.
- **Signs.** Positive force is push. `e` is the unit vector from A to B.
  - `F_A = -f e`, `F_B = +f e`
  - `R = (J_B − J_A)·e`, `tau_act = R f`
  - `tau_hold = -Jᵀ F`, `residual = tau_assist − tau_act`
  - `J` has shape `(n_coords, 3)`, so in code `tau_hold` is `-J @ F` and `R` is `(j_b - j_a) @ e`. The torque sign follows the named model coordinate.
- **States** are the enums in `src/griplab/core/states.py`.
- **Tolerances.** The defaults in `Tolerances` (`src/griplab/core/case.py`) are approved as final. Override per case under `tolerances`; never hard-code them at the call site.

## Hard rules

1. **Unknown is `null` with a reason, never `0`.** A real zero stays `0`. NaN and Infinity never reach the output.
2. **Labels are honest.** Reference numbers stay `reference`. Analytic-backend and placeholder-mount results stay `synthetic_fixture`. Never present either, or the placeholder hardware `synthetic-actuator-v0` (`hardware_source: synthetic_test_only`), as `computed`. The mounts `mcp-dorsal`, `pip-dorsal` and `dip-dorsal` stay labelled placeholders until real mounting data (G0.2) exists.
3. **Never clamp and succeed.**
   - Single joint: a force over a limit, or in the wrong direction, is reported at its required value as `infeasible`.
   - Coupled (G9): `exact` only when every row is met within `residual_Nm` on the true matrix with every actuator inside its bounds, by the equality program, the banded program or fixed forces; the bounded least-squares fallback is always `approximate` and `infeasible`.
4. **Unknown limits are `unassessed`, never `pass`.** Feasibility covers modelled checks only. `physical_validation` is always `unassessed`.
5. **Never treat a dependent coordinate as independent.** Never default an omitted pose coordinate to 0.
6. **Never modify `reference/` or the source model file.** Never commit `.osim`, `.vtp` or `results/` (scratch output).
7. **Do not invent results**: attachment points, hardware ratings, run IDs, timestamps or test output. If something is unknown, say so.
8. Never report a run that exits 5, 6 or 7 as a clean success (meanings: `context/ARCHITECTURE.md`).

## Working rules

- Write the test first and see it fail for the right reason. Every change ships with passing tests.
- Keep each pipeline stage in its own module; do not merge stages. `src/griplab/core/` never imports `opensim`.
- Mark any test that needs OpenSim or the model `@pytest.mark.opensim`.
- Compare finite-difference and solver values with ≥1e-9 tolerance; exact checks only for exact arithmetic (`docs/reproducibility-notes.md`, "CI versus local versions").
- Before claiming done, run with `--require-opensim` and report the real pass, skip and fail counts. A skipped OpenSim test means "not verified on the real model". Report any check not run as not run.
- At each review checkpoint (tags `cp-1`…`cp-5`), stop. A fresh reviewer on the most capable model gets only the spec, the plan and `git diff <previous cp tag>..HEAD`, never your reports. Once every finding is fixed or waived by Michael, rerun with `--require-opensim`, then `git tag cp-<n>`.
- Commit with a `feat:`, `fix:`, `test:`, `docs:`, `chore:` or `refactor:` prefix.
- **Every change lands through a pull request** against `main`. Pushing a work branch and opening the PR are standing permission. Merging is not: Michael merges every PR by hand once its CI checks are green. CI has no OpenSim, so report both the CI and the local `--require-opensim` results.
- These need Michael's explicit say-so: pushing to `main` directly, force-pushing or rewriting published history, adding a remote, deleting or retagging published tags, changing repository settings.
- Creating the `griplab` conda env (about 300 MB) needs Michael's go-ahead. Install nothing into any other env; leave `exo-opensim` untouched.
- The earlier source repository, if present, is read-only: use only `git -C <old> show` on it.
- Keep it small. No UI, HTTP server, dynamics, speed calculations without time data or automatic candidate search unless Michael asks.
