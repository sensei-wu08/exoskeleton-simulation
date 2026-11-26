# griplab

A static finger-actuator force calculator built on the OpenSim `Wrist_Model`.

You give it a hand pose, an external load on the fingertip, and the two points where a straight
(direct linear) actuator is attached to the finger. It tells you:

- the joint torques needed to hold the load;
- the axial force the actuator must supply (push or pull) to assist the target joint;
- the torque the actuator cannot supply (the residual);
- a `pass` / `fail` / `unassessed` result for each limit (force rating, length range, stroke,
  speed, direction, residual), and an overall verdict for the mount;
- over a set of poses: the peak push and pull, the stroke, where the force changes direction, and
  a ranking of the candidates that are feasible.

It is a static, external-load-only engineering tool. It is **not** a validated simulation, a
motor selection or a safety result.

## Aims

- **One command**, `griplab run case.json`, from a validated input file to a result bundle you can
  keep as evidence.
- **Reproduce the first-case reference** holding torques from standalone Python, bit for bit.
- **Single-joint actuator force** for a candidate mount, cross-checked against a real OpenSim
  actuator.
- **Per-limit feasibility**, then pose sweeps and candidate comparison, then a coupled
  multi-joint / multi-actuator solver.
- **Honest results.** These rules are enforced by tests:
  - an unknown value is `null` with a reason, never `0`, NaN or infinity;
  - synthetic or reference numbers are never labelled `computed`;
  - a force is never clamped to fit an actuator and then called a success;
  - an unknown limit is `unassessed`, never `pass`;
  - an omitted coordinate is never set to 0, and a dependent coordinate is never treated as
    independent.

## Status

| Stage | What it covers | State |
|---|---|---|
| M0 | Load the real model, verify a pose, reproduce the first-case holding torques, CLI and result bundle | **Done** (checkpoint `cp-2`) |
| M1 | Actuator geometry and leverage, force solver, limit checks, end-to-end mount run, OpenSim actuator cross-check | **Done** (checkpoint `cp-3`) |
| M2 | Pose sweeps (grid and coordinated; ground- and body-frame loads), per-candidate summaries, direction-flip warnings, feasibility-filtered comparison ("best among tested candidates"), sampling sensitivity, speed check on timed paths | **Done** (checkpoint `cp-4`) |
| M3 | Coupled multi-joint solver (several targets, several actuators), plan Task 19 | **Done** (checkpoint `cp-5`) |
| V | Verification and handover pack: sensitivity report, reproduction steps, physical-review checklist, bench protocol, traceability (plan Task 20) | **Done** (checkpoint `cp-5`). The human items (second machine, physical review, bench) are still open |

### Last verified

- **Date:** 2026-11-26.
- **Command:** `python -m pytest -q --require-opensim` with `GRIPLAB_MODEL` set to the local
  `wrist.osim` (SHA-256 `b3d33973…f6aa`).
- **Result:** 1313 passed, 0 skipped, 0 failed.
- **Environment:** OpenSim 4.6 (`4.6-2026-03-31-d6972f9e6`), Python 3.12, numpy 2.4.6, scipy 1.18.1
  (`env/griplab-win-64.lock.txt`), Windows 11.

To repeat this on another computer, follow [`docs/reproduce.md`](docs/reproduce.md).
Session-by-session notes are in [`docs/PROGRESS.md`](docs/PROGRESS.md).

### What has been verified

- **Reference torques.** The first-case holding torques are reproduced exactly, with a
  difference of 0.0 from the preserved reference:
  - MCP 0.0738791 N·m;
  - PIP 0.0541966 N·m;
  - DIP 0.0230252 N·m.
- **Actuator leverage.** The leverage R (how much the actuator length changes per radian of joint
  bend) is checked two ways:
  - against a finite-difference measurement of the length change;
  - against OpenSim's own `PointToPointActuator`, which agrees to about 1e-11 m/rad for
    control +1, −1 and 0.

  This holds at PIP angles 0–90°, including poses where the leverage changes sign.
- **First mount result.** On the real model, the placeholder `pip-dorsal` mount needs **+14.909 N
  of push** at the first-case pose. It is feasible against the synthetic test actuator, and is
  labelled as synthetic.

- **Pose sweep on the real model (placeholder mount, synthetic hardware).** These are measured
  values, not validated ones. The mount is the placeholder `pip-dorsal` (`synthetic_fixture`) and
  the actuator is `synthetic-actuator-v0` (`synthetic_test_only`), so every number below is
  labelled `synthetic_fixture`. `cases/first_case_pip_sweep.json` varies PIP from 0 to 90 deg in
  5 deg steps (the first-case pose plus 19 grid poses), with the load fixed in the world:
  - the required force changes from push to pull at `grid-0015` (PIP 70 deg);
  - peak push 98.8 N, peak pull 228.8 N;
  - stroke 6.18 mm;
  - the candidate is `infeasible` (`force_limit_exceeded`), so nothing is ranked.

  The 20 N rating is a placeholder. The peaks sit next to the sign change, where the leverage R is
  close to zero and the force tau / R is large, so a coarser or finer grid can move them (see
  sampling sensitivity below).
- **The load frame matters.** `cases/first_case_pip_sweep_bodyload.json` is the same sweep with the
  force fixed in the fingertip's own frame (`Iphalanx3`). There the assistance torque `tau_PIP`
  is constant across the 19 grid poses (0.0544628 N·m, to about 3e-11), while with the force fixed
  in the world it varies from 0.0318 to 0.0550 N·m. The two frames are different physical loads,
  not two estimates of the same one.

### Verification and handover documents

- [`docs/reports/sensitivity-2026-11-26.md`](docs/reports/sensitivity-2026-11-26.md): how the results
  move with the derivative step, pose sampling, the thresholds, and ±1 mm / ±10° / ×0.5–×2 changes
  to the assumed attachments, contact point and load. Every number comes from a real run on the
  model. Regenerate it with
  `python scripts/sensitivity_report.py --backend opensim --model PATH --out docs/reports/sensitivity-<date>.md`.
  Main finding: near the leverage sign change (PIP about 70 deg) the peak force depends strongly on the
  pose step (228.8 N at 5 deg, 1442 N at 1.25 deg). A sampled peak there is a lower bound, not the peak.
- [`docs/reproduce.md`](docs/reproduce.md): repeating the build and the reference run on a second
  Windows computer (G11.6).
- [`docs/physical-review-checklist.md`](docs/physical-review-checklist.md): what a person must check
  by hand (G11.7).
- [`docs/bench-protocol.md`](docs/bench-protocol.md): a bench check of predicted against measured
  force (G11.8). It is **not** approval for powered testing on a person.
- [`docs/traceability.md`](docs/traceability.md): every task-sheet item G0.1–G11.8 with its plan
  task, files and tests, and which items need a person.

## Setup (Windows, conda)

    conda create -y -n griplab --file env/exo-opensim-win-64.lock.txt
    conda install -y -n griplab --freeze-installed -c opensim-org -c conda-forge pytest scipy
    <env>/python.exe -m pip install --no-deps -e .

`env/griplab-win-64.lock.txt` is the exact resulting environment (Python 3.12, OpenSim 4.6).

The OpenSim model file is **not** in this repository. Point to your local copy:

    export GRIPLAB_MODEL=/path/to/wrist.osim

## Usage

    griplab smoke <model.osim> [--expected-sha256 HEX] [--json-out FILE]   # load and initialise, print identity and counts
    griplab audit <model.osim> --out FILE            # machine-readable audit of bodies, joints, coordinates, forces
    griplab run <case.json> --out DIR [--model PATH] [--backend opensim|analytic]

The two sweep cases, with the model path from `GRIPLAB_MODEL`:

    griplab run cases/first_case_pip_sweep.json --out results --model "$GRIPLAB_MODEL"            # load fixed in the world
    griplab run cases/first_case_pip_sweep_bodyload.json --out results --model "$GRIPLAB_MODEL"   # load fixed in Iphalanx3

`python -m griplab.cli ...` works the same way. `--backend analytic` uses a small planar test
finger instead of OpenSim. It is useful for checking a case file without the model.

### Examples

Holding torques only (no actuator):

    griplab run cases/first_case_load_only.json --out results --model "$GRIPLAB_MODEL"

    OK: 1 pose(s) computed
    ref  holding_torque:MCP2_flex: 0.0738791 N·m [ok]
    ref  holding_torque:PIP_flex: 0.0541966 N·m [ok]
    ref  holding_torque:DIP_flex: 0.0230252 N·m [ok]
    ref  assistance_target:PIP_flex: 0.0541966 N·m [ok]
    ref  reference_regression: 0 N·m [pass]
    bundle: results/<run_id>

With a candidate mount and the synthetic test actuator:

    griplab run cases/first_case_pip_synthetic.json --out results --model "$GRIPLAB_MODEL"

    OK: 1 pose(s) run [mount synthetic_fixture, hardware synthetic_test_only]
    ...
    ref pip-dorsal PIP_flex: 14.9092 N (push) — feasible — synthetic mount, synthetic hardware

A sweep adds one summary line per candidate and a comparison line (real model):

    summary pip-dorsal: 20 poses; max push 98.8492 N, max pull 228.815 N; stroke 0.00617642 m; force direction changes at grid-0015; speed not available (not_timed) — infeasible [synthetic_fixture] (discrete samples only; no continuous-motion guarantee)
    comparison: best among tested candidates: none (0 unassessed, 1 infeasible, not ranked) [synthetic_fixture]

With no solved force the summary says `max push unknown, max pull unknown`, never `no push`.
`N failed for this candidate` counts the poses that have no result for that candidate: failed
poses and candidate errors together.

OpenSim prints `Couldn't find file '*.vtp'` warnings for the model's display meshes. They do not
affect the results.

### The case file

A case is a JSON file (schema `griplab-case/0.1`). See `cases/` for working examples.

| Section | What it holds |
|---|---|
| `model` | Expected SHA-256 of the model file, plus the hash of the original reference model. |
| `poses` | One or more poses. Each gives every independent coordinate, in `deg` or `rad`. |
| `load` | The body, contact point and force vector, in `ground` or a body frame. |
| `scope` | Which joints to report, which joint the actuator assists, the human contribution, the assist fraction, the solver, and what is excluded. |
| `candidates` | Actuator mounts. Each has attachment point A and B (body and local point), an allowed direction (`push`, `pull` or `both`) and a source. |
| `hardware` | Actuator ratings (push/pull force, min/max length, stroke), each with units and a source. Unknown ratings are `null`, and checks against them are `unassessed`. |
| `tolerances` | Optional overrides of the numerical defaults (the defaults were approved as final on 2026-11-26). |
| `pose_range` | Optional. Expands one explicit pose (`base`) into more poses; see below. |

### Pose sweeps

`pose_range` appends poses after the explicit ones. Each varied coordinate must be one the base
pose lists (an omitted coordinate is never defaulted to 0). At most 10,000 poses.

    "pose_range": {"base": "ref", "mode": "independent_grid",
                   "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}

    "pose_range": {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
                   "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}}

- `independent_grid`: the Cartesian product of every varied coordinate's grid (ids `grid-0001`...).
- `coordinated`: every varied coordinate moves together along `samples` points (ids `path-0001`...).
  With `duration_s` (which must be greater than 0) the path is timed (`time_s` from 0 to
  `duration_s`); without it the path is untimed. `duration_s: 0` is refused, not read as untimed.
- Everything is a set of discrete samples. Nothing between two poses is evaluated, so no result is
  a continuous-motion guarantee.

Per candidate, the summary reports: peak push and pull, length range, stroke, the worst residual,
the poses where the force direction differs from the previous solved pose in run order (explicit
poses first, then the expanded ones, so the jump from the explicit pose to the first grid pose can
count; on a multi-coordinate grid a change can also come from a product wrap-around, where an inner
coordinate restarts), and, on a timed coordinated path, the largest actuator length rate. Its feasibility is
never decided by the successful poses alone: a failed or unsolved pose makes it at best
`unassessed`.

**Speed.** On a timed coordinated path the summary has a `speed` check: the largest `|dL/dt|` is
compared with `hardware.speed` (give it a `speed_unit` of `m/s` or `mm/s`). Over the rating is
`fail` (`speed_exceeded`); a rate with no rating is `unassessed` (`limit_unknown`), so such a
candidate is not ranked; without a usable timed path it is `not_applicable` (`not_timed`,
`single_pose`, or the reason a pose on the path failed, e.g. `missing_field`). The rate comes from the sampled lengths only: it says nothing about dynamics.

**Comparison.** Only `feasible` candidates are ranked, by the smallest peak force and then the
smallest stroke. The result is labelled "best among tested candidates": the best of the ones you
supplied, on the sampled poses, with every physical check still unresolved. `infeasible` and
`unassessed` candidates are listed, never ranked.

**Sampling sensitivity.** `griplab.sensitivity.sampling_sensitivity(case, backend_factory, factor)`
(a Python function; there is no CLI command for it yet) runs a case as written and again `factor`
times more finely sampled. It reports the change in peak force and stroke, and two kinds of event
that only the finer run found:

- A direction change is new only if no coarser-run change interval brackets it. The coarser
  interval runs from the previous solved pose to the pose where the direction changed (a closed
  range for one varied coordinate, a per-coordinate bounding box for several). So a crossing that
  only moved (coarse flips between 30 and 35 deg, fine at 32.5 deg) is not new, while a pair of
  flips that fall between two coarse samples that agreed is.
- A zero-leverage pose is new when the coarser run has no zero-leverage pose at the same requested
  values. It is a property of one pose, not of a step between two, so there is no interval.

Direction changes are measured in run order, and on a multi-coordinate grid the run order also
wraps around when an inner coordinate restarts, so a change can appear at such a wrap-around and
not only at the jump from the explicit pose to the grid. If either run has a pose
with no solved force for a candidate, the numeric changes are `null` and `incomplete` is `true`
with the reason. A finer grid is still a sample.

### Coupled runs (several joints, several actuators)

`"solver": "coupled"` treats the candidates as one set of actuators acting together on several
`target_coordinates`. It solves `R f = tau` for all joints at once, where `R` is the leverage
matrix (rows are the target joints, columns the actuators) and `tau` the assistance torque per
joint. `cases/first_case_coupled_synthetic.json` is the three-placeholder-mount example
(`mcp-dorsal`, `pip-dorsal`, `dip-dorsal`). It uses the first-case pose, load and demand
coordinates, so the preserved-reference check runs and passes.

- **Exact:** if the force limits allow it, the answer with the smallest total force (`sum |f|`)
  is used, status `exact`. When there are more actuators than joints, or the matrix is rank
  deficient, the split of force between actuators is not unique; only the residual and the total
  force are guaranteed, and the diagnostics (`over_actuated`, `non_unique`, ...) say so.
- **Approximate:** if the limits make an exact answer impossible, a bounded least-squares fit is
  used, status `approximate`. It is always `infeasible`, and every joint's residual is shown.
  Nothing is clamped and then called a success.
- **Unassessed:** an unknown demand (no load, or a missing human contribution) or a candidate
  whose geometry failed gives forces `null` with the reason. The set is never solved on the
  surviving candidates alone.
- **Support torque:** the torque the actuators put on every coordinate that is not a target
  (including coordinates outside `demand_coordinates`, such as `MCP2_lateral`) is reported as
  `support_torque_Nm`. The ideal supports are assumed to absorb it; it is not judged. The
  demand the human keeps, `(1 − assist_fraction)·(hold − human)`, is `unassigned_demand_Nm`.
- **Candidates are not alternatives.** Each candidate keeps its geometry, but its feasibility is
  `not_applicable` ("solved as a coupled set; see coupled"; a candidate with its own error is
  `unassessed`, as in a single run); the verdict lives in each pose's
  `coupled` block. There are no per-candidate summaries and no comparison (`post_processing`
  records both as `not_applicable` with the reason). `series.csv` has one row per actuator and
  pose with the coupled force and length; residuals belong to joints, so they are in
  `per_pose.csv` (`coupled_residual_torque:<joint>`) and the report.
- **Approximate poses:** the actuators of an approximate result show the fitted force, never
  "the required force". An actuator sitting on a bound has its `direction` and `force_limit`
  checks `unassessed` (`approximate_only`: "held at its bound by the bounded fit; the required
  force is not known"). In `series.csv` such rows carry the status
  `approximate_bounded_fit_not_required_force`, not the exact-row status. A set that was not
  solved because one actuator's geometry failed marks its healthy actuators
  `coupled_set_not_solved`; the failing one is named in its own row and in the report.
- **Sweeps:** on a multi-pose coupled run every result carries a `motion_wide` check that is
  `unassessed` (stroke and speed across poses are not checked), so no pose reads `feasible`.
  Where an actuator's force changes sign between two exactly solved poses (zero forces and
  approximate poses are skipped), the run reports `force_direction_change` with the actuator and
  pose ids: in `report.json` under `coupled_warnings`, in a log line and in a CLI `warning:` line,
  with the note "discrete samples only; no continuous-motion guarantee". Sampling sensitivity is
  not available for a coupled case (`unsupported_scope`).
- **Zero leverage:** an actuator is warned about only if it has no leverage on any target; a
  target no actuator reaches is reported as `zero_leverage` and `rank_deficient` in that pose's
  diagnostics.

The CLI prints one `coupled <pose>: ...` line per pose, for example

    coupled ref: exact (min_total_force_L1) forces mcp-dorsal +12.4528 N, pip-dorsal +14.9092 N, dip-dorsal +4.23206 N; max |residual| 1.85627e-11 N·m; max |support torque| 0.0475154 N·m on MCP2_lateral; feasibility feasible [synthetic_fixture]

The residual digits (`1.85627e-11`) and the tiny support torques on the other non-target
coordinates are solver and finite-difference round-off, not physical torque; only the
`MCP2_lateral` value (about 0.0475 N·m) is a real load on a support.

### The result bundle

Each run writes a new folder `<out>/<run_id>/`. An existing folder is never overwritten.

| File | Contents |
|---|---|
| `report.json` | The full record: input snapshot and hash, model and environment identity, the evaluated poses and how they were interpreted, per-pose demand, per-candidate geometry, solution, checks and verdict, per-candidate summaries, the comparison, `post_processing` (whether the summaries and the comparison were made: each is `{"status": "ok" \| "failed" \| "not_applicable", "reason": ...}`; `reason` is the failure's message, else `null`, except that `not_applicable` may carry the reason it does not apply: a coupled run says "coupled solver: candidates are solved together, not compared", and a case with no candidates has nothing to summarise, reason `null`), `feasible_candidates` (the ids of the candidates found feasible, possibly an empty list: a single-pose run uses each candidate's own result, a multi-pose run its summary, a coupled run lists every actuator only when the set is feasible at every pose; `null` with `feasible_candidates_reason` only when the summaries were not made), logs. |
| `per_pose.csv` | One row per output: holding torques, required force, residual, actuator length, leverage per coordinate. Each row has a status, reason and source. A coupled run adds `coupled_force` (per actuator), `coupled_residual_torque:<joint>`, `coupled_support_torque:<coordinate>` and `coupled_unassigned_demand:<joint>` rows (see "Coupled runs"). |
| `series.csv` | The plot-ready table, one row per candidate and pose in run order. Columns: `candidate_id`, `pose_id`, `pose_index`, `time_s`, then one `<coord>_<unit>` column for each coordinate the pose range varies (for example `PIP_flex_deg`: the requested value, in the base pose's unit, on every row including failed poses), then `force_N`, `length_m`, `residual_Nm`, `status`, `source`. A case without a pose range has no coordinate columns. An explicit pose that lacks a varied coordinate gets an empty cell there and a `status` reason (`missing_field` unless the row already has one). An unknown number is an empty cell and its `status` names the reason; `status` is `ok` only when the force, length, residual and coordinate values are all known (it says nothing about feasibility). A coupled run has one row per actuator and pose with the coupled force and length, an empty `residual_Nm` (residuals belong to joints: see `per_pose.csv`) and a status of `per_joint_residuals_see_per_pose_csv`, `approximate_bounded_fit_not_required_force`, `coupled_set_not_solved` or the reason a number is unknown; it is never `ok`. |
| `COMPLETE.json` | Written last, and only when the run completed. |

Every value carries a **source**: `computed`, `reference` or `synthetic_fixture`. A result
judged against synthetic hardware is labelled synthetic, even if the mount geometry was
computed.

### Exit codes

| Code | Meaning |
|---|---|
| 0 | Completed |
| 1 | Run failed |
| 2 | Invalid input, or the output folder already exists |
| 3 | Model hash mismatch |
| 4 | OpenSim version mismatch |
| 5 | Completed, but some poses failed (partial) |
| 6 | Completed, but the preserved-reference check failed |
| 7 | Completed, but the per-candidate summaries or the candidate comparison could not be made |

If more than one applies, the order is 1, then 6, then 5, then 7, then 0. A failed candidate mount does
not change the exit code. The first summary line then reads
`COMPLETED WITH CANDIDATE ERRORS: …`, and the error is in the CSV and the report.

Summaries or the candidate comparison that could not be made give exit code 7. The poses and the
bundle are still written, but the result you most likely wanted (which candidate is best across the
motion) is missing. The first line then reads
`COMPLETED WITH POST-PROCESSING ERRORS: 20 pose(s) run, summaries not made [synthetic_fixture]`
(or `comparison not made`, or both; no summaries also means no comparison), never `OK:`.
`report.json` records it under `post_processing`, and the log keeps its `note:` line.

A run with candidates where none is feasible also exits 0 (infeasible is a valid answer), but
its first line reads
`COMPLETED, NO FEASIBLE CANDIDATE: 20 pose(s) run, 1 infeasible, 0 unassessed [synthetic_fixture]`,
never `OK:`. A single-pose run judges each candidate's own result; a sweep judges each candidate's
summary, so only a candidate that is feasible across the whole motion counts. A coupled run
(`solver: "coupled"`) judges the set as one: it is feasible only if its coupled result is feasible
at every pose, and then `OK:` stays and `feasible_candidates` lists every actuator. Otherwise the
line reads `COMPLETED, NO FEASIBLE CANDIDATE: n pose(s) run, coupled set infeasible at k pose(s),
unassessed at j [source]` and the list is empty. A coupled sweep is always unassessed (the
`motion_wide` check), so it always gets that head. A `not_applicable`
candidate counts as neither feasible nor infeasible, and is never feasible (the head then adds
`, m not applicable`). A non-zero count of unknown outputs follows the counts (`, 6 output(s)
unknown`). The case with no candidates (a load-only run) keeps `OK:`. `OK:` therefore means at
least one candidate is feasible, or there were none; the head and `feasible_candidates` come from
the same function, so they cannot disagree. `report.json` lists the feasible ones under
`feasible_candidates`.

The first line is chosen in this order: `FAILED`, `REFERENCE MISMATCH`, `PARTIAL`, candidate
errors, post-processing errors, no feasible candidate, `OK`. When a higher one takes the first
line, a post-processing failure still prints on its own `POST-PROCESSING ERRORS: …` line right
after it. The comparison line already shows that no candidate was ranked.

## Tests

    export GRIPLAB_MODEL=/path/to/wrist.osim
    python -m pytest -q                        # OpenSim tests skip without opensim or the model
    python -m pytest -q --require-opensim      # those skips become failures

CI (GitHub Actions, Ubuntu and Windows, no OpenSim) installs the latest numpy and scipy, while the
local env is locked to numpy 2.4 because OpenSim 4.6 requires it. Tests therefore compare
finite-difference and solver values with at least 1e-9 tolerance, and each CI log says which
versions differ from the lockfile. The local `--require-opensim` run remains the trusted gate. See
[CI versus local versions](docs/reproducibility-notes.md#ci-versus-local-versions).

The suite has three layers:
- numerical correctness on an analytic planar finger, with values worked out by hand;
- real OpenSim execution on the wrist model;
- honesty rules, such as labels, nulls and no clamping.

## Limits

- **Static only.** There is no dynamics or power, because the model's masses and inertias are
  zero. Poses carry a time only on a timed coordinated path, and the only speed result is the
  largest actuator length rate between sampled poses, checked against the speed rating.
- **External load only.** It does not model hand weight, muscle or passive forces, or contact
  solving.
- **Not checked at all:** collision, clearance, buckling, bracket loads, skin pressure and
  comfort. They are listed as `unassessed` in every result.
- **Placeholders.** The candidate mounts and the actuator in `cases/` are placeholders
  (`synthetic_fixture`, `synthetic_test_only`), not real hardware.
- **Local tool.** It is for one person on one computer, with no server. See
  [`docs/deployment-scope.md`](docs/deployment-scope.md).

## Repository layout

    src/griplab/
      core/        pure maths, no OpenSim: case parsing, units, demand, actuator geometry,
                   force solver, feasibility checks, sweeps and summaries, comparison,
                   analytic test finger
      sensitivity.py  coarse-versus-fine sampling comparison; the sensitivity report
      osim/        OpenSim layer: model loading, audit, kinematics backend, actuator cross-check
      pipeline.py  runs a case pose by pose and candidate by candidate
      report.py    builds report.json and the CSVs; writes the bundle atomically
      cli.py       the griplab command
    cases/         example case files
    scripts/       sensitivity_report.py (writes docs/reports/sensitivity-<date>.md)
    reference/     preserved first-case reference (read-only)
    tests/         the test suite
    docs/          progress, reproducibility notes, OpenSim actuator notes, deployment scope,
                   reproduction, physical-review, bench and traceability docs; reports/

Project rules for contributors and agents are in [`AGENTS.md`](AGENTS.md).
