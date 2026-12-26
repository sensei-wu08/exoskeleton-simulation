# griplab user guide

This guide holds the detailed run rules. Start with the [README](../README.md): it says what griplab
answers, how to install it and how to read a result. Come here for every field, every rule and every
label. The same honesty applies: griplab is not a validated simulation, a motor selection or a
safety result, and nothing here is approval for powered testing on a person.

Contents:
- [Design rules](#design-rules): the aims and the honesty rules the tests enforce
- [Commands](#commands): the three commands and the sweep examples
- [Case file](#case-file): every section of a case
- [Pose sweeps](#pose-sweeps): many poses from one, and the per-candidate summary
- [Speed](#speed): the length-rate check on a timed path
- [Comparison](#comparison): how feasible candidates are ranked
- [Sampling sensitivity](#sampling-sensitivity): coarse versus fine sampling
- [Coupled runs](#coupled-runs): several joints and several actuators at once
- [Result bundle](#result-bundle): the four files and their columns
- [Head-line rules](#head-line-rules): how the first output line is chosen
- [Sensitivity report](#sensitivity-report): how results move with steps and assumptions
- [Verification details](#verification-details): the evidence behind the README's status
- [CI versus local versions](#ci-versus-local-versions): why CI is not the trusted gate
- [Warnings you can ignore](#warnings-you-can-ignore): harmless OpenSim and round-off output
- [Repository layout](#repository-layout): what each folder and module does

## Design rules

What griplab aims to do:
- **One command**, `griplab run case.json`, goes from a validated input file to a result bundle you
  can keep as evidence.
- **Reproduce the first-case reference** holding torques from standalone Python, bit for bit.
- **Single-joint actuator force** for a candidate mount, cross-checked against a real OpenSim
  actuator.
- **Per-limit feasibility**, then pose sweeps and candidate comparison, then a coupled multi-joint /
  multi-actuator solver.

**Honest results.** These rules are enforced by tests:
- an unknown value is `null` with a reason, never `0`, NaN or infinity;
- synthetic or reference numbers are never labelled `computed`;
- a force is never clamped to fit an actuator and then called a success;
- an unknown limit is `unassessed`, never `pass`;
- an omitted coordinate is never set to 0, and a dependent coordinate is never treated as
  independent.

## Commands

    griplab smoke <model.osim> [--expected-sha256 HEX] [--json-out FILE]   # load and initialise, print identity and counts
    griplab audit <model.osim> --out FILE            # machine-readable audit of bodies, joints, coordinates, forces
    griplab validate <case.json> [--json]            # check a case file: no model, writes nothing
    griplab run <case.json> --out DIR [--model PATH] [--backend opensim|analytic]

`python -m griplab.cli ...` works the same way. `--backend analytic` uses a small planar test finger
instead of OpenSim; it is useful for checking a case file without the model. A case copied from
`cases/` stops with exit 2, `coordinate_not_found`, naming a model coordinate the test finger lacks
(it has only MCP2/PIP/DIP), such as `elbow_flexion`: that is expected. Any other exit 2 means a
field is wrong. If the message says `did you mean …`, the coordinate name in your file is misspelt
(see [Your own case](../README.md#your-own-case)).

Every coordinate name in every pose is checked before any pose runs: an unknown name
(`coordinate_not_found`) or a dependent one (`dependent_coordinate`) stops the run with exit 2,
naming the field `poses[i].values.<name>`. An omitted coordinate or an out-of-range value fails
only that pose (exit 5, or 1 if every pose fails), so the other poses of a sweep are kept.

`validate` reads the case file the way `run` does (including `pose_range` expansion) and exits 0
with `VALID: <case_id> (<solver>, <n> pose(s), <n> candidate(s))` and a scope note, or exits 2 with
the usual `error:` line on stderr. It needs no OpenSim. It does **not** check body or coordinate
names against a model, or any physics limit, so a valid case can still fail in `run`. With `--json`
it prints one object to stdout: `valid`, `case_id`, `schema_version`, `solver`, `n_poses`,
`n_candidates`, `has_load`, `has_pose_range`, `scope_note`; or, for an invalid case, `valid`,
`reason`, `message`, `field` (may be `null`).

`smoke --json-out` and `audit --out` write one file, overwritten if it exists. `run --out` is a
folder, made with its parents if it does not exist; an `--out` that cannot be made (for example a
path under an existing file) is exit 2 before any pose runs. The folder is made once the case file
has loaded, so a bad case file leaves nothing behind. A run that stops later but before its bundle
is written removes the folders it made for `--out`, deepest first and only while they are empty.
That covers exit 2, 3 or 4 (such as a misspelt pose coordinate or a model hash mismatch) and an
exit 1 that stops before the bundle (an interrupted model load, or a bundle write that failed and
cleaned up after itself). A folder that already existed, or one with anything in it, is left in
place.

No `--out` or `--json-out` may point into `reference/`. `smoke --json-out` and `audit --out` may
not point at the model file either. `run --out` at the model file is refused too, because it exists
and is not a folder. The `reference/` and model-file checks compare the file system's own identity
of the place, not only the spelling, so on Windows `\\?\C:\…` and `\\localhost\C$\…` forms of
the same place are refused as well.

A model with a locked independent coordinate cannot evaluate candidates: each one fails with
`unsupported_scope`, naming the coordinate. The holding torque is still computed. The wrist model
has no locked coordinate.

The two sweep cases, with the model path from `GRIPLAB_MODEL`:

    griplab run cases/first_case_pip_sweep.json --out results --model "$GRIPLAB_MODEL"            # load fixed in the world
    griplab run cases/first_case_pip_sweep_bodyload.json --out results --model "$GRIPLAB_MODEL"   # load fixed in Iphalanx3

A sweep adds one summary line per candidate and a comparison line (real model, placeholder mount,
synthetic actuator):

    summary pip-dorsal: 20 poses; max push 98.8492 N, max pull 228.815 N; stroke 0.00617642 m; force direction changes at grid-0015; speed not available (not_timed) — infeasible [synthetic_fixture] (discrete samples only; no continuous-motion guarantee)
    comparison: best among tested candidates: none (0 unassessed, 1 infeasible, not ranked) [synthetic_fixture]

- With no solved force, the summary says `max push unknown, max pull unknown`, never `no push`.
- `N failed for this candidate` counts the poses that have no result for that candidate: failed
  poses and candidate errors together.

## Case file

A case is a JSON file (schema `griplab-case/0.1`). See `cases/` for working examples.

| Section | What it holds |
|---|---|
| `model` | Expected SHA-256 of the model file, plus the hash of the original reference model. |
| `poses` | One or more poses. Each gives every independent coordinate (joint angle), in `deg` or `rad`. |
| `load` | The body, contact point and force vector, in `ground` (fixed in the world) or a body frame. Point and force each carry a unit (for example `m`, `N`). |
| `scope` | Which joints to report, which joint the actuator assists, the human contribution (torque the person supplies, N·m), the assist fraction (share of the rest the actuator takes), the solver, and what is excluded. |
| `candidates` | Actuator mounts. Each has attachment points A and B (body and local point, with a unit), an allowed direction (`push`, `pull` or `both`) and a source. |
| `hardware` | Actuator ratings (push/pull force, min/max length, stroke, and `speed` with a `speed_unit` of `m/s` or `mm/s`), each with units and a source. Unknown ratings are `null`, and checks against them are `unassessed`. |
| `tolerances` | Optional overrides of the numerical defaults (the defaults were approved as final on 2026-11-26). `step_abs_Nm` and `step_rel` also set the check of the leverage `R` against the finite-difference `dL/dq`, which is in m/rad, so tightening them for torque tightens that geometry check too. |
| `pose_range` | Optional. Expands one explicit pose (`base`) into more poses; see [Pose sweeps](#pose-sweeps). |

## Pose sweeps

`pose_range` appends poses after the explicit ones. Each varied coordinate must be one the base pose
lists (an omitted coordinate is never defaulted to 0). At most 10,000 poses.

    "pose_range": {"base": "ref", "mode": "independent_grid",
                   "vary": {"PIP_flex": {"start": 0, "stop": 90, "step": 5, "unit": "deg"}}}

    "pose_range": {"base": "ref", "mode": "coordinated", "samples": 5, "duration_s": 2,
                   "vary": {"PIP_flex": {"start": 0, "stop": 60, "unit": "deg"}}}

- `independent_grid`: the Cartesian product of every varied coordinate's grid (ids `grid-0001`...).
- `coordinated`: every varied coordinate moves together along `samples` points (ids `path-0001`...).
  With `duration_s` (which must be greater than 0) the path is timed (`time_s` from 0 to
  `duration_s`); without it the path is untimed. `duration_s: 0` is refused, not read as untimed.
- Everything is a set of discrete samples. Nothing between two poses is evaluated, so no result is a
  continuous-motion guarantee.

Per candidate, the summary reports:
- peak push and pull, length range, stroke and the worst residual;
- the poses where the force direction differs from the previous solved pose in run order. Run order
  is the explicit poses first, then the expanded ones, so the jump from the explicit pose to the
  first grid pose can count. On a multi-coordinate grid a change can also come from a product
  wrap-around, where an inner coordinate restarts;
- on a timed coordinated path, the largest actuator length rate.

A candidate's feasibility is never decided by the successful poses alone: a failed or unsolved pose
makes it at best `unassessed`.

## Speed

On a timed coordinated path the summary has a `speed` check: the largest `|dL/dt|` is compared with
`hardware.speed` (give it a `speed_unit` of `m/s` or `mm/s`).
- Over the rating is `fail` (`speed_exceeded`).
- A rate with no rating is `unassessed`: `limit_unknown` when the rating is null, and `missing_field` when there is no `hardware` section at all. Such a candidate is not ranked.
- Without a usable timed path it is `not_applicable` (`not_timed`, `single_pose`, or the reason a
  pose on the path failed, e.g. `missing_field`).
- The `time_s` key on explicit poses is required (its value may be `null`) and recorded, but not used: speed needs a timed coordinated
  path (`duration_s`), so four explicit poses with `time_s` 0, 1, 2, 3 still give `not_timed`.

The rate comes from the sampled lengths only: it says nothing about dynamics.

## Comparison

Only `feasible` candidates are ranked, by the smallest peak force and then the smallest stroke. The
result is labelled "best among tested candidates": the best of the ones you supplied, on the sampled
poses, with every physical check still unresolved. `infeasible` and `unassessed` candidates are
listed, never ranked.

## Sampling sensitivity

`griplab.sensitivity.sampling_sensitivity(case, backend_factory, factor)` is a Python function;
there is no CLI command for it yet. It runs a case as written and again `factor` times more finely
sampled. It reports the change in peak force and stroke, and two kinds of event that only the finer
run found:
- **A new direction change.** It is new only if no coarser-run change interval brackets it. The
  coarser interval runs from the previous solved pose to the pose where the direction changed (a
  closed range for one varied coordinate, a per-coordinate bounding box for several). So a crossing
  that only moved (coarse flips between 30 and 35 deg, fine at 32.5 deg) is not new, while a pair of
  flips that fall between two coarse samples that agreed is.
- **A new zero-leverage pose.** It is new when the coarser run has no zero-leverage pose at the same
  requested values. It is a property of one pose, not of a step between two, so there is no interval.

Direction changes are measured in run order. On a multi-coordinate grid the run order also wraps
around when an inner coordinate restarts, so a change can appear at such a wrap-around, not only at
the jump from the explicit pose to the grid. If either run has a pose with no solved force for a
candidate, the numeric changes are `null` and `incomplete` is `true`, with the reason. A finer grid
is still a sample.

## Coupled runs

`"solver": "coupled"` treats the candidates as one set of actuators acting together on several
`target_coordinates`. It solves `R f = tau` for all joints at once, where `R` is the leverage matrix
(rows are the target joints, columns the actuators) and `tau` the assistance torque per joint.
`cases/first_case_coupled_synthetic.json` is the three-placeholder-mount example (`mcp-dorsal`,
`pip-dorsal`, `dip-dorsal`). It uses the first-case pose, load and demand coordinates, so the
preserved-reference check runs and passes.

- **Exact.** A set is `exact` only when every joint is met within the residual tolerance
  (`residual_Nm`, default 1e-6 N·m) with every actuator inside its force limits. The solver tries
  two linear programs in turn, each giving the answer with the smallest total force (`sum |f|`):
  - objective `min_total_force_L1`: every joint's torque is met as an equation;
  - objective `min_total_force_L1_within_tolerance`: used only when the first has no answer.
    Each joint only has to come within a band just inside the residual tolerance (0.999 ×
    `residual_Nm`).

  When there are more actuators than joints, or the matrix is rank deficient, the split of force
  between actuators is not unique; only the residual and the total force are guaranteed, and the
  diagnostics (`over_actuated`, `non_unique`, ...) say so. When every actuator's force is fixed
  (lower limit equal to upper), the objective is `fixed_actuators`, and the set is `exact` if those
  forces meet every joint within the tolerance.
- **Approximate.** If no answer meets every joint within the tolerance inside the limits, a bounded
  least-squares fit is used, status `approximate`, objective `bounded_least_squares`. It is always
  `infeasible`, and every joint's residual is shown. Nothing is clamped and then called a success.
- **Met within tolerance: what to know.**
  - *Slightly lower force.* The `min_total_force_L1_within_tolerance` answer minimises force inside
    the band, so it can leave each joint short by up to the band. The force is lower than the
    exact equation would give by at most `residual_Nm / |R|` (about 1e-4 N at 0.01 m/rad). The
    objective label says so, and the residuals are shown.
  - *Rating edge.* A force over its rating by less than the tolerance is reported as met, just
    under the rating (for example 20.00004 N needed from a 20 N actuator gives 19.99994 N and a
    residual of 9.99e-7 N·m). The single-joint solver calls the same numbers infeasible, because
    it checks the force itself against the rating.
  - *Sub-threshold rows.* A joint whose leverage from every actuator is below `near_zero_R` is
    ignored by the solver, but its residual is printed from the true matrix. Its
    `coupled_residual_torque` row can therefore read `ok` while the set is `approximate`.
- **Unassessed.** An unknown demand (no load, or a missing human contribution) or a candidate whose
  geometry failed gives forces `null` with the reason. The set is never solved on the surviving
  candidates alone.
- **Support torque.** The torque the actuators put on every coordinate that is not a target
  (including coordinates outside `demand_coordinates`, such as `MCP2_lateral`) is reported as
  `support_torque_Nm`. The ideal supports are assumed to absorb it; it is not judged. The demand the
  human keeps, `(1 − assist_fraction)·(hold − human)`, is `unassigned_demand_Nm`.
- **Candidates are not alternatives.** Each candidate keeps its geometry, but its feasibility is
  `not_applicable` ("solved as a coupled set; see coupled"); a candidate with its own error is
  `unassessed`, as in a single run. The verdict lives in each pose's `coupled` block. There are no
  per-candidate summaries and no comparison (`post_processing` records both as `not_applicable`
  with the reason). `series.csv` has one row per actuator and pose with the coupled force and
  length; residuals belong to joints, so they are in `per_pose.csv`
  (`coupled_residual_torque:<joint>`) and the report.
- **Approximate poses.** The actuators of an approximate result show the fitted force, never "the
  required force". An actuator sitting on a bound has its `direction` and `force_limit` checks
  `unassessed` (`approximate_only`: "held at its bound by the bounded fit; the required force is
  not known"). In `series.csv` such rows carry the status
  `approximate_bounded_fit_not_required_force`, not the exact-row status. A set that was not solved
  because one actuator's geometry failed marks its healthy actuators `coupled_set_not_solved`; the
  failing one is named in its own row and in the report.
- **Sweeps.** On a multi-pose coupled run each actuator's stroke (and, on a timed coordinated
  path, its speed) is checked over the whole sweep, by the single-joint rules, and shown on every
  pose as `stroke:<id>` and `speed:<id>`. An unknown length at any pose (a failed pose, or one
  never reached) leaves `stroke:<id>` `unassessed` on every pose, so no pose reads `feasible`.
  Speed is checked only on a timed coordinated path. There an unknown length at a path pose makes
  `speed:<id>` `not_applicable` with that pose's reason (the single-joint rule: no rate, no
  speed check), and the `unassessed` stroke check keeps the pose `unassessed`. Anywhere else
  speed is `not_applicable` (`not_timed`). A pose is `feasible` only if its own rows are met and
  every actuator's motion checks pass. A failed stroke or speed check makes the pose `infeasible`
  even when its set was not solved (status `unassessed`): a failed check beats an unknown, as for
  a single pose's `length_range` check. A single-pose coupled run has no motion checks. If the
  motion checks cannot be built, every pose gets one `unassessed` `motion_checks` check (`internal_inconsistency`) and the run exits 7 (see `post_processing` below). Where
  an actuator's force changes sign between two exactly solved poses (zero forces and approximate
  poses are skipped), the run reports `force_direction_change` with the actuator and pose ids: in
  `report.json` under `coupled_warnings`, in a log line and in a CLI `warning:` line, with the note
  "discrete samples only; no continuous-motion guarantee". Sampling sensitivity is not available
  for a coupled case (`unsupported_scope`).
- **Zero leverage.** An actuator is warned about only if it has no leverage on any target; a target
  no actuator reaches is reported as `zero_leverage` and `rank_deficient` in that pose's
  diagnostics.

The CLI prints one `coupled <pose>: ...` line per pose, for example:

    coupled ref: exact (min_total_force_L1) forces mcp-dorsal +12.4528 N, pip-dorsal +14.9092 N, dip-dorsal +4.23206 N; max |residual| 1.85627e-11 N·m; max |support torque| 0.0475154 N·m on MCP2_lateral; feasibility feasible [synthetic_fixture]

The tiny residual and support-torque digits are round-off; see
[Warnings you can ignore](#warnings-you-can-ignore).

## Result bundle

Each run writes a new folder `<out>/<run_id>/`. An existing folder is never overwritten.

**`report.json`**: the full record. It holds:
- the input snapshot and its hash;
- the model and environment identity;
- the evaluated poses and how they were interpreted;
- per-pose demand;
- per candidate: geometry, solution, checks and verdict;
- the per-candidate summaries and the comparison;
- `post_processing`: whether the summaries and the comparison (and, for a coupled sweep, the motion
  checks) were made. Each is
  `{"status": "ok" | "failed" | "not_applicable", "reason": ...}`. A third entry,
  `motion_checks`, appears only when a coupled sweep's stroke and speed checks could not be made
  (`{"status": "failed", "reason": ...}`); `reason` is the failure's message, else `null`, except that `not_applicable` may carry the reason it does not apply: a
  coupled run says "coupled solver: candidates are solved together, not compared", and a case with
  no candidates has nothing to summarise (reason `null`);
- `feasible_candidates`: the ids of the candidates found feasible, possibly an empty list. A
  single-pose run uses each candidate's own result, a multi-pose run its summary, and a coupled run
  lists every actuator only when the set is feasible at every pose. It is `null`, with
  `feasible_candidates_reason`, only when the summaries were not made;
- `reference_comparison`: the preserved-reference check and record, or `null` when no pose was
  compared to the reference;
- `reference_uncompared`: why a declared reference (`model.reference_sha256`) was not compared on any
  pose, for example "no pose matches the reference case exactly". It is `null` when no reference was
  declared or when it was compared, so a `null` `reference_comparison` with a `null`
  `reference_uncompared` means no reference was declared;
- `unmodelled_checks`: the six physical-review checks (`collision`, `clearance`, `buckling`,
  `bracket_strap_loads`, `skin_pressure`, `comfort`), each `unassessed` with reason `not_modelled`.
  They are listed in every report, also one with no candidates, and in each single-joint
  candidate's checks. In a coupled run each candidate's `checks` is empty and the six sit in the
  set's checks, `poses[].coupled.checks`;
- `scope_exclusions`: the case's `scope.exclusions` (effects the demand leaves out, such as hand
  weight), each `unassessed` with reason `not_modelled`;
- `load`: the load as given, including its `source` note;
- the logs.

The report's `schema` is `griplab-report/0.2`. Version 0.2 changed `unmodelled_checks` (version 0.1
held the case's scope exclusions there; they are now in `scope_exclusions`) and added
`reference_uncompared`. A script written for 0.1 bundles should check `schema`.

**`per_pose.csv`**: one row per output: holding torques, required force, residual, actuator length,
leverage per coordinate. Each row has a status, reason and source. A coupled run adds
`coupled_force` (per actuator), `coupled_residual_torque:<joint>`,
`coupled_support_torque:<coordinate>` and `coupled_unassigned_demand:<joint>` rows (see
[Coupled runs](#coupled-runs)).

**`series.csv`**: the plot-ready table, one row per candidate and pose in run order.
- Columns: `candidate_id`, `pose_id`, `pose_index`, `time_s`, then one `<coord>_<unit>` column for
  each coordinate the pose range varies (for example `PIP_flex_deg`: the requested value, in the
  base pose's unit, on every row including failed poses), then `force_N`, `length_m`,
  `residual_Nm`, `status`, `source`.
- A case without a pose range has no coordinate columns.
- An explicit pose that lacks a varied coordinate gets an empty cell there and a `status` reason
  (`missing_field` unless the row already has one).
- An unknown number is an empty cell and its `status` names the reason. `status` is `ok` only when
  the force, length, residual and coordinate values are all known; it says nothing about
  feasibility.
- A coupled run has one row per actuator and pose with the coupled force and length, and an empty
  `residual_Nm` (residuals belong to joints: see `per_pose.csv`). Its status is
  `per_joint_residuals_see_per_pose_csv`, `approximate_bounded_fit_not_required_force`,
  `coupled_set_not_solved` or the reason a number is unknown; it is never `ok`.

**`COMPLETE.json`**: written last, and only when the run completed.

Every value carries a **source**: `computed`, `reference` or `synthetic_fixture`. A result judged
against synthetic hardware is labelled synthetic, even if the mount geometry was computed.

**The leverage cross-check (`transmission_vs_dLdq`).** Each candidate's leverage R is checked
against an independent finite-difference dL/dq. When the two disagree, griplab does not trust its
own R, and that says nothing about whether the mount can work. So the row in the candidate's checks
(or the coupled set's, named `transmission_vs_dLdq:<id>`) is `unassessed` with reason
`step_check_failed`, and its message says the transmission is not trusted. On its own it makes the
verdict `unassessed`, never `infeasible` and never `feasible`. The measured result in the
candidate's `geometry.cross_check` stays `fail`, so the geometry record still shows it. Known limit:
if another check on the same candidate fails (for example the force limit), the verdict is still
`infeasible`, even though that force came from the untrusted R. The warning is the reason
`step_check_failed`, listed after the fail reasons: in the brackets of the console line
(`infeasible [force_limit_exceeded, step_check_failed]`), in the `reason` column of the
`required_force:<coord>` row (coupled: every `coupled_force` row) in `per_pose.csv`, and in
`report.json` as the `unassessed` cross-check row and `geometry.cross_check`.

**Reason `internal_inconsistency`.** A griplab bug: please report it. It marks a cell of
`series.csv` (or a placeholder candidate result) that only an inconsistency in griplab's own run
records can reach, such as a pose that ran but holds no result for a candidate. Your input is not
the cause. The run still completes and writes its bundle, with that cell empty.

## Head-line rules

The exit codes and their order (1, then 6, then 5, then 7, then 0) are in the README. These rules
decide the first output line (the head).

| Rule | What happens |
|---|---|
| Reference mismatch (exit 6) | The head is two lines: `REFERENCE MISMATCH: …`, then `COMPLETED WITH REFERENCE MISMATCH: …`. The torques differ from the preserved first-case reference. |
| Failed candidate mount | It does not change the exit code. The head reads `COMPLETED WITH CANDIDATE ERRORS: …`, and the error is in the CSV and the report. |
| Post-processing failed (exit 7) | Poses and bundle are still written, but the best-candidate answer (or, for a coupled sweep, its stroke and speed checks) is missing. The head reads `COMPLETED WITH POST-PROCESSING ERRORS: …`, never `OK:` (see the note below). |
| No feasible candidate | Exit 0 (infeasible is a valid answer), but the head reads `COMPLETED, NO FEASIBLE CANDIDATE: 20 pose(s) run, 1 infeasible, 0 unassessed [synthetic_fixture]`, never `OK:`. |
| What "feasible" is judged on | A single-pose run judges each candidate's own result. A sweep judges each candidate's summary, so only a candidate feasible across the whole motion counts. |
| Coupled run | The set is judged as one: feasible only if its coupled result is feasible at every pose. Then `OK:` stays and `feasible_candidates` lists every actuator. Otherwise the head reads `COMPLETED, NO FEASIBLE CANDIDATE: n pose(s) run, coupled set infeasible at k pose(s), unassessed at j [source]` and the list is empty. |
| Coupled sweep | Judged like any coupled run, and each actuator's stroke and speed over the whole motion must pass too. A sweep within its ratings gets `OK:`; one over a stroke rating reads `coupled set infeasible at k pose(s)`; one with an unknown rating stays unassessed and gets the no-feasible head. An unknown length comes with a higher head: `PARTIAL:` for a failed pose, `FAILED:` for a cancelled run, `COMPLETED WITH CANDIDATE ERRORS:` for a failed geometry. |
| `not_applicable` candidate | Counts as neither feasible nor infeasible, and is never feasible. The head adds `, m not applicable`. |
| Unknown outputs | A non-zero count follows the other counts (`, 6 output(s) unknown`). |
| No candidates | A load-only run keeps `OK:`. |
| Meaning of `OK:` | At least one candidate is feasible, or there were none. The head and `feasible_candidates` come from the same function, so they cannot disagree. `report.json` lists the feasible ones under `feasible_candidates`. |
| Reference declared but not compared | The case sets `model.reference_sha256`, but no pose produced a reference check (analytic backend, no pose that matches the reference case, or the matching pose failed). ` (reference declared but not compared)` is added to the end of the head, and a `note:` line gives the reason. The exit code does not change. |
| Order of heads | `FAILED`, `REFERENCE MISMATCH`, `PARTIAL`, candidate errors, post-processing errors, no feasible candidate, `OK`. |
| Post-processing under a higher head | When a higher head takes the first line, a post-processing failure still prints on its own `POST-PROCESSING ERRORS: …` line right after it. The comparison line already shows that no candidate was ranked. |

Note on the post-processing head (exit 7): the poses and the bundle are still written, but the
result you most likely wanted (which candidate is best across the motion) is missing. The full head
reads, for example, `COMPLETED WITH POST-PROCESSING ERRORS: 20 pose(s) run, summaries not made
[synthetic_fixture]`. Instead of `summaries not made` it can read `comparison not made`, or both;
no summaries also means no comparison. A coupled sweep can read `motion_checks not made`: its
poses are then `unassessed`, each with a `motion_checks` check. `report.json` records it under
`post_processing`, and the log keeps its `note:` line.

## Sensitivity report

[`docs/reports/sensitivity-2026-11-26.md`](reports/sensitivity-2026-11-26.md) shows how the results
move with the derivative step, pose sampling, the thresholds, and ±1 mm / ±10° / ×0.5–×2 changes to
the assumed attachments, contact point and load. Every number comes from a real run on the model.
Regenerate it with:

    python scripts/sensitivity_report.py --backend opensim --model PATH --out docs/reports/sensitivity-<date>.md

Main finding (placeholder `pip-dorsal` mount, synthetic actuator, so the forces are synthetic):
near the leverage sign change (PIP about 70 deg) the peak force depends strongly on the pose step
(228.8 N at 5 deg, 1442 N at 1.25 deg). A sampled peak there is a lower bound, not the
peak.

## Verification details

The evidence behind the README's "Project status". Every result from the placeholder mount or the
synthetic actuator is synthetic.

- **Reference torques.** The first-case holding torques are reproduced exactly, with a difference
  of 0.0 from the preserved reference: MCP 0.0738791 N·m, PIP 0.0541966 N·m, DIP 0.0230252 N·m.
- **Actuator leverage.** The leverage R (how much the actuator length changes per radian of joint
  bend) is checked two ways: against a finite-difference measurement of the length change, and
  against OpenSim's own `PointToPointActuator`, which agrees to about 1e-11 m/rad for control +1, −1
  and 0. This holds at PIP angles 0–90°, including poses where the leverage changes sign.
- **First mount result.** On the real model, the placeholder `pip-dorsal` mount needs +14.909 N of
  push at the first-case pose. It is feasible against the synthetic test actuator, and is labelled
  as synthetic.
- **Pose sweep on the real model (placeholder mount, synthetic hardware).** These are measured
  values, not validated ones. The mount is the placeholder `pip-dorsal` (`synthetic_fixture`) and
  the actuator is `synthetic-actuator-v0` (`synthetic_test_only`), so every number is labelled
  `synthetic_fixture`. `cases/first_case_pip_sweep.json` varies PIP from 0 to 90 deg in 5 deg steps
  (the first-case pose plus 19 grid poses), with the load fixed in the world:
  - the required force changes from push to pull at `grid-0015` (PIP 70 deg);
  - peak push 98.8 N, peak pull 228.8 N;
  - stroke 6.18 mm;
  - the candidate is `infeasible` (`force_limit_exceeded`), so nothing is ranked.

  The 20 N rating is a placeholder. The peaks sit next to the sign change, where the leverage R is
  close to zero and the force tau / R is large, so a coarser or finer grid can move them (see
  [Sampling sensitivity](#sampling-sensitivity)).
- **The load frame matters.** `cases/first_case_pip_sweep_bodyload.json` is the same sweep with the
  force fixed in the fingertip's own frame (`Iphalanx3`). There the assistance torque on PIP
  (`tau_PIP`) is constant across the 19 grid poses (0.0544628 N·m, to about 3e-11), while with the
  force fixed in the world it varies from 0.0318 to 0.0550 N·m. The two frames are different
  physical loads, not two estimates of the same one.
  The body-frame case sets `model.reference_sha256` to `null`: a load in a body frame never matches the
  ground-frame preserved reference, so declaring one would only add "(reference declared but not compared)"
  to every run.

Verification and handover documents, with their task-sheet items:
- [`docs/reports/sensitivity-2026-11-26.md`](reports/sensitivity-2026-11-26.md): see
  [Sensitivity report](#sensitivity-report).
- [`docs/reproduce.md`](reproduce.md): repeating the build and the reference run on a second
  Windows computer (G11.6).
- [`docs/physical-review-checklist.md`](physical-review-checklist.md): what a person must check by
  hand (G11.7).
- [`docs/bench-protocol.md`](bench-protocol.md): a bench check of predicted against measured force
  (G11.8). It is **not** approval for powered testing on a person.
- [`docs/traceability.md`](traceability.md): every task-sheet item G0.1–G11.8 with its plan task,
  files and tests, and which items need a person.

The full M0–V stage descriptions:

| Stage | What it covers | State |
|---|---|---|
| M0 | Load the real model, verify a pose, reproduce the first-case holding torques, CLI and result bundle | Done (checkpoint `cp-2`) |
| M1 | Actuator geometry and leverage, force solver, limit checks, end-to-end mount run, OpenSim actuator cross-check | Done (checkpoint `cp-3`) |
| M2 | Pose sweeps (grid and coordinated; ground- and body-frame loads), per-candidate summaries, direction-flip warnings, feasibility-filtered comparison ("best among tested candidates"), sampling sensitivity, speed check on timed paths | Done (checkpoint `cp-4`) |
| M3 | Coupled multi-joint solver (several targets, several actuators), plan Task 19 | Done (checkpoint `cp-5`) |
| V | Verification and handover pack: sensitivity report, reproduction steps, physical-review checklist, bench protocol, traceability (plan Task 20) | Done (checkpoint `cp-5`). The human items (second machine, physical review, bench) are still open |

## CI versus local versions

CI (GitHub Actions, Ubuntu and Windows, no OpenSim) installs the latest numpy and scipy, while the
local env is locked to numpy 2.4 because OpenSim 4.6 requires it. Tests therefore compare
finite-difference and solver values with at least 1e-9 tolerance, and each CI log says which
versions differ from the lockfile. The local `--require-opensim` run remains the trusted gate. See
[CI versus local versions](reproducibility-notes.md#ci-versus-local-versions) in the
reproducibility notes.

The suite has three layers:
- numerical correctness on an analytic planar finger, with values worked out by hand;
- real OpenSim execution on the wrist model;
- honesty rules, such as labels, nulls and no clamping.

## Warnings you can ignore

- **Missing display meshes.** OpenSim prints `Couldn't find file '*.vtp'` warnings for the model's
  display meshes. They do not affect the results.
- **Round-off digits.** In the example line under [Coupled runs](#coupled-runs), the residual
  digits (`1.85627e-11`) and the tiny support torques on the other non-target coordinates are
  solver and finite-difference round-off, not physical torque. Only the `MCP2_lateral` value
  (about 0.0475 N·m) is a real load on a support.
- **OpenSim start-up lines.** `[info] Loaded model ...` and `Found simbody-visualizer ...` are
  OpenSim's own start-up messages; they do not affect the results.

## Repository layout

    src/griplab/
      core/        pure maths, no OpenSim: case parsing, units, demand, actuator geometry,
                   force solver, feasibility checks, sweeps and summaries, comparison,
                   analytic test finger
      osim/        OpenSim layer: model loading, audit, kinematics backend, actuator cross-check
      pipeline.py  runs a case pose by pose and candidate by candidate
      results.py   run records
      reference.py the check against the preserved first-case reference
      report.py    builds report.json and the CSVs; writes the bundle atomically
      sensitivity.py  coarse-versus-fine sampling comparison; the sensitivity report
      cli.py       the griplab command
    cases/         example case files
    scripts/       sensitivity_report.py (writes docs/reports/sensitivity-<date>.md)
    reference/     preserved first-case reference (read-only)
    tests/         the test suite
    docs/          this guide, progress, reproducibility notes, deployment scope, reproduction,
                   physical-review, bench and traceability docs; reports/

[`docs/opensim-actuator-notes.md`](opensim-actuator-notes.md) records how OpenSim's own
`PointToPointActuator` was inspected (sign and scaling) for the actuator cross-check.
