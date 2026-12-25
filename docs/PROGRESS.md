# griplab progress

## 2026-12-25 - Orca pipeline onboarding, Stage 1B Phase A (branch `chore/stage1b-orca-pipeline`, one PR)
The repository now carries what coding agents need to work here safely. The physics is unchanged: all 5 shipped cases give `per_pose.csv`, `series.csv`, console output and exit codes identical to `main` (a72fe1a) on the real model. Spec: `context/specs/stage1b-orca-pipeline.md`.
- **Context.** `context/GOAL.md`, `STATE.md` and `ARCHITECTURE.md` are short, size-capped summaries; `docs/PROGRESS.md` stays the full record. `AGENTS.md` gains a pointer section at its end.
- **Sandbox scripts** (standard library only). `scripts/worktree_setup.py` gives a worktree its own port, git identity and `.env.sandbox`. `scripts/sandbox_run.py` runs the shipped cases under a time, size and memory limit and writes `.sandbox/artifacts/metrics.json`. `scripts/ci_anti_slop.py` checks a pull request's spec and its added lines; the files that define the checks (that script, `.github/scripts/`, `pyproject.toml`, `tests/conftest.py`) always need a spec to change (Michael, 2026-12-25).
- **Quality rules.** ruff, strict pyright and three import contracts. What existing modules did not meet is listed by file in `pyproject.toml`; new modules get the full rules. `core/compare.py` and `core/sweep.py` already import `griplab.results`, so those two imports are the contract's named exceptions.
- **Physics invariants.** `tests/protected/test_physics_invariants.py` checks 10 properties of the pure core on random cases, and that the core never imports OpenSim. Six deliberate faults (a flipped sign, a clamped force, an ignored load frame and others) were each caught.
- **CI.** New jobs `gitleaks`, `ci-quality` and `anti-slop`, and `sandbox-check.yml` for `sandbox/**` branches. The 85% changed-line coverage rule leaves out `src/griplab/osim/`, which CI cannot run: its gate stays the local `--require-opensim` run.
- **Test tools.** `hypothesis` and `pytest-cov` were added with pip to the local `griplab` env. The lockfile is unchanged; the README and `docs/reproduce.md` say to install `hypothesis`.
- **Not done here.** The scripts were run on Linux only by CI. Orca Desktop's `wait-for-setup` mode is not set, and `worktree_setup.py` has not been run against the real machine-local state folder.
- Tests: 1558 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI: see PR.

## 2026-11-28 - Coupled sweeps check stroke and speed (branch `feat/coupled-stroke-check`, one PR)
A coupled sweep used to carry a placeholder `motion_wide` check that was always `unassessed`, so it could never reach a verdict. It now gets real checks. No default tolerance and no shipped-case number changed.
- **Per-actuator motion checks.** After every pose has run, each actuator's stroke and speed are checked over the whole motion by the single-joint rules (`core/sweep.py` `coupled_motion_checks`). They show on every pose as `stroke:<id>` and `speed:<id>`. An unknown length at any pose (a failed or unreached pose) leaves the stroke check `unassessed` on every pose. Speed uses only the poses of a timed coordinated path, else it is `not_applicable`. A single-pose coupled run has no motion checks. A coupled sweep within its ratings can now read `feasible` and gets the `OK:` head; one over its stroke gets the no-feasible head.
- **A failure in the motion checks is exit 7.** If building or attaching them fails, every pose gets one `unassessed` `motion_checks` check (`internal_inconsistency`), `post_processing["motion_checks"]` is set, and the run exits 7. `report.json` lists `motion_checks` under `post_processing` only when that step failed. `results.POST_PROCESSING_STEPS` names the steps the CLI reads.
- **Docs.** The user guide, README, `AGENTS.md` exit-7 rule, physical-review checklist and traceability (G9.2) describe the new checks; the stale `motion_wide` and "always unassessed" text is gone. The cli import order is fixed.
- **Tests.** The CLI head tests now cover a coupled sweep within its ratings (`OK:`) and over its stroke (`coupled set infeasible at 2 pose(s)`).
- **Final review fixes.** A failed stroke or speed check makes an unsolved coupled set (status `unassessed`) `infeasible`: a failed check beats an unknown, the same rule as a single pose's `length_range` check; a test pins it and the user guide says so. The user guide's speed and head-table statements are corrected. A single-pose coupled run never carries a `motion_checks` check, even when the helper fails. New tests cover a sweep with no load, a timed path within and without a speed rating, an `independent_grid` sweep, geometry failing at one pose, and a motion-check failure with a failed pose (exit 5, the post-processing failure on the second line). `AGENTS.md` dates the coupled exit-7 extension separately (2026-11-28).
- Tests: 1408 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1295 passed, 113 skipped. All 5 shipped cases give `per_pose.csv` and `series.csv` identical to `main` (13f567d). CI: see PR.

## 2026-11-28 - Loose ends after the review fixes (branch `fix/loose-ends`, one PR)
- The `--out` folder cleanup never raises: it skips any listed folder that does not exist (including a name the OS refuses or cannot name), so the error that stopped the run is always the one reported. An output path the OS cannot name at all (an embedded NUL, possible only when `cli.main` is called from code) is now exit 2 `invalid_input` naming the option (`run --out`, `smoke --json-out`, `audit --out`), not exit 1.
- The cleanup skips a listed folder that was never made. Before, when `mkdir` made a parent and then failed on a child whose name Windows refuses (such as `a<b`), the empty parent was left behind after exit 2.
- Tests now pin the user guide's two exit-1 examples (an interrupt before the bundle, and a bundle write that failed and left nothing) and the refused-name case; the new tests are cited in `docs/traceability.md` (G10.7).
- The user guide's `--out` cleanup sentence names every early stop it covers, including an exit 1 before the bundle.
- Merged worktrees and local branches removed; the local `main` checkout is up to date.
- Tests: 1386 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1273 passed, 113 skipped. CI: see PR.

## 2026-11-28 - Review fixes of 2026-11-28 (branch `fix/review-2026-11-28`, one PR)
A review of the codebase on 2026-11-28 found a few remaining problems. No default tolerance and no shipped-case number changed.
- **Coupled solver accepts a set within `residual_Nm` (I1).** A dead target row with a tiny demand is no longer parked. A set that meets every row within `residual_Nm` inside its bounds is now `exact`; when only the banded program meets it, the objective is `min_total_force_L1_within_tolerance`. A demand beyond the tolerance stays `approximate`.
- **A failed R-versus-dL/dq cross-check is `unassessed`, not `infeasible` (M4).** The cross-check still feeds `overall_feasibility`, as the design spec lists it; only its failed outcome changes. The row stored in a candidate's (or coupled set's) checks is `unassessed` with reason `step_check_failed`, so a candidate whose only problem is an untrusted R is `unassessed`. `geometry.cross_check` keeps the measured `fail`.
- **Internal-inconsistency nulls get their own reason (M7); closes the 2026-11-27 "Potential problem" entry.** `Reason.INTERNAL_INCONSISTENCY` (`internal_inconsistency`) now labels the three internal-only sites: the tail of `_unsolved_reason`, `candidate_results` "no result" and a coupled series row with no solution. The user guide documents it as a griplab bug to report. The coupled explicit-pose site (and its single-joint twin in `series_rows`) keeps `missing_field`, because the pose record really lacks the field. Contrary to that entry's "exception", no valid case reaches it any more: preflight now checks pose coordinate names up front, and a pose that runs has every independent coordinate, the varied ones among them. `_worst_force_check` with no results also keeps `missing_field`: what is missing there is the caller's poses.
- **Pose coordinate names checked up front (M2); output guard and `--out` (M1, M5, M6); locked coordinate documented (M3).** A misspelt or dependent coordinate name in any pose now stops the run once with exit 2, naming `poses[i].values.<name>`, before any pose runs. An omitted coordinate or an out-of-range value still fails only its pose (exit 5, or 1 if every pose fails). The output guard compares the file system's identity of `reference/` and the model, so `\\?\` and `\\localhost\<drive>$` spellings are refused on Windows. An `--out` that cannot be made is exit 2 before any pose runs; `smoke --json-out` and `audit --out` say they overwrite.
- **Branch-review follow-ups.** An `infeasible` verdict that rests on a failed cross-check again names it: `candidate_reasons` and `coupled_reasons` list the `unassessed` cross-check's `step_check_failed` after the fail reasons, so the console line and `per_pose.csv` say the leverage is untrusted (the verdict itself is unchanged). A run that stops before its bundle is written now removes the `--out` folders it made (only empty ones, deepest first); a folder that already existed is kept. The output guard has an unskipped hard-link test, so Linux CI exercises the file-identity check. Traceability cites the within-tolerance coupled tests, and the branch's lines over 100 characters are wrapped.
- Tests: 1378 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1265 passed, 113 skipped. All 5 shipped cases give `per_pose.csv` and `series.csv` identical to `main` (cf203f7). CI: see PR.

## 2026-11-28 - Whole-codebase review fixes, Tasks 1-8 (branch `fix/codebase-review`, one PR)
A whole-codebase review (2026-11-26) found a set of problems, mostly small. This branch fixes them in eight tasks, each reviewed on its own. No default tolerance and no computed number changed. The one exception to "no output changed" is labels, reasons and message text that the findings named.
- **Task 1 (I1, M2, X2, X3).** Input errors that do not depend on the pose now fail up front with exit 2: a single-joint solver with more than one target coordinate, and a candidate whose two attachment points are on the same body.
- **Task 2 (M3, M6, M7, X14).** Null results now carry the right reason code (non-finite input and missing hardware were mislabelled), and "no hardware" is handled in one place. Cells in the series tables that only an internal inconsistency could reach are labelled nulls, not crashes. That choice is the "Potential problem" entry below.
- **Task 3 (M4, M5, M8, M11).** The report says what it holds: it lists the checks that are really not modelled, the scope exclusions and the load source. A run whose reference was declared but not compared is flagged in the head line and in `report.json` (`reference_uncompared`; the report schema is now `griplab-report/0.2`). The reference hash was dropped from the body-frame sweep case.
- **Task 4 (X1, X4-X6, X8-X11, X20).** Dead code, unused parameters and unused re-exports were removed.
- **Task 5 (X13, X15, X17-X19).** Duplicated logic is now in one place each: the direction names, the float and vector parsers, the protected-output guard, the pose-setting body and the environment identity.
- **Task 5, X16 not applied.** X16 would have merged two save-and-restore paths in the length derivative. It shifts `per_pose.csv` numbers by about 2e-8 relative on three cases (restoring the coordinates without re-assembling the model changes the solver's internal state) and moves one label, so it was left out: a refactor must not change outputs. The patch is kept with the review workspace, and Michael can accept the shift later.
- **Task 6 (M12, M13, M21).** The sensitivity report no longer contains a local path, handles coordinated ranges, and was regenerated.
- **Task 7 (M14, M24-M28, X23-X27).** Removed six tests that copied production code or duplicated another, regrouped the CLI tests by behaviour, gave the assertion-less tests real assertions, shared the copied test helpers in `tests/fixtures/helpers.py`, and raised the CI floor from 900 to 1150 passed.
- **Task 8 (M0, M1, M9 wording, M10, M15-M20, M22, M23).** Tracked docs and comments stand alone:
  - `AGENTS.md` says the plan, spec and schedule are local-only, lists the placeholder mount names and the checkpoint tags inline, fixes the "four lines" sentence and lists `results.py` and `reference.py`.
  - The README and user guide say that `time_s` on explicit poses is not used for speed, that a source checkout is required (non-editable installs are not supported), and that `step_abs_Nm` and `step_rel` also set the R-versus-dL/dq check in m/rad.
  - `docs/traceability.md` has one note that T-numbers refer to the local plan.
  - Every "Ruling N" and "the CP4 lesson" in source comments is replaced by the rule itself. The stale "load-only" wording, the build-history notes, the broken docstring line and the `seeds.py` docstring were fixed.
  - The reference check's messages now say that only the holding torques are compared, not the contact point (M9).
  - The local plan's Task 18 text now says `(samples - 1) * factor + 1` (M22).
- **Final doc and comment pass (I2, M8-M12, M14).** The test count is compared against `pytest --collect-only -q` (in `docs/reproduce.md` and `docs/traceability.md`), and the README "Last verified" line is a dated record only. The last plan and review-round references in source comments and test headers are replaced by the rule they pointed to, the user guide's speed bullet names both reasons, two `+ 0.0` became `as_float`, and `docs/reproducibility-notes.md` now says "up to about 2e-8 relative" (the `_length_derivative` measurement).
- Tests: 1339 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1227 passed, 112 skipped. CI: see PR.

## 2026-11-27 - Potential problem logged: generic reason on internal-inconsistency nulls (branch `fix/codebase-review`)
Logged at Michael's request. Not a known bug. **Closed 2026-11-28** (see the top entry).
- **Where.** `src/griplab/core/sweep.py`, four fallbacks that only an internal inconsistency in griplab's own run records can reach:
  - the tail of `_unsolved_reason`;
  - `candidate_results` "no result";
  - a coupled series row with no solution;
  - a coupled series row whose explicit pose lacks a varied coordinate.
- **What happens.** The run still completes and writes its bundle. The affected cell is null with reason `missing_field`; the unsolved coupled set with no diagnostics uses `not_modelled`.
- **Why it could mislead.** `missing_field` reads like a field missing from the user's case file. At these sites the cause would be a griplab bug, not the input. One exception: the coupled explicit-pose site can also be reached by a valid case, and there `missing_field` is accurate.
- **Why it was left.** No test and no real run reaches the three internal-only sites (1332 tests, `--require-opensim`). They were briefly `AssertionError`, but `series_rows` runs outside the post-processing guard, so an assertion there would exit 1 and write no bundle. Labelled nulls were kept instead (codebase-review Task 2).
- **If it is ever seen.** Add a dedicated reason such as `internal_inconsistency` to `Reason`, use it at these sites, and document it as "report this as a griplab bug; the input is fine".

## 2026-11-26 - Michael's three decisions applied (branch `feat/decisions-exit7-stepcoord-tolerances`, one PR)
Michael said yes to the three open decisions from S8.
- **Exit code 7.** A completed run whose per-candidate summaries or candidate comparison were not made now exits 7, not 0.
  - Precedence: 1 > 6 > 5 > **7** > 0. A failed run, a reference mismatch or a missing pose still wins.
  - The head line (`COMPLETED WITH POST-PROCESSING ERRORS` or a higher head plus the `POST-PROCESSING ERRORS:` line) and `report.json` `post_processing` are unchanged.
  - A failed candidate or an infeasible result still exits 0. A coupled run's "not applicable" post-processing is not a failure, so it also stays 0.
  - Ten existing tests that pinned exit 0 for post-processing failures now expect 7. New tests cover a failed comparison alone (7) and a clean sweep (still 0).
  - The exit-code table is updated in README, AGENTS.md, the `cli.py` docstring and the plan's Global Constraints.
- **The derivative-step check names its worst coordinate.**
  - `step_check` takes optional `labels`. The demand passes its coordinate order, so the check's `message` reads `worst element: <coordinate>` (appended in brackets on a fail).
  - The sensitivity report prints the name in each step note.
  - The regenerated report changed only in those notes and the git line; no number moved.
  - On the real first case the worst element is usually `DIP_flex`. The fingertip joint carries the smallest holding torque, so its relative allowance is the tightest.
  - The actuator's R-versus-dL/dq check is unchanged; it writes its own message.
- **The numerical tolerances are approved as final.** This is recorded in the spec, AGENTS.md, the user guide's case-file table and `docs/traceability.md`. G0.3, G7.2 and G11.5 are no longer "partly human".
- Tests: 1314 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1204 passed, 110 skipped. CI: see PR.
- **Left for a person:**
  - the real attachment mapping (G0.2);
  - the second-computer run;
  - the physical review;
  - the bench check.

## 2026-11-26 - S8 (Task 20) done; CP5 passed; all plan tasks done (branch `worktree-s8-verification`, one PR)
- Task 20 adds the verification and handover pack:
  - **Sensitivity report.** `griplab.sensitivity.run_report(backend, out, model=None)`, run by `scripts/sensitivity_report.py --backend opensim|analytic --model PATH --out FILE` (an existing file is overwritten). It writes two separate sections:
    - numerical: derivative step, pose-sampling refinement ×2/×4, residual tolerance and near-zero-R thresholds;
    - physical-assumption: attachments ±1 mm, load ×0.5/×2, load direction ±10° about ground z, contact point ±1 mm.
  - Every row gives the input, output, change and relative change from a real run. An unknown or zero base is text, never NaN.
  - The generated real-model report is `docs/reports/sensitivity-2026-11-26.md`. A CP5 reviewer regenerated it and got the same output apart from the git line.
  - **Docs.** `docs/reproduce.md` (G11.6, second Windows computer), `docs/physical-review-checklist.md` (G11.7, blank result fields), `docs/bench-protocol.md` (G11.8; **not** approval for powered wearer testing) and `docs/traceability.md` (all 77 sheet items G0.1–G11.8 with task, files, tests and human items; every cited test checked to exist). README has a "Last verified" section.
- What the real-model report shows (`pip-dorsal`, synthetic hardware, all `synthetic_fixture`):
  - Derivative steps 1e-4 to 1e-7 rad all pass the step check. The PIP holding torque moves by at most about 1.3e-10 N·m. The default step reproduces 0.0541966 N·m and +14.9092 N push.
  - **Pose sampling is the weak spot.** Near the leverage sign change (PIP about 68–70°) the sweep's peak force is 228.8 N at a 5° step, 339.8 N at 2.5° and 1442 N at 1.25°. A sampled peak there is a lower bound, because tau / R grows without limit as R goes to 0. Stroke changes by under 0.05 %.
  - Residual tolerance and near-zero-R thresholds over 1e-8 to 1e-4: no verdict changes on this sweep. The smallest |R| sampled is 2.3e-4 m/rad, above every threshold tried. A test proves the override reaches the solver.
  - Physical assumptions: load magnitude scales the force exactly (−50 % / +100 %). ±10° load rotation (−3.5 % / +0.4 %) and ±1 mm contact moves (up to 1.8 %) change force and torque by the same relative amount.
  - **Attachment position matters most.** ±1 mm attachment moves change only the leverage, but the force moves by up to +16.8 % / −12.2 % (B along local x) and +12.7 % / −9.9 % (A along local x). Moves along local z change it by about 0.04 %. Real mount positions therefore need to be known to about a millimetre.
- CP5 (fresh reviewer, most capable model, `cp-4..HEAD` plus a skim of the whole repo): ready with fixes; 0 Critical, 1 Important (this entry was missing), 7 Minor. Fixed:
  - the step-check note now says it covers all demand coordinates (worst element);
  - the stroke wording (a range, not a maximum);
  - threshold counts are marked as per pose, with the motion-wide verdict next to them;
  - the script's `--out` help says it overwrites;
  - test tolerances are tight again in two OpenSim-only checks (1e-15 and 1e-12, `tests/osim/test_component.py`) and five analytic trigonometry checks (1e-12, `tests/core/test_analytic.py`).
  The reviewer re-checked `reproduce.md` end to end, every traceability citation, and the Task 19 rules, and found them correct.
- Rulings made in S8 (change any you disagree with):
  - A: a derivative step s runs as `steps_rad = (2s, s)`, since the second step is the one used; s = 5e-6 is the default pair.
  - B: the analytic backend uses `tests/fixtures/analytic_case.json`, plus a PIP 0–90° step-5 sweep built in code.
  - C: the report file is dated 2026-11-26 (the run date), not the plan's 2026-11-25.
  - D: Task 20 was built as two parallel parts (code; docs), each reviewed, then merged.
  - Other test tolerances loosened to 1e-9 in PR #7 (`c91f83a`) stay as they are. They are still far below the signals, and that PR was reviewed and merged.
- Tests: 1307 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like run without the model: 1197 passed, 110 skipped. CI: see PR.
- Tag `cp-5` goes on the merge commit of this PR. All plan tasks 1–20 are done.
- **Left for a person:**
  - the real attachment mapping (G0.2);
  - the second-computer run (`docs/reproduce.md`);
  - the physical review (`docs/physical-review-checklist.md`);
  - the bench check (`docs/bench-protocol.md`);
  - approving the numerical tolerances as final.
- **Decisions for Michael:**
  - Exit code 7 for post-processing errors (resolved 2026-11-26: Michael said yes; such runs now exit 7).
  - Whether the step-check note should name the worst coordinate. It needs `Check` to carry the coordinate, which is a small core change.

## 2026-11-26 - no-feasible-candidate head line (branch `fix/no-feasible-candidate-head`, one PR)
- A run with candidates where none is feasible still exits 0, but the head line is `COMPLETED, NO FEASIBLE CANDIDATE: n pose(s) run, k infeasible, j unassessed [source]`, not `OK:`. Single pose: each `CandidateResult.feasibility`. Several poses: each summary's feasibility. `not_applicable` counts as neither feasible nor infeasible but is never feasible (the head adds `, m not applicable`); only a case with no candidates keeps `OK:`. The head and `feasible_candidates` come from the same function. A non-zero unknown-output count is appended (`, n output(s) unknown`).
- Head order is now: FAILED, REFERENCE MISMATCH, PARTIAL, candidate errors, post-processing errors, no feasible candidate, OK. No extra line is printed under a higher head.
- `report.json` has `feasible_candidates` (ids, possibly `[]`; `null` plus `feasible_candidates_reason` only when a multi-pose run's summaries were not made).
- Coupled runs (merged from main after S7, no rebase): the set is feasible only if its coupled result is feasible at every pose. Then `OK:` stays and `feasible_candidates` lists every actuator. Otherwise the head is `COMPLETED, NO FEASIBLE CANDIDATE: n pose(s) run, coupled set infeasible at k pose(s), unassessed at j [source]` and the list is `[]`. A coupled sweep is always unassessed (`motion_wide`), so it always gets this head.
- Changed existing test: `tests/test_cli.py::test_run_without_a_load_does_not_say_computed`.

## 2026-11-26 - S7 (Task 19) done: coupled multi-joint solver; M3 done (branch `worktree-s7-coupled`, one PR)
- Task 19 adds `scope.solver: "coupled"`. The candidates of a pose are one set of actuators acting on several target joints at once (`core/multijoint.py`). It solves `R f = tau`, where `R` is the leverage matrix (rows are target joints, columns are actuators):
  - **Exact:** the answer with the smallest total force (an L1 linear program, HiGHS). The status is `exact`.
  - **Approximate:** if the force limits make that impossible, a bounded least-squares fit. The status is `approximate`, the verdict is always `infeasible`, and every joint's residual is shown. Nothing is clamped and then called a success.
  - **Unassessed:** unknown demand, a failed candidate geometry, a non-finite matrix or a solver failure gives forces `null` with a reason (`solver_failed` is a new reason).
  - The result also reports the torque the actuators put on every non-target coordinate (`support_torque_Nm`, assumed absorbed by the ideal supports) and the demand left to the human (`unassigned_demand_Nm`).
  - Pipeline, report and CLI: `PoseResult.coupled`, one `coupled <pose>:` CLI line per pose, new `coupled_*` rows in `per_pose.csv`, one row per actuator and pose in `series.csv`. New case `cases/first_case_coupled_synthetic.json` (three placeholder dorsal mounts).
- Measured on the real model (first-case pose, load and demand coordinates; placeholder mounts `mcp-dorsal`, `pip-dorsal`, `dip-dorsal`; synthetic hardware; all `synthetic_fixture`):
  - Status `exact`, diagnostics none, rank 3; forces 12.4528, 14.9092 and 4.23206 N, each equal to its joint's torque divided by its leverage to about 3e-9 relative.
  - Residual about 2e-11 N·m (solver round-off). `MCP2_lateral` support torque 0.0475 N·m (the dorsal MCP mount loads it); the other non-target coordinates are 1e-8 or less (round-off).
  - The preserved-reference check ran on this pose and passed (0 N·m difference). Feasibility `feasible` for the modelled checks, label `synthetic_fixture`.
  - A PIP 0 to 90 degree coupled sweep (step 30) shows the set stays exact at 0, 30 and 90 degrees but is approximate at 60 degrees (pip-dorsal needs about 41 N against the 20 N rating, so the fit holds it at 20 N). `pip-dorsal` changes from push (+8.5 N at grid-0002) to pull (-13.5 N at grid-0004): reported as a `force_direction_change` warning.
- Decisions (Rulings 1-17 in the S7 ledger; change any you disagree with):
  - Candidates are not alternatives in a coupled run: each keeps its geometry and any error of its own, and the verdict lives in the pose's `coupled` block. No summaries and no comparison are made (`post_processing` says `not_applicable`, with the reason, and it is not a failure). A candidate with an error is `unassessed`, as in a single run; healthy ones are `not_applicable`.
  - `CoupledSolution` carries a `source` (the weakest of the mounts and the hardware) and a `message`. It never says `computed` for synthetic mounts or hardware.
  - If any candidate's geometry fails the set is not solved on the survivors (a subset is a different problem); every actuator's force is `null` and the failing one is named.
  - On a multi-pose coupled run every result carries an `unassessed` `motion_wide` check (stroke and speed are not checked), so no pose reads `feasible`.
  - Zero leverage is judged per actuator against all targets and per row of the matrix, not per target per actuator (the old warning was a false alarm for a diagonal set). One near-zero rule everywhere: `|R| < 1e-6 m/rad` is no leverage.
  - A dead target row with a tiny demand stays `approximate` (only an accepted exact solve is `exact`): honest and pessimistic in a degenerate case. Parked. (Un-parked on 2026-11-28: see the top entry.)
  - In an approximate result an actuator sitting on a bound has its direction and force-limit checks `unassessed` (the required force is not known); series rows carry `approximate_bounded_fit_not_required_force`.
  - Coupled sweeps report per-actuator direction changes between exactly solved poses (a warning with the sampling note). Sampling sensitivity refuses a coupled case.
  - Commit trailers name the implementer's model (Sonnet).
  - Left for Michael (existing convention, both solvers): an `OK:` head line can appear above an `infeasible` verdict, because feasibility never sets the exit code.
- Tests: 1247 passed, 0 skipped, 0 failed (`--require-opensim`, model set, local). CI-like pass without the model: 1139 passed, 108 skipped. CI: see PR.
- Last commit: see `git log --oneline -1`. No checkpoint tag: CP5 comes after Task 20.
- Next: S8 = Task 20 (the verification and handover pack, then CP5).

## 2026-11-26 - post-processing errors made visible (branch `fix/visible-post-processing-errors`, one PR)
- When `summarise_run` or `compare_candidates` fails the run still completes and the bundle is written, as before. What changed is how visible it is:
  - The CLI head line is `COMPLETED WITH POST-PROCESSING ERRORS: n pose(s) run, summaries not made[, comparison not made] [source]`, never `OK:`. Head order: FAILED, REFERENCE MISMATCH, PARTIAL, candidate errors, post-processing errors, OK. When a higher head wins, a `POST-PROCESSING ERRORS: ...` line follows it directly.
  - `report.json` has a top-level `post_processing` object: `summaries` and `comparison`, each `{"status": "ok" | "failed" | "not_applicable", "reason": str | null}`. `reason` is the failure message (never empty). `not_applicable` means no candidates (reason `null`) or, since the coupled solver, a coupled run (reason says candidates are solved together, not compared). A single-pose run with a candidate still gets both, so it is `ok`.
  - If the summaries fail the comparison is also recorded as `failed` (reason `summaries were not made`), because there is nothing to compare. So the head names both; "summaries only" cannot happen from the pipeline.
  - A `summarise_run` that returns `[]` for a case with candidates, without raising, is also a failure (reason `no summaries produced`, logged as `summaries not made: no summaries produced`).
  - The existing `note:` / log lines are unchanged.
- Exit code stays 0 for this case (codes 0-6 are fixed by the spec). **Michael: a dedicated exit code (7) is available for post-processing errors if you want one; it needs your approval.** (Resolved 2026-11-26: approved; exit 7.)
- `compare_candidates` is now guarded like `summarise_run`: an unexpected exception (not only a `GripLabError`) logs `comparison not made: unexpected error: <Type>: <msg>`, leaves the comparison `None` and the run completes with the bundle written. Before, it aborted the run (exit 1, no bundle).

## 2026-11-26 - post-S6 review fixes (branch `fix/post-s6-review`, one PR)
A final review of `main` after S6 found the items below; this PR fixes them. No new feature.
- Behaviour changes (each written test-first):
  - Sampling sensitivity: a fine-run direction change is "new" only if no coarse-run change interval brackets it. The interval runs from the previous solved pose to the change pose (closed range for one varied coordinate, per-coordinate bounding box for several). On the planar fixture the fine flip at 32.5° is the coarse flip (30°, 35°] seen more closely, so it is no longer reported as new; a pair of flips that fall between two agreeing coarse samples still is. Zero leverage stays matched by value: it belongs to one pose, not to a step between two. README and the direction-change warning now say that on a multi-coordinate grid the run order can also change at a product wrap-around.
  - `summarise_run` is guarded like the comparison: an exception leaves the finished poses, sets summaries to `[]` and the comparison to `None`, logs `summaries not made: ...` (an unexpected error says so) and the bundle is still written.
  - `pose_range.duration_s <= 0` is refused (`INVALID_INPUT` at `pose_range.duration_s`); before, 0 was accepted and treated as untimed.
  - `series.csv` gains one `<coord>_<unit>` column per varied coordinate (for example `PIP_flex_deg`) with the requested value on every row, failed poses included. An explicit pose lacking the coordinate has an empty cell and a status reason (`missing_field` unless the row already has one).
- Refactor (no behaviour change): the shared field parsers moved from private helpers in `core/case.py` to public names in `core/parsing.py`; `case.py` and `sweep.py` both import from it. The lazy import of `sweep` inside `case.py` stays, because `sweep` still needs the case dataclasses.
- Tests: `test_sweep_cases_expand_to_twenty_poses` no longer needs OpenSim or the model, so CI now validates the two committed sweep case files.
- CI: a floor (fails under 1150 passed or over 150 skipped, raised from 900 in the 2026-11-28 review fixes; `.github/scripts/check_test_floor.py`), a `windows-latest` job next to `ubuntu-latest` (Python 3.12), and numpy and scipy versions printed in the log (still unpinned).
- Docs: README M2 row names checkpoint `cp-4`; `AGENTS.md` Commands block adds `export PYTHONPATH=src` and explains why (the env's editable install points at the main checkout), Layout lists `sensitivity.py` and `core/parsing.py`, and the status line says M0–M2 are done and M3 (Task 19) is next.
- Tests: 1122 passed, 0 skipped, 0 failed (`--require-opensim`, model set). Without the model (CI-like, run locally with OpenSim installed): 1016 passed, 106 skipped.

## 2026-11-26 - S6 (Tasks 17-18) done; CP4 passed; M2 done
- Tasks done in S6:
  - 17: pose sweeps. A case can carry `pose_range` (`independent_grid` or `coordinated`, with an optional `duration_s`). The poses are expanded at parse time and run after the explicit ones. Each candidate gets a `CandidateSummary`:
    - peak push and pull, length range and stroke, worst residual and its pose;
    - direction changes (a warning with pose IDs, never a failure);
    - length rate only on a timed coordinated path;
    - summary checks and feasibility; the source label;
    - the note "discrete samples only; no continuous-motion guarantee".

    `series.csv` is now written as a plot-ready table, one row per candidate per pose; failed poses keep empty cells with a reason. New cases: `cases/first_case_pip_sweep.json` (load fixed in the world) and `cases/first_case_pip_sweep_bodyload.json` (load on the fingertip, turning with it). Each runs 20 poses (1 explicit + 19 grid).
  - 18: candidate comparison and sampling sensitivity.
    - `core/compare.py` ranks only `feasible` candidates, by peak force and then stroke. Infeasible candidates go to `ineligible` with their real reasons; unassessed ones are listed but never ranked. The label is always "best among tested candidates", and the rationale names the objective, the eligibility rule, the unmodelled checks and the source.
    - `sensitivity.py` reruns a sweep at a finer step and reports how much the peak and stroke change, and any new flip or zero-leverage poses.
- Measured on the real model with the placeholder `pip-dorsal` mount and synthetic hardware (all `synthetic_fixture`):
  - The force switches from push to pull at grid-0015 (PIP 70°). Peak push is 98.8 N, peak pull 228.8 N, stroke 6.18 mm. The verdict is `infeasible` (`force_limit_exceeded`), so nothing is ranked. Near the switch the leverage is almost zero, so the force needed blows past the 20 N rating.
  - With the load on the fingertip (body frame), the PIP torque is constant across the sweep (0.0544628 N·m, spread about 3e-11). With the load fixed in the world (ground frame), it varies from 0.0318 to 0.0550 N·m.
  - On the analytic finger, halving the step from 5° to 2.5° raises the peak force from 72.1 N to 712.2 N. A coarse grid steps over the force spike near the zero crossing, and the sensitivity check is meant to catch exactly that.
- CP4 (fresh reviewer, spec + plan + `cp-3..HEAD` only) confirmed all four criteria by running and reconciling bundles by hand. It raised one Important finding, now fixed: a timed sweep's length rate was never compared with the hardware speed rating. There is now a summary `speed` check: `fail` over the rating, `unassessed` with no rating, `not_applicable` without a timed path. Its minors are fixed too:
  - the direction-change wording;
  - the CLI shows "unknown" when no force was solved;
  - "failed for this candidate" wording;
  - the README;
  - incomplete runs give no numeric sensitivity change;
  - a failed candidate never claims `computed` on the analytic backend.
- Decisions made in S6 (change if you disagree):
  - Direction changes are counted in run order, so the explicit pose comes first. A jump from the explicit pose to the grid start can show as a change. It is a warning only, and the wording says so.
  - Stroke is `null` with fewer than two known lengths.
  - Speed only counts the timed path poses. Pairs with zero or negative time steps are skipped, and a failed path pose gives no speed.
  - A timed sweep with no speed rating is `unassessed` and cannot be ranked.
  - Refining a coordinated path uses samples = (samples − 1) × factor + 1, so the old samples stay on the new path.
  - An unknown peak force is never ranked; a real zero peak stays 0.
  - If the comparison cannot be made, the run still completes; the log says `comparison not made: ...`.
  - The explicit `ref` pose (PIP 45°) also appears as `grid-0010`, as the plan specifies.
- Process change (Michael, 26 Nov): every change now lands as a pull request and merges only when CI is green. GitHub Actions CI was added in PR #1; it runs the suite without OpenSim. The local `--require-opensim` run remains the real-model gate.
- Tests: 1102 passed, 0 skipped, 0 failed (`--require-opensim`, model set), on the branch rebased onto `main` with CI. CI (no OpenSim, no model): 993 passed, 109 skipped on the merged head (run 45869625234).
- Last commit: see `git log --oneline -1`. Tag `cp-4` marks the end of S6.
- Next: S7 = Task 19 (coupled multi-joint solver).

## 2026-11-26 - S5 (Tasks 15-16) done; CP3 passed; review minors fixed
- Tasks done in S5:
  - 15: the end-to-end mounting run. The pipeline now evaluates every candidate at every pose (geometry, single-joint force, limit checks, feasibility), isolates a failed candidate from the others, and writes candidate rows to `per_pose.csv` and candidates (with a verdict that names the mount and hardware sources) to `report.json`.
  - 16: the OpenSim cross-check and the preview export. On the real model the placeholder `pip-dorsal` mount needs +14.909 N (a push) at the first-case pose, labelled `synthetic_fixture` (placeholder mount, placeholder hardware). OpenSim's own path-actuator component agrees with griplab's transmission R to about 1e-11 m/rad (joint torque per newton of actuator force), with `P2P_PUSH_SIGN = +1`. The preview export of the mount is covered by tests, including rollback edge cases.
- CP3 (fresh reviewer): passed. The Minors below are fixed in the commit `fix: CP3 review minors`:
  - The `residual_torque:<coord>` CSV row no longer says `ok` when the residual check failed. Its status follows the check (`ok` for pass, `fail`, `unassessed`) and a failed check gives its reason.
  - Each candidate in `report.json` has its own `source` (the weaker of its mount and the hardware, the same rule as the required-force row; an errored candidate has its declared mount source). The report's top-level `source` is the demand source, and the report docstring says so.
  - `run --out` is refused under `reference/` (exit 2, before anything is written), like `smoke` and `audit`.
  - A completed run with failed candidates is headed `COMPLETED WITH CANDIDATE ERRORS: n pose(s) run, ..., k candidate(s) failed [source]`, not `OK:`. The exit code stays 0. Head order: FAILED, REFERENCE MISMATCH, PARTIAL, candidate errors, OK.
  - `hardware_is_synthetic` ignores letter case.
  - `docs/reproducibility-notes.md` records that a result can depend at about 1e-9 relative on the previously evaluated pose.
- Decisions made in S5 (change if you disagree):
  - A direction the actuator cannot supply gives residual = the whole demand (tau), the force stays at its full value and the candidate is `infeasible`.
  - All candidates at a pose start from the same saved state (`save_state`/`restore_state`), so candidate order does not change a result.
  - A failed candidate does not change the exit code (0). It is shown in the head line (`COMPLETED WITH CANDIDATE ERRORS`), the summary lines and the report.
  - Hardware is synthetic when its source starts with `synthetic`, in any letter case.
  - The required-force row's source is the weaker of the mount and the hardware (synthetic hardware gives `synthetic_fixture` even for a computed mount).
- Tests: 938 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1`. Tag `cp-3` marks the end of S5 (after the CP3 fixes).
- Next: S6 = Tasks 17-18 (pose sweep and candidate comparison), then CP4. Compare sweep results with tolerances, never exact equality.

## 2026-11-25 - S4 (Tasks 12-14) done: actuator geometry, force solver, limit checks
- Tasks done in S4 (pure maths in `core/`; nothing is wired into the pipeline yet; Task 15 does that):
  - 12: `core/actuator.py`, actuator geometry. Given the two attachment points A and B, it computes:
    - the length L;
    - the direction e from A to B;
    - the signed leverage R per joint (how far the actuator length changes per radian of joint motion, so torque = R × force).

    R is checked against an independent finite-difference dL/dq. Warnings are raised for no leverage, zero leverage on the target joint, and torque on non-target joints.
    - On the real model at the first-case pose the placeholder `pip-dorsal` mount gives L = 35.69 mm and R_PIP = +0.0036351 m/rad.
    - `dip-dorsal` gives R_DIP = +0.0054407 and `mcp-dorsal` gives R_MCP = +0.0059327. All three match the plan's seed values.
    - `mcp-dorsal` also loads `MCP2_lateral` (R = +0.0038), so it is flagged `NON_TARGET_TORQUE`.
    - The pose is restored after each calculation; measured change is 6.7e-17 rad.
  - 13: `core/solver1d.py`, the single-joint force solver: `f = tau / R`.
    - The required force is never clamped. A pull needed from a push-only actuator is reported at its full value as `infeasible`.
    - Zero leverage gives force `null` with reason `zero_leverage`, never 0.
  - 14: `core/feasibility.py`, per-limit checks: force limit, length range, stroke, residual, direction. It also lists the not-modelled checks (collision, clearance, buckling, bracket loads, skin pressure, comfort).
    - Overall feasibility: any `fail` makes the result `infeasible`; otherwise any `unassessed` makes it `unassessed`. It is `feasible` only when every modelled check passes.
    - Unknown limits are never `pass`, and every unknown check carries a reason.
- How the work ran: Tasks 12 and 13 were built at the same time in separate git worktrees; Task 14 followed once 13 landed. Each task had its own review and fix round; all re-reviews approved.
- The placeholder real-model mounts (`pip-dorsal`, `dip-dorsal`, `mcp-dorsal`) now live in `tests/fixtures/seeds.py` with the plan's numbers. Tasks 15/19 move them into case files unchanged.
- S4 review fixes:
  - Zero leverage keeps its cause. `check_direction` now FAILs with `zero_leverage` when the solver reports it, so the overall verdict names it (before, only `residual_exceeds_tolerance` showed). `unknown_reason` is now keyword-only and required on every limit check (force, length, stroke, residual): the caller must name the upstream cause, with no default. Tests build Task 15's exact check list for zero leverage, forbidden direction, unknown load and the feasible case.
  - Decision Michael can change: in a forbidden direction (for example a pull needed from a push-only actuator) the force stays at the full required value, but produced torque is 0 and the residual is the whole demand. The actuator cannot supply any of it, so the residual check fails too. The verdict is still `infeasible` / `direction_not_allowed`.
  - `solve_single_joint` takes a keyword-only `unknown_reason` (default `assistance_unresolved`) for an unknown demand, so Task 15 can pass `load_unknown`.
  - Pose restore after `actuator_geometry` is not bit-exact: restoring reassembles the model, and dependent coordinates can drift by about 1e-16. Callers that need bit-identity re-set the pose before each candidate; Task 15 will do so.
  - Smaller fixes: the cross-check has a PASS message; a single pose is `not_applicable` for stroke even when its length is unknown; empty `target_coordinates` is `invalid_input`; zero ratings and limits are tested; real-model lengths are asserted (dip-dorsal 25.34 mm, mcp-dorsal 38.79 mm).
- Tests: 865 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1`.
- Next: S5 = Tasks 15-16 (end-to-end mounting run, OpenSim actuator cross-check), then CP3 and tag `cp-3`.
- Decisions made in S4 (change if you disagree):
  - A force of exactly 0 counts as `pass` on the force limit even when the actuator's ratings are unknown, because no force cannot exceed any rating.
  - Stroke allows 1e-12 m of floating-point slack (0.07 − 0.01 is slightly more than 0.06 in floating-point arithmetic).
  - With no modelled checks at all, overall feasibility is `unassessed` (reason `not_modelled`), never `feasible`.
  - Every limit check that can see an unknown value takes a required `unknown_reason`: the caller always passes the real upstream cause (for example `zero_leverage` or `load_unknown`); there is no default.

## 2026-11-25 - S3 (Tasks 10-11) done; CP2 passed; M0 done
- Tasks done in S3:
  - 10: `results.py` (`CandidateResult`, `PoseResult`, `RunResult`; `partial`/`n_failed_poses` derived from failed poses) and `report.py` (`build_report`, `to_jsonable` with no NaN/inf and -0.0 written as 0, `input_sha256`, `write_bundle`). A bundle is built in `.tmp-<run_id>` and renamed into place. `COMPLETE.json` is written last and only for completed runs. An existing run folder or temp folder is never touched. An unknown CSV value must carry a status and a reason.
  - 11: `pipeline.py` (preflight of every name before any pose; per-pose errors kept; every pose failing = failed run) and `cli.py` (`griplab smoke | audit | run`; exit codes 0/1/2/3/4/5, plus 6 added later for a reference mismatch; `PARTIAL: n of m poses failed`). Also `docs/deployment-scope.md`.
- **M0 done:** `griplab run cases/first_case_load_only.json` on the local model gives holding torques 0.0739 / 0.0542 / 0.0230 N·m (MCP / PIP / DIP). These are bit-identical to the preserved reference (difference 0.0), labelled `computed`, model hash `match`.
- CP2 (fresh reviewer, most capable model, spec + plan + `cp-1..HEAD` only): passed. All four CP2 criteria were checked by running, not just reading. One Important finding is fixed: a reference mismatch was visible only inside `report.json`. Now it gets a CSV row, a summary line, and a first line `REFERENCE MISMATCH: ...`. Minors fixed: the declared `model.reference_sha256` must equal the original model hash in `reference/first-case/wrist-model-manifest.json` (otherwise exit 2), and a run with no load no longer says "computed".
- After CP2, a second independent review of S3 led to these fixes:
  - **The summary never says "computed" for synthetic or reference data.** An analytic run now prints `OK: 1 pose(s) run [synthetic_fixture]`.
  - A reference mismatch no longer prints "OK". The line reads `COMPLETED WITH REFERENCE MISMATCH: ...` instead. It now exits with code 6 (see below).
  - A run folder created by another process at the last moment gives exit 2, not 1.
  - The FAILED line counts every pose in the case and logs the poses that were not run.
  - `smoke`/`audit` refuse to write inside `reference/`.
  - The `reference_regression` row is labelled with the run's source.
  - The log says why a declared reference was not compared.
- Tests: 717 passed, 0 skipped, 0 failed (`--require-opensim`, model set).
- Last commit: see `git log --oneline -1`. Tag `cp-2` is at `20be0ac`. The review fixes above come after the tag.
- Next: S4 = Tasks 12-14 (geometry/leverage, force solver, limit checks; pure maths).
- Decisions for Michael (change if you disagree):
  - **Exit code 6 (decided by Michael): a completed run whose preserved-reference check fails exits 6.** If more than one applies, the order is: failed run 1, then reference mismatch 6, then partial 5, then success 0. The bundle and `COMPLETE.json` are still written; the mismatch is recorded inside.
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
