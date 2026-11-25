# Grip Lab backend — design

Date: 25 November 2026. Owner: Michael. Requirements source: `Grip_Lab_Team_Tasks.xlsx` (sheet "Tasks", groups G0–G11), re-scoped as a one-person repository.

## Intent

Given a hand pose, an external load and a direct linear actuator's two attachment points, the tool works out:

- the axial actuator force needed to assist a finger joint;
- why a candidate fails, if it does;
- how the tested candidates compare across poses.

It is a static, external-load-only engineering tool. It is **not** a validated simulation, a motor selection or a safety result.

Michael is building the whole G0–G11 board alone, in a new repository that he owns. It builds on his own progress: the G1.1/G1.2 environment and smoke test, and the first-case reference. It does not follow the team repository's process (Hermes workflow, lab log, decision IDs, docs-only PRs). Teammate branches are ignored.

## Goals

- One reproducible command, `griplab run case.json`, that goes from validated input to a result bundle (G10).
- Reproduce the first-case reference torques from standalone Python (G1–G3).
- Single-joint PIP force for a candidate (G4, G5), cross-checked against an OpenSim force component (G6).
- Per-criterion feasibility (G7), pose sweeps and candidate comparison (G8), and a coupled multi-joint/multi-actuator solver (G9).
- A layered test suite that separates numerical correctness, real-OpenSim execution and physical validity (G11).

## Non-goals and anti-goals

**Non-goals:**

- No UI and no HTTP server (G10.2: CLI/file first).
- No dynamics, speed or power without time-parameterised input (G8.8). The model's masses and inertias are all zero.
- No automatic candidate search (G8.7 scopes it separately). Candidates are manual only.

**Anti-goals.** It counts as a failure even if it runs when it does any of these:

- exports a failed or unknown value as `0`;
- labels reference or synthetic numbers as `computed`;
- clamps a force and calls the result a success;
- reports a candidate as feasible while any modelled check is unassessed or failing;
- treats a dependent coordinate as independent.

## Conventions (G0.3–G0.7)

These were adopted in the old repo as D-008 to D-010.

- **Units.** Input and display use deg, N, N·m, m, and mm for hardware lengths. Internally everything is rad, m, N, N·m. Values are converted once at input, and the original values are kept in the snapshot.
- **Frames.** The force is in ground for the first case. Its frame can be chosen per case: `ground` or a body. The contact point is local to `Iphalanx3`. Each attachment point is local to its own body. Points are transformed with translation; vectors are only rotated.
- **Signs.** Positive actuator force is push. With `e` pointing from A to B:
  - `F_A = -f e` and `F_B = +f e`
  - `tau_act = R f` and `tau_hold = -J^T F_ext`
  - `residual = tau_assist - tau_act`
  - torque sign follows the named OpenSim coordinate.
- **States.**
  - Execution: `not_run`, `running`, `completed`, `failed`.
  - Check: `pass`, `fail`, `unassessed`, `not_applicable`.
  - Feasibility: `unassessed`, `feasible`, `infeasible`, `not_applicable`.
  - Source: `computed`, `reference`, `synthetic_fixture`.
  - `hardware_source` is recorded separately. Unknown is `null` with a reason; a real zero is `0`.
- **Numerical defaults (G0.3).** Each can be overridden per case.
  - Derivative steps: 1e-5 and 5e-6 rad.
  - Step check: `|Δτ| ≤ 1e-6 + 1e-4·|τ|` N·m.
  - Residual tolerance: 1e-6 N·m.
  - Minimum endpoint separation: 1e-6 m.
  - Near-zero R threshold: 1e-6 m/rad.
- **Synthetic hardware profile `synthetic-actuator-v0`.** Push/pull 20/20 N, pin length 20–70 mm, stroke 50 mm, speed null, source `synthetic_test_only`.

## First case (G0.1)

- **Case:** `wrist-pip-static-001` on the `Wrist_Model`.
- **Pose (deg):** MCP2_flex 30, PIP_flex 45, DIP_flex 20. Elbow_flexion, pro_sup, MCP2_lateral, thumb_abd, thumb_flex, deviation and flexion are all 0.
- **Load:** `[0,-1,0]` N in ground, on `Iphalanx3` at local `[0.001614,-0.023009,0.004969]` m.
- **Scope:** zero human contribution, and 100% of the external-load-only PIP demand assigned to the device. Other coordinates have ideal supports. Weight, inertia, muscle, passive forces and contact are excluded.
- **Preserved reference holding torques (N·m):**

  | Joint | Torque |
  |---|---|
  | MCP | 0.07387905298639197 |
  | PIP | 0.05419663648975614 |
  | DIP | 0.023025192585901518 |

- **Contact point in ground:** `[0.08301593223211562, 0.6217045645128026, 0.1398503476908885]`.

## Facts established on 25 November 2026

- **Model fingerprint.** Michael's `wrist.osim` (SHA-256 `b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa`) differs from the lead's original (`66488a78…`), probably because it was re-saved. On this machine, with OpenSim's default assembly settings, it reproduces the reference contact point (error 0.0) and all three reference torques **bit-for-bit**. With the plan's tighter `assembly_accuracy` of 1e-12, the torques agree to 5.6e-11 N·m, so the regression tolerance is 1e-9.
  - Policy: a case declares the expected hash, and the report records both hashes. The original reference is never overwritten.
- **Joints.** PIP is a CustomJoint from `Iphalanx1` to `Iphalanx2`. MCP2 goes from `metacarpal2` to `Iphalanx1`, and DIP from `Iphalanx2` to `Iphalanx3`.
- **Coordinates.** There are 14: 10 independent and 4 dependent. The dependent ones (`rotaxis_auxprfem_r3`, `auxprfem-auxprrud_coord`, `auxprrud_auxdrfem_r3`, `auxdrfem_auxdrrud_r1`) are driven by 4 CoordinateCouplerConstraints in the wrist chain.
- **Forces and mass.** The model has 25 forces (muscles), and all masses and inertias are zero.
- **Environment.** The `exo-opensim` env (Python 3.12.16, OpenSim 4.6, NumPy 2.4.6) works on this machine.

## Approaches considered

1. **A two-layer Python package (chosen).**
   - `griplab.core` holds pure NumPy maths behind a `KinematicsBackend` interface, tested against an analytic planar finger.
   - `griplab.osim` is a thin OpenSim implementation of the same interface, plus the force-component cross-check.
   - Most checks become fast, independent tests. Real-model tests sit behind a pytest marker.
2. **Copy and strip the old repo.** Rejected: it keeps the documentation-process weight and buys little, since almost no code existed.
3. **Run everything through OpenSim.** Rejected: every test would need conda and the model, and the independent analytic cross-checks (G4.6, G11.2) would be awkward.

## Decided "how"

- **Repository.** A new git repo at `Prosthetics_research/griplab/`, kept local until Michael says to push. It uses the src layout (`src/griplab`), pytest and Python 3.12.
- **Environment.** A new conda env `griplab`, built from the G1.2 lockfile plus `pytest` and `scipy`, with its own exported lockfile. `exo-opensim` is left untouched.
- **Model path.** The model file stays outside the repo. Its path resolves in this order: the `--model` flag, then the case's `model.path`, then the `GRIPLAB_MODEL` environment variable.
- **Input.** A JSON case file, validated in Python with strict JSON parsing (NaN, Infinity and duplicate keys are rejected). There is no jsonschema dependency (YAGNI); the old G0 contract docs are reference material only.
- **Attachment seeds (revised 25 Nov after the audit).** The sheet's seeds (`[-0.020,0.010,0]` / `[0.020,0.010,0]`) assume x runs along the bone. On this model each phalanx runs along local **−y**. The flexor tendons (FDS, FDP) sit at local **+x** and the extensor (EDC) at **−x**, so **dorsal is −x**. Taken literally, the sheet's seeds would put A behind the MCP joint.
  - The replacement placeholder dorsal seeds below were probed read-only on the local model at the first-case pose. All are `synthetic_fixture` until real mounting data exists (G0.2).

    | Seed | A (body, local m) | B (body, local m) | L at first case | R at own joint |
    |---|---|---|---|---|
    | `pip-dorsal` | `Iphalanx1` `[-0.0095,-0.030,0.008]` | `Iphalanx2` `[-0.010,-0.012,0.0]` | 35.7 mm | PIP +0.003635 m/rad |
    | `dip-dorsal` | `Iphalanx2` `[-0.008,-0.018,0.004]` | `Iphalanx3` `[-0.006,-0.008,0.0]` | 25.3 mm | DIP +0.005441 m/rad |
    | `mcp-dorsal` | `metacarpal2` `[-0.014,-0.050,0.045]` | `Iphalanx1` `[-0.010,-0.015,0.008]` | 38.8 mm | MCP +0.005933 m/rad |

  - Each seed has R = 0 at the other two finger joints. They can still load coordinates outside MCP/PIP/DIP: `mcp-dorsal` has R ≈ +0.0038 m/rad on `MCP2_lateral`. Geometry is therefore computed over every independent coordinate, and any such torque is reported as `NON_TARGET_TORQUE` / support torque.
  - The original sheet seeds are not used as candidates.
  - `pip-dorsal` R_PIP is +0.0100 at 0°, +0.0059 at 30°, +0.0013 at 60° and −0.0033 at 90°. So the force direction flips between 60° and 90° on the real model.
- **G9 solver.** When an exact bounded solution exists, it minimises total force magnitude (L1, using `scipy.optimize.linprog`). Otherwise it falls back to bounded least squares (`scipy.optimize.lsq_linear`), labelled `approximate` and reported with its residuals.
- **Run output.** Each run writes a bundle directory containing `report.json`, `per_pose.csv` and `series.csv`. `COMPLETE.json` is written last, atomically. A run never overwrites an existing directory.

## Builder-check resolutions (25 November 2026)

- **G9 problem definition (Claude's call).**
  - The rows are the case's `scope.target_coordinates`, a subset of the backend's independent coordinates. Every other independent coordinate stays on an ideal support, as in the first case.
  - `tau_assist` per row = `assist_fraction × (tau_hold − human_contribution)`, with the human contribution set per coordinate. An unknown contribution leaves that row unresolved, and the solve is `unassessed`.
  - A coupled case lists several candidates, and they act together as the actuator set.
  - Synthetic actuators are allowed for testing, labelled `synthetic_fixture`. They are the three dorsal seeds `mcp-dorsal`, `pip-dorsal` and `dip-dorsal` (see "Attachment seeds" below).
  - A single actuator between adjacent bodies only produces torque at its own joint. That is expected, and the solver tests cover it.
- **Feasibility verdicts (Claude's call).**
  - Stroke on a single pose is `not_applicable` (`SINGLE_POSE`), so a single-pose candidate can be `feasible`.
  - Candidates using synthetic mounts or synthetic hardware are evaluated normally. The verdict line always carries the sources, e.g. "feasible — synthetic mount, synthetic hardware". The `geometry.source` and `hardware_source` fields keep them machine-readable.
- **Ranking objective (Claude's call).** Rank by minimum peak absolute force, with ties broken by minimum stroke, among `feasible` candidates only. Unassessed and infeasible candidates are listed and never ranked.
- **Case-file format (Claude's call).** It is a new format, `griplab-case/0.1`, defined in the plan (Task 3). Old G0 examples do not need to validate.
  - Candidates and hardware are written inline.
  - Overrides of the numerical defaults go under `tolerances`.
- **Model hash (already decided).**
  - The case declares the expected hash.
  - A mismatch stops the run with `model_hash_mismatch`, unless the case sets `allow_hash_mismatch: true`. In that case the run continues, and the report records both hashes and `hash_status: mismatch`.
  - The reference comparison runs only when the inputs equal the reference inputs. Its pass or fail is evidence of equivalence, so a different but equivalent model can still show a pass.
- **Load across a pose sweep: DECIDED by Michael on 25 November, choosable per case.**
  - The load's `force_frame` is either `"ground"` (fixed in the world, like gravity) or a body name such as `"Iphalanx3"`. A body frame keeps the force fixed relative to that body, so it rotates with the fingertip like a contact force.
  - The application point is always body-local, so it moves with the body.
  - The first case stays `ground`.
  - Every report states the frame used.
- **Multi-joint solver details (revised after the audit).**
  - Diagnostics are:
    - `UNDER_ACTUATED` when the number of actuators is less than the number of rows;
    - `OVER_ACTUATED` when it is greater;
    - `RANK_DEFICIENT` when rank < min(shape);
    - `NON_UNIQUE` when rank < the number of actuators.
  - A coupled verdict passes every per-actuator check through the same `overall_feasibility` as the single-joint path: length range, dL/dq cross-check, force limits and residual on each row.
  - It reports two further quantities:
    - the support torque, i.e. the actuator torque on non-target independent coordinates, which the ideal supports absorb;
    - the unassigned demand, `(1 − assist_fraction)·(hold − human)`.
  - A rating of 0 N is a real limit, not "unlimited".
- **Partial runs.** A run in which any pose failed is `completed` with `partial: true` and `n_failed_poses`. The CLI exits with code 5, so it cannot pass as a clean success.

## Left to the builder

- Internal helper names beyond the plan's interfaces.
- CSV column order beyond the listed fields.
- Log formatting.

## Needs a human (cannot be automated)

- G0.2: the real attachment mapping.
- G11.6: reproduction on a second computer.
- G11.7: physical review of contact and attachments.
- G11.8: running the bench check (the build writes its protocol).
- Approving the numerical tolerances as final.
