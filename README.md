# griplab

A static finger-actuator force calculator built on the OpenSim `Wrist_Model`.

You give it a hand pose, an external load on the fingertip, and the two points where a straight
(direct linear) actuator is attached to the finger. It tells you:

- the joint torques needed to hold the load;
- the axial force the actuator must supply (push or pull) to assist the target joint;
- the torque the actuator cannot supply (the residual);
- a `pass` / `fail` / `unassessed` result for each limit (force rating, length range, stroke,
  direction, residual), and an overall verdict for the mount.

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
| M2 | Pose sweeps, direction-flip warnings, peak force/stroke, ranking of feasible candidates | Next |
| M3 | Coupled multi-joint solver (several targets, several actuators) | Planned |
| V | Verification and handover evidence pack | Planned |

The test suite has 938 tests: 0 skipped, 0 failed with `--require-opensim` on the real model.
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
| `tolerances` | Optional overrides of the numerical defaults. |

### The result bundle

Each run writes a new folder `<out>/<run_id>/`. An existing folder is never overwritten.

| File | Contents |
|---|---|
| `report.json` | The full record: input snapshot and hash, model and environment identity, per-pose demand, per-candidate geometry, solution, checks and verdict, logs. |
| `per_pose.csv` | One row per output: holding torques, required force, residual, actuator length, leverage per coordinate. Each row has a status, reason and source. |
| `series.csv` | Reserved for pose-sweep series (Stage M2). |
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

If more than one applies, the order is 1, then 6, then 5, then 0. A failed candidate mount does
not change the exit code. The first summary line then reads
`COMPLETED WITH CANDIDATE ERRORS: …`, and the error is in the CSV and the report.

## Tests

    export GRIPLAB_MODEL=/path/to/wrist.osim
    python -m pytest -q                        # OpenSim tests skip without opensim or the model
    python -m pytest -q --require-opensim      # those skips become failures

The suite has three layers:
- numerical correctness on an analytic planar finger, with values worked out by hand;
- real OpenSim execution on the wrist model;
- honesty rules, such as labels, nulls and no clamping.

## Limits

- **Static only.** There is no dynamics, speed or power, because the model's masses and inertias
  are zero and poses carry no time.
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
                   force solver, feasibility checks, analytic test finger
      osim/        OpenSim layer: model loading, audit, kinematics backend, actuator cross-check
      pipeline.py  runs a case pose by pose and candidate by candidate
      report.py    builds report.json and the CSVs; writes the bundle atomically
      cli.py       the griplab command
    cases/         example case files
    reference/     preserved first-case reference (read-only)
    tests/         the test suite
    docs/          progress, reproducibility notes, OpenSim actuator notes, deployment scope

Project rules for contributors and agents are in [`AGENTS.md`](AGENTS.md).
