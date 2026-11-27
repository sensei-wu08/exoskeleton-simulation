# griplab

[![CI](https://github.com/sensei-wu08/exoskeleton-simulation/actions/workflows/ci.yml/badge.svg)](https://github.com/sensei-wu08/exoskeleton-simulation/actions/workflows/ci.yml)
![Python 3.12](https://img.shields.io/badge/python-3.12-blue)
![OpenSim 4.6](https://img.shields.io/badge/OpenSim-4.6-orange)

griplab works out how hard a straight actuator fixed to a finger must push or pull to help the
finger hold a load. You give it a hand pose, a force on the fingertip and the two points where the
actuator is attached; it tells you the force needed and whether your actuator can supply it. It
uses the OpenSim `Wrist_Model` and looks at still poses only (static, external load only). It was
built for the Grip Lab prosthetics research, to size a finger-exoskeleton actuator on paper before
any hardware is bought or tested.

It is not a validated simulation, a motor selection or a safety result.
Its results are not approval for powered testing on a person.

A real run on the model, with a placeholder mount and a synthetic test actuator
([explained below](#a-worked-example)); `ref` at the start of each line is the pose's name:

    $ griplab run cases/first_case_pip_synthetic.json --out results
    OK: 1 pose(s) run [mount synthetic_fixture, hardware synthetic_test_only]
    ref  holding_torque:MCP2_flex: 0.0738791 N·m [ok]
    ref  holding_torque:PIP_flex: 0.0541966 N·m [ok]
    ref  holding_torque:DIP_flex: 0.0230252 N·m [ok]
    ref  assistance_target:PIP_flex: 0.0541966 N·m [ok]
    ref  reference_regression: 0 N·m [pass]
    ref pip-dorsal PIP_flex: 14.9092 N (push) — feasible — synthetic mount, synthetic hardware
    comparison: best among tested candidates: pip-dorsal [synthetic_fixture]
    bundle: results/<run_id>

## What problem it solves

A load at the fingertip, such as holding a cup, needs a torque at each finger joint to hold the
finger still. An exoskeleton actuator mounted at points A and B on the finger supplies part of that
torque through its leverage, which changes as the finger bends. So: what force must it supply, in
which direction, and can the chosen actuator supply it across the poses you care about? You get:
- the joint torques needed to hold the load;
- the axial force the actuator must supply (push or pull) to assist the target joint;
- the torque the actuator cannot supply (the residual);
- a `pass` / `fail` / `unassessed` result for each limit (force rating, length range, stroke,
  speed, direction, residual), and an overall verdict for the mount: `feasible` means every
  modelled limit passed or did not apply;
- over a set of poses: peak push and pull, stroke, where the force changes direction, and a
  ranking of the feasible candidates.

## How it works

    case.json -> [1] check inputs -> [2] load model & set pose -> [3] torques to hold the load
              -> [4] actuator leverage -> [5] required force & leftover torque
              -> [6] limit checks -> [7] compare candidates -> [8] result folder

1. **Check inputs:** a missing or malformed field stops the run (exit 2); no angle is assumed 0.
2. **Load model & set pose:** the model's file hash is checked; the finger is put in each pose.
3. **Torques to hold the load:** the torque each joint needs (holding torque), and the actuator's
   share of it (assistance torque).
4. **Actuator leverage:** from A and B, its length and leverage (R, metres of actuator length
   change per radian of joint bend).
5. **Required force & leftover torque:** force = torque / leverage; what the actuator cannot
   supply is the residual. Signs: a positive force is a push (B moves away from A), negative a pull.
6. **Limit checks:** each limit is `pass`, `fail` or `unassessed` (rating unknown); then a verdict.
7. **Compare candidates:** over many poses, only feasible mounts are ranked ("best among tested").
8. **Result folder:** a new folder holds the report and tables; each number says where it came from.

| Category | Technology | What it does here |
|---|---|---|
| Language, maths | Python 3.12, NumPy, SciPy | The tool; vector maths; `linprog` / `lsq_linear` in the coupled solver |
| Model | OpenSim 4.6 | Loads the `Wrist_Model`, sets poses, gives kinematics; actuator cross-check |
| Tests, CI | pytest, GitHub Actions | The test suite; CI on Ubuntu and Windows (without OpenSim) |

## Quick start

You need Windows, conda, and your own copy of the OpenSim model file `wrist.osim` (it is not in
this repository; you give its path in `GRIPLAB_MODEL`). The first command builds the environment
from the base lockfile `env/exo-opensim-win-64.lock.txt` and the second adds pytest and SciPy;
`env/griplab-win-64.lock.txt` records the exact environment that results (Python 3.12, OpenSim 4.6).

    conda create -y -n griplab --file env/exo-opensim-win-64.lock.txt
    conda install -y -n griplab --freeze-installed -c opensim-org -c conda-forge pytest scipy
    <env>/python.exe -m pip install --no-deps -e .
    export GRIPLAB_MODEL=/path/to/wrist.osim

First, a run that needs no model. `--backend analytic` swaps OpenSim for a small planar test finger:

    $ griplab run tests/fixtures/analytic_case.json --out results --backend analytic
    OK: 1 pose(s) run [synthetic_fixture]
    ref  holding_torque:MCP2_flex: 0.08 N·m [ok]
    ref  holding_torque:PIP_flex: 0.035 N·m [ok]
    ref  holding_torque:DIP_flex: 0.01 N·m [ok]
    ref  assistance_target:PIP_flex: 0.035 N·m [ok]
    ref planar-1 PIP_flex: -3.5 N (pull) — feasible — synthetic mount, synthetic hardware
    comparison: best among tested candidates: planar-1 [synthetic_fixture]
    bundle: results/<run_id>

The finger and actuator are synthetic, so the -3.5 N pull only shows the install works. Then the
real model, holding torques only. The model path comes from `--model`, else the case's
`model.path`, else `GRIPLAB_MODEL`:

    $ griplab run cases/first_case_load_only.json --out results
    OK: 1 pose(s) computed
    ref  holding_torque:MCP2_flex: 0.0738791 N·m [ok]
    ref  holding_torque:PIP_flex: 0.0541966 N·m [ok]
    ref  holding_torque:DIP_flex: 0.0230252 N·m [ok]
    ref  assistance_target:PIP_flex: 0.0541966 N·m [ok]
    ref  reference_regression: 0 N·m [pass]
    bundle: results/<run_id>

`reference_regression: 0 [pass]` means the torques match the first-case reference exactly: the
torques saved from the project's original first run, kept unchanged in `reference/first-case/`.
OpenSim's `Couldn't find file '*.vtp'` lines do not affect results
([why](docs/user-guide.md#warnings-you-can-ignore)). `python -m griplab.cli ...` works the same;
`griplab smoke` and `griplab audit` check the model file ([commands](docs/user-guide.md#commands)).

## A worked example

`cases/first_case_pip_synthetic.json` (the run at the top) asks: at the first-case pose, with 1 N
pulling down on the fingertip (at a provisional contact point), what must a placeholder actuator
across the PIP joint supply? Its main sections (`...` marks fields left out here):

    "poses": [{"id": "ref", "unit": "deg", "values": {"MCP2_flex": 30, "PIP_flex": 45, ...}}],
    "load": {"body": "Iphalanx3", "force": [0.0, -1.0, 0.0], "force_frame": "ground", ...},
    "candidates": [{"id": "pip-dorsal", "a": {"body": "Iphalanx1", ...}, "b": {...}, ...}],
    "hardware": {"id": "synthetic-actuator-v0", "max_push": 20, "max_length": 70, ...}

| Key | What it holds |
|---|---|
| `schema`, `case_id` | The format (`griplab-case/0.1`) and a name for this case. |
| `model` | Expected SHA-256 of the model file, plus the hash of the original reference model. |
| `poses` | One or more poses, each giving every independent joint angle, in `deg` or `rad`. |
| `load` | Body, contact point and force, in `ground` (fixed in the world) or a body frame. |
| `scope` | Which joints to report and which joint the actuator assists, and how the work is shared between the person and the actuator ([details](docs/user-guide.md#case-file)). |
| `candidates` | Mounts: points A and B (body, local point), allowed direction (`push`, `pull`, `both`), source. |
| `hardware` | Ratings (force, length, stroke, speed) with units and a source; unknown ones are `null`. |
| `tolerances` | Optional. Changes the numerical tolerances; the defaults suit normal use. |
| `pose_range` | Optional (not used here). Expands one pose into a sweep of poses. |

What `14.9092 N (push) — feasible — synthetic mount, synthetic hardware` means:
- **`14.9092 N`**: PIP needs 0.0541966 N·m and the leverage there is 0.003635 m/rad
  (`transmission:PIP_flex` in `per_pose.csv`): 0.0541966 / 0.003635 ≈ 14.91 N.
- **`(push)`**: the force is positive, so the actuator pushes A and B apart.
- **`feasible`**: push is allowed, 14.9 N < 20 N rating, length 35.7 mm is in 20–70 mm, residual 0.
- **`synthetic mount, synthetic hardware`**: A, B and the actuator are placeholders, so this is
  not a design answer.

## Reading the result

The first line (the head) gives the outcome:
- `OK:`: completed, and at least one candidate is feasible, or there were no candidates.
- `COMPLETED, NO FEASIBLE CANDIDATE:`: no candidate is feasible. A valid answer, not an error.
- `COMPLETED WITH CANDIDATE ERRORS:`: at least one mount could not be computed (still exit 0).
- `COMPLETED WITH POST-PROCESSING ERRORS:`: the summaries or comparison were not made (exit 7).
- `PARTIAL:`: some poses failed. `FAILED:`: the run did not complete.
- `REFERENCE MISMATCH:` and, on the next line, `COMPLETED WITH REFERENCE MISMATCH:`: one outcome,
  shown on two lines so the warning comes first. The torques differ from the first-case reference.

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

If more than one code applies, the run exits with the first of them in this order: 1, 6, 5, 7, 0.
A mount that could not be computed does not change the exit code; the head line says so instead.

Each run writes a new folder `<out>/<run_id>/`, never overwriting:
- `report.json`: the full record: inputs, model identity, every pose, check and verdict.
- `per_pose.csv`: one row per output (torque, force, residual, length, leverage), with status.
- `series.csv`: a plot-ready table, one row per candidate and pose.
- `COMPLETE.json`: written last, and only when the run completed.

Every value has a source: `computed` (worked out on the model), `reference` (the preserved first
case) or `synthetic_fixture` (placeholder or test data, or judged against synthetic hardware).
More: [the result bundle](docs/user-guide.md#result-bundle),
[head-line rules](docs/user-guide.md#head-line-rules).

## Your own case

1. Copy a case from `cases/` and edit its `poses`, `load`, `candidates` and `hardware`.
2. Check it with `--backend analytic`. For a case copied from `cases/` this stops with
   `FAILED: run did not complete` and `failed (coordinate_not_found)` (exit 1). That is expected:
   the test finger has only MCP2, PIP and DIP. Only exit 2 means a field in your file is wrong.
3. Run it on the model: `griplab run my_case.json --out results`.

- Every field: [case file](docs/user-guide.md#case-file).
- Many poses: [pose sweeps](docs/user-guide.md#pose-sweeps), `cases/first_case_pip_sweep.json`
  (load fixed in the world) and `cases/first_case_pip_sweep_bodyload.json` (in `Iphalanx3`).
- Several joints and actuators: [coupled runs](docs/user-guide.md#coupled-runs),
  `cases/first_case_coupled_synthetic.json`.

## What it does not do

- **Static only.** Each pose is treated as held still: no dynamics or power (the model's masses
  and inertias are zero, so it could not give them). The one speed result is on a timed path (a
  sweep where you give the motion a duration): the fastest actuator length change between
  neighbouring poses, checked against the speed rating ([speed](docs/user-guide.md#speed)).
- **External load only.** No hand weight, muscle or passive forces, or contact solving.
- **Not checked:** collision, clearance, buckling, bracket loads, skin pressure, comfort
  (`unassessed` in every result).
- **Placeholders.** The `cases/` mounts and actuator are placeholders (`synthetic_fixture`,
  `synthetic_test_only`), not real hardware.
- **Local tool.** One person, one computer, no server ([scope](docs/deployment-scope.md)).

## Project status

The build ran in stages (M0–M3, then V for verification); each ended with an independent review,
marked by a git tag.

| Stage | What it covers | Review checkpoint (git tag) |
|---|---|---|
| M0 | Real model, pose check, first-case holding torques, CLI, result bundle | Done, `cp-2` |
| M1 | Leverage, force solver, limit checks, OpenSim cross-check | Done, `cp-3` |
| M2 | Pose sweeps, summaries, comparison, sampling sensitivity, speed check | Done, `cp-4` |
| M3 | Coupled multi-joint, multi-actuator solver | Done, `cp-5` |
| V | Sensitivity report, reproduction, physical review, bench, traceability | Done, `cp-5` |

Last verified 2026-11-26: `python -m pytest -q --require-opensim` with `GRIPLAB_MODEL` set to the
local `wrist.osim` (SHA-256 `b3d33973…f6aa`): 1314 passed, 0 skipped, 0 failed. OpenSim 4.6
(`4.6-2026-03-31-d6972f9e6`), Python 3.12, numpy 2.4.6, scipy 1.18.1, Windows 11.
- **Reference torques** reproduced exactly: MCP 0.0738791, PIP 0.0541966, DIP 0.0230252 N·m.
- **Leverage** matches finite differences and OpenSim's `PointToPointActuator` (about 1e-11 m/rad)
  at PIP 0–90°.
- **First mount (synthetic):** placeholder `pip-dorsal` needs +14.909 N push; feasible.
- **Sweep (synthetic, PIP 0–90° in 5° steps):** push turns to pull at PIP 70°; peaks 98.8 N push
  and 228.8 N pull, stroke 6.18 mm, so infeasible for the 20 N placeholder.
- **Sampling caveat:** near 70° the actuator has almost no leverage, so the force it needs shoots
  up, and the peak you see depends on how finely you sample (1442 N with 1.25° steps). A sampled
  peak there understates the true one ([sensitivity](docs/user-guide.md#sensitivity-report),
  [full report](docs/reports/sensitivity-2026-11-26.md)).
- **Load frame matters:** with the force fixed in the fingertip frame, the PIP torque the actuator
  must supply is constant (0.0544628 N·m); fixed in the world it varies 0.0318–0.0550 N·m.

## What's next

- **Needs a person:** the real attachment points (item G0.2 on the project task sheet) and actuator ratings; the
  second-computer check ([reproduce](docs/reproduce.md)); the physical review
  ([checklist](docs/physical-review-checklist.md)); the bench check
  ([protocol](docs/bench-protocol.md)).
- **Optional decision:** should the solver's internal tolerances and the pose-matching tolerances
  become per-case settings like the others? Today they are fixed in code.
- **Optional decision:** should a coupled sweep get a real stroke check, so it can reach a verdict?
  Today it is always `unassessed`.

Item by item: [traceability](docs/traceability.md); session notes: [progress](docs/PROGRESS.md).

## Tests

`python -m pytest -q` skips the OpenSim tests without opensim or the model; `--require-opensim`
makes those skips failures. Three layers: maths on an analytic planar finger, real OpenSim runs, and
honesty rules (labels, nulls, no clamping). CI has no OpenSim, so its model tests skip, and it
uses newer numpy/scipy than the lockfile; the local `--require-opensim` run is the one that checks
the real model
([CI versus local versions](docs/reproducibility-notes.md#ci-versus-local-versions)).

## Repository layout

    src/griplab/core/  pure maths, no OpenSim: parsing, units, demand, geometry, solver, checks,
                       sweeps, comparison, analytic test finger
    src/griplab/osim/  OpenSim layer: model loading, audit, kinematics, actuator cross-check
    src/griplab/       pipeline.py, results.py (run records), reference.py (reference check),
                       report.py (bundle), sensitivity.py, cli.py
    cases/ examples    scripts/ sensitivity_report.py    reference/ first-case reference (read-only)
    tests/ test suite  docs/ user-guide.md, progress, reproduction, review, bench, traceability, ...

## For contributors

Project rules for contributors and AI agents are in [`AGENTS.md`](AGENTS.md).

## Credits

<!-- Michael: confirm credits -->
Rebuilt by Michael as a one-person repository, building on his own earlier work: the environment
setup and model smoke test (task-sheet items G1.1/G1.2) and the preserved first-case reference
(`reference/first-case/`).
The OpenSim `Wrist_Model` file is not part of this repository.
