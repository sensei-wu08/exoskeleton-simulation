# Reproduce the first case on a second computer (G11.6)

This is a step-by-step for a teammate with a second Windows machine. The goal is narrow: show
that the same code, the same locked environment and the same model file give the same numbers
on a different computer.

**What a match shows.** The software and its environment reproduce. It does **not** show that
the numbers are physically right. Physical review is a separate step
([`physical-review-checklist.md`](physical-review-checklist.md)). griplab is not a validated
simulation, a motor selection or a safety result.

**Who does this.** A human, on a second machine. Nothing in this repo runs it for you. The
document is complete when a teammate either records "reproduced" or records a specific
discrepancy (see the end).

## What you need

- Windows 10 or 11, 64-bit. Nothing else is claimed to work.
- `conda` (miniforge or similar) and internet access to `conda-forge` and `opensim-org`.
  The download is large (OpenSim and its dependencies); allow time and disk space.
- The repository, at the commit you were asked to reproduce. Record it:

      git rev-parse HEAD

- The OpenSim model file `wrist.osim`. It is **never committed** (no `.osim` or `.vtp` files are
  in the repository). Get it from the project owner and keep it outside the repository.
  The geometry (`*.vtp`) files are not needed; their absence only gives display warnings.

Run every command from the repository root: the tests and case files use paths relative to it.
Evidence files go into `results\`, which is git-ignored, so nothing you save enters the repository.

Commands below are for PowerShell. For Git Bash, use `export GRIPLAB_MODEL=...` instead of
`$env:GRIPLAB_MODEL = ...`.

## Steps

### 1. Build the environment from the lockfile

    conda create -n griplab --file env/griplab-win-64.lock.txt
    conda activate griplab

`env/griplab-win-64.lock.txt` is a conda explicit lockfile. It pins Python 3.12.16, numpy 2.4.6,
scipy 1.18.1, pytest and OpenSim 4.6 (`opensim-4.6-py312np24`). Do not substitute newer packages:
OpenSim 4.6 needs numpy 2.4.

Note: building directly from this lockfile has not been exercised on a fresh environment in this
repo. The README "Quick start" builds from `env/exo-opensim-win-64.lock.txt` and then installs extra
packages; `griplab-win-64.lock.txt` is the record of the environment that results. So your first
run is also the test of this path. If `conda create` fails, record it as a discrepancy (step "Record
the outcome") and fall back to the README "Quick start" commands.

### 2. Install griplab

    python -m pip install --no-deps -e .

`--no-deps` is right because the lockfile already supplies numpy and scipy. The property tests also
need Hypothesis, a pure-Python test tool that the lockfile does not list; without it they skip:

    python -m pip install hypothesis

Then check that Python imports this checkout and not another one:

    python -c "import griplab; print(griplab.__file__)"

The path must be inside the folder you cloned.

Optional quick pre-flight: `griplab doctor` (add `--model C:\path\to\wrist.osim`) compares the
package versions with the lockfile, checks which checkout is imported and checks the model hash.
It does not replace the steps below.

### 3. Point to the model and check its hash

    $env:GRIPLAB_MODEL = "C:\path\to\wrist.osim"
    Get-FileHash -Algorithm SHA256 $env:GRIPLAB_MODEL

The hash must be

    b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa

`Get-FileHash` prints upper-case hex; the comparison is case-insensitive. This is the model file
the case files expect (`model.sha256`). The original reference run used a
different file, with SHA-256 `66488a7819cecac562bda9c59b935c1e4c7b78c7bdb21d2ef44e23f6198c1996`
(see `reference/first-case/wrist-model-manifest.json`). All five files in `cases/` record both. If your hash is
neither, stop and record it as a discrepancy; do not use `--allow-hash-mismatch` for this check.

### 4. Smoke test: load and initialise the model

    griplab smoke $env:GRIPLAB_MODEL --expected-sha256 b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa --json-out results\smoke.json

Expected: exit code 0 and, in the printed JSON, `"hash_status": "match"`,
`"model_name": "Wrist_Model"`, `"n_bodies": 28`, `"n_coordinates": 14`,
`"n_independent_coordinates": 10` and `"opensim_version": "4.6-2026-03-31-d6972f9e6"`.
OpenSim also prints `Couldn't find file '*.vtp'` lines and the JSON lists `missing_geometry:*`
warnings (29 on the first machine). They are display-only and do not affect the results.

### 5. Run the whole test suite on the real model

    python -m pytest -v --require-opensim --junitxml=results\pytest-second-machine.xml

`--require-opensim` turns every skip into a failure, so a pass means OpenSim really ran.
Expected: **0 failed and 0 skipped**, with a passed count equal to the count that
`python -m pytest --collect-only -q --require-opensim` reports at this commit. Keep the last
line of output (for example `N passed in M s`) and the XML file.

### 6. Run the first case

    griplab run cases/first_case_load_only.json --out results --model $env:GRIPLAB_MODEL
    $LASTEXITCODE

`results/` is git-ignored scratch space. Expected output (the run folder name changes every run):

    OK: 1 pose(s) computed
    ref  holding_torque:MCP2_flex: 0.0738791 N·m [ok]
    ref  holding_torque:PIP_flex: 0.0541966 N·m [ok]
    ref  holding_torque:DIP_flex: 0.0230252 N·m [ok]
    ref  assistance_target:PIP_flex: 0.0541966 N·m [ok]
    ref  reference_regression: 0 N·m [pass]
    bundle: results\<run_id>

and exit code 0. The run folder `results\<run_id>` holds exactly four files:

| File | Note |
|---|---|
| `COMPLETE.json` | Written last. Lists the SHA-256 of the other files. `partial` is `false`. |
| `per_pose.csv` | Five rows, one per output shown above. |
| `report.json` | Full record: input snapshot, hashes, model and environment identity, results. |
| `series.csv` | Empty (0 bytes) for this case. That is correct: it has no candidates. |

### 7. Compare and record

Fill in the table below with your values. Everything is in `report.json` and the files named
above unless a source is given.

| What | Expected | Where to read it | Yours |
|---|---|---|---|
| Model SHA-256 | `b3d33973...47f6aa` (full value in step 3) | `report.json` > `model.sha256`; step 3 | |
| Model hash status | `match` | `report.json` > `model.hash_status` | |
| OpenSim version | `4.6-2026-03-31-d6972f9e6` | `report.json` > `model.opensim_version` | |
| Python / numpy / scipy | `3.12.16` / `2.4.6` / `1.18.1` | `report.json` > `code_environment` | |
| Test result | 0 failed, 0 skipped, passed = the count `pytest --collect-only -q --require-opensim` reports at this commit, with 0 skipped | step 5 | |
| Execution | `completed`, `partial: false`, 0 failed poses | `report.json` > `execution`, `partial`, `n_failed_poses` | |
| Reference check | `reference_regression` = `pass`, value 0 N·m (limit 1e-9) | `report.json` > `reference_comparison.check`; CLI line | |
| `input_sha256` | `5ad78eafa1de6133d8f9ec7db50f7ffde32a5ffe6c860cf9fc83ef57591c9b5f` | `report.json` > `input_sha256` | |
| MCP torque (`MCP2_flex`) | 0.0738791 N·m (full value 0.07387905298639197) | `per_pose.csv` | |
| PIP torque (`PIP_flex`) | 0.0541966 N·m (full value 0.05419663648975614) | `per_pose.csv` | |
| DIP torque (`DIP_flex`) | 0.0230252 N·m (full value 0.023025192585901518) | `per_pose.csv` | |
| SHA-256 of `per_pose.csv` | `762e76703dacf9299b894b21d159890a576d79d8ec566c240c5bb6c7be18973e` | `Get-FileHash` on the file, or `COMPLETE.json` > `files` | |

How to read the comparison:

- **`input_sha256` depends only on the case file's content**, not on paths, time or machine. A
  different value means the case file differs from the one in this repository (check
  `git status` and `git rev-parse HEAD`). It is the hash of the canonical JSON of the case
  (see `griplab.report.input_sha256`).
- **The torques are the key numbers.** On the locked environment they are expected to match to
  the last digit, because the first-case reference reproduces with a difference of 0.0. Treat a
  difference below about 1e-10 N·m as noise (see
  [`reproducibility-notes.md`](reproducibility-notes.md)). Anything larger is a discrepancy.
- **`per_pose.csv` hash.** A matching hash means every value matches digit for digit. A
  different hash with torques equal to within 1e-10 N·m is round-off, not a failure; note it.
  The hash of `report.json` is **not** comparable: it contains the run id and timestamps.
- **The reference check is the real gate.** It compares the three holding torques with the
  preserved reference at 1e-9 N·m. Exit code 6 means it failed.

## Record the outcome

Fill in this block and keep it with the saved files.

| Field | Entry |
|---|---|
| Reproduction result (`reproduced` / `discrepancy`) | |
| Date | |
| Teammate | |
| Machine (Windows version, CPU) | |
| Commit (`git rev-parse HEAD`) | |
| Model SHA-256 seen | |
| Notes | |

### Recording a discrepancy

If any row of the step 7 table does not match, add one row here for each, and copy the same
entry into [`PROGRESS.md`](PROGRESS.md) under a dated heading "Second-machine reproduction".
A discrepancy is a finding, not a failure to hide. Do not edit anything under `reference/` and do
not change a tolerance to make it pass.

| Date | Teammate | Step | Expected | Observed | Difference | Files saved | Resolution |
|---|---|---|---|---|---|---|---|
| | | | | | | | |
| | | | | | | | |
| | | | | | | | |

Save with the entry: `results\smoke.json`, `results\pytest-second-machine.xml` and the pytest summary line, the
whole run folder `results\<run_id>`, and the output of `conda list --explicit` for the
`griplab` environment. Write down the full command that gave each value.
