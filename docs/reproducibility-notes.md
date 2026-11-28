# Reproducibility notes

- Real-model (OpenSim) results are bit-exact when the same sequence of calls is made on a freshly loaded model.
- After earlier calls on the same model state, results can differ by up to about 3e-11 N·m. This comes from OpenSim's assembler internals, not from griplab.
- The first-case reference check (`griplab.reference`, tolerance 1e-9 N·m) therefore runs on a fresh backend built from a fresh model copy (the `fresh_backend` test fixture), not on the shared session backend.
- Outside tests, treat differences below about 1e-10 N·m between runs with different call histories as noise.
- A result at a pose can also depend, at up to about 2e-8 relative, on the pose evaluated before it (OpenSim assembler internal state). Example: pip-dorsal at PIP 90 deg gives -13.477983747 N when evaluated alone and -13.477983765 N after the 45 deg pose.
- Candidate order within one pose is exact: the pipeline saves the state before the candidates and restores it before each one (`save_state`/`restore_state`), so the order of candidates does not change a result.
- Sweep and compare tests (the pose sweep and the sampling comparison) must therefore compare with tolerances, never with exact equality.

## CI versus local versions

| | Local (`env/griplab-win-64.lock.txt`) | CI (`.github/workflows/ci.yml`) |
|---|---|---|
| Python | 3.12.16 | 3.12 (latest patch) |
| numpy | 2.4.6 | latest (2.5.5 when this was written) |
| scipy | 1.18.1 | latest |
| OpenSim | 4.6 (`py312np24` build) | not installed |

**Why they differ.** The OpenSim conda package declares `numpy 2.4.*`, so the local env cannot move to numpy 2.5. CI has no OpenSim, so it can and does use the latest numpy and scipy. This is deliberate (Michael, 2026-11-26): CI keeps catching what a newer numpy would change, and numpy and scipy are not pinned there. Every CI run prints a `NOTE:` line for each version that differs from the lockfile, and writes the same note as a table to the job summary (`.github/scripts/version_note.py`). The note never fails the job; only an unreadable lockfile does.

**What to expect.**
- Finite-difference values (leverage R, Jacobians, holding torque through a backend) carry about 1e-13 of noise that moves with the numpy build. CI has seen differences of 1.1e-12 and 1.35e-12 in tests that compared at 1e-12.
- On the real model, a result can also depend at up to about 2e-8 relative on the pose evaluated before it (see above). That is OpenSim, not numpy.
- Solver output (`linprog`, `lsq_linear`) may pick a different optimal vertex or differ in the last digits on another scipy build.

**Test tolerance rule.** Compare finite-difference or solver-derived values with at least 1e-9 (`abs=1e-9`, or `rel=1e-9` where relative fits better); 1e-9 is the transmission noise floor that sibling tests already use. Use tighter or exact checks only for exact arithmetic on fixed inputs: hand-built matrices fed straight to `solve_coupled`, unit conversions, hashing, JSON, and the bit-identity check on the preserved reference (`tests/test_reference*`), which is a deliberate exact gate on the locked local env. A value passed through unchanged (for example a number the report copies from the solver, or the same Jacobian handed on) may be compared exactly, because there is nothing to differ.

**Which run to trust.** The real-model `--require-opensim` run on the locked env is the trusted gate. CI runs the suite without OpenSim (its OpenSim tests skip, held by the test floor), so a green CI shows that the pure maths and the pipeline also work on the latest numpy and scipy; it does not verify the real model.

**Residual risk.** A case that sits almost exactly on a threshold can get a different label on a different numpy build, because noise of 1e-13 to 1e-12 is enough to cross it. The thresholds in question are `residual_Nm` (1e-6 N·m), `near_zero_R` (1e-6 m/rad), and a force exactly at a hardware rating. The tests that sit exactly on a threshold use exact, fixed inputs (hand-built numbers), not finite-difference values, so they do not depend on the build. A real case that lands on one should be read as "at the limit", not as a firm pass or fail.
