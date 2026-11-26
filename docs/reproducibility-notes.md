# Reproducibility notes

- Real-model (OpenSim) results are bit-exact when the same sequence of calls is made on a freshly loaded model.
- After earlier calls on the same model state, results can differ by up to about 3e-11 N·m. This comes from OpenSim's assembler internals, not from griplab.
- The first-case reference check (`griplab.reference`, tolerance 1e-9 N·m) therefore runs on a fresh backend built from a fresh model copy (the `fresh_backend` test fixture), not on the shared session backend.
- Outside tests, treat differences below about 1e-10 N·m between runs with different call histories as noise.
- A result at a pose can also depend, at about 1e-9 relative, on the pose evaluated before it (OpenSim assembler internal state). Example: pip-dorsal at PIP 90 deg gives -13.477983747 N when evaluated alone and -13.477983765 N after the 45 deg pose.
- Candidate order within one pose is exact: the pipeline saves the state before the candidates and restores it before each one (`save_state`/`restore_state`), so the order of candidates does not change a result.
- Sweep and compare tests (plan Tasks 17-18) must therefore compare with tolerances, never with exact equality.
