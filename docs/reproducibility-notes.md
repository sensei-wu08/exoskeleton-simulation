# Reproducibility notes

- Real-model (OpenSim) results are bit-exact when the same sequence of calls is made on a freshly loaded model.
- After earlier calls on the same model state, results can differ by up to about 3e-11 N·m. This comes from OpenSim's assembler internals, not from griplab.
- The first-case reference check (`griplab.reference`, tolerance 1e-9 N·m) therefore runs on a fresh backend built from a fresh model copy (the `fresh_backend` test fixture), not on the shared session backend.
- Outside tests, treat differences below about 1e-10 N·m between runs with different call histories as noise.
