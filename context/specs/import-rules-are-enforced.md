# Spec: import-rules-are-enforced

The layer table in `context/ARCHITECTURE.md` says what each layer must not import, but the contracts
covered only part of it. Now a change that breaks a row fails the CI job `ci-quality`, so OpenSim cannot
slip into code that has to run without it.

## Acceptance Criteria

- **AC-1**: an added forbidden import makes `lint-imports` exit 1 and name the broken contract: core or `results`
  to `reference`, `sensitivity` or `doctor`; `results`, `pipeline`, `reference` or `report` to `opensim` or
  `griplab.osim`, also through another module; `cli` or `sensitivity` to `opensim` directly.
- **AC-2**: the unchanged package keeps every contract, as do `griplab.osim` imported inside a function of
  `cli` or `sensitivity`, `core.compare` with `results` and `pipeline` with `core.solver1d`.
- **AC-3**: importing `cli.py` or `sensitivity.py` in a fresh process asks for neither `opensim` nor
  `griplab.osim`, however an import that runs is written; a function that is not called asks for nothing.

## Files to Read

- `context/ARCHITECTURE.md` (Layers): the rules
- `pyproject.toml` (`[tool.importlinter]`): the contracts
- `tests/test_import_contracts.py`: the proof for each rule

## What Done Looks Like

- `lint-imports`: every contract kept
- `pytest tests/test_import_contracts.py`: passes; without import-linter the tool cases are skipped
- `pytest --require-opensim`: 0 failed; of the new file, only the six tool cases skip without import-linter (they run in `ci-quality`)
- Shipped-case numbers: unchanged (no change under `src/`)

## Property Invariants (Hypothesis)

- None, because the inputs are a fixed list of modules.

## Reuse & Boundary Plan

- Reuses: import-linter `forbidden` contracts and `allow_indirect_imports`
- Layer: none; no new import between layers
- Protected or high-risk paths touched: `pyproject.toml` (defines the checks, hence this spec)
- Labels: no new output

## Target Size

Expected: about 235 lines. Not included: a rule for `doctor`, which has no row in the table and probes
`opensim` by name at run time.
