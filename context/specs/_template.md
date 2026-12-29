# Spec: <slug>

<Two or three plain sentences: what changes for the person using griplab, and why.>

File name: `context/specs/<slug>.md`, for the branch `feat/<slug>`, `fix/<slug>` or `chore/<slug>`.

## Acceptance Criteria

Number them. On a `feat/` branch every `AC-#` must be on an added line in the name, docstring or
inner comment of a test that pytest runs, that asserts, and whose code is new in the same PR.

- **AC-1**: <given this input, the result is that; include the unit and the state or reason>
- **AC-2**: <what happens when an input is unknown, missing or out of range>

## Files to Read

3 to 6 exact paths or symbols:

- `src/griplab/...` (`function_name`): <why>

## What Done Looks Like

- <the command to run and the output to expect>
- `pytest --require-opensim`: 0 failed, 0 skipped (say "not run" if it was not run)
- Shipped-case numbers: <unchanged, or exactly which change and why>

## Property Invariants (Hypothesis)

- <a rule that holds for every valid input, such as "zero load gives zero holding torque">
- Or: "None, because <reason>."

## Reuse & Boundary Plan

- Reuses: <existing helpers; see `context/ARCHITECTURE.md`>
- Layer: <core, osim or orchestration; any new import between layers>
- Protected or high-risk paths touched: <none, or which and who approved it>
- Labels: <`computed`, `reference` or `synthetic_fixture` for any new output>

## Target Size

Aim for `<= 250` net lines. Split the work if it goes over `400`.
Expected: <n>. Not included: <what is deliberately left out>
