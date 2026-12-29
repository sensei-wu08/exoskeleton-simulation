# Spec: criteria-need-real-tests

An `AC-#` of a feature spec counts as covered only when a real test covers it. Before this change a
loose comment, a test pytest never collects or a new docstring line in an old test was enough.

## Acceptance Criteria

- **AC-1**: a number counts only in a `tests/` file named `test_*.py` or `*_test.py`, in a `test*`
  function at module level or in a `Test*` class (nested ones too) without `__init__` or `__new__`.
  `if` and `try` blocks count, except a branch that a constant condition never runs.
- **AC-2**: the test makes an assertion, as `Assertions.made_by` judges it.
- **AC-3**: the test is not always skipped: no `mark.skip`, `unittest.skip` or always-true `skipif`
  on it, its classes or a `pytestmark`, and no skip call as a plain statement of its body.
  Conditional skips and the `opensim` mark still count.
- **AC-4**: the pull request added a line to the test, its decorators included, that is not blank,
  a comment or part of its docstring.
- **AC-5**: the number is on an added line: in the test's name, its docstring, or a comment from
  its `def` line to its last line.
- **AC-6**: the missing-assertion check still covers every test it covered before, and the error
  for an uncovered criterion says what counts.

## Files to Read

- `scripts/ci_anti_slop.py` (`criteria_named_in`, `collectable_tests`, `Assertions.made_by`)
- `tests/test_ci_anti_slop.py` (`Repo`)

## What Done Looks Like

- `pytest tests/test_ci_anti_slop.py`: 0 failed.
- Shipped-case numbers: unchanged.

## Property Invariants (Hypothesis)

- None, because no numerical code is touched.

## Reuse & Boundary Plan

- Reuses: `Assertions`, `Module`, `comments_in`, `matches`. Standard library only, no new git calls.
- Layer: the pull request check, outside `src/`.
- Protected or high-risk paths touched: `scripts/ci_anti_slop.py`, scoped by this spec.
- Labels: none.

## Target Size

Expected: under 300 changed lines. Not included: `unittest.TestCase` classes not named `Test*`,
marks held in a variable, and telling a changed trailing comment from changed code.
