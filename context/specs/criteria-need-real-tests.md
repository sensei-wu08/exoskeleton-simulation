# Spec: criteria-need-real-tests

An `AC-#` of a feature spec counts as covered only when a real test covers it. Before this change a
loose comment, a test pytest never collects or a new docstring line in an old test was enough.

## Acceptance Criteria

- **AC-1**: a number counts only in a `tests/` file named `test_*.py` or `*_test.py`, in a `test*`
  function at module level or in a `Test*` class (nested ones too) without `__init__` or `__new__`.
  `if` and `try` blocks count, except a branch that a constant condition never runs.
- **AC-2**: the test makes an assertion, as `Assertions.made_by` judges it.
- **AC-3**: the test can run: no `mark.skip`, `unittest.skip`, always-true `skipif`, never-true
  `skipUnless`, `xfail(run=False)` or `pytest.fixture` on it, its classes or a `pytestmark`, no
  `__test__ = False` on its module or classes, and no skip call as a plain statement of the module
  or its body. Conditional skips, `importorskip`, an ordinary `xfail` and the `opensim` mark count.
- **AC-4**: the test gained code: its syntax tree, without positions, own name and docstring, equals
  no test in the base version of the test files that the pull request changes or deletes.
- **AC-5**: the number is on an added line: in the test's name, its docstring, or a comment from
  its `def` line to its last line.
- **AC-6**: the missing-assertion check still covers every test it covered before, and the error
  for an uncovered criterion says what counts.

## Limits

The check reads source; it does not simulate pytest. It does not see: `TestCase` classes with
another name, an inherited constructor, marks held in a variable, dynamic branches, a `def` that
is overwritten later, or assertions that only a fixture or an unused inner function makes.

## Files to Read

- `scripts/ci_anti_slop.py` (`criteria_named_in`, `collectable_tests`, `Assertions.made_by`)
- `tests/test_ci_anti_slop.py` (`Repo`)

## What Done Looks Like

- `pytest tests/test_ci_anti_slop.py`: 0 failed. Shipped-case numbers: unchanged.

## Property Invariants (Hypothesis)

None, because no numerical code is touched.

## Reuse & Boundary Plan

- Reuses: `Assertions`, `Module`, `comments_in`, `matches`, the lazily loaded base commit. Standard library only, no new git calls.
- Layer: the pull request check, outside `src/`.
- Protected or high-risk paths touched: `scripts/ci_anti_slop.py`, scoped by this spec.
- Labels: none.

## Target Size

Under 350 changed lines. Not included: what "Limits" lists.
