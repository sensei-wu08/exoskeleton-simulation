# Spec: reverts-are-checked

The pull request check no longer believes a revert's name or guesses where a branch comes from. It also asks for a spec when the sandbox or worktree scripts change.
## Acceptance Criteria
- **AC-1**: A pull request with a revert's title and branch name, from this repository, needs no spec only if the commit messages from the fork point to the head name exactly one commit C (`This reverts commit <40 hex digits>`), C is an ancestor of the fork point with a first parent, and `git merge-tree --write-tree --merge-base=C <fork point> C^1` prints the tree of the head.
- **AC-2**: Otherwise, a conflict included, the ordinary spec rules apply and the message says why. Working-tree attributes, replacement objects and grafts do not decide; a git that cannot answer is exit 2.
- **AC-3**: The release and revert exemptions need the branch's repository and this one to be known and equal; a local run names them with `--head-repo` or `PR_HEAD_REPO`, and `GITHUB_REPOSITORY`.
- **AC-4**: `scripts/worktree_setup.{py,ps1,sh}` and `scripts/sandbox_{env,run}.py` are protected paths, and `context/ARCHITECTURE.md` lists exactly the paths the check protects.
## Files to Read
- `scripts/ci_anti_slop.py` (`revert_obstacle`, `exemption`, `is_from_this_repo`, `PROTECTED`): the rules.
- `tests/test_ci_anti_slop.py`: the refused and allowed cases.
- `context/ARCHITECTURE.md`, "Protected and high-risk paths": the same list for people.
## What Done Looks Like
- `python -m pytest tests/test_ci_anti_slop.py`: 0 failed.
- `pytest --require-opensim`: 0 failed. Shipped-case numbers: unchanged.
## Property Invariants (Hypothesis)
- None, because each rule is a yes or no about one git history; examples cover both answers.
## Reuse & Boundary Plan
- Reuses: `Commit.git`; git computes the revert, no diff text is compared. Layer: the CI script, standard library.
- Protected or high-risk paths touched: `scripts/ci_anti_slop.py`, covered by this spec. Labels: none.
## Target Size
Expected: at most 300 changed lines. Not included: proof of who wrote a revert, or any change to the CI workflow.
