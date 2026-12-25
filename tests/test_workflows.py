"""The GitHub Actions workflows: least privilege, pinned actions and the jobs that must exist."""
import re
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent

WORKFLOWS = sorted((REPO_ROOT / ".github" / "workflows").glob("*.yml"))


def text(name: str) -> str:
    return (REPO_ROOT / ".github" / "workflows" / name).read_text(encoding="utf-8")


@pytest.mark.parametrize("path", WORKFLOWS, ids=lambda p: p.name)
def test_every_action_is_pinned_to_a_commit(path):
    uses = re.findall(r"uses:\s*(\S+)", path.read_text(encoding="utf-8"))
    assert uses
    assert [u for u in uses if not re.fullmatch(r"[\w./-]+@[0-9a-f]{40}", u)] == []


@pytest.mark.parametrize("path", WORKFLOWS, ids=lambda p: p.name)
def test_the_token_is_read_only(path):
    content = path.read_text(encoding="utf-8")
    assert re.search(r"^permissions:\n  contents: read\n(?!  )", content, re.M)
    assert ": write" not in content


def test_ci_keeps_the_matrix_and_floor_and_adds_the_three_fast_jobs():
    """AC-14."""
    ci = text("ci.yml")
    jobs = re.findall(r"^  ([\w-]+):$", ci.split("\njobs:\n")[1], re.M)
    assert jobs == ["test", "gitleaks", "ci-quality", "anti-slop"]
    assert "os: [ubuntu-latest, windows-latest]" in ci
    assert "check_test_floor.py pytest.log 1150 150" in ci
    assert "version_note.py env/griplab-win-64.lock.txt" in ci
    assert "--fail-under=85" in ci
    assert "PR_HEAD_REPO: ${{ github.event.pull_request.head.repo.full_name }}" in ci


def test_the_coverage_rule_compares_with_the_pull_requests_own_base():
    ci = text("ci.yml")
    assert 'base="origin/${GITHUB_BASE_REF:-main}"' in ci  # empty on a push to main
    assert '--compare-branch="$base"' in ci
    assert '"$base...HEAD"' in ci
    assert "origin/main" not in ci
    assert "while IFS= read -r file" in ci
    assert "grep -Fq" in ci  # a dot in a file name is not a wildcard


def test_sandbox_check_runs_the_heavy_profile_and_uploads_hidden_artifacts_for_a_day():
    sandbox = text("sandbox-check.yml")
    assert "workflow_dispatch:" in sandbox
    assert "'sandbox/**'" in sandbox
    assert "--hypothesis-profile=ci-heavy" in sandbox
    assert "scripts/sandbox_run.py --reset --backend analytic" in sandbox
    assert "retention-days: 1" in sandbox
    assert "include-hidden-files: true" in sandbox  # .sandbox/ is hidden; the default skips it
