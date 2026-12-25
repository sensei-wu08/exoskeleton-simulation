"""pyproject.toml: a new source file cannot quietly inherit the relaxations of the older ones."""
import tomllib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

# The modules that predate strict typing. Remove a line when its module is cleaned; never add one.
LEGACY = {
    "src/griplab/cli.py",
    "src/griplab/pipeline.py",
    "src/griplab/reference.py",
    "src/griplab/report.py",
    "src/griplab/results.py",
    "src/griplab/sensitivity.py",
    "src/griplab/core/actuator.py",
    "src/griplab/core/analytic.py",
    "src/griplab/core/backend.py",
    "src/griplab/core/case.py",
    "src/griplab/core/compare.py",
    "src/griplab/core/demand.py",
    "src/griplab/core/feasibility.py",
    "src/griplab/core/kinematics.py",
    "src/griplab/core/multijoint.py",
    "src/griplab/core/parsing.py",
    "src/griplab/core/solver1d.py",
    "src/griplab/core/sweep.py",
    "src/griplab/osim/audit.py",
    "src/griplab/osim/backend.py",
    "src/griplab/osim/component.py",
    "src/griplab/osim/environment.py",
}


def test_every_module_outside_the_legacy_list_is_checked_strictly():
    """AC-11."""
    config = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    strict = {path for path in config["tool"]["pyright"]["strict"] if path.startswith("src/")}
    modules = {p.relative_to(REPO_ROOT).as_posix() for p in (REPO_ROOT / "src/griplab").rglob("*.py")}
    assert modules - LEGACY == strict, "add a new module to [tool.pyright] strict in pyproject.toml"


def test_the_tool_caches_are_ignored():
    ignored = (REPO_ROOT / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert {".ruff_cache/", ".import_linter_cache/"} <= set(ignored)
