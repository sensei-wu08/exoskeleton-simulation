"""The "must not import" column of the Layers table in context/ARCHITECTURE.md is enforced."""
import contextlib
import os
import re
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
PACKAGE = REPO_ROOT / "src/griplab"
OUTER = ("results", "pipeline", "reference", "report")


# The recorder finds nothing, so it changes no import, and it also sees those that fail and are caught.
PROBE = """
import importlib, sys
asked = set()
class Recorder:
    @staticmethod
    def find_spec(name, path=None, target=None):
        if name.split(".")[0] == "opensim" or f"{name}.".startswith("griplab.osim."):
            asked.add(name)
sys.meta_path.insert(0, Recorder)
importlib.import_module(sys.argv[1])
print(chr(10) + "asked:", *sorted(asked))
"""


def _asked_on_import(module, path):
    """What importing ``module`` from ``path`` in a fresh process asks for of OpenSim and griplab.osim."""
    done = subprocess.run(
        [sys.executable, "-c", PROBE, module], cwd=path, env={**os.environ, "PYTHONPATH": str(path)},
        capture_output=True, encoding="utf-8", errors="replace", timeout=120, check=False,
    )
    assert done.returncode == 0, done.stderr
    return next(line for line in done.stdout.splitlines() if line.startswith("asked:")).split()[1:]


@pytest.fixture(scope="module")
def package_copy(tmp_path_factory):
    copy = tmp_path_factory.mktemp("contracts")
    shutil.copytree(PACKAGE, copy / "griplab", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy(REPO_ROOT / "pyproject.toml", copy)
    return copy


@contextlib.contextmanager
def _appended(copy, added):
    """``added`` is {module path: code}, appended to those modules of the copy for the block."""
    originals = {path: (copy / "griplab" / path).read_text(encoding="utf-8") for path in added}
    try:
        for path, code in added.items():
            (copy / "griplab" / path).write_text(f"{originals[path]}\n{code}\n", encoding="utf-8")
        yield
    finally:
        for path, text in originals.items():
            (copy / "griplab" / path).write_text(text, encoding="utf-8")


@pytest.mark.parametrize("module", ["griplab.cli", "griplab.sensitivity"])
def test_cli_and_sensitivity_do_not_load_opensim_on_import(module):
    """AC-3."""
    assert _asked_on_import(module, PACKAGE.parent) == []


def test_the_probe_sees_the_imports_that_run(package_copy):
    """AC-3."""
    added = {
        "cli.py": """import importlib
try:
    import opensim
except ImportError:
    pass
def _helper():
    import griplab.osim.audit
_helper()
importlib.import_module(name=".".join(["griplab", "osim", "component"]))""",
        "sensitivity.py": "def _never_called():\n    import opensim\n    import griplab.osim.audit",
    }
    with _appended(package_copy, added):
        ran = _asked_on_import("griplab.cli", package_copy)
        not_run = _asked_on_import("griplab.sensitivity", package_copy)
    assert {"opensim", "griplab.osim.audit", "griplab.osim.component"} <= set(ran)
    assert not_run == []


@pytest.fixture(scope="module")
def lint(package_copy):
    """Run the repository's contracts on the copy of the package, with code appended to some modules."""
    pytest.importorskip("importlinter", reason="import-linter is in the quality group (CI job ci-quality)")
    config = tomllib.loads((package_copy / "pyproject.toml").read_text(encoding="utf-8"))
    ids = {c["name"]: c["id"] for c in config["tool"]["importlinter"]["contracts"]}

    def run(added):
        """``added`` as for ``_appended``. Returns the exit code, the broken triples and the output."""
        with _appended(package_copy, added):
            done = subprocess.run(
                [sys.executable, "-c", "from importlinter.cli import lint_imports_command as c; c()", "--no-cache"],
                cwd=package_copy, capture_output=True, encoding="utf-8", timeout=120, check=False,
                env={**os.environ, "PYTHONPATH": str(package_copy), "PYTHONIOENCODING": "utf-8", "COLUMNS": "200"},
            )
        broken, contract = set(), None
        for line in done.stdout.splitlines():
            contract = ids.get(line.strip(), contract)
            found = re.match(r"(\S+) is not allowed to import (\S+):", line)
            if found:
                broken.add((contract, *found.groups()))
        return done.returncode, broken, done.stdout + done.stderr

    return run


@pytest.mark.parametrize("added", [
    pytest.param({}, id="unchanged"),
    pytest.param({
        "cli.py": "def _probe():\n    import griplab.osim.model",
        "sensitivity.py": "def _probe():\n    import griplab.osim.model",
        "core/compare.py": "import griplab.results",
        "pipeline.py": "import griplab.core.solver1d",
    }, id="allowed"),
])
def test_allowed_imports_keep_every_contract(lint, added):
    """AC-2."""
    code, broken, output = lint(added)
    assert (code, broken) == (0, set()), output


@pytest.mark.parametrize("added, expected", [
    pytest.param(
        {"core/units.py": "import griplab.reference, griplab.sensitivity, griplab.doctor"},
        {("core-no-orchestration", "griplab.core", f"griplab.{m}") for m in ("reference", "sensitivity", "doctor")},
        id="core",
    ),
    # core.compare and core.sweep may import results, so the core contract cannot see beyond it.
    pytest.param(
        {"results.py": "import griplab.reference, griplab.sensitivity, griplab.doctor"},
        {("results-no-orchestration", "griplab.results", f"griplab.{m}") for m in ("reference", "sensitivity", "doctor")},
        id="results",
    ),
    pytest.param(
        {f"{m}.py": "import opensim" for m in (*OUTER, "cli", "sensitivity")},
        {("outer-no-opensim", f"griplab.{m}", "opensim") for m in OUTER}
        | {("cli-sensitivity-no-direct-opensim", f"griplab.{m}", "opensim") for m in ("cli", "sensitivity")},
        id="opensim",
    ),
    # Only griplab.osim is added here, so each "opensim" entry is reached through another module.
    pytest.param(
        {f"{m}.py": "import griplab.osim.model" for m in OUTER},
        {("outer-no-opensim", f"griplab.{m}", target) for m in OUTER for target in ("griplab.osim", "opensim")},
        id="osim",
    ),
])
def test_a_forbidden_import_breaks_its_contract(lint, added, expected):
    """AC-1."""
    code, broken, output = lint(added)
    assert code == 1 and expected <= broken, output
