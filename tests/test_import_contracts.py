"""The "must not import" column of the Layers table in context/ARCHITECTURE.md is enforced."""
import ast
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


def _imports_on_load(node):
    """Names imported when the module is imported: function bodies and `if TYPE_CHECKING:` do not run."""
    if isinstance(node, ast.Import):
        yield from (alias.name for alias in node.names)
    elif isinstance(node, ast.ImportFrom):
        base = ".".join(filter(None, ["griplab" if node.level else "", node.module]))
        yield from (f"{base}.{alias.name}" for alias in node.names)
    elif isinstance(node, ast.Call):
        called = getattr(node.func, "attr", getattr(node.func, "id", ""))
        if called in ("import_module", "__import__") and node.args and isinstance(node.args[0], ast.Constant):
            name = node.args[0].value
            yield "griplab" + name if name.startswith(".") else name
    skipped = []
    if isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef | ast.Lambda):
        skipped = node.body if isinstance(node.body, list) else [node.body]
    elif isinstance(node, ast.If) and getattr(node.test, "attr", getattr(node.test, "id", "")) == "TYPE_CHECKING":
        skipped = node.body
    for child in ast.iter_child_nodes(node):
        if child not in skipped:
            yield from _imports_on_load(child)


def _opensim_on_load(source):
    return [n for n in _imports_on_load(ast.parse(source)) if re.match(r"(opensim|griplab\.osim)(\.|$)", n)]


@pytest.mark.parametrize("source", [
    "import opensim",
    "import griplab.osim.model",
    "from griplab import osim",
    "from griplab.osim.model import load_model",
    "from . import osim",
    "from .osim import model",
    "if flag:\n    import opensim",
    "try:\n    import opensim\nexcept ImportError:\n    pass",
    "class A:\n    import opensim",
    "if TYPE_CHECKING:\n    pass\nelse:\n    import opensim",
    'importlib.import_module("opensim")',
    'x = __import__("opensim")',
    'import_module(".osim", "griplab")',
    'def f(x=importlib.import_module("opensim")):\n    pass',
])
def test_an_import_that_runs_on_load_is_found(source):
    """AC-3."""
    assert _opensim_on_load(source)


@pytest.mark.parametrize("source", [
    "def f():\n    import opensim",
    "async def f():\n    from griplab import osim",
    "class A:\n    def f(self):\n        import opensim",
    'f = lambda: importlib.import_module("opensim")',
    "if TYPE_CHECKING:\n    import opensim",
    "if typing.TYPE_CHECKING:\n    from griplab import osim",
    "from griplab import doctor\nimport opensimulator",
])
def test_an_import_that_does_not_run_on_load_is_allowed(source):
    """AC-3."""
    assert _opensim_on_load(source) == []


@pytest.mark.parametrize("module", ["cli.py", "sensitivity.py"])
def test_cli_and_sensitivity_do_not_load_opensim_on_import(module):
    """AC-3."""
    assert _opensim_on_load((PACKAGE / module).read_text(encoding="utf-8")) == []


@pytest.fixture(scope="module")
def lint(tmp_path_factory):
    """Run the repository's contracts on one copy of the package, with lines appended to some modules."""
    pytest.importorskip("importlinter", reason="import-linter is in the quality group (CI job ci-quality)")
    copy = tmp_path_factory.mktemp("contracts")
    shutil.copytree(PACKAGE, copy / "griplab", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy(REPO_ROOT / "pyproject.toml", copy)
    config = tomllib.loads((copy / "pyproject.toml").read_text(encoding="utf-8"))
    ids = {c["name"]: c["id"] for c in config["tool"]["importlinter"]["contracts"]}

    def run(added):
        """``added`` is {module path: imported modules}. Returns the exit code, broken triples and output."""
        originals = {path: (copy / "griplab" / path).read_text(encoding="utf-8") for path in added}
        try:
            for path, names in added.items():
                lines = "".join(f"\nimport {name}" for name in names)
                (copy / "griplab" / path).write_text(originals[path] + lines + "\n", encoding="utf-8")
            done = subprocess.run(
                [sys.executable, "-c", "from importlinter.cli import lint_imports_command as c; c()", "--no-cache"],
                cwd=copy, env={**os.environ, "PYTHONPATH": str(copy), "PYTHONIOENCODING": "utf-8", "COLUMNS": "200"},
                capture_output=True, encoding="utf-8", timeout=120, check=False,
            )
        finally:
            for path, text in originals.items():
                (copy / "griplab" / path).write_text(text, encoding="utf-8")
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
        "cli.py": ["griplab.core.units\ndef _probe():\n    import griplab.osim.model"],
        "sensitivity.py": ["griplab.core.units\ndef _probe():\n    import griplab.osim.model"],
        "core/compare.py": ["griplab.results"],
        "pipeline.py": ["griplab.core.solver1d"],
    }, id="allowed"),
])
def test_allowed_imports_keep_every_contract(lint, added):
    """AC-2."""
    code, broken, output = lint(added)
    assert (code, broken) == (0, set()), output


@pytest.mark.parametrize("added, expected", [
    pytest.param(
        {"core/units.py": ["griplab.reference", "griplab.sensitivity", "griplab.doctor"]},
        {("core-no-orchestration", "griplab.core", f"griplab.{m}") for m in ("reference", "sensitivity", "doctor")},
        id="core",
    ),
    pytest.param(
        {f"{m}.py": ["opensim"] for m in (*OUTER, "cli", "sensitivity")},
        {("outer-no-opensim", f"griplab.{m}", "opensim") for m in OUTER}
        | {("cli-sensitivity-no-direct-opensim", f"griplab.{m}", "opensim") for m in ("cli", "sensitivity")},
        id="opensim",
    ),
    # Only griplab.osim is added here, so each "opensim" entry is reached through another module.
    pytest.param(
        {f"{m}.py": ["griplab.osim.model"] for m in OUTER},
        {("outer-no-opensim", f"griplab.{m}", target) for m in OUTER for target in ("griplab.osim", "opensim")},
        id="osim",
    ),
])
def test_a_forbidden_import_breaks_its_contract(lint, added, expected):
    """AC-1."""
    code, broken, output = lint(added)
    assert code == 1 and expected <= broken, output
