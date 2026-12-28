"""The conftest skip / --require-opensim rule, exercised in a throwaway pytest run."""
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

try:
    import opensim  # noqa: F401

    _OPENSIM_OK = True
except Exception:
    _OPENSIM_OK = False

needs_opensim_import = pytest.mark.skipif(
    not _OPENSIM_OK,
    reason="opensim is not importable here, so the 'opensim present, model unset/present' scenarios cannot be exercised",
)

# One worker under xdist: `child_runs` starts every throwaway run once per process that uses it.
pytestmark = pytest.mark.xdist_group("opensim_gate")

CONFTEST = Path(__file__).with_name("conftest.py")

PYTEST_INI = "[pytest]\nmarkers =\n    opensim: needs opensim\n"

# Variables the outer pytest run may carry that must not reach a throwaway child run: the model
# path (each scenario sets it explicitly), every PYTEST_* setting, and colour forcing, which
# changes how pytest formats the summary line the tests parse.
_CHILD_ENV_DROP = ("GRIPLAB_MODEL", "PY_COLORS", "FORCE_COLOR")


def _dropped_from_child(key):
    return key in _CHILD_ENV_DROP or key.startswith("PYTEST_")


def _child_env(parent=None, **overrides):
    """The parent environment (os.environ by default) minus anything that would change the child
    pytest run."""
    parent = os.environ if parent is None else parent
    env = {k: v for k, v in parent.items() if not _dropped_from_child(k)}
    env["PYTHONIOENCODING"] = "utf-8"  # the parent decodes the child's output as UTF-8
    env.update(overrides)
    return env


def _pytest_child(cwd, args, env):
    return subprocess.run(
        [sys.executable, "-m", "pytest", "-p", "no:cacheprovider", "-rs", *args],
        cwd=cwd, env=env, capture_output=True, encoding="utf-8", errors="replace",
    )


def _summary(r):
    """The child's final pytest summary line; fails with the full output if there is none."""
    lines = r.stdout.strip().splitlines()
    assert lines, f"child pytest printed nothing (exit {r.returncode}); stderr:\n{r.stderr}"
    return lines[-1]

DUMMY = """
import pytest

@pytest.mark.opensim
def test_needs_opensim():
    assert False, "must never run in these scenarios"

@pytest.mark.opensim
def test_needs_model(model_path):
    assert False, "must never run in these scenarios"

def test_plain():
    pass
"""


def _run(tmp_path, *args, model=None, parent=None):
    shutil.copy(CONFTEST, tmp_path / "conftest.py")
    (tmp_path / "pytest.ini").write_text(PYTEST_INI)
    (tmp_path / "test_dummy.py").write_text(DUMMY)
    env = _child_env(parent) if model is None else _child_env(parent, GRIPLAB_MODEL=str(model))
    return tmp_path, args, env


# Settings an outer run might carry, given to the "leaked" scenarios as their parent environment.
LEAKED = {
    "PYTEST_ADDOPTS": "--definitely-not-a-pytest-option",
    "PYTEST_PLUGINS": "definitely_not_a_plugin_module",
    "PYTEST_FOO": "bogus",  # not in any fixed list: dropped by the PYTEST_ prefix
    "PY_COLORS": "1",
    "FORCE_COLOR": "1",
}


class _ChildRuns(dict):
    """name -> future of that scenario's child pytest run.

    Scenarios that come out as the same invocation (same arguments, environment and folder
    contents) share one child. That is what a "leaked" scenario is when nothing leaks; one leaked
    variable makes its environment differ, so it gets its own run.
    """

    def __init__(self, scenarios, folder_for, pool):
        super().__init__()
        self.scenarios, self.folder_for, self.pool = scenarios, folder_for, pool
        self.started = {}

    def __missing__(self, name):
        runner, args, kwargs = self.scenarios[name]
        cwd, argv, env = runner(self.folder_for(name), *args, **kwargs)
        files = {p.relative_to(cwd).as_posix(): p.read_bytes() for p in cwd.rglob("*") if p.is_file()}
        key = (tuple(argv), tuple(sorted(env.items())), tuple(sorted(files.items())))
        if key not in self.started:
            self.started[key] = self.pool.submit(_pytest_child, cwd, argv, env)
        self[name] = self.started[key]
        return self[name]


@pytest.fixture(scope="module")
def child_runs(tmp_path_factory):
    """The throwaway pytest runs of this module. Each only reads its own folder and is given its
    own environment, so none of them touches os.environ. They are all started together."""
    parent = {**os.environ, **LEAKED}
    missing = tmp_path_factory.mktemp("missing")
    scenarios = {
        "unset": (_run, (), {}),
        "missing": (_run, (), {"model": missing / "nope.osim"}),
        "require": (_run, ("--require-opensim",), {}),
        "present": (_run_present, (), {}),
        "unmarked": (_run_unmarked, (), {}),
        "unmarked-require": (_run_unmarked, ("--require-opensim",), {}),
        "stub": (_run_with_stub, (), {}),
        "stub-require": (_run_with_stub, ("--require-opensim",), {}),
        "session": (_run_session, (), {}),
        "session-require": (_run_session, ("--require-opensim",), {}),
        **{
            f"leaked{runner.__name__}": (runner, (), {"parent": parent})
            for runner in (_run, _run_unmarked, _run_with_stub, _run_session)
        },
    }
    with ThreadPoolExecutor(max_workers=4) as pool:
        runs = _ChildRuns(scenarios, lambda name: missing if name == "missing" else tmp_path_factory.mktemp(name), pool)
        for name in scenarios:
            runs[name]
        yield runs


@needs_opensim_import
def test_opensim_tests_skip_when_model_unset(child_runs):
    r = child_runs["unset"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "2 skipped" in r.stdout and "1 passed" in r.stdout, r.stdout
    assert "GRIPLAB_MODEL" in r.stdout


def test_opensim_tests_skip_when_model_file_missing(child_runs):
    r = child_runs["missing"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "2 skipped" in r.stdout, r.stdout


def test_require_opensim_turns_skips_into_failures(child_runs):
    r = child_runs["require"].result()
    assert r.returncode != 0, r.stdout + r.stderr
    assert "2 failed" in r.stdout and "1 passed" in r.stdout, r.stdout


def _run_present(tmp_path):
    model = tmp_path / "fake.osim"
    model.write_text("<x/>")
    shutil.copy(CONFTEST, tmp_path / "conftest.py")
    (tmp_path / "pytest.ini").write_text(PYTEST_INI)
    (tmp_path / "test_ok.py").write_text(
        "import pytest\n\n@pytest.mark.opensim\ndef test_runs(model_path):\n    assert model_path.name == 'fake.osim'\n"
    )
    return tmp_path, ["--require-opensim"], _child_env(GRIPLAB_MODEL=str(model))


@needs_opensim_import
def test_marked_tests_run_when_opensim_and_model_present(child_runs):
    r = child_runs["present"].result()
    assert r.returncode == 0 and "1 passed" in _summary(r), r.stdout + r.stderr


UNMARKED_DUMMY = """
def test_unmarked_uses_model_path(model_path):
    assert False, "must never run in these scenarios"

def test_plain():
    pass
"""


def _run_unmarked(tmp_path, *args, parent=None):
    shutil.copy(CONFTEST, tmp_path / "conftest.py")
    (tmp_path / "pytest.ini").write_text(PYTEST_INI)
    (tmp_path / "test_unmarked.py").write_text(UNMARKED_DUMMY)
    return tmp_path, args, _child_env(parent)


def test_unmarked_model_path_user_skips_without_flag(child_runs):
    r = child_runs["unmarked"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "1 skipped" in r.stdout and "1 passed" in r.stdout and "1 error" not in r.stdout, r.stdout


def test_unmarked_model_path_user_fails_not_errors_under_require_opensim(child_runs):
    r = child_runs["unmarked-require"].result()
    assert r.returncode != 0, r.stdout + r.stderr
    assert "1 failed" in r.stdout and "1 passed" in r.stdout, r.stdout
    assert "error" not in _summary(r), r.stdout


# --- the "opensim missing" path, forced with a stub even when opensim is installed -------------

STUB = 'raise ImportError("opensim stub: import deliberately fails in this throwaway run")\n'


def _run_with_stub(tmp_path, *args, parent=None):
    """Run the DUMMY tests in a child pytest where `import opensim` raises ImportError.

    The stub lives in its own directory that comes first on the child's PYTHONPATH. That
    entry is searched before site-packages, so it shadows the real opensim wherever the
    child's cwd is, instead of relying on the cwd being on sys.path.
    """
    stub_dir = tmp_path / "stub"
    stub_dir.mkdir()
    (stub_dir / "opensim.py").write_text(STUB)
    work = tmp_path / "work"
    work.mkdir()
    shutil.copy(CONFTEST, work / "conftest.py")
    (work / "pytest.ini").write_text(PYTEST_INI)
    (work / "test_dummy.py").write_text(DUMMY)
    return work, args, _child_env(parent, PYTHONPATH=str(stub_dir))


def test_stubbed_opensim_import_failure_skips_without_flag(child_runs):
    r = child_runs["stub"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "2 skipped" in r.stdout and "1 passed" in r.stdout, r.stdout
    assert "opensim is not importable" in r.stdout, r.stdout
    assert "opensim stub" in r.stdout, r.stdout  # the ImportError text reaches the skip reason


def test_stubbed_opensim_import_failure_fails_under_require_opensim(child_runs):
    r = child_runs["stub-require"].result()
    assert r.returncode != 0, r.stdout + r.stderr
    last = _summary(r)
    assert "2 failed" in last and "1 passed" in last and "error" not in last, r.stdout
    assert "opensim is not importable" in r.stdout, r.stdout


# --- session-scoped model fixtures (lm, backend) under the gate ------------------------------------

SESSION_DUMMY = """
import pytest

@pytest.fixture(scope="session")
def built_on_lm(lm):
    return lm

@pytest.mark.opensim
def test_marked_uses_lm(lm):
    assert False, "must never run in these scenarios"

def test_unmarked_uses_backend(backend):
    assert False, "must never run in these scenarios"

def test_unmarked_uses_session_fixture_on_lm(built_on_lm):
    assert False, "must never run in these scenarios"

def test_plain():
    pass
"""


def _run_session(tmp_path, *args, parent=None):
    shutil.copy(CONFTEST, tmp_path / "conftest.py")
    (tmp_path / "pytest.ini").write_text(PYTEST_INI)
    (tmp_path / "test_session.py").write_text(SESSION_DUMMY)
    return tmp_path, args, _child_env(parent)


def test_session_fixture_users_skip_without_flag(child_runs):
    r = child_runs["session"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    last = _summary(r)
    assert "3 skipped" in last and "1 passed" in last and "error" not in last, r.stdout


def test_session_fixture_users_fail_not_error_under_require_opensim(child_runs):
    r = child_runs["session-require"].result()
    assert r.returncode != 0, r.stdout + r.stderr
    last = _summary(r)
    assert "3 failed" in last and "1 passed" in last and "error" not in last, r.stdout
    assert "--require-opensim: GRIPLAB_MODEL is not set" in r.stdout or not _OPENSIM_OK, r.stdout


# --- child runs are isolated from the parent's pytest settings ------------------------------------

@pytest.mark.parametrize("runner", [_run, _run_unmarked, _run_with_stub, _run_session])
def test_child_runs_ignore_parent_pytest_env(child_runs, runner):
    """A PYTEST_ADDOPTS/PYTEST_PLUGINS set for the outer run must not leak into the throwaway run."""
    r = child_runs[f"leaked{runner.__name__}"].result()
    assert r.returncode == 0, r.stdout + r.stderr
    assert "skipped" in _summary(r), r.stdout + r.stderr
    assert "\x1b[" not in r.stdout, "PY_COLORS/FORCE_COLOR leaked into the child run"


def test_child_env_drops_every_pytest_variable_and_colour_forcing(monkeypatch):
    for key in ("PYTEST_FOO", "PYTEST_THEME", "PY_COLORS", "FORCE_COLOR", "GRIPLAB_MODEL"):
        monkeypatch.setenv(key, "1")
    monkeypatch.setenv("UNRELATED_VAR", "kept")
    env = _child_env()
    assert not [k for k in env if k.startswith("PYTEST_")]
    assert "PY_COLORS" not in env and "FORCE_COLOR" not in env and "GRIPLAB_MODEL" not in env
    assert env["UNRELATED_VAR"] == "kept"
