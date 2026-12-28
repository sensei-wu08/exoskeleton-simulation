"""scripts/sandbox_env.py: machine-local paths, the state folder and the PC-wide mutex."""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))

import sandbox_env  # noqa: E402


@pytest.fixture
def machine(tmp_path):
    """A fake state folder with a paths.json, plus real files for python and the model."""
    python, model = tmp_path / "python.exe", tmp_path / "wrist.osim"
    python.write_text("")
    model.write_text("")
    state = tmp_path / "state"
    state.mkdir()
    entry = {"python": str(python), "model": str(model)}
    (state / "paths.json").write_text(json.dumps({"repo_envs": {sandbox_env.REPO_ID: entry}}))
    return {"env": {"ORCA_AI_OS_STATE_DIR": str(state)}, "python": python, "model": model, "state": state}


def test_state_dir_override_wins(tmp_path):
    env = {"ORCA_AI_OS_STATE_DIR": str(tmp_path), "LOCALAPPDATA": "elsewhere"}
    assert sandbox_env.state_dir(env) == tmp_path


def test_state_dir_defaults_under_local_app_data_on_windows(tmp_path):
    env = {"LOCALAPPDATA": str(tmp_path), "XDG_STATE_HOME": str(tmp_path)}
    assert sandbox_env.state_dir(env) == tmp_path / "orca-ai-os"


def test_paths_come_from_paths_json_when_no_variable_is_set(machine):
    paths = sandbox_env.resolve_griplab_paths(machine["env"])
    assert (paths.python, paths.model) == (machine["python"], machine["model"])


def test_environment_variables_beat_paths_json(machine, tmp_path):
    other = tmp_path / "other.osim"
    other.write_text("")
    paths = sandbox_env.resolve_griplab_paths({**machine["env"], "GRIPLAB_MODEL": str(other)})
    assert (paths.python, paths.model) == (machine["python"], other)


def test_ci_never_reads_paths_json(machine):
    paths = sandbox_env.resolve_griplab_paths({**machine["env"], "CI": "true"})
    assert (paths.python, paths.model) == (None, None)


def test_missing_paths_json_leaves_both_unknown(tmp_path):
    paths = sandbox_env.resolve_griplab_paths({"ORCA_AI_OS_STATE_DIR": str(tmp_path)})
    assert (paths.python, paths.model) == (None, None)


@pytest.mark.parametrize("text", ["{not json", "[]", '{"repo_envs": 3}'])
def test_malformed_paths_json_is_an_error_not_a_silent_skip(machine, text):
    (machine["state"] / "paths.json").write_text(text)
    with pytest.raises(sandbox_env.SandboxEnvError, match=r"paths\.json"):
        sandbox_env.resolve_griplab_paths(machine["env"])


def test_a_configured_path_that_is_not_a_file_is_an_error(machine, tmp_path):
    env = {**machine["env"], "GRIPLAB_MODEL": str(tmp_path / "gone.osim")}
    with pytest.raises(sandbox_env.SandboxEnvError, match="GRIPLAB_MODEL"):
        sandbox_env.resolve_griplab_paths(env)


def test_atomic_write_replaces_the_file_and_leaves_no_temporary(tmp_path):
    target = tmp_path / "a.json"
    target.write_text("old")
    sandbox_env.atomic_write_text(target, "new\n")
    assert target.read_bytes() == b"new\n"
    assert [p.name for p in tmp_path.iterdir()] == ["a.json"]


def _hold_in_child(name: str, **env: str) -> subprocess.Popen:
    code = (
        "import sys; sys.path.insert(0, sys.argv[1]); import sandbox_env\n"
        "with sandbox_env.os_mutex(sys.argv[2], 5):\n"
        "    print('held', flush=True); sys.stdin.read()\n"
    )
    child = subprocess.Popen(
        [sys.executable, "-c", code, str(SCRIPTS), name],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env={**os.environ, **env},
    )
    assert child.stdout.readline().strip() == "held"
    return child


def test_mutex_excludes_another_process_and_frees_when_it_dies(tmp_path):
    name = f"orca-test-{os.getpid()}-{tmp_path.name}"
    # Another worktree has its own temporary folder; the lock must not depend on it.
    child = _hold_in_child(name, TMP=str(tmp_path), TEMP=str(tmp_path), TMPDIR=str(tmp_path))
    try:
        with pytest.raises(sandbox_env.MutexBusyError), sandbox_env.os_mutex(name, 0.1):
            pass
    finally:
        child.kill()
        child.wait()
        child.stdin.close()
        child.stdout.close()
    with sandbox_env.os_mutex(name, 5) as held:
        assert held is None
