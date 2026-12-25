"""scripts/worktree_setup.py: ports, worktree-local git config and .env.sandbox, on temporary folders."""
import json
import os
import socket
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))

import sandbox_env  # noqa: E402
import worktree_setup  # noqa: E402

REPO = sandbox_env.REPO_ID
IDENTITY = {
    f"GIT_{who}_{what}": value
    for who in ("AUTHOR", "COMMITTER")
    for what, value in (("NAME", "t"), ("EMAIL", "t@example.test"))
}


def git(cwd: Path, *args: str) -> str:
    done = subprocess.run(
        ["git", *args], cwd=cwd, env={**os.environ, **IDENTITY}, capture_output=True, text=True, check=True
    )
    return done.stdout.strip()


@pytest.fixture
def all_ports_free(monkeypatch):
    """Port choice must not depend on what else runs on this machine."""
    monkeypatch.setattr(worktree_setup, "port_is_free", lambda port: True)


@pytest.fixture
def worktree(tmp_path):
    """A linked worktree of a temporary repository, whose main checkout has its own identity."""
    main = tmp_path / "main"
    main.mkdir()
    git(main, "init", "-q")
    git(main, "config", "user.email", "main@example.test")
    git(main, "commit", "-q", "--allow-empty", "-m", "start")
    linked = tmp_path / "linked tree"
    git(main, "worktree", "add", "-q", "-b", "linked", str(linked))
    return linked


def folder(parent: Path, name: str) -> Path:
    path = parent / name
    path.mkdir()
    return path


def read_ports(state: Path) -> dict:
    return json.loads((state / "ports.json").read_text(encoding="utf-8"))


def read_env(root: Path) -> dict[str, str]:
    text = (root / ".env.sandbox").read_bytes().decode("utf-8")
    assert "\r" not in text
    pairs = [line.split("=", 1) for line in text.splitlines()]
    # Quoted, because paths here hold spaces and a shell that sources the file would cut them.
    assert all(value[0] == value[-1] == '"' for _, value in pairs)
    return {key: value[1:-1] for key, value in pairs}


# ------------------------------------------------------------------ ports


@pytest.mark.usefixtures("all_ports_free")
def test_first_allocation_creates_the_state_folder_and_uses_the_first_port(tmp_path):
    state, tree = tmp_path / "new" / "state", folder(tmp_path, "a")
    assert worktree_setup.allocate_port(state, tree) == 10100
    assert read_ports(state) == {
        "schema_version": 1,
        "allocations": {REPO: {tree.resolve().as_posix(): 10100}},
    }


@pytest.mark.usefixtures("all_ports_free")
def test_a_worktree_keeps_its_port_on_a_second_run(tmp_path):
    first, second = folder(tmp_path, "a"), folder(tmp_path, "b")
    ports = [worktree_setup.allocate_port(tmp_path, t) for t in (first, second, first, second)]
    assert ports == [10100, 10101, 10100, 10101]


@pytest.mark.usefixtures("all_ports_free")
def test_removed_worktrees_free_their_port_but_other_repos_and_keys_are_untouched(tmp_path):
    gone = (tmp_path / "gone").as_posix()
    original = {
        "schema_version": 1,
        "note": "keep me",
        "allocations": {REPO: {gone: 10100}, "other-repo": {gone: 10101}},
    }
    (tmp_path / "ports.json").write_text(json.dumps(original))
    tree = folder(tmp_path, "a")
    assert worktree_setup.allocate_port(tmp_path, tree) == 10100
    after = read_ports(tmp_path)
    assert after["note"] == "keep me"
    assert after["allocations"] == {REPO: {tree.resolve().as_posix(): 10100}, "other-repo": {gone: 10101}}


@pytest.mark.usefixtures("all_ports_free")
def test_a_port_recorded_for_another_repo_is_never_handed_out(tmp_path):
    data = {"schema_version": 1, "allocations": {"other-repo": {"x": 10100}}}
    (tmp_path / "ports.json").write_text(json.dumps(data))
    assert worktree_setup.allocate_port(tmp_path, folder(tmp_path, "a")) == 10101


def test_a_port_in_use_is_skipped(tmp_path, monkeypatch):
    monkeypatch.setattr(worktree_setup, "port_is_free", lambda port: port >= 10102)
    assert worktree_setup.allocate_port(tmp_path, folder(tmp_path, "a")) == 10102


def test_a_full_block_is_an_error(tmp_path, monkeypatch):
    monkeypatch.setattr(worktree_setup, "port_is_free", lambda port: False)
    with pytest.raises(sandbox_env.SandboxEnvError, match="10100-10199"):
        worktree_setup.allocate_port(tmp_path, folder(tmp_path, "a"))
    assert not (tmp_path / "ports.json").exists()


def _has_ipv6_loopback() -> bool:
    try:
        with socket.socket(socket.AF_INET6) as probe:
            probe.bind(("::1", 0))
    except OSError:
        return False
    return True


ANY_IPV4 = "0.0.0.0"  # noqa: S104 -- the usual default of a dev server


@pytest.mark.parametrize("host", ["127.0.0.1", ANY_IPV4, *(["::1", "::"] if _has_ipv6_loopback() else [])])
def test_port_is_free_sees_a_socket_listening_on_any_local_address(host):
    with socket.socket(socket.AF_INET6 if ":" in host else socket.AF_INET) as busy:
        busy.bind((host, 0))
        busy.listen()
        assert not worktree_setup.port_is_free(busy.getsockname()[1])


@pytest.mark.usefixtures("all_ports_free")
def test_concurrent_setups_get_different_ports(tmp_path):
    trees = [folder(tmp_path, f"t{i}") for i in range(6)]
    with ThreadPoolExecutor(6) as pool:
        ports = list(pool.map(lambda t: worktree_setup.allocate_port(tmp_path, t), trees))
    assert sorted(ports) == list(range(10100, 10106))


@pytest.mark.parametrize(
    "text",
    [
        "{broken",
        "[]",
        '{"allocations": {}}',
        '{"schema_version": 2, "allocations": {}}',
        '{"schema_version": 1}',
        '{"schema_version": 1, "allocations": {"other-repo": [10100]}}',
        '{"schema_version": 1, "allocations": {"other-repo": {"x": "10100"}}}',
        '{"schema_version": 1, "allocations": {"other-repo": {"x": true}}}',
    ],
)
def test_an_unrecognised_ports_file_stops_setup_and_is_left_alone(tmp_path, capsys, text):
    ports = tmp_path / "ports.json"
    ports.write_text(text)
    root = folder(tmp_path, "a")
    code = worktree_setup.main(["--root", str(root)], {"ORCA_AI_OS_STATE_DIR": str(tmp_path)})
    assert code == 1
    assert "ports.json" in capsys.readouterr().err
    assert ports.read_text() == text
    assert not (root / ".env.sandbox").exists()


# ------------------------------------------------------------------ git


def test_git_settings_apply_to_this_worktree_only(worktree, tmp_path):
    worktree_setup.configure_git(worktree)
    noreply = "273329730+sensei-wu08@users.noreply.github.com"
    assert git(worktree, "config", "user.email") == noreply
    assert git(worktree, "config", "--worktree", "--get-all", "credential.helper") == ""
    assert git(tmp_path / "main", "config", "user.email") == "main@example.test"


def test_a_folder_that_is_not_a_repository_is_reported(tmp_path, monkeypatch):
    monkeypatch.setenv("GIT_CEILING_DIRECTORIES", str(tmp_path.parent))
    with pytest.raises(sandbox_env.SandboxEnvError, match="git config"):
        worktree_setup.configure_git(tmp_path)


# ------------------------------------------------------------------ whole setup


@pytest.mark.usefixtures("all_ports_free")
def test_local_setup_writes_a_complete_env_file(worktree, tmp_path):
    state = folder(tmp_path, "state")
    python, model = tmp_path / "python.exe", tmp_path / "wrist.osim"
    python.write_text("")
    model.write_text("")
    entry = {"python": str(python), "model": str(model)}
    (state / "paths.json").write_text(json.dumps({"repo_envs": {REPO: entry}}))
    (worktree / ".env").write_text("API_KEY=do-not-copy\n")

    assert worktree_setup.main(["--root", str(worktree)], {"ORCA_AI_OS_STATE_DIR": str(state)}) == 0

    root = worktree.resolve().as_posix()
    assert read_env(worktree) == {
        "PYTHONPATH": f"{root}/src",
        "TMP": f"{root}/.sandbox/tmp",
        "TEMP": f"{root}/.sandbox/tmp",
        "GRIPLAB_OUT_DIR": f"{root}/.sandbox/artifacts/runs",
        "MPLBACKEND": "Agg",
        "CLAUDE_CODE_SUBPROCESS_ENV_SCRUB": "1",
        "GRIPLAB_PYTHON": python.as_posix(),
        "GRIPLAB_MODEL": model.as_posix(),
        "ORCA_PORT": "10100",
    }
    assert sorted(p.name for p in (worktree / ".sandbox").iterdir()) == ["artifacts", "data", "tmp"]
    assert git(worktree, "config", "user.email").startswith("273329730+")


def test_ci_setup_touches_neither_the_state_folder_nor_git(worktree, tmp_path):
    state = tmp_path / "state"
    env = {"CI": "true", "ORCA_AI_OS_STATE_DIR": str(state)}
    assert worktree_setup.main(["--root", str(worktree)], env) == 0
    assert {"ORCA_PORT", "GRIPLAB_MODEL", "GRIPLAB_PYTHON"}.isdisjoint(read_env(worktree))
    assert not state.exists()
    assert git(worktree, "config", "user.email") == "main@example.test"


def test_a_missing_root_is_an_error(tmp_path, capsys):
    assert worktree_setup.main(["--root", str(tmp_path / "nowhere")], {"CI": "true"}) == 1
    assert "nowhere" in capsys.readouterr().err


# ------------------------------------------------------------------ shims


def run_shim(*args: str) -> int:
    """Run the shim native to this platform with this Python."""
    if sys.platform == "win32":
        command = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File"]
        shim = SCRIPTS / "worktree_setup.ps1"
    else:
        command, shim = ["sh"], SCRIPTS / "worktree_setup.sh"
    env = {**os.environ, "CI": "true", "GRIPLAB_PYTHON": sys.executable}
    env.pop("GRIPLAB_MODEL", None)
    return subprocess.run([*command, str(shim), *args], env=env, capture_output=True, check=False).returncode


def test_shim_passes_arguments_with_spaces_and_the_exit_code(tmp_path):
    root = folder(tmp_path, "with space")
    assert run_shim("--root", str(root)) == 0
    assert (root / ".env.sandbox").is_file()
    assert run_shim("--no-such-option") == 2


def test_the_posix_shim_has_unix_line_endings():
    assert b"\r" not in (SCRIPTS / "worktree_setup.sh").read_bytes()
