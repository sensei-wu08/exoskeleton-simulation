"""Prepare a git worktree as a sandbox: its own port, git safety settings and .env.sandbox.

Usage: python scripts/worktree_setup.py [--root <worktree>]

Standard library only. In CI (CI=true) the port and the git settings are skipped. A real .env is
never read or copied.
"""

from __future__ import annotations

import argparse
import errno
import json
import os
import shutil
import socket
import subprocess
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path

from sandbox_env import (
    REPO_ID,
    REPO_ROOT,
    GriplabPaths,
    MutexBusyError,
    SandboxEnvError,
    as_object,
    atomic_write_text,
    is_ci,
    os_mutex,
    read_json_object,
    resolve_griplab_paths,
    state_dir,
)

PORT_BLOCK = range(10100, 10200)
PORTS_SCHEMA_VERSION = 1
NOREPLY_EMAIL = "273329730+sensei-wu08@users.noreply.github.com"


def port_is_free(port: int) -> bool:
    """Whether nothing listens on the port, on any local address (a server may bind only one)."""
    for host in ("127.0.0.1", "0.0.0.0", "::1", "::"):  # noqa: S104 -- a probe; it never listens
        try:
            with socket.socket(socket.AF_INET6 if ":" in host else socket.AF_INET) as probe:
                probe.bind((host, port))
        except OSError as exc:
            if exc.errno not in {errno.EADDRNOTAVAIL, errno.EAFNOSUPPORT}:  # those: no IPv6 here
                return False
    return True


def _allocations(data: dict[str, object]) -> dict[str, dict[str, int]]:
    """Every repo's {worktree path: port}. An unrecognised layout is an error, never overwritten."""
    if not data:
        return {}
    if data.get("schema_version") != PORTS_SCHEMA_VERSION:
        raise SandboxEnvError(f"ports.json: schema_version is not {PORTS_SCHEMA_VERSION}")
    result: dict[str, dict[str, int]] = {}
    for repo, raw in as_object(data.get("allocations"), "ports.json allocations").items():
        where = f"ports.json allocations.{repo}"
        ports: dict[str, int] = {}
        for tree, port in as_object(raw, where).items():
            if not isinstance(port, int) or isinstance(port, bool):
                raise SandboxEnvError(f"{where}: port must be an integer, got {port!r}")
            ports[tree] = port
        result[repo] = ports
    return result


def allocate_port(state: Path, worktree: Path) -> int:
    """This worktree's port from the repo's block, recorded in ports.json; the same one on every run."""
    state.mkdir(parents=True, exist_ok=True)
    ports_file = state / "ports.json"
    key = worktree.resolve().as_posix()
    with os_mutex("orca-ai-os-ports", 30):
        data = read_json_object(ports_file)
        allocations = _allocations(data)
        mine = {tree: port for tree, port in allocations.get(REPO_ID, {}).items() if Path(tree).is_dir()}
        allocations[REPO_ID] = mine
        if mine.get(key) not in PORT_BLOCK:
            taken = {port for ports in allocations.values() for port in ports.values()}
            port = next((p for p in PORT_BLOCK if p not in taken and port_is_free(p)), None)
            if port is None:
                raise SandboxEnvError(f"no free port in {PORT_BLOCK.start}-{PORT_BLOCK.stop - 1}")
            mine[key] = port
        updated = {**data, "schema_version": PORTS_SCHEMA_VERSION, "allocations": allocations}
        atomic_write_text(ports_file, json.dumps(updated, indent=2) + "\n")
        return mine[key]


def configure_git(worktree: Path) -> None:
    """No stored credentials and the noreply address, for this worktree only."""
    git = shutil.which("git")
    if git is None:
        raise SandboxEnvError("git is not on PATH")
    for arguments in (
        ("extensions.worktreeConfig", "true"),  # without it, --worktree fails in a linked worktree
        ("--worktree", "credential.helper", ""),
        ("--worktree", "user.email", NOREPLY_EMAIL),
    ):
        done = subprocess.run(  # noqa: S603 -- fixed arguments, no shell
            [git, "config", *arguments], cwd=worktree, capture_output=True, text=True, check=False
        )
        if done.returncode != 0:
            raise SandboxEnvError(f"git config {' '.join(arguments)} failed: {done.stderr.strip()}")


def sandbox_variables(root: Path, paths: GriplabPaths, port: int | None) -> dict[str, str]:
    """The variables of .env.sandbox. Anything unknown on this machine is left out."""
    sandbox = root / ".sandbox"
    variables = {
        # The worktree's own src/, not the checkout the editable install points at.
        "PYTHONPATH": (root / "src").as_posix(),
        "TMP": (sandbox / "tmp").as_posix(),
        "TEMP": (sandbox / "tmp").as_posix(),
        "GRIPLAB_OUT_DIR": (sandbox / "artifacts" / "runs").as_posix(),
        "MPLBACKEND": "Agg",
        "CLAUDE_CODE_SUBPROCESS_ENV_SCRUB": "1",
    }
    if paths.python is not None:
        variables["GRIPLAB_PYTHON"] = paths.python.as_posix()
    if paths.model is not None:
        variables["GRIPLAB_MODEL"] = paths.model.as_posix()
    if port is not None:
        variables["ORCA_PORT"] = str(port)
    return variables


def setup(root: Path, env: Mapping[str, str]) -> None:
    if not root.is_dir():
        raise SandboxEnvError(f"--root is not a folder: {root}")
    root = root.resolve()
    paths = resolve_griplab_paths(env)
    port = None
    if not is_ci(env):
        port = allocate_port(state_dir(env), root)
        configure_git(root)
    for name in ("tmp", "data", "artifacts"):
        (root / ".sandbox" / name).mkdir(parents=True, exist_ok=True)
    lines = [f'{key}="{value}"\n' for key, value in sandbox_variables(root, paths, port).items()]
    atomic_write_text(root / ".env.sandbox", "".join(lines))
    print(f"sandbox ready: port {port or 'none (CI)'}, OpenSim model {'set' if paths.model else 'not configured'}")


def main(argv: Sequence[str] | None = None, env: Mapping[str, str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Prepare a git worktree as a sandbox.")
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="the worktree (default: this checkout)")
    args = parser.parse_args(argv)
    try:
        setup(args.root, os.environ if env is None else env)
    except (SandboxEnvError, MutexBusyError, OSError) as exc:
        print(f"error: worktree setup: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
