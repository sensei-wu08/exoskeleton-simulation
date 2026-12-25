"""Machine-local paths, the state folder and the PC-wide mutex, shared by the sandbox scripts.

Standard library only. No machine path is written here: the griplab Python and the OpenSim model
come from GRIPLAB_PYTHON / GRIPLAB_MODEL, else from paths.json in the state folder. In CI
(CI=true) paths.json is never read.
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import time
from collections.abc import Generator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import cast

REPO_ID = "exoskeleton-simulation"
REPO_ROOT = Path(__file__).resolve().parent.parent
STATE_DIR_VARIABLE = "ORCA_AI_OS_STATE_DIR"


class SandboxEnvError(Exception):
    """The machine-local configuration is unusable; the message says which part."""


class MutexBusyError(Exception):
    """Another process holds the mutex."""


@dataclass(frozen=True)
class GriplabPaths:
    """None means "not configured on this machine"; a set path always exists."""

    python: Path | None
    model: Path | None


def is_ci(env: Mapping[str, str]) -> bool:
    return env.get("CI", "").strip().lower() in {"1", "true"}


def state_dir(env: Mapping[str, str]) -> Path:
    """The machine-local state folder. It is not created here."""
    override = env.get(STATE_DIR_VARIABLE)
    if override:
        return Path(override)
    base = env.get("LOCALAPPDATA") or env.get("XDG_STATE_HOME")
    return (Path(base) if base else Path.home() / ".local" / "state") / "orca-ai-os"


def read_json_object(path: Path) -> dict[str, object]:
    """The JSON object in ``path`` ({} if the file does not exist); anything else is an error."""
    try:
        data: object = json.loads(path.read_text(encoding="utf-8-sig"))
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as exc:
        raise SandboxEnvError(f"cannot read {path.name}: {exc}") from exc
    return as_object(data, path.name)


def as_object(value: object, where: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise SandboxEnvError(f"{where}: expected a JSON object")
    return cast("dict[str, object]", value)


def _configured_paths(env: Mapping[str, str]) -> dict[str, object]:
    """This repo's entry in paths.json: repo_envs.<REPO_ID> = {"python": ..., "model": ...}."""
    if is_ci(env):
        return {}
    data = read_json_object(state_dir(env) / "paths.json")
    repo_envs = as_object(data.get("repo_envs", {}), "paths.json repo_envs")
    return as_object(repo_envs.get(REPO_ID, {}), f"paths.json repo_envs.{REPO_ID}")


def resolve_griplab_paths(env: Mapping[str, str]) -> GriplabPaths:
    """GRIPLAB_PYTHON / GRIPLAB_MODEL, else paths.json. A path that is set but wrong is an error."""
    names = {"python": "GRIPLAB_PYTHON", "model": "GRIPLAB_MODEL"}
    needs_file = any(not env.get(variable) for variable in names.values())
    configured = _configured_paths(env) if needs_file else {}

    def resolve(key: str) -> Path | None:
        source = names[key]
        value: object = env.get(source)
        if not value:
            source, value = f"paths.json repo_envs.{REPO_ID}.{key}", configured.get(key)
        if value is None:
            return None
        if not isinstance(value, str) or not Path(value).is_file():
            raise SandboxEnvError(f"{source} does not point to a file: {value!r}")
        return Path(value)

    return GriplabPaths(python=resolve("python"), model=resolve("model"))


def atomic_write_text(path: Path, text: str) -> None:
    """Replace ``path`` in one step (UTF-8, LF), so a reader never sees half a file."""
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="\n") as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


if sys.platform == "win32":
    import ctypes
    from ctypes import wintypes

    _WAIT_OBJECT_0 = 0x0
    _WAIT_ABANDONED = 0x80  # the previous holder died; ownership passes to this process
    _WAIT_TIMEOUT = 0x102

    _kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    _kernel32.CreateMutexW.argtypes = [wintypes.LPVOID, wintypes.BOOL, wintypes.LPCWSTR]
    _kernel32.CreateMutexW.restype = wintypes.HANDLE
    _kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    _kernel32.WaitForSingleObject.restype = wintypes.DWORD
    _kernel32.ReleaseMutex.argtypes = [wintypes.HANDLE]
    _kernel32.CloseHandle.argtypes = [wintypes.HANDLE]

    @contextmanager
    def os_mutex(name: str, timeout_sec: float) -> Generator[None]:
        """Hold the session-wide mutex ``Local\\<name>``; the OS frees it if this process dies."""
        handle = _kernel32.CreateMutexW(None, False, f"Local\\{name}")
        if not handle:
            raise ctypes.WinError(ctypes.get_last_error())
        try:
            result = _kernel32.WaitForSingleObject(handle, int(timeout_sec * 1000))
            if result == _WAIT_TIMEOUT:
                raise MutexBusyError(f"another process holds {name}")
            if result not in {_WAIT_OBJECT_0, _WAIT_ABANDONED}:
                raise ctypes.WinError(ctypes.get_last_error())
            try:
                yield
            finally:
                _kernel32.ReleaseMutex(handle)
        finally:
            _kernel32.CloseHandle(handle)

else:
    import fcntl

    @contextmanager
    def os_mutex(name: str, timeout_sec: float) -> Generator[None]:
        """Hold an exclusive lock on ``/tmp/<name>.lock``; it is freed if this process dies.

        Not ``tempfile.gettempdir()``: each sandbox sets its own TMP, so they would not share a lock.
        """
        deadline = time.monotonic() + timeout_sec
        with Path(f"/tmp/{name}.lock").open("a", encoding="utf-8") as stream:  # noqa: S108 -- see above
            while True:
                try:
                    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise MutexBusyError(f"another process holds {name}") from None
                    time.sleep(0.05)
            yield
