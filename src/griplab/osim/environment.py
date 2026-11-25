"""Environment identity and pure helpers (hashing, version matching). No top-level opensim import."""

from __future__ import annotations

import hashlib
import platform
import re
import subprocess
import sys
from collections.abc import Iterable
from pathlib import Path

EXPECTED_OPENSIM_VERSION = "4.6"

_CHUNK = 1 << 20
_VERSION_SPLIT = re.compile(r"[.\-+_ ]")


def sha256_of_file(path: Path) -> str:
    """Lower-case hex SHA-256 of a file, read in chunks. The file is opened read-only."""
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        while chunk := handle.read(_CHUNK):
            digest.update(chunk)
    return digest.hexdigest()


def normalise_sha256(value: str | None) -> str | None:
    """Lower-case a 64-character hex SHA-256; None stays None; anything else raises ValueError."""
    if value is None:
        return None
    text = str(value).strip().lower()
    if len(text) != 64 or any(c not in "0123456789abcdef" for c in text):
        raise ValueError(f"expected a 64-character hexadecimal SHA-256, got {value!r}")
    return text


def hash_status(actual: str, expected: str | None) -> str:
    """'match', 'mismatch', or 'unchecked' when no expected hash was given."""
    if expected is None:
        return "unchecked"
    return "match" if normalise_sha256(actual) == normalise_sha256(expected) else "mismatch"


def version_matches(actual: str, required: str) -> bool:
    """Prefix match on version components: '4.6' matches '4.6', '4.6.1' and '4.6-2026-03-31-x', not '4.60'."""
    have = _VERSION_SPLIT.split(str(actual).strip())
    need = _VERSION_SPLIT.split(str(required).strip())
    return have[: len(need)] == need


def is_zero_inertia(values: Iterable[float], tol: float = 0.0) -> bool:
    """True if all six inertia components (Ixx Iyy Izz Ixy Ixz Iyz) are within tol of zero."""
    vals = list(values)
    if len(vals) != 6:
        raise ValueError("inertia needs 6 components (Ixx Iyy Izz Ixy Ixz Iyz)")
    return all(abs(v) <= tol for v in vals)


def _opensim_version() -> str | None:
    try:
        import opensim

        return str(opensim.GetVersion())
    except Exception:
        return None


def _module_version(name: str) -> str | None:
    try:
        module = __import__(name)
        return str(module.__version__)
    except Exception:
        return None


def _git(*args: str) -> str | None:
    """Stdout of `git <args>` run in the repo root, or None if git is missing or the call fails."""
    from griplab import REPO_ROOT

    try:
        done = subprocess.run(
            ["git", *args], cwd=REPO_ROOT, capture_output=True, text=True, timeout=10, check=False
        )
    except Exception:
        return None
    if done.returncode != 0:
        return None
    return done.stdout


def environment_identity() -> dict:
    """Versions and git state of this run. A value is None when unavailable; never raises."""
    try:
        from griplab import __version__ as griplab_version
    except Exception:
        griplab_version = None
    try:
        plat = platform.platform()
    except Exception:
        plat = None
    commit = _git("rev-parse", "HEAD")
    status = _git("status", "--porcelain")
    commit = commit.strip() if commit and commit.strip() else None
    return {
        "python": sys.version.split()[0],
        "platform": plat,
        "opensim": _opensim_version(),
        "numpy": _module_version("numpy"),
        "scipy": _module_version("scipy"),
        "griplab": griplab_version,
        "git_commit": commit,
        "git_dirty": None if commit is None or status is None else bool(status.strip()),
    }
