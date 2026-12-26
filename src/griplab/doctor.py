"""Environment and model pre-flight checks behind ``griplab doctor``. Reads only; writes nothing.

``opensim`` is imported lazily, so everything here also runs where it is not installed.
"""

from __future__ import annotations

import contextlib
import hashlib
import importlib
import io
import sys
from dataclasses import dataclass
from pathlib import Path

import griplab
from griplab.core.hashing import normalise_sha256

WRIST_MODEL_SHA256 = "b3d339730522d363d0d13272b7a134b37a987e8a5c5c1073bd03a82d1447f6aa"
LOCKFILE = "env/griplab-win-64.lock.txt"
SCOPE_NOTE = "environment and model-hash readiness only; this is not a physical validation"

_PINNED = ("python", "numpy", "scipy", "opensim")  # compared with the lockfile
_REQUIRED = ("numpy", "scipy")  # griplab cannot run without them


@dataclass(frozen=True)
class Check:
    name: str
    status: str  # pass | warn | fail | unassessed
    detail: str


@dataclass(frozen=True)
class Report:
    checks: tuple[Check, ...]
    invalid_input: bool = False
    hash_mismatch: bool = False

    @property
    def ok(self) -> bool:
        return all(check.status != "fail" for check in self.checks)


def _locked_versions(path: Path) -> dict[str, str]:
    """``{package: version}`` from a conda explicit lockfile (``.../<name>-<version>-<build>.conda``)."""
    versions: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.rsplit("/", 1)[-1].removesuffix(".conda").removesuffix(".tar.bz2").rsplit("-", 2)
        match parts:
            case [name, version, _] if "://" in line:
                versions[name] = version
            case _:
                pass  # not a package line
    return versions


def _installed_version(name: str) -> tuple[str | None, str | None]:
    """``(version, init_error)``: missing returns ``(None, None)``; init crashes return an error."""
    try:
        with contextlib.redirect_stdout(io.StringIO()):  # opensim prints a banner, which would break --json
            module = importlib.import_module(name)
    except ImportError:
        return None, None
    except Exception as exc:  # noqa: BLE001 -- third-party import probe must report any init crash as a check failure
        return None, f"failed to initialize ({type(exc).__name__}: {exc})"
    return str(getattr(module, "__version__", "unknown")), None


def _version_check(
    name: str, installed: str | None, init_error: str | None, locked: dict[str, str] | None
) -> Check:
    if init_error is not None:
        return Check(name, "fail", init_error)
    shown = "missing" if installed is None else installed
    if name not in _PINNED:
        return Check(name, "warn" if installed is None else "pass", shown)
    if installed is None and name in _REQUIRED:
        return Check(name, "fail", shown)
    if locked is None or name not in locked:
        return Check(name, "unassessed", f"{shown}; no pinned version in {LOCKFILE}")
    status = "pass" if installed == locked[name] else "warn"
    return Check(name, status, f"{shown}; lockfile pins {locked[name]}")


def _version_checks(root: Path, with_opensim: bool) -> list[Check]:
    try:
        locked = _locked_versions(root / LOCKFILE)
    except (OSError, UnicodeDecodeError):
        locked = None
    checks = [_version_check("python", ".".join(map(str, sys.version_info[:3])), None, locked)]
    for name in ("numpy", "scipy", "pytest", "hypothesis", "opensim"):
        if name == "opensim" and not with_opensim:
            checks.append(Check(name, "unassessed", "not checked (--no-opensim)"))
        else:
            installed, init_error = _installed_version(name)
            checks.append(_version_check(name, installed, init_error, locked))
    return checks


def _checkout_check(root: Path) -> Check:
    imported = Path(griplab.__file__).resolve()
    expected = root / "src" / "griplab"
    if imported.is_relative_to(expected):
        return Check("checkout", "pass", str(imported))
    return Check("checkout", "warn", f"griplab is imported from {imported}, not from {expected}")


def _model_check(model: str | None, expected: str) -> tuple[Check, bool, bool]:
    """``(check, hash_mismatch, invalid_input)``."""
    if model is None:
        return Check("model", "unassessed", "no model: use --model or set GRIPLAB_MODEL"), False, False
    if not model.strip():
        return Check("model", "fail", "model path must not be empty"), False, True
    try:
        with Path(model).open("rb") as stream:
            actual = hashlib.file_digest(stream, "sha256").hexdigest()
    except OSError as exc:
        return Check("model", "fail", f"cannot read {model}: {exc.strerror}"), False, False
    if actual != expected:
        return Check("model", "fail", f"SHA-256 of {model} is {actual}, expected {expected}"), True, False
    return Check("model", "pass", f"{model} matches SHA-256 {expected}"), False, False


def diagnose(model: str | None, expected_sha256: str | None, *, with_opensim: bool = True) -> Report:
    """Run every check against the checkout in the current directory."""
    root = Path.cwd().resolve()
    checks = [*_version_checks(root, with_opensim), _checkout_check(root)]
    try:
        expected = normalise_sha256(expected_sha256) or WRIST_MODEL_SHA256
    except ValueError as exc:
        return Report((*checks, Check("expected_sha256", "fail", str(exc))), invalid_input=True)
    model_check, mismatch, invalid = _model_check(model, expected)
    return Report((*checks, model_check), invalid_input=invalid, hash_mismatch=mismatch)
