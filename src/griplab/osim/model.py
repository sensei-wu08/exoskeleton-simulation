"""Classified model loading. opensim is imported lazily, inside load_model."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from griplab.core.states import GripLabError, Reason
from griplab.osim.environment import (
    EXPECTED_OPENSIM_VERSION,
    hash_status,
    normalise_sha256,
    sha256_of_file,
    version_matches,
)


@dataclass
class LoadedModel:
    model: Any
    state: Any  # the state returned by initSystem()
    path: Path
    sha256: str
    expected_sha256: str | None
    hash_status: str  # "match" | "mismatch" | "unchecked"
    opensim_version: str
    warnings: tuple[str, ...]


def missing_geometry(osim_path: Path, geometry_dirs: Sequence[Path]) -> list[str]:
    """`<mesh_file>` names not found in <model dir>, <model dir>/Geometry or geometry_dirs.

    Unique names, in file order. Needs no OpenSim; raises ET.ParseError if the file is not XML.
    """
    osim_path = Path(osim_path)
    base = osim_path.parent
    search = [base, base / "Geometry", *(Path(d) for d in geometry_dirs)]
    missing: list[str] = []
    for el in ET.parse(osim_path).getroot().iter("mesh_file"):
        name = (el.text or "").strip()
        if name and name not in missing and not any((d / name).is_file() for d in search):
            missing.append(name)
    return missing


def load_model(
    path: Path,
    expected_sha256: str | None,
    allow_hash_mismatch: bool = False,
    geometry_dirs: Sequence[Path] = (),
) -> LoadedModel:
    """Hash-check, version-check and load a model, turning every failure into a GripLabError."""
    path = Path(path)
    # Input validation first: a malformed expected hash is reported even if the file is also missing.
    try:
        expected = normalise_sha256(expected_sha256)
    except ValueError as exc:
        raise GripLabError(Reason.INVALID_INPUT, str(exc), field="model.sha256") from exc

    if not path.is_file():
        raise GripLabError(Reason.MODEL_NOT_FOUND, f"model file not found: {path}")

    warnings: list[str] = []
    try:
        actual = sha256_of_file(path)
    except OSError as exc:
        raise GripLabError(Reason.MODEL_NOT_FOUND, f"cannot read model file {path}: {exc}") from exc
    status = hash_status(actual, expected)
    if status == "mismatch":
        if not allow_hash_mismatch:
            raise GripLabError(
                Reason.MODEL_HASH_MISMATCH,
                f"model sha256 {actual} does not match expected {expected}",
                field="model.sha256",
            )
        warnings.append(f"model_hash_mismatch:{actual}")

    try:
        import opensim as osim
    except Exception as exc:
        raise GripLabError(
            Reason.OPENSIM_VERSION_MISMATCH,
            f"opensim is not importable, so version {EXPECTED_OPENSIM_VERSION} cannot be confirmed: "
            f"{type(exc).__name__}: {exc}",
        ) from exc
    try:
        version = str(osim.GetVersion())
    except Exception as exc:
        raise GripLabError(
            Reason.OPENSIM_VERSION_MISMATCH,
            f"cannot read the OpenSim version: {type(exc).__name__}: {exc}",
        ) from exc
    if not version_matches(version, EXPECTED_OPENSIM_VERSION):
        raise GripLabError(
            Reason.OPENSIM_VERSION_MISMATCH,
            f"OpenSim {version} found, {EXPECTED_OPENSIM_VERSION} required",
        )

    try:
        # OpenSim opens opensim.log in the cwd on first use; drop that sink so nothing is written there.
        osim.Logger.removeFileSink()
    except Exception:
        pass  # older/other builds without the API: loading still works

    try:
        for d in geometry_dirs:
            osim.ModelVisualizer.addDirToGeometrySearchPaths(str(Path(d).resolve()))
        model = osim.Model(str(path.resolve()))
        state = model.initSystem()
    except Exception as exc:
        raise GripLabError(
            Reason.MODEL_PARSE_ERROR, f"{type(exc).__name__}: {exc}"
        ) from exc

    try:
        warnings.extend(f"missing_geometry:{n}" for n in missing_geometry(path, geometry_dirs))
    except (ET.ParseError, OSError) as exc:
        warnings.append(f"geometry_unchecked:{type(exc).__name__}")

    return LoadedModel(
        model=model,
        state=state,
        path=path,
        sha256=actual,
        expected_sha256=expected,
        hash_status=status,
        opensim_version=version,
        warnings=tuple(warnings),
    )
