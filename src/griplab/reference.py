"""The preserved first-case reference record and the check against it (G3.3, G11.3).

Pure Python; no opensim. The reference file is read-only evidence: it is loaded and hashed,
never written, and its values are never relabelled (source is always REFERENCE).
"""

from __future__ import annotations

import hashlib
import math
import os
from dataclasses import dataclass
from pathlib import Path

from griplab import REPO_ROOT
from griplab.core.case import Case, NamedPose, Vec3, strict_json_loads
from griplab.core.demand import Demand
from griplab.core.hashing import normalise_sha256
from griplab.core.states import Check, GripLabError, Outcome, Reason, Source

CASE_ID = "wrist-pip-static-001"
REFERENCE_CHECK_NAME = "reference_regression"
DEFAULT_REFERENCE_PATH = REPO_ROOT / "reference" / "first-case" / "first_case_results.json"


@dataclass(frozen=True)
class ReferenceRecord:
    case_id: str
    source: Source
    coordinate_order: tuple[str, ...]
    holding_Nm: tuple[float, ...]
    contact_point_ground_m: Vec3
    pose_deg: dict[str, float]
    load_body: str
    load_point_local_m: Vec3
    force_ground_N: Vec3
    file_sha256: str
    status: str


# ------------------------------------------------------------------ loading


def _bad(message: str, field: str) -> GripLabError:
    return GripLabError(Reason.INVALID_INPUT, f"{field}: {message}", field)


def _number(value, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise _bad(f"expected a finite number, got {value!r}", field)
    return float(value)


def _numbers(value, field: str, n: int | None = None) -> tuple[float, ...]:
    if not isinstance(value, list) or (n is not None and len(value) != n):
        want = "a list" if n is None else f"a list of exactly {n} numbers"
        raise _bad(f"expected {want}", field)
    return tuple(_number(v, f"{field}[{i}]") for i, v in enumerate(value))


def _text(value, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise _bad("expected a non-empty string", field)
    return value


def _require(data: dict, key: str):
    if key not in data:
        raise GripLabError(Reason.MISSING_FIELD, f"{key}: missing required key", key)
    return data[key]


def load_reference(path: Path = DEFAULT_REFERENCE_PATH) -> ReferenceRecord:
    """Load the preserved reference file as a ReferenceRecord.

    Field mapping (file key -> record field): coordinate_order, holding_torques_Nm ->
    holding_Nm, contact_point_ground_m, pose_degrees -> pose_deg, contact_body -> load_body,
    contact_point_local_m -> load_point_local_m, force_ground_N, status. ``case_id`` is the
    constant "wrist-pip-static-001" (the file has none), ``source`` is always REFERENCE and
    ``file_sha256`` is the SHA-256 of the file's bytes.
    """
    path = Path(path)
    try:
        raw = path.read_bytes()
    except OSError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"cannot read reference file {path}: {exc}") from None
    try:
        text = raw.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"reference file {path} is not valid UTF-8: {exc}") from None
    data = strict_json_loads(text)
    if not isinstance(data, dict):
        raise _bad("expected a JSON object", "<root>")

    order_raw = _require(data, "coordinate_order")
    if not isinstance(order_raw, list) or not order_raw:
        raise _bad("expected a non-empty list of strings", "coordinate_order")
    order = tuple(_text(c, f"coordinate_order[{i}]") for i, c in enumerate(order_raw))
    holding = _numbers(_require(data, "holding_torques_Nm"), "holding_torques_Nm")
    if len(holding) != len(order):
        raise _bad(f"expected {len(order)} values, got {len(holding)}", "holding_torques_Nm")
    pose_raw = _require(data, "pose_degrees")
    if not isinstance(pose_raw, dict) or not pose_raw:
        raise _bad("expected a non-empty object", "pose_degrees")
    pose = {str(k): _number(v, f"pose_degrees.{k}") for k, v in pose_raw.items()}

    return ReferenceRecord(
        case_id=CASE_ID,
        source=Source.REFERENCE,
        coordinate_order=order,
        holding_Nm=holding,
        contact_point_ground_m=_numbers(_require(data, "contact_point_ground_m"), "contact_point_ground_m", 3),
        pose_deg=pose,
        load_body=_text(_require(data, "contact_body"), "contact_body"),
        load_point_local_m=_numbers(_require(data, "contact_point_local_m"), "contact_point_local_m", 3),
        force_ground_N=_numbers(_require(data, "force_ground_N"), "force_ground_N", 3),
        file_sha256=hashlib.sha256(raw).hexdigest(),
        status=_text(_require(data, "status"), "status"),
    )


# ------------------------------------------------------------------ applicability and comparison


def reference_applies(case: Case, pose: NamedPose, ref: ReferenceRecord, backend_source: Source) -> bool:
    """True only when `case` at `pose` is exactly the reference case on a computed backend.

    Equality is exact on purpose: the reference holds only for these literal inputs. A pose
    given in a unit other than "deg" is not converted; it counts as not matching.
    """
    if backend_source is not Source.COMPUTED:
        return False
    if pose.source_unit != "deg" or dict(pose.source_values) != ref.pose_deg:
        return False
    load = case.load
    if load is None:
        return False
    return (
        load.body == ref.load_body
        and tuple(load.point_local_m) == tuple(ref.load_point_local_m)
        and tuple(load.force_N) == tuple(ref.force_ground_N)
        and load.force_frame == "ground"
        and tuple(case.scope.demand_coordinates) == ref.coordinate_order
    )


def compare_to_reference(demand: Demand, ref: ReferenceRecord, abs_tol: float = 1e-9) -> Check:
    """Compare holding torques to the reference: value is the max abs difference (N·m).
    Only the holding torques are compared; the reference contact point is not.

    PASS when value <= abs_tol, else FAIL with REFERENCE_MISMATCH. NOT_APPLICABLE (never
    raises) when the demand has no holding torques (LOAD_UNKNOWN) or a different coordinate
    order or length (UNSUPPORTED_SCOPE). Non-finite holding torques are a FAIL with reason
    NON_FINITE and no value (never NaN in the output). `abs_tol` must be a finite number >= 0
    (not a bool), else ValueError.
    """
    if (
        isinstance(abs_tol, bool)
        or not isinstance(abs_tol, (int, float))
        or not math.isfinite(abs_tol)
        or abs_tol < 0
    ):
        raise ValueError(f"abs_tol must be a finite number >= 0, got {abs_tol!r}")

    def na(reason: Reason, message: str) -> Check:
        return Check(REFERENCE_CHECK_NAME, Outcome.NOT_APPLICABLE, reason=reason, message=message)

    if demand.holding_Nm is None:
        return na(Reason.LOAD_UNKNOWN, "no holding torques to compare")
    if tuple(demand.coordinate_order) != ref.coordinate_order or len(demand.holding_Nm) != len(ref.holding_Nm):
        return na(
            Reason.UNSUPPORTED_SCOPE,
            f"coordinate order {list(demand.coordinate_order)!r} differs from the reference "
            f"{list(ref.coordinate_order)!r}",
        )
    if not all(isinstance(t, (int, float)) and math.isfinite(t) for t in demand.holding_Nm):
        return Check(
            REFERENCE_CHECK_NAME,
            Outcome.FAIL,
            reason=Reason.NON_FINITE,
            message="holding torques are not finite, so they cannot match the reference",
        )
    value = max(abs(a - b) for a, b in zip(demand.holding_Nm, ref.holding_Nm))
    if value <= abs_tol:
        return Check(
            REFERENCE_CHECK_NAME, Outcome.PASS, value, abs_tol, "N·m",
            message="holding torques match the reference; the contact point is not compared",
        )
    return Check(
        REFERENCE_CHECK_NAME,
        Outcome.FAIL,
        value,
        abs_tol,
        "N·m",
        Reason.REFERENCE_MISMATCH,
        f"holding torques differ from the reference by {value!r} N·m (tolerance {abs_tol!r}); "
        "only the holding torques are compared, not the contact point",
    )


# ------------------------------------------------------------------ original model identity

MODEL_MANIFEST_NAME = "wrist-model-manifest.json"
ORIGINAL_MODEL_FILENAME = "wrist.osim"


def original_model_sha256(reference_path: Path = DEFAULT_REFERENCE_PATH) -> str:
    """SHA-256 of the lead's original ``wrist.osim``, from the manifest beside the reference file.

    Read-only. Raises GripLabError (INVALID_INPUT) when the manifest is missing, unreadable or has
    no valid ``wrist.osim`` entry.
    """
    manifest = Path(reference_path).parent / MODEL_MANIFEST_NAME
    try:
        data = strict_json_loads(manifest.read_bytes().decode("utf-8-sig"))
    except (OSError, UnicodeDecodeError) as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"cannot read model manifest {manifest}: {exc}") from None
    artifacts = data.get("artifacts") if isinstance(data, dict) else None
    for item in artifacts if isinstance(artifacts, list) else ():
        if isinstance(item, dict) and item.get("filename") == ORIGINAL_MODEL_FILENAME:
            try:
                digest = normalise_sha256(item.get("sha256"))
            except ValueError:
                digest = None
            if digest is None:
                break
            return digest
    raise GripLabError(
        Reason.INVALID_INPUT,
        f"{manifest} has no valid {ORIGINAL_MODEL_FILENAME} sha256 entry",
    )


def refuse_protected_output(path: Path, model_file: Path | None, field: str) -> None:
    """Never write over the model file or into the repo's ``reference/`` directory (hard rule 6).

    One guard for ``run``, ``smoke``, ``audit`` and the sensitivity report (it lives here, below both
    ``cli`` and ``sensitivity``, because it needs the reference directory). ``model_file`` is None
    when no model is involved. ``field`` names the offending option in the error.

    Two comparisons, so another spelling of the same place cannot slip past (on Windows an
    extended-length ``\\\\?\\`` path or a ``\\\\localhost\\C$`` share path names the same folder):
    the resolved path strings, which also cover a path with no existing part; and the file
    system's own identity (``os.path.samefile``) of the target's nearest existing ancestor and
    each ancestor above it against the reference directory, and of an existing target against
    the model file.
    """
    try:
        target = Path(path).resolve()
    except ValueError as exc:  # a path the OS cannot name, such as one with an embedded NUL
        raise GripLabError(Reason.INVALID_INPUT, f"not a usable path: {exc}", field) from None
    reference_dir = Path(DEFAULT_REFERENCE_PATH).parent.parent.resolve()
    inside_reference = target == reference_dir or reference_dir in target.parents
    if not inside_reference:
        existing = _nearest_existing(target)
        if existing is not None:
            inside_reference = any(
                _same_file(p, reference_dir) for p in (existing, *existing.parents)
            )
    if inside_reference:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"refusing to write inside the preserved reference directory: {target}",
            field,
        )
    if model_file is not None:
        model = Path(model_file).resolve()
        if target == model or (os.path.lexists(target) and _same_file(target, model)):
            raise GripLabError(
                Reason.INVALID_INPUT, f"refusing to overwrite the model file: {target}", field
            )


def _nearest_existing(path: Path) -> Path | None:
    """``path`` itself or its closest ancestor that exists; None when no part of it exists."""
    for p in (path, *path.parents):
        if os.path.exists(p):
            return p
    return None


def _same_file(a: Path, b: Path) -> bool:
    """True when both name the same file or folder; False when either cannot be read."""
    try:
        return os.path.samefile(a, b)
    except OSError:
        return False
