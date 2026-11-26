"""Case model, strict JSON and input validation. Pure Python; no opensim.

Every value is converted to internal units (rad, m, N, N*m) here, once. The original
dict is kept unchanged in ``Case.raw`` and the as-written pose values in
``NamedPose.source_values``. Every failure is a ``GripLabError`` whose ``.field`` is the
dotted path of the offending value (``name[i]`` for list indices).
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

from griplab.core.hashing import normalise_sha256
from griplab.core.states import GripLabError, Reason, Source
from griplab.core.units import to_m, to_m_per_s, to_rad

Vec3 = tuple[float, float, float]

SCHEMA = "griplab-case/0.1"
_DIRECTIONS = ("push", "pull", "both")
_SOLVERS = ("single", "coupled")
_LENGTH_EPS = 1e-12


# ------------------------------------------------------------------ dataclasses


@dataclass(frozen=True)
class Tolerances:
    steps_rad: tuple[float, float] = (1e-5, 5e-6)
    step_abs_Nm: float = 1e-6
    step_rel: float = 1e-4
    residual_Nm: float = 1e-6
    min_separation_m: float = 1e-6
    near_zero_R_m_per_rad: float = 1e-6

    def __post_init__(self) -> None:
        # One rule for every construction path (code and case files): finite and > 0, and
        # the fine step strictly smaller than the coarse one.
        for f in fields(self):
            if f.name != "steps_rad":
                _check_positive_finite(getattr(self, f.name), f"tolerances.{f.name}")
        path = "tolerances.steps_rad"
        steps = self.steps_rad
        if not isinstance(steps, (list, tuple)) or len(steps) != 2:
            raise _fail(Reason.INVALID_INPUT, "expected a pair of 2 numbers", path)
        for s in steps:
            _check_positive_finite(s, path)
        if not steps[1] < steps[0]:
            raise _fail(
                Reason.INVALID_INPUT,
                "the fine step (second) must be smaller than the coarse step (first)",
                path,
            )
        object.__setattr__(self, "steps_rad", (steps[0], steps[1]))


def _check_positive_finite(value: Any, path: str) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise _fail(Reason.INVALID_INPUT, f"expected a number, got {type(value).__name__}", path)
    try:
        ok = math.isfinite(value) and value > 0
        shown = repr(value)
    except (OverflowError, ValueError):  # an int too large for a float, or too long to print
        ok, shown = False, "an integer too large for a float"
    if not ok:
        raise _fail(Reason.INVALID_INPUT, f"must be finite and greater than 0, got {shown}", path)


@dataclass(frozen=True)
class NamedPose:
    id: str
    values_rad: dict[str, float]
    source_values: dict[str, float]
    source_unit: str
    time_s: float | None


@dataclass(frozen=True)
class PointLoad:
    body: str
    point_local_m: Vec3
    force_N: Vec3
    force_frame: str
    source: str


@dataclass(frozen=True)
class Scope:
    demand_coordinates: tuple[str, ...]
    target_coordinates: tuple[str, ...]
    human_contribution_Nm: dict[str, float | None]
    assist_fraction: float
    supports: str
    exclusions: tuple[str, ...] = ()
    solver: str = "single"


@dataclass(frozen=True)
class Attachment:
    body: str
    point_local_m: Vec3


@dataclass(frozen=True)
class Candidate:
    id: str
    a: Attachment
    b: Attachment
    allowed_direction: str
    source: Source


@dataclass(frozen=True)
class Hardware:
    id: str
    max_push_N: float | None
    max_pull_N: float | None
    min_length_m: float | None
    max_length_m: float | None
    stroke_m: float | None
    speed_m_per_s: float | None
    source: str


@dataclass(frozen=True)
class ModelRef:
    path: str | None
    sha256: str | None
    allow_hash_mismatch: bool
    reference_sha256: str | None


@dataclass(frozen=True)
class Case:
    schema: str
    case_id: str
    model: ModelRef
    poses: tuple[NamedPose, ...]
    pose_range: dict | None
    load: PointLoad | None
    scope: Scope
    candidates: tuple[Candidate, ...]
    hardware: Hardware | None
    tolerances: Tolerances
    raw: dict = field(repr=False)


# ------------------------------------------------------------------ strict JSON


def _reject_constant(name: str):
    raise GripLabError(Reason.INVALID_INPUT, f"JSON constant {name} is not allowed")


def _reject_non_finite_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise GripLabError(Reason.INVALID_INPUT, f"JSON number {text} is out of range")
    return value


def _no_duplicates(pairs):
    out: dict[str, Any] = {}
    for key, value in pairs:
        if key in out:
            raise GripLabError(Reason.INVALID_INPUT, f"duplicate JSON key {key!r}")
        out[key] = value
    return out


def strict_json_loads(text: str) -> Any:
    """json.loads that rejects NaN/Infinity/-Infinity, out-of-range numbers and duplicate keys."""
    try:
        return json.loads(
            text,
            parse_constant=_reject_constant,
            parse_float=_reject_non_finite_float,
            object_pairs_hook=_no_duplicates,
        )
    except (ValueError, RecursionError) as exc:
        # JSONDecodeError is a ValueError; a >4300-digit integer raises a bare ValueError and
        # deep nesting a RecursionError. GripLabError is not a ValueError, so our own hook
        # errors pass through untouched.
        raise GripLabError(Reason.INVALID_INPUT, f"invalid JSON: {exc}") from exc


# ------------------------------------------------------------------ field helpers


def _join(parent: str, key: str) -> str:
    return f"{parent}.{key}" if parent else key


def _fail(reason: Reason, message: str, field_path: str | None) -> GripLabError:
    text = f"{field_path}: {message}" if field_path else message
    return GripLabError(reason, text, field_path)


def _obj(value: Any, path: str, required: tuple[str, ...], optional: tuple[str, ...] = ()) -> dict:
    if not isinstance(value, dict):
        raise _fail(Reason.INVALID_INPUT, "expected an object", path or None)
    allowed = set(required) | set(optional)
    for key in value:
        if key not in allowed:
            raise _fail(Reason.INVALID_INPUT, f"unknown key {key!r}", _join(path, str(key)))
    for key in required:
        if key not in value:
            raise _fail(Reason.MISSING_FIELD, f"missing required key {key!r}", _join(path, key))
    return value


def _num(
    value: Any,
    path: str,
    *,
    allow_null: bool = False,
    nonfinite: Reason = Reason.NON_FINITE,
) -> float | None:
    if value is None:
        if allow_null:
            return None
        raise _fail(Reason.NON_FINITE, "null is not a number", path)
    if isinstance(value, bool):
        raise _fail(Reason.NON_FINITE, "boolean is not a number", path)
    if not isinstance(value, (int, float)):
        raise _fail(Reason.INVALID_INPUT, f"expected a number, got {type(value).__name__}", path)
    try:
        number = float(value)
    except OverflowError:
        raise _fail(nonfinite, "number out of range", path) from None
    if not math.isfinite(number):
        raise _fail(nonfinite, f"value {number!r} is not finite", path)
    return number


def _str(value: Any, path: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise _fail(Reason.INVALID_INPUT, "expected a non-empty string", path)
    return value


def _str_list(value: Any, path: str) -> tuple[str, ...]:
    if not isinstance(value, (list, tuple)):
        raise _fail(Reason.INVALID_INPUT, "expected a list of strings", path)
    return tuple(_str(v, f"{path}[{i}]") for i, v in enumerate(value))


def _vec3(value: Any, path: str) -> Vec3:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise _fail(Reason.INVALID_INPUT, "expected a list of exactly 3 numbers", path)
    x, y, z = (_num(v, f"{path}[{i}]") for i, v in enumerate(value))
    return (x, y, z)


def _convert(fn, value: float, unit: Any, path: str) -> float:
    try:
        return fn(value, unit)
    except GripLabError as exc:
        raise _fail(exc.reason, exc.message, path) from None


def _check_unit(fn, unit: Any, path: str) -> None:
    _convert(fn, 0.0, unit, path)


def _length_vec(value: Any, unit: Any, path: str) -> Vec3:
    vec = _vec3(value, path)
    x, y, z = (_convert(to_m, v, unit, path) for v in vec)
    return (x, y, z)


def _force_unit(value: Any, path: str) -> None:
    if value != "N":
        raise _fail(Reason.UNIT_UNKNOWN, f"unknown force unit {value!r}; expected 'N'", path)


# ------------------------------------------------------------------ sections


def _parse_model(raw: Any, base_dir: Path | None) -> ModelRef:
    m = _obj(raw, "model", ("path", "sha256", "allow_hash_mismatch", "reference_sha256"))
    path = m["path"]
    if path is not None:
        if not isinstance(path, str) or not path:
            raise _fail(Reason.INVALID_INPUT, "expected a non-empty string or null", "model.path")
        if base_dir is not None and not Path(path).is_absolute():
            path = str((Path(base_dir) / path).resolve())
    digests: dict[str, str | None] = {}
    for key in ("sha256", "reference_sha256"):
        v = m[key]
        if v is not None:
            if not isinstance(v, str):
                raise _fail(Reason.INVALID_INPUT, "expected a string or null", f"model.{key}")
            try:
                v = normalise_sha256(v)
            except ValueError:
                raise _fail(
                    Reason.INVALID_INPUT, "expected 64 hexadecimal characters or null", f"model.{key}"
                ) from None
        digests[key] = v
    if not isinstance(m["allow_hash_mismatch"], bool):
        raise _fail(Reason.INVALID_INPUT, "expected true or false", "model.allow_hash_mismatch")
    return ModelRef(path, digests["sha256"], m["allow_hash_mismatch"], digests["reference_sha256"])


def _parse_poses(raw: Any) -> tuple[NamedPose, ...]:
    if not isinstance(raw, list):
        raise _fail(Reason.INVALID_INPUT, "expected a list", "poses")
    if not raw:
        raise _fail(Reason.INVALID_INPUT, "at least one pose is required", "poses")
    poses: list[NamedPose] = []
    seen: set[str] = set()
    for i, item in enumerate(raw):
        p = f"poses[{i}]"
        o = _obj(item, p, ("id", "unit", "time_s", "values"))
        pid = _str(o["id"], f"{p}.id")
        if pid in seen:
            raise _fail(Reason.INVALID_INPUT, f"duplicate pose id {pid!r}", f"{p}.id")
        seen.add(pid)
        unit = o["unit"]
        _check_unit(to_rad, unit, f"{p}.unit")
        time_s = _num(o["time_s"], f"{p}.time_s", allow_null=True)
        if time_s is not None and time_s < 0:
            raise _fail(Reason.INVALID_INPUT, f"time must be >= 0, got {time_s!r}", f"{p}.time_s")
        values = o["values"]
        if not isinstance(values, dict):
            raise _fail(Reason.INVALID_INPUT, "expected an object", f"{p}.values")
        if not values:
            raise _fail(Reason.INVALID_INPUT, "a pose needs at least one coordinate value", f"{p}.values")
        rad: dict[str, float] = {}
        src: dict[str, float] = {}
        for name, v in values.items():
            vp = f"{p}.values.{name}"
            num = _num(v, vp)
            src[name] = num
            rad[name] = _convert(to_rad, num, unit, vp)
        poses.append(NamedPose(pid, rad, src, unit, time_s))
    return tuple(poses)


def _parse_load(raw: Any) -> PointLoad | None:
    if raw is None:
        return None
    o = _obj(
        raw,
        "load",
        ("body", "point_local", "point_unit", "force", "force_unit", "force_frame", "source"),
    )
    body = _str(o["body"], "load.body")
    frame = o["force_frame"]
    if not isinstance(frame, str) or not frame.strip():
        raise _fail(
            Reason.FRAME_UNSUPPORTED,
            "force_frame must be 'ground' or a non-empty body name",
            "load.force_frame",
        )
    _check_unit(to_m, o["point_unit"], "load.point_unit")
    _force_unit(o["force_unit"], "load.force_unit")
    point = _length_vec(o["point_local"], o["point_unit"], "load.point_local")
    force = _vec3(o["force"], "load.force")
    if not isinstance(o["source"], str):
        raise _fail(Reason.INVALID_INPUT, "expected a string", "load.source")
    return PointLoad(body, point, force, frame, o["source"])


def _parse_scope(raw: Any) -> Scope:
    o = _obj(
        raw,
        "scope",
        (
            "demand_coordinates",
            "target_coordinates",
            "human_contribution_Nm",
            "assist_fraction",
            "supports",
        ),
        ("solver", "exclusions"),
    )
    demand = _str_list(o["demand_coordinates"], "scope.demand_coordinates")
    target = _str_list(o["target_coordinates"], "scope.target_coordinates")
    for path, names in (("scope.demand_coordinates", demand), ("scope.target_coordinates", target)):
        if not names:
            raise _fail(Reason.INVALID_INPUT, "must not be empty", path)
        if len(set(names)) != len(names):
            dupes = sorted({n for n in names if names.count(n) > 1})
            raise _fail(Reason.INVALID_INPUT, f"duplicate coordinates {dupes}", path)
    missing = [c for c in target if c not in demand]
    if missing:
        raise _fail(
            Reason.INVALID_INPUT,
            f"target coordinates {missing} are not in demand_coordinates",
            "scope.target_coordinates",
        )
    hc_raw = o["human_contribution_Nm"]
    if not isinstance(hc_raw, dict):
        raise _fail(Reason.INVALID_INPUT, "expected an object", "scope.human_contribution_Nm")
    human: dict[str, float | None] = {}
    for name, v in hc_raw.items():
        hp = f"scope.human_contribution_Nm.{name}"
        if name not in target:
            raise _fail(Reason.INVALID_INPUT, f"{name!r} is not in target_coordinates", hp)
        human[name] = _num(v, hp, allow_null=True)
    assist = _num(o["assist_fraction"], "scope.assist_fraction")
    if not 0.0 <= assist <= 1.0:
        raise _fail(Reason.INVALID_INPUT, "assist_fraction must be within [0, 1]", "scope.assist_fraction")
    if not isinstance(o["supports"], str):
        raise _fail(Reason.INVALID_INPUT, "expected a string", "scope.supports")
    solver = o.get("solver", "single")
    if solver not in _SOLVERS:
        raise _fail(Reason.INVALID_INPUT, f"solver must be one of {_SOLVERS}", "scope.solver")
    exclusions = _str_list(o.get("exclusions", []), "scope.exclusions")
    return Scope(demand, target, human, assist, o["supports"], exclusions, solver)


def _parse_attachment(raw: Any, path: str) -> Attachment:
    o = _obj(raw, path, ("body", "point_local", "unit"))
    body = _str(o["body"], f"{path}.body")
    _check_unit(to_m, o["unit"], f"{path}.unit")
    return Attachment(body, _length_vec(o["point_local"], o["unit"], f"{path}.point_local"))


def _parse_candidates(raw: Any) -> tuple[Candidate, ...]:
    if not isinstance(raw, list):
        raise _fail(Reason.INVALID_INPUT, "expected a list", "candidates")
    out: list[Candidate] = []
    seen: set[str] = set()
    for i, item in enumerate(raw):
        p = f"candidates[{i}]"
        o = _obj(item, p, ("id", "a", "b", "allowed_direction", "source"))
        cid = _str(o["id"], f"{p}.id")
        if cid in seen:
            raise _fail(Reason.INVALID_INPUT, f"duplicate candidate id {cid!r}", f"{p}.id")
        seen.add(cid)
        a = _parse_attachment(o["a"], f"{p}.a")
        b = _parse_attachment(o["b"], f"{p}.b")
        if o["allowed_direction"] not in _DIRECTIONS:
            raise _fail(
                Reason.INVALID_INPUT,
                f"allowed_direction must be one of {_DIRECTIONS}",
                f"{p}.allowed_direction",
            )
        allowed_sources = [s.value for s in Source if s is not Source.REFERENCE]
        try:
            source = Source(o["source"])
        except ValueError:
            source = None
        if source is None or source is Source.REFERENCE:
            # An attachment input is never a reference result (hard rule 2).
            raise _fail(
                Reason.INVALID_INPUT, f"source must be one of {allowed_sources}", f"{p}.source"
            )
        out.append(Candidate(cid, a, b, o["allowed_direction"], source))
    return tuple(out)


def _parse_hardware(raw: Any) -> Hardware | None:
    if raw is None:
        return None
    o = _obj(
        raw,
        "hardware",
        (
            "id",
            "max_push",
            "max_pull",
            "force_unit",
            "min_length",
            "max_length",
            "stroke",
            "length_unit",
            "speed",
            "source",
        ),
        ("speed_unit",),
    )
    hid = _str(o["id"], "hardware.id")
    _force_unit(o["force_unit"], "hardware.force_unit")
    _check_unit(to_m, o["length_unit"], "hardware.length_unit")
    if not isinstance(o["source"], str):
        raise _fail(Reason.INVALID_INPUT, "expected a string", "hardware.source")

    def value(key: str) -> float | None:
        path = f"hardware.{key}"
        v = _num(o[key], path, allow_null=True, nonfinite=Reason.INVALID_INPUT)
        if v is not None and v < 0:
            raise _fail(Reason.INVALID_INPUT, f"{key} must not be negative", path)
        return v

    push, pull, speed = value("max_push"), value("max_pull"), value("speed")
    unit = o.get("speed_unit")
    if speed is not None and unit is None:
        raise _fail(
            Reason.MISSING_FIELD, "speed needs a speed_unit ('m/s' or 'mm/s')", "hardware.speed_unit"
        )
    if unit is not None:
        _check_unit(to_m_per_s, unit, "hardware.speed_unit")
    if speed is not None:
        speed = _convert(to_m_per_s, speed, unit, "hardware.speed")
    lengths = {}
    for key in ("min_length", "max_length", "stroke"):
        v = value(key)
        lengths[key] = None if v is None else _convert(to_m, v, o["length_unit"], f"hardware.{key}")
    lo, hi, stroke = lengths["min_length"], lengths["max_length"], lengths["stroke"]
    if lo is not None and hi is not None and lo > hi:
        raise _fail(Reason.INVALID_INPUT, "min_length exceeds max_length", "hardware.min_length")
    if lo is not None and hi is not None and stroke is not None and stroke > (hi - lo) + _LENGTH_EPS:
        raise _fail(Reason.INVALID_INPUT, "stroke exceeds max_length - min_length", "hardware.stroke")
    if hi is not None and stroke is not None and stroke > hi + _LENGTH_EPS:
        raise _fail(Reason.INVALID_INPUT, "stroke exceeds max_length", "hardware.stroke")
    return Hardware(hid, push, pull, lo, hi, stroke, speed, o["source"])


def _parse_tolerances(raw: Any) -> Tolerances:
    names = tuple(f.name for f in fields(Tolerances))
    o = _obj(raw, "tolerances", (), names)
    kw: dict[str, Any] = {}
    if "steps_rad" in o:
        steps = o["steps_rad"]
        if not isinstance(steps, (list, tuple)) or len(steps) != 2:
            raise _fail(Reason.INVALID_INPUT, "expected a list of 2 numbers", "tolerances.steps_rad")
        kw["steps_rad"] = tuple(_num(v, f"tolerances.steps_rad[{i}]") for i, v in enumerate(steps))
    for name in names:
        if name != "steps_rad" and name in o:
            kw[name] = _num(o[name], f"tolerances.{name}")
    # Tolerances validates the values itself (positive, finite, step ordering).
    return Tolerances(**kw)


def _expand_declared_range(poses: tuple[NamedPose, ...], pose_range: dict) -> tuple[NamedPose, ...]:
    """The poses ``pose_range`` expands to, to be appended after the explicit ones.

    The base is an explicit pose named by ``pose_range.base``, and an expanded id never equals
    an explicit one. The expansion itself (and its strict validation) lives in
    ``griplab.core.sweep``, imported here because that module imports this one.
    """
    from griplab.core.sweep import expand_pose_range

    # Unknown keys and missing fields are reported first, then the base is looked up.
    _obj(pose_range, "pose_range", ("base", "mode", "vary"), ("samples", "duration_s"))
    base_id = pose_range["base"]
    base = next((p for p in poses if p.id == base_id), None)
    if base is None:
        known = ", ".join(repr(p.id) for p in poses)
        raise _fail(
            Reason.INVALID_INPUT,
            f"base {base_id!r} is not an explicit pose id (known: {known})",
            "pose_range.base",
        )
    expanded = expand_pose_range(base, pose_range)
    taken = {p.id for p in poses}
    clash = sorted(p.id for p in expanded if p.id in taken)
    if clash:
        raise _fail(
            Reason.INVALID_INPUT,
            f"expanded pose id {clash[0]!r} collides with an explicit pose id",
            "pose_range",
        )
    return expanded


# ------------------------------------------------------------------ entry points


def parse_case(data: dict, base_dir: Path | None = None) -> Case:
    """Validate ``data`` and convert it to internal units. ``data`` is not modified."""
    o = _obj(
        data,
        "",
        ("schema", "case_id", "model", "poses", "load", "scope", "candidates", "hardware"),
        ("pose_range", "tolerances"),
    )
    if o["schema"] != SCHEMA:
        raise _fail(Reason.INVALID_INPUT, f"schema must be {SCHEMA!r}", "schema")
    case_id = _str(o["case_id"], "case_id")
    model = _parse_model(o["model"], base_dir)
    poses = _parse_poses(o["poses"])
    pose_range = o.get("pose_range")
    if pose_range is not None and not isinstance(pose_range, dict):
        raise _fail(Reason.INVALID_INPUT, "expected an object or null", "pose_range")
    if pose_range is not None:
        poses = poses + _expand_declared_range(poses, pose_range)
    load = _parse_load(o["load"])
    scope = _parse_scope(o["scope"])
    candidates = _parse_candidates(o["candidates"])
    hardware = _parse_hardware(o["hardware"])
    tolerances = _parse_tolerances(o.get("tolerances", {}))
    return Case(
        schema=SCHEMA,
        case_id=case_id,
        model=model,
        poses=poses,
        pose_range=copy.deepcopy(pose_range),
        load=load,
        scope=scope,
        candidates=candidates,
        hardware=hardware,
        tolerances=tolerances,
        raw=copy.deepcopy(data),
    )


def load_case(path: Path) -> Case:
    """Read a case file; a relative ``model.path`` resolves against the file's directory."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"cannot read case file {path}: {exc}") from None
    except UnicodeDecodeError as exc:
        raise GripLabError(Reason.INVALID_INPUT, f"case file {path} is not valid UTF-8: {exc}") from None
    return parse_case(strict_json_loads(text), base_dir=path.resolve().parent)
