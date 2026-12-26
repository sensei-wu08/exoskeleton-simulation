"""Shared field parsers for the case file and its pose range. Pure Python; no opensim.

``case.py`` (the case file) and ``sweep.py`` (``pose_range``) parse with the same helpers, so a
bad value gets one strictness and one error style: a ``GripLabError`` whose ``.field`` is the
dotted path of the offending value (``name[i]`` for list indices).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any, cast

from griplab.core.states import GripLabError, Reason


def join(parent: str, key: str) -> str:
    return f"{parent}.{key}" if parent else key


def fail(reason: Reason, message: str, field_path: str | None) -> GripLabError:
    text = f"{field_path}: {message}" if field_path else message
    return GripLabError(reason, text, field_path)


def obj(value: Any, path: str, required: tuple[str, ...], optional: tuple[str, ...] = ()) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise fail(Reason.INVALID_INPUT, "expected an object", path or None)
    items = cast("dict[object, object]", value)  # keys are not known to be str yet
    allowed: set[object] = {*required, *optional}
    for key in items:
        if key not in allowed:
            raise fail(Reason.INVALID_INPUT, f"unknown key {key!r}", join(path, str(key)))
    for key in required:
        if key not in items:
            raise fail(Reason.MISSING_FIELD, f"missing required key {key!r}", join(path, key))
    return cast("dict[str, Any]", items)  # every key is one of the allowed strings


def num(
    value: Any,
    path: str,
    *,
    allow_null: bool = False,
    nonfinite: Reason = Reason.NON_FINITE,
) -> float | None:
    if value is None:
        if allow_null:
            return None
        raise fail(Reason.NON_FINITE, "null is not a number", path)
    if isinstance(value, bool):
        raise fail(Reason.NON_FINITE, "boolean is not a number", path)
    if not isinstance(value, (int, float)):
        raise fail(Reason.INVALID_INPUT, f"expected a number, got {type(value).__name__}", path)
    try:
        number = float(value)
    except OverflowError:
        raise fail(nonfinite, "number out of range", path) from None
    if not math.isfinite(number):
        raise fail(nonfinite, f"value {number!r} is not finite", path)
    return number


def convert(fn: Callable[[float, Any], float], value: float, unit: Any, path: str) -> float:
    try:
        return fn(value, unit)
    except GripLabError as exc:
        raise fail(exc.reason, exc.message, path) from None


def check_unit(fn: Callable[[float, Any], float], unit: Any, path: str) -> None:
    convert(fn, 0.0, unit, path)


def as_float(x: Any) -> float:
    """Plain float; adding 0.0 turns -0.0 into 0.0 so exact zeros print and compare as 0.0.

    No finiteness or type check: callers that must reject NaN, inf or non-numbers do so first.
    """
    return float(x) + 0.0


def as_vec3(v: Any) -> tuple[float, float, float]:
    """The first three components of `v` as plain floats with -0.0 turned into 0.0."""
    return (as_float(v[0]), as_float(v[1]), as_float(v[2]))
