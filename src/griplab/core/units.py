"""Unit conversion to internal units (rad, m). Pure Python; no opensim."""

from __future__ import annotations

import math

from griplab.core.states import GripLabError, Reason


def _require_finite(value: float, kind: str) -> None:
    if not math.isfinite(value):
        raise GripLabError(Reason.NON_FINITE, f"{kind} value {value!r} is not finite")


def to_rad(value: float, unit: str) -> float:
    _require_finite(value, "angle")
    if unit == "rad":
        return value
    if unit == "deg":
        return math.radians(value)
    raise GripLabError(Reason.UNIT_UNKNOWN, f"unknown angle unit {unit!r}; expected 'deg' or 'rad'")


def to_m(value: float, unit: str) -> float:
    _require_finite(value, "length")
    if unit == "m":
        return value
    if unit == "mm":
        return value / 1000.0
    raise GripLabError(Reason.UNIT_UNKNOWN, f"unknown length unit {unit!r}; expected 'mm' or 'm'")


def to_m_per_s(value: float, unit: str) -> float:
    _require_finite(value, "speed")
    if unit == "m/s":
        return value
    if unit == "mm/s":
        return value / 1000.0
    raise GripLabError(Reason.UNIT_UNKNOWN, f"unknown speed unit {unit!r}; expected 'mm/s' or 'm/s'")
