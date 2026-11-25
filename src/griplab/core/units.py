"""Unit conversion to internal units (rad, m). Pure Python; no opensim."""

from __future__ import annotations

import math

from griplab.core.states import GripLabError, Reason


def to_rad(value: float, unit: str) -> float:
    if unit == "rad":
        return value
    if unit == "deg":
        return math.radians(value)
    raise GripLabError(Reason.UNIT_UNKNOWN, f"unknown angle unit {unit!r}; expected 'deg' or 'rad'")


def to_m(value: float, unit: str) -> float:
    if unit == "m":
        return value
    if unit == "mm":
        return value / 1000.0
    raise GripLabError(Reason.UNIT_UNKNOWN, f"unknown length unit {unit!r}; expected 'mm' or 'm'")
