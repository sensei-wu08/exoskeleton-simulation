"""Analytic planar three-link finger: a synthetic fixture backend (no opensim).

Bodies: metacarpal2 (fixed to ground at the origin), Iphalanx1..3. Body i's frame origin is
at its proximal joint, x along the link, rotation equal to the cumulative flexion angle
(positive counter-clockwise about +z). Joints sit at the distal ends of the previous links.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

import numpy as np

from griplab.core.backend import RANGE_SLACK_RAD, unknown_name_error
from griplab.core.case import Vec3
from griplab.core.kinematics import jacobian_columns, verify_readback
from griplab.core.states import GripLabError, Reason, Source

_COORDS = ("MCP2_flex", "PIP_flex", "DIP_flex")
_BODIES = ("metacarpal2", "Iphalanx1", "Iphalanx2", "Iphalanx3")
_RANGES_RAD = {
    "MCP2_flex": (math.radians(-10.0), math.radians(90.0)),
    "PIP_flex": (math.radians(-5.0), math.radians(90.0)),
    "DIP_flex": (math.radians(-5.0), math.radians(90.0)),
}
_EZ = np.array([0.0, 0.0, 1.0])


class PlanarFinger:
    source = Source.SYNTHETIC_FIXTURE

    def __init__(self, lengths_m: Sequence[float] = (0.045, 0.025, 0.020)):
        if len(lengths_m) != 3:
            raise GripLabError(Reason.INVALID_INPUT, "lengths_m needs three link lengths")
        self._lengths = tuple(float(x) for x in lengths_m)
        self._pose = {n: 0.0 for n in _COORDS}

    # -- structure ---------------------------------------------------------
    def independent_coordinates(self) -> tuple[str, ...]:
        return _COORDS

    def coordinate_range(self, name: str) -> tuple[float, float]:
        if name not in _RANGES_RAD:
            raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, _COORDS)
        return _RANGES_RAD[name]

    def has_body(self, name: str) -> bool:
        return name in _BODIES

    def body_names(self) -> tuple[str, ...]:
        return _BODIES

    # -- pose ----------------------------------------------------------------
    def set_pose(self, values_rad: Mapping[str, float], *, check_range: bool = True) -> dict[str, float]:
        for name in values_rad:
            if name not in _RANGES_RAD:
                raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, _COORDS)
        for name in _COORDS:
            if name not in values_rad:
                raise GripLabError(
                    Reason.MISSING_FIELD, f"pose is missing coordinate {name!r}", field=name
                )
        requested: dict[str, float] = {}
        for name in _COORDS:
            v = float(values_rad[name])
            if not math.isfinite(v):
                raise GripLabError(Reason.NON_FINITE, f"{name} is not finite", field=name)
            if check_range:
                lo, hi = _RANGES_RAD[name]
                if not (lo - RANGE_SLACK_RAD <= v <= hi + RANGE_SLACK_RAD):
                    raise GripLabError(
                        Reason.INVALID_INPUT,
                        f"{name}={math.degrees(v):g}° outside [{math.degrees(lo):g}°, {math.degrees(hi):g}°]",
                        field=name,
                    )
            requested[name] = v
        previous = self._pose
        self._pose = dict(requested)
        actual = self.current_pose()
        try:
            verify_readback(requested, actual)
        except GripLabError:
            self._pose = previous
            raise
        return actual

    def current_pose(self) -> dict[str, float]:
        return dict(self._pose)

    # -- geometry -------------------------------------------------------------
    def _body_index(self, name: str) -> int:
        """-1 for ground, 0 for metacarpal2, 1..3 for the phalanges."""
        if name == "ground":
            return -1
        if name not in _BODIES:
            raise unknown_name_error(Reason.BODY_NOT_FOUND, "body", name, _BODIES)
        return _BODIES.index(name)

    def _joint_positions(self) -> list[np.ndarray]:
        """Origins of Iphalanx1..3 (the MCP, PIP and DIP joints) in ground."""
        pos = [np.zeros(3)]
        angle = 0.0
        for k in range(2):
            angle += self._pose[_COORDS[k]]
            pos.append(pos[-1] + self._lengths[k] * np.array([math.cos(angle), math.sin(angle), 0.0]))
        return pos

    def _rotation_angle(self, idx: int) -> float:
        return sum(self._pose[_COORDS[k]] for k in range(idx))  # idx 0 (metacarpal) -> 0

    def _frame(self, idx: int) -> tuple[np.ndarray, np.ndarray]:
        if idx <= 0:
            return np.eye(3), np.zeros(3)
        a = self._rotation_angle(idx)
        c, s = math.cos(a), math.sin(a)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return R, self._joint_positions()[idx - 1]

    def point_in_ground(self, body: str, local: Vec3) -> np.ndarray:
        idx = self._body_index(body)
        if idx < 0:
            return np.asarray(local, dtype=np.float64)
        R, origin = self._frame(idx)
        return origin + R @ np.asarray(local, dtype=np.float64)

    def vector_to_ground(self, frame: str, vec: Vec3) -> np.ndarray:
        idx = self._body_index(frame)
        if idx < 0:
            return np.asarray(vec, dtype=np.float64)
        R, _ = self._frame(idx)
        return R @ np.asarray(vec, dtype=np.float64)

    # -- jacobians ---------------------------------------------------------------
    def _check_coordinates(self, coordinates: Sequence[str]) -> None:
        for c in coordinates:
            if c not in _RANGES_RAD:
                raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", c, _COORDS)

    def point_jacobian(
        self, body: str, local: Vec3, coordinates: Sequence[str], step: float
    ) -> np.ndarray:
        self._body_index(body)
        self._check_coordinates(coordinates)
        saved = self.current_pose()
        coordinates = list(coordinates)

        def point_fn(values: Sequence[float]) -> np.ndarray:
            self.set_pose({**saved, **dict(zip(coordinates, values))}, check_range=False)
            return self.point_in_ground(body, local)

        try:
            return jacobian_columns(point_fn, [saved[c] for c in coordinates], step)
        finally:
            self.set_pose(saved, check_range=False)

    def analytic_point_jacobian(
        self, body: str, local: Vec3, coordinates: Sequence[str]
    ) -> np.ndarray:
        """Exact: ez x (p - joint_k) for coordinates proximal to the body, 0 otherwise."""
        idx = self._body_index(body)
        self._check_coordinates(coordinates)
        p = self.point_in_ground(body, local)
        joints = self._joint_positions()
        J = np.zeros((len(coordinates), 3))
        for row, c in enumerate(coordinates):
            k = _COORDS.index(c)
            if k < idx:  # coordinate k rotates phalanx k+1 and everything distal
                J[row] = np.cross(_EZ, p - joints[k])
        return J
