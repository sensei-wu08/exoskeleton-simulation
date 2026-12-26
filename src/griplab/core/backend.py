"""The kinematics backend protocol shared by the analytic finger and the OpenSim layer."""

from __future__ import annotations

import difflib
from collections.abc import Iterable, Mapping, Sequence
from typing import Protocol, runtime_checkable

import numpy as np
import numpy.typing as npt

from griplab.core.case import Vec3
from griplab.core.states import GripLabError, Reason, Source

# Slack on range checks. The model stores limits rounded (PIP min is 2.6e-9 rad above
# radians(-5); deviation max is 2.4e-7 rad below 35 deg), so exactly -5 and 35 deg must pass.
RANGE_SLACK_RAD = 1e-6


def unknown_name_error(reason: Reason, kind: str, name: str, known: Iterable[str]) -> GripLabError:
    """Build the error for an unknown body/frame/coordinate name, with case-insensitive suggestions."""
    known = list(known)
    by_lower = {k.lower(): k for k in known}
    close = difflib.get_close_matches(name.lower(), list(by_lower), n=3, cutoff=0.6)
    msg = f"unknown {kind} {name!r}"
    if close:
        msg += "; did you mean " + ", ".join(repr(by_lower[c]) for c in close) + "?"
    else:
        msg += "; known: " + ", ".join(repr(k) for k in known)
    return GripLabError(reason, msg, field=name)


def vec3_arg(value: npt.ArrayLike, name: str) -> npt.NDArray[np.float64]:
    """Finite float64 array of shape (3,) else GripLabError naming `name`.

    Wrong shape or non-numeric input is INVALID_INPUT; a NaN/inf component is NON_FINITE.
    """
    try:
        arr = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError):
        raise GripLabError(Reason.INVALID_INPUT, f"{name} must be three numbers") from None
    if arr.shape != (3,):
        raise GripLabError(
            Reason.INVALID_INPUT, f"{name} must have exactly 3 components, got shape {arr.shape}"
        )
    if not np.all(np.isfinite(arr)):
        raise GripLabError(Reason.NON_FINITE, f"{name} must be finite, got {arr.tolist()}")
    return arr


@runtime_checkable
class KinematicsBackend(Protocol):
    """What the pipeline needs from a kinematic model. Implemented by `PlanarFinger`
    (analytic) and the OpenSim backend.

    Units: radians and metres. Any method taking a body or frame name raises
    GripLabError(BODY_NOT_FOUND) for an unknown name, with close matches (case-insensitive)
    in the message; a raw backend exception must never escape. The frame/body name
    "ground" is accepted by point_in_ground and vector_to_ground (identity transform);
    it is not listed by body_names() and has_body("ground") is False.

    set_pose contract (all backends):
      - every independent coordinate must be given, else MISSING_FIELD (field=<name>);
      - an unknown name -> COORDINATE_NOT_FOUND;
      - a dependent (constrained) coordinate name -> DEPENDENT_COORDINATE;
      - a value outside the range -> INVALID_INPUT, message "<name>=<deg>° outside [<lo>°, <hi>°]",
        compared with 1e-6 rad slack (RANGE_SLACK_RAD);
      - a locked coordinate whose requested value differs from its locked value by more than
        1e-6 rad -> UNSUPPORTED_SCOPE (G2.5);
      - non-finite values -> NON_FINITE;
      - check_range=False skips only the range check, and is for finite-difference
        perturbations (e.g. +/-1e-5 rad at PIP 90 deg). Every other check still runs. The OpenSim
        backend also runs the readback verification (kinematics.verify_readback); PlanarFinger
        does not;
      - returns the read-back actual values (rad). A rejected pose leaves the previous pose.

    The DEPENDENT_COORDINATE and locked-coordinate rules do not apply to PlanarFinger (it has
    neither); the OpenSim backend exercises them.
    """

    source: Source

    def independent_coordinates(self) -> tuple[str, ...]: ...

    def coordinate_range(self, name: str) -> tuple[float, float]: ...

    def has_body(self, name: str) -> bool: ...

    def body_names(self) -> tuple[str, ...]: ...

    def set_pose(
        self, values_rad: Mapping[str, float], *, check_range: bool = True
    ) -> dict[str, float]: ...

    def current_pose(self) -> dict[str, float]: ...

    def save_state(self) -> object:
        """An opaque, exact copy of the whole current configuration, including dependent
        coordinates. Only `restore_state` on the same backend may use it."""
        ...

    def restore_state(self, state: object) -> None:
        """Put back a `save_state` copy exactly: no re-assembly, so every bit is as saved.

        `set_pose` cannot do this: it re-assembles, and on OpenSim the dependent coordinates
        then differ by about 1e-16 depending on the previous state. The pipeline restores a
        saved state before each candidate, which makes endpoint positions, length and direction
        bit-identical in any candidate order. A transmission computed from finite differences is
        equal across orders only to about 1e-8 on OpenSim, because the assembler keeps internal
        state that a restored Q does not reset."""
        ...

    def point_in_ground(self, body: str, local: Vec3) -> npt.NDArray[np.float64]: ...

    def vector_to_ground(self, frame: str, vec: Vec3) -> npt.NDArray[np.float64]: ...

    def point_jacobian(
        self, body: str, local: Vec3, coordinates: Sequence[str], step: float
    ) -> npt.NDArray[np.float64]:
        """Shape (len(coordinates), 3): d(point in ground)/d(coordinate), central differences.
        Restores the pose before returning (also on error)."""
        ...
