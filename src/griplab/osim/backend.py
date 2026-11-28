"""The OpenSim implementation of the kinematics backend protocol (core/backend.py).

opensim is imported lazily, inside the constructor, so importing this module never needs it.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Mapping, Sequence

import numpy as np

from griplab.core.backend import RANGE_SLACK_RAD, unknown_name_error, vec3_arg
from griplab.core.case import Vec3
from griplab.core.kinematics import jacobian_columns, verify_readback
from griplab.core.states import GripLabError, Reason, Source
from griplab.osim.model import LoadedModel

# Tight assembly, so assembly-tolerance noise on the coupled wrist coordinates does not leak
# into the finite-difference Jacobians.
ASSEMBLY_ACCURACY = 1e-12
# How far a requested value may sit from a locked coordinate's held value (G2.5).
LOCKED_TOL_RAD = 1e-6


def _wrap_pose_error(exc: Exception, what: str = "pose could not be assembled") -> GripLabError:
    return GripLabError(Reason.ASSEMBLY_MISMATCH, f"{what}: {type(exc).__name__}: {exc}")


def apply_pose(
    model,
    state,
    pose_rad: Mapping[str, float],
    dependent: Collection[str],
    *,
    check_range: bool,
    coords: Mapping[str, object] | None = None,
) -> dict[str, float]:
    """Set every independent coordinate from `pose_rad`, assemble, and verify the readback.

    The one pose-setting body shared by `OpenSimBackend.set_pose` and the force-component
    cross-check (`component._prepare`). Checks, in order: every name is a coordinate; none is
    dependent; none of the independent coordinates is missing (an omitted coordinate is never
    defaulted); each value is a finite number; with `check_range`, each value is inside its
    coordinate's range (1e-6 rad slack); a locked coordinate is only given its held value. The
    state is then set, assembled and read back (ASSEMBLY_MISMATCH if the pose is not held).

    Returns the independent coordinates as read back, in model order. This function does not
    restore the state on failure: the caller decides (the backend restores Q, the component
    works on a throw-away copy).

    `dependent` is the set of dependent coordinate names (callers pass a frozenset). `coords` is
    an optional precomputed name -> Coordinate map: the finite-difference loops call this many
    times and already hold the map, so they pass it instead of rebuilding it from the model on
    every call. When omitted it is read from the model.
    """
    if coords is None:
        try:
            cs = model.getCoordinateSet()
            coords = {cs.get(i).getName(): cs.get(i) for i in range(cs.getSize())}
        except Exception as exc:
            raise _wrap_pose_error(exc, "cannot read the model's coordinates") from exc
    for name in pose_rad:
        if name not in coords:
            raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, coords)
    for name in pose_rad:
        if name in dependent:
            raise GripLabError(
                Reason.DEPENDENT_COORDINATE,
                f"{name!r} is a dependent (constrained) coordinate; it cannot be set or "
                "differentiated independently",
                field=name,
            )
    requested: dict[str, float] = {}
    for name in coords:
        if name in dependent:
            continue
        if name not in pose_rad:
            raise GripLabError(Reason.MISSING_FIELD, f"pose is missing coordinate {name!r}", field=name)
        try:
            v = float(pose_rad[name])
        except (TypeError, ValueError):
            raise GripLabError(Reason.INVALID_INPUT, f"{name} must be a number", field=name) from None
        if not math.isfinite(v):
            raise GripLabError(Reason.NON_FINITE, f"{name} is not finite", field=name)
        requested[name] = v
    if check_range:
        for name, v in requested.items():
            lo, hi = float(coords[name].getRangeMin()), float(coords[name].getRangeMax())
            if not (lo - RANGE_SLACK_RAD <= v <= hi + RANGE_SLACK_RAD):
                raise GripLabError(
                    Reason.INVALID_INPUT,
                    f"{name}={math.degrees(v):g}° outside [{math.degrees(lo):g}°, {math.degrees(hi):g}°]",
                    field=name,
                )
    expected = dict(requested)  # what the readback must show
    try:
        for name, v in requested.items():
            c = coords[name]
            if c.getLocked(state):
                held = float(c.getValue(state))
                if not abs(v - held) <= LOCKED_TOL_RAD:
                    raise GripLabError(
                        Reason.UNSUPPORTED_SCOPE,
                        f"{name} is locked at {held!r} rad; requested {v!r} rad",
                        field=name,
                    )
                expected[name] = held
    except GripLabError:
        raise
    except Exception as exc:
        raise _wrap_pose_error(exc) from exc
    try:
        for name, v in requested.items():
            c = coords[name]
            if not c.getLocked(state):
                c.setValue(state, v, False)
        model.assemble(state)
        actual = {name: float(coords[name].getValue(state)) for name in requested}
    except Exception as exc:
        raise _wrap_pose_error(exc) from exc
    verify_readback(expected, actual)
    return actual


class OpenSimBackend:
    """Kinematics on a loaded OpenSim model. Results are labelled `computed`.

    Construction sets the model's assembly accuracy to 1e-12 and re-initialises the system;
    `lm.state` is replaced by the new state, and this backend owns it from then on (any
    earlier backend on the same LoadedModel must not be used afterwards).
    """

    source = Source.COMPUTED

    def __init__(self, lm: LoadedModel):
        try:
            import opensim as osim

            model = lm.model
            model.set_assembly_accuracy(ASSEMBLY_ACCURACY)
            state = model.initSystem()
            model.realizePosition(state)
            coords = {}
            cs = model.getCoordinateSet()
            for i in range(cs.getSize()):
                c = cs.get(i)
                coords[c.getName()] = c
            dependent = frozenset(n for n, c in coords.items() if c.isDependent(state))
            bodies = {}
            bs = model.getBodySet()
            for i in range(bs.getSize()):
                b = bs.get(i)
                bodies[b.getName()] = b
        except GripLabError:
            raise
        except Exception as exc:
            raise GripLabError(
                Reason.MODEL_PARSE_ERROR,
                f"cannot initialise the model for kinematics: {type(exc).__name__}: {exc}",
            ) from exc
        lm.state = state
        self._osim = osim
        self._model = model
        self._state = state
        self._coords = coords
        self._dependent = dependent
        self._independent = tuple(n for n in coords if n not in dependent)
        self._bodies = bodies

    # -- structure ---------------------------------------------------------
    def independent_coordinates(self) -> tuple[str, ...]:
        return self._independent

    def _coordinate(self, name: str):
        if name not in self._coords:
            raise unknown_name_error(Reason.COORDINATE_NOT_FOUND, "coordinate", name, self._coords)
        return self._coords[name]

    def coordinate_range(self, name: str) -> tuple[float, float]:
        c = self._coordinate(name)
        return float(c.getRangeMin()), float(c.getRangeMax())

    def has_body(self, name: str) -> bool:
        return name in self._bodies

    def body_names(self) -> tuple[str, ...]:
        return tuple(self._bodies)

    def _body(self, name: str):
        """None for ground, else the OpenSim Body."""
        if name == "ground":
            return None
        if name not in self._bodies:
            raise unknown_name_error(Reason.BODY_NOT_FOUND, "body", name, self._bodies)
        return self._bodies[name]

    def _reject_dependent(self, name: str) -> None:
        if name in self._dependent:
            raise GripLabError(
                Reason.DEPENDENT_COORDINATE,
                f"{name!r} is a dependent (constrained) coordinate; it cannot be set or "
                "differentiated independently",
                field=name,
            )

    # -- pose ----------------------------------------------------------------
    def set_pose(self, values_rad: Mapping[str, float], *, check_range: bool = True) -> dict[str, float]:
        saved_q = self._save_q()
        try:
            actual = apply_pose(
                self._model, self._state, values_rad, self._dependent,
                check_range=check_range, coords=self._coords,
            )
            self._model.realizePosition(self._state)
        except Exception as exc:
            err = exc if isinstance(exc, GripLabError) else self._wrap(exc)
            self._restore_q_after(err, saved_q)
            if err is exc:
                raise
            raise err from exc
        return actual

    _wrap = staticmethod(_wrap_pose_error)

    def _save_q(self):
        """An exact copy of the generalised coordinates (independent and dependent)."""
        try:
            return self._osim.Vector(self._state.getQ())
        except Exception as exc:
            raise self._wrap(exc, "cannot read the current pose") from exc

    def _restore_q(self, saved_q) -> None:
        """Put back the generalised coordinates exactly as saved (no re-assembly)."""
        try:
            self._state.setQ(saved_q)
            self._model.realizePosition(self._state)
        except Exception as exc:
            raise self._wrap(exc, "cannot restore the previous pose") from exc

    def _restore_q_after(self, original: BaseException, saved_q) -> None:
        """Restore while `original` is being raised; a failing restore never masks it."""
        try:
            self._restore_q(saved_q)
        except GripLabError as restore_err:
            original.add_note(f"additionally, restoring the previous pose failed: {restore_err}")

    def save_state(self):
        """Exact copy of every generalised coordinate (independent and dependent)."""
        return self._save_q()

    def restore_state(self, state) -> None:
        """Put the saved coordinates back bit-for-bit, with no re-assembly."""
        self._restore_q(state)

    def _query(self, what: str, fn):
        """Run an OpenSim geometry query on a Position-realised state; failures become GripLabError."""
        try:
            self._model.realizePosition(self._state)  # no-op if already realised
            return fn()
        except Exception as exc:
            raise self._wrap(exc, f"OpenSim could not evaluate {what} at the current pose") from exc

    def current_pose(self) -> dict[str, float]:
        try:
            return {n: float(self._coords[n].getValue(self._state)) for n in self._independent}
        except Exception as exc:
            raise self._wrap(exc, "cannot read the current pose") from exc

    # -- geometry -------------------------------------------------------------
    @staticmethod
    def _np(v) -> np.ndarray:
        return np.array([v.get(0), v.get(1), v.get(2)], dtype=np.float64)

    def point_in_ground(self, body: str, local: Vec3) -> np.ndarray:
        b = self._body(body)
        loc = vec3_arg(local, "local")
        if b is None:
            return loc
        return self._query(
            f"a point on {body!r}",
            lambda: self._np(b.findStationLocationInGround(self._state, self._osim.Vec3(*loc.tolist()))),
        )

    def vector_to_ground(self, frame: str, vec: Vec3) -> np.ndarray:
        b = self._body(frame)
        v = vec3_arg(vec, "vec")
        if b is None:
            return v
        return self._query(
            f"a vector in {frame!r}",
            lambda: self._np(b.expressVectorInGround(self._state, self._osim.Vec3(*v.tolist()))),
        )

    # -- jacobians ---------------------------------------------------------------
    def point_jacobian(
        self, body: str, local: Vec3, coordinates: Sequence[str], step: float
    ) -> np.ndarray:
        """Central differences over set_pose perturbations. The exact generalised coordinates
        (Q) are restored afterwards, also on error, without re-assembly."""
        self._body(body)
        local = vec3_arg(local, "local")
        coordinates = list(coordinates)
        for c in coordinates:
            self._coordinate(c)
        for c in coordinates:
            self._reject_dependent(c)
        if len(set(coordinates)) != len(coordinates):
            raise GripLabError(
                Reason.INVALID_INPUT, f"duplicate coordinate names in {coordinates!r}"
            )
        saved = self.current_pose()
        saved_q = self._save_q()

        def point_fn(values: Sequence[float]) -> np.ndarray:
            self.set_pose({**saved, **dict(zip(coordinates, values))}, check_range=False)
            return self.point_in_ground(body, local)

        try:
            J = jacobian_columns(point_fn, [saved[c] for c in coordinates], step)
        except BaseException as exc:
            self._restore_q_after(exc, saved_q)
            raise
        self._restore_q(saved_q)
        return J
