"""Holding demand and the assistance target for an external point load. Pure NumPy; no opensim.

Works on the backend's current pose and leaves it unchanged.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from griplab.core.backend import KinematicsBackend, unknown_name_error
from griplab.core.case import PointLoad, Scope, Tolerances
from griplab.core.kinematics import holding_torques, step_check
from griplab.core.states import Check, GripLabError, Outcome, Reason


@dataclass(frozen=True)
class Demand:
    force_frame: str | None
    coordinate_order: tuple[str, ...]
    holding_Nm: tuple[float, ...] | None
    target_coordinates: tuple[str, ...]
    assistance_Nm: tuple[float | None, ...]
    contact_point_ground_m: tuple[float, float, float] | None
    force_ground_N: tuple[float, float, float] | None
    jacobian_m_per_rad: tuple[tuple[float, float, float], ...] | None
    step_check: Check
    reason: Reason | None
    assumptions: dict


def _f(x) -> float:
    """Plain float; adding 0.0 turns -0.0 into 0.0 so exact zeros print and compare as 0.0."""
    return float(x) + 0.0


def _vec3(v) -> tuple[float, float, float]:
    return (_f(v[0]), _f(v[1]), _f(v[2]))


def validate_load_inputs(backend: KinematicsBackend, load: PointLoad) -> None:
    """Fail with the case-file path of the bad input, not the bad name (the backends only know the name)."""
    if load.body == "ground":
        raise GripLabError(
            Reason.INVALID_INPUT,
            "load.body must be a body, not 'ground': a load applied to ground does nothing",
            "load.body",
        )
    if not backend.has_body(load.body):
        err = unknown_name_error(Reason.BODY_NOT_FOUND, "body", load.body, backend.body_names())
        raise GripLabError(err.reason, err.message, "load.body")
    if load.force_frame != "ground" and not backend.has_body(load.force_frame):
        known = ("ground", *backend.body_names())
        err = unknown_name_error(Reason.BODY_NOT_FOUND, "force frame", load.force_frame, known)
        raise GripLabError(err.reason, err.message, "load.force_frame")


def validate_demand_coordinates(backend: KinematicsBackend, coords: tuple[str, ...]) -> None:
    """Every demand coordinate must be a known, independent coordinate (checked with or without a load)."""
    independent = set(backend.independent_coordinates())
    for c in coords:
        if c in independent:
            continue
        try:
            backend.coordinate_range(c)  # raises COORDINATE_NOT_FOUND for an unknown name
        except GripLabError as exc:
            raise GripLabError(exc.reason, exc.message, "scope.demand_coordinates") from None
        # known to the model but not independent
        raise GripLabError(
            Reason.DEPENDENT_COORDINATE,
            f"{c!r} is a dependent (constrained) coordinate; it cannot be differentiated independently",
            "scope.demand_coordinates",
        )


def compute_demand(
    backend: KinematicsBackend, load: PointLoad | None, scope: Scope, tol: Tolerances
) -> Demand:
    """Holding torques and assistance target for ``load`` at the backend's current pose.

    Inputs are checked first, and each error carries the input path as its ``field``:
    ``scope.demand_coordinates`` must be independent coordinates (checked even when
    ``load`` is None), ``load.body`` must be a body of the model (``"ground"`` is rejected
    with INVALID_INPUT on purpose: a load applied to ground produces no torque, so it is
    almost certainly an input mistake), and ``load.force_frame`` is ``"ground"`` or a body.
    ``load=None`` with valid scope returns an unresolved demand (LOAD_UNKNOWN).
    """
    assumptions = {
        "supports": scope.supports,
        "human_contribution_Nm": dict(scope.human_contribution_Nm),
        "assist_fraction": scope.assist_fraction,
        "exclusions": scope.exclusions,
    }
    coords = tuple(scope.demand_coordinates)
    targets = tuple(scope.target_coordinates)

    missing = [c for c in targets if c not in coords]
    if missing:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"target coordinates {missing!r} are not in demand coordinates {list(coords)!r}",
            "scope.target_coordinates",
        )

    validate_demand_coordinates(backend, coords)
    if load is None:
        return Demand(
            force_frame=None,
            coordinate_order=coords,
            holding_Nm=None,
            target_coordinates=targets,
            assistance_Nm=tuple(None for _ in targets),
            contact_point_ground_m=None,
            force_ground_N=None,
            jacobian_m_per_rad=None,
            step_check=Check("derivative_step", Outcome.UNASSESSED, reason=Reason.LOAD_UNKNOWN),
            reason=Reason.LOAD_UNKNOWN,
            assumptions=assumptions,
        )

    validate_load_inputs(backend, load)
    force = np.asarray(backend.vector_to_ground(load.force_frame, load.force_N), dtype=np.float64)
    point = np.asarray(backend.point_in_ground(load.body, load.point_local_m), dtype=np.float64)
    coarse_step, fine_step = tol.steps_rad
    J_fine = np.asarray(
        backend.point_jacobian(load.body, load.point_local_m, coords, fine_step), dtype=np.float64
    )
    J_coarse = np.asarray(
        backend.point_jacobian(load.body, load.point_local_m, coords, coarse_step),
        dtype=np.float64,
    )
    tau_fine = holding_torques(J_fine, force)
    tau_coarse = holding_torques(J_coarse, force)

    check = step_check(tau_fine, tau_coarse, tol.step_abs_Nm, tol.step_rel, labels=coords)
    if check.outcome is not Outcome.PASS:
        detail = (
            f"value {check.value!r} N·m, threshold {check.threshold!r} N·m"
            if check.value is not None
            else "non-finite torque"
        )
        raise GripLabError(
            check.reason or Reason.STEP_CHECK_FAILED,  # NON_FINITE stays NON_FINITE
            f"holding torque not stable between derivative steps {tol.steps_rad!r} rad "
            f"({detail}): {check.message}",
        )

    holding = tuple(_f(t) for t in tau_fine)
    by_coord = dict(zip(coords, holding))
    assistance: list[float | None] = []
    for c in targets:
        human = scope.human_contribution_Nm.get(c)
        if human is None:
            assistance.append(None)
        else:
            assistance.append(_f(scope.assist_fraction * (by_coord[c] - human)))
    unresolved = any(a is None for a in assistance)

    return Demand(
        force_frame=load.force_frame,
        coordinate_order=coords,
        holding_Nm=holding,
        target_coordinates=targets,
        assistance_Nm=tuple(assistance),
        contact_point_ground_m=_vec3(point),
        force_ground_N=_vec3(force),
        jacobian_m_per_rad=tuple(_vec3(row) for row in J_fine),
        step_check=check,
        reason=Reason.ASSISTANCE_UNRESOLVED if unresolved else None,
        assumptions=assumptions,
    )
