"""Direct-actuator geometry, signed transmission and leverage diagnostics (G4.1-G4.7).

Conventions (see AGENTS.md): positive force is push, `e` = unit(B - A), `F_A = -f e`,
`F_B = +f e`, `R = (J_B - J_A) . e`, so the actuator's generalised torque is `R f`.
`J` has shape (n_coords, 3). Pure NumPy; no opensim.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

import numpy as np

from griplab.core.backend import KinematicsBackend, unknown_name_error
from griplab.core.case import Candidate, Tolerances, Vec3
from griplab.core.kinematics import step_check
from griplab.core.states import Check, GripLabError, Outcome, Reason, Source


def endpoint_geometry(
    p_a: np.ndarray, p_b: np.ndarray, min_separation_m: float
) -> tuple[float, np.ndarray]:
    """Length L = |B - A| and unit vector e = (B - A) / L.

    Raises COINCIDENT_ENDPOINTS when L < min_separation_m (e would be undefined), so a
    direction is never NaN.
    """
    d = np.asarray(p_b, dtype=np.float64) - np.asarray(p_a, dtype=np.float64)
    length = float(np.linalg.norm(d))
    if not math.isfinite(length):
        raise GripLabError(Reason.NON_FINITE, "actuator endpoint positions are not finite")
    if length < min_separation_m:
        raise GripLabError(
            Reason.COINCIDENT_ENDPOINTS,
            f"actuator endpoints are {length:g} m apart, below the minimum separation "
            f"{min_separation_m:g} m; the direction is undefined",
        )
    return length, d / length


def endpoint_forces(force_N: float, unit_e: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(F_A, F_B) = (-f e, +f e): equal and opposite, positive f pushes the endpoints apart."""
    e = np.asarray(unit_e, dtype=np.float64)
    f = float(force_N)
    return -f * e, f * e


def transmission(j_a: np.ndarray, j_b: np.ndarray, unit_e: np.ndarray) -> np.ndarray:
    """R = (J_B - J_A) @ e, shape (n_coords,), m/rad. Generalised torque of the actuator is R f."""
    return (np.asarray(j_b, dtype=np.float64) - np.asarray(j_a, dtype=np.float64)) @ np.asarray(
        unit_e, dtype=np.float64
    )


def generalized_effect(
    j_a: np.ndarray, j_b: np.ndarray, f_a: np.ndarray, f_b: np.ndarray
) -> np.ndarray:
    """J_A @ F_A + J_B @ F_B, shape (n_coords,): the torque the endpoint forces apply."""
    return np.asarray(j_a, dtype=np.float64) @ np.asarray(f_a, dtype=np.float64) + np.asarray(
        j_b, dtype=np.float64
    ) @ np.asarray(f_b, dtype=np.float64)


@dataclass(frozen=True)
class ActuatorGeometry:
    candidate_id: str
    coordinate_order: tuple[str, ...]
    p_a_ground_m: Vec3
    p_b_ground_m: Vec3
    length_m: float
    unit_e: Vec3
    transmission_m_per_rad: tuple[float, ...]
    dl_dq_m_per_rad: tuple[float, ...]
    cross_check: Check
    warnings: tuple[tuple[Reason, str], ...]
    source: Source


def _f(x) -> float:
    """Plain float; adding 0.0 turns -0.0 into 0.0."""
    return float(x) + 0.0


def _vec3(v) -> Vec3:
    return (_f(v[0]), _f(v[1]), _f(v[2]))


def _check_body(backend: KinematicsBackend, name: str) -> None:
    if not backend.has_body(name):
        raise unknown_name_error(Reason.BODY_NOT_FOUND, "body", name, backend.body_names())


def _length_derivative(
    backend: KinematicsBackend, candidate: Candidate, coordinates: Sequence[str], step: float
) -> np.ndarray:
    """dL/dq by central differences of |B - A| over each coordinate. Independent of
    point_jacobian. Restores the saved pose afterwards, also when an error is raised."""
    saved = backend.current_pose()

    def length_at(values: dict[str, float]) -> float:
        backend.set_pose(values, check_range=False)
        p_a = backend.point_in_ground(candidate.a.body, candidate.a.point_local_m)
        p_b = backend.point_in_ground(candidate.b.body, candidate.b.point_local_m)
        return float(np.linalg.norm(p_b - p_a))

    out = np.zeros(len(coordinates), dtype=np.float64)
    try:
        for i, c in enumerate(coordinates):
            plus = length_at({**saved, c: saved[c] + step})
            minus = length_at({**saved, c: saved[c] - step})
            out[i] = (plus - minus) / (2.0 * step)
    except BaseException as original:
        # A failing restore must never mask the error being raised.
        try:
            backend.set_pose(saved, check_range=False)
        except Exception as restore_err:
            original.add_note(f"additionally, restoring the previous pose failed: {restore_err}")
        raise
    backend.set_pose(saved, check_range=False)  # if this fails there is nothing to mask
    return out


def actuator_geometry(
    backend: KinematicsBackend,
    candidate: Candidate,
    coordinates: Sequence[str],
    target_coordinates: Sequence[str],
    tol: Tolerances,
    pose_id: str,
) -> ActuatorGeometry:
    """Endpoints, length, direction and signed transmission R for `candidate` at the
    backend's current pose.

    `coordinates` should be every independent coordinate of the backend, not only the
    demand coordinates, so torque on coordinates outside the scope is seen (NON_TARGET_TORQUE).
    `pose_id` only labels warning messages.

    The pose is restored on return (also after an error), but not bit-exactly: dL/dq is
    measured by moving each coordinate, and the restore goes through `set_pose`, which
    reassembles, so dependent coordinates can drift by about 1e-16. A caller that needs
    bit-identical state re-sets the pose before each candidate.
    """
    coordinates = list(coordinates)
    targets = list(target_coordinates)
    _check_body(backend, candidate.a.body)
    _check_body(backend, candidate.b.body)
    if candidate.a.body == candidate.b.body:
        raise GripLabError(
            Reason.SAME_BODY,
            f"both actuator endpoints are on body {candidate.a.body!r}; "
            "a single rigid body cannot be actuated against itself",
        )
    if not coordinates:
        raise GripLabError(Reason.INVALID_INPUT, "coordinates must not be empty")
    if not targets:
        raise GripLabError(Reason.INVALID_INPUT, "target_coordinates must not be empty")
    missing = [t for t in targets if t not in coordinates]
    if missing:
        raise GripLabError(
            Reason.INVALID_INPUT,
            f"target coordinates {missing!r} are not among the coordinates {coordinates!r}",
        )

    fine = tol.steps_rad[1]  # the default derivative step (same as the demand's primary Jacobian)
    p_a = backend.point_in_ground(candidate.a.body, candidate.a.point_local_m)
    p_b = backend.point_in_ground(candidate.b.body, candidate.b.point_local_m)
    length, e = endpoint_geometry(p_a, p_b, tol.min_separation_m)

    j_a = np.asarray(
        backend.point_jacobian(candidate.a.body, candidate.a.point_local_m, coordinates, fine),
        dtype=np.float64,
    )
    j_b = np.asarray(
        backend.point_jacobian(candidate.b.body, candidate.b.point_local_m, coordinates, fine),
        dtype=np.float64,
    )
    if not (np.all(np.isfinite(j_a)) and np.all(np.isfinite(j_b))):
        raise GripLabError(
            Reason.NON_FINITE,
            f"non-finite point Jacobian for candidate {candidate.id!r} at {pose_id}",
        )
    r = transmission(j_a, j_b, e)
    dl_dq = _length_derivative(backend, candidate, coordinates, fine)
    if not (np.all(np.isfinite(r)) and np.all(np.isfinite(dl_dq))):
        raise GripLabError(
            Reason.NON_FINITE,
            f"non-finite transmission or dL/dq for candidate {candidate.id!r} at {pose_id}",
        )

    # By plan decision this reuses the step-check tolerances (tol.step_abs_Nm, an N·m absolute
    # tolerance, and tol.step_rel, dimensionless) as the tolerance for R versus dL/dq in m/rad.
    check = step_check(r, dl_dq, tol.step_abs_Nm, tol.step_rel)
    if check.outcome is Outcome.PASS:
        check = replace(
            check,
            name="transmission_vs_dLdq",
            unit="m/rad",
            message=(
                f"transmission R and dL/dq agree: largest difference {check.value:g} m/rad, "
                f"within tolerance {check.threshold:g} m/rad"
            ),
        )
    else:
        check = replace(
            check,
            name="transmission_vs_dLdq",
            unit="m/rad",
            message=(
                f"transmission R and dL/dq differ by {check.value:g} m/rad "
                f"(allowed {check.threshold:g})"
                if check.value is not None
                else "non-finite transmission or dL/dq"
            ),
        )

    near_zero = tol.near_zero_R_m_per_rad
    warnings: list[tuple[Reason, str]] = []
    if bool(np.all(np.abs(r) < near_zero)):
        warnings.append(
            (
                Reason.NO_TRANSMISSION,
                f"every |R| < {near_zero:g} m/rad at {pose_id}: the actuator moves no coordinate",
            )
        )
    for name, value in zip(coordinates, r, strict=True):
        small = abs(float(value)) < near_zero
        if name in targets and small:
            warnings.append((Reason.ZERO_LEVERAGE, f"{name} at {pose_id}"))
        elif name not in targets and not small:
            warnings.append(
                (Reason.NON_TARGET_TORQUE, f"{name} loaded; assumed held by ideal support")
            )

    source = (
        candidate.source if candidate.source is Source.SYNTHETIC_FIXTURE else backend.source
    )
    return ActuatorGeometry(
        candidate_id=candidate.id,
        coordinate_order=tuple(coordinates),
        p_a_ground_m=_vec3(p_a),
        p_b_ground_m=_vec3(p_b),
        length_m=_f(length),
        unit_e=_vec3(e),
        transmission_m_per_rad=tuple(_f(x) for x in r),
        dl_dq_m_per_rad=tuple(_f(x) for x in dl_dq),
        cross_check=check,
        warnings=tuple(warnings),
        source=source,
    )
